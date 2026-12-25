// Rust guideline compliant 2026-12-25
//! Deterministic continuous collision detection over exact rational motion.

use crate::bounds::{EnvelopeOptions, deformation_radii, swept_boxes};
use crate::diagnostics::{
    ALGORITHM_VERSION, BudgetCounter, QueryConfig, QueryError, QueryStats, ScalarError,
    UnknownReason, WorkBudget,
};
use crate::distance::{ClosestPair, StaticOutcome, core_distance_sq, static_relation};
use crate::motion::Occupancy;
use crate::scalar::{Rational, Time, TimeWindow};
use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cmp::Ordering;
use core::fmt::{self, Write as FmtWrite};

/// A sampled static conflict proving simultaneous contact at the given time.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CollisionWitness {
    /// Exact time at which the static predicate found contact or overlap.
    pub time: Time,
    /// Exact squared distance between the selected core pair.
    pub distance_sq_core: Rational,
    /// Sum of the selected parts' effective radii.
    pub radius_sum: Rational,
    /// Valid closest or common core-point witness.
    pub pair: ClosestPair,
}

/// Conservative closed interval containing the first witnessed conflict.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct OnsetBounds {
    /// Verified lower bound; query overlap start is always a valid fallback.
    pub lower: Time,
    /// Exact sampled time of the reported collision witness.
    pub upper: Time,
}

/// Result of a continuous pair query.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PairOutcome {
    /// Every simultaneous time in the active query domain has a separation proof.
    CertifiedClear {
        /// Full coverage certificate when requested and within its byte budget.
        certificate: Option<Box<SeparationCertificate>>,
        /// Completed work counters and maximum subdivision depth.
        stats: QueryStats,
    },
    /// A valid simultaneous static conflict witness was found.
    Conflict {
        /// Exact sampled conflict witness and time.
        witness: Box<CollisionWitness>,
        /// Conservative onset bracket; lower is not an earliest-contact claim.
        onset: OnsetBounds,
        /// Completed work counters and maximum subdivision depth.
        stats: QueryStats,
    },
    /// At least one active time cell could not be classified within limits.
    Undetermined {
        /// Unresolved closed cells in deterministic traversal order.
        cells: Vec<TimeWindow>,
        /// First unresolved reason in deterministic traversal order.
        reason: UnknownReason,
        /// Completed work counters and maximum subdivision depth.
        stats: QueryStats,
    },
}

/// Separation proof retained for one closed time cell.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum SeparationProof {
    /// Recomputed conservative swept AABBs are disjoint.
    SweptAabbDisjoint,
    /// Exact midpoint distance exceeds both parts' deformation bounds and radii.
    SquaredDistanceDisplacement,
    /// Both motions are stationary and the exact static predicate is separated.
    StationaryExact,
    /// A singleton time was classified by the exact static predicate.
    StaticExact,
}

/// One closed interval in a complete separation certificate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SeparationCell {
    /// Closed time interval covered by the proof.
    pub time: TimeWindow,
    /// Proof procedure to be independently recomputed by the verifier.
    pub proof: SeparationProof,
}

/// Complete separation certificate bound to two immutable occupancies and a query.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SeparationCertificate {
    /// Algorithm version used by the producer.
    pub algorithm_version: u32,
    /// Exact query window supplied to the producer.
    pub query: TimeWindow,
    /// First immutable occupancy model.
    pub occupancy_a: Occupancy,
    /// Second immutable occupancy model.
    pub occupancy_b: Occupancy,
    /// Query configuration, including frame, units, and numeric limits.
    pub config: QueryConfig,
    /// True only when the two active domains do not overlap at all.
    pub no_simultaneous_active_time: bool,
    /// Ordered, complete closed-cell partition when active time exists.
    pub cells: Vec<SeparationCell>,
}

/// Classify two occupancies over a finite closed time window.
///
/// The traversal is chronological by motion-cell boundaries and left-first by
/// exact subdivision. Contact samples use start, midpoint, then end order.
/// Swept-box overlap alone is never reported as a collision.
#[allow(clippy::too_many_lines)]
pub fn classify_pair(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    query: &TimeWindow,
    config: &QueryConfig,
    include_certificate: bool,
    budget: &mut WorkBudget,
) -> Result<PairOutcome, QueryError> {
    if config.algorithm_version != ALGORITHM_VERSION {
        return Err(QueryError::InvalidQuery);
    }
    let active = match active_overlap(occupancy_a, occupancy_b, query, &config.numeric, budget) {
        Ok(active) => active,
        Err(error) => {
            return Ok(PairOutcome::Undetermined {
                cells: alloc::vec![query.clone()],
                reason: error.into(),
                stats: budget.stats(),
            });
        }
    };
    let Some(active) = active else {
        let certificate = make_certificate(
            include_certificate,
            occupancy_a,
            occupancy_b,
            query,
            config,
            true,
            Vec::new(),
            budget,
        );
        return Ok(PairOutcome::CertifiedClear {
            certificate,
            stats: budget.stats(),
        });
    };

    let cuts = match partition_cuts(occupancy_a, occupancy_b, &active, &config.numeric, budget) {
        Ok(cuts) => cuts,
        Err(error) => {
            return Ok(PairOutcome::Undetermined {
                cells: alloc::vec![active],
                reason: error.into(),
                stats: budget.stats(),
            });
        }
    };
    let mut proofs = Vec::new();
    let mut unknown_cells = Vec::new();
    let mut first_unknown = None;
    let mut witness = None;
    let mut max_depth = 0;
    let pairs: Vec<(Time, Time)> = if cuts.len() == 1 {
        alloc::vec![(cuts[0].clone(), cuts[0].clone())]
    } else {
        cuts.windows(2)
            .map(|pair| (pair[0].clone(), pair[1].clone()))
            .collect()
    };
    for (start, end) in pairs {
        let cell = TimeWindow::from_ordered(start, end.clone());
        if budget.charge(BudgetCounter::SegmentPairVisits).is_err() {
            record_unknown(
                &cell,
                UnknownReason::BudgetExhausted,
                &mut unknown_cells,
                &mut first_unknown,
            );
            continue;
        }
        visit_cell(
            occupancy_a,
            occupancy_b,
            &cell,
            0,
            config,
            budget,
            &mut proofs,
            &mut unknown_cells,
            &mut first_unknown,
            &mut witness,
            &mut max_depth,
        )?;
        if witness.is_some() {
            break;
        }
    }
    let mut stats = budget.stats();
    stats.max_refinement_depth_reached = max_depth;
    if let Some(witness) = witness {
        return Ok(PairOutcome::Conflict {
            onset: OnsetBounds {
                lower: if unknown_cells.is_empty() {
                    proofs
                        .last()
                        .map_or_else(|| active.start().clone(), |proof| proof.time.end().clone())
                } else {
                    active.start().clone()
                },
                upper: witness.time.clone(),
            },
            witness: Box::new(witness),
            stats,
        });
    }
    if let Some(reason) = first_unknown {
        return Ok(PairOutcome::Undetermined {
            cells: unknown_cells,
            reason,
            stats,
        });
    }
    let certificate = make_certificate(
        include_certificate,
        occupancy_a,
        occupancy_b,
        query,
        config,
        false,
        proofs,
        budget,
    );
    stats = budget.stats();
    stats.max_refinement_depth_reached = max_depth;
    Ok(PairOutcome::CertifiedClear { certificate, stats })
}

/// Refine collision-free onset bounds using chronological subdivision.
///
/// This reference implementation uses the same deterministic traversal as
/// `classify_pair` and reports the active-domain start as a conservative lower
/// bound until it has a complete earlier-cell proof.
pub fn first_conflict_bounds(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    query: &TimeWindow,
    config: &QueryConfig,
    include_certificate: bool,
    budget: &mut WorkBudget,
) -> Result<PairOutcome, QueryError> {
    classify_pair(
        occupancy_a,
        occupancy_b,
        query,
        config,
        include_certificate,
        budget,
    )
}

/// Independently recompute and verify a complete separation certificate.
pub fn verify_certificate(
    certificate: &SeparationCertificate,
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    if certificate.algorithm_version != ALGORITHM_VERSION
        || !certificate.config.compatible_with(config)
        || certificate.occupancy_a != *occupancy_a
        || certificate.occupancy_b != *occupancy_b
    {
        return Ok(false);
    }
    let active = active_overlap(
        occupancy_a,
        occupancy_b,
        &certificate.query,
        &config.numeric,
        budget,
    )
    .map_err(QueryError::from)?;
    let Some(active) = active else {
        return Ok(certificate.no_simultaneous_active_time && certificate.cells.is_empty());
    };
    if certificate.no_simultaneous_active_time || certificate.cells.is_empty() {
        return Ok(false);
    }
    let mut expected = active.start().clone();
    for cell in &certificate.cells {
        if cell.time.start() != &expected
            || !verify_cell(cell, occupancy_a, occupancy_b, config, budget)?
        {
            return Ok(false);
        }
        expected = cell.time.end().clone();
    }
    Ok(expected == *active.end())
}

#[derive(Clone, Copy)]
enum CellProof {
    Aabb,
    NeedsStatic,
    Unknown(UnknownReason),
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn visit_cell(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    cell: &TimeWindow,
    depth: u32,
    config: &QueryConfig,
    budget: &mut WorkBudget,
    proofs: &mut Vec<SeparationCell>,
    unknown_cells: &mut Vec<TimeWindow>,
    first_unknown: &mut Option<UnknownReason>,
    witness: &mut Option<CollisionWitness>,
    max_depth: &mut u32,
) -> Result<(), QueryError> {
    *max_depth = (*max_depth).max(depth);
    if budget
        .charge(BudgetCounter::TemporalCellEvaluations)
        .is_err()
    {
        record_unknown(
            cell,
            UnknownReason::BudgetExhausted,
            unknown_cells,
            first_unknown,
        );
        return Ok(());
    }
    match broad_phase_proof(occupancy_a, occupancy_b, cell, config, budget)? {
        CellProof::Aabb => {
            proofs.push(SeparationCell {
                time: cell.clone(),
                proof: SeparationProof::SweptAabbDisjoint,
            });
            return Ok(());
        }
        CellProof::Unknown(reason) => {
            record_unknown(cell, reason, unknown_cells, first_unknown);
            return Ok(());
        }
        CellProof::NeedsStatic => {}
    }
    let samples = match ordered_samples(cell, &config.numeric, budget) {
        Ok(samples) => samples,
        Err(error) => {
            record_unknown(cell, error.into(), unknown_cells, first_unknown);
            return Ok(());
        }
    };
    for time in &samples {
        match static_at(occupancy_a, occupancy_b, time, config, budget)? {
            StaticOutcome::Classified(relation) if relation.is_contact_or_overlap() => {
                *witness = Some(CollisionWitness {
                    time: time.clone(),
                    distance_sq_core: relation.distance_sq_core().clone(),
                    radius_sum: relation.radius_sum().clone(),
                    pair: relation.witness().clone(),
                });
                return Ok(());
            }
            StaticOutcome::Undetermined { reason } => {
                record_unknown(cell, reason, unknown_cells, first_unknown);
                return Ok(());
            }
            StaticOutcome::Classified(_) => {}
        }
    }
    if occupancy_a.motion().is_stationary() && occupancy_b.motion().is_stationary() {
        proofs.push(SeparationCell {
            time: cell.clone(),
            proof: SeparationProof::StationaryExact,
        });
        return Ok(());
    }
    if cell.is_singleton() {
        proofs.push(SeparationCell {
            time: cell.clone(),
            proof: SeparationProof::StaticExact,
        });
        return Ok(());
    }
    let midpoint = &samples[1];
    match distance_displacement_proof(occupancy_a, occupancy_b, cell, midpoint, config, budget) {
        Ok(true) => {
            proofs.push(SeparationCell {
                time: cell.clone(),
                proof: SeparationProof::SquaredDistanceDisplacement,
            });
            return Ok(());
        }
        Ok(false) => {}
        Err(reason) => {
            record_unknown(cell, reason, unknown_cells, first_unknown);
            return Ok(());
        }
    }
    if depth >= budget.limits().max_refinement_depth {
        record_unknown(
            cell,
            UnknownReason::RefinementLimit,
            unknown_cells,
            first_unknown,
        );
        return Ok(());
    }
    let width =
        match cell
            .end()
            .as_rational()
            .sub(cell.start().as_rational(), &config.numeric, budget)
        {
            Ok(width) => width,
            Err(error) => {
                record_unknown(cell, error.into(), unknown_cells, first_unknown);
                return Ok(());
            }
        };
    if let Some(min_width) = &config.min_cell_width {
        match width.cmp_checked(min_width, &config.numeric, budget) {
            Ok(Ordering::Greater) => {}
            Ok(_) => {
                record_unknown(
                    cell,
                    UnknownReason::RefinementLimit,
                    unknown_cells,
                    first_unknown,
                );
                return Ok(());
            }
            Err(error) => {
                record_unknown(cell, error.into(), unknown_cells, first_unknown);
                return Ok(());
            }
        }
    }
    let half = Rational::new(
        num_bigint::BigInt::from(1_u8),
        num_bigint::BigInt::from(2_u8),
        &config.numeric,
        budget,
    );
    let midpoint = match half.and_then(|half| {
        cell.start()
            .as_rational()
            .add(cell.end().as_rational(), &config.numeric, budget)?
            .mul(&half, &config.numeric, budget)
    }) {
        Ok(value) => match Time::new(value, &config.numeric, budget) {
            Ok(time) => time,
            Err(error) => {
                record_unknown(cell, error.into(), unknown_cells, first_unknown);
                return Ok(());
            }
        },
        Err(error) => {
            record_unknown(cell, error.into(), unknown_cells, first_unknown);
            return Ok(());
        }
    };
    let left = TimeWindow::from_ordered(cell.start().clone(), midpoint.clone());
    let right = TimeWindow::from_ordered(midpoint, cell.end().clone());
    visit_cell(
        occupancy_a,
        occupancy_b,
        &left,
        depth + 1,
        config,
        budget,
        proofs,
        unknown_cells,
        first_unknown,
        witness,
        max_depth,
    )?;
    if witness.is_none() {
        visit_cell(
            occupancy_a,
            occupancy_b,
            &right,
            depth + 1,
            config,
            budget,
            proofs,
            unknown_cells,
            first_unknown,
            witness,
            max_depth,
        )?;
    }
    Ok(())
}

fn broad_phase_proof(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    cell: &TimeWindow,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<CellProof, QueryError> {
    let options = EnvelopeOptions::new(Rational::zero(), 0)
        .map_err(|_| QueryError::InternalInvariantViolation)?;
    let envelope_a = swept_boxes(occupancy_a, cell, &options, &config.numeric, budget)?;
    let envelope_b = swept_boxes(occupancy_b, cell, &options, &config.numeric, budget)?;
    let Some(a) = envelope_a.envelope() else {
        return Ok(CellProof::Unknown(
            envelope_a.reason().unwrap_or(UnknownReason::NumericLimit),
        ));
    };
    let Some(b) = envelope_b.envelope() else {
        return Ok(CellProof::Unknown(
            envelope_b.reason().unwrap_or(UnknownReason::NumericLimit),
        ));
    };
    match a.overlaps(b, &config.numeric, budget) {
        Ok(false) => Ok(CellProof::Aabb),
        Ok(true) => Ok(CellProof::NeedsStatic),
        Err(error) => Ok(CellProof::Unknown(error.into())),
    }
}

fn distance_displacement_proof(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    cell: &TimeWindow,
    midpoint: &Time,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<bool, UnknownReason> {
    let placed_a = occupancy_a
        .placed_at(midpoint, &config.numeric, budget)
        .map_err(|_| UnknownReason::NumericLimit)?;
    let placed_b = occupancy_b
        .placed_at(midpoint, &config.numeric, budget)
        .map_err(|_| UnknownReason::NumericLimit)?;
    let parts_a = placed_a
        .part_placements(&config.numeric, budget)
        .map_err(UnknownReason::from)?;
    let parts_b = placed_b
        .part_placements(&config.numeric, budget)
        .map_err(UnknownReason::from)?;
    let delta_a = deformation_radii(occupancy_a, cell, &config.numeric, budget)
        .map_err(UnknownReason::from)?;
    let delta_b = deformation_radii(occupancy_b, cell, &config.numeric, budget)
        .map_err(UnknownReason::from)?;
    for (index_a, part_a) in parts_a.iter().enumerate() {
        for (index_b, part_b) in parts_b.iter().enumerate() {
            budget
                .charge(BudgetCounter::PartPairStaticCalls)
                .map_err(|_| UnknownReason::BudgetExhausted)?;
            let (distance_sq, _) =
                core_distance_sq(part_a.core(), part_b.core(), &config.numeric, budget)
                    .map_err(UnknownReason::from)?;
            let radius_and_motion = part_a
                .rho()
                .add(part_b.rho(), &config.numeric, budget)
                .and_then(|rho| rho.add(&delta_a[index_a], &config.numeric, budget))
                .and_then(|rho| rho.add(&delta_b[index_b], &config.numeric, budget))
                .map_err(UnknownReason::from)?;
            let bound_sq = radius_and_motion
                .mul(&radius_and_motion, &config.numeric, budget)
                .map_err(UnknownReason::from)?;
            if distance_sq
                .cmp_checked(&bound_sq, &config.numeric, budget)
                .map_err(UnknownReason::from)?
                != Ordering::Greater
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

fn ordered_samples(
    cell: &TimeWindow,
    limits: &crate::scalar::NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<Time>, ScalarError> {
    if cell.is_singleton() {
        return Ok(alloc::vec![cell.start().clone()]);
    }
    let half = Rational::new(
        num_bigint::BigInt::from(1_u8),
        num_bigint::BigInt::from(2_u8),
        limits,
        budget,
    )?;
    let midpoint = cell
        .start()
        .as_rational()
        .add(cell.end().as_rational(), limits, budget)
        .and_then(|sum| sum.mul(&half, limits, budget))?;
    Ok(alloc::vec![
        cell.start().clone(),
        Time::new(midpoint, limits, budget)?,
        cell.end().clone(),
    ])
}

fn static_at(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    time: &Time,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<StaticOutcome, QueryError> {
    let Ok(placed_a) = occupancy_a.placed_at(time, &config.numeric, budget) else {
        return Ok(StaticOutcome::Undetermined {
            reason: UnknownReason::NumericLimit,
        });
    };
    let Ok(placed_b) = occupancy_b.placed_at(time, &config.numeric, budget) else {
        return Ok(StaticOutcome::Undetermined {
            reason: UnknownReason::NumericLimit,
        });
    };
    static_relation(&placed_a, &placed_b, &config.numeric, budget)
}

fn record_unknown(
    cell: &TimeWindow,
    reason: UnknownReason,
    cells: &mut Vec<TimeWindow>,
    first: &mut Option<UnknownReason>,
) {
    if first.is_none() {
        *first = Some(reason);
    }
    cells.push(cell.clone());
}

pub(crate) fn active_overlap(
    a: &Occupancy,
    b: &Occupancy,
    query: &TimeWindow,
    limits: &crate::scalar::NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Option<TimeWindow>, ScalarError> {
    let start = query
        .start()
        .as_rational()
        .max_checked(a.motion().start().as_rational(), limits, budget)?
        .max_checked(b.motion().start().as_rational(), limits, budget)?
        .clone();
    let mut end = query.end().as_rational().clone();
    for occupancy in [a, b] {
        if !occupancy.motion().has_stationary_tail() {
            let finite_end = occupancy.motion().finite_end().as_rational();
            if finite_end.cmp_checked(&end, limits, budget)? == Ordering::Less {
                end = finite_end.clone();
            }
        }
    }
    if start.cmp_checked(&end, limits, budget)? == Ordering::Greater {
        return Ok(None);
    }
    let start = Time::new(start, limits, budget)?;
    let end = Time::new(end, limits, budget)?;
    Ok(Some(TimeWindow::from_ordered(start, end)))
}

fn partition_cuts(
    a: &Occupancy,
    b: &Occupancy,
    active: &TimeWindow,
    limits: &crate::scalar::NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<Time>, ScalarError> {
    if active.is_singleton() {
        return Ok(alloc::vec![active.start().clone()]);
    }
    let mut cuts = alloc::vec![active.start().clone(), active.end().clone()];
    for occupancy in [a, b] {
        for segment in occupancy.motion().segments() {
            for boundary in [segment.start(), segment.end()] {
                if boundary.as_rational().cmp_checked(
                    active.start().as_rational(),
                    limits,
                    budget,
                )? == Ordering::Greater
                    && boundary.as_rational().cmp_checked(
                        active.end().as_rational(),
                        limits,
                        budget,
                    )? == Ordering::Less
                {
                    insert_time(&mut cuts, boundary.clone(), limits, budget)?;
                }
            }
        }
    }
    Ok(cuts)
}

fn insert_time(
    times: &mut Vec<Time>,
    value: Time,
    limits: &crate::scalar::NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), ScalarError> {
    let mut index = 0;
    while index < times.len() {
        match value
            .as_rational()
            .cmp_checked(times[index].as_rational(), limits, budget)?
        {
            Ordering::Less => break,
            Ordering::Equal => return Ok(()),
            Ordering::Greater => index += 1,
        }
    }
    times.insert(index, value);
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn make_certificate(
    requested: bool,
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    query: &TimeWindow,
    config: &QueryConfig,
    no_simultaneous_active_time: bool,
    cells: Vec<SeparationCell>,
    budget: &mut WorkBudget,
) -> Option<Box<SeparationCertificate>> {
    if !requested {
        return None;
    }
    let bytes = certificate_size(
        occupancy_a,
        occupancy_b,
        query,
        config,
        no_simultaneous_active_time,
        &cells,
    )?;
    let Ok(byte_charge) = u64::try_from(bytes) else {
        return None;
    };
    if bytes > config.model.max_certificate_bytes
        || budget
            .charge_many(BudgetCounter::CertificateBytes, byte_charge)
            .is_err()
    {
        return None;
    }
    Some(Box::new(SeparationCertificate {
        algorithm_version: ALGORITHM_VERSION,
        query: query.clone(),
        occupancy_a: occupancy_a.clone(),
        occupancy_b: occupancy_b.clone(),
        config: config.clone(),
        no_simultaneous_active_time,
        cells,
    }))
}

fn certificate_size(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    query: &TimeWindow,
    config: &QueryConfig,
    no_simultaneous_active_time: bool,
    cells: &[SeparationCell],
) -> Option<usize> {
    // Count the complete deterministic debug representation retained by this
    // in-memory certificate, including both model identities and query config.
    // The CLI separately counts its JSON wire representation before export.
    let mut counter = RepresentationLength(0);
    let result = write!(
        counter,
        "{ALGORITHM_VERSION:?}{query:?}{occupancy_a:?}{occupancy_b:?}{config:?}{no_simultaneous_active_time:?}{cells:?}"
    );
    result.ok().map(|()| counter.0)
}

struct RepresentationLength(usize);

impl FmtWrite for RepresentationLength {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        self.0 = self.0.checked_add(value.len()).ok_or(fmt::Error)?;
        Ok(())
    }
}

fn verify_cell(
    cell: &SeparationCell,
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    match cell.proof {
        SeparationProof::SweptAabbDisjoint => {
            let options = EnvelopeOptions::new(Rational::zero(), 0)
                .map_err(|_| QueryError::InternalInvariantViolation)?;
            let a = swept_boxes(occupancy_a, &cell.time, &options, &config.numeric, budget)?;
            let b = swept_boxes(occupancy_b, &cell.time, &options, &config.numeric, budget)?;
            let (Some(a), Some(b)) = (a.envelope(), b.envelope()) else {
                return Ok(false);
            };
            Ok(!a.overlaps(b, &config.numeric, budget)?)
        }
        SeparationProof::SquaredDistanceDisplacement => {
            let Ok(samples) = ordered_samples(&cell.time, &config.numeric, budget) else {
                return Ok(false);
            };
            let Some(midpoint) = samples.get(1) else {
                return Ok(false);
            };
            verify_distance_displacement(
                occupancy_a,
                occupancy_b,
                &cell.time,
                midpoint,
                config,
                budget,
            )
        }
        SeparationProof::StationaryExact => {
            if !occupancy_a.motion().is_stationary() || !occupancy_b.motion().is_stationary() {
                return Ok(false);
            }
            let placed_a = occupancy_a
                .placed_at(cell.time.start(), &config.numeric, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            let placed_b = occupancy_b
                .placed_at(cell.time.start(), &config.numeric, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            Ok(matches!(
                static_relation(&placed_a, &placed_b, &config.numeric, budget)?,
                StaticOutcome::Classified(relation) if relation.is_separated()
            ))
        }
        SeparationProof::StaticExact => {
            if !cell.time.is_singleton() {
                return Ok(false);
            }
            let placed_a = occupancy_a
                .placed_at(cell.time.start(), &config.numeric, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            let placed_b = occupancy_b
                .placed_at(cell.time.start(), &config.numeric, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            Ok(matches!(
                static_relation(&placed_a, &placed_b, &config.numeric, budget)?,
                StaticOutcome::Classified(relation) if relation.is_separated()
            ))
        }
    }
}

fn verify_distance_displacement(
    occupancy_a: &Occupancy,
    occupancy_b: &Occupancy,
    cell: &TimeWindow,
    midpoint: &Time,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    let Ok(placed_a) = occupancy_a.placed_at(midpoint, &config.numeric, budget) else {
        return Ok(false);
    };
    let Ok(placed_b) = occupancy_b.placed_at(midpoint, &config.numeric, budget) else {
        return Ok(false);
    };
    let Ok(parts_a) = placed_a.part_placements(&config.numeric, budget) else {
        return Ok(false);
    };
    let Ok(parts_b) = placed_b.part_placements(&config.numeric, budget) else {
        return Ok(false);
    };
    let Ok(deltas_a) = deformation_radii(occupancy_a, cell, &config.numeric, budget) else {
        return Ok(false);
    };
    let Ok(deltas_b) = deformation_radii(occupancy_b, cell, &config.numeric, budget) else {
        return Ok(false);
    };
    for (index_a, part_a) in parts_a.iter().enumerate() {
        for (index_b, part_b) in parts_b.iter().enumerate() {
            budget
                .charge(BudgetCounter::PartPairStaticCalls)
                .map_err(|_| QueryError::NumericLimit)?;
            let (distance_sq, _) =
                core_distance_sq(part_a.core(), part_b.core(), &config.numeric, budget)?;
            let inflated_bound = part_a
                .rho()
                .add(part_b.rho(), &config.numeric, budget)?
                .add(&deltas_a[index_a], &config.numeric, budget)?
                .add(&deltas_b[index_b], &config.numeric, budget)?;
            let bound_sq = inflated_bound.mul(&inflated_bound, &config.numeric, budget)?;
            if distance_sq.cmp_checked(&bound_sq, &config.numeric, budget)? != Ordering::Greater {
                return Ok(false);
            }
        }
    }
    Ok(true)
}
