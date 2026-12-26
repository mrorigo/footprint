// Rust guideline compliant 2026-12-26
//! Certified integer departure ranges and continuous stationary tick cells.

use crate::bounds::{EnvelopeOptions, deformation_radii, swept_boxes};
use crate::ccd::{PairOutcome, classify_pair};
use crate::diagnostics::{
    ALGORITHM_VERSION, BudgetCounter, BudgetCounters, BudgetLimits, Completion, ModelError,
    QueryConfig, QueryError, QueryStats, UnknownReason, WorkBudget,
};
use crate::distance::{StaticOutcome, core_distance_sq, static_relation};
use crate::motion::{Motion, Occupancy, Rotation, Segment, Translation};
use crate::pose::{PlacedFootprint, Pose, Uncertainty};
use crate::scalar::{NumericLimits, Rational, Tick, Time, TimeWindow};
use crate::shape::Footprint;
use alloc::boxed::Box;
use alloc::format;
use alloc::vec::Vec;
use core::cmp::Ordering;
use core::fmt::{self, Write as FmtWrite};

/// Nonempty half-open integer tick range `[lo, hi)`.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct TickRange {
    lo: Tick,
    hi: Tick,
}

impl TickRange {
    /// Validate a half-open range, allowing an empty range for no-op queries.
    pub fn new(lo: Tick, hi: Tick) -> Result<Self, ModelError> {
        if lo.0 > hi.0 {
            return Err(ModelError::InvalidWindow);
        }
        Ok(Self { lo, hi })
    }

    /// First included integer tick.
    #[must_use]
    pub const fn lo(self) -> Tick {
        self.lo
    }

    /// First excluded integer tick.
    #[must_use]
    pub const fn hi(self) -> Tick {
        self.hi
    }

    /// Number of integer ticks in the range.
    #[must_use]
    pub const fn len(self) -> u64 {
        self.hi.0 - self.lo.0
    }

    /// Whether the range contains no integer starts.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.lo.0 == self.hi.0
    }
}

/// Classification assigned to every integer start in a departure partition.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum DepartureClass {
    /// Every real instant for every departure in the span is strictly separated.
    CertifiedClear,
    /// Every departure in the span has a simultaneous contact proof.
    CertifiedConflict,
    /// The span could not be classified within configured limits.
    Indeterminate(UnknownReason),
}

/// One nonempty half-open classified departure interval.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DepartureSpan {
    range: TickRange,
    class: DepartureClass,
}

impl DepartureSpan {
    /// Integer starts covered by this span.
    #[must_use]
    pub const fn range(&self) -> TickRange {
        self.range
    }

    /// Classification for every integer start in this span.
    #[must_use]
    pub const fn class(&self) -> DepartureClass {
        self.class
    }
}

/// Validated input for shifting one local occupancy against a fixed scene.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DepartureQuery {
    template: Occupancy,
    duration: Tick,
    scene: Vec<Occupancy>,
    range: TickRange,
    config: QueryConfig,
    envelope_options: EnvelopeOptions,
}

impl DepartureQuery {
    /// Validate a template, scene and representable departure domain.
    pub fn new(
        template: Occupancy,
        duration: Tick,
        mut scene: Vec<Occupancy>,
        range: TickRange,
        config: QueryConfig,
        envelope_options: EnvelopeOptions,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        let expected_duration = Rational::from_u64(duration.0, &config.numeric, budget)
            .map_err(|_| ModelError::InputLimit)?;
        if config.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        if duration.0 == 0
            || template.motion().has_stationary_tail()
            || template.motion().start().as_rational() != &Rational::zero()
            || template.motion().finite_end().as_rational().cmp_checked(
                &expected_duration,
                &config.numeric,
                budget,
            )? != Ordering::Equal
        {
            return Err(ModelError::InvalidWindow);
        }
        if scene.len() > config.model.max_scene_entries {
            return Err(ModelError::InputLimit);
        }
        if range.lo == range.hi {
            return Ok(Self {
                template,
                duration,
                scene,
                range,
                config,
                envelope_options,
            });
        }
        let last_end = range
            .hi
            .0
            .checked_sub(1)
            .and_then(|last| last.checked_add(duration.0));
        let Some(last_end) = last_end else {
            return Err(ModelError::InputLimit);
        };
        if last_end > config.numeric.max_absolute_tick {
            return Err(ModelError::InputLimit);
        }
        scene.sort_by_key(|occupancy| format!("{occupancy:?}"));
        Ok(Self {
            template,
            duration,
            scene,
            range,
            config,
            envelope_options,
        })
    }

    /// Requested integer start range.
    #[must_use]
    pub const fn range(&self) -> TickRange {
        self.range
    }
}

/// Complete partition of a requested departure range.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DepartureResult {
    spans: Vec<DepartureSpan>,
    completion: Completion,
    stats: QueryStats,
}

/// Replayable certificate binding a complete departure partition to its query.
///
/// The certificate retains the immutable query and its starting work counters.
/// Verification reruns the exact classifier under the same limits and checks
/// that the complete ordered partition is identical. This certificate is an
/// in-memory proof replay record; it does not contain a compact proof tree.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DepartureCertificate {
    algorithm_version: u32,
    query: DepartureQuery,
    budget_limits: BudgetLimits,
    initial_counters: BudgetCounters,
    spans: Vec<DepartureSpan>,
    completion: Completion,
}

impl DepartureCertificate {
    /// Ordered partition recorded by the certificate.
    #[must_use]
    pub fn spans(&self) -> &[DepartureSpan] {
        &self.spans
    }

    /// Completion state recorded by the certificate.
    #[must_use]
    pub const fn completion(&self) -> Completion {
        self.completion
    }
}

impl DepartureResult {
    /// Sorted, disjoint, gap-free partition of the requested range.
    #[must_use]
    pub fn spans(&self) -> &[DepartureSpan] {
        &self.spans
    }

    /// Whether every span was classified without a resource limit.
    #[must_use]
    pub const fn completion(&self) -> Completion {
        self.completion
    }

    /// Completed deterministic work counters.
    #[must_use]
    pub const fn stats(&self) -> QueryStats {
        self.stats
    }

    /// Certified-clear starts in canonical order.
    #[must_use]
    pub fn certified_starts(&self) -> Vec<TickRange> {
        self.spans
            .iter()
            .filter(|span| span.class == DepartureClass::CertifiedClear)
            .map(|span| span.range)
            .collect()
    }

    /// Starts that must remain blocked, including conflicts and unknown spans.
    #[must_use]
    pub fn blocked_starts(&self) -> Vec<TickRange> {
        self.spans
            .iter()
            .filter(|span| span.class != DepartureClass::CertifiedClear)
            .map(|span| span.range)
            .collect()
    }

    /// Earliest certified-clear integer start, if any.
    #[must_use]
    pub fn earliest_certified_start(&self) -> Option<Tick> {
        self.spans
            .iter()
            .find(|span| span.class == DepartureClass::CertifiedClear)
            .map(|span| span.range.lo)
    }
}

/// Input for continuous unit-duration cells occupied by a stationary body.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StationaryQuery {
    footprint: Footprint,
    pose: Pose,
    uncertainty: Uncertainty,
    scene: Vec<Occupancy>,
    range: TickRange,
    horizon: StationaryHorizon,
    config: QueryConfig,
    envelope_options: EnvelopeOptions,
}

/// Finite cell range or an explicit indefinite horizon.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum StationaryHorizon {
    /// Classify cells whose starts are in the query's half-open range.
    Finite,
    /// Classify from the query start through `Forever`.
    Forever,
}

impl StationaryQuery {
    /// Create a stationary tick-cell query over a finite integer range.
    pub fn new(
        footprint: Footprint,
        pose: Pose,
        uncertainty: Uncertainty,
        mut scene: Vec<Occupancy>,
        range: TickRange,
        config: QueryConfig,
        envelope_options: EnvelopeOptions,
    ) -> Result<Self, ModelError> {
        if config.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        if range.hi.0 > config.numeric.max_absolute_tick
            || scene.len() > config.model.max_scene_entries
        {
            return Err(ModelError::InputLimit);
        }
        scene.sort_by_key(|occupancy| format!("{occupancy:?}"));
        Ok(Self {
            footprint,
            pose,
            uncertainty,
            scene,
            range,
            horizon: StationaryHorizon::Finite,
            config,
            envelope_options,
        })
    }

    /// Create a stationary query extending from `start` through `Forever`.
    pub fn new_forever(
        footprint: Footprint,
        pose: Pose,
        uncertainty: Uncertainty,
        scene: Vec<Occupancy>,
        start: Tick,
        config: QueryConfig,
        envelope_options: EnvelopeOptions,
    ) -> Result<Self, ModelError> {
        if config.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        if start.0 > config.numeric.max_absolute_tick
            || scene.len() > config.model.max_scene_entries
        {
            return Err(ModelError::InputLimit);
        }
        let mut scene = scene;
        scene.sort_by_key(|occupancy| format!("{occupancy:?}"));
        Ok(Self {
            footprint,
            pose,
            uncertainty,
            scene,
            range: TickRange {
                lo: start,
                hi: start,
            },
            horizon: StationaryHorizon::Forever,
            config,
            envelope_options,
        })
    }
}

/// Continuous safe, blocked and unresolved stationary-cell ranges.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StationaryResult {
    result: DepartureResult,
    tail: Option<StationaryTailSpan>,
    stats: QueryStats,
}

/// Classification of all stationary cells from a finite start through `Forever`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StationaryTailSpan {
    start: Tick,
    class: DepartureClass,
}

#[derive(Clone, Copy)]
struct TailBoundary {
    tick: Tick,
    representable: bool,
}

impl StationaryTailSpan {
    /// First cell start covered by this tail classification.
    #[must_use]
    pub const fn start(&self) -> Tick {
        self.start
    }

    /// Classification covering every cell through `Forever`.
    #[must_use]
    pub const fn class(&self) -> DepartureClass {
        self.class
    }
}

impl StationaryResult {
    /// Complete partition of unit-width stationary cells.
    #[must_use]
    pub fn spans(&self) -> &[DepartureSpan] {
        self.result.spans()
    }

    /// Completion state for the partition.
    #[must_use]
    pub const fn completion(&self) -> Completion {
        if let Some(tail) = &self.tail {
            if let DepartureClass::Indeterminate(reason) = tail.class {
                return match reason {
                    UnknownReason::BudgetExhausted => Completion::BudgetExhausted,
                    UnknownReason::RefinementLimit => Completion::RefinementLimit,
                    UnknownReason::NumericLimit => Completion::NumericLimit,
                    UnknownReason::OutputLimit => Completion::OutputLimit,
                };
            }
        }
        self.result.completion
    }

    /// Work counters from the underlying departure classification.
    #[must_use]
    pub const fn stats(&self) -> QueryStats {
        self.stats
    }

    /// Explicit unbounded tail result, present for `Forever` queries.
    #[must_use]
    pub fn tail(&self) -> Option<&StationaryTailSpan> {
        self.tail.as_ref()
    }
}

/// Classify all integer starts with universal proofs and singleton CCD fallback.
pub fn certify_departures(
    query: &DepartureQuery,
    budget: &mut WorkBudget,
) -> Result<DepartureResult, QueryError> {
    let mut spans = Vec::new();
    if query.range.lo == query.range.hi {
        return Ok(DepartureResult {
            spans,
            completion: Completion::Complete,
            stats: budget.stats(),
        });
    }
    let mut stack = alloc::vec![(query.range, 0_u32)];
    let mut completion = Completion::Complete;
    let mut max_depth = 0;
    while let Some((range, depth)) = stack.pop() {
        max_depth = max_depth.max(depth);
        if budget
            .charge(BudgetCounter::DepartureSlabEvaluations)
            .is_err()
        {
            append_span(
                &mut spans,
                range,
                DepartureClass::Indeterminate(UnknownReason::BudgetExhausted),
            );
            completion = Completion::BudgetExhausted;
        } else {
            match universal_class(query, range, budget) {
                Ok(Some(class)) => {
                    append_span(&mut spans, range, class);
                    continue;
                }
                Ok(None) => {}
                Err(QueryError::NumericLimit) => {
                    append_span(
                        &mut spans,
                        range,
                        DepartureClass::Indeterminate(UnknownReason::NumericLimit),
                    );
                    completion = Completion::NumericLimit;
                    continue;
                }
                Err(error) => return Err(error),
            }
            if range.len() == 1 {
                let class = match classify_single(query, range.lo, budget) {
                    Ok(class) => class,
                    Err(QueryError::NumericLimit) => {
                        DepartureClass::Indeterminate(UnknownReason::NumericLimit)
                    }
                    Err(error) => return Err(error),
                };
                record_single_completion(&mut completion, class);
                append_span(&mut spans, range, class);
            } else if depth >= budget.limits().max_refinement_depth {
                append_span(
                    &mut spans,
                    range,
                    DepartureClass::Indeterminate(UnknownReason::RefinementLimit),
                );
                completion = Completion::RefinementLimit;
            } else if spans.len().saturating_add(stack.len()).saturating_add(2)
                > usize::try_from(budget.limits().max_result_spans).unwrap_or(usize::MAX)
            {
                spans.clear();
                spans.push(DepartureSpan {
                    range: query.range,
                    class: DepartureClass::Indeterminate(UnknownReason::OutputLimit),
                });
                completion = Completion::OutputLimit;
                break;
            } else {
                let mid = range.lo.0 + range.len() / 2;
                let left = TickRange {
                    lo: range.lo,
                    hi: Tick(mid),
                };
                let right = TickRange {
                    lo: Tick(mid),
                    hi: range.hi,
                };
                stack.push((right, depth + 1));
                stack.push((left, depth + 1));
            }
        }
    }
    spans.sort_by_key(|span| span.range.lo);
    if spans.len() > usize::try_from(budget.limits().max_result_spans).unwrap_or(usize::MAX) {
        spans = alloc::vec![DepartureSpan {
            range: query.range,
            class: DepartureClass::Indeterminate(UnknownReason::OutputLimit)
        }];
        completion = Completion::OutputLimit;
    }
    let mut stats = budget.stats();
    stats.max_refinement_depth_reached = max_depth;
    Ok(DepartureResult {
        spans,
        completion,
        stats,
    })
}

fn record_single_completion(completion: &mut Completion, class: DepartureClass) {
    if let DepartureClass::Indeterminate(reason) = class {
        if *completion == Completion::Complete || reason == UnknownReason::NumericLimit {
            *completion = match reason {
                UnknownReason::BudgetExhausted => Completion::BudgetExhausted,
                UnknownReason::RefinementLimit => Completion::RefinementLimit,
                UnknownReason::NumericLimit => Completion::NumericLimit,
                UnknownReason::OutputLimit => Completion::OutputLimit,
            };
        }
    }
}

/// Classify continuous unit-duration cells for a stationary candidate.
pub fn stationary_windows(
    query: &StationaryQuery,
    budget: &mut WorkBudget,
) -> Result<StationaryResult, QueryError> {
    let limits = &query.config.numeric;
    let duration = Rational::one();
    let start = Time::zero();
    let end = Time::new(duration, limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let segment = Segment::new(
        start,
        end,
        Translation::Linear(Box::new([
            query.pose.translation().clone(),
            query.pose.translation().clone(),
        ])),
        Rotation::Constant(query.pose.rotation().clone()),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let motion = Motion::new(
        alloc::vec![segment],
        false,
        &query.config.model,
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let template = Occupancy::new(query.footprint.clone(), query.uncertainty.clone(), motion);
    let tail_start = if query.horizon == StationaryHorizon::Forever {
        Some(match stationary_tail_threshold(query, budget) {
            Ok(boundary) => boundary,
            Err(QueryError::NumericLimit) => TailBoundary {
                tick: query.range.lo,
                representable: false,
            },
            Err(error) => return Err(error),
        })
    } else {
        None
    };
    let range = if query.horizon == StationaryHorizon::Finite {
        query.range
    } else {
        let boundary = tail_start.unwrap_or(TailBoundary {
            tick: query.range.lo,
            representable: false,
        });
        TickRange {
            lo: query.range.lo,
            hi: boundary.tick.max(query.range.lo),
        }
    };
    let departure = DepartureQuery {
        template,
        duration: Tick(1),
        scene: query.scene.clone(),
        range,
        config: query.config.clone(),
        envelope_options: query.envelope_options.clone(),
    };
    let result = certify_departures(&departure, budget)?;
    let tail = if query.horizon == StationaryHorizon::Forever {
        let boundary = tail_start.unwrap_or(TailBoundary {
            tick: query.range.lo,
            representable: false,
        });
        Some(match classify_stationary_tail(query, boundary, budget) {
            Ok(span) => span,
            Err(QueryError::NumericLimit) => StationaryTailSpan {
                start: boundary.tick,
                class: DepartureClass::Indeterminate(UnknownReason::NumericLimit),
            },
            Err(error) => return Err(error),
        })
    } else {
        None
    };
    let mut stats = budget.stats();
    stats.max_refinement_depth_reached = result.stats.max_refinement_depth_reached;
    Ok(StationaryResult {
        result,
        tail,
        stats,
    })
}

fn stationary_tail_threshold(
    query: &StationaryQuery,
    budget: &mut WorkBudget,
) -> Result<TailBoundary, QueryError> {
    let limits = &query.config.numeric;
    let mut latest = None::<Rational>;
    for occupancy in &query.scene {
        for endpoint in [occupancy.motion().start(), occupancy.motion().finite_end()] {
            let is_later = if let Some(current) = &latest {
                endpoint
                    .as_rational()
                    .cmp_checked(current, limits, budget)
                    .map_err(|_| QueryError::NumericLimit)?
                    == Ordering::Greater
            } else {
                true
            };
            if is_later {
                latest = Some(endpoint.as_rational().clone());
            }
        }
    }
    let Some(latest) = latest else {
        return Ok(TailBoundary {
            tick: query.range.lo,
            representable: true,
        });
    };
    let Some(floor) = latest
        .floor_to_u64_checked(limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
    else {
        return Ok(TailBoundary {
            tick: query.range.lo,
            representable: false,
        });
    };
    let Some(next) = floor.checked_add(1) else {
        return Ok(TailBoundary {
            tick: Tick(u64::MAX),
            representable: false,
        });
    };
    Ok(TailBoundary {
        tick: Tick(next.max(query.range.lo.0)),
        representable: true,
    })
}

fn classify_stationary_tail(
    query: &StationaryQuery,
    threshold: TailBoundary,
    budget: &mut WorkBudget,
) -> Result<StationaryTailSpan, QueryError> {
    if !threshold.representable {
        return Ok(StationaryTailSpan {
            start: threshold.tick,
            class: DepartureClass::Indeterminate(UnknownReason::NumericLimit),
        });
    }
    let start = threshold.tick.max(query.range.lo);
    let limits = &query.config.numeric;
    let candidate = PlacedFootprint::with_uncertainty(
        query.footprint.clone(),
        query.pose.clone(),
        query.uncertainty.clone(),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let mut unresolved = None;
    for obstacle in &query.scene {
        if !obstacle.motion().has_stationary_tail() {
            continue;
        }
        let pose = obstacle
            .motion()
            .pose_at(obstacle.motion().finite_end(), limits, budget)
            .map_err(|_| QueryError::NumericLimit)?;
        let placed = PlacedFootprint::with_uncertainty(
            obstacle.footprint().clone(),
            pose,
            obstacle.uncertainty().clone(),
            limits,
            budget,
        )
        .map_err(|_| QueryError::NumericLimit)?;
        match static_relation(&candidate, &placed, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
        {
            StaticOutcome::Classified(relation) if relation.is_contact_or_overlap() => {
                return Ok(StationaryTailSpan {
                    start,
                    class: DepartureClass::CertifiedConflict,
                });
            }
            StaticOutcome::Classified(_) => {}
            StaticOutcome::Undetermined { reason } => {
                unresolved.get_or_insert(reason);
            }
        }
    }
    Ok(StationaryTailSpan {
        start,
        class: unresolved.map_or(
            DepartureClass::CertifiedClear,
            DepartureClass::Indeterminate,
        ),
    })
}

/// Classify a departure domain and optionally retain a replay certificate.
///
/// Certificate creation is best-effort: if its exact in-memory representation
/// exceeds the model or work-budget byte limit, the classification is returned
/// unchanged with `None` for the certificate.
pub fn certify_departures_with_certificate(
    query: &DepartureQuery,
    budget: &mut WorkBudget,
) -> Result<(DepartureResult, Option<Box<DepartureCertificate>>), QueryError> {
    let initial_counters = budget.stats().counters;
    let mut result = certify_departures(query, budget)?;
    let mut counter = RepresentationLength(0);
    let written = write!(
        counter,
        "{ALGORITHM_VERSION:?}{query:?}{:?}{initial_counters:?}{:?}{:?}",
        budget.limits(),
        result.spans,
        result.completion
    );
    if written.is_err() {
        return Ok((result, None));
    }
    let size = counter.0;
    let Ok(byte_charge) = u64::try_from(size) else {
        return Ok((result, None));
    };
    if size > query.config.model.max_certificate_bytes
        || budget
            .charge_many(BudgetCounter::CertificateBytes, byte_charge)
            .is_err()
    {
        return Ok((result, None));
    }
    result.stats = budget.stats();
    let certificate = Box::new(DepartureCertificate {
        algorithm_version: ALGORITHM_VERSION,
        query: query.clone(),
        budget_limits: *budget.limits(),
        initial_counters,
        spans: result.spans.clone(),
        completion: result.completion,
    });
    Ok((result, Some(certificate)))
}

/// Verify a departure certificate by rerunning its exact bounded classifier.
///
/// The caller must supply the original query and a budget with the same limits
/// recorded by the certificate. Prior work counters are reconstructed before
/// replay so the produced partition follows the same remaining-work boundary.
pub fn verify_departure_certificate(
    certificate: &DepartureCertificate,
    query: &DepartureQuery,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    if certificate.algorithm_version != ALGORITHM_VERSION
        || certificate.query != *query
        || certificate.budget_limits != *budget.limits()
    {
        return Ok(false);
    }
    for (counter, amount) in counter_values(certificate.initial_counters) {
        if budget.charge_many(counter, amount).is_err() {
            return Ok(false);
        }
    }
    let replay = certify_departures(query, budget)?;
    Ok(replay.spans == certificate.spans && replay.completion == certificate.completion)
}

fn counter_values(counters: BudgetCounters) -> [(BudgetCounter, u64); 12] {
    [
        (BudgetCounter::CandidateEntries, counters.candidate_entries),
        (BudgetCounter::IndexBoxVisits, counters.index_box_visits),
        (
            BudgetCounter::SegmentPairVisits,
            counters.segment_pair_visits,
        ),
        (
            BudgetCounter::PartPairStaticCalls,
            counters.part_pair_static_calls,
        ),
        (
            BudgetCounter::DistancePrimitiveTests,
            counters.distance_primitive_tests,
        ),
        (BudgetCounter::ScalarOps, counters.scalar_ops),
        (
            BudgetCounter::ScalarComparisons,
            counters.scalar_comparisons,
        ),
        (
            BudgetCounter::ScalarNormalizations,
            counters.scalar_normalizations,
        ),
        (
            BudgetCounter::TemporalCellEvaluations,
            counters.temporal_cell_evaluations,
        ),
        (
            BudgetCounter::DepartureSlabEvaluations,
            counters.departure_slab_evaluations,
        ),
        (BudgetCounter::EnvelopeCells, counters.envelope_cells),
        (BudgetCounter::CertificateBytes, counters.certificate_bytes),
    ]
}

struct RepresentationLength(usize);

impl FmtWrite for RepresentationLength {
    fn write_str(&mut self, value: &str) -> fmt::Result {
        self.0 = self.0.checked_add(value.len()).ok_or(fmt::Error)?;
        Ok(())
    }
}

fn append_span(spans: &mut Vec<DepartureSpan>, range: TickRange, class: DepartureClass) {
    if let Some(last) = spans.last_mut() {
        if last.range.hi == range.lo && last.class == class {
            last.range.hi = range.hi;
            return;
        }
    }
    spans.push(DepartureSpan { range, class });
}

fn universal_class(
    query: &DepartureQuery,
    range: TickRange,
    budget: &mut WorkBudget,
) -> Result<Option<DepartureClass>, QueryError> {
    let limits = &query.config.numeric;
    let departure_lo = rational_tick(range.lo, limits, budget)?;
    let departure_hi = rational_tick(Tick(range.hi.0 - 1), limits, budget)?;
    let duration = Rational::from_u64(query.duration.0, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let absolute_hi = departure_hi
        .add(&duration, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let local_lo = Rational::zero();
    let mut all_clear = true;
    for obstacle in &query.scene {
        let clear = slab_clear(
            query,
            obstacle,
            &departure_lo,
            &departure_hi,
            local_lo.clone(),
            duration.clone(),
            departure_lo.clone(),
            absolute_hi.clone(),
            0,
            budget,
        )?;
        if !clear {
            all_clear = false;
        }
    }
    if all_clear {
        return Ok(Some(DepartureClass::CertifiedClear));
    }
    if universal_conflict(query, range, budget)? {
        return Ok(Some(DepartureClass::CertifiedConflict));
    }
    Ok(None)
}

#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn slab_clear(
    query: &DepartureQuery,
    obstacle: &Occupancy,
    departure_lo: &Rational,
    departure_hi: &Rational,
    mut u_lo: Rational,
    mut u_hi: Rational,
    mut v_lo: Rational,
    mut v_hi: Rational,
    depth: u32,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    const MAX_PRODUCT_DEPTH: u32 = 8;
    if budget
        .charge(BudgetCounter::DepartureSlabEvaluations)
        .is_err()
        || depth >= MAX_PRODUCT_DEPTH.min(budget.limits().max_refinement_depth)
    {
        return Ok(false);
    }
    let limits = &query.config.numeric;
    let difference_lo = v_lo
        .sub(&u_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let difference_hi = v_hi
        .sub(&u_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    if difference_hi
        .cmp_checked(departure_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        == Ordering::Less
        || difference_lo
            .cmp_checked(departure_hi, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            == Ordering::Greater
    {
        return Ok(true);
    }

    let restricted_absolute_lo = departure_lo
        .add(&u_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let restricted_absolute_hi = departure_hi
        .add(&u_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    v_lo = v_lo
        .max_checked(&restricted_absolute_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        .clone();
    v_hi = v_hi
        .min_checked(&restricted_absolute_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        .clone();
    let restricted_local_lo = v_lo
        .sub(departure_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let restricted_local_hi = v_hi
        .sub(departure_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    u_lo = u_lo
        .max_checked(&restricted_local_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        .clone();
    u_hi = u_hi
        .min_checked(&restricted_local_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        .clone();
    if u_lo
        .cmp_checked(&u_hi, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        == Ordering::Greater
        || v_lo
            .cmp_checked(&v_hi, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            == Ordering::Greater
    {
        return Ok(true);
    }

    let u_start = Time::new(u_lo.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let u_end = Time::new(u_hi.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let v_start = Time::new(v_lo.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let v_end = Time::new(v_hi.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let u_window = TimeWindow::from_ordered(u_start, u_end);
    let v_window = TimeWindow::from_ordered(v_start, v_end);
    let local_envelope = match swept_boxes(
        &query.template,
        &u_window,
        &query.envelope_options,
        limits,
        budget,
    ) {
        Ok(result) => result,
        Err(QueryError::InvalidQuery) => return Ok(true),
        Err(error) => return Err(error),
    };
    let Some(local_envelope) = local_envelope.envelope() else {
        return Ok(false);
    };
    let absolute_envelope =
        match swept_boxes(obstacle, &v_window, &query.envelope_options, limits, budget) {
            Ok(result) => result,
            Err(QueryError::InvalidQuery) => return Ok(true),
            Err(error) => return Err(error),
        };
    let Some(absolute_envelope) = absolute_envelope.envelope() else {
        return Ok(false);
    };
    let mut disjoint = true;
    for a in local_envelope.boxes() {
        for b in absolute_envelope.boxes() {
            if a.bounds()
                .intersects(b.bounds(), limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
            {
                disjoint = false;
                break;
            }
        }
        if !disjoint {
            break;
        }
    }
    if disjoint {
        return Ok(true);
    }
    if midpoint_separated(query, obstacle, &u_window, &v_window, budget)? {
        return Ok(true);
    }

    let u_width = u_hi
        .sub(&u_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let v_width = v_hi
        .sub(&v_lo, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    if u_width.is_zero() && v_width.is_zero() {
        return Ok(false);
    }
    if let Some(min_width) = &query.config.min_cell_width {
        if u_width
            .cmp_checked(min_width, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            != Ordering::Greater
            && v_width
                .cmp_checked(min_width, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
                != Ordering::Greater
        {
            return Ok(false);
        }
    }
    let split_u = u_width
        .cmp_checked(&v_width, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?
        != Ordering::Less;
    let two = Rational::from_i64(2, limits, budget).map_err(|_| QueryError::NumericLimit)?;
    if split_u {
        let midpoint = u_lo
            .add(&u_hi, limits, budget)
            .and_then(|sum| sum.div(&two, limits, budget))
            .map_err(|_| QueryError::NumericLimit)?;
        let left = slab_clear(
            query,
            obstacle,
            departure_lo,
            departure_hi,
            u_lo,
            midpoint.clone(),
            v_lo.clone(),
            v_hi.clone(),
            depth + 1,
            budget,
        )?;
        if !left {
            return Ok(false);
        }
        slab_clear(
            query,
            obstacle,
            departure_lo,
            departure_hi,
            midpoint,
            u_hi,
            v_lo,
            v_hi,
            depth + 1,
            budget,
        )
    } else {
        let midpoint = v_lo
            .add(&v_hi, limits, budget)
            .and_then(|sum| sum.div(&two, limits, budget))
            .map_err(|_| QueryError::NumericLimit)?;
        let left = slab_clear(
            query,
            obstacle,
            departure_lo,
            departure_hi,
            u_lo.clone(),
            u_hi.clone(),
            v_lo,
            midpoint.clone(),
            depth + 1,
            budget,
        )?;
        if !left {
            return Ok(false);
        }
        slab_clear(
            query,
            obstacle,
            departure_lo,
            departure_hi,
            u_lo,
            u_hi,
            midpoint,
            v_hi,
            depth + 1,
            budget,
        )
    }
}

fn midpoint_separated(
    query: &DepartureQuery,
    obstacle: &Occupancy,
    local_window: &TimeWindow,
    absolute_window: &TimeWindow,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    let limits = &query.config.numeric;
    if !motion_contains_window(query.template.motion(), local_window, limits, budget)?
        || !motion_contains_window(obstacle.motion(), absolute_window, limits, budget)?
    {
        return Ok(false);
    }
    let local_midpoint = local_window
        .start()
        .as_rational()
        .add(local_window.end().as_rational(), limits, budget)
        .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
        .map_err(|_| QueryError::NumericLimit)?;
    let absolute_midpoint = absolute_window
        .start()
        .as_rational()
        .add(absolute_window.end().as_rational(), limits, budget)
        .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
        .map_err(|_| QueryError::NumericLimit)?;
    let local_pose = query
        .template
        .motion()
        .pose_at(
            &Time::new(local_midpoint, limits, budget).map_err(|_| QueryError::NumericLimit)?,
            limits,
            budget,
        )
        .map_err(|_| QueryError::NumericLimit)?;
    let absolute_pose = obstacle
        .motion()
        .pose_at(
            &Time::new(absolute_midpoint, limits, budget).map_err(|_| QueryError::NumericLimit)?,
            limits,
            budget,
        )
        .map_err(|_| QueryError::NumericLimit)?;
    let local_placed = PlacedFootprint::with_uncertainty(
        query.template.footprint().clone(),
        local_pose,
        query.template.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let absolute_placed = PlacedFootprint::with_uncertainty(
        obstacle.footprint().clone(),
        absolute_pose,
        obstacle.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let local_parts = local_placed
        .part_placements(limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let absolute_parts = absolute_placed
        .part_placements(limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let local_deltas = deformation_radii(&query.template, local_window, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let absolute_deltas = deformation_radii(obstacle, absolute_window, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    for (local_index, local_part) in local_parts.iter().enumerate() {
        for (absolute_index, absolute_part) in absolute_parts.iter().enumerate() {
            let (distance_sq, _) =
                core_distance_sq(local_part.core(), absolute_part.core(), limits, budget)
                    .map_err(|_| QueryError::NumericLimit)?;
            let radius = local_part
                .rho()
                .add(absolute_part.rho(), limits, budget)
                .and_then(|sum| sum.add(&local_deltas[local_index], limits, budget))
                .and_then(|sum| sum.add(&absolute_deltas[absolute_index], limits, budget))
                .map_err(|_| QueryError::NumericLimit)?;
            let radius_sq = radius
                .mul(&radius, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            if distance_sq
                .cmp_checked(&radius_sq, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
                != Ordering::Greater
            {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

fn motion_contains_window(
    motion: &Motion,
    window: &TimeWindow,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    for segment in motion.segments() {
        if window
            .start()
            .as_rational()
            .cmp_checked(segment.start().as_rational(), limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            != Ordering::Less
            && window
                .end()
                .as_rational()
                .cmp_checked(segment.end().as_rational(), limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
                != Ordering::Greater
        {
            return Ok(true);
        }
    }
    Ok(motion.has_stationary_tail()
        && window
            .start()
            .as_rational()
            .cmp_checked(motion.finite_end().as_rational(), limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            != Ordering::Less)
}

fn universal_conflict(
    query: &DepartureQuery,
    range: TickRange,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    let limits = &query.config.numeric;
    let departure_lo = rational_tick(range.lo, limits, budget)?;
    let departure_hi = rational_tick(Tick(range.hi.0 - 1), limits, budget)?;
    let mut samples = Vec::new();
    for segment in query.template.motion().segments() {
        let start = segment.start().as_rational().clone();
        let end = segment.end().as_rational().clone();
        let midpoint = start
            .add(&end, limits, budget)
            .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
            .map_err(|_| QueryError::NumericLimit)?;
        for sample in [start, midpoint, end] {
            if sample
                .cmp_checked(&Rational::zero(), limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
                == Ordering::Less
                || sample
                    .cmp_checked(
                        &Rational::from_u64(query.duration.0, limits, budget)
                            .map_err(|_| QueryError::NumericLimit)?,
                        limits,
                        budget,
                    )
                    .map_err(|_| QueryError::NumericLimit)?
                    == Ordering::Greater
            {
                continue;
            }
            if samples.last() != Some(&sample) {
                samples.push(sample);
            }
        }
    }
    for obstacle in &query.scene {
        for sample in &samples {
            let shifted_lo = departure_lo
                .add(sample, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            let shifted_hi = departure_hi
                .add(sample, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            for segment in obstacle.motion().segments() {
                if budget
                    .charge(BudgetCounter::DepartureSlabEvaluations)
                    .is_err()
                {
                    return Ok(false);
                }
                let seg_lo = segment.start().as_rational();
                let seg_hi = segment.end().as_rational();
                if shifted_lo
                    .cmp_checked(seg_lo, limits, budget)
                    .map_err(|_| QueryError::NumericLimit)?
                    == Ordering::Less
                    || shifted_hi
                        .cmp_checked(seg_hi, limits, budget)
                        .map_err(|_| QueryError::NumericLimit)?
                        == Ordering::Greater
                {
                    continue;
                }
                if sample_conflicts_for_all_starts(
                    query,
                    obstacle,
                    sample,
                    &shifted_lo,
                    &shifted_hi,
                    budget,
                )? {
                    return Ok(true);
                }
            }
            if obstacle.motion().has_stationary_tail() {
                let tail_start = obstacle.motion().finite_end().as_rational();
                if shifted_lo
                    .cmp_checked(tail_start, limits, budget)
                    .map_err(|_| QueryError::NumericLimit)?
                    != Ordering::Less
                {
                    if budget
                        .charge(BudgetCounter::DepartureSlabEvaluations)
                        .is_err()
                    {
                        return Ok(false);
                    }
                    if sample_conflicts_for_all_starts(
                        query,
                        obstacle,
                        sample,
                        &shifted_lo,
                        &shifted_hi,
                        budget,
                    )? {
                        return Ok(true);
                    }
                }
            }
        }
    }
    Ok(false)
}

fn sample_conflicts_for_all_starts(
    query: &DepartureQuery,
    obstacle: &Occupancy,
    local_time: &Rational,
    absolute_lo: &Rational,
    absolute_hi: &Rational,
    budget: &mut WorkBudget,
) -> Result<bool, QueryError> {
    let limits = &query.config.numeric;
    let local_time =
        Time::new(local_time.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let candidate_pose = query
        .template
        .motion()
        .pose_at(&local_time, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let candidate = PlacedFootprint::with_uncertainty(
        query.template.footprint().clone(),
        candidate_pose,
        query.template.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?
    .part_placements(limits, budget)
    .map_err(|_| QueryError::NumericLimit)?;
    let midpoint = absolute_lo
        .add(absolute_hi, limits, budget)
        .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
        .map_err(|_| QueryError::NumericLimit)?;
    let midpoint_time =
        Time::new(midpoint, limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let obstacle_pose = obstacle
        .motion()
        .pose_at(&midpoint_time, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let obstacle_placed = PlacedFootprint::with_uncertainty(
        obstacle.footprint().clone(),
        obstacle_pose,
        obstacle.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let obstacle_parts = obstacle_placed
        .part_placements(limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    let interval = TimeWindow::from_ordered(
        Time::new(absolute_lo.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?,
        Time::new(absolute_hi.clone(), limits, budget).map_err(|_| QueryError::NumericLimit)?,
    );
    let deltas = deformation_radii(obstacle, &interval, limits, budget)
        .map_err(|_| QueryError::NumericLimit)?;
    for (part_index, b) in obstacle_parts.iter().enumerate() {
        let delta = &deltas[part_index];
        if b.rho()
            .cmp_checked(delta, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?
            == Ordering::Less
        {
            continue;
        }
        for a in &candidate {
            let (distance_sq, _) = core_distance_sq(a.core(), b.core(), limits, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            let available_radius = a
                .rho()
                .add(b.rho(), limits, budget)
                .and_then(|rho| rho.sub(delta, limits, budget))
                .map_err(|_| QueryError::NumericLimit)?;
            let radius_sq = available_radius
                .mul(&available_radius, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?;
            if distance_sq
                .cmp_checked(&radius_sq, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?
                != Ordering::Greater
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

fn classify_single(
    query: &DepartureQuery,
    departure: Tick,
    budget: &mut WorkBudget,
) -> Result<DepartureClass, QueryError> {
    let limits = &query.config.numeric;
    let offset =
        Rational::from_u64(departure.0, limits, budget).map_err(|_| QueryError::NumericLimit)?;
    let mut shifted_segments = Vec::new();
    for segment in query.template.motion().segments() {
        let start = shifted_time(segment.start(), &offset, limits, budget)?;
        let end = shifted_time(segment.end(), &offset, limits, budget)?;
        shifted_segments.push(
            Segment::new(
                start,
                end,
                segment.translation().clone(),
                segment.rotation().clone(),
                limits,
                budget,
            )
            .map_err(|_| QueryError::NumericLimit)?,
        );
    }
    let motion = Motion::new(
        shifted_segments,
        query.template.motion().has_stationary_tail(),
        &query.config.model,
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)?;
    let shifted = Occupancy::new(
        query.template.footprint().clone(),
        query.template.uncertainty().clone(),
        motion,
    );
    let end_r = offset
        .add(
            &Rational::from_u64(query.duration.0, limits, budget)
                .map_err(|_| QueryError::NumericLimit)?,
            limits,
            budget,
        )
        .map_err(|_| QueryError::NumericLimit)?;
    let window = TimeWindow::from_ordered(
        Time::new(offset, limits, budget).map_err(|_| QueryError::NumericLimit)?,
        Time::new(end_r, limits, budget).map_err(|_| QueryError::NumericLimit)?,
    );
    let mut unknown = None;
    for obstacle in &query.scene {
        match classify_pair(&shifted, obstacle, &window, &query.config, false, budget)? {
            PairOutcome::Conflict { .. } => return Ok(DepartureClass::CertifiedConflict),
            PairOutcome::CertifiedClear { .. } => {}
            PairOutcome::Undetermined { reason, .. } => {
                unknown.get_or_insert(reason);
            }
        }
    }
    Ok(unknown.map_or(
        DepartureClass::CertifiedClear,
        DepartureClass::Indeterminate,
    ))
}

fn rational_tick(
    tick: Tick,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, QueryError> {
    Rational::from_u64(tick.0, limits, budget).map_err(|_| QueryError::NumericLimit)
}

fn shifted_time(
    time: &Time,
    offset: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Time, QueryError> {
    Time::new(
        time.as_rational()
            .add(offset, limits, budget)
            .map_err(|_| QueryError::NumericLimit)?,
        limits,
        budget,
    )
    .map_err(|_| QueryError::NumericLimit)
}
