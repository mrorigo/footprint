// Rust guideline compliant 2026-12-25
//! Conservative exact swept spatial bounds for piecewise rigid motion.

use crate::diagnostics::{
    BudgetCounter, ModelError, QueryError, ScalarError, UnknownReason, WorkBudget,
};
use crate::motion::{Occupancy, Segment, Translation};
use crate::scalar::{NumericLimits, Rational, Time, TimeWindow};
use crate::shape::{ConvexCore, Point2};
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Closed axis-aligned rectangle with exact rational coordinates.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Aabb {
    min: Point2,
    max: Point2,
}

impl Aabb {
    /// Validate coordinate ordering and construct a closed box.
    pub fn new(
        min: Point2,
        max: Point2,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if min.x.cmp_checked(&max.x, limits, budget)? == Ordering::Greater
            || min.y.cmp_checked(&max.y, limits, budget)? == Ordering::Greater
        {
            return Err(ModelError::InvalidWindow);
        }
        Ok(Self { min, max })
    }

    /// Minimum corner.
    #[must_use]
    pub fn min(&self) -> &Point2 {
        &self.min
    }

    /// Maximum corner.
    #[must_use]
    pub fn max(&self) -> &Point2 {
        &self.max
    }

    /// Exact inclusive overlap test.
    pub fn intersects(
        &self,
        other: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<bool, ScalarError> {
        Ok(
            self.min.x.cmp_checked(&other.max.x, limits, budget)? != Ordering::Greater
                && other.min.x.cmp_checked(&self.max.x, limits, budget)? != Ordering::Greater
                && self.min.y.cmp_checked(&other.max.y, limits, budget)? != Ordering::Greater
                && other.min.y.cmp_checked(&self.max.y, limits, budget)? != Ordering::Greater,
        )
    }

    /// Exact inclusive point containment test.
    pub fn contains(
        &self,
        point: &Point2,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<bool, ScalarError> {
        Ok(
            point.x.cmp_checked(&self.min.x, limits, budget)? != Ordering::Less
                && point.x.cmp_checked(&self.max.x, limits, budget)? != Ordering::Greater
                && point.y.cmp_checked(&self.min.y, limits, budget)? != Ordering::Less
                && point.y.cmp_checked(&self.max.y, limits, budget)? != Ordering::Greater,
        )
    }

    fn expanded(
        &self,
        amount: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self {
            min: Point2::new(
                self.min.x.sub(amount, limits, budget)?,
                self.min.y.sub(amount, limits, budget)?,
            ),
            max: Point2::new(
                self.max.x.add(amount, limits, budget)?,
                self.max.y.add(amount, limits, budget)?,
            ),
        })
    }
}

/// A conservative spatial box valid over a closed time interval.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct TimedBox {
    time: TimeWindow,
    bounds: Aabb,
    part_index: usize,
    segment_index: usize,
}

impl TimedBox {
    /// Time interval covered by this box.
    #[must_use]
    pub fn time(&self) -> &TimeWindow {
        &self.time
    }
    /// Spatial enclosure.
    #[must_use]
    pub fn bounds(&self) -> &Aabb {
        &self.bounds
    }
    /// Canonical part index in the occupancy footprint.
    #[must_use]
    pub fn part_index(&self) -> usize {
        self.part_index
    }
    /// Source segment index; tail boxes use the final segment index.
    #[must_use]
    pub fn segment_index(&self) -> usize {
        self.segment_index
    }
}

/// Nonempty union of closed timed boxes.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct SpatialEnvelope {
    boxes: Vec<TimedBox>,
}

impl SpatialEnvelope {
    pub(crate) fn new(boxes: Vec<TimedBox>) -> Result<Self, ModelError> {
        if boxes.is_empty() {
            return Err(ModelError::UnsupportedModel);
        }
        Ok(Self { boxes })
    }
    /// Canonically ordered conservative boxes.
    #[must_use]
    pub fn boxes(&self) -> &[TimedBox] {
        &self.boxes
    }
    /// Whether any box pair overlaps in both closed time and space.
    pub fn overlaps(
        &self,
        other: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<bool, ScalarError> {
        for left in &self.boxes {
            for right in &other.boxes {
                if left.time.intersect(&right.time, limits, budget)?.is_some()
                    && left.bounds.intersects(&right.bounds, limits, budget)?
                {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }
}

/// Requested maximum per-part deformation radius before subdivision stops.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EnvelopeOptions {
    max_deviation: Rational,
    max_depth: u32,
}

impl EnvelopeOptions {
    /// Create options with a nonnegative exact deformation target and depth cap.
    pub fn new(max_deviation: Rational, max_depth: u32) -> Result<Self, ModelError> {
        if max_deviation.is_negative() {
            return Err(ModelError::InvalidRadius);
        }
        Ok(Self {
            max_deviation,
            max_depth,
        })
    }
    /// Maximum requested deformation radius.
    #[must_use]
    pub fn max_deviation(&self) -> &Rational {
        &self.max_deviation
    }
    /// Maximum subdivision depth.
    #[must_use]
    pub fn max_depth(&self) -> u32 {
        self.max_depth
    }
}

/// Whether the requested envelope was fully refined or only conservatively bounded.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum EnvelopeStatus {
    Complete,
    Coarse,
    Indeterminate,
}

/// Conservative envelope result and explicit refinement status.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EnvelopeResult {
    envelope: Option<SpatialEnvelope>,
    status: EnvelopeStatus,
    reason: Option<UnknownReason>,
}

impl EnvelopeResult {
    /// Complete conservative envelope when `status` is not `Indeterminate`.
    #[must_use]
    pub fn envelope(&self) -> Option<&SpatialEnvelope> {
        self.envelope.as_ref()
    }
    /// Completion and tightness state.
    #[must_use]
    pub fn status(&self) -> EnvelopeStatus {
        self.status
    }
    /// Resource reason when the bound could not be completed.
    #[must_use]
    pub fn reason(&self) -> Option<UnknownReason> {
        self.reason
    }
}

/// Compute conservative timed boxes for every active part over a finite window.
///
/// If refinement exhausts its budget, a valid coarse segment enclosure is kept.
/// A numeric failure that prevents constructing even a coarse enclosure returns
/// an indeterminate result with no envelope.
#[allow(clippy::too_many_lines)]
pub fn swept_boxes(
    occupancy: &Occupancy,
    window: &TimeWindow,
    options: &EnvelopeOptions,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<EnvelopeResult, QueryError> {
    let mut boxes = Vec::new();
    let mut unmet = false;
    let mut unmet_reason = None;
    let motion = occupancy.motion();
    for (segment_index, segment) in motion.segments().iter().enumerate() {
        let overlap = match intersect_times(segment.start(), segment.end(), window, limits, budget)
        {
            Ok(overlap) => overlap,
            Err(error) => return Ok(indeterminate(error.into())),
        };
        let Some((lo, hi)) = overlap else { continue };
        let before = boxes.len();
        let prior_envelope_cells = budget.counters().envelope_cells;
        let result = refine_segment(
            occupancy,
            segment,
            segment_index,
            &lo,
            &hi,
            0,
            options,
            limits,
            budget,
            &mut boxes,
        );
        if let Err(reason) = result {
            if reason == UnknownReason::NumericLimit {
                return Ok(EnvelopeResult {
                    envelope: None,
                    status: EnvelopeStatus::Indeterminate,
                    reason: Some(reason),
                });
            }
            if reason == UnknownReason::BudgetExhausted
                && prior_envelope_cells >= budget.limits().envelope_cells
            {
                return Ok(EnvelopeResult {
                    envelope: None,
                    status: EnvelopeStatus::Indeterminate,
                    reason: Some(reason),
                });
            }
            boxes.truncate(before);
            match enclosure_for_segment(occupancy, segment, segment_index, &lo, &hi, limits, budget)
            {
                Ok(mut coarse) => boxes.append(&mut coarse),
                Err(_) => {
                    return Ok(EnvelopeResult {
                        envelope: None,
                        status: EnvelopeStatus::Indeterminate,
                        reason: Some(reason),
                    });
                }
            }
            unmet = true;
            unmet_reason = Some(reason);
        }
    }
    if motion.has_stationary_tail() {
        let start = match motion.finite_end().as_rational().max_checked(
            window.start().as_rational(),
            limits,
            budget,
        ) {
            Ok(start) => start.clone(),
            Err(error) => return Ok(indeterminate(error.into())),
        };
        let tail_intersects = match start.cmp_checked(window.end().as_rational(), limits, budget) {
            Ok(ordering) => ordering != Ordering::Greater,
            Err(error) => return Ok(indeterminate(error.into())),
        };
        if tail_intersects {
            if budget.charge(BudgetCounter::EnvelopeCells).is_err() {
                return Ok(EnvelopeResult {
                    envelope: None,
                    status: EnvelopeStatus::Indeterminate,
                    reason: Some(UnknownReason::BudgetExhausted),
                });
            }
            let tail_start = match Time::new(start, limits, budget) {
                Ok(time) => time,
                Err(error) => return Ok(indeterminate(error.into())),
            };
            let Ok(time) = TimeWindow::new(tail_start, window.end().clone(), limits, budget) else {
                return Ok(indeterminate(UnknownReason::NumericLimit));
            };
            let pose = motion.pose_at(motion.finite_end(), limits, budget);
            let stationary =
                pose.and_then(|pose| stationary_tail_boxes(occupancy, pose, &time, limits, budget));
            match stationary {
                Ok(mut tail_boxes) => {
                    for entry in &mut tail_boxes {
                        entry.time = time.clone();
                    }
                    boxes.append(&mut tail_boxes);
                }
                Err(error) => {
                    return Ok(EnvelopeResult {
                        envelope: None,
                        status: EnvelopeStatus::Indeterminate,
                        reason: Some(error.into()),
                    });
                }
            }
        }
    }
    if boxes.is_empty() {
        return Err(QueryError::InvalidQuery);
    }
    let envelope =
        SpatialEnvelope::new(boxes).map_err(|_| QueryError::InternalInvariantViolation)?;
    Ok(EnvelopeResult {
        envelope: Some(envelope),
        status: if unmet {
            EnvelopeStatus::Coarse
        } else {
            EnvelopeStatus::Complete
        },
        reason: unmet_reason,
    })
}

fn stationary_tail_boxes(
    occupancy: &Occupancy,
    pose: crate::pose::Pose,
    time: &TimeWindow,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<TimedBox>, ScalarError> {
    let placed = crate::pose::PlacedFootprint::with_uncertainty(
        occupancy.footprint().clone(),
        pose,
        occupancy.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| ScalarError::NumericLimit)?;
    occupancy
        .footprint()
        .parts()
        .iter()
        .zip(placed.part_placements(limits, budget)?)
        .enumerate()
        .map(|(part_index, (part, placed_part))| {
            let core = core_aabb(placed_part.core(), limits, budget)?;
            let bounds = core.expanded(placed_part.rho(), limits, budget)?;
            let _ = part;
            Ok(TimedBox {
                time: time.clone(),
                bounds,
                part_index,
                segment_index: occupancy.motion().segments().len() - 1,
            })
        })
        .collect()
}

fn indeterminate(reason: UnknownReason) -> EnvelopeResult {
    EnvelopeResult {
        envelope: None,
        status: EnvelopeStatus::Indeterminate,
        reason: Some(reason),
    }
}

fn intersect_times(
    a: &Time,
    b: &Time,
    window: &TimeWindow,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Option<(Time, Time)>, ScalarError> {
    let lo = a
        .as_rational()
        .max_checked(window.start().as_rational(), limits, budget)?
        .clone();
    let hi = b
        .as_rational()
        .min_checked(window.end().as_rational(), limits, budget)?
        .clone();
    if lo.cmp_checked(&hi, limits, budget)? == Ordering::Greater {
        return Ok(None);
    }
    Ok(Some((
        Time::new(lo, limits, budget)?,
        Time::new(hi, limits, budget)?,
    )))
}

#[allow(clippy::too_many_arguments)]
fn refine_segment(
    occupancy: &Occupancy,
    segment: &Segment,
    segment_index: usize,
    lo: &Time,
    hi: &Time,
    depth: u32,
    options: &EnvelopeOptions,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
    boxes: &mut Vec<TimedBox>,
) -> Result<(), UnknownReason> {
    budget
        .charge(BudgetCounter::EnvelopeCells)
        .map_err(|_| UnknownReason::BudgetExhausted)?;
    let current = enclosure_for_segment(occupancy, segment, segment_index, lo, hi, limits, budget)?;
    let mut max_delta = Rational::zero();
    // The full-cell deformation is represented by each box's half width beyond rho;
    // the split criterion is evaluated in the local reference geometry.
    for part in occupancy.footprint().parts() {
        let rk = part.r_k(limits, budget).map_err(UnknownReason::from)?;
        let (u0, u1) =
            normalized_interval(segment, lo, hi, limits, budget).map_err(UnknownReason::from)?;
        let delta = deformation(segment, part, &rk, &u0, &u1, limits, budget)
            .map_err(UnknownReason::from)?;
        if delta
            .cmp_checked(&max_delta, limits, budget)
            .map_err(UnknownReason::from)?
            == Ordering::Greater
        {
            max_delta = delta;
        }
    }
    if max_delta
        .cmp_checked(options.max_deviation(), limits, budget)
        .map_err(UnknownReason::from)?
        != Ordering::Greater
    {
        boxes.extend(current);
        return Ok(());
    }
    if depth >= options.max_depth() {
        boxes.extend(current);
        return Err(UnknownReason::RefinementLimit);
    }
    if lo == hi {
        boxes.extend(current);
        return Err(UnknownReason::RefinementLimit);
    }
    let midpoint = lo
        .as_rational()
        .add(hi.as_rational(), limits, budget)
        .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
        .map_err(UnknownReason::from)?;
    let mid = Time::new(midpoint, limits, budget).map_err(UnknownReason::from)?;
    let left = TimeWindow::new(lo.clone(), mid.clone(), limits, budget)
        .map_err(|_| UnknownReason::NumericLimit)?;
    let right = TimeWindow::new(mid.clone(), hi.clone(), limits, budget)
        .map_err(|_| UnknownReason::NumericLimit)?;
    let left_result = refine_segment(
        occupancy,
        segment,
        segment_index,
        left.start(),
        left.end(),
        depth + 1,
        options,
        limits,
        budget,
        boxes,
    );
    let right_result = refine_segment(
        occupancy,
        segment,
        segment_index,
        right.start(),
        right.end(),
        depth + 1,
        options,
        limits,
        budget,
        boxes,
    );
    left_result.and(right_result)
}

fn enclosure_for_segment(
    occupancy: &Occupancy,
    segment: &Segment,
    segment_index: usize,
    lo: &Time,
    hi: &Time,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<TimedBox>, UnknownReason> {
    let midpoint = lo
        .as_rational()
        .add(hi.as_rational(), limits, budget)
        .and_then(|sum| sum.div(&Rational::from_i64(2, limits, budget)?, limits, budget))
        .map_err(UnknownReason::from)?;
    let t0 = Time::new(midpoint, limits, budget).map_err(UnknownReason::from)?;
    let pose = segment
        .pose_at(&t0, limits, budget)
        .map_err(UnknownReason::from)?;
    let placed = crate::pose::PlacedFootprint::with_uncertainty(
        occupancy.footprint().clone(),
        pose,
        occupancy.uncertainty().clone(),
        limits,
        budget,
    )
    .map_err(|_| UnknownReason::NumericLimit)?;
    let (u0, u1) =
        normalized_interval(segment, lo, hi, limits, budget).map_err(UnknownReason::from)?;
    let mut result = Vec::with_capacity(occupancy.footprint().parts().len());
    for (part_index, (part, placed_part)) in occupancy
        .footprint()
        .parts()
        .iter()
        .zip(
            placed
                .part_placements(limits, budget)
                .map_err(UnknownReason::from)?,
        )
        .enumerate()
    {
        let rk = part.r_k(limits, budget).map_err(UnknownReason::from)?;
        let delta = deformation(segment, part, &rk, &u0, &u1, limits, budget)
            .map_err(UnknownReason::from)?;
        let mut core_box =
            core_aabb(placed_part.core(), limits, budget).map_err(UnknownReason::from)?;
        let expansion = placed_part
            .rho()
            .add(&delta, limits, budget)
            .map_err(UnknownReason::from)?;
        core_box = core_box
            .expanded(&expansion, limits, budget)
            .map_err(UnknownReason::from)?;
        result.push(TimedBox {
            time: TimeWindow::new(lo.clone(), hi.clone(), limits, budget)
                .map_err(|_| UnknownReason::NumericLimit)?,
            bounds: core_box,
            part_index,
            segment_index,
        });
    }
    Ok(result)
}

fn normalized_interval(
    segment: &Segment,
    lo: &Time,
    hi: &Time,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Rational), ScalarError> {
    let duration =
        segment
            .end()
            .as_rational()
            .sub(segment.start().as_rational(), limits, budget)?;
    Ok((
        lo.as_rational()
            .sub(segment.start().as_rational(), limits, budget)?
            .div(&duration, limits, budget)?,
        hi.as_rational()
            .sub(segment.start().as_rational(), limits, budget)?
            .div(&duration, limits, budget)?,
    ))
}

pub(crate) fn deformation_radii(
    occupancy: &Occupancy,
    interval: &TimeWindow,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<Rational>, ScalarError> {
    let midpoint = interval
        .start()
        .as_rational()
        .add(interval.end().as_rational(), limits, budget)?
        .div(&Rational::from_i64(2, limits, budget)?, limits, budget)?;
    let midpoint = Time::new(midpoint, limits, budget)?;
    let Some(segment) = occupancy.motion().segment_at(&midpoint, limits, budget)? else {
        return Ok(alloc::vec![Rational::zero(); occupancy.footprint().parts().len()]);
    };
    let (u0, u1) = normalized_interval(segment, interval.start(), interval.end(), limits, budget)?;
    occupancy
        .footprint()
        .parts()
        .iter()
        .map(|part| {
            let rk = part.r_k(limits, budget)?;
            deformation(segment, part, &rk, &u0, &u1, limits, budget)
        })
        .collect()
}

fn deformation(
    segment: &Segment,
    part: &crate::shape::Part,
    rk: &Rational,
    u0: &Rational,
    u1: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, ScalarError> {
    let t0 =
        u0.add(u1, limits, budget)?
            .div(&Rational::from_i64(2, limits, budget)?, limits, budget)?;
    let trans_controls = restricted_controls(segment.translation(), u0, u1, limits, budget)?;
    let center = segment.translation().evaluate(&t0, limits, budget)?;
    let mut bx = Rational::zero();
    let mut by = Rational::zero();
    for control in &trans_controls {
        let dx = control.x.sub(&center.x, limits, budget)?;
        let dy = control.y.sub(&center.y, limits, budget)?;
        let dx = abs(&dx, limits, budget)?;
        let dy = abs(&dy, limits, budget)?;
        if dx.cmp_checked(&bx, limits, budget)? == Ordering::Greater {
            bx = dx;
        }
        if dy.cmp_checked(&by, limits, budget)? == Ordering::Greater {
            by = dy;
        }
    }
    let bp = bx.add(&by, limits, budget)?;
    let dz = segment.rotation().chart_z_delta(u0, u1, limits, budget)?;
    let twice_rk = rk.mul(&Rational::from_i64(2, limits, budget)?, limits, budget)?;
    let angular = twice_rk
        .mul(&dz, limits, budget)?
        .min_checked(&twice_rk, limits, budget)?
        .clone();
    let _ = part;
    bp.add(&angular, limits, budget)
}

fn restricted_controls(
    translation: &Translation,
    u0: &Rational,
    u1: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<Point2>, ScalarError> {
    let controls = translation.controls();
    if controls.len() == 2 {
        return Ok(alloc::vec![
            translation.evaluate(u0, limits, budget)?,
            translation.evaluate(u1, limits, budget)?
        ]);
    }
    let (left, _) = split_cubic(controls, u1, limits, budget)?;
    if u0.is_zero() {
        return Ok(left);
    }
    let relative = u0.div(u1, limits, budget)?;
    let (_, restricted) = split_cubic(&left, &relative, limits, budget)?;
    Ok(restricted)
}

#[allow(clippy::many_single_char_names)]
fn split_cubic(
    points: &[Point2],
    u: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Vec<Point2>, Vec<Point2>), ScalarError> {
    let one_minus = Rational::one().sub(u, limits, budget)?;
    let mix = |a: &Point2, b: &Point2, budget: &mut WorkBudget| -> Result<Point2, ScalarError> {
        let x = a.x.mul(&one_minus, limits, budget)?.add(
            &b.x.mul(u, limits, budget)?,
            limits,
            budget,
        )?;
        let y = a.y.mul(&one_minus, limits, budget)?.add(
            &b.y.mul(u, limits, budget)?,
            limits,
            budget,
        )?;
        Ok(Point2::new(x, y))
    };
    let a = mix(&points[0], &points[1], budget)?;
    let b = mix(&points[1], &points[2], budget)?;
    let c = mix(&points[2], &points[3], budget)?;
    let d = mix(&a, &b, budget)?;
    let e = mix(&b, &c, budget)?;
    let f = mix(&d, &e, budget)?;
    Ok((
        alloc::vec![points[0].clone(), a, d, f.clone()],
        alloc::vec![f, e, c, points[3].clone()],
    ))
}

fn core_aabb(
    core: &ConvexCore,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Aabb, ScalarError> {
    let vertices: Vec<&Point2> = match core {
        ConvexCore::Point(point) => alloc::vec![point],
        ConvexCore::Polygon(poly) => poly.vertices().iter().collect(),
    };
    let first = vertices.first().ok_or(ScalarError::InvalidRational)?;
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (
        first.x.clone(),
        first.x.clone(),
        first.y.clone(),
        first.y.clone(),
    );
    for point in vertices.iter().skip(1) {
        if point.x.cmp_checked(&min_x, limits, budget)? == Ordering::Less {
            min_x = point.x.clone();
        }
        if point.x.cmp_checked(&max_x, limits, budget)? == Ordering::Greater {
            max_x = point.x.clone();
        }
        if point.y.cmp_checked(&min_y, limits, budget)? == Ordering::Less {
            min_y = point.y.clone();
        }
        if point.y.cmp_checked(&max_y, limits, budget)? == Ordering::Greater {
            max_y = point.y.clone();
        }
    }
    Ok(Aabb {
        min: Point2::new(min_x, min_y),
        max: Point2::new(max_x, max_y),
    })
}

fn abs(
    value: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, ScalarError> {
    if value.is_negative() {
        value.neg(limits, budget)
    } else {
        Ok(value.clone())
    }
}
