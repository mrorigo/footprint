// Rust guideline compliant 2026-12-25
//! Exact piecewise motion models for validated rigid footprints.
//!
//! Translation is linear or cubic Bézier interpolation over a finite segment.
//! Rotation is either constant or follows an exact rational quarter-turn chart.

use crate::diagnostics::{ModelError, ModelLimits, ScalarError, WorkBudget};
use crate::pose::{PlacedFootprint, Pose, Uncertainty, UnitRotation};
use crate::scalar::{NumericLimits, Rational, Time, TimeEnd};
use crate::shape::{Footprint, Point2};
use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Exact translation interpolation controls for one segment.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub enum Translation {
    /// Linear interpolation between the two endpoints.
    Linear(Box<[Point2; 2]>),
    /// Cubic Bézier interpolation through four control points.
    Cubic(Box<[Point2; 4]>),
}

impl Translation {
    /// Evaluate translation at normalized parameter `u` in `[0, 1]`.
    pub fn evaluate(
        &self,
        parameter: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Point2, ScalarError> {
        if parameter.cmp_checked(&Rational::zero(), limits, budget)? == Ordering::Less
            || parameter.cmp_checked(&Rational::one(), limits, budget)? == Ordering::Greater
        {
            return Err(ScalarError::InvalidWindow);
        }
        let one_minus_u = Rational::one().sub(parameter, limits, budget)?;
        match self {
            Self::Linear(points) => interpolate(
                &points[0],
                &points[1],
                parameter,
                &one_minus_u,
                limits,
                budget,
            ),
            Self::Cubic(points) => {
                let level_one_a = interpolate(
                    &points[0],
                    &points[1],
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )?;
                let level_one_b = interpolate(
                    &points[1],
                    &points[2],
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )?;
                let level_one_c = interpolate(
                    &points[2],
                    &points[3],
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )?;
                let level_two_a = interpolate(
                    &level_one_a,
                    &level_one_b,
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )?;
                let level_two_b = interpolate(
                    &level_one_b,
                    &level_one_c,
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )?;
                interpolate(
                    &level_two_a,
                    &level_two_b,
                    parameter,
                    &one_minus_u,
                    limits,
                    budget,
                )
            }
        }
    }

    /// Return the exact first and last control points.
    #[must_use]
    pub fn endpoints(&self) -> (&Point2, &Point2) {
        match self {
            Self::Linear(points) => (&points[0], &points[1]),
            Self::Cubic(points) => (&points[0], &points[3]),
        }
    }

    pub(crate) fn controls(&self) -> &[Point2] {
        match self {
            Self::Linear(points) => points.as_slice(),
            Self::Cubic(points) => points.as_slice(),
        }
    }
}

fn interpolate(
    start: &Point2,
    end: &Point2,
    parameter: &Rational,
    one_minus_u: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Point2, ScalarError> {
    let x = start.x.mul(one_minus_u, limits, budget)?.add(
        &end.x.mul(parameter, limits, budget)?,
        limits,
        budget,
    )?;
    let y = start.y.mul(one_minus_u, limits, budget)?.add(
        &end.y.mul(parameter, limits, budget)?,
        limits,
        budget,
    )?;
    Ok(Point2::new(x, y))
}

/// Exact orientation interpolation for a motion segment.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub enum Rotation {
    /// Constant rational unit rotation.
    Constant(UnitRotation),
    /// Rational quarter-turn chart with linearly interpolated `z` in `[-1, 1]`.
    Chart {
        quadrant: u8,
        z0: Rational,
        z1: Rational,
    },
}

impl Rotation {
    /// Evaluate orientation at normalized parameter `u` in `[0, 1]`.
    pub fn evaluate(
        &self,
        u: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<UnitRotation, ModelError> {
        if u.cmp_checked(&Rational::zero(), limits, budget)? == Ordering::Less
            || u.cmp_checked(&Rational::one(), limits, budget)? == Ordering::Greater
        {
            return Err(ModelError::InvalidWindow);
        }
        match self {
            Self::Constant(rotation) => Ok(rotation.clone()),
            Self::Chart { quadrant, z0, z1 } => {
                let one_minus_u = Rational::one().sub(u, limits, budget)?;
                let z = z0.mul(&one_minus_u, limits, budget)?.add(
                    &z1.mul(u, limits, budget)?,
                    limits,
                    budget,
                )?;
                let z_sq = z.mul(&z, limits, budget)?;
                let denominator = Rational::one().add(&z_sq, limits, budget)?;
                let c = Rational::one().sub(&z_sq, limits, budget)?.div(
                    &denominator,
                    limits,
                    budget,
                )?;
                let s = z
                    .mul(&Rational::from_i64(2, limits, budget)?, limits, budget)?
                    .div(&denominator, limits, budget)?;
                let (c, s) = match quadrant {
                    0 => (c, s),
                    1 => (s.neg(limits, budget)?, c),
                    2 => (c.neg(limits, budget)?, s.neg(limits, budget)?),
                    3 => (s, c.neg(limits, budget)?),
                    _ => return Err(ModelError::InvalidRotation),
                };
                UnitRotation::new(c, s, limits, budget)
            }
        }
    }

    pub(crate) fn chart_z_delta(
        &self,
        u0: &Rational,
        u1: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        match self {
            Self::Constant(_) => Ok(Rational::zero()),
            Self::Chart { z0, z1, .. } => {
                let evaluate_z = |u: &Rational, budget: &mut WorkBudget| {
                    let one_minus_u = Rational::one().sub(u, limits, budget)?;
                    z0.mul(&one_minus_u, limits, budget)?.add(
                        &z1.mul(u, limits, budget)?,
                        limits,
                        budget,
                    )
                };
                let midpoint = u0.add(u1, limits, budget)?.div(
                    &Rational::from_i64(2, limits, budget)?,
                    limits,
                    budget,
                )?;
                let z_lo = evaluate_z(u0, budget)?;
                let z_hi = evaluate_z(u1, budget)?;
                let z_mid = evaluate_z(&midpoint, budget)?;
                let lo_delta = abs_diff(&z_lo, &z_mid, limits, budget)?;
                let hi_delta = abs_diff(&z_hi, &z_mid, limits, budget)?;
                Ok(lo_delta.max_checked(&hi_delta, limits, budget)?.clone())
            }
        }
    }
}

fn abs_diff(
    left: &Rational,
    right: &Rational,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, ScalarError> {
    let difference = left.sub(right, limits, budget)?;
    if difference.is_negative() {
        difference.neg(limits, budget)
    } else {
        Ok(difference)
    }
}

/// One positive-duration interpolation segment with closed endpoints.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Segment {
    start: Time,
    end: Time,
    translation: Translation,
    rotation: Rotation,
}

impl Segment {
    /// Validate a segment and its chart parameter range.
    pub fn new(
        start: Time,
        end: Time,
        translation: Translation,
        rotation: Rotation,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if start
            .as_rational()
            .cmp_checked(end.as_rational(), limits, budget)?
            != Ordering::Less
        {
            return Err(ModelError::NonPositiveDuration);
        }
        if let Rotation::Chart { quadrant, z0, z1 } = &rotation {
            if *quadrant > 3
                || z0.cmp_checked(&Rational::from_i64(-1, limits, budget)?, limits, budget)?
                    == Ordering::Less
                || z0.cmp_checked(&Rational::one(), limits, budget)? == Ordering::Greater
                || z1.cmp_checked(&Rational::from_i64(-1, limits, budget)?, limits, budget)?
                    == Ordering::Less
                || z1.cmp_checked(&Rational::one(), limits, budget)? == Ordering::Greater
            {
                return Err(ModelError::InvalidRotation);
            }
        }
        Ok(Self {
            start,
            end,
            translation,
            rotation,
        })
    }

    /// Segment start time.
    #[must_use]
    pub fn start(&self) -> &Time {
        &self.start
    }

    /// Segment end time.
    #[must_use]
    pub fn end(&self) -> &Time {
        &self.end
    }

    /// Translation interpolation.
    #[must_use]
    pub fn translation(&self) -> &Translation {
        &self.translation
    }

    /// Rotation interpolation.
    #[must_use]
    pub fn rotation(&self) -> &Rotation {
        &self.rotation
    }

    /// Evaluate the exact pose at an in-segment time.
    pub fn pose_at(
        &self,
        time: &Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Pose, ScalarError> {
        let elapsed = time
            .as_rational()
            .sub(self.start.as_rational(), limits, budget)?;
        let duration = self
            .end
            .as_rational()
            .sub(self.start.as_rational(), limits, budget)?;
        let u = elapsed.div(&duration, limits, budget)?;
        let translation = self.translation.evaluate(&u, limits, budget)?;
        let rotation = self
            .rotation
            .evaluate(&u, limits, budget)
            .map_err(|error| model_to_scalar(&error))?;
        Ok(Pose::new(translation, rotation))
    }
}

/// Contiguous finite motion, optionally followed by a stationary infinite tail.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Motion {
    segments: Vec<Segment>,
    stationary_tail: bool,
}

impl Motion {
    /// Validate a nonempty contiguous sequence of segments.
    pub fn new(
        segments: Vec<Segment>,
        stationary_tail: bool,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if segments.is_empty() || segments.len() > model.max_segments {
            return Err(ModelError::UnsupportedModel);
        }
        for pair in segments.windows(2) {
            if pair[0]
                .end
                .as_rational()
                .cmp_checked(pair[1].start.as_rational(), limits, budget)?
                != Ordering::Equal
            {
                return Err(ModelError::DiscontinuousMotion);
            }
            let left = pair[0].pose_at(&pair[0].end, limits, budget)?;
            let right = pair[1].pose_at(&pair[1].start, limits, budget)?;
            if left != right {
                return Err(ModelError::DiscontinuousMotion);
            }
        }
        Ok(Self {
            segments,
            stationary_tail,
        })
    }

    /// A finite stationary motion on a nonempty closed interval.
    pub fn stationary(
        pose: &Pose,
        start: Time,
        end: Time,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        Self::stationary_with_tail(pose, start, end, false, model, limits, budget)
    }

    /// A finite stationary interval with an optional stationary tail.
    pub fn stationary_with_tail(
        pose: &Pose,
        start: Time,
        end: Time,
        stationary_tail: bool,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        let segment = Segment::new(
            start,
            end,
            Translation::Linear(Box::new([
                pose.translation().clone(),
                pose.translation().clone(),
            ])),
            Rotation::Constant(pose.rotation().clone()),
            limits,
            budget,
        )?;
        Self::new(alloc::vec![segment], stationary_tail, model, limits, budget)
    }

    /// Ordered motion segments.
    #[must_use]
    pub fn segments(&self) -> &[Segment] {
        &self.segments
    }

    /// Whether a stationary tail extends from the final segment endpoint forever.
    #[must_use]
    pub fn has_stationary_tail(&self) -> bool {
        self.stationary_tail
    }

    /// Whether every segment is exactly stationary in translation and rotation.
    #[must_use]
    pub fn is_stationary(&self) -> bool {
        self.segments.iter().all(|segment| {
            let controls = segment.translation.controls();
            controls.iter().all(|point| point == &controls[0])
                && match segment.rotation() {
                    Rotation::Constant(_) => true,
                    Rotation::Chart { z0, z1, .. } => z0 == z1,
                }
        })
    }

    /// Motion start time.
    #[must_use]
    pub fn start(&self) -> &Time {
        &self.segments[0].start
    }

    /// Finite endpoint before an optional tail.
    #[must_use]
    pub fn finite_end(&self) -> &Time {
        &self.segments[self.segments.len() - 1].end
    }

    /// End marker, preserving `Forever` as distinct from finite time.
    #[must_use]
    pub fn end(&self) -> TimeEnd {
        if self.stationary_tail {
            TimeEnd::Forever
        } else {
            TimeEnd::Finite(self.finite_end().clone())
        }
    }

    /// Evaluate a pose inside the active motion domain.
    pub fn pose_at(
        &self,
        time: &Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Pose, ScalarError> {
        for segment in &self.segments {
            if time
                .as_rational()
                .cmp_checked(segment.start.as_rational(), limits, budget)?
                != Ordering::Less
                && time
                    .as_rational()
                    .cmp_checked(segment.end.as_rational(), limits, budget)?
                    != Ordering::Greater
            {
                return segment.pose_at(time, limits, budget);
            }
        }
        if self.stationary_tail
            && time
                .as_rational()
                .cmp_checked(self.finite_end().as_rational(), limits, budget)?
                == Ordering::Greater
        {
            return self.segments[self.segments.len() - 1].pose_at(
                self.finite_end(),
                limits,
                budget,
            );
        }
        Err(ScalarError::InvalidWindow)
    }

    pub(crate) fn segment_at(
        &self,
        time: &Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Option<&Segment>, ScalarError> {
        for segment in &self.segments {
            if time
                .as_rational()
                .cmp_checked(segment.start.as_rational(), limits, budget)?
                != Ordering::Less
                && time
                    .as_rational()
                    .cmp_checked(segment.end.as_rational(), limits, budget)?
                    != Ordering::Greater
            {
                return Ok(Some(segment));
            }
        }
        if self.stationary_tail
            && time
                .as_rational()
                .cmp_checked(self.finite_end().as_rational(), limits, budget)?
                == Ordering::Greater
        {
            return Ok(None);
        }
        Err(ScalarError::InvalidWindow)
    }
}

/// Immutable shape, uncertainty profile, and continuous motion.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Occupancy {
    footprint: Footprint,
    uncertainty: Uncertainty,
    motion: Motion,
}

impl Occupancy {
    /// Bind one validated shape and uncertainty profile to a motion.
    #[must_use]
    pub fn new(footprint: Footprint, uncertainty: Uncertainty, motion: Motion) -> Self {
        Self {
            footprint,
            uncertainty,
            motion,
        }
    }

    /// Occupied footprint model.
    #[must_use]
    pub fn footprint(&self) -> &Footprint {
        &self.footprint
    }

    /// Conservative error and clearance margins.
    #[must_use]
    pub fn uncertainty(&self) -> &Uncertainty {
        &self.uncertainty
    }

    /// Piecewise motion and active domain.
    #[must_use]
    pub fn motion(&self) -> &Motion {
        &self.motion
    }

    /// Construct the exact placed footprint at an active time.
    pub fn placed_at(
        &self,
        time: &Time,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<PlacedFootprint, ModelError> {
        let pose = self.motion.pose_at(time, limits, budget)?;
        PlacedFootprint::with_uncertainty(
            self.footprint.clone(),
            pose,
            self.uncertainty.clone(),
            limits,
            budget,
        )
    }
}

fn model_to_scalar(error: &ModelError) -> ScalarError {
    match error {
        ModelError::InvalidRational => ScalarError::InvalidRational,
        ModelError::InvalidWindow | ModelError::NonPositiveDuration => ScalarError::InvalidWindow,
        _ => ScalarError::NumericLimit,
    }
}
