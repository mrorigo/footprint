// Rust guideline compliant 2026-12-25
//! Exact rigid poses, conservative inflation, and placed footprints.
//!
//! A [`UnitRotation`] stores an exact rational pair `(c, s)` satisfying
//! `c^2 + s^2 = 1`; a [`Pose`] combines a translation with such a rotation.
//! [`Uncertainty`] converts positional, angular, and clearance margins into a
//! conservative per-part radius inflation `m = e + c + R_K * min(alpha, 2)`
//! without applying the clearance margin twice.

use crate::diagnostics::{BudgetCounter, ModelError, ScalarError, WorkBudget};
use crate::scalar::{NumericLimits, Rational};
use crate::shape::{ConvexCore, Footprint, Part, Point2};
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Exact rotation `(c, s)` with `c^2 + s^2 = 1` in a right-handed plane.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct UnitRotation {
    c: Rational,
    s: Rational,
}

impl UnitRotation {
    /// The identity rotation `(1/1, 0/1)`.
    #[must_use]
    pub fn identity() -> Self {
        Self {
            c: Rational::one(),
            s: Rational::zero(),
        }
    }

    /// Validate an exact rational rotation.
    ///
    /// # Errors
    /// * [`ModelError::InvalidRotation`] if `c^2 + s^2 != 1`.
    /// * [`ModelError::InputLimit`] on scalar or budget limits.
    pub fn new(
        c: Rational,
        s: Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        budget
            .charge(BudgetCounter::DistancePrimitiveTests)
            .map_err(|_| ModelError::InputLimit)?;
        let c2 = c.mul(&c, limits, budget).map_err(into_model)?;
        let s2 = s.mul(&s, limits, budget).map_err(into_model)?;
        let norm_sq = c2.add(&s2, limits, budget).map_err(into_model)?;
        if norm_sq
            .cmp_checked(&Rational::one(), limits, budget)
            .map_err(into_model)?
            != Ordering::Equal
        {
            return Err(ModelError::InvalidRotation);
        }
        Ok(Self { c, s })
    }

    /// Exact quarter-turn rotation for quadrant `q` in `{0, 1, 2, 3}`.
    ///
    /// Quadrant 0 is identity; quadrant 1 is `+90` degrees counterclockwise.
    ///
    /// # Errors
    /// * [`ModelError::InvalidRotation`] for `q > 3`.
    /// * [`ModelError::InputLimit`] on scalar or budget limits.
    pub fn from_quadrant(
        q: u8,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        let (c, s) = match q {
            0 => (1_i64, 0_i64),
            1 => (0, 1),
            2 => (-1, 0),
            3 => (0, -1),
            _ => return Err(ModelError::InvalidRotation),
        };
        let c = Rational::from_i64(c, limits, budget).map_err(into_model)?;
        let s = Rational::from_i64(s, limits, budget).map_err(into_model)?;
        Self::new(c, s, limits, budget)
    }

    /// Cosine component of the rotation.
    #[must_use]
    pub fn cos(&self) -> &Rational {
        &self.c
    }

    /// Sine component of the rotation.
    #[must_use]
    pub fn sin(&self) -> &Rational {
        &self.s
    }

    /// Apply the rotation to a point about the origin.
    pub fn apply(
        &self,
        p: &Point2,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Point2, ScalarError> {
        let cx = self.c.mul(&p.x, limits, budget)?;
        let sy = self.s.mul(&p.y, limits, budget)?;
        let sx = self.s.mul(&p.x, limits, budget)?;
        let cy = self.c.mul(&p.y, limits, budget)?;
        Ok(Point2::new(
            cx.sub(&sy, limits, budget)?,
            sx.add(&cy, limits, budget)?,
        ))
    }

    /// Exact inverse rotation `(c, -s)`.
    pub fn inverse(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self {
            c: self.c.clone(),
            s: self.s.neg(limits, budget)?,
        })
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match self.c.cmp_checked(&rhs.c, limits, budget)? {
            Ordering::Equal => self.s.cmp_checked(&rhs.s, limits, budget),
            other => Ok(other),
        }
    }
}

fn into_model(err: ScalarError) -> ModelError {
    match err {
        ScalarError::NumericLimit | ScalarError::BudgetExhausted => ModelError::InputLimit,
        other => ModelError::from(other),
    }
}

/// Exact rigid pose: a translation followed by a [`UnitRotation`].
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Pose {
    translation: Point2,
    rotation: UnitRotation,
}

impl Pose {
    /// Construct a pose from a translation and a validated rotation.
    #[must_use]
    pub fn new(translation: Point2, rotation: UnitRotation) -> Self {
        Self {
            translation,
            rotation,
        }
    }

    /// The identity pose: zero translation and identity rotation.
    #[must_use]
    pub fn identity() -> Self {
        Self::new(Point2::zero(), UnitRotation::identity())
    }

    /// World translation component.
    #[must_use]
    pub fn translation(&self) -> &Point2 {
        &self.translation
    }

    /// World rotation component.
    #[must_use]
    pub fn rotation(&self) -> &UnitRotation {
        &self.rotation
    }

    /// Transform a body-local point into world coordinates.
    pub fn apply(
        &self,
        p: &Point2,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Point2, ScalarError> {
        let rotated = self.rotation.apply(p, limits, budget)?;
        rotated.add(&self.translation, limits, budget)
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match self
            .translation
            .cmp_checked(&rhs.translation, limits, budget)?
        {
            Ordering::Equal => self.rotation.cmp_checked(&rhs.rotation, limits, budget),
            other => Ok(other),
        }
    }
}

/// Nonnegative conservative pose-error and clearance margins.
///
/// The angular bound `alpha` is in radians and concerns the absolute shortest
/// orientation difference at the same absolute time. Timestamp uncertainty is
/// not automatically covered.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Uncertainty {
    position: Rational,
    angle: Rational,
    clearance: Rational,
}

impl Uncertainty {
    /// Zero uncertainty and zero clearance contribution.
    #[must_use]
    pub fn zero() -> Self {
        Self {
            position: Rational::zero(),
            angle: Rational::zero(),
            clearance: Rational::zero(),
        }
    }

    /// Validate nonnegative positional, angular, and clearance margins.
    ///
    /// # Errors
    /// * [`ModelError::InvalidRadius`] if any margin is negative.
    /// * [`ModelError::InputLimit`] on scalar or budget limits.
    pub fn new(
        position: Rational,
        angle: Rational,
        clearance: Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        for value in [&position, &angle, &clearance] {
            if value
                .cmp_checked(&Rational::zero(), limits, budget)
                .map_err(into_model)?
                == Ordering::Less
            {
                return Err(ModelError::InvalidRadius);
            }
        }
        Ok(Self {
            position,
            angle,
            clearance,
        })
    }

    /// Positional error radius `e`.
    #[must_use]
    pub fn position(&self) -> &Rational {
        &self.position
    }

    /// Angular error bound `alpha` in radians.
    #[must_use]
    pub fn angle(&self) -> &Rational {
        &self.angle
    }

    /// Clearance contribution `c`.
    #[must_use]
    pub fn clearance(&self) -> &Rational {
        &self.clearance
    }

    /// Conservative inflation `m = e + c + R_K * min(alpha, 2)`.
    ///
    /// The chord displacement of a core point with L1 bound `R_K` is bounded
    /// by both `R_K * alpha` and `2 * R_K`, so `min(alpha, 2)` is conservative
    /// for any heading error within `alpha`.
    pub fn inflation(
        &self,
        r_k: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        let two = Rational::from_u64(2, limits, budget)?;
        let effective_angle = match self.angle.cmp_checked(&two, limits, budget)? {
            Ordering::Greater => &two,
            _ => &self.angle,
        };
        let rotational = r_k.mul(effective_angle, limits, budget)?;
        let sum = self.position.add(&self.clearance, limits, budget)?;
        sum.add(&rotational, limits, budget)
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        for (lhs, rhs) in [
            (&self.position, &rhs.position),
            (&self.angle, &rhs.angle),
            (&self.clearance, &rhs.clearance),
        ] {
            match lhs.cmp_checked(rhs, limits, budget)? {
                Ordering::Equal => {}
                other => return Ok(other),
            }
        }
        Ok(Ordering::Equal)
    }
}

/// One transformed convex core with its effective conservative disk radius.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct PlacedPart {
    core: ConvexCore,
    rho: Rational,
}

impl PlacedPart {
    /// World-space convex core.
    #[must_use]
    pub fn core(&self) -> &ConvexCore {
        &self.core
    }

    /// Effective radius `rho = r + m` of the part's inflated disk.
    #[must_use]
    pub fn rho(&self) -> &Rational {
        &self.rho
    }
}

/// A rigid [`Footprint`] at a [`Pose`] with per-part conservative inflation.
///
/// Constructing a placed footprint charges all pose transforms and inflation
/// calculations to the supplied [`WorkBudget`].
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct PlacedFootprint {
    footprint: Footprint,
    pose: Pose,
    uncertainty: Uncertainty,
    effective_radii: Vec<Rational>,
}

impl PlacedFootprint {
    /// Place a footprint with zero uncertainty and zero clearance margin.
    ///
    /// # Errors
    /// Returns [`ModelError::InputLimit`] if arithmetic exceeds configured
    /// limits or the work budget.
    pub fn new(
        footprint: Footprint,
        pose: Pose,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        Self::with_uncertainty(footprint, pose, Uncertainty::zero(), limits, budget)
    }

    /// Place a footprint with explicit conservative uncertainty margins.
    ///
    /// Each part's effective radius is `rho = r + e + c + R_K * min(alpha, 2)`;
    /// the clearance contribution `c` is applied once, never twice.
    ///
    /// # Errors
    /// Returns [`ModelError::InputLimit`] if arithmetic exceeds configured
    /// limits or the work budget.
    pub fn with_uncertainty(
        footprint: Footprint,
        pose: Pose,
        uncertainty: Uncertainty,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        let mut effective_radii = Vec::with_capacity(footprint.parts().len());
        for part in footprint.parts() {
            let r_k = part.r_k(limits, budget).map_err(into_model)?;
            let inflation = uncertainty
                .inflation(&r_k, limits, budget)
                .map_err(into_model)?;
            let rho = part
                .radius()
                .add(&inflation, limits, budget)
                .map_err(into_model)?;
            effective_radii.push(rho);
        }
        Ok(Self {
            footprint,
            pose,
            uncertainty,
            effective_radii,
        })
    }

    /// The immutable validated local footprint.
    #[must_use]
    pub fn footprint(&self) -> &Footprint {
        &self.footprint
    }

    /// The rigid pose.
    #[must_use]
    pub fn pose(&self) -> &Pose {
        &self.pose
    }

    /// The uncertainty and clearance margins used for inflation.
    #[must_use]
    pub fn uncertainty(&self) -> &Uncertainty {
        &self.uncertainty
    }

    /// Effective radii `rho` in canonical part order.
    #[must_use]
    pub fn effective_radii(&self) -> &[Rational] {
        &self.effective_radii
    }

    /// Transform all parts into world coordinates with their effective radii.
    pub fn part_placements(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Vec<PlacedPart>, ScalarError> {
        self.footprint
            .parts()
            .iter()
            .zip(&self.effective_radii)
            .map(|(part, rho)| {
                let core = transform_core(part, &self.pose, limits, budget)?;
                Ok(PlacedPart {
                    core,
                    rho: rho.clone(),
                })
            })
            .collect()
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match self.footprint.cmp_checked(&rhs.footprint, limits, budget)? {
            Ordering::Equal => {}
            other => return Ok(other),
        }
        match self.pose.cmp_checked(&rhs.pose, limits, budget)? {
            Ordering::Equal => {}
            other => return Ok(other),
        }
        self.uncertainty
            .cmp_checked(&rhs.uncertainty, limits, budget)
    }
}

fn transform_core(
    part: &Part,
    pose: &Pose,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<ConvexCore, ScalarError> {
    match part.core() {
        ConvexCore::Point(p) => Ok(ConvexCore::Point(pose.apply(p, limits, budget)?)),
        ConvexCore::Polygon(poly) => {
            let vertices = poly
                .vertices()
                .iter()
                .map(|v| pose.apply(v, limits, budget))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(ConvexCore::Polygon(
                crate::shape::ConvexPolygon::from_world(vertices, limits, budget)?,
            ))
        }
    }
}
