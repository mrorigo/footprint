// Rust guideline compliant 2026-12-25
//! Validated convex footprints in a body-local Euclidean frame.
//!
//! A shape is a nonempty union of parts. Each part is a compact convex core
//! (a single point or a strictly convex polygon) Minkowski-summed with a disk
//! of nonnegative radius. Vertex order is canonicalized to counter-clockwise
//! winding rotated to the lexicographically smallest vertex; parts are sorted
//! by canonical content and duplicates are rejected. All arithmetic is exact
//! and checked against [`NumericLimits`] and [`WorkBudget`].

use crate::diagnostics::{BudgetCounter, ModelError, ModelLimits, ScalarError, WorkBudget};
use crate::distance::orientation;
use crate::scalar::{NumericLimits, Rational};
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Exact two-dimensional point in a caller-defined Euclidean frame.
///
/// Coordinates are already validated canonical rationals. Arithmetic helpers
/// take explicit limits and a [`WorkBudget`]; no unchecked `Ord`/`Add` trait
/// implementations are provided because exact cross-products must be bounded.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Point2 {
    /// Horizontal coordinate in the local or world frame.
    pub x: Rational,
    /// Vertical coordinate in the local or world frame.
    pub y: Rational,
}

impl Point2 {
    /// Construct a point from two canonical scalars.
    ///
    /// # Arguments
    /// * `x` - Horizontal coordinate.
    /// * `y` - Vertical coordinate.
    ///
    /// # Returns
    /// A point with no additional budget charge; scalar construction and all
    /// subsequent arithmetic are checked separately.
    #[must_use]
    pub fn new(x: Rational, y: Rational) -> Self {
        Self { x, y }
    }

    /// The canonical origin `(0/1, 0/1)`.
    #[must_use]
    pub fn zero() -> Self {
        Self {
            x: Rational::zero(),
            y: Rational::zero(),
        }
    }

    /// Exact checked addition.
    pub fn add(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self::new(
            self.x.add(&rhs.x, limits, budget)?,
            self.y.add(&rhs.y, limits, budget)?,
        ))
    }

    /// Exact checked subtraction.
    pub fn sub(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self::new(
            self.x.sub(&rhs.x, limits, budget)?,
            self.y.sub(&rhs.y, limits, budget)?,
        ))
    }

    /// Exact checked sign negation.
    pub fn neg(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self::new(
            self.x.neg(limits, budget)?,
            self.y.neg(limits, budget)?,
        ))
    }

    /// Exact checked scalar multiplication.
    pub fn scale(
        &self,
        factor: &Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        Ok(Self::new(
            self.x.mul(factor, limits, budget)?,
            self.y.mul(factor, limits, budget)?,
        ))
    }

    /// Exact checked dot product.
    pub fn dot(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        let xx = self.x.mul(&rhs.x, limits, budget)?;
        let yy = self.y.mul(&rhs.y, limits, budget)?;
        xx.add(&yy, limits, budget)
    }

    /// Exact checked two-dimensional cross product.
    pub fn cross(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        let xy = self.x.mul(&rhs.y, limits, budget)?;
        let yx = self.y.mul(&rhs.x, limits, budget)?;
        xy.sub(&yx, limits, budget)
    }

    /// Exact checked squared Euclidean norm.
    pub fn norm_sq(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        self.dot(self, limits, budget)
    }

    /// Exact checked `L1` norm `|x| + |y|`.
    pub fn l1_norm(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        let ax = abs_checked(&self.x, limits, budget)?;
        let ay = abs_checked(&self.y, limits, budget)?;
        ax.add(&ay, limits, budget)
    }

    /// Exact lexicographic ordering by `x`, then `y`.
    ///
    /// # Errors
    /// Returns [`ScalarError::NumericLimit`] on a preflight or canonical bit
    /// breach, or [`ScalarError::BudgetExhausted`] when the comparison cannot
    /// be charged.
    pub fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match self.x.cmp_checked(&rhs.x, limits, budget)? {
            Ordering::Equal => self.y.cmp_checked(&rhs.y, limits, budget),
            other => Ok(other),
        }
    }
}

/// Exact absolute value of a checked scalar.
pub(crate) fn abs_checked(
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

/// Deterministic insertion sort using a fallible exact comparator.
///
/// This avoids panicking on comparison failures that `slice::sort_by` would
/// hide, and keeps input order deterministic for equal keys.
pub(crate) fn checked_sort<T, F>(items: &mut [T], mut compare: F) -> Result<(), ScalarError>
where
    F: FnMut(&T, &T) -> Result<Ordering, ScalarError>,
{
    for index in 1..items.len() {
        let mut cursor = index;
        while cursor > 0 && compare(&items[cursor - 1], &items[cursor])? == Ordering::Greater {
            items.swap(cursor - 1, cursor);
            cursor -= 1;
        }
    }
    Ok(())
}

/// Strictly convex, canonically oriented CCW polygon.
///
/// The stored vertices have no duplicates, positive signed area, strictly
/// positive turn at every directed edge, and begin at the lexicographically
/// smallest `(x, y)` vertex.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct ConvexPolygon {
    vertices: Vec<Point2>,
}

impl ConvexPolygon {
    /// Validate and canonicalize a polygon vertex list.
    ///
    /// Counter-clockwise winding is required; clockwise winding is accepted
    /// only via explicit canonical reversal. Duplicate vertices, repeated
    /// first/last vertices, zero area, zero-length edges, collinear triples,
    /// and nonconvex order are rejected.
    ///
    /// # Errors
    /// * [`ModelError::InvalidPolygon`] for geometrically invalid input.
    /// * [`ModelError::InputLimit`] when vertex count or scalar limits are
    ///   exceeded.
    /// * [`ModelError::MixedFrameOrUnits`] never; other errors map from
    ///   [`ScalarError`].
    pub fn new(
        mut vertices: Vec<Point2>,
        model: &ModelLimits,
        numeric: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if vertices.len() < 3 {
            return Err(ModelError::InvalidPolygon);
        }
        if vertices.len() > model.max_vertices_per_polygon {
            return Err(ModelError::InputLimit);
        }
        if vertices.first() == vertices.last() {
            return Err(ModelError::InvalidPolygon);
        }
        for i in 0..vertices.len() {
            for j in (i + 1)..vertices.len() {
                if vertices[i] == vertices[j] {
                    return Err(ModelError::InvalidPolygon);
                }
            }
        }

        let signed_area_twice = twice_signed_area(&vertices, numeric, budget)?;
        match signed_area_twice.cmp_checked(&Rational::zero(), numeric, budget)? {
            Ordering::Equal => return Err(ModelError::InvalidPolygon),
            Ordering::Less => vertices.reverse(),
            Ordering::Greater => {}
        }

        let count = vertices.len();
        for i in 0..count {
            let a = &vertices[i];
            let b = &vertices[(i + 1) % count];
            for (j, vertex) in vertices.iter().enumerate() {
                if j == i || j == (i + 1) % count {
                    continue;
                }
                if orientation(a, b, vertex, numeric, budget)? != Ordering::Greater {
                    return Err(ModelError::InvalidPolygon);
                }
            }
        }

        let mut min_index = 0;
        for i in 1..count {
            if vertices[i].cmp_checked(&vertices[min_index], numeric, budget)? == Ordering::Less {
                min_index = i;
            }
        }
        vertices.rotate_left(min_index);
        Ok(Self { vertices })
    }

    /// Canonical CCW vertex sequence.
    #[must_use]
    pub fn vertices(&self) -> &[Point2] {
        &self.vertices
    }

    /// Rotate an already-validated transformed CCW polygon to its canonical start.
    pub(crate) fn from_world(
        mut vertices: Vec<Point2>,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ScalarError> {
        let mut min_index = 0;
        for i in 1..vertices.len() {
            if vertices[i].cmp_checked(&vertices[min_index], limits, budget)? == Ordering::Less {
                min_index = i;
            }
        }
        vertices.rotate_left(min_index);
        Ok(Self { vertices })
    }

    /// Exact lexicographic comparison of canonical vertex sequences.
    pub fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        let n = self.vertices.len().min(rhs.vertices.len());
        for i in 0..n {
            match self.vertices[i].cmp_checked(&rhs.vertices[i], limits, budget)? {
                Ordering::Equal => {}
                other => return Ok(other),
            }
        }
        Ok(self.vertices.len().cmp(&rhs.vertices.len()))
    }
}

fn twice_signed_area(
    vertices: &[Point2],
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, ScalarError> {
    budget
        .charge(BudgetCounter::DistancePrimitiveTests)
        .map_err(ScalarError::from)?;
    let mut sum = Rational::zero();
    for i in 0..vertices.len() {
        let term = vertices[i].cross(&vertices[(i + 1) % vertices.len()], limits, budget)?;
        sum = sum.add(&term, limits, budget)?;
    }
    Ok(sum)
}

/// Compact convex core of one part: a single point or a strictly convex polygon.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub enum ConvexCore {
    /// Single point core; requires strictly positive part radius.
    Point(Point2),
    /// Strictly convex polygon core; radius may be zero.
    Polygon(ConvexPolygon),
}

impl ConvexCore {
    /// Canonical ordering by core kind, then geometry.
    pub fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match (self, rhs) {
            (Self::Point(a), Self::Point(b)) => a.cmp_checked(b, limits, budget),
            (Self::Polygon(a), Self::Polygon(b)) => a.cmp_checked(b, limits, budget),
            (Self::Point(_), Self::Polygon(_)) => Ok(Ordering::Less),
            (Self::Polygon(_), Self::Point(_)) => Ok(Ordering::Greater),
        }
    }

    /// Conservative bound `R_K = max(|x| + |y|)` over the core point or vertices.
    ///
    /// This L1 radius bounds the Euclidean distance from the body-local origin
    /// and includes any local offset of a point core.
    pub fn r_k(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        match self {
            Self::Point(p) => p.l1_norm(limits, budget),
            Self::Polygon(poly) => {
                let mut max = Rational::zero();
                for vertex in poly.vertices() {
                    let bound = vertex.l1_norm(limits, budget)?;
                    if bound.cmp_checked(&max, limits, budget)? == Ordering::Greater {
                        max = bound;
                    }
                }
                Ok(max)
            }
        }
    }
}

/// One part of a rigid footprint: a convex core plus a nonnegative disk radius.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Part {
    core: ConvexCore,
    radius: Rational,
}

impl Part {
    /// Validate a part and its dilation radius.
    ///
    /// # Errors
    /// * [`ModelError::InvalidRadius`] for negative radius or a point core with
    ///   zero radius.
    /// * [`ModelError::InputLimit`] on scalar limit or budget exhaustion.
    pub fn new(
        core: ConvexCore,
        radius: Rational,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if radius.cmp_checked(&Rational::zero(), limits, budget)? == Ordering::Less {
            return Err(ModelError::InvalidRadius);
        }
        if matches!(core, ConvexCore::Point(_))
            && radius.cmp_checked(&Rational::zero(), limits, budget)? == Ordering::Equal
        {
            return Err(ModelError::InvalidRadius);
        }
        Ok(Self { core, radius })
    }

    /// Validated convex core.
    #[must_use]
    pub fn core(&self) -> &ConvexCore {
        &self.core
    }

    /// Nominal disk dilation radius of this part.
    #[must_use]
    pub fn radius(&self) -> &Rational {
        &self.radius
    }

    /// Conservative L1 core bound `R_K` for this part.
    pub fn r_k(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        self.core.r_k(limits, budget)
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        match self.core.cmp_checked(&rhs.core, limits, budget)? {
            Ordering::Equal => self.radius.cmp_checked(&rhs.radius, limits, budget),
            other => Ok(other),
        }
    }
}

/// Canonical, nonempty union of validated parts fixed to one local frame.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct Footprint {
    parts: Vec<Part>,
}

impl Footprint {
    /// Sort and validate parts, rejecting identical duplicate parts.
    ///
    /// Overlapping but distinct parts are allowed; the footprint is their
    /// union, never replaced by a convex hull.
    ///
    /// # Errors
    /// * [`ModelError::UnsupportedModel`] for empty parts or duplicate parts.
    /// * [`ModelError::InputLimit`] if the part count exceeds
    ///   [`ModelLimits::max_parts`] or arithmetic limits fail.
    pub fn from_parts(
        mut parts: Vec<Part>,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if parts.is_empty() {
            return Err(ModelError::UnsupportedModel);
        }
        if parts.len() > model.max_parts {
            return Err(ModelError::InputLimit);
        }
        checked_sort(&mut parts, |a, b| a.cmp_checked(b, limits, budget))?;
        for pair in parts.windows(2) {
            if pair[0] == pair[1] {
                return Err(ModelError::UnsupportedModel);
            }
        }
        Ok(Self { parts })
    }

    /// Construct a single circular part with strictly positive radius.
    ///
    /// # Errors
    /// Returns [`ModelError::InvalidRadius`] if `radius <= 0`, or the
    /// validation errors of [`Footprint::from_parts`].
    pub fn circle(
        center: Point2,
        radius: Rational,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        let part = Part::new(ConvexCore::Point(center), radius, limits, budget)?;
        Self::from_parts(alloc::vec![part], model, limits, budget)
    }

    /// Construct an axis-aligned rectangle `[min.x, max.x] x [min.y, max.y]`.
    ///
    /// Both dimensions must be strictly positive.
    ///
    /// # Errors
    /// * [`ModelError::InvalidPolygon`] if either dimension is nonpositive.
    /// * The validation errors of [`ConvexPolygon::new`] and
    ///   [`Footprint::from_parts`].
    pub fn rectangle(
        min: &Point2,
        max: &Point2,
        model: &ModelLimits,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, ModelError> {
        if min.x.cmp_checked(&max.x, limits, budget)? != Ordering::Less
            || min.y.cmp_checked(&max.y, limits, budget)? != Ordering::Less
        {
            return Err(ModelError::InvalidPolygon);
        }
        let vertices = alloc::vec![
            Point2::new(min.x.clone(), min.y.clone()),
            Point2::new(max.x.clone(), min.y.clone()),
            Point2::new(max.x.clone(), max.y.clone()),
            Point2::new(min.x.clone(), max.y.clone()),
        ];
        let polygon = ConvexPolygon::new(vertices, model, limits, budget)?;
        let part = Part::new(
            ConvexCore::Polygon(polygon),
            Rational::zero(),
            limits,
            budget,
        )?;
        Self::from_parts(alloc::vec![part], model, limits, budget)
    }

    /// Canonical parts in sorted order.
    #[must_use]
    pub fn parts(&self) -> &[Part] {
        &self.parts
    }

    /// Conservative L1 core bound over all parts.
    pub fn r_k(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ScalarError> {
        let mut max = Rational::zero();
        for part in &self.parts {
            let bound = part.r_k(limits, budget)?;
            if bound.cmp_checked(&max, limits, budget)? == Ordering::Greater {
                max = bound;
            }
        }
        Ok(max)
    }

    pub(crate) fn cmp_checked(
        &self,
        rhs: &Self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Ordering, ScalarError> {
        let n = self.parts.len().min(rhs.parts.len());
        for i in 0..n {
            match self.parts[i].cmp_checked(&rhs.parts[i], limits, budget)? {
                Ordering::Equal => {}
                other => return Ok(other),
            }
        }
        Ok(self.parts.len().cmp(&rhs.parts.len()))
    }
}
