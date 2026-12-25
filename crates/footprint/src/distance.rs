// Rust guideline compliant 2026-12-25
//! Exact static distance and conflict predicates for placed convex parts.
//!
//! Every primitive is exact rational arithmetic with bounded intermediates and
//! explicit work charges. There is no hidden tolerance: two inflated parts
//! conflict iff `D2 <= (rho_a + rho_b)^2`, including touching. When cores are
//! disjoint, the witness is the closest core-point pair; when cores intersect
//! or touch, it is a valid common core point. Only inflated disks touching
//! never yields a fabricated common-core witness.

use crate::diagnostics::{BudgetCounter, QueryError, ScalarError, UnknownReason, WorkBudget};
use crate::pose::{PlacedFootprint, PlacedPart};
use crate::scalar::{NumericLimits, Rational};
use crate::shape::{ConvexCore, ConvexPolygon, Point2};
use alloc::boxed::Box;
use core::cmp::Ordering;

/// A pair of world-space core points witnessing a static distance.
///
/// For separated cores, `a` and `b` are the closest points on the two cores.
/// For intersecting or touching cores, `a == b` is a common point of both
/// cores (not a boundary point of the inflated disks).
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct ClosestPair {
    /// Witness point on (or in) the first core or on the first side of a pair.
    pub a: Point2,
    /// Witness point on (or in) the second core or on the second side of a pair.
    pub b: Point2,
}

/// Exact classification of two convex cores dilated by `rho_a` and `rho_b`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StaticRelation {
    /// Strictly separated inflated sets: `D2 > (rho_a + rho_b)^2`.
    Separated {
        /// Exact squared distance between the closest core points.
        distance_sq_core: Rational,
        /// Sum of the two effective part radii.
        radius_sum: Rational,
        /// Closest core-point pair.
        witness: ClosestPair,
    },
    /// Touching or overlapping inflated sets: `D2 <= (rho_a + rho_b)^2`.
    ContactOrOverlap {
        /// Exact squared distance between the closest core points.
        distance_sq_core: Rational,
        /// Sum of the two effective part radii.
        radius_sum: Rational,
        /// Closest core-point pair, or a common core point when cores intersect.
        witness: ClosestPair,
    },
}

impl StaticRelation {
    /// True when the modeled inflated parts are strictly disjoint.
    #[must_use]
    pub fn is_separated(&self) -> bool {
        matches!(self, Self::Separated { .. })
    }

    /// True when the modeled inflated parts touch or overlap.
    #[must_use]
    pub fn is_contact_or_overlap(&self) -> bool {
        matches!(self, Self::ContactOrOverlap { .. })
    }

    /// Exact squared core distance of this classification.
    #[must_use]
    pub fn distance_sq_core(&self) -> &Rational {
        match self {
            Self::Separated {
                distance_sq_core, ..
            }
            | Self::ContactOrOverlap {
                distance_sq_core, ..
            } => distance_sq_core,
        }
    }

    /// Sum of the two effective part radii.
    #[must_use]
    pub fn radius_sum(&self) -> &Rational {
        match self {
            Self::Separated { radius_sum, .. } | Self::ContactOrOverlap { radius_sum, .. } => {
                radius_sum
            }
        }
    }

    /// Witness core-point pair.
    #[must_use]
    pub fn witness(&self) -> &ClosestPair {
        match self {
            Self::Separated { witness, .. } | Self::ContactOrOverlap { witness, .. } => witness,
        }
    }
}

/// Result of a static relation query: exact classification or an explicit unknown.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StaticOutcome {
    /// Classification completed within numeric and work limits.
    ///
    /// Boxed to keep the outcome small in `no_std` use, since a relation holds
    /// multiple exact rationals and a witness pair.
    Classified(Box<StaticRelation>),
    /// Numeric or work limits prevented a sound classification.
    Undetermined {
        /// Why the classification could not be completed.
        reason: UnknownReason,
    },
}

impl StaticOutcome {
    /// Exact classification, if available.
    #[must_use]
    pub fn relation(&self) -> Option<&StaticRelation> {
        match self {
            Self::Classified(relation) => Some(relation.as_ref()),
            Self::Undetermined { .. } => None,
        }
    }

    /// True when the inflated sets touch or overlap.
    #[must_use]
    pub fn is_contact_or_overlap(&self) -> bool {
        matches!(self, Self::Classified(relation) if relation.is_contact_or_overlap())
    }

    /// True when the inflated sets are strictly disjoint.
    #[must_use]
    pub fn is_separated(&self) -> bool {
        matches!(self, Self::Classified(relation) if relation.is_separated())
    }

    /// Unknown reason, if the classification was not completed.
    #[must_use]
    pub fn unknown_reason(&self) -> Option<UnknownReason> {
        match self {
            Self::Classified(_) => None,
            Self::Undetermined { reason } => Some(*reason),
        }
    }
}

/// Exact orientation of directed edge `a -> b` relative to point `c`.
///
/// `Greater` means strictly left (counter-clockwise), `Equal` means collinear.
/// Charges one `distance_primitive_tests` unit before computing the cross
/// product.
pub fn orientation(
    a: &Point2,
    b: &Point2,
    c: &Point2,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Ordering, ScalarError> {
    budget.charge(BudgetCounter::DistancePrimitiveTests)?;
    let ab = b.sub(a, limits, budget)?;
    let ac = c.sub(a, limits, budget)?;
    let cross = ab.cross(&ac, limits, budget)?;
    if cross.is_zero() {
        Ok(Ordering::Equal)
    } else if cross.is_negative() {
        Ok(Ordering::Less)
    } else {
        Ok(Ordering::Greater)
    }
}

/// Exact inclusive point-in-convex-polygon predicate for a CCW polygon.
///
/// The point is inside or on the boundary iff it is on the left of or on every
/// directed edge. One `distance_primitive_tests` unit is charged per edge.
pub fn point_in_convex_polygon_inclusive(
    p: &Point2,
    poly: &ConvexPolygon,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<bool, ScalarError> {
    let vertices = poly.vertices();
    let count = vertices.len();
    for i in 0..count {
        if orientation(&vertices[i], &vertices[(i + 1) % count], p, limits, budget)?
            == Ordering::Less
        {
            return Ok(false);
        }
    }
    Ok(true)
}

fn on_segment(
    p: &Point2,
    a: &Point2,
    b: &Point2,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<bool, ScalarError> {
    if orientation(a, b, p, limits, budget)? != Ordering::Equal {
        return Ok(false);
    }
    let x_low = a.x.min_checked(&b.x, limits, budget)?;
    let x_high = a.x.max_checked(&b.x, limits, budget)?;
    let y_low = a.y.min_checked(&b.y, limits, budget)?;
    let y_high = a.y.max_checked(&b.y, limits, budget)?;
    Ok(p.x.cmp_checked(x_low, limits, budget)? != Ordering::Less
        && p.x.cmp_checked(x_high, limits, budget)? != Ordering::Greater
        && p.y.cmp_checked(y_low, limits, budget)? != Ordering::Less
        && p.y.cmp_checked(y_high, limits, budget)? != Ordering::Greater)
}

/// Exact inclusive segment intersection, including endpoints and collinear overlap.
///
/// For collinear overlapping segments, the lexicographically smallest point of
/// the overlap is returned. For a proper crossing, the exact rational
/// intersection point is returned.
pub fn segment_intersection(
    first_start: &Point2,
    first_end: &Point2,
    second_start: &Point2,
    second_end: &Point2,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Option<Point2>, ScalarError> {
    let o1 = orientation(first_start, first_end, second_start, limits, budget)?;
    let o2 = orientation(first_start, first_end, second_end, limits, budget)?;
    let o3 = orientation(second_start, second_end, first_start, limits, budget)?;
    let o4 = orientation(second_start, second_end, first_end, limits, budget)?;

    if o1 == Ordering::Equal && o2 == Ordering::Equal {
        budget.charge(BudgetCounter::DistancePrimitiveTests)?;
        let mut best: Option<Point2> = None;
        for point in [first_start, first_end, second_start, second_end] {
            if on_segment(point, first_start, first_end, limits, budget)?
                && on_segment(point, second_start, second_end, limits, budget)?
            {
                let smaller = match &best {
                    Some(current) => point.cmp_checked(current, limits, budget)? == Ordering::Less,
                    None => true,
                };
                if smaller {
                    best = Some(point.clone());
                }
            }
        }
        return Ok(best);
    }
    for (point, on_line, seg_start, seg_end) in [
        (second_start, o1, first_start, first_end),
        (second_end, o2, first_start, first_end),
        (first_start, o3, second_start, second_end),
        (first_end, o4, second_start, second_end),
    ] {
        if on_line == Ordering::Equal && on_segment(point, seg_start, seg_end, limits, budget)? {
            budget.charge(BudgetCounter::DistancePrimitiveTests)?;
            return Ok(Some(point.clone()));
        }
    }
    if (o1 == Ordering::Greater) != (o2 == Ordering::Greater)
        && (o3 == Ordering::Greater) != (o4 == Ordering::Greater)
    {
        budget.charge(BudgetCounter::DistancePrimitiveTests)?;
        let first_dir = first_end.sub(first_start, limits, budget)?;
        let second_dir = second_end.sub(second_start, limits, budget)?;
        let denom = first_dir.cross(&second_dir, limits, budget)?;
        if denom.is_zero() {
            return Err(ScalarError::InvalidRational);
        }
        let offset_start = second_start.sub(first_start, limits, budget)?;
        let param = offset_start
            .cross(&second_dir, limits, budget)?
            .div(&denom, limits, budget)?;
        let offset = first_dir.scale(&param, limits, budget)?;
        return Ok(Some(first_start.add(&offset, limits, budget)?));
    }
    Ok(None)
}

/// Exact squared distance from a point to a segment and the closest segment point.
///
/// The scalar `lambda = dot(P - A, B - A) / dot(B - A, B - A)` is clamped to
/// `[0, 1]` by exact comparison. A zero-length segment is rejected defensively.
pub fn point_segment_distance_sq(
    p: &Point2,
    a: &Point2,
    b: &Point2,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Point2), ScalarError> {
    budget.charge(BudgetCounter::DistancePrimitiveTests)?;
    let w = b.sub(a, limits, budget)?;
    let w_sq = w.dot(&w, limits, budget)?;
    if w_sq.is_zero() {
        return Err(ScalarError::InvalidRational);
    }
    let pa = p.sub(a, limits, budget)?;
    let lambda = pa.dot(&w, limits, budget)?.div(&w_sq, limits, budget)?;
    let zero = Rational::zero();
    let one = Rational::one();
    let clamped = if lambda.cmp_checked(&zero, limits, budget)? == Ordering::Less {
        zero
    } else if lambda.cmp_checked(&one, limits, budget)? == Ordering::Greater {
        one
    } else {
        lambda
    };
    let closest = a.add(&w.scale(&clamped, limits, budget)?, limits, budget)?;
    let diff = p.sub(&closest, limits, budget)?;
    Ok((diff.norm_sq(limits, budget)?, closest))
}

/// Exact squared minimum distance between two convex cores and a closest pair.
///
/// Deterministic tie-breaking follows canonical vertex and edge order: vertex
/// containment checks, then edge intersections, then vertex-to-edge distances
/// from the first core, then from the second core. First minimum wins ties.
pub fn core_distance_sq(
    a: &ConvexCore,
    b: &ConvexCore,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, ClosestPair), ScalarError> {
    match (a, b) {
        (ConvexCore::Point(p), ConvexCore::Point(q)) => {
            budget.charge(BudgetCounter::DistancePrimitiveTests)?;
            let diff = p.sub(q, limits, budget)?;
            Ok((
                diff.norm_sq(limits, budget)?,
                ClosestPair {
                    a: p.clone(),
                    b: q.clone(),
                },
            ))
        }
        (ConvexCore::Point(p), ConvexCore::Polygon(poly)) => {
            if point_in_convex_polygon_inclusive(p, poly, limits, budget)? {
                return Ok((
                    Rational::zero(),
                    ClosestPair {
                        a: p.clone(),
                        b: p.clone(),
                    },
                ));
            }
            let (d2, on_poly) = polygon_point_min_distance(poly, p, limits, budget)?;
            Ok((
                d2,
                ClosestPair {
                    a: p.clone(),
                    b: on_poly,
                },
            ))
        }
        (ConvexCore::Polygon(poly), ConvexCore::Point(p)) => {
            if point_in_convex_polygon_inclusive(p, poly, limits, budget)? {
                return Ok((
                    Rational::zero(),
                    ClosestPair {
                        a: p.clone(),
                        b: p.clone(),
                    },
                ));
            }
            let (d2, on_poly) = polygon_point_min_distance(poly, p, limits, budget)?;
            Ok((
                d2,
                ClosestPair {
                    a: on_poly,
                    b: p.clone(),
                },
            ))
        }
        (ConvexCore::Polygon(poly_a), ConvexCore::Polygon(poly_b)) => {
            polygon_polygon_distance(poly_a, poly_b, limits, budget)
        }
    }
}

fn polygon_point_min_distance(
    poly: &ConvexPolygon,
    p: &Point2,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Point2), ScalarError> {
    let vertices = poly.vertices();
    let count = vertices.len();
    let mut best: Option<(Rational, Point2)> = None;
    for i in 0..count {
        let (d2, closest) =
            point_segment_distance_sq(p, &vertices[i], &vertices[(i + 1) % count], limits, budget)?;
        let better = match &best {
            Some((current, _)) => d2.cmp_checked(current, limits, budget)? == Ordering::Less,
            None => true,
        };
        if better {
            best = Some((d2, closest));
        }
    }
    best.ok_or(ScalarError::InvalidRational)
}

fn polygon_polygon_distance(
    poly_a: &ConvexPolygon,
    poly_b: &ConvexPolygon,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, ClosestPair), ScalarError> {
    let a = poly_a.vertices();
    let b = poly_b.vertices();
    for vertex in a {
        if point_in_convex_polygon_inclusive(vertex, poly_b, limits, budget)? {
            return Ok((
                Rational::zero(),
                ClosestPair {
                    a: vertex.clone(),
                    b: vertex.clone(),
                },
            ));
        }
    }
    for vertex in b {
        if point_in_convex_polygon_inclusive(vertex, poly_a, limits, budget)? {
            return Ok((
                Rational::zero(),
                ClosestPair {
                    a: vertex.clone(),
                    b: vertex.clone(),
                },
            ));
        }
    }
    for i in 0..a.len() {
        let (a0, a1) = (&a[i], &a[(i + 1) % a.len()]);
        for j in 0..b.len() {
            let (b0, b1) = (&b[j], &b[(j + 1) % b.len()]);
            if let Some(point) = segment_intersection(a0, a1, b0, b1, limits, budget)? {
                return Ok((
                    Rational::zero(),
                    ClosestPair {
                        a: point.clone(),
                        b: point,
                    },
                ));
            }
        }
    }

    let mut best: Option<(Rational, ClosestPair)> = None;
    for vertex in a {
        for j in 0..b.len() {
            let (d2, closest) =
                point_segment_distance_sq(vertex, &b[j], &b[(j + 1) % b.len()], limits, budget)?;
            let better = match &best {
                Some((current, _)) => d2.cmp_checked(current, limits, budget)? == Ordering::Less,
                None => true,
            };
            if better {
                best = Some((
                    d2,
                    ClosestPair {
                        a: vertex.clone(),
                        b: closest,
                    },
                ));
            }
        }
    }
    for vertex in b {
        for i in 0..a.len() {
            let (d2, closest) =
                point_segment_distance_sq(vertex, &a[i], &a[(i + 1) % a.len()], limits, budget)?;
            let better = match &best {
                Some((current, _)) => d2.cmp_checked(current, limits, budget)? == Ordering::Less,
                None => true,
            };
            if better {
                best = Some((
                    d2,
                    ClosestPair {
                        a: closest,
                        b: vertex.clone(),
                    },
                ));
            }
        }
    }
    best.ok_or(ScalarError::InvalidRational)
}

/// Exact static relation between two placed footprints in caller order.
///
/// The pair is canonicalized by exact structural content before evaluation, so
/// reversing the arguments preserves classification and swaps witness roles.
/// Multi-part footprints are checked part by part; the first canonical
/// conflicting part pair wins, otherwise the smallest exact core `D2` pair is
/// reported as the separation diagnostic.
///
/// # Errors
/// Returns [`QueryError::InternalInvariantViolation`] if validated input
/// geometry fails an internal invariant.
pub fn static_relation(
    a: &PlacedFootprint,
    b: &PlacedFootprint,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<StaticOutcome, QueryError> {
    match a.cmp_checked(b, limits, budget) {
        Ok(Ordering::Greater) => static_relation_ordered(b, a, limits, budget).map(swap_outcome),
        Ok(_) => static_relation_ordered(a, b, limits, budget),
        Err(err) => scalar_outcome(err),
    }
}

/// Exact static relation between two placed footprints with distinct occupancy IDs.
///
/// The pair is canonicalized by ascending occupancy ID, and witness roles are
/// mapped back to the caller's `(id_a, a)` and `(id_b, b)` order.
///
/// # Errors
/// * [`QueryError::InvalidQuery`] when `id_a == id_b`.
/// * [`QueryError::InternalInvariantViolation`] on an internal geometry failure.
pub fn static_relation_with_ids(
    id_a: u64,
    a: &PlacedFootprint,
    id_b: u64,
    b: &PlacedFootprint,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<StaticOutcome, QueryError> {
    if id_a == id_b {
        return Err(QueryError::InvalidQuery);
    }
    if id_a < id_b {
        static_relation_ordered(a, b, limits, budget)
    } else {
        static_relation_ordered(b, a, limits, budget).map(swap_outcome)
    }
}

fn static_relation_ordered(
    first: &PlacedFootprint,
    second: &PlacedFootprint,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<StaticOutcome, QueryError> {
    let placements_a = match first.part_placements(limits, budget) {
        Ok(p) => p,
        Err(err) => return scalar_outcome(err),
    };
    let placements_b = match second.part_placements(limits, budget) {
        Ok(p) => p,
        Err(err) => return scalar_outcome(err),
    };
    let mut best_separated: Option<(Rational, Rational, ClosestPair)> = None;

    for pa in &placements_a {
        for pb in &placements_b {
            if let Err(err) = budget.charge(BudgetCounter::PartPairStaticCalls) {
                return Ok(undetermined(err.into()));
            }
            match classify_part_pair(pa, pb, limits, budget) {
                Ok(PartPairClassification::Conflict(relation)) => {
                    return Ok(StaticOutcome::Classified(Box::new(relation)));
                }
                Ok(PartPairClassification::Separated {
                    distance_sq_core,
                    radius_sum,
                    witness,
                }) => {
                    let better = match &best_separated {
                        Some((current, _, _)) => {
                            match distance_sq_core.cmp_checked(current, limits, budget) {
                                Ok(order) => order == Ordering::Less,
                                Err(err) => return scalar_outcome(err),
                            }
                        }
                        None => true,
                    };
                    if better {
                        best_separated = Some((distance_sq_core, radius_sum, witness));
                    }
                }
                Err(err) => return scalar_outcome(err),
            }
        }
    }
    match best_separated {
        Some((distance_sq_core, radius_sum, witness)) => Ok(StaticOutcome::Classified(Box::new(
            StaticRelation::Separated {
                distance_sq_core,
                radius_sum,
                witness,
            },
        ))),
        None => Err(QueryError::InternalInvariantViolation),
    }
}

enum PartPairClassification {
    Conflict(StaticRelation),
    Separated {
        distance_sq_core: Rational,
        radius_sum: Rational,
        witness: ClosestPair,
    },
}

fn classify_part_pair(
    pa: &PlacedPart,
    pb: &PlacedPart,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<PartPairClassification, ScalarError> {
    let rho_sum = pa.rho().add(pb.rho(), limits, budget)?;
    let rho_sq = rho_sum.mul(&rho_sum, limits, budget)?;
    let (d2, witness) = core_distance_sq(pa.core(), pb.core(), limits, budget)?;
    match d2.cmp_checked(&rho_sq, limits, budget)? {
        Ordering::Greater => Ok(PartPairClassification::Separated {
            distance_sq_core: d2,
            radius_sum: rho_sum,
            witness,
        }),
        Ordering::Equal | Ordering::Less => Ok(PartPairClassification::Conflict(
            StaticRelation::ContactOrOverlap {
                distance_sq_core: d2,
                radius_sum: rho_sum,
                witness,
            },
        )),
    }
}

fn swap_outcome(outcome: StaticOutcome) -> StaticOutcome {
    match outcome {
        StaticOutcome::Classified(relation) => {
            StaticOutcome::Classified(Box::new(match *relation {
                StaticRelation::Separated {
                    distance_sq_core,
                    radius_sum,
                    witness,
                } => StaticRelation::Separated {
                    distance_sq_core,
                    radius_sum,
                    witness: swap_pair(witness),
                },
                StaticRelation::ContactOrOverlap {
                    distance_sq_core,
                    radius_sum,
                    witness,
                } => StaticRelation::ContactOrOverlap {
                    distance_sq_core,
                    radius_sum,
                    witness: swap_pair(witness),
                },
            }))
        }
        StaticOutcome::Undetermined { .. } => outcome,
    }
}

fn swap_pair(pair: ClosestPair) -> ClosestPair {
    ClosestPair {
        a: pair.b,
        b: pair.a,
    }
}

fn undetermined(err: ScalarError) -> StaticOutcome {
    StaticOutcome::Undetermined {
        reason: match err {
            ScalarError::BudgetExhausted => UnknownReason::BudgetExhausted,
            ScalarError::NumericLimit
            | ScalarError::InvalidRational
            | ScalarError::InvalidWindow => UnknownReason::NumericLimit,
        },
    }
}

fn scalar_outcome(err: ScalarError) -> Result<StaticOutcome, QueryError> {
    match err {
        ScalarError::BudgetExhausted | ScalarError::NumericLimit => Ok(undetermined(err)),
        ScalarError::InvalidRational | ScalarError::InvalidWindow => {
            Err(QueryError::InternalInvariantViolation)
        }
    }
}
