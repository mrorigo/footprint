//! Independent exact static oracle: SAT separating axes, brute-force segment
//! distances, and analytical circle checks. Uses `num-rational` directly and
//! never calls `footprint::distance` optimized primitives to derive truth.

use footprint::{
    BudgetCounters, BudgetLimits, ConvexCore, ConvexPolygon, Footprint, ModelLimits, NumericLimits,
    Part, PlacedFootprint, Point2, Pose, StaticOutcome, Uncertainty, UnitRotation, WorkBudget,
    static_relation,
};
use num_bigint::BigInt;
use num_rational::BigRational;
use num_traits::{One, Signed, Zero};

type Q = BigRational;

fn q(n: i64) -> Q {
    BigRational::from_integer(BigInt::from(n))
}

fn qf(n: i64, d: i64) -> Q {
    BigRational::new(BigInt::from(n), BigInt::from(d))
}

#[derive(Clone, Debug, Eq, PartialEq)]
struct OP {
    x: Q,
    y: Q,
}

impl OP {
    fn sub(&self, other: &Self) -> Self {
        Self {
            x: &self.x - &other.x,
            y: &self.y - &other.y,
        }
    }

    fn dot(&self, other: &Self) -> Q {
        &self.x * &other.x + &self.y * &other.y
    }

    fn cross(&self, other: &Self) -> Q {
        &self.x * &other.y - &self.y * &other.x
    }

    fn norm_sq(&self) -> Q {
        self.dot(self)
    }
}

#[derive(Clone, Debug)]
enum OCore {
    Point(OP),
    Polygon(Vec<OP>),
}

#[derive(Clone, Debug)]
struct OPart {
    core: OCore,
    rho: Q,
}

fn q_abs(v: &Q) -> Q {
    if v.is_negative() { -v } else { v.clone() }
}

impl OCore {
    fn r_k(&self) -> Q {
        match self {
            Self::Point(p) => q_abs(&p.x) + q_abs(&p.y),
            Self::Polygon(verts) => verts
                .iter()
                .map(|v| q_abs(&v.x) + q_abs(&v.y))
                .max()
                .unwrap_or_else(Q::zero),
        }
    }
}

fn o_apply(pose: &(OP, (Q, Q)), p: &OP) -> OP {
    let (t, (c, s)) = pose;
    OP {
        x: c * &p.x - s * &p.y + &t.x,
        y: s * &p.x + c * &p.y + &t.y,
    }
}

fn o_point_in_polygon(p: &OP, verts: &[OP]) -> bool {
    for i in 0..verts.len() {
        let a = &verts[i];
        let b = &verts[(i + 1) % verts.len()];
        if b.sub(a).cross(&p.sub(a)) < Q::zero() {
            return false;
        }
    }
    true
}

fn o_sat_polygons(a: &[OP], b: &[OP]) -> bool {
    for (poly, origin) in [(a, &a[0]), (b, &b[0])] {
        for i in 0..poly.len() {
            let edge = poly[(i + 1) % poly.len()].sub(&poly[i]);
            let min_a = a.iter().map(|p| edge.cross(&p.sub(origin))).min().unwrap();
            let max_a = a.iter().map(|p| edge.cross(&p.sub(origin))).max().unwrap();
            let min_b = b.iter().map(|p| edge.cross(&p.sub(origin))).min().unwrap();
            let max_b = b.iter().map(|p| edge.cross(&p.sub(origin))).max().unwrap();
            if max_a < min_b || max_b < min_a {
                return false;
            }
        }
    }
    true
}

fn o_sat_polygon_circle(verts: &[OP], center: &OP, radius: &Q) -> bool {
    if o_point_in_polygon(center, verts) {
        return true;
    }
    let min_d2 = (0..verts.len())
        .map(|i| o_segment_distance_sq(center, &verts[i], &verts[(i + 1) % verts.len()]).0)
        .min()
        .unwrap();
    min_d2 <= (radius * radius)
}

fn o_cores_overlap(a: &OCore, b: &OCore, radius_a: &Q, radius_b: &Q) -> bool {
    match (a, b) {
        (OCore::Point(p), OCore::Point(r)) => {
            let rho = radius_a + radius_b;
            p.sub(r).norm_sq() <= (&rho * &rho)
        }
        (OCore::Polygon(verts), OCore::Point(p)) | (OCore::Point(p), OCore::Polygon(verts)) => {
            o_sat_polygon_circle(verts, p, &(radius_a + radius_b))
        }
        (OCore::Polygon(pa), OCore::Polygon(pb)) => {
            if radius_a.is_zero() && radius_b.is_zero() {
                o_sat_polygons(pa, pb)
            } else {
                o_core_distance_sq(a, b) <= (radius_a + radius_b) * (radius_a + radius_b)
            }
        }
    }
}

fn o_segment_distance_sq(p: &OP, a: &OP, b: &OP) -> (Q, OP) {
    let w = b.sub(a);
    let denom = w.norm_sq();
    if denom.is_zero() {
        return (p.sub(a).norm_sq(), a.clone());
    }
    let raw = p.sub(a).dot(&w) / &denom;
    let lambda = if raw < Q::zero() {
        Q::zero()
    } else if raw > Q::one() {
        Q::one()
    } else {
        raw
    };
    let closest = OP {
        x: &a.x + &w.x * &lambda,
        y: &a.y + &w.y * &lambda,
    };
    (p.sub(&closest).norm_sq(), closest)
}

fn o_core_distance_sq(a: &OCore, b: &OCore) -> Q {
    match (a, b) {
        (OCore::Point(p), OCore::Point(r)) => p.sub(r).norm_sq(),
        (OCore::Point(p), OCore::Polygon(verts)) => {
            if o_point_in_polygon(p, verts) {
                return Q::zero();
            }
            (0..verts.len())
                .map(|i| o_segment_distance_sq(p, &verts[i], &verts[(i + 1) % verts.len()]).0)
                .min()
                .unwrap()
        }
        (OCore::Polygon(verts), OCore::Point(p)) => {
            if o_point_in_polygon(p, verts) {
                return Q::zero();
            }
            (0..verts.len())
                .map(|i| o_segment_distance_sq(p, &verts[i], &verts[(i + 1) % verts.len()]).0)
                .min()
                .unwrap()
        }
        (OCore::Polygon(pa), OCore::Polygon(pb)) => {
            if o_sat_polygons(pa, pb) {
                return Q::zero();
            }
            let from_a = pa.iter().flat_map(|v| {
                (0..pb.len())
                    .map(move |j| o_segment_distance_sq(v, &pb[j], &pb[(j + 1) % pb.len()]).0)
            });
            let from_b = pb.iter().flat_map(|v| {
                (0..pa.len())
                    .map(move |j| o_segment_distance_sq(v, &pa[j], &pa[(j + 1) % pa.len()]).0)
            });
            from_a.chain(from_b).min().unwrap()
        }
    }
}

struct OBody {
    parts: Vec<OPart>,
}

impl OBody {
    fn oracle_conflict(&self, other: &Self) -> bool {
        self.parts.iter().any(|a| {
            other
                .parts
                .iter()
                .any(|b| o_cores_overlap(&a.core, &b.core, &a.rho, &b.rho))
        })
    }

    fn oracle_pair_data(&self, other: &Self) -> Vec<(Q, Q)> {
        self.parts
            .iter()
            .flat_map(|a| {
                other.parts.iter().map(move |b| {
                    (
                        o_core_distance_sq(&a.core, &b.core),
                        a.rho.clone() + b.rho.clone(),
                    )
                })
            })
            .collect()
    }

    fn oracle_witness_valid(&self, other: &Self, pair: &footprint::ClosestPair, d2: &Q) -> bool {
        let to_op = |p: &Point2| OP {
            x: Q::new(p.x.numer().clone(), p.x.denom().clone()),
            y: Q::new(p.y.numer().clone(), p.y.denom().clone()),
        };
        let a = to_op(&pair.a);
        let b = to_op(&pair.b);
        if a.sub(&b).norm_sq() != *d2 {
            return false;
        }
        let direct = self.parts.iter().any(|part| core_contains(&part.core, &a))
            && other.parts.iter().any(|part| core_contains(&part.core, &b));
        let swapped = other.parts.iter().any(|part| core_contains(&part.core, &a))
            && self.parts.iter().any(|part| core_contains(&part.core, &b));
        direct || swapped
    }
}

fn core_contains(core: &OCore, p: &OP) -> bool {
    match core {
        OCore::Point(center) => center == p,
        OCore::Polygon(verts) => o_point_in_polygon(p, verts),
    }
}

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn range(&mut self, low: i64, high: i64) -> i64 {
        let width = u64::try_from(i128::from(high) - i128::from(low) + 1).unwrap();
        i64::try_from(i128::from(low) + i128::from(self.next() % width)).unwrap()
    }
}

fn convex_hull(mut points: Vec<OP>) -> Vec<OP> {
    points.sort_by(|a, b| (&a.x, &a.y).cmp(&(&b.x, &b.y)));
    points.dedup();
    if points.len() < 3 {
        return Vec::new();
    }
    let cross = |o: &OP, a: &OP, b: &OP| a.sub(o).cross(&b.sub(o));
    let mut lower: Vec<OP> = Vec::new();
    for p in &points {
        while lower.len() >= 2
            && cross(&lower[lower.len() - 2], &lower[lower.len() - 1], p) <= Q::zero()
        {
            lower.pop();
        }
        lower.push(p.clone());
    }
    let mut upper: Vec<OP> = Vec::new();
    for p in points.iter().rev() {
        while upper.len() >= 2
            && cross(&upper[upper.len() - 2], &upper[upper.len() - 1], p) <= Q::zero()
        {
            upper.pop();
        }
        upper.push(p.clone());
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn random_convex_polygon(rng: &mut Rng) -> Vec<OP> {
    for _ in 0..64 {
        let samples = (0..9)
            .map(|_| OP {
                x: qf(rng.range(-6, 6), 2),
                y: qf(rng.range(-6, 6), 2),
            })
            .collect();
        let hull = convex_hull(samples);
        if hull.len() >= 3 && hull.len() <= 8 {
            return hull;
        }
    }
    panic!("hull generator failed")
}

fn to_domain_point(p: &OP, numeric: &NumericLimits, budget: &mut WorkBudget) -> Point2 {
    Point2::new(
        to_domain_rational(&p.x, numeric, budget),
        to_domain_rational(&p.y, numeric, budget),
    )
}

fn to_domain_rational(
    v: &Q,
    numeric: &NumericLimits,
    budget: &mut WorkBudget,
) -> footprint::Rational {
    footprint::Rational::new(v.numer().clone(), v.denom().clone(), numeric, budget).unwrap()
}

fn random_part(
    rng: &mut Rng,
    numeric: &NumericLimits,
    model: &ModelLimits,
    budget: &mut WorkBudget,
) -> (Part, OCore, Q, Q) {
    let is_polygon = rng.next() % 2 == 0;
    let nominal_radius = if is_polygon {
        match rng.next() % 3 {
            0 => Q::zero(),
            1 => qf(1, 10),
            _ => qf(1, 2),
        }
    } else {
        match rng.next() % 3 {
            0 => qf(1, 10),
            1 => qf(1, 2),
            _ => q(1),
        }
    };
    let (domain_core, local_core) = if is_polygon {
        let verts = random_convex_polygon(rng);
        let domain_verts = verts
            .iter()
            .map(|v| to_domain_point(v, numeric, budget))
            .collect();
        let poly = ConvexPolygon::new(domain_verts, model, numeric, budget).unwrap();
        (ConvexCore::Polygon(poly), OCore::Polygon(verts))
    } else {
        let center = OP {
            x: qf(rng.range(-6, 6), 2),
            y: qf(rng.range(-6, 6), 2),
        };
        (
            ConvexCore::Point(to_domain_point(&center, numeric, budget)),
            OCore::Point(center),
        )
    };
    let radius = to_domain_rational(&nominal_radius, numeric, budget);
    let part = Part::new(domain_core, radius, numeric, budget).unwrap();
    let r_k = local_core.r_k();
    (part, local_core, nominal_radius, r_k)
}

#[allow(clippy::too_many_lines)]
fn random_body(
    rng: &mut Rng,
    numeric: &NumericLimits,
    model: &ModelLimits,
    budget: &mut WorkBudget,
    pose: (OP, (Q, Q)),
    uncertainty: (Q, Q, Q),
) -> (footprint::PlacedFootprint, OBody) {
    let part_count = 1 + usize::try_from(rng.next() % 3).unwrap();
    let mut parts = Vec::new();
    let mut oracle_parts = Vec::new();
    for _ in 0..part_count {
        let (part, local_core, nominal_radius, r_k) = random_part(rng, numeric, model, budget);
        parts.push(part);
        let (e, alpha, c) = &uncertainty;
        let eff_angle = if *alpha > q(2) { q(2) } else { alpha.clone() };
        let rho = nominal_radius + e + c + r_k * eff_angle;
        let world_core = match local_core {
            OCore::Point(p) => OCore::Point(o_apply(&pose, &p)),
            OCore::Polygon(verts) => {
                OCore::Polygon(verts.iter().map(|p| o_apply(&pose, p)).collect())
            }
        };
        oracle_parts.push(OPart {
            core: world_core,
            rho,
        });
    }
    let (t, (c, s)) = pose;
    let domain_pose = Pose::new(
        to_domain_point(&t, numeric, budget),
        UnitRotation::new(
            to_domain_rational(&c, numeric, budget),
            to_domain_rational(&s, numeric, budget),
            numeric,
            budget,
        )
        .unwrap(),
    );
    let (e, alpha, c_margin) = uncertainty;
    let domain_uncertainty = Uncertainty::new(
        to_domain_rational(&e, numeric, budget),
        to_domain_rational(&alpha, numeric, budget),
        to_domain_rational(&c_margin, numeric, budget),
        numeric,
        budget,
    )
    .unwrap();
    let footprint = Footprint::from_parts(parts, model, numeric, budget).unwrap();
    let placed = PlacedFootprint::with_uncertainty(
        footprint,
        domain_pose,
        domain_uncertainty,
        numeric,
        budget,
    )
    .unwrap();
    (
        placed,
        OBody {
            parts: oracle_parts,
        },
    )
}

const ROTATIONS: [(i64, i64, i64); 8] = [
    (1, 0, 1),
    (0, 1, 1),
    (-1, 0, 1),
    (0, -1, 1),
    (3, 4, 5),
    (4, 3, 5),
    (-3, 4, 5),
    (-4, -3, 5),
];

fn random_pose(rng: &mut Rng) -> (OP, (Q, Q)) {
    let rot = ROTATIONS[usize::try_from(rng.next()).unwrap() % ROTATIONS.len()];
    (
        OP {
            x: qf(rng.range(-4, 4), 2),
            y: qf(rng.range(-4, 4), 2),
        },
        (qf(rot.0, rot.2), qf(rot.1, rot.2)),
    )
}

fn random_uncertainty(rng: &mut Rng) -> (Q, Q, Q) {
    (
        match rng.next() % 3 {
            0 => Q::zero(),
            1 => qf(1, 10),
            _ => qf(1, 4),
        },
        match rng.next() % 3 {
            0 => Q::zero(),
            1 => qf(1, 10),
            _ => q(3),
        },
        match rng.next() % 2 {
            0 => Q::zero(),
            _ => qf(1, 4),
        },
    )
}

#[test]
fn randomized_differential_against_independent_oracle() {
    let numeric = NumericLimits::default();
    let model = ModelLimits::default();
    let limits = BudgetLimits::default();
    let mut rng = Rng(0x5eed_1234_5678_9abc);
    let mut setup = WorkBudget::new(limits);

    for case in 0..300 {
        let pose_a = random_pose(&mut rng);
        let pose_b = random_pose(&mut rng);
        let unc_a = random_uncertainty(&mut rng);
        let unc_b = random_uncertainty(&mut rng);
        let (placed_a, oracle_a) =
            random_body(&mut rng, &numeric, &model, &mut setup, pose_a, unc_a);
        let (placed_b, oracle_b) =
            random_body(&mut rng, &numeric, &model, &mut setup, pose_b, unc_b);

        let expected_conflict = oracle_a.oracle_conflict(&oracle_b);
        let mut budget = WorkBudget::new(limits);
        let outcome = static_relation(&placed_a, &placed_b, &numeric, &mut budget).unwrap();
        let relation = match outcome {
            StaticOutcome::Classified(r) => r,
            StaticOutcome::Undetermined { reason } => {
                panic!("case {case}: unexpected unknown {reason:?}")
            }
        };
        assert_eq!(
            relation.is_contact_or_overlap(),
            expected_conflict,
            "case {case}: conflict disagreement with independent oracle"
        );
        let d2 = Q::new(
            relation.distance_sq_core().numer().clone(),
            relation.distance_sq_core().denom().clone(),
        );
        let rho_sum = Q::new(
            relation.radius_sum().numer().clone(),
            relation.radius_sum().denom().clone(),
        );
        let pairs = oracle_a.oracle_pair_data(&oracle_b);
        let matching_pair = pairs.iter().find(|pair| pair.0 == d2 && pair.1 == rho_sum);
        assert!(
            matching_pair.is_some(),
            "case {case}: reported (D2, rho) do not match any oracle part pair"
        );
        assert_eq!(
            d2 <= (&rho_sum * &rho_sum),
            expected_conflict,
            "case {case}: pair predicate disagreement"
        );
        if !expected_conflict {
            let expected_min_d2 = pairs.iter().map(|pair| pair.0.clone()).min().unwrap();
            assert_eq!(d2, expected_min_d2, "case {case}: minimum D2 disagreement");
        }
        assert!(
            oracle_a.oracle_witness_valid(&oracle_b, relation.witness(), &d2),
            "case {case}: witness invalid"
        );

        let mut zero_budget = WorkBudget::new(BudgetLimits::zero());
        let unknown = static_relation(&placed_a, &placed_b, &numeric, &mut zero_budget).unwrap();
        assert_eq!(
            unknown,
            StaticOutcome::Undetermined {
                reason: footprint::UnknownReason::BudgetExhausted
            }
        );
        assert_eq!(zero_budget.counters(), &BudgetCounters::default());
    }
}

#[test]
fn randomized_polygon_canonicalization_permutations() {
    let numeric = NumericLimits::default();
    let model = ModelLimits::default();
    let mut rng = Rng(0x1234_cafe_4321_beef);
    let mut budget = WorkBudget::new(BudgetLimits::default());

    for _ in 0..80 {
        let hull = random_convex_polygon(&mut rng);
        let source: Vec<Point2> = hull
            .iter()
            .map(|p| to_domain_point(p, &numeric, &mut budget))
            .collect();
        let canonical = ConvexPolygon::new(source.clone(), &model, &numeric, &mut budget).unwrap();

        for variant in 0..12 {
            let mut permuted = source.clone();
            let shift = usize::try_from(rng.next()).unwrap() % permuted.len();
            permuted.rotate_left(shift);
            if variant % 2 == 1 {
                permuted.reverse();
            }
            let other = ConvexPolygon::new(permuted, &model, &numeric, &mut budget).unwrap();
            assert_eq!(other, canonical);
            assert_eq!(
                canonical.vertices()[0],
                to_domain_point(&hull[0], &numeric, &mut budget)
            );
        }
    }
}

#[test]
fn analytical_circle_circle_and_sat_axes() {
    assert!(o_cores_overlap(
        &OCore::Point(OP { x: q(0), y: q(0) }),
        &OCore::Point(OP { x: q(2), y: q(0) }),
        &q(1),
        &q(1)
    ));
    assert!(!o_cores_overlap(
        &OCore::Point(OP { x: q(0), y: q(0) }),
        &OCore::Point(OP {
            x: qf(2001, 1000),
            y: q(0)
        }),
        &q(1),
        &q(1)
    ));
    let unit_square = vec![
        OP { x: q(0), y: q(0) },
        OP { x: q(2), y: q(0) },
        OP { x: q(2), y: q(2) },
        OP { x: q(0), y: q(2) },
    ];
    assert!(o_sat_polygons(&unit_square, &unit_square));
    assert!(o_sat_polygon_circle(
        &unit_square,
        &OP { x: q(1), y: q(1) },
        &qf(1, 10)
    ));
    assert!(!o_sat_polygon_circle(
        &unit_square,
        &OP { x: q(3), y: q(1) },
        &qf(1, 2)
    ));
    assert_eq!(
        o_core_distance_sq(
            &OCore::Point(OP { x: q(3), y: q(3) }),
            &OCore::Polygon(unit_square)
        ),
        q(2)
    );
}
