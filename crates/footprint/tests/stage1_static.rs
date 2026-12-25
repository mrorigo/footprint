//! Executable normative vectors S01-S06 and canonicalization/malformed-input tests.

use footprint::{
    BudgetCounters, BudgetLimits, ConvexCore, ConvexPolygon, Footprint, ModelLimits, NumericLimits,
    Part, Point2, Pose, StaticOutcome, Uncertainty, UnitRotation, WorkBudget, core_distance_sq,
    static_relation, static_relation_with_ids,
};
use serde_json::Value;
use std::fs;
use std::path::PathBuf;

fn fixture() -> Value {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../tests/fixtures/stage1_static.json");
    serde_json::from_str(&fs::read_to_string(path).expect("fixture readable")).expect("valid JSON")
}

fn rational(value: &Value, limits: &NumericLimits, budget: &mut WorkBudget) -> footprint::Rational {
    footprint::Rational::parse_canonical(value.as_str().expect("rational string"), limits, budget)
        .expect("canonical rational")
}

fn point(value: &Value, limits: &NumericLimits, budget: &mut WorkBudget) -> Point2 {
    Point2::new(
        rational(&value[0], limits, budget),
        rational(&value[1], limits, budget),
    )
}

fn build_body(
    spec: &Value,
    numeric: &NumericLimits,
    model: &ModelLimits,
    budget: &mut WorkBudget,
) -> (Footprint, Pose, Uncertainty) {
    let mut parts = Vec::new();
    for entry in spec["parts"].as_array().expect("parts array") {
        let radius = rational(&entry["radius"], numeric, budget);
        let core = if let Some(point_value) = entry.get("point") {
            ConvexCore::Point(point(point_value, numeric, budget))
        } else {
            let vertices = entry["polygon"]
                .as_array()
                .expect("polygon vertices")
                .iter()
                .map(|v| point(v, numeric, budget))
                .collect();
            ConvexCore::Polygon(ConvexPolygon::new(vertices, model, numeric, budget).unwrap())
        };
        parts.push(Part::new(core, radius, numeric, budget).unwrap());
    }
    let footprint = Footprint::from_parts(parts, model, numeric, budget).unwrap();

    let pose = if let Some(p) = spec.get("pose") {
        let translation = point(&p["translation"], numeric, budget);
        let c = rational(&p["rotation"][0], numeric, budget);
        let s = rational(&p["rotation"][1], numeric, budget);
        Pose::new(
            translation,
            UnitRotation::new(c, s, numeric, budget).unwrap(),
        )
    } else {
        Pose::identity()
    };

    let uncertainty = if let Some(u) = spec.get("uncertainty") {
        Uncertainty::new(
            rational(&u["position"], numeric, budget),
            rational(&u["angle"], numeric, budget),
            rational(&u["clearance"], numeric, budget),
            numeric,
            budget,
        )
        .unwrap()
    } else {
        Uncertainty::zero()
    };
    (footprint, pose, uncertainty)
}

fn u64_field(root: &Value, section: &str, name: &str) -> u64 {
    root[section][name]
        .as_u64()
        .unwrap_or_else(|| panic!("missing {section}.{name}"))
}

fn fixture_limits(root: &Value) -> (NumericLimits, ModelLimits, BudgetLimits) {
    let numeric = NumericLimits::new(
        u64_field(root, "numeric_limits", "input_bits"),
        u64_field(root, "numeric_limits", "canonical_bits"),
        u64_field(root, "numeric_limits", "scratch_bits"),
    )
    .unwrap();
    let model = ModelLimits {
        max_parts: usize::try_from(u64_field(root, "model_limits", "max_parts")).unwrap(),
        max_vertices_per_polygon: usize::try_from(u64_field(
            root,
            "model_limits",
            "max_vertices_per_polygon",
        ))
        .unwrap(),
        max_segments: usize::try_from(u64_field(root, "model_limits", "max_segments")).unwrap(),
        max_scene_entries: usize::try_from(u64_field(root, "model_limits", "max_scene_entries"))
            .unwrap(),
        max_certificate_bytes: usize::try_from(u64_field(
            root,
            "model_limits",
            "max_certificate_bytes",
        ))
        .unwrap(),
    };
    let limits = BudgetLimits {
        candidate_entries: u64_field(root, "budget_limits", "candidate_entries"),
        index_box_visits: u64_field(root, "budget_limits", "index_box_visits"),
        segment_pair_visits: u64_field(root, "budget_limits", "segment_pair_visits"),
        part_pair_static_calls: u64_field(root, "budget_limits", "part_pair_static_calls"),
        distance_primitive_tests: u64_field(root, "budget_limits", "distance_primitive_tests"),
        scalar_ops: u64_field(root, "budget_limits", "scalar_ops"),
        scalar_comparisons: u64_field(root, "budget_limits", "scalar_comparisons"),
        scalar_normalizations: u64_field(root, "budget_limits", "scalar_normalizations"),
        temporal_cell_evaluations: u64_field(root, "budget_limits", "temporal_cell_evaluations"),
        departure_slab_evaluations: u64_field(root, "budget_limits", "departure_slab_evaluations"),
        envelope_cells: u64_field(root, "budget_limits", "envelope_cells"),
        certificate_bytes: u64_field(root, "budget_limits", "certificate_bytes"),
        max_refinement_depth: u32::try_from(u64_field(
            root,
            "budget_limits",
            "max_refinement_depth",
        ))
        .unwrap(),
        max_result_spans: u64_field(root, "budget_limits", "max_result_spans"),
    };
    (numeric, model, limits)
}

fn fixture_counters(case: &Value) -> BudgetCounters {
    let field = |name: &str| case["counters"][name].as_u64().unwrap();
    BudgetCounters {
        candidate_entries: field("candidate_entries"),
        index_box_visits: field("index_box_visits"),
        segment_pair_visits: field("segment_pair_visits"),
        part_pair_static_calls: field("part_pair_static_calls"),
        distance_primitive_tests: field("distance_primitive_tests"),
        scalar_ops: field("scalar_ops"),
        scalar_comparisons: field("scalar_comparisons"),
        scalar_normalizations: field("scalar_normalizations"),
        temporal_cell_evaluations: field("temporal_cell_evaluations"),
        departure_slab_evaluations: field("departure_slab_evaluations"),
        envelope_cells: field("envelope_cells"),
        certificate_bytes: field("certificate_bytes"),
    }
}

#[test]
#[allow(clippy::too_many_lines)]
fn normative_static_vectors_s01_to_s06() {
    let root = fixture();
    let (numeric, model, limits) = fixture_limits(&root);

    for case in root["cases"].as_array().expect("cases array") {
        let id = case["id"].as_str().unwrap();
        let mut setup = WorkBudget::new(limits);
        let (fa, pa, ua) = build_body(&case["a"], &numeric, &model, &mut setup);
        let (fb, pb, ub) = build_body(&case["b"], &numeric, &model, &mut setup);
        let placed_a =
            footprint::PlacedFootprint::with_uncertainty(fa, pa, ua, &numeric, &mut setup).unwrap();
        let placed_b =
            footprint::PlacedFootprint::with_uncertainty(fb, pb, ub, &numeric, &mut setup).unwrap();

        let mut budget = WorkBudget::new(limits);
        let outcome = static_relation(&placed_a, &placed_b, &numeric, &mut budget)
            .unwrap_or_else(|err| panic!("{id}: unexpected query error {err:?}"));
        let relation = match &outcome {
            StaticOutcome::Classified(r) => r,
            StaticOutcome::Undetermined { reason } => {
                panic!("{id}: unexpected unknown {reason:?}")
            }
        };
        let expected_kind = case["expected"].as_str().unwrap();
        assert_eq!(
            relation.is_separated(),
            expected_kind == "Separated",
            "{id}: wrong classification"
        );
        assert_eq!(
            relation.distance_sq_core().to_canonical_string(),
            case["distance_sq_core"].as_str().unwrap(),
            "{id}: wrong D2"
        );
        assert_eq!(
            relation.radius_sum().to_canonical_string(),
            case["radius_sum"].as_str().unwrap(),
            "{id}: wrong radius sum"
        );
        if relation.distance_sq_core().is_zero() {
            assert_eq!(
                relation.witness().a,
                relation.witness().b,
                "{id}: overlapping cores need a common witness point"
            );
        }

        let mut reversed_budget = WorkBudget::new(limits);
        let reversed =
            static_relation(&placed_b, &placed_a, &numeric, &mut reversed_budget).unwrap();
        match (outcome, reversed) {
            (StaticOutcome::Classified(left), StaticOutcome::Classified(right)) => {
                assert_eq!(left.is_separated(), right.is_separated(), "{id}: reversal");
                assert_eq!(
                    left.distance_sq_core(),
                    right.distance_sq_core(),
                    "{id}: reversal D2"
                );
                assert_eq!(left.radius_sum(), right.radius_sum(), "{id}: reversal rho");
                assert_eq!(
                    left.witness().a,
                    right.witness().b,
                    "{id}: reversal witness a"
                );
                assert_eq!(
                    left.witness().b,
                    right.witness().a,
                    "{id}: reversal witness b"
                );
            }
            other => panic!("{id}: reversal mismatch {other:?}"),
        }
        assert_eq!(
            budget.counters(),
            &fixture_counters(case),
            "{id}: exact counter drift"
        );
        assert_eq!(
            budget.counters(),
            reversed_budget.counters(),
            "{id}: reversal must charge identical counters"
        );

        let mut id_budget = WorkBudget::new(limits);
        let by_ids =
            static_relation_with_ids(10, &placed_a, 20, &placed_b, &numeric, &mut id_budget)
                .unwrap();
        let mut reversed_id_budget = WorkBudget::new(limits);
        let by_ids_reversed = static_relation_with_ids(
            20,
            &placed_b,
            10,
            &placed_a,
            &numeric,
            &mut reversed_id_budget,
        )
        .unwrap();
        match (by_ids, by_ids_reversed) {
            (StaticOutcome::Classified(left), StaticOutcome::Classified(right)) => {
                assert_eq!(
                    left.is_separated(),
                    right.is_separated(),
                    "{id}: id reversal"
                );
                assert_eq!(
                    left.distance_sq_core(),
                    right.distance_sq_core(),
                    "{id}: id reversal D2"
                );
                assert_eq!(
                    left.radius_sum(),
                    right.radius_sum(),
                    "{id}: id reversal rho"
                );
                assert_eq!(
                    left.witness().a,
                    right.witness().b,
                    "{id}: id reversal witness a"
                );
                assert_eq!(
                    left.witness().b,
                    right.witness().a,
                    "{id}: id reversal witness b"
                );
            }
            other => panic!("{id}: id reversal mismatch {other:?}"),
        }
        assert_eq!(id_budget.counters(), reversed_id_budget.counters());
        assert!(
            static_relation_with_ids(10, &placed_a, 10, &placed_b, &numeric, &mut id_budget)
                .is_err()
        );
    }
}

#[test]
fn static_limits_yield_undetermined_never_clearance() {
    let numeric = NumericLimits::new(24, 40, 80).unwrap();
    let model = ModelLimits::default();
    let mut setup_budget = WorkBudget::new(BudgetLimits::default());
    let one = footprint::Rational::from_i64(1, &numeric, &mut setup_budget).unwrap();
    let far = footprint::Rational::from_i64(10_000_000, &numeric, &mut setup_budget).unwrap();

    let part_a = Part::new(
        ConvexCore::Point(Point2::zero()),
        one.clone(),
        &numeric,
        &mut setup_budget,
    )
    .unwrap();
    let part_b = Part::new(
        ConvexCore::Point(Point2::new(far, footprint::Rational::zero())),
        one,
        &numeric,
        &mut setup_budget,
    )
    .unwrap();
    let placed_a = footprint::PlacedFootprint::new(
        Footprint::from_parts(vec![part_a], &model, &numeric, &mut setup_budget).unwrap(),
        Pose::identity(),
        &numeric,
        &mut setup_budget,
    )
    .unwrap();
    let placed_b = footprint::PlacedFootprint::new(
        Footprint::from_parts(vec![part_b], &model, &numeric, &mut setup_budget).unwrap(),
        Pose::identity(),
        &numeric,
        &mut setup_budget,
    )
    .unwrap();

    let mut budget = WorkBudget::new(BudgetLimits::default());
    let outcome = static_relation(&placed_a, &placed_b, &numeric, &mut budget).unwrap();
    assert_eq!(
        outcome,
        StaticOutcome::Undetermined {
            reason: footprint::UnknownReason::NumericLimit
        }
    );
    assert!(!outcome.is_separated());
    assert!(!outcome.is_contact_or_overlap());

    let mut pair_budget = WorkBudget::new(BudgetLimits {
        part_pair_static_calls: 0,
        ..BudgetLimits::default()
    });
    let pair_outcome = static_relation(&placed_a, &placed_b, &numeric, &mut pair_budget).unwrap();
    assert_eq!(
        pair_outcome,
        StaticOutcome::Undetermined {
            reason: footprint::UnknownReason::BudgetExhausted
        }
    );
    assert_eq!(pair_budget.counters().part_pair_static_calls, 0);
}

fn rat(budget: &mut WorkBudget, v: i64) -> footprint::Rational {
    footprint::Rational::from_i64(v, &NumericLimits::default(), budget).unwrap()
}

fn pt(budget: &mut WorkBudget, x: i64, y: i64) -> Point2 {
    Point2::new(rat(budget, x), rat(budget, y))
}

#[test]
#[allow(clippy::too_many_lines)]
fn s04_canonicalization_and_malformed_rejection() {
    let numeric = NumericLimits::default();
    let model = ModelLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());

    let ccw = vec![
        pt(&mut budget, 0, 0),
        pt(&mut budget, 2, 0),
        pt(&mut budget, 2, 2),
        pt(&mut budget, 0, 2),
    ];
    let rotations_and_reversal = vec![
        ccw.clone(),
        vec![
            pt(&mut budget, 2, 0),
            pt(&mut budget, 2, 2),
            pt(&mut budget, 0, 2),
            pt(&mut budget, 0, 0),
        ],
        vec![
            pt(&mut budget, 2, 2),
            pt(&mut budget, 0, 2),
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
        ],
        vec![
            pt(&mut budget, 0, 2),
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 2, 2),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 0, 2),
            pt(&mut budget, 2, 2),
            pt(&mut budget, 2, 0),
        ],
        vec![
            pt(&mut budget, 0, 2),
            pt(&mut budget, 2, 2),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 0, 0),
        ],
    ];
    let canonical = ConvexPolygon::new(ccw, &model, &numeric, &mut budget).unwrap();
    assert_eq!(canonical.vertices()[0], pt(&mut budget, 0, 0));
    for vertices in rotations_and_reversal {
        let other = ConvexPolygon::new(vertices, &model, &numeric, &mut budget).unwrap();
        assert_eq!(other, canonical);
    }

    let invalid_polygons: Vec<Vec<Point2>> = vec![
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 0, 0),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 2, 2),
            pt(&mut budget, 0, 0),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 0, 2),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 0, 2),
            pt(&mut budget, 2, 2),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 4, 0),
            pt(&mut budget, 2, 2),
        ],
        vec![
            pt(&mut budget, 0, 0),
            pt(&mut budget, 1, 0),
            pt(&mut budget, 2, 0),
            pt(&mut budget, 0, 2),
        ],
    ];
    for vertices in invalid_polygons {
        assert_eq!(
            ConvexPolygon::new(vertices, &model, &numeric, &mut budget).err(),
            Some(footprint::ModelError::InvalidPolygon)
        );
    }

    let part = Part::new(
        ConvexCore::Point(pt(&mut budget, 3, 4)),
        rat(&mut budget, 1),
        &numeric,
        &mut budget,
    )
    .unwrap();
    assert_eq!(
        part.r_k(&numeric, &mut budget).unwrap(),
        rat(&mut budget, 7)
    );
    let uncertainty = Uncertainty::new(
        rat(&mut budget, 1),
        rat(&mut budget, 1),
        rat(&mut budget, 0),
        &numeric,
        &mut budget,
    )
    .unwrap();
    let placed = footprint::PlacedFootprint::with_uncertainty(
        Footprint::from_parts(vec![part], &model, &numeric, &mut budget).unwrap(),
        Pose::identity(),
        uncertainty,
        &numeric,
        &mut budget,
    )
    .unwrap();
    assert_eq!(placed.effective_radii()[0], rat(&mut budget, 9));

    let duplicate_parts = vec![
        Part::new(
            ConvexCore::Point(pt(&mut budget, 0, 0)),
            rat(&mut budget, 1),
            &numeric,
            &mut budget,
        )
        .unwrap(),
        Part::new(
            ConvexCore::Point(pt(&mut budget, 0, 0)),
            rat(&mut budget, 1),
            &numeric,
            &mut budget,
        )
        .unwrap(),
    ];
    assert_eq!(
        Footprint::from_parts(duplicate_parts, &model, &numeric, &mut budget).err(),
        Some(footprint::ModelError::UnsupportedModel)
    );
    assert_eq!(
        Part::new(
            ConvexCore::Point(pt(&mut budget, 0, 0)),
            rat(&mut budget, 0),
            &numeric,
            &mut budget
        )
        .err(),
        Some(footprint::ModelError::InvalidRadius)
    );
    assert_eq!(
        Part::new(
            ConvexCore::Point(pt(&mut budget, 0, 0)),
            rat(&mut budget, -1),
            &numeric,
            &mut budget
        )
        .err(),
        Some(footprint::ModelError::InvalidRadius)
    );
}

#[test]
fn s03_crossing_rectangles_have_common_witness() {
    let numeric = NumericLimits::default();
    let model = ModelLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let poly_a = ConvexPolygon::new(
        vec![
            pt(&mut budget, -2, -1),
            pt(&mut budget, 2, -1),
            pt(&mut budget, 2, 0),
            pt(&mut budget, -2, 0),
        ],
        &model,
        &numeric,
        &mut budget,
    )
    .unwrap();
    let poly_b = ConvexPolygon::new(
        vec![
            pt(&mut budget, -1, -2),
            pt(&mut budget, 0, -2),
            pt(&mut budget, 0, 2),
            pt(&mut budget, -1, 2),
        ],
        &model,
        &numeric,
        &mut budget,
    )
    .unwrap();
    let core_a = ConvexCore::Polygon(poly_a);
    let core_b = ConvexCore::Polygon(poly_b);
    let (d2, pair) = core_distance_sq(&core_a, &core_b, &numeric, &mut budget).unwrap();
    assert!(d2.is_zero());
    assert_eq!(pair.a, pair.b);
    let ConvexCore::Polygon(ref poly_b) = core_b else {
        unreachable!()
    };
    assert!(
        footprint::point_in_convex_polygon_inclusive(&pair.a, poly_b, &numeric, &mut budget,)
            .unwrap()
    );
}

#[test]
fn s06_rotational_inflation_cap_and_uncertainty_validation() {
    let numeric = NumericLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let r_k = rat(&mut budget, 7);
    let small_angle = footprint::Rational::parse_canonical("1/10", &numeric, &mut budget).unwrap();
    let small = Uncertainty::new(
        rat(&mut budget, 0),
        small_angle,
        rat(&mut budget, 0),
        &numeric,
        &mut budget,
    )
    .unwrap();
    let large = Uncertainty::new(
        rat(&mut budget, 0),
        rat(&mut budget, 4),
        rat(&mut budget, 0),
        &numeric,
        &mut budget,
    )
    .unwrap();
    assert_eq!(
        small.inflation(&r_k, &numeric, &mut budget).unwrap(),
        footprint::Rational::parse_canonical("7/10", &numeric, &mut budget).unwrap()
    );
    assert_eq!(
        large.inflation(&r_k, &numeric, &mut budget).unwrap(),
        rat(&mut budget, 14)
    );
    assert_eq!(
        Uncertainty::new(
            rat(&mut budget, -1),
            rat(&mut budget, 0),
            rat(&mut budget, 0),
            &numeric,
            &mut budget
        )
        .err(),
        Some(footprint::ModelError::InvalidRadius)
    );
    assert_eq!(
        UnitRotation::new(
            rat(&mut budget, 1),
            rat(&mut budget, 1),
            &numeric,
            &mut budget
        )
        .err(),
        Some(footprint::ModelError::InvalidRotation)
    );
    let quarter = UnitRotation::from_quadrant(1, &numeric, &mut budget).unwrap();
    assert_eq!(quarter.cos(), &footprint::Rational::zero());
    assert_eq!(quarter.sin(), &footprint::Rational::one());
    assert_eq!(
        UnitRotation::from_quadrant(4, &numeric, &mut budget).err(),
        Some(footprint::ModelError::InvalidRotation)
    );
}
