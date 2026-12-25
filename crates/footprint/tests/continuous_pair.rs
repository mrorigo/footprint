use footprint::{
    BudgetLimits, Footprint, ModelLimits, Motion, NumericLimits, Occupancy, PairOutcome, Point2,
    Pose, QueryConfig, Rational, Rotation, Segment, SeparationCell, SeparationCertificate,
    SeparationProof, StaticOutcome, Time, TimeWindow, Translation, Uncertainty, UnitRotation,
    WorkBudget, classify_pair, static_relation, verify_certificate,
};
use num_bigint::BigInt;
use num_rational::BigRational;
use num_traits::Zero;

fn rational(value: &str, budget: &mut WorkBudget) -> Rational {
    Rational::parse_canonical(value, &NumericLimits::default(), budget).unwrap()
}

fn time(value: &str, budget: &mut WorkBudget) -> Time {
    Time::new(rational(value, budget), &NumericLimits::default(), budget).unwrap()
}

fn point(x: &str, y: &str, budget: &mut WorkBudget) -> Point2 {
    Point2::new(rational(x, budget), rational(y, budget))
}

fn window(budget: &mut WorkBudget) -> TimeWindow {
    TimeWindow::new(
        time("0/1", budget),
        time("1/1", budget),
        &NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn fixed_circle(x: &str, y: &str, radius: &str, budget: &mut WorkBudget) -> Occupancy {
    let limits = NumericLimits::default();
    let footprint = Footprint::circle(
        point(x, y, budget),
        rational(radius, budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    let motion = Motion::stationary(
        &Pose::identity(),
        time("0/1", budget),
        time("1/1", budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    Occupancy::new(footprint, Uncertainty::zero(), motion)
}

fn moving_circle(
    x0: &str,
    y0: &str,
    x1: &str,
    y1: &str,
    radius: &str,
    budget: &mut WorkBudget,
) -> Occupancy {
    let limits = NumericLimits::default();
    let footprint = Footprint::circle(
        point("0/1", "0/1", budget),
        rational(radius, budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    let segment = Segment::new(
        time("0/1", budget),
        time("1/1", budget),
        Translation::Linear(Box::new([point(x0, y0, budget), point(x1, y1, budget)])),
        Rotation::Constant(UnitRotation::identity()),
        &limits,
        budget,
    )
    .unwrap();
    let motion = Motion::new(
        vec![segment],
        false,
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    Occupancy::new(footprint, Uncertainty::zero(), motion)
}

fn config() -> QueryConfig {
    QueryConfig::new("map".into(), "m".into(), "s".into()).unwrap()
}

#[test]
fn stationary_touch_is_conflict_and_clear_pair_certificate_verifies() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let moving = fixed_circle("0/1", "0/1", "1/1", &mut setup);
    let touching = fixed_circle("2/1", "0/1", "1/1", &mut setup);
    let far = fixed_circle("5/1", "0/1", "1/1", &mut setup);
    let query = window(&mut setup);

    let mut conflict_budget = WorkBudget::new(BudgetLimits::default());
    let conflict = classify_pair(
        &moving,
        &touching,
        &query,
        &config(),
        false,
        &mut conflict_budget,
    )
    .unwrap();
    let PairOutcome::Conflict { witness, onset, .. } = conflict else {
        panic!("closed-boundary circle contact must be a witnessed conflict")
    };
    assert_eq!(witness.time, *query.start());
    assert_eq!(onset.lower, *query.start());

    let mut clear_budget = WorkBudget::new(BudgetLimits::default());
    let clear = classify_pair(&moving, &far, &query, &config(), true, &mut clear_budget).unwrap();
    let PairOutcome::CertifiedClear {
        certificate: Some(certificate),
        ..
    } = clear
    else {
        panic!("separated stationary circles should produce a certificate")
    };
    let mut verify_budget = WorkBudget::new(BudgetLimits::default());
    assert!(
        verify_certificate(&certificate, &moving, &far, &config(), &mut verify_budget).unwrap()
    );
}

#[test]
fn c07_certificate_checker_rejects_tampering_and_exhaustion() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let moving = fixed_circle("0/1", "0/1", "1/1", &mut setup);
    let touching = fixed_circle("2/1", "0/1", "1/1", &mut setup);
    let far = fixed_circle("5/1", "0/1", "1/1", &mut setup);
    let query = window(&mut setup);
    let mut clear_budget = WorkBudget::new(BudgetLimits::default());
    let clear = classify_pair(&moving, &far, &query, &config(), true, &mut clear_budget).unwrap();
    let PairOutcome::CertifiedClear {
        certificate: Some(certificate),
        ..
    } = clear
    else {
        panic!("separated stationary circles should produce a certificate")
    };

    let mut tampered = (*certificate).clone();
    tampered.cells[0].proof = SeparationProof::StaticExact;
    let mut tamper_budget = WorkBudget::new(BudgetLimits::default());
    assert!(!verify_certificate(&tampered, &moving, &far, &config(), &mut tamper_budget).unwrap());

    let mut omitted_cell = (*certificate).clone();
    omitted_cell.cells.clear();
    let mut omitted_budget = WorkBudget::new(BudgetLimits::default());
    assert!(
        !verify_certificate(&omitted_cell, &moving, &far, &config(), &mut omitted_budget).unwrap()
    );

    let mut stale_budget = WorkBudget::new(BudgetLimits::default());
    assert!(
        !verify_certificate(
            &certificate,
            &moving,
            &touching,
            &config(),
            &mut stale_budget
        )
        .unwrap()
    );

    let mut exhausted_verifier = WorkBudget::new(BudgetLimits::zero());
    assert!(
        verify_certificate(
            &certificate,
            &moving,
            &far,
            &config(),
            &mut exhausted_verifier
        )
        .is_err()
    );

    let equality_forgery = SeparationCertificate {
        algorithm_version: footprint::ALGORITHM_VERSION,
        query: query.clone(),
        occupancy_a: moving.clone(),
        occupancy_b: touching.clone(),
        config: config(),
        no_simultaneous_active_time: false,
        cells: vec![SeparationCell {
            time: query,
            proof: SeparationProof::SquaredDistanceDisplacement,
        }],
    };
    let mut equality_budget = WorkBudget::new(BudgetLimits::default());
    assert!(
        !verify_certificate(
            &equality_forgery,
            &moving,
            &touching,
            &config(),
            &mut equality_budget
        )
        .unwrap()
    );
}

#[test]
fn c01_moving_circle_tunnelling_has_exact_midpoint_witness() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let moving = moving_circle("-2/1", "0/1", "2/1", "0/1", "1/4", &mut setup);
    let obstacle = fixed_circle("0/1", "0/1", "1/4", &mut setup);
    let query = window(&mut setup);
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let outcome = classify_pair(&moving, &obstacle, &query, &config(), false, &mut budget).unwrap();
    let PairOutcome::Conflict { witness, .. } = outcome else {
        panic!("midpoint contact should have an exact witness")
    };
    assert_eq!(witness.time.as_rational().to_canonical_string(), "1/2");
    let mut static_budget = WorkBudget::new(BudgetLimits::default());
    let placed_a = moving
        .placed_at(&witness.time, &NumericLimits::default(), &mut static_budget)
        .unwrap();
    let placed_b = obstacle
        .placed_at(&witness.time, &NumericLimits::default(), &mut static_budget)
        .unwrap();
    assert!(
        matches!(static_relation(&placed_a, &placed_b, &NumericLimits::default(), &mut static_budget).unwrap(), StaticOutcome::Classified(relation) if relation.is_contact_or_overlap())
    );
}

#[test]
fn c05_isolated_tangency_and_budget_exhaustion_remain_unknown() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let tangent = moving_circle("-1/1", "1/1", "2/1", "1/1", "1/2", &mut setup);
    let obstacle = fixed_circle("0/1", "0/1", "1/2", &mut setup);
    let query = window(&mut setup);
    let mut tangent_budget = WorkBudget::new(BudgetLimits {
        max_refinement_depth: 20,
        ..BudgetLimits::default()
    });
    let tangent_result = classify_pair(
        &tangent,
        &obstacle,
        &query,
        &config(),
        false,
        &mut tangent_budget,
    )
    .unwrap();
    assert!(matches!(tangent_result, PairOutcome::Undetermined { .. }));

    let mut depth_zero = WorkBudget::new(BudgetLimits {
        max_refinement_depth: 0,
        ..BudgetLimits::default()
    });
    let depth_limited = classify_pair(
        &tangent,
        &obstacle,
        &query,
        &config(),
        false,
        &mut depth_zero,
    )
    .unwrap();
    assert!(matches!(depth_limited, PairOutcome::Undetermined { .. }));

    let mut zero_budget = WorkBudget::new(BudgetLimits::zero());
    let limited = classify_pair(
        &tangent,
        &obstacle,
        &query,
        &config(),
        false,
        &mut zero_budget,
    )
    .unwrap();
    assert!(matches!(limited, PairOutcome::Undetermined { .. }));
    assert_eq!(
        zero_budget.counters(),
        &footprint::BudgetCounters::default()
    );
}

#[test]
fn diagonal_separation_uses_squared_distance_certificate() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let moving = moving_circle("4/5", "4/5", "81/100", "4/5", "1/2", &mut setup);
    let obstacle = fixed_circle("0/1", "0/1", "1/2", &mut setup);
    let query = window(&mut setup);
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let outcome = classify_pair(&moving, &obstacle, &query, &config(), true, &mut budget).unwrap();
    let PairOutcome::CertifiedClear {
        certificate: Some(certificate),
        ..
    } = outcome
    else {
        panic!("diagonally separated circles should certify clear")
    };
    assert!(
        certificate
            .cells
            .iter()
            .any(|cell| { cell.proof == SeparationProof::SquaredDistanceDisplacement })
    );
    let mut verify_budget = WorkBudget::new(BudgetLimits::default());
    assert!(
        verify_certificate(
            &certificate,
            &moving,
            &obstacle,
            &config(),
            &mut verify_budget
        )
        .unwrap()
    );
}

#[test]
fn certificate_size_limit_returns_clear_without_partial_byte_charge() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let a = fixed_circle("0/1", "0/1", "1/1", &mut setup);
    let b = fixed_circle("5/1", "0/1", "1/1", &mut setup);
    let query = window(&mut setup);
    let config = QueryConfig::new("map".into(), "m".into(), "s".into())
        .unwrap()
        .with_model(ModelLimits {
            max_certificate_bytes: 0,
            ..ModelLimits::default()
        });
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let outcome = classify_pair(&a, &b, &query, &config, true, &mut budget).unwrap();
    assert!(matches!(
        outcome,
        PairOutcome::CertifiedClear {
            certificate: None,
            ..
        }
    ));
    assert_eq!(budget.counters().certificate_bytes, 0);

    let mut budget_limit = WorkBudget::new(BudgetLimits {
        certificate_bytes: 1,
        ..BudgetLimits::default()
    });
    let outcome = classify_pair(
        &a,
        &b,
        &query,
        &QueryConfig::new("map".into(), "m".into(), "s".into()).unwrap(),
        true,
        &mut budget_limit,
    )
    .unwrap();
    assert!(matches!(
        outcome,
        PairOutcome::CertifiedClear {
            certificate: None,
            ..
        }
    ));
    assert_eq!(budget_limit.counters().certificate_bytes, 0);
}

#[test]
fn c03_closed_active_domains_touch_and_disjoint_domains_certify_clear() {
    let limits = NumericLimits::default();
    let model = ModelLimits::default();
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let first = Footprint::circle(
        point("0/1", "0/1", &mut setup),
        rational("1/1", &mut setup),
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let stationary = |start: &str, end: &str, budget: &mut WorkBudget| {
        Motion::stationary(
            &Pose::identity(),
            time(start, budget),
            time(end, budget),
            &model,
            &limits,
            budget,
        )
        .unwrap()
    };
    let a = Occupancy::new(
        first.clone(),
        Uncertainty::zero(),
        stationary("0/1", "1/1", &mut setup),
    );
    let touching = Occupancy::new(
        first.clone(),
        Uncertainty::zero(),
        stationary("1/1", "2/1", &mut setup),
    );
    let separated_in_time = Occupancy::new(
        first,
        Uncertainty::zero(),
        stationary("2/1", "3/1", &mut setup),
    );
    let query = TimeWindow::new(
        time("0/1", &mut setup),
        time("3/1", &mut setup),
        &limits,
        &mut setup,
    )
    .unwrap();

    let mut boundary_budget = WorkBudget::new(BudgetLimits::default());
    let boundary = classify_pair(
        &a,
        &touching,
        &query,
        &config(),
        false,
        &mut boundary_budget,
    )
    .unwrap();
    let PairOutcome::Conflict { witness, .. } = boundary else {
        panic!("closed active domains sharing t=1 must conflict")
    };
    assert_eq!(witness.time.as_rational().to_canonical_string(), "1/1");

    let mut disjoint_budget = WorkBudget::new(BudgetLimits::default());
    let disjoint = classify_pair(
        &a,
        &separated_in_time,
        &query,
        &config(),
        true,
        &mut disjoint_budget,
    )
    .unwrap();
    assert!(matches!(
        disjoint,
        PairOutcome::CertifiedClear {
            certificate: Some(_),
            ..
        }
    ));
}

#[test]
fn c02_asynchronous_crossing_is_clear_over_shared_time() {
    let limits = NumericLimits::default();
    let model = ModelLimits::default();
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let footprint = Footprint::circle(
        point("0/1", "0/1", &mut setup),
        rational("1/10", &mut setup),
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let segment =
        |start: &str, end: &str, from: (&str, &str), to: (&str, &str), budget: &mut WorkBudget| {
            Segment::new(
                time(start, budget),
                time(end, budget),
                Translation::Linear(Box::new([
                    point(from.0, from.1, budget),
                    point(to.0, to.1, budget),
                ])),
                Rotation::Constant(UnitRotation::identity()),
                &limits,
                budget,
            )
            .unwrap()
        };
    let a_motion = Motion::new(
        vec![segment(
            "0/1",
            "4/1",
            ("-2/1", "0/1"),
            ("2/1", "0/1"),
            &mut setup,
        )],
        false,
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let b_motion = Motion::new(
        vec![segment(
            "2/1",
            "6/1",
            ("0/1", "-2/1"),
            ("0/1", "2/1"),
            &mut setup,
        )],
        false,
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let a = Occupancy::new(footprint.clone(), Uncertainty::zero(), a_motion);
    let b = Occupancy::new(footprint, Uncertainty::zero(), b_motion);
    let query = TimeWindow::new(
        time("0/1", &mut setup),
        time("6/1", &mut setup),
        &limits,
        &mut setup,
    )
    .unwrap();
    let mut budget = WorkBudget::new(BudgetLimits {
        max_refinement_depth: 20,
        ..BudgetLimits::default()
    });
    let outcome = classify_pair(&a, &b, &query, &config(), true, &mut budget).unwrap();
    assert!(matches!(
        outcome,
        PairOutcome::CertifiedClear {
            certificate: Some(_),
            ..
        }
    ));
}

#[test]
fn c06_later_witness_does_not_skip_an_earlier_unresolved_cell() {
    let limits = NumericLimits::default();
    let model = ModelLimits::default();
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let moving_shape = Footprint::circle(
        point("0/1", "0/1", &mut setup),
        rational("1/1", &mut setup),
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let first = Segment::new(
        time("0/1", &mut setup),
        time("1/2", &mut setup),
        Translation::Linear(Box::new([
            point("-1/1", "2/1", &mut setup),
            point("1/2", "2/1", &mut setup),
        ])),
        Rotation::Constant(UnitRotation::identity()),
        &limits,
        &mut setup,
    )
    .unwrap();
    let second = Segment::new(
        time("1/2", &mut setup),
        time("1/1", &mut setup),
        Translation::Linear(Box::new([
            point("1/2", "2/1", &mut setup),
            point("0/1", "0/1", &mut setup),
        ])),
        Rotation::Constant(UnitRotation::identity()),
        &limits,
        &mut setup,
    )
    .unwrap();
    let moving = Occupancy::new(
        moving_shape,
        Uncertainty::zero(),
        Motion::new(vec![first, second], false, &model, &limits, &mut setup).unwrap(),
    );
    let obstacle = fixed_circle("0/1", "0/1", "1/1", &mut setup);
    let query = window(&mut setup);
    let mut budget = WorkBudget::new(BudgetLimits {
        max_refinement_depth: 0,
        ..BudgetLimits::default()
    });
    let outcome = classify_pair(&moving, &obstacle, &query, &config(), false, &mut budget).unwrap();
    let PairOutcome::Conflict { witness, onset, .. } = outcome else {
        panic!("the later exact sample must produce a valid witness")
    };
    assert_eq!(witness.time.as_rational().to_canonical_string(), "3/4");
    assert_eq!(onset.lower, *query.start());
    assert_eq!(onset.upper, witness.time);
    assert_ne!(
        rational("1/3", &mut setup)
            .cmp_checked(onset.lower.as_rational(), &limits, &mut setup)
            .unwrap(),
        core::cmp::Ordering::Less
    );
}

#[test]
fn c04_stationary_tails_are_clipped_to_finite_query_and_keep_boundary_contact() {
    let limits = NumericLimits::default();
    let model = ModelLimits::default();
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let footprint = Footprint::circle(
        point("0/1", "0/1", &mut setup),
        rational("1/1", &mut setup),
        &model,
        &limits,
        &mut setup,
    )
    .unwrap();
    let tail_occupancy = |x: &str, start: &str, budget: &mut WorkBudget| {
        let pose = Pose::new(point(x, "0/1", budget), UnitRotation::identity());
        let motion = Motion::stationary_with_tail(
            &pose,
            time(start, budget),
            time("6/1", budget),
            true,
            &model,
            &limits,
            budget,
        )
        .unwrap();
        Occupancy::new(footprint.clone(), Uncertainty::zero(), motion)
    };
    let a = tail_occupancy("0/1", "5/1", &mut setup);
    let clear_b = tail_occupancy("3/1", "0/1", &mut setup);
    let touching_b = tail_occupancy("2/1", "0/1", &mut setup);
    let query = TimeWindow::new(
        time("0/1", &mut setup),
        time("10/1", &mut setup),
        &limits,
        &mut setup,
    )
    .unwrap();
    let mut clear_budget = WorkBudget::new(BudgetLimits::default());
    assert!(matches!(
        classify_pair(&a, &clear_b, &query, &config(), false, &mut clear_budget).unwrap(),
        PairOutcome::CertifiedClear { .. }
    ));
    let mut conflict_budget = WorkBudget::new(BudgetLimits::default());
    let conflict = classify_pair(
        &a,
        &touching_b,
        &query,
        &config(),
        false,
        &mut conflict_budget,
    )
    .unwrap();
    let PairOutcome::Conflict { witness, .. } = conflict else {
        panic!("tail contact at the active-overlap start must conflict")
    };
    assert_eq!(witness.time.as_rational().to_canonical_string(), "5/1");
}

#[test]
fn linear_circle_ccd_agrees_with_independent_exact_oracle() {
    let mut seed = 0x7d31_9a6b_u64;
    for case in 0..240 {
        let ax0 = next_range(&mut seed, -5, 6);
        let ay0 = next_range(&mut seed, -5, 6);
        let ax1 = next_range(&mut seed, -5, 6);
        let ay1 = next_range(&mut seed, -5, 6);
        let bx0 = next_range(&mut seed, -5, 6);
        let by0 = next_range(&mut seed, -5, 6);
        let bx1 = next_range(&mut seed, -5, 6);
        let by1 = next_range(&mut seed, -5, 6);
        let ra = next_range(&mut seed, 1, 3);
        let rb = next_range(&mut seed, 1, 3);

        let oracle_contact =
            oracle_linear_circle_contact([ax0, ay0], [ax1, ay1], [bx0, by0], [bx1, by1], ra + rb);
        let mut setup = WorkBudget::new(BudgetLimits::default());
        let a = moving_circle(
            &integer(ax0),
            &integer(ay0),
            &integer(ax1),
            &integer(ay1),
            &integer(ra),
            &mut setup,
        );
        let b = moving_circle(
            &integer(bx0),
            &integer(by0),
            &integer(bx1),
            &integer(by1),
            &integer(rb),
            &mut setup,
        );
        let query = window(&mut setup);
        let mut budget = WorkBudget::new(BudgetLimits {
            max_refinement_depth: 8,
            ..BudgetLimits::default()
        });
        let outcome = classify_pair(&a, &b, &query, &config(), false, &mut budget).unwrap();
        match outcome {
            PairOutcome::CertifiedClear { .. } => {
                assert!(!oracle_contact, "false clear in oracle case {case}");
            }
            PairOutcome::Conflict { witness, .. } => {
                assert!(oracle_contact, "false witness in oracle case {case}");
                let mut verify = WorkBudget::new(BudgetLimits::default());
                let pa = a
                    .placed_at(&witness.time, &NumericLimits::default(), &mut verify)
                    .unwrap();
                let pb = b
                    .placed_at(&witness.time, &NumericLimits::default(), &mut verify)
                    .unwrap();
                assert!(matches!(
                    static_relation(&pa, &pb, &NumericLimits::default(), &mut verify).unwrap(),
                    StaticOutcome::Classified(relation) if relation.is_contact_or_overlap()
                ));
            }
            PairOutcome::Undetermined { .. } => {}
        }
    }
}

fn next_range(seed: &mut u64, min: i64, max_exclusive: i64) -> i64 {
    *seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
    min + i64::try_from((*seed >> 33) % u64::try_from(max_exclusive - min).unwrap()).unwrap()
}

fn integer(value: i64) -> String {
    format!("{value}/1")
}

fn oracle_linear_circle_contact(
    a0: [i64; 2],
    a1: [i64; 2],
    b0: [i64; 2],
    b1: [i64; 2],
    radius_sum: i64,
) -> bool {
    let relative_start = [a0[0] - b0[0], a0[1] - b0[1]];
    let relative_velocity = [
        a1[0] - a0[0] - (b1[0] - b0[0]),
        a1[1] - a0[1] - (b1[1] - b0[1]),
    ];
    let dot = |left: [i64; 2], right: [i64; 2]| {
        BigRational::from_integer(BigInt::from(left[0] * right[0] + left[1] * right[1]))
    };
    let velocity_sq = dot(relative_velocity, relative_velocity);
    let t = if velocity_sq.is_zero() {
        BigRational::zero()
    } else {
        let numerator = -dot(relative_start, relative_velocity);
        (numerator / velocity_sq)
            .max(BigRational::zero())
            .min(BigRational::from_integer(BigInt::from(1)))
    };
    let x = BigRational::from_integer(BigInt::from(relative_start[0]))
        + BigRational::from_integer(BigInt::from(relative_velocity[0])) * &t;
    let y = BigRational::from_integer(BigInt::from(relative_start[1]))
        + BigRational::from_integer(BigInt::from(relative_velocity[1])) * t;
    &x * &x + &y * &y <= BigRational::from_integer(BigInt::from(radius_sum * radius_sum))
}
