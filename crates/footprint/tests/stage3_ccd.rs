use footprint::{
    BudgetLimits, Footprint, ModelLimits, Motion, NumericLimits, Occupancy, PairOutcome, Point2,
    Pose, QueryConfig, Rational, Rotation, Segment, SeparationProof, StaticOutcome, Time,
    TimeWindow, Translation, Uncertainty, UnitRotation, WorkBudget, classify_pair, static_relation,
    verify_certificate,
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
fn c01_stationary_touch_is_conflict_and_clear_pair_certificate_verifies() {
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

    let mut tampered = (*certificate).clone();
    tampered.cells[0].proof = SeparationProof::StaticExact;
    let mut tamper_budget = WorkBudget::new(BudgetLimits::default());
    assert!(!verify_certificate(&tampered, &moving, &far, &config(), &mut tamper_budget).unwrap());
}

#[test]
fn c02_moving_circle_contact_is_found_at_common_sample_time() {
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
fn c03_isolated_tangency_and_budget_exhaustion_remain_unknown() {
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
fn c04_diagonal_separation_uses_squared_distance_certificate() {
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
fn closed_active_domains_touch_at_boundary_and_disjoint_domains_certify_clear() {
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
