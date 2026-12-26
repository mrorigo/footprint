use footprint::{
    BudgetLimits, DepartureClass, DepartureQuery, EnvelopeOptions, Footprint, ModelLimits, Motion,
    Occupancy, Point2, Pose, QueryConfig, Rational, Rotation, Segment, StationaryQuery, Tick,
    TickRange, Time, Translation, Uncertainty, UnitRotation, WorkBudget, certify_departures,
    certify_departures_with_certificate, stationary_windows, verify_departure_certificate,
};

fn r(value: i64, budget: &mut WorkBudget) -> Rational {
    Rational::from_i64(value, &footprint::NumericLimits::default(), budget).unwrap()
}

fn time(value: i64, budget: &mut WorkBudget) -> Time {
    Time::new(
        r(value, budget),
        &footprint::NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn point(x: i64, y: i64, budget: &mut WorkBudget) -> Point2 {
    Point2::new(r(x, budget), r(y, budget))
}

fn circle(radius: &str, budget: &mut WorkBudget) -> Footprint {
    Footprint::circle(
        Point2::zero(),
        Rational::parse_canonical(radius, &footprint::NumericLimits::default(), budget).unwrap(),
        &ModelLimits::default(),
        &footprint::NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn linear_circle(
    start: i64,
    end: i64,
    x0: i64,
    x1: i64,
    radius: &str,
    budget: &mut WorkBudget,
) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let segment = Segment::new(
        time(start, budget),
        time(end, budget),
        Translation::Linear(Box::new([point(x0, 0, budget), point(x1, 0, budget)])),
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
    Occupancy::new(circle(radius, budget), Uncertainty::zero(), motion)
}

fn stationary_circle(
    x: i64,
    start: i64,
    end: i64,
    tail: bool,
    radius: &str,
    budget: &mut WorkBudget,
) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let pose = Pose::new(point(x, 0, budget), UnitRotation::identity());
    let motion = Motion::stationary_with_tail(
        &pose,
        time(start, budget),
        time(end, budget),
        tail,
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    Occupancy::new(circle(radius, budget), Uncertainty::zero(), motion)
}

fn config() -> QueryConfig {
    QueryConfig::new("map".into(), "m".into(), "tick".into()).unwrap()
}
fn envelope(budget: &mut WorkBudget) -> EnvelopeOptions {
    EnvelopeOptions::new(r(0, budget), 0).unwrap()
}

fn departure(
    template: Occupancy,
    duration: u64,
    scene: Vec<Occupancy>,
    lo: u64,
    hi: u64,
    budget: &mut WorkBudget,
) -> DepartureQuery {
    DepartureQuery::new(
        template,
        Tick(duration),
        scene,
        TickRange::new(Tick(lo), Tick(hi)).unwrap(),
        config(),
        envelope(budget),
        budget,
    )
    .unwrap()
}

#[test]
fn d01_shifted_corridor_has_exact_partition_including_boundary_contact() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 4, -2, 2, "1/2", &mut setup);
    let obstacle = stationary_circle(0, 3, 5, false, "1/2", &mut setup);
    let query = departure(template, 4, vec![obstacle], 0, 8, &mut setup);
    let result = certify_departures(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(result.spans().len(), 2, "{:?}", result.spans());
    assert_eq!(
        result.spans()[0].range(),
        TickRange::new(Tick(0), Tick(5)).unwrap()
    );
    assert_eq!(result.spans()[0].class(), DepartureClass::CertifiedConflict);
    assert_eq!(
        result.spans()[1].range(),
        TickRange::new(Tick(5), Tick(8)).unwrap()
    );
    assert_eq!(result.spans()[1].class(), DepartureClass::CertifiedClear);
}

#[test]
fn d02_huge_clear_and_stationary_conflict_ranges_are_wholesale() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let far = stationary_circle(100, 0, 1, true, "1/2", &mut setup);
    let clear_query = departure(template, 1, vec![far], 0, 1_000_000_000_000, &mut setup);
    let clear =
        certify_departures(&clear_query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(clear.spans().len(), 1);
    assert_eq!(clear.spans()[0].class(), DepartureClass::CertifiedClear);
    assert!(clear.stats().counters.departure_slab_evaluations < 4);

    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let touching_tail = stationary_circle(0, 1, 2, true, "1/2", &mut setup);
    let conflict_query = departure(
        template,
        1,
        vec![touching_tail],
        1,
        1_000_000_000_000,
        &mut setup,
    );
    let conflict = certify_departures(
        &conflict_query,
        &mut WorkBudget::new(BudgetLimits::default()),
    )
    .unwrap();
    assert_eq!(conflict.spans().len(), 1);
    assert_eq!(
        conflict.spans()[0].class(),
        DepartureClass::CertifiedConflict
    );
}

#[test]
fn finite_motion_segment_proves_whole_conflict_range() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let obstacle = stationary_circle(0, 0, 100, false, "1/2", &mut setup);
    let query = departure(template, 1, vec![obstacle], 10, 20, &mut setup);
    let result = certify_departures(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(result.spans().len(), 1);
    assert_eq!(result.spans()[0].range(), query.range());
    assert_eq!(result.spans()[0].class(), DepartureClass::CertifiedConflict);
    assert!(result.stats().counters.departure_slab_evaluations < 20);
}

#[test]
fn departure_certificate_replays_the_complete_partition() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let far = stationary_circle(100, 0, 1, true, "1/2", &mut setup);
    let query = departure(template, 1, vec![far], 0, 100, &mut setup);
    let limits = BudgetLimits::default();
    let (result, certificate) =
        certify_departures_with_certificate(&query, &mut WorkBudget::new(limits)).unwrap();
    let certificate = certificate.expect("bounded departure query should fit its certificate cap");
    assert_eq!(certificate.spans(), result.spans());
    let mut verify_budget = WorkBudget::new(limits);
    assert!(verify_departure_certificate(&certificate, &query, &mut verify_budget).unwrap());

    let mut different_query_budget = WorkBudget::new(BudgetLimits::default());
    let different = departure(
        linear_circle(0, 1, 0, 0, "1/2", &mut different_query_budget),
        1,
        Vec::new(),
        0,
        100,
        &mut different_query_budget,
    );
    assert!(
        !verify_departure_certificate(&certificate, &different, &mut WorkBudget::new(limits))
            .unwrap()
    );
}

#[test]
fn midpoint_displacement_proves_clear_when_conservative_boxes_overlap() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let limits = footprint::NumericLimits::default();
    let minimum = Point2::new(
        r(-10, &mut setup),
        Rational::parse_canonical("-1/10", &limits, &mut setup).unwrap(),
    );
    let maximum = Point2::new(
        r(10, &mut setup),
        Rational::parse_canonical("1/10", &limits, &mut setup).unwrap(),
    );
    let body = Footprint::rectangle(
        &minimum,
        &maximum,
        &ModelLimits::default(),
        &limits,
        &mut setup,
    )
    .unwrap();
    let rotation = UnitRotation::new(
        Rational::parse_canonical("3/5", &limits, &mut setup).unwrap(),
        Rational::parse_canonical("4/5", &limits, &mut setup).unwrap(),
        &limits,
        &mut setup,
    )
    .unwrap();
    let candidate_pose = Pose::new(Point2::zero(), rotation.clone());
    let normal_offset = Point2::new(
        Rational::parse_canonical("-4/5", &limits, &mut setup).unwrap(),
        Rational::parse_canonical("3/5", &limits, &mut setup).unwrap(),
    );
    let obstacle_pose = Pose::new(normal_offset, rotation);
    let candidate_motion = Motion::stationary_with_tail(
        &candidate_pose,
        time(0, &mut setup),
        time(1, &mut setup),
        false,
        &ModelLimits::default(),
        &limits,
        &mut setup,
    )
    .unwrap();
    let obstacle_motion = Motion::stationary_with_tail(
        &obstacle_pose,
        time(0, &mut setup),
        time(1, &mut setup),
        false,
        &ModelLimits::default(),
        &limits,
        &mut setup,
    )
    .unwrap();
    let query = departure(
        Occupancy::new(body.clone(), Uncertainty::zero(), candidate_motion),
        1,
        vec![Occupancy::new(body, Uncertainty::zero(), obstacle_motion)],
        0,
        1,
        &mut setup,
    );
    let result = certify_departures(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(result.spans()[0].class(), DepartureClass::CertifiedClear);
    assert!(result.stats().counters.distance_primitive_tests > 0);
}

#[test]
fn zero_budget_and_empty_range_preserve_partition_contract() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let query = departure(template.clone(), 1, Vec::new(), 2, 6, &mut setup);
    let budget = BudgetLimits {
        departure_slab_evaluations: 0,
        ..BudgetLimits::default()
    };
    let result = certify_departures(&query, &mut WorkBudget::new(budget)).unwrap();
    assert_eq!(result.spans().len(), 1);
    assert_eq!(result.spans()[0].range(), query.range());
    assert_eq!(
        result.spans()[0].class(),
        DepartureClass::Indeterminate(footprint::UnknownReason::BudgetExhausted)
    );

    let empty = DepartureQuery::new(
        template,
        Tick(1),
        Vec::new(),
        TickRange::new(Tick(9), Tick(9)).unwrap(),
        config(),
        envelope(&mut setup),
        &mut setup,
    )
    .unwrap();
    let empty_result =
        certify_departures(&empty, &mut WorkBudget::new(BudgetLimits::zero())).unwrap();
    assert_eq!(empty_result.spans(), []);
    assert_eq!(empty_result.completion(), footprint::Completion::Complete);
}

#[test]
fn empty_departure_range_still_enforces_scene_size_limit() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/2", &mut setup);
    let obstacle = stationary_circle(10, 0, 1, true, "1/2", &mut setup);
    let mut limited_config = config();
    limited_config.model.max_scene_entries = 0;
    let result = DepartureQuery::new(
        template,
        Tick(1),
        vec![obstacle],
        TickRange::new(Tick(3), Tick(3)).unwrap(),
        limited_config,
        envelope(&mut setup),
        &mut setup,
    );
    assert_eq!(result, Err(footprint::ModelError::InputLimit));
}

#[test]
fn singleton_budget_exhaustion_marks_the_overall_result_incomplete() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 1, 0, 0, "1/10", &mut setup);
    let obstacle = linear_circle(0, 1, -1, 3, "1/10", &mut setup);
    let query = departure(template, 1, vec![obstacle], 0, 1, &mut setup);
    let limits = BudgetLimits {
        temporal_cell_evaluations: 0,
        ..BudgetLimits::default()
    };
    let result = certify_departures(&query, &mut WorkBudget::new(limits)).unwrap();
    assert_eq!(
        result.spans()[0].class(),
        DepartureClass::Indeterminate(footprint::UnknownReason::BudgetExhausted)
    );
    assert_eq!(result.completion(), footprint::Completion::BudgetExhausted);
}

#[test]
fn stationary_cells_include_closed_boundary_contact() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let body = circle("1/2", &mut setup);
    let candidate_pose = Pose::new(point(0, 0, &mut setup), UnitRotation::identity());
    let obstacle = stationary_circle(0, 2, 3, false, "1/2", &mut setup);
    let query = StationaryQuery::new(
        body,
        candidate_pose,
        Uncertainty::zero(),
        vec![obstacle],
        TickRange::new(Tick(0), Tick(6)).unwrap(),
        config(),
        envelope(&mut setup),
    )
    .unwrap();
    let result = stationary_windows(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    let conflict_ranges: Vec<_> = result
        .spans()
        .iter()
        .filter(|span| span.class() == DepartureClass::CertifiedConflict)
        .map(footprint::DepartureSpan::range)
        .collect();
    assert_eq!(
        conflict_ranges,
        vec![TickRange::new(Tick(1), Tick(4)).unwrap()]
    );
}

#[test]
fn range_validation_rejects_duration_overflow_at_max_tick() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 4, -2, 2, "1/2", &mut setup);
    let result = DepartureQuery::new(
        template,
        Tick(4),
        Vec::new(),
        TickRange::new(Tick(u64::MAX - 3), Tick(u64::MAX)).unwrap(),
        config(),
        envelope(&mut setup),
        &mut setup,
    );
    assert_eq!(result.err(), Some(footprint::ModelError::InputLimit));
}

#[test]
fn forever_stationary_query_partitions_prefix_and_proves_tail() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let body = circle("1/2", &mut setup);
    let pose = Pose::new(point(0, 0, &mut setup), UnitRotation::identity());
    let obstacle = stationary_circle(10, 2, 3, true, "1/2", &mut setup);
    let query = StationaryQuery::new_forever(
        body.clone(),
        pose.clone(),
        Uncertainty::zero(),
        vec![obstacle],
        Tick(0),
        config(),
        envelope(&mut setup),
    )
    .unwrap();
    let result = stationary_windows(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(result.spans().last().unwrap().range().hi(), Tick(4));
    assert_eq!(result.tail().unwrap().start(), Tick(4));
    assert_eq!(
        result.tail().unwrap().class(),
        DepartureClass::CertifiedClear
    );

    let obstacle = stationary_circle(0, 2, 3, true, "1/2", &mut setup);
    let query = StationaryQuery::new_forever(
        body,
        pose,
        Uncertainty::zero(),
        vec![obstacle],
        Tick(0),
        config(),
        envelope(&mut setup),
    )
    .unwrap();
    let result = stationary_windows(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(
        result.tail().unwrap().class(),
        DepartureClass::CertifiedConflict
    );
}

#[test]
fn scene_permutations_preserve_spans_and_work_counts() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let template = linear_circle(0, 4, -2, 2, "1/2", &mut setup);
    let near = stationary_circle(0, 3, 5, false, "1/2", &mut setup);
    let far = stationary_circle(100, 0, 5, false, "1/2", &mut setup);
    let first = departure(
        template.clone(),
        4,
        vec![near.clone(), far.clone()],
        0,
        8,
        &mut setup,
    );
    let second = departure(template, 4, vec![far, near], 0, 8, &mut setup);
    let first_result =
        certify_departures(&first, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    let second_result =
        certify_departures(&second, &mut WorkBudget::new(BudgetLimits::default())).unwrap();
    assert_eq!(first_result, second_result);
}

#[test]
fn randomized_linear_circle_departures_match_closed_interval_oracle() {
    let mut seed = 0xD1CE_BA5E_u64;
    for _ in 0..300 {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let x = i64::try_from((seed >> 32) % 9).unwrap() - 4;
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let start = i64::try_from((seed >> 32) % 7).unwrap();
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let end = start + 1 + i64::try_from((seed >> 32) % 4).unwrap();

        let mut setup = WorkBudget::new(BudgetLimits::default());
        let template = linear_circle(0, 4, -2, 2, "1/2", &mut setup);
        let obstacle = stationary_circle(x, start, end, false, "1/2", &mut setup);
        let query = departure(template, 4, vec![obstacle], 0, 8, &mut setup);
        let result =
            certify_departures(&query, &mut WorkBudget::new(BudgetLimits::default())).unwrap();

        let contact_exists = (-3..4).contains(&x);
        let local_lo = (x + 1).max(0);
        let local_hi = (x + 3).min(4);
        let expected_lo = (start - local_hi).max(0);
        let expected_hi = (end - local_lo).min(7);
        for departure in 0..8 {
            let expected_conflict = contact_exists
                && expected_lo <= expected_hi
                && departure >= expected_lo
                && departure <= expected_hi;
            let actual = result
                .spans()
                .iter()
                .find(|span| {
                    departure >= i64::try_from(span.range().lo().0).unwrap()
                        && departure < i64::try_from(span.range().hi().0).unwrap()
                })
                .unwrap()
                .class();
            assert_eq!(
                actual == DepartureClass::CertifiedConflict,
                expected_conflict,
                "x={x}, active=[{start},{end}], departure={departure}, spans={:?}",
                result.spans()
            );
        }
    }
}
