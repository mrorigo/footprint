use core::cmp::Ordering;
use footprint::{
    BudgetLimits, EnvelopeOptions, EnvelopeStatus, Footprint, ModelError, ModelLimits, Motion,
    NumericLimits, Occupancy, Point2, Pose, Rational, Rotation, Segment, StaticOutcome, Time,
    TimeWindow, Translation, Uncertainty, UnitRotation, WorkBudget, static_relation, swept_boxes,
};

fn rational(value: &str, budget: &mut WorkBudget) -> Rational {
    Rational::parse_canonical(value, &NumericLimits::default(), budget).unwrap()
}

fn time(value: &str, budget: &mut WorkBudget) -> Time {
    Time::new(rational(value, budget), &NumericLimits::default(), budget).unwrap()
}

fn point(x: &str, y: &str, budget: &mut WorkBudget) -> Point2 {
    Point2::new(rational(x, budget), rational(y, budget))
}

fn thin_rod(budget: &mut WorkBudget) -> Footprint {
    let min = point("0/1", "-1/10", budget);
    let max = point("2/1", "1/10", budget);
    Footprint::rectangle(
        &min,
        &max,
        &ModelLimits::default(),
        &NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn rotation_chart_motion(budget: &mut WorkBudget) -> Motion {
    let segment = Segment::new(
        time("0/1", budget),
        time("1/1", budget),
        Translation::Linear(Box::new([
            point("0/1", "0/1", budget),
            point("0/1", "0/1", budget),
        ])),
        Rotation::Chart {
            quadrant: 0,
            z0: rational("-1/1", budget),
            z1: rational("0/1", budget),
        },
        &NumericLimits::default(),
        budget,
    )
    .unwrap();
    Motion::new(
        vec![segment],
        false,
        &ModelLimits::default(),
        &NumericLimits::default(),
        budget,
    )
    .unwrap()
}

#[test]
fn m01_chart_endpoints_are_exact_unit_rotations() {
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let rotation = Rotation::Chart {
        quadrant: 0,
        z0: rational("0/1", &mut budget),
        z1: rational("1/1", &mut budget),
    };
    let start = rotation
        .evaluate(&Rational::zero(), &NumericLimits::default(), &mut budget)
        .unwrap();
    let end = rotation
        .evaluate(&Rational::one(), &NumericLimits::default(), &mut budget)
        .unwrap();
    assert_eq!(start.cos(), &Rational::one());
    assert!(start.sin().is_zero());
    assert!(end.cos().is_zero());
    assert_eq!(end.sin(), &Rational::one());
    assert_eq!(
        end.cos()
            .cmp_checked(&Rational::zero(), &NumericLimits::default(), &mut budget)
            .unwrap(),
        Ordering::Equal
    );
    let adjacent = Rotation::Chart {
        quadrant: 1,
        z0: rational("0/1", &mut budget),
        z1: rational("1/1", &mut budget),
    };
    let next_start = adjacent
        .evaluate(&Rational::zero(), &NumericLimits::default(), &mut budget)
        .unwrap();
    assert_eq!(end, next_start);
}

#[test]
fn m01_motion_rejects_pose_discontinuity_and_segment_limit() {
    let limits = NumericLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let first = Segment::new(
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        Translation::Linear(Box::new([
            point("0/1", "0/1", &mut budget),
            point("1/1", "0/1", &mut budget),
        ])),
        Rotation::Constant(UnitRotation::identity()),
        &limits,
        &mut budget,
    )
    .unwrap();
    let discontinuous = Segment::new(
        time("1/1", &mut budget),
        time("2/1", &mut budget),
        Translation::Linear(Box::new([
            point("2/1", "0/1", &mut budget),
            point("3/1", "0/1", &mut budget),
        ])),
        Rotation::Constant(UnitRotation::identity()),
        &limits,
        &mut budget,
    )
    .unwrap();
    assert_eq!(
        Motion::new(
            vec![first.clone(), discontinuous],
            false,
            &ModelLimits::default(),
            &limits,
            &mut budget,
        )
        .err(),
        Some(ModelError::DiscontinuousMotion)
    );
    let one_segment = ModelLimits {
        max_segments: 1,
        ..ModelLimits::default()
    };
    assert_eq!(
        Motion::new(
            vec![first.clone(), first],
            false,
            &one_segment,
            &limits,
            &mut budget
        )
        .err(),
        Some(ModelError::UnsupportedModel)
    );
}

#[test]
fn m02_cubic_bezier_midpoint_and_subdivision_cover_samples() {
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let curve = Translation::Cubic(Box::new([
        point("0/1", "0/1", &mut budget),
        point("1/1", "2/1", &mut budget),
        point("2/1", "2/1", &mut budget),
        point("3/1", "0/1", &mut budget),
    ]));
    let midpoint = curve
        .evaluate(
            &rational("1/2", &mut budget),
            &NumericLimits::default(),
            &mut budget,
        )
        .unwrap();
    assert_eq!(midpoint, point("3/2", "3/2", &mut budget));

    let segment = Segment::new(
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        curve,
        Rotation::Constant(UnitRotation::identity()),
        &NumericLimits::default(),
        &mut budget,
    )
    .unwrap();
    let footprint = Footprint::circle(
        point("0/1", "0/1", &mut budget),
        rational("1/10", &mut budget),
        &ModelLimits::default(),
        &NumericLimits::default(),
        &mut budget,
    )
    .unwrap();
    let occupancy = Occupancy::new(
        footprint,
        Uncertainty::zero(),
        Motion::new(
            vec![segment],
            false,
            &ModelLimits::default(),
            &NumericLimits::default(),
            &mut budget,
        )
        .unwrap(),
    );
    let query = TimeWindow::new(
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        &NumericLimits::default(),
        &mut budget,
    )
    .unwrap();
    let options = EnvelopeOptions::new(rational("1/4", &mut budget), 8).unwrap();
    let envelope = swept_boxes(
        &occupancy,
        &query,
        &options,
        &NumericLimits::default(),
        &mut budget,
    )
    .unwrap();
    assert_eq!(envelope.status(), EnvelopeStatus::Complete);
    let boxes = envelope.envelope().unwrap().boxes();
    for numerator in 0..=16 {
        let sample = Rational::from_i64(numerator, &NumericLimits::default(), &mut budget)
            .unwrap()
            .div(
                &rational("16/1", &mut budget),
                &NumericLimits::default(),
                &mut budget,
            )
            .unwrap();
        let sample_time =
            Time::new(sample.clone(), &NumericLimits::default(), &mut budget).unwrap();
        let placed = occupancy
            .placed_at(&sample_time, &NumericLimits::default(), &mut budget)
            .unwrap();
        let core = placed
            .part_placements(&NumericLimits::default(), &mut budget)
            .unwrap();
        assert!(boxes.iter().any(|entry| {
            entry
                .time()
                .contains(&sample_time, &NumericLimits::default(), &mut budget)
                .unwrap()
                && entry
                    .bounds()
                    .contains(
                        match core[0].core() {
                            footprint::ConvexCore::Point(p) => p,
                            footprint::ConvexCore::Polygon(poly) => &poly.vertices()[0],
                        },
                        &NumericLimits::default(),
                        &mut budget,
                    )
                    .unwrap()
        }));
    }
}

#[test]
fn b01_rotating_rod_envelope_contains_endpoint_and_budget_fallback_is_coarse() {
    let limits = NumericLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let rod = Occupancy::new(
        thin_rod(&mut budget),
        Uncertainty::zero(),
        rotation_chart_motion(&mut budget),
    );
    let query = TimeWindow::new(
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        &limits,
        &mut budget,
    )
    .unwrap();
    let options = EnvelopeOptions::new(rational("1/20", &mut budget), 8).unwrap();
    let envelope = swept_boxes(&rod, &query, &options, &limits, &mut budget).unwrap();
    let endpoint = point("2/1", "0/1", &mut budget);
    assert!(envelope.envelope().unwrap().boxes().iter().any(|entry| {
        entry
            .bounds()
            .contains(&endpoint, &limits, &mut budget)
            .unwrap()
    }));

    let circle = Footprint::circle(
        endpoint,
        rational("1/10", &mut budget),
        &ModelLimits::default(),
        &limits,
        &mut budget,
    )
    .unwrap();
    let fixed_motion = Motion::stationary(
        &Pose::identity(),
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        &ModelLimits::default(),
        &limits,
        &mut budget,
    )
    .unwrap();
    let fixed = Occupancy::new(circle, Uncertainty::zero(), fixed_motion);
    let at_end = time("1/1", &mut budget);
    let mut static_budget = WorkBudget::new(BudgetLimits::default());
    let moving = rod.placed_at(&at_end, &limits, &mut static_budget).unwrap();
    let fixed = fixed
        .placed_at(&at_end, &limits, &mut static_budget)
        .unwrap();
    assert!(
        matches!(static_relation(&moving, &fixed, &limits, &mut static_budget).unwrap(), StaticOutcome::Classified(relation) if relation.is_contact_or_overlap())
    );

    let mut exhausted_refinement_budget = WorkBudget::new(BudgetLimits {
        envelope_cells: 1,
        ..BudgetLimits::default()
    });
    let coarse = swept_boxes(
        &rod,
        &query,
        &options,
        &limits,
        &mut exhausted_refinement_budget,
    )
    .unwrap();
    assert_eq!(coarse.status(), EnvelopeStatus::Coarse);
    assert!(coarse.envelope().is_some());

    let mut zero_budget = WorkBudget::new(BudgetLimits {
        envelope_cells: 0,
        ..BudgetLimits::default()
    });
    let unknown = swept_boxes(&rod, &query, &options, &limits, &mut zero_budget).unwrap();
    assert_eq!(unknown.status(), EnvelopeStatus::Indeterminate);
    assert!(unknown.envelope().is_none());
}

#[test]
fn stationary_tail_is_bounded_without_subdivision() {
    let limits = NumericLimits::default();
    let mut budget = WorkBudget::new(BudgetLimits::default());
    let footprint = Footprint::circle(
        point("1/1", "2/1", &mut budget),
        rational("1/2", &mut budget),
        &ModelLimits::default(),
        &limits,
        &mut budget,
    )
    .unwrap();
    let motion = Motion::stationary_with_tail(
        &Pose::identity(),
        time("0/1", &mut budget),
        time("1/1", &mut budget),
        true,
        &ModelLimits::default(),
        &limits,
        &mut budget,
    )
    .unwrap();
    let occupancy = Occupancy::new(footprint, Uncertainty::zero(), motion);
    let window = TimeWindow::new(
        time("3/1", &mut budget),
        time("5/1", &mut budget),
        &limits,
        &mut budget,
    )
    .unwrap();
    let options = EnvelopeOptions::new(Rational::zero(), 0).unwrap();
    let result = swept_boxes(&occupancy, &window, &options, &limits, &mut budget).unwrap();
    assert_eq!(result.status(), EnvelopeStatus::Complete);
    assert_eq!(result.envelope().unwrap().boxes()[0].time(), &window);
    assert_eq!(result.envelope().unwrap().boxes().len(), 1);
}
