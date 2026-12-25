use footprint::{
    BudgetLimits, EnvelopeOptions, Footprint, ModelLimits, Motion, Occupancy, OccupancyId,
    PairOutcome, Point2, Pose, QueryConfig, Rational, Scene, SceneIndex, SceneOutcome,
    SceneVersion, Time, TimeWindow, Translation, Uncertainty, UnitRotation, WorkBudget,
    classify_pair, classify_scene,
};

fn r(value: &str, budget: &mut WorkBudget) -> Rational {
    Rational::parse_canonical(value, &footprint::NumericLimits::default(), budget).unwrap()
}

fn t(value: &str, budget: &mut WorkBudget) -> Time {
    Time::new(
        r(value, budget),
        &footprint::NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn p(x: &str, y: &str, budget: &mut WorkBudget) -> Point2 {
    Point2::new(r(x, budget), r(y, budget))
}

fn config() -> QueryConfig {
    QueryConfig::new("map".into(), "m".into(), "s".into()).unwrap()
}

fn window(start: &str, end: &str, budget: &mut WorkBudget) -> TimeWindow {
    TimeWindow::new(
        t(start, budget),
        t(end, budget),
        &footprint::NumericLimits::default(),
        budget,
    )
    .unwrap()
}

fn circle_motion(x0: &str, x1: &str, start: &str, end: &str, budget: &mut WorkBudget) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let footprint = Footprint::circle(
        p("0/1", "0/1", budget),
        r("1/4", budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    let segment = footprint::Segment::new(
        t(start, budget),
        t(end, budget),
        Translation::Linear(Box::new([p(x0, "0/1", budget), p(x1, "0/1", budget)])),
        footprint::Rotation::Constant(UnitRotation::identity()),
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

fn fixed_circle(x: &str, budget: &mut WorkBudget) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let footprint = Footprint::circle(
        p("0/1", "0/1", budget),
        r("1/4", budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    let motion = Motion::stationary(
        &Pose::new(p(x, "0/1", budget), UnitRotation::identity()),
        t("0/1", budget),
        t("4/1", budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    Occupancy::new(footprint, Uncertainty::zero(), motion)
}

fn fixed_circle_with_tail(x: &str, budget: &mut WorkBudget) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let body = Footprint::circle(
        p("0/1", "0/1", budget),
        r("1/4", budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    let pose = Pose::new(p(x, "0/1", budget), UnitRotation::identity());
    let motion = Motion::stationary_with_tail(
        &pose,
        t("0/1", budget),
        t("1/1", budget),
        true,
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .unwrap();
    Occupancy::new(body, Uncertainty::zero(), motion)
}

fn options(budget: &mut WorkBudget) -> EnvelopeOptions {
    EnvelopeOptions::new(r("0/1", budget), 0).unwrap()
}

#[test]
fn scene_order_duplicates_exclusions_and_version_binding_are_deterministic() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let far = fixed_circle("10/1", &mut setup);
    let near = fixed_circle("1/4", &mut setup);
    let scene = Scene::new(
        SceneVersion::new(7),
        vec![
            (OccupancyId::new(20), far),
            (OccupancyId::new(10), near.clone()),
        ],
        config(),
    )
    .unwrap();
    assert_eq!(scene.entries()[0].id(), OccupancyId::new(10));
    assert!(
        Scene::new(
            SceneVersion::new(8),
            vec![
                (OccupancyId::new(1), near.clone()),
                (OccupancyId::new(1), near.clone())
            ],
            config(),
        )
        .is_err()
    );
    let index = SceneIndex::build(&scene, &options(&mut setup), &mut setup).unwrap();
    let candidate = fixed_circle("0/1", &mut setup);
    let query = window("0/1", "4/1", &mut setup);
    let outcome = classify_scene(
        &scene,
        &index,
        OccupancyId::new(99),
        &candidate,
        &query,
        &[OccupancyId::new(20), OccupancyId::new(20)],
        &mut WorkBudget::new(BudgetLimits::default()),
    )
    .unwrap();
    let SceneOutcome::Conflict {
        occupancy_id,
        candidate_ids,
        exclusions,
        ..
    } = outcome
    else {
        panic!("near scene occupancy must conflict")
    };
    assert_eq!(occupancy_id, OccupancyId::new(10));
    assert_eq!(candidate_ids, vec![OccupancyId::new(10)]);
    assert_eq!(exclusions, vec![OccupancyId::new(20)]);

    let other = Scene::new(
        SceneVersion::new(8),
        scene
            .entries()
            .iter()
            .map(|entry| (entry.id(), entry.occupancy().clone()))
            .collect(),
        config(),
    )
    .unwrap();
    assert!(matches!(
        classify_scene(
            &other,
            &index,
            OccupancyId::new(99),
            &candidate,
            &query,
            &[],
            &mut WorkBudget::new(BudgetLimits::default())
        ),
        Err(footprint::QueryError::WrongSceneVersion)
    ));
}

#[test]
fn index_filters_disjoint_time_and_includes_closed_boundaries() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let scene_entry = circle_motion("1/1", "0/1", "0/1", "1/1", &mut setup);
    let scene = Scene::new(
        SceneVersion::new(1),
        vec![(OccupancyId::new(1), scene_entry)],
        config(),
    )
    .unwrap();
    let index = SceneIndex::build(&scene, &options(&mut setup), &mut setup).unwrap();
    let disjoint = circle_motion("0/1", "1/1", "2/1", "3/1", &mut setup);
    let disjoint_query = window("2/1", "3/1", &mut setup);
    let clear = classify_scene(
        &scene,
        &index,
        OccupancyId::new(2),
        &disjoint,
        &disjoint_query,
        &[],
        &mut WorkBudget::new(BudgetLimits::default()),
    )
    .unwrap();
    assert!(
        matches!(clear, SceneOutcome::CertifiedClear { candidate_ids, .. } if candidate_ids.is_empty())
    );

    let touching_time = circle_motion("0/1", "0/1", "1/1", "2/1", &mut setup);
    let touching_query = window("1/1", "2/1", &mut setup);
    let boundary = classify_scene(
        &scene,
        &index,
        OccupancyId::new(3),
        &touching_time,
        &touching_query,
        &[],
        &mut WorkBudget::new(BudgetLimits::default()),
    )
    .unwrap();
    assert!(
        matches!(boundary, SceneOutcome::Conflict { .. }),
        "{boundary:?}"
    );
}

#[test]
fn indexed_results_agree_with_pairwise_classification() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let mut entries = Vec::new();
    for i in 0..24_i32 {
        let x = i * 3;
        let occupancy = fixed_circle(&format!("{x}/1"), &mut setup);
        entries.push((OccupancyId::new(u64::try_from(i + 1).unwrap()), occupancy));
    }
    let scene = Scene::new(SceneVersion::new(2), entries, config()).unwrap();
    let index = SceneIndex::build(&scene, &options(&mut setup), &mut setup).unwrap();
    let query = window("0/1", "4/1", &mut setup);
    for i in 0..24_i32 {
        let candidate = fixed_circle(&format!("{}/1", i * 3), &mut setup);
        let mut conflict = false;
        for entry in scene.entries() {
            let result = classify_pair(
                &candidate,
                entry.occupancy(),
                &query,
                &config(),
                false,
                &mut WorkBudget::new(BudgetLimits::default()),
            )
            .unwrap();
            conflict |= matches!(result, PairOutcome::Conflict { .. });
        }
        let indexed = classify_scene(
            &scene,
            &index,
            OccupancyId::new(100 + u64::try_from(i).unwrap()),
            &candidate,
            &query,
            &[],
            &mut WorkBudget::new(BudgetLimits::default()),
        )
        .unwrap();
        assert_eq!(matches!(indexed, SceneOutcome::Conflict { .. }), conflict);
    }
}

#[test]
fn index_covers_stationary_tails_and_budget_limits_fail_closed() {
    let mut setup = WorkBudget::new(BudgetLimits::default());
    let scene = Scene::new(
        SceneVersion::new(4),
        vec![(
            OccupancyId::new(1),
            fixed_circle_with_tail("0/1", &mut setup),
        )],
        config(),
    )
    .unwrap();
    let index = SceneIndex::build(&scene, &options(&mut setup), &mut setup).unwrap();
    assert!(
        index
            .boxes()
            .iter()
            .any(|entry| matches!(entry.end(), footprint::TimeEnd::Forever))
    );
    let candidate = fixed_circle("0/1", &mut setup);
    let late_query = window("3/1", "4/1", &mut setup);
    let tail_conflict = classify_scene(
        &scene,
        &index,
        OccupancyId::new(2),
        &candidate,
        &late_query,
        &[],
        &mut WorkBudget::new(BudgetLimits::default()),
    )
    .unwrap();
    assert!(matches!(tail_conflict, SceneOutcome::Conflict { .. }));

    let no_index_visits = BudgetLimits {
        index_box_visits: 0,
        ..BudgetLimits::default()
    };
    assert_eq!(
        SceneIndex::build(
            &scene,
            &options(&mut setup),
            &mut WorkBudget::new(no_index_visits)
        )
        .err(),
        Some(footprint::IndexBuildError::BudgetExhausted)
    );

    let query_result = classify_scene(
        &scene,
        &index,
        OccupancyId::new(2),
        &candidate,
        &late_query,
        &[],
        &mut WorkBudget::new(no_index_visits),
    )
    .unwrap();
    assert!(matches!(
        query_result,
        SceneOutcome::Undetermined {
            reason: footprint::UnknownReason::BudgetExhausted,
            ..
        }
    ));
}
