//! Measure sparse scene index construction and candidate reduction.
use footprint::{
    BudgetLimits, EnvelopeOptions, Footprint, ModelLimits, Motion, Occupancy, OccupancyId, Point2,
    Pose, QueryConfig, Rational, Scene, SceneIndex, Time, TimeWindow, Uncertainty, WorkBudget,
    classify_scene,
};
use std::time::Instant;

fn scalar(value: i64, budget: &mut WorkBudget) -> Rational {
    Rational::from_i64(value, &footprint::NumericLimits::default(), budget)
        .expect("bounded integer")
}

fn time(value: i64, budget: &mut WorkBudget) -> Time {
    Time::new(
        scalar(value, budget),
        &footprint::NumericLimits::default(),
        budget,
    )
    .expect("time")
}

fn occupancy(x: i64, budget: &mut WorkBudget) -> Occupancy {
    let limits = footprint::NumericLimits::default();
    let body = Footprint::circle(
        Point2::new(Rational::zero(), Rational::zero()),
        scalar(1, budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .expect("circle");
    let pose = Pose::new(
        Point2::new(scalar(x, budget), Rational::zero()),
        footprint::UnitRotation::identity(),
    );
    let motion = Motion::stationary(
        &pose,
        time(0, budget),
        time(10, budget),
        &ModelLimits::default(),
        &limits,
        budget,
    )
    .expect("motion");
    Occupancy::new(body, Uncertainty::zero(), motion)
}

fn main() {
    let options = EnvelopeOptions::new(Rational::zero(), 0).expect("envelope options");
    let config = QueryConfig::new("map".into(), "m".into(), "s".into()).expect("config");
    for size in [10_i64, 100, 1_000, 10_000] {
        let mut build_budget = WorkBudget::new(BudgetLimits::default());
        let entries = (0..size)
            .map(|id| {
                (
                    OccupancyId::new(u64::try_from(id + 1).expect("positive ID")),
                    occupancy(id * 10, &mut build_budget),
                )
            })
            .collect();
        let scene =
            Scene::new(footprint::SceneVersion::new(1), entries, config.clone()).expect("scene");
        let build_start = Instant::now();
        let index = SceneIndex::build(&scene, &options, &mut build_budget).expect("index");
        let build_elapsed = build_start.elapsed();
        let candidate = occupancy(0, &mut build_budget);
        let query = TimeWindow::new(
            time(0, &mut build_budget),
            time(10, &mut build_budget),
            &config.numeric,
            &mut build_budget,
        )
        .expect("window");
        let query_start = Instant::now();
        let result = classify_scene(
            &scene,
            &index,
            OccupancyId::new(0),
            &candidate,
            &query,
            &[],
            &mut WorkBudget::new(BudgetLimits::default()),
        )
        .expect("query");
        let query_elapsed = query_start.elapsed();
        let (candidate_count, visits) = match result {
            footprint::SceneOutcome::Conflict {
                candidate_ids,
                stats,
                ..
            }
            | footprint::SceneOutcome::CertifiedClear {
                candidate_ids,
                stats,
                ..
            }
            | footprint::SceneOutcome::Undetermined {
                candidate_ids,
                stats,
                ..
            } => (candidate_ids.len(), stats.counters.index_box_visits),
        };
        println!(
            "n={size} boxes={} build_ms={:.3} query_us={:.3} broad_phase_candidates={candidate_count} brute_pairs={size} index_box_visits={visits}",
            index.box_count(),
            build_elapsed.as_secs_f64() * 1000.0,
            query_elapsed.as_secs_f64() * 1_000_000.0
        );
    }
}
