#![cfg(feature = "serde")]
//! Golden fixtures for exact rational arithmetic, canonical DTOs, and
//! deterministic work accounting.

use footprint::dto::ValidateRequestDto;
use footprint::{BudgetCounter, ModelError, NumericLimits, Rational, ScalarError, WorkBudget};
use serde_json::Value;
use std::cmp::Ordering;
use std::fs;
use std::path::PathBuf;

fn fixture(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures")
        .join(name);
    fs::read_to_string(path).expect("fixture readable")
}

#[test]
fn golden_scalar_and_counters() {
    let text = fixture("stage0_scalar.json");
    let mut value: Value = serde_json::from_str(&text).unwrap();
    let operations = value
        .as_object_mut()
        .unwrap()
        .remove("operations")
        .expect("operations in fixture");
    let expected = value
        .as_object_mut()
        .unwrap()
        .remove("expected_counters")
        .expect("expected_counters in fixture");

    let request: ValidateRequestDto = serde_json::from_value(value).unwrap();
    let (config, mut budget, outcome) = request.validate().unwrap();
    assert_eq!(outcome.status, "valid");
    assert_eq!(outcome.frame, "warehouse");
    assert_eq!(outcome.length_unit, "m");
    assert_eq!(outcome.time_unit, "tick");
    assert_eq!(outcome.window_start, "0/1");
    assert_eq!(outcome.window_end, "10/1");
    assert_eq!(
        outcome.accepted_rational_samples,
        ["-2/3", "7/1", "0/1", "18446744073709551615/1"]
    );
    assert_eq!(config.numeric, NumericLimits::default());

    let limits = config.numeric;
    for op in operations.as_array().unwrap() {
        let kind = op["op"].as_str().unwrap();
        let expected_text = op["expected"].as_str().unwrap();
        let a = Rational::parse_canonical(op["a"].as_str().unwrap(), &limits, &mut budget).unwrap();
        match kind {
            "cmp" => {
                let b = Rational::parse_canonical(op["b"].as_str().unwrap(), &limits, &mut budget)
                    .unwrap();
                let order = match a.cmp_checked(&b, &limits, &mut budget).unwrap() {
                    Ordering::Less => "Less",
                    Ordering::Equal => "Equal",
                    Ordering::Greater => "Greater",
                };
                assert_eq!(order, expected_text);
            }
            "neg" => {
                assert_eq!(
                    a.neg(&limits, &mut budget).unwrap().to_canonical_string(),
                    expected_text
                );
            }
            binary => {
                let b = Rational::parse_canonical(op["b"].as_str().unwrap(), &limits, &mut budget)
                    .unwrap();
                let result = match binary {
                    "add" => a.add(&b, &limits, &mut budget),
                    "sub" => a.sub(&b, &limits, &mut budget),
                    "mul" => a.mul(&b, &limits, &mut budget),
                    "div" => a.div(&b, &limits, &mut budget),
                    other => panic!("unknown op {other}"),
                }
                .unwrap();
                assert_eq!(result.to_canonical_string(), expected_text);
            }
        }
    }

    let c = budget.counters();
    assert_eq!(c.scalar_ops, expected["scalar_ops"].as_u64().unwrap());
    assert_eq!(
        c.scalar_comparisons,
        expected["scalar_comparisons"].as_u64().unwrap()
    );
    assert_eq!(
        c.scalar_normalizations,
        expected["scalar_normalizations"].as_u64().unwrap()
    );
    assert_eq!(c.total(), u128::from(expected["total"].as_u64().unwrap()));
    assert_eq!(budget.stats().max_refinement_depth_reached, 0);
}

#[test]
fn golden_rejects_malformed_or_limited_requests() {
    let mut base: Value = serde_json::from_str(&fixture("stage0_scalar.json")).unwrap();
    let obj = base.as_object_mut().unwrap();
    obj.remove("operations");
    obj.remove("expected_counters");

    let mut reversed = base.clone();
    reversed["window"] = serde_json::json!({"start": "10/1", "end": "0/1"});
    let dto: ValidateRequestDto = serde_json::from_value(reversed).unwrap();
    assert_eq!(dto.validate().err(), Some(ModelError::InvalidWindow));

    let mut tight = base.clone();
    tight["limits"]["numeric"]["input_bits"] = serde_json::json!(2);
    let dto: ValidateRequestDto = serde_json::from_value(tight).unwrap();
    assert_eq!(dto.validate().err(), Some(ModelError::InputLimit));

    let mut zero = base.clone();
    zero["limits"]["budget"] = serde_json::json!({
        "candidate_entries": 0, "index_box_visits": 0, "segment_pair_visits": 0,
        "part_pair_static_calls": 0, "distance_primitive_tests": 0,
        "scalar_ops": 0, "scalar_comparisons": 0, "scalar_normalizations": 0,
        "temporal_cell_evaluations": 0, "departure_slab_evaluations": 0,
        "envelope_cells": 0, "certificate_bytes": 0,
        "max_refinement_depth": 0, "max_result_spans": 0
    });
    let dto: ValidateRequestDto = serde_json::from_value(zero).unwrap();
    assert_eq!(dto.validate().err(), Some(ModelError::InputLimit));

    let mut unknown = base.clone();
    unknown["unexpected_field"] = serde_json::json!(true);
    assert!(serde_json::from_value::<ValidateRequestDto>(unknown).is_err());

    let mut noncanonical = base;
    noncanonical["rational_samples"] = serde_json::json!(["2/4"]);
    assert!(serde_json::from_value::<ValidateRequestDto>(noncanonical).is_err());
}

#[test]
fn zero_budget_refuses_every_scalar_operation() {
    let mut budget = WorkBudget::new(footprint::BudgetLimits::zero());
    let limits = NumericLimits::default();
    assert_eq!(
        Rational::from_i64(1, &limits, &mut budget),
        Err(ScalarError::BudgetExhausted)
    );
    assert_eq!(budget.counters().scalar_ops, 0);
    assert_eq!(
        budget.charge(BudgetCounter::CandidateEntries),
        Err(footprint::BudgetError {
            counter: BudgetCounter::CandidateEntries
        })
    );
    assert_eq!(budget.counters().candidate_entries, 0);
}
