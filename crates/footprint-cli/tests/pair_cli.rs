use serde_json::Value;
use std::fs;
use std::process::Command;

fn fixture(name: &str) -> &'static str {
    match name {
        "clear" => include_str!("../../../tests/fixtures/stage3_pair_clear.json"),
        "conflict" => include_str!("../../../tests/fixtures/stage3_pair_conflict.json"),
        "swept" => include_str!("../../../tests/fixtures/stage3_swept_boxes.json"),
        _ => unreachable!(),
    }
}

fn temp_file(suffix: &str, content: &str) -> std::path::PathBuf {
    let path = std::env::temp_dir().join(format!(
        "footprint-pair-query-{}-{suffix}.json",
        std::process::id()
    ));
    fs::write(&path, content).unwrap();
    path
}

#[test]
fn pair_clear_certificate_verifies_and_rejects_stale_request() {
    let request_path = temp_file("clear-request", fixture("clear"));
    let output = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args(["pair", request_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(output.status.code(), Some(0));
    let result: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(result["status"], "certified_clear");
    let certificate = result["certificate"].clone();
    let certificate_path = temp_file("certificate", &certificate.to_string());

    let verified = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args([
            "verify",
            request_path.to_str().unwrap(),
            certificate_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert_eq!(verified.status.code(), Some(0));
    let verified: Value = serde_json::from_slice(&verified.stdout).unwrap();
    assert_eq!(verified["status"], "verified");

    let mut stale: Value = serde_json::from_str(fixture("clear")).unwrap();
    stale["frame"] = Value::String("other-map".to_owned());
    let stale_path = temp_file("stale-request", &stale.to_string());
    let rejected = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args([
            "verify",
            stale_path.to_str().unwrap(),
            certificate_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert_eq!(rejected.status.code(), Some(5));
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(certificate_path);
    let _ = fs::remove_file(stale_path);
}

#[test]
fn pair_conflict_and_swept_box_exit_statuses_are_explicit() {
    let conflict_path = temp_file("conflict-request", fixture("conflict"));
    let conflict = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args(["pair", conflict_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(conflict.status.code(), Some(2));
    let conflict: Value = serde_json::from_slice(&conflict.stdout).unwrap();
    assert_eq!(conflict["status"], "conflict");
    assert_eq!(conflict["witness"]["time"], "0/1");

    let swept_path = temp_file("swept-request", fixture("swept"));
    let swept = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args(["swept-boxes", swept_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert_eq!(swept.status.code(), Some(0));
    let swept: Value = serde_json::from_slice(&swept.stdout).unwrap();
    assert_eq!(swept["occupancy_id"], "7");
    assert_eq!(swept["boxes"].as_array().unwrap().len(), 2);
    let _ = fs::remove_file(conflict_path);
    let _ = fs::remove_file(swept_path);
}

#[test]
fn occupancy_input_order_does_not_change_pair_result_or_counters() {
    let original = temp_file("order-original", fixture("clear"));
    let mut reversed: Value = serde_json::from_str(fixture("clear")).unwrap();
    let source: Value = serde_json::from_str(fixture("clear")).unwrap();
    reversed["occupancies"][0] = source["occupancies"][1].clone();
    reversed["occupancies"][1] = source["occupancies"][0].clone();
    let reversed = temp_file("order-reversed", &reversed.to_string());
    let run = |path: &std::path::Path| {
        let output = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
            .args(["pair", path.to_str().unwrap()])
            .output()
            .unwrap();
        assert_eq!(output.status.code(), Some(0));
        serde_json::from_slice::<Value>(&output.stdout).unwrap()
    };
    let first = run(&original);
    let second = run(&reversed);
    assert_eq!(first["occupancy_ids"], second["occupancy_ids"]);
    assert_eq!(first["stats"], second["stats"]);
    assert_eq!(first["certificate"], second["certificate"]);
    let _ = fs::remove_file(original);
    let _ = fs::remove_file(reversed);
}
