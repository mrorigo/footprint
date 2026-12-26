use serde_json::Value;
use std::process::Command;

fn run(command: &str, fixture: &str) -> (Option<i32>, Value) {
    let output = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args([command, fixture])
        .output()
        .unwrap();
    let value = serde_json::from_slice(&output.stdout).unwrap();
    (output.status.code(), value)
}

#[test]
fn departure_cli_emits_complete_partition_and_status_code() {
    let (status, result) = run("departures", "../../tests/fixtures/departure_corridor.json");
    assert_eq!(status, Some(0));
    assert_eq!(result["spans"][0]["lo"], "0");
    assert_eq!(result["spans"][0]["hi"], "5");
    assert_eq!(result["spans"][0]["status"], "certified_conflict");
    assert_eq!(result["spans"][1]["status"], "certified_clear");
}

#[test]
fn stationary_cli_preserves_closed_cells_and_explicit_forever_tail() {
    let (status, finite) = run(
        "stationary-windows",
        "../../tests/fixtures/stationary_cells.json",
    );
    assert_eq!(status, Some(0));
    assert_eq!(finite["spans"][0]["hi"], "1");
    assert_eq!(finite["spans"][1]["lo"], "1");
    assert_eq!(finite["spans"][1]["hi"], "4");
    assert_eq!(finite["spans"][2]["lo"], "4");

    let (status, forever) = run(
        "stationary-windows",
        "../../tests/fixtures/stationary_forever.json",
    );
    assert_eq!(status, Some(0));
    assert_eq!(forever["tail"]["from"], "4");
    assert_eq!(forever["tail"]["end"], Value::Null);
    assert_eq!(forever["tail"]["status"], "certified_conflict");
}
