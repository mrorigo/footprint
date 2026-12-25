//! End-to-end validation CLI contract: exit codes and versioned structured output.

use serde_json::{Value, json};
use std::io::Write;
use std::process::{Command, Stdio};

fn run_validate(input: &str) -> (i32, Value) {
    let mut child = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .args(["validate", "-"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("CLI binary available");
    child
        .stdin
        .take()
        .expect("stdin piped")
        .write_all(input.as_bytes())
        .expect("stdin written");
    let output = child.wait_with_output().expect("CLI completes");
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let json: Value = serde_json::from_str(stdout.trim()).expect("structured JSON output");
    (output.status.code().unwrap_or(-1), json)
}

#[test]
fn validate_accepts_golden_fixture() {
    let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/stage0_validate.json");
    let text = std::fs::read_to_string(path).expect("fixture readable");
    let (code, output) = run_validate(&text);
    assert_eq!(code, 0);
    assert_eq!(output["status"], "valid");
    assert_eq!(output["schema_version"], 1);
    assert_eq!(output["algorithm_version"], 1);
    assert_eq!(output["frame"], "warehouse");
    assert_eq!(output["window_start"], "0/1");
    assert_eq!(output["window_end"], "10/1");
    assert_eq!(output["stats"]["counters"]["scalar_ops"], 6);
    assert_eq!(output["stats"]["counters"]["scalar_normalizations"], 6);
    assert_eq!(output["stats"]["counters"]["scalar_comparisons"], 3);
}

#[test]
fn validate_rejects_malformed_input_with_exit_4() {
    let (code, output) = run_validate("not json");
    assert_eq!(code, 4);
    assert_eq!(output["status"], "invalid");
    assert_eq!(output["schema_version"], 1);

    let (code, output) = run_validate(&json!({"schema_version": 1}).to_string());
    assert_eq!(code, 4);
    assert_eq!(output["status"], "invalid");
}

#[test]
fn unknown_subcommand_exits_4() {
    let output = Command::new(env!("CARGO_BIN_EXE_footprint-cli"))
        .arg("unsupported")
        .output()
        .expect("CLI completes");
    assert_eq!(output.status.code(), Some(4));
    let json: Value = serde_json::from_str(std::str::from_utf8(&output.stdout).unwrap()).unwrap();
    assert_eq!(json["status"], "invalid");
}
