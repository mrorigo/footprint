#![forbid(unsafe_code)]
//! JSON command-line interface for Footprint (version 1).
//!
//! Stage 0 implements `validate` for canonical model metadata, explicit limits,
//! closed time windows, and rational probe values. Later stages add `pair`,
//! `swept-boxes`, `departures`, `stationary-windows`, and `verify`.

use footprint::dto::{ErrorOutcomeDto, ValidateRequestDto};
use std::env;
use std::fs;
use std::io::{self, Read};
use std::process::ExitCode;

fn read_input(path: &str) -> Result<String, io::Error> {
    if path == "-" {
        let mut text = String::new();
        io::stdin().read_to_string(&mut text)?;
        Ok(text)
    } else {
        fs::read_to_string(path)
    }
}

fn emit<T: serde::Serialize>(value: &T) {
    match serde_json::to_string(value) {
        Ok(json) => println!("{json}"),
        Err(err) => eprintln!("serialization failure: {err}"),
    }
}

fn run() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    if args.len() != 3 || args[1] != "validate" {
        emit(&ErrorOutcomeDto::new(
            "usage: footprint-cli validate <input.json|->",
        ));
        return ExitCode::from(4);
    }
    let text = match read_input(&args[2]) {
        Ok(text) => text,
        Err(err) => {
            emit(&ErrorOutcomeDto::new(format!("I/O error: {err}")));
            return ExitCode::from(4);
        }
    };
    let request: ValidateRequestDto = match serde_json::from_str(&text) {
        Ok(request) => request,
        Err(err) => {
            emit(&ErrorOutcomeDto::new(format!("malformed input: {err}")));
            return ExitCode::from(4);
        }
    };
    match request.validate() {
        Ok((_config, _budget, outcome)) => {
            emit(&outcome);
            ExitCode::SUCCESS
        }
        Err(err) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid model or numeric limit: {err:?}"
            )));
            ExitCode::from(4)
        }
    }
}

fn main() -> ExitCode {
    run()
}
