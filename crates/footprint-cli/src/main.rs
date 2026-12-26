#![forbid(unsafe_code)]
//! JSON command-line interface for exact Footprint model validation and queries.

use footprint::dto::{
    DepartureRequestDto, ErrorOutcomeDto, PairRequestDto, SeparationCertificateDto,
    StationaryRequestDto, StatsDto, SweptBoxesRequestDto, ValidateRequestDto,
};
use footprint::{
    DepartureClass, EnvelopeStatus, PairOutcome, QueryStats, SeparationCertificate, WorkBudget,
    certify_departures, classify_pair, stationary_windows, swept_boxes, verify_certificate,
};
use serde::Serialize;
use serde_json::{Value, json};
use std::env;
use std::fs;
use std::io::{self, Read, Write};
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

fn emit<T: Serialize>(value: &T) {
    match serde_json::to_string(value) {
        Ok(json) => println!("{json}"),
        Err(err) => eprintln!("serialization failure: {err}"),
    }
}

fn read_json<T: serde::de::DeserializeOwned>(path: &str) -> Result<T, String> {
    let text = read_input(path).map_err(|error| format!("I/O error: {error}"))?;
    serde_json::from_str(&text).map_err(|error| format!("malformed input: {error}"))
}

fn run_validate(path: &str) -> ExitCode {
    let request: ValidateRequestDto = match read_json(path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    match request.validate() {
        Ok((_config, _budget, outcome)) => {
            emit(&outcome);
            ExitCode::SUCCESS
        }
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid model or numeric limit: {error:?}"
            )));
            ExitCode::from(4)
        }
    }
}

fn run_pair(path: &str) -> ExitCode {
    let request: PairRequestDto = match read_json(path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    let request = request.canonicalized();
    let mut validated = match request.validate() {
        Ok(validated) => validated,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid model or numeric limit: {error:?}"
            )));
            return ExitCode::from(4);
        }
    };
    let outcome = match classify_pair(
        &validated.occupancies[0],
        &validated.occupancies[1],
        &validated.window,
        &validated.config,
        validated.include_certificate,
        &mut validated.budget,
    ) {
        Ok(outcome) => outcome,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "query invariant failure: {error:?}"
            )));
            return ExitCode::from(5);
        }
    };
    match outcome {
        PairOutcome::CertifiedClear {
            certificate,
            mut stats,
        } => {
            let (certificate, certificate_status) =
                prepare_certificate(&request, certificate, &mut stats, &mut validated.budget);
            emit(&json!({
                "schema_version": 1,
                "algorithm_version": 1,
                "status": "certified_clear",
                "occupancy_ids": validated.ids.map(|id| id.to_string()),
                "certificate_status": certificate_status,
                "certificate": certificate,
                "stats": StatsDto::from(stats)
            }));
            ExitCode::SUCCESS
        }
        PairOutcome::Conflict {
            witness,
            onset,
            stats,
        } => {
            emit(&json!({
                "schema_version": 1,
                "algorithm_version": 1,
                "status": "conflict",
                "occupancy_ids": validated.ids.map(|id| id.to_string()),
                "witness": {
                    "time": witness.time.to_string(),
                    "distance_sq_core": witness.distance_sq_core.to_canonical_string(),
                    "radius_sum": witness.radius_sum.to_canonical_string(),
                    "point_a": [witness.pair.a.x.to_canonical_string(), witness.pair.a.y.to_canonical_string()],
                    "point_b": [witness.pair.b.x.to_canonical_string(), witness.pair.b.y.to_canonical_string()]
                },
                "onset": {"lower": onset.lower.to_string(), "upper": onset.upper.to_string()},
                "stats": StatsDto::from(stats)
            }));
            ExitCode::from(2)
        }
        PairOutcome::Undetermined {
            cells,
            reason,
            stats,
        } => {
            emit(&json!({
                "schema_version": 1,
                "algorithm_version": 1,
                "status": "undetermined",
                "reason": format!("{reason:?}"),
                "unresolved_cells": cells.iter().map(ToString::to_string).collect::<Vec<_>>(),
                "stats": StatsDto::from(stats)
            }));
            ExitCode::from(3)
        }
    }
}

struct ByteCounter {
    limit: usize,
    length: usize,
}

impl Write for ByteCounter {
    fn write(&mut self, buffer: &[u8]) -> io::Result<usize> {
        let next = self
            .length
            .checked_add(buffer.len())
            .ok_or_else(|| io::Error::other("serialized certificate size overflow"))?;
        if next > self.limit {
            return Err(io::Error::other(
                "serialized certificate exceeds byte limit",
            ));
        }
        self.length = next;
        Ok(buffer.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn count_json_bytes<T: Serialize>(value: &T, limit: usize) -> Result<usize, ()> {
    let mut counter = ByteCounter { limit, length: 0 };
    serde_json::to_writer(&mut counter, value).map_err(|_| ())?;
    Ok(counter.length)
}

fn prepare_certificate(
    request: &PairRequestDto,
    certificate: Option<Box<SeparationCertificate>>,
    stats: &mut QueryStats,
    budget: &mut WorkBudget,
) -> (Option<Value>, &'static str) {
    let Some(certificate) = certificate else {
        return if request.include_certificate {
            (None, "unavailable_within_core_limit")
        } else {
            (None, "not_requested")
        };
    };
    let dto = SeparationCertificateDto::from_certificate(request, &certificate);
    let output_limit = request
        .limits
        .model
        .max_certificate_bytes
        .min(usize::try_from(request.limits.budget.certificate_bytes).unwrap_or(usize::MAX));
    let Ok(wire_bytes) = count_json_bytes(&dto, output_limit) else {
        return (None, "unavailable_output_limit");
    };
    let prior_bytes = usize::try_from(stats.counters.certificate_bytes).unwrap_or(usize::MAX);
    let additional = wire_bytes.saturating_sub(prior_bytes);
    let Ok(additional) = u64::try_from(additional) else {
        return (None, "unavailable_output_limit");
    };
    if budget
        .charge_many(footprint::BudgetCounter::CertificateBytes, additional)
        .is_err()
    {
        return (None, "unavailable_output_limit");
    }
    let depth = stats.max_refinement_depth_reached;
    *stats = budget.stats();
    stats.max_refinement_depth_reached = depth;
    match serde_json::to_value(dto) {
        Ok(value) => (Some(value), "included"),
        Err(_) => (None, "unavailable_serialization"),
    }
}

fn run_swept_boxes(path: &str) -> ExitCode {
    let request: SweptBoxesRequestDto = match read_json(path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    let mut validated = match request.validate() {
        Ok(validated) => validated,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid model or numeric limit: {error:?}"
            )));
            return ExitCode::from(4);
        }
    };
    let result = match swept_boxes(
        &validated.occupancy,
        &validated.window,
        &validated.options,
        &validated.config.numeric,
        &mut validated.budget,
    ) {
        Ok(result) => result,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "query invariant failure: {error:?}"
            )));
            return ExitCode::from(5);
        }
    };
    let boxes = result.envelope().map(|envelope| {
        envelope
            .boxes()
            .iter()
            .map(|timed| {
                json!({
                    "start": timed.time().start().to_string(),
                    "end": timed.time().end().to_string(),
                    "part_index": timed.part_index(),
                    "segment_index": timed.segment_index(),
                    "min": [timed.bounds().min().x.to_canonical_string(), timed.bounds().min().y.to_canonical_string()],
                    "max": [timed.bounds().max().x.to_canonical_string(), timed.bounds().max().y.to_canonical_string()]
                })
            })
            .collect::<Vec<Value>>()
    });
    let status = match result.status() {
        EnvelopeStatus::Complete => "complete",
        EnvelopeStatus::Coarse => "coarse",
        EnvelopeStatus::Indeterminate => "indeterminate",
    };
    emit(&json!({
        "schema_version": 1,
        "algorithm_version": 1,
        "status": status,
        "reason": result.reason().map(|reason| format!("{reason:?}")),
        "occupancy_id": validated.id.to_string(),
        "boxes": boxes,
        "stats": StatsDto::from(validated.budget.stats())
    }));
    if result.status() == EnvelopeStatus::Indeterminate {
        ExitCode::from(3)
    } else {
        ExitCode::SUCCESS
    }
}

fn run_departures(path: &str) -> ExitCode {
    let request: DepartureRequestDto = match read_json(path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    let (query, mut budget) = match request.validate() {
        Ok(validated) => validated,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid departure query: {error:?}"
            )));
            return ExitCode::from(4);
        }
    };
    match certify_departures(&query, &mut budget) {
        Ok(result) => {
            let spans = result.spans().iter().map(|span| {
                let (status, reason) = match span.class() {
                    DepartureClass::CertifiedClear => ("certified_clear", None),
                    DepartureClass::CertifiedConflict => ("certified_conflict", None),
                    DepartureClass::Indeterminate(reason) => ("indeterminate", Some(format!("{reason:?}"))),
                };
                json!({"lo": span.range().lo().0.to_string(), "hi": span.range().hi().0.to_string(), "status": status, "reason": reason})
            }).collect::<Vec<_>>();
            let unknown = result
                .spans()
                .iter()
                .any(|span| matches!(span.class(), DepartureClass::Indeterminate(_)));
            let all_conflict = !result.spans().is_empty()
                && result
                    .spans()
                    .iter()
                    .all(|span| span.class() == DepartureClass::CertifiedConflict);
            emit(
                &json!({"schema_version":1,"algorithm_version":1,"status": if unknown {"partial"} else if all_conflict {"certified_conflict"} else {"complete"},"completion":format!("{:?}",result.completion()),"spans":spans,"stats":StatsDto::from(result.stats())}),
            );
            if unknown {
                ExitCode::from(3)
            } else if all_conflict {
                ExitCode::from(2)
            } else {
                ExitCode::SUCCESS
            }
        }
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "departure query failed: {error:?}"
            )));
            ExitCode::from(5)
        }
    }
}

fn run_stationary_windows(path: &str) -> ExitCode {
    let request: StationaryRequestDto = match read_json(path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    let (query, mut budget) = match request.validate() {
        Ok(validated) => validated,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid stationary query: {error:?}"
            )));
            return ExitCode::from(4);
        }
    };
    match stationary_windows(&query, &mut budget) {
        Ok(result) => {
            let spans = result.spans().iter().map(|span| {
                let (status, reason) = match span.class() {
                    DepartureClass::CertifiedClear => ("certified_clear", None),
                    DepartureClass::CertifiedConflict => ("certified_conflict", None),
                    DepartureClass::Indeterminate(reason) => ("indeterminate", Some(format!("{reason:?}"))),
                };
                json!({"lo":span.range().lo().0.to_string(),"hi":span.range().hi().0.to_string(),"status":status,"reason":reason})
            }).collect::<Vec<_>>();
            let unknown = result
                .spans()
                .iter()
                .any(|span| matches!(span.class(), DepartureClass::Indeterminate(_)))
                || result
                    .tail()
                    .is_some_and(|tail| matches!(tail.class(), DepartureClass::Indeterminate(_)));
            let tail = result.tail().map(|tail| {
                let (status, reason) = match tail.class() {
                    DepartureClass::CertifiedClear => ("certified_clear", None),
                    DepartureClass::CertifiedConflict => ("certified_conflict", None),
                    DepartureClass::Indeterminate(reason) => ("indeterminate", Some(format!("{reason:?}"))),
                };
                json!({"from":tail.start().0.to_string(),"end":null,"status":status,"reason":reason})
            });
            emit(
                &json!({"schema_version":1,"algorithm_version":1,"status":if unknown {"partial"} else {"complete"},"completion":format!("{:?}",result.completion()),"spans":spans,"tail":tail,"stats":StatsDto::from(result.stats())}),
            );
            if unknown {
                ExitCode::from(3)
            } else {
                ExitCode::SUCCESS
            }
        }
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "stationary query failed: {error:?}"
            )));
            ExitCode::from(5)
        }
    }
}

fn run_verify(request_path: &str, certificate_path: &str) -> ExitCode {
    let request: PairRequestDto = match read_json(request_path) {
        Ok(request) => request,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    let certificate: SeparationCertificateDto = match read_json(certificate_path) {
        Ok(certificate) => certificate,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(error));
            return ExitCode::from(4);
        }
    };
    if certificate.request != request.canonicalized() {
        emit(&ErrorOutcomeDto::new(
            "certificate request identity mismatch",
        ));
        return ExitCode::from(5);
    }
    let (certificate, mut validated) = match certificate.validate() {
        Ok(validated) => validated,
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "invalid certificate input: {error:?}"
            )));
            return ExitCode::from(5);
        }
    };
    match verify_certificate(
        &certificate,
        &validated.occupancies[0],
        &validated.occupancies[1],
        &validated.config,
        &mut validated.budget,
    ) {
        Ok(true) => {
            emit(
                &json!({"schema_version": 1, "algorithm_version": 1, "status": "verified", "stats": StatsDto::from(validated.budget.stats())}),
            );
            ExitCode::SUCCESS
        }
        Ok(false) => {
            emit(&ErrorOutcomeDto::new("certificate proof rejected"));
            ExitCode::from(5)
        }
        Err(error) => {
            emit(&ErrorOutcomeDto::new(format!(
                "certificate verification failed: {error:?}"
            )));
            ExitCode::from(5)
        }
    }
}

fn run() -> ExitCode {
    let args: Vec<String> = env::args().collect();
    match args.as_slice() {
        [_, command, input] if command == "validate" => run_validate(input),
        [_, command, input] if command == "pair" => run_pair(input),
        [_, command, input] if command == "swept-boxes" => run_swept_boxes(input),
        [_, command, input] if command == "departures" => run_departures(input),
        [_, command, input] if command == "stationary-windows" => run_stationary_windows(input),
        [_, command, request, certificate] if command == "verify" => {
            run_verify(request, certificate)
        }
        _ => {
            emit(&ErrorOutcomeDto::new(
                "usage: footprint-cli <validate|pair|swept-boxes|departures|stationary-windows> <input.json|-> | verify <request.json|-> <certificate.json|->",
            ));
            ExitCode::from(4)
        }
    }
}

fn main() -> ExitCode {
    run()
}
