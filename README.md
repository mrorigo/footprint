# Footprint

Conservative continuous spatiotemporal geometry for moving two-dimensional rigid bodies.

Footprint is an independent Rust library (no dependency on Interlock, clearpath, Tempo, Swarm, robot middleware, or a physics engine). It answers three distinct questions:

1. What conservative spatial envelope contains a body over a time interval?
2. Can two modeled bodies intersect at the same instant, anywhere in a continuous-time interval?
3. Which integer departure times can be certified clear when a fixed local movement is shifted against scheduled occupancies?

The normative contract is [`docs/SPEC.md`](docs/SPEC.md); the staged build order is [`docs/PLAN.md`](docs/PLAN.md).

## Safety boundary

Every result refers only to the supplied mathematical bodies, continuous motions, conservative uncertainty bounds, and numerical model. There is **no claim of collision freedom in the physical world**, hard real-time behaviour, emergency-stop performance, safety certification, or conformance to a safety standard.

Callers must establish that nominal trajectories, loaded bodies, calibration, localization and tracking errors, timing uncertainty, stopping envelopes, and environmental objects are represented conservatively. `CertifiedClear` means strict disjointness for every real time (and every candidate departure) in the declared domain; touching counts as conflict. Unknown results, exhausted work budgets, and numeric limits are **not** clearance and must be treated as blocked by an authorization layer.

## Status

Stage 0 (scaffold and numeric foundation) is implemented. Subsequent stages follow §18 of the specification in order: shapes/static geometry, motion/bounds, certified CCD, indexed scenes, departure/stationary windows, hardening/publication.

Implemented in Stage 0:

- `footprint` library: canonical exact rational scalar model with input/canonical/scratch bit caps, `Tick`/`Time`/`TimeEnd`/`TimeWindow`, checked `WorkBudget` with version 1 accounting, configuration and typed errors, optional validating JSON DTO v1 (`serde` feature).
- `footprint-cli`: `validate` command with versioned structured JSON output and documented exit codes.

## Building and testing

Requires Rust 1.85 or newer (edition 2024). Default `std` feature; core builds with `--no-default-features` (`no_std + alloc`); optional `serde` feature supplies validating DTOs.

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace
cargo test --workspace --all-features
cargo check -p footprint --no-default-features
cargo check -p footprint --no-default-features --features serde
cargo doc --workspace --no-deps
```

Example:

```sh
cargo run -p footprint-cli -- validate tests/fixtures/stage0_validate.json
```

`footprint-cli validate` accepts a JSON file path or `-` for stdin and prints versioned structured output. Exit codes: `0` successful validation/certified query, `2` witnessed conflict (pair), `3` indeterminate/partial query, `4` malformed input/I/O, `5` invariant or invalid certificate.

## Documentation

- [`docs/SPEC.md`](docs/SPEC.md) — normative specification
- [`docs/PLAN.md`](docs/PLAN.md) — staged implementation plan and acceptance gates
- [`docs/numerics.md`](docs/numerics.md) — exact scalar model, bit limits, and budget accounting
- [`docs/decisions.md`](docs/decisions.md) — dependency evidence and recorded decisions
- [`tests/fixtures/`](tests/fixtures/) — golden fixtures

## License

Licensed under either of MIT ([LICENSE-MIT](LICENSE-MIT)) or Apache-2.0 ([LICENSE-APACHE](LICENSE-APACHE)) at your option.
