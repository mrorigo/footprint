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

Stages 0–5 are implemented: exact numeric foundation, static geometry, motion bounds, pair CCD, version-bound indexed scene queries, and integer departure/stationary-cell partitions. Departure ranges use exact feasible-domain clearance proofs, deterministic sample-and-displacement conflict proofs across finite segments and stationary tails, subdivision, and singleton CCD. Midpoint displacement proofs cover segment-contained product cells; later hardening remains.

Implemented in Stage 0:

- `footprint` library: canonical exact rational scalar model with input/canonical/scratch bit caps, `Tick`/`Time`/`TimeEnd`/`TimeWindow`, checked `WorkBudget` with version 1 accounting, configuration and typed errors, optional validating JSON DTO v1 (`serde` feature).
- `footprint-cli`: `validate` command with versioned structured JSON output and documented exit codes.

Implemented in Stage 1:

- `Point2`, `ConvexPolygon` (strict convexity and canonical CCW ordering), `ConvexCore`, `Part`, `Footprint`, `circle` and `rectangle` constructors.
- `UnitRotation` (exact `c² + s² = 1`), `Pose`, `Uncertainty` with conservative `rho = r + e + c + R_K * min(alpha, 2)`, and `PlacedFootprint`.
- Exact static primitives (`orientation`, `point_in_convex_polygon_inclusive`, `segment_intersection`, `point_segment_distance_sq`, `core_distance_sq`) and `static_relation` / `static_relation_with_ids` returning `StaticOutcome::Classified` or `StaticOutcome::Undetermined`; touching and inflated-disk contact are conflicts, never clearance.
- S01–S06 golden vectors with exact counter pins and a 300-case fixed-seed differential test against an independent exact oracle.

Implemented in Stage 2:

- Exact linear and cubic Bézier translation, constant rational rotations, and quarter-turn chart rotations with exact endpoint and continuity validation.
- Contiguous finite motions, optional stationary tails, and immutable occupancies with exact pose evaluation.
- Conservative timed AABBs from restricted translation controls and midpoint deformation bounds; deterministic left-first refinement reports complete, coarse, or indeterminate status explicitly.
- M01/M02/B01 motion and envelope checks, including a budget-exhausted coarse enclosure and stationary-tail coverage.

Implemented in Stage 3:

- `classify_pair` partitions the finite simultaneous active domain at exact segment boundaries and visits cells in canonical chronological, left-first order. It returns strict separation proofs, exact simultaneous conflict witnesses, or explicit unresolved cells.
- `pair` accepts validated canonical JSON models, returns strict-clear/conflict/undetermined results, and can export a bound certificate. `swept-boxes` exposes complete, coarse, and indeterminate envelopes. `verify` accepts the separately supplied original request and certificate, then recomputes all proof cells.
- Executable C01–C07 focused coverage includes asynchronous crossing, active boundaries, infinite tails, isolated tangency, unresolved onset prefixes, certificate tampering, and a 240-case exact linear-circle differential oracle.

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

CLI commands accept a JSON file path or `-` for stdin. `verify` takes the original pair request and certificate paths. Exit codes: `0` valid input, certified clear, valid envelope, or verified certificate; `2` witnessed pair conflict; `3` indeterminate query; `4` malformed input/I/O; `5` invariant failure or rejected certificate.

## Documentation

- [`docs/SPEC.md`](docs/SPEC.md) — normative specification
- [`docs/PLAN.md`](docs/PLAN.md) — staged implementation plan and acceptance gates
- [`docs/numerics.md`](docs/numerics.md) — exact scalar model, bit limits, and budget accounting
- [`docs/model.md`](docs/model.md) — motion representation, swept-box proof, and adapter obligations
- [`docs/decisions.md`](docs/decisions.md) — dependency evidence and recorded decisions
- [`tests/fixtures/`](tests/fixtures/) — golden fixtures

## License

Licensed under either of MIT ([LICENSE-MIT](LICENSE-MIT)) or Apache-2.0 ([LICENSE-APACHE](LICENSE-APACHE)) at your option.

Implemented in Stage 4:

- Immutable scenes canonicalized by stable occupancy ID and indexes bound to exact scene/configuration snapshots.
- Conservative per-part/segment timed AABBs including stationary tails, exact sorted temporal sweep, closed-time/AABB filtering, deterministic candidate deduplication, and recorded exclusions.
- `classify_scene` returns conflict on a witnessed pair, clearance only after every broad-phase candidate is certified clear, and `Undetermined` on budget or numeric limits.
- `index_box_visits` explicitly bounds broad-phase construction and query traversal. Randomized indexed-vs-pairwise checks and 10/100/1,000/10,000 sparse-scene measurements are recorded in [`docs/numerics.md`](docs/numerics.md).

Implemented in Stage 5:

- `certify_departures` returns a sorted, disjoint, complete half-open partition with certified clear, certified conflict, or explicit indeterminate spans. It checks duration and timestamp overflow before work.
- Whole-range clear uses exact feasible-domain tightening, conservative envelope separation, and independent midpoint core distances with exact displacement bounds for each segment-contained cell. Universal conflict samples template segment starts, midpoints, and ends, then uses exact core distance and obstacle displacement bounds when the shifted interval fits one obstacle segment or tail. Other ranges subdivide deterministically and use continuous pair CCD at singleton starts.
- `certify_departures_with_certificate` optionally returns an in-memory replay certificate bound to the query and budget limits; `verify_departure_certificate` reconstructs prior counters and reruns the classifier to check the complete partition.
- `stationary_windows` classifies continuous closed unit tick cells and supports a `Forever` tail with a finite prefix threshold and exact indefinite-tail checks.
- CLI commands `departures` and `stationary-windows` emit versioned span results and explicit `null` tail endpoints.
