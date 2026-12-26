# Decisions log

Recorded implementation choices, evidence, and review items. `docs/SPEC.md` remains normative; §19 requires that clearance-affecting ambiguities be flagged for review rather than silently resolved.

## D-001 (Stage 0) — exact arithmetic backend

**Decision:** `num-bigint` 0.4.8 + `num-rational` 0.4.2 (`BigRational`), with `default-features = false` on all `num-*` crates.

**Evidence** (inspected from cached crate manifests):

| Crate | Version | `rust-version` | `no_std + alloc` |
|---|---|---|---|
| `num-bigint` | 0.4.8 | 1.60 | yes (`default-features = false`) |
| `num-rational` | 0.4.2 | 1.60 | yes (`default-features = false`, feature `num-bigint`) |
| `num-integer` | 0.1.47 | 1.31 | yes (`default-features = false`) |
| `num-traits` | 0.2.19 | 1.60 | yes (`default-features = false`) |
| `serde` | 1.0.230 | 1.71 | yes (`default-features = false`, features `alloc`, `derive`) |
| `serde_json` | 1.0.157 | 1.71 | yes (`default-features = false`, feature `alloc`) |

All are below MSRV 1.85. `num-rational::BigRational` canonicalizes with positive denominator, zero as `0/1`, and reduced by `gcd`. Our wrapper enforces `input_bits`, `canonical_bits`, and preflight `scratch_bits` limits. Checked small-integer fast path deferred until after Stage 3 correctness gates.

**Alternatives:** custom bounded exact type; rejected for Stage 0 because `num-*` is established, compatible, and avoids implementing a general big-integer library.

## D-002 (Stage 0) — `Ord` intentionally omitted on `Rational`

`num-rational`'s `Ord` cross-multiplies unbounded intermediates. Implementing `Ord` would silently bypass `scratch_bits` and `WorkBudget`. `Rational` therefore implements only structural `Eq`/`Hash`; exact comparisons go through `cmp_checked` with preflight bounds and a `scalar_comparisons` charge. This affects ergonomics only, not semantics.

## D-003 (Stage 0) — version 1 budget accounting

Rules are frozen in `docs/numerics.md` and pinned by `tests/fixtures/stage0_scalar.json`. Charges are pre-increment, checked, and split into `scalar_ops`, `scalar_normalizations`, `scalar_comparisons`, plus reserved counters for later stages. `Time::new` charges one comparison covering both nonnegativity and the `max_absolute_tick` bound.

## D-004 (Stage 0) — DTO v1 built incrementally

`dto.rs` currently defines validated canonical scalar/ID/tick/time/window/limits types and the `validate` request/response. Occupancy, part, motion, and certificate DTOs are added with the stages that define their semantics so there are no placeholder modules. `#[serde(deny_unknown_fields)]` is used on every DTO struct; unknown fields and noncanonical rationals are rejected. DTO integer tokens are capped at 512 decimal digits before `BigInt` parsing/gcd, then checked against configured `input_bits`.

## D-005 (Stage 0) — clippy pedantic exceptions

Workspace lints enable `clippy::all` and `clippy::pedantic` with `-D warnings` in CI. `must_use_candidate`, `missing_errors_doc`, and `missing_panics_doc` are allowed until the Stage 6 public API documentation pass; all semantic lints remain active. `missing_docs` is not compiler-enforced in Stage 0; public proof/result types are documented as they are introduced and verified against the Stage 6 release checklist.

## D-006 (Stage 0) — WASM target status

`wasm32-unknown-unknown` compiles for `footprint --no-default-features` and `--features serde` (verified locally). This establishes compilation only; native/WASM logical output equivalence and fixture replay remain unverified until Stage 6, so no cross-target reproducibility claim is made.

## Stage 0 verification evidence (local, rustc 1.99.1 / cargo 1.99.1, macOS aarch64)

| Command | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets --all-features -- -D warnings` | pass |
| `cargo test --workspace` | 10 unit + 3 golden + 3 CLI tests pass |
| `cargo test --workspace --all-features` | 10 unit + 3 golden + 3 CLI tests pass |
| `cargo test --workspace --all-features --release` | pass |
| `cargo +1.85.0 test --workspace --all-features` | pass (MSRV 1.85) |
| `cargo check -p footprint --no-default-features` | pass (`no_std + alloc`) |
| `cargo check -p footprint --no-default-features --features serde` | pass (`serde` without `std`) |
| `cargo doc --workspace --no-deps` | pass |
| `cargo tree -e features -p footprint --no-default-features` | no `std` feature in production dependencies |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features [--features serde]` | pass (compile only) |
| `cargo run -p footprint-cli -- validate tests/fixtures/stage0_validate.json` | exit 0, `{"status":"valid",...}` with exact counters |

Golden fixture `tests/fixtures/stage0_scalar.json` pins canonical outputs and exact counters (`scalar_ops=22`, `scalar_comparisons=4`, `scalar_normalizations=21`, `total=47`); `tests/fixtures/stage0_validate.json` is the CLI input fixture.

## D-007 (Stage 1) — exact static geometry and conservative inflation

**Decision:** `shape.rs`, `pose.rs`, and `distance.rs` implement validated strictly convex polygons (CCW, canonical lexicographic start), part unions sorted by canonical content, exact `UnitRotation` with `c² + s² = 1`, and per-part inflation `rho = r + e + c + R_K * min(alpha, 2)`. Static classification is `D2 <= (rho_a + rho_b)²` with strict `D2 > (rho_a + rho_b)²` required for `Separated`; touching is conflict. `StaticOutcome::Classified` boxes its `StaticRelation` to keep `no_std` outcomes small.

**Evidence:** S01–S06 vectors in `tests/fixtures/stage1_static.json` pin classification, exact `D2`, `radius_sum`, and exact work counters for all 11 cases, plus argument/ID reversal invariance. `crates/footprint/tests/static_oracle.rs` provides an independent exact oracle (SAT separating axes for polygon/polygon, brute-force segment distance for polygon/circle, analytical circle/circle) over 300 fixed-seed randomized compound bodies with rotations and uncertainty; all conflict classifications, pair-level (`D2`, `rho`) values, separation diagnostics, and witness membership agree. Zero-budget queries return `Undetermined { BudgetExhausted }` with unchanged counters; numeric-limit cases return `Undetermined { NumericLimit }`, never clearance. Exact primitive charges are frozen in `docs/numerics.md`.

## Stage 1 verification evidence (local, rustc 1.99.1 / cargo 1.99.1, macOS aarch64)

| Command | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets --all-features -- -D warnings` | pass |
| `cargo test --workspace` | 10 unit + 3 golden + 5 stage1 static + 3 oracle + 3 CLI tests pass |
| `cargo test --workspace --all-features` | pass (24 tests) |
| `cargo test --workspace --release` | pass |
| `cargo +1.85.0 test --workspace --all-features` | pass (MSRV 1.85) |
| `cargo check -p footprint --no-default-features` | pass (`no_std + alloc`) |
| `cargo check -p footprint --no-default-features --features serde` | pass (`serde` without `std`) |
| `cargo doc --workspace --no-deps` | pass |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features [--features serde]` | pass (compile only) |

## D-008 (Stage 2) — exact motion charts and conservative swept boxes

**Decision:** Piecewise linear/cubic translation and constant/quarter-turn chart rotation use exact rational evaluation. Segment domains are positive and closed; a motion is contiguous and validates exact translation and `(c, s)` endpoint continuity. Chart endpoint poses are compared by their exact unit-rotation pair; the implementation does not rewrite a chart's `quadrant,z` representation, since interior interpolation is bound to that representation. `swept_boxes` uses restricted de Casteljau controls, midpoint translation/pose and the spec's `Bp + min(2 R_K, 2 R_K Dz)` deformation bound. A parent box is retained as `Coarse` when refinement cannot finish; no partial child partition is returned as complete.

**Evidence:** `crates/footprint/tests/stage2_motion_bounds.rs` passes M01 chart endpoint and adjacent-chart continuity, exact motion continuity/segment-limit rejection, M02 exact cubic midpoint and sample-based enclosure diagnostics, B01 rotating rod endpoint enclosure/contact, stationary tail coverage, and budget-exhausted coarse fallback. The full workspace gates below include five Stage 2 tests.

## Stage 2 verification evidence (local, rustc 1.99.1 / cargo 1.99.1, macOS aarch64)

| Command | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets --all-features --offline -- -D warnings` | pass |
| `cargo test --workspace --offline` | 10 unit + 3 golden + 5 Stage 1 + 5 Stage 2 + 3 oracle + 3 CLI tests pass (29 total) |
| `cargo test --workspace --release --offline` | pass (29 tests) |
| `cargo +1.85.0 test --workspace --all-features --offline` | pass (29 tests) |
| `cargo check -p footprint --no-default-features --offline` | pass (`no_std + alloc`) |
| `cargo check -p footprint --no-default-features --features serde --offline` | pass (`serde` without `std`) |
| `cargo doc --workspace --no-deps --offline` | pass |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features [--features serde] --offline` | pass (compile only) |

## D-009 (Stage 3) — deterministic pair-cell proofs and exchange format

**Decision:** Pair CCD uses the finite simultaneous active overlap, exact
segment-boundary cuts, closed cells, and chronological left-first midpoint
subdivision. The proof order is conservative swept AABB disjointness, exact
start/midpoint/end static samples, then the strict all-part-pair inequality
`D2 > (rho_a + rho_b + delta_a + delta_b)^2`. Contact at a sampled instant is
conflict; unsampled tangency and exhausted limits stay unresolved. The
certificate checker has separate verification control flow and recomputes
proofs from the original immutable occupancies.

**Exchange format:** `PairRequestDto` and `SweptBoxesRequestDto` validate exact
geometry, motion, uncertainty, IDs, numeric limits and work limits into domain
types. `SeparationCertificateDto` serializes the full pair request after
canonical ordering by occupancy ID, along with closed proof cells. The CLI
`verify` command canonicalizes the separately supplied request and requires it
to equal the embedded request before rechecking the proof. The typed library
certificate cap counts the complete Rust `Debug`
representation. CLI export also counts exact JSON bytes through a bounded
writer, applies model and work byte caps, and atomically charges any excess
over the in-memory representation size.

**Evidence:** focused CCD tests cover C01–C07 behavior, including tunnelling,
asynchronous crossing, closed active boundaries, infinite tails, isolated
tangency, unresolved onset prefixes, certificate tampering, and failed
recomputation. A 240-case fixed-seed exact linear-circle oracle has no false
clear or false witness. CLI integration tests exercise clear/conflict statuses,
swept boxes, successful certificate checking, and stale-request rejection.
Full Stage 3 verification evidence:

| Command | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets --all-features --offline -- -D warnings` | pass |
| `cargo test --workspace --offline` | 46 tests pass, including 11 continuous-pair and 3 pair-CLI tests |
| `cargo test --workspace --release --offline` | 46 tests pass |
| `cargo +1.85.0 test --workspace --all-features --offline` | 46 tests pass (MSRV) |
| `cargo check -p footprint --no-default-features --offline` | pass (`no_std + alloc`) |
| `cargo check -p footprint --no-default-features --features serde --offline` | pass (`serde` without `std`) |
| `cargo doc --workspace --no-deps --offline` | pass |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features --offline` | pass (compile only) |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features --features serde --offline` | pass (compile only) |

## Open review items from `docs/PLAN.md` §9

Remaining review items (deferred to the stage that needs them; none weakens Stage 0 clearance invariants):

1. Scratch-bit preflight tightness under decreased `canonical_bits` (Stage 0/3).
2. Budget accounting for Stage 1–5 counters at exact boundaries (Stage 1–5).
3. Stationary tail threshold at `u64::MAX` in §10.6 (Stage 5).
4. Certificate and full DTO v1 field shapes (resolved for pair/swept-box requests by D-009; other later DTOs remain future work).
5. `serde` without `std` support for DTO validation (Stage 0/6).

## D-010 (Stage 4) — exact temporal sweep and traversal budget

The first index uses a checked exact-start-time sort, then inclusive timed-box and AABB filtering. Stable ties use occupancy ID, segment index, and part index. `index_box_visits` bounds index construction and query traversal separately from `candidate_entries`, which counts distinct occupancies admitted to narrow-phase checking. Exact comparisons retain the common scalar comparison accounting. Complete coarse boxes remain valid; indeterminate envelopes reject index construction. The index retains its exact immutable `Scene` snapshot and rejects structurally stale or version-mismatched queries.

## Stage 4 verification evidence

`scene_index.rs` checks canonical insertion order, duplicate ID rejection, deduplication and exclusion ordering, version mismatch, disjoint-time shared-space rejection, closed temporal boundary contact, and indexed-versus-brute pair classification over 24 deterministic sparse occupancies. Release workload output for 10, 100, 1,000, and 10,000 sparse occupancies is recorded in `docs/numerics.md`. Full workspace gate results are recorded after final verification.

Final Stage 4 gate (local macOS aarch64, rustc/cargo 1.99.1): `cargo fmt --all -- --check`, workspace Clippy with all targets/features and `-D warnings`, `cargo test --workspace`, release workspace tests, `cargo +1.85.0 test --workspace --all-features`, no-default-feature checks with and without serde, workspace docs, and `wasm32-unknown-unknown` checks with and without serde all passed. Four scene-index tests pass in debug, release, and MSRV runs. The benchmark command was rerun after final tail and accounting fixes; its latest output is in `docs/numerics.md`.

## D-011 (Stage 5) — departure proof baseline

The integer-range classifier uses exact feasible-domain tightening for local/absolute product cells, conservative swept-box separation, and independent midpoint core distances with exact displacement bounds when each product window fits one motion segment or stationary tail. It then uses deterministic integer subdivision and continuous pair CCD for singleton starts. Product-cell refinement has an eight-level internal cap (or the caller's smaller `max_refinement_depth`) so unresolved boundary cells fall back to smaller integer ranges. Universal conflict samples template segment starts, midpoints, and ends. If a sample's shifted departure interval fits inside one obstacle segment or tail, exact midpoint core distance plus the obstacle deformation bound proves all-contact for the entire departure span. This follows §10.4's asymmetric inequality because the candidate is fixed at the sampled local time (`deltaA = 0`); the finite-segment fixture exercises the proof. `certify_departures_with_certificate` retains a complete query-bound replay record, and `verify_departure_certificate` reconstructs initial counters and reruns the bounded classifier before accepting the exact partition. `Forever` stationary tails are checked after a finite prefix through the ceiling boundary derived from all explicit scene endpoints.

Final Stage 5 verification (local macOS aarch64): `cargo fmt --all -- --check`, workspace Clippy with all targets/features and `-D warnings`, `cargo test --workspace`, release workspace tests, `cargo +1.85.0 test --workspace --all-features`, no-std checks with and without serde, WASM checks with and without serde, workspace docs, and `git diff --check` all pass. Each final workspace test run reports 65 passed. Review regressions cover singleton budget completion and empty-range scene limits, overlapping-box midpoint separation, finite-segment universal conflict, replay-certificate success, and query-binding rejection. The independent analytic closed-interval oracle checks 300 seeded linear-circle scenes across 8 starts each. CLI fixtures verify D01 partition output and finite/Forever stationary-window encoding.
