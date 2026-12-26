# Footprint — staged implementation plan

**Status:** Working implementation plan  
**Derived from:** `docs/SPEC.md` v0.1.0-draft (2026-12-25), especially §18 mandatory sequence  
**Date:** 2026-12-25  
**Scope:** Stages 0–6, acceptance gates, verification evidence, and open decisions

This plan is a build order, not a restatement of the specification. `docs/SPEC.md` remains normative; where this plan makes an implementation choice, it records the rationale and the gate that validates it. Per §19, any ambiguity that could affect clearance invariant F is flagged in §9 below for review rather than silently resolved.

## Baseline and target layout

Current repository (initial commit `7e486a6`): root `Cargo.toml` with a single `footprint` package, `src/main.rs` ("Hello, world!"), `.gitignore` (`/target`), `docs/SPEC.md`. There is no existing implementation to preserve beyond the scaffold; `src/main.rs` is replaced during Stage 0.

Target layout (§1.2):

```text
footprint/
  Cargo.toml                  # [workspace] + workspace lints/metadata
  README.md, LICENSE-MIT, LICENSE-APACHE
  crates/footprint/           # lib, no_std + alloc default-off features
    src/{lib.rs,scalar.rs,shape.rs,pose.rs,motion.rs,occupancy.rs,
         bounds.rs,distance.rs,ccd.rs,index.rs,departure.rs,
         diagnostics.rs,certificate.rs,dto.rs}
  crates/footprint-cli/       # JSON-in/JSON-out CLI (no GUI/server)
  docs/{SPEC.md,PLAN.md,model.md,numerics.md,integration.md,
        benchmarks.md,decisions.md}
  tests/fixtures/             # golden vectors + oracle outputs
  examples/                   # standalone bridge/live-lock examples
  .github/workflows/ci.yml
```

Core modules stay in one crate (§1.2); `certificate.rs` and `dto.rs` are internal subdivisions of the public surface, not new crates. First-party production code is `#![forbid(unsafe_code)]` throughout.

Non-negotiables carried into every stage:

- **Invariant F:** `CertifiedClear` means strict disjointness for every real time (and every integer departure in the declared span) over the modeled occupied sets. Touching is conflict.
- Exact rational inputs and predicates; numeric limits produce `Undetermined` / typed errors, never rounding, saturation, or a float predicate.
- Deterministic canonical ordering, traversal, witness selection, and counter accounting; no wall clock, RNG, hidden threads, or global mutable state in algorithmic code.
- Independent reference oracles written before optimization; differential tests compare against them.
- Partial or exhausted work never becomes `CertifiedClear`; unknown results stay blocked by construction of the result API and the CLI status.

## Dependency decision (Stage 0 gate)

Evaluate exact arithmetic dependencies against `no_std + alloc` and MSRV 1.85 before writing `scalar.rs`:

1. `num-bigint` + `num-rational` (`BigRational`): check `default-features = false`, `alloc` feature, MSRV of the selected versions, and behaviour of `gcd`/normalization. `num-rational` uses `num-bigint` and `num-integer`; verify no `std` leakage with `cargo tree -e features -p footprint --no-default-features`.
2. Verify that canonicalization (reduced, positive denominator, zero = `0/1`), signed intermediates, explicit numerator/denominator bit caps (defaults: 64-bit input, 512-bit normalized intermediate) and scratch-bit preflight can be enforced on top of the chosen type without panics.
3. Record the chosen versions, license compatibility, MSRV evidence, and scratch-bit policy in `docs/numerics.md` and `docs/decisions.md`. If dependency constraints make `no_std` or MSRV impossible, record the evidence and retain fail-closed semantics; do not implement a general big-integer library.

Checked small-integer fast path (`i64`/`u64`) is explicitly deferred until after Stage 3 correctness gates, with exact fallback and differential tests.

## Stage 0 — scaffold and numeric foundation

**Goal:** workspace, licensing, CI skeleton, exact scalar with documented limits, deterministic `WorkBudget`, canonical DTO v1 shape, decisions log.

**Work items**

1. Convert root `Cargo.toml` to a `[workspace]` with `members = ["crates/footprint", "crates/footprint-cli"]`, shared package metadata (edition 2024, rust-version 1.85, dual MIT/Apache-2.0), workspace dependency table, and `#![forbid(unsafe_code)]` lint at crate roots. Remove `src/main.rs`.
2. Add `LICENSE-MIT`, `LICENSE-APACHE`, `README.md` (scope and §0.3 safety boundary explicitly stated), `docs/decisions.md`, `docs/numerics.md` skeleton, `.github/workflows/ci.yml` skeleton, `tests/fixtures/` layout.
3. Implement `scalar.rs`: `Rational` (private canonical storage), `Tick`, `Time`, `TimeEnd { Finite(Time), Forever }`, `TimeWindow`, checked constructors, exact `Add/Sub/Mul/Div/Neg/Ord/Eq`, bit-limit enforcement on every produced canonical scalar, conservative preflight bounds on raw temporaries, typed `NumericLimit` / `InvalidRational` errors. Finite explicit absolute timestamps bounded by `u64::MAX`; signed intermediates allowed. Never convert to float for comparison.
4. Implement `diagnostics.rs`: `WorkBudget` with checked counters and documented pre-increment accounting (candidate entries, segment-pair visits, part-pair static calls, distance primitive tests, scalar arithmetic ops/comparisons/normalizations, temporal cell evaluations, departure slab evaluations, envelope cells, max refinement depth, min cell width, result spans, certificate bytes, model coordinate/bit caps, max parts/vertices/segments/scene entries). Exhaustion leaves completed counters unchanged for the rejected operation. Include `QueryStats`, error enums (§11.2), `UnknownReason`, `Completion`, `QueryConfig` with frame/unit metadata and algorithm version = 1.
5. Define canonical DTO v1 structs in `dto.rs` behind optional `serde` feature: canonical `"n/d"` strings including `"/1"`, decimal-string `u64` IDs/ticks, `Forever` as JSON `null` in `end`, reject unknown fields/malformed rationals/duplicate IDs/numeric-limit violations; model version frame + units + config + limits. Deserialize into validated domain types only through fallible constructors.
6. Write golden scalar/budget fixtures and unit tests: signed comparison, gcd reduction, zero representation, exact equality of different representations, numerator/denominator and scratch bit-limit failures, `Time` near `u64::MAX`, `TimeEnd::Forever` distinctness, `TimeWindow` closed endpoints, budget exhaustion counter invariants, DTO round-trip and malformed-input rejection.

**Tests / evidence:** `cargo test -p footprint --no-default-features`, `cargo clippy --workspace --all-targets --all-features -- -D warnings`, `cargo tree` dependency feature audit recorded in `docs/decisions.md`.

**Exit gate (§18):** valid workspace, documented exact arithmetic dependency with measured `no_std` build, canonical scalar and accounting verified against golden fixtures, no panics on bounded malformed input.

## Stage 1 — shapes and exact static geometry

**Goal:** validated footprints, pose transforms, exact minimum squared core distance and contact witnesses.

**Work items**

1. `shape.rs` + `pose.rs`: `Point2`, `ConvexCore`, `ConvexPolygon`, `Part`, `Footprint`, `UnitRotation` (exact `c²+s²=1`), `Pose`, `PlacedFootprint`. Validation (§3.2): ≥3 distinct vertices, nonzero signed area, strictly convex CCW boundary (O(n²) directed-edge orientation check), reject repeated first/duplicate vertices, zero-length edges, collinear triples, nonconvex order; CW only via explicit canonical reversal; canonical rotation to lexicographically smallest `(x,y)`; sort parts by canonical content; reject identical duplicate parts; nonnegative radii, point core requires `r > 0`; rectangle convenience constructor; conservative `R_K = max(|x|+|y|)` including point cores and local offsets.
2. `distance.rs`: exact static distance primitives with independent, fixed witness tie-breaking (canonical part/vertex/edge IDs). Exact inclusive point-in-convex-polygon, exact segment intersection (endpoints and collinear overlap), clamped rational `lambda` on `Point`-to-`Segment`, lexicographically smallest overlap endpoint. Return closest core points and `D2`; for overlap, a valid common core point; do not fabricate intersection witnesses when only inflated disks touch. Canonicalize pair order by occupancy ID; reversal swaps witness roles and preserves classification. `static_relation` returns `Separated` iff `D2 > rho²`, `ContactOrOverlap` iff `D2 <= rho²`, plus `Undetermined` on numeric/work limits.
3. Independent static oracle in `tests/` (§15): separate convex-polygon SAT/separating-axis + independent exact segment-distance reference and analytical circle-circle checks. Do not reuse `distance.rs` optimized code.
4. Normative vectors `S01`–`S06` as executable fixtures, plus randomized convex hulls and canonicalization/permutation tests with fixed seeds.

**Tests / evidence:** exact `D2` and `rho` assertions for all six vectors; oracle agreement on randomized polygon/point/circle pairs; reversal symmetry; malformed polygon/part/radius rejection; `no_std` build.

**Exit gate (§18):** exact classification on S01–S06, no hidden tolerance, malformed models rejected, independent static oracle implemented and passing, `no_std` build green.

## Stage 2 — continuous motion, uncertainty, swept bounds

**Goal:** exact rational chart rotation, linear/cubic translation, validated contiguous motions with tails, conservative spatial envelopes.

**Work items**

1. `motion.rs`: `Translation::{Linear, Cubic}`, `Rotation::{Constant, Chart{quadrant,z0,z1}}`, `Segment`, `Motion`, `Occupancy`, `Time` domain handling. Chart evaluation (§4.1): `C(z)=(1-z²)/(1+z²)`, `S(z)=2z/(1+z²)`, `R(u)=Q_q·[[C,-S],[S,C]]`; reject `z` outside `[-1,1]`, validate `q ∈ {0,1,2,3}`; exact endpoint `(c,s)` continuity across charts and translation endpoint continuity; contiguous segments with positive durations, no gaps or overlaps beyond shared boundaries; stationary finite/tail motions; immutable departure templates starting at local 0 with explicit finite duration `L` and no `Forever` tail.
2. `occupancy.rs` + uncertainty inflation (§5): `m = e + c + R_K * min(alpha, 2)`, effective part radius `rho = r + m`; document that `c` is not double-applied and that timestamp uncertainty is not covered automatically.
3. `bounds.rs`: exact de Casteljau evaluation and restricted control polygon for any closed subinterval (singleton = exact point), coordinatewise hull AABB; chart `Dz` and rotational displacement `min(2R_K, 2R_K*Dz)`, `Bp` L1 bound, `delta_K(I) = Bp + min(2R_K, 2R_K*Dz)`; midpoint core AABB expanded by `rho + delta` per axis; time-independent alternative `translation hull expanded by R_K + rho` and intersection of both valid enclosures; deterministic subdivision; `Aabb`, `TimedBox`, `SpatialEnvelope`, `swept_boxes` with `EnvelopeResult` complete / coarse / indeterminate flags and `Forever` tail represented by its stationary AABB without subdivision.
4. Independent envelope oracle (§15): recompute restricted hull and midpoint deviation proof separately, plus sampled pose coverage checks (sampling as bug detector only, never proof), and structural coverage check of box unions.
5. Normative vectors `M01`, `M02`, `B01`; publish `docs/model.md` representation rationale and §13.1 adapter obligations (normalized time parameterization, orientation interpolation error envelopes).

**Tests / evidence:** chart identity/unit norm/continuity (M01), exact cubic midpoint and restricted hull containment (M02), rotating thin body envelope containing `(2,0)` at `t=1` and witness against stationary circle (B01), budget-exhausted coarse flag never presented as complete, unrepresentable bound yields indeterminate or construction failure.

**Exit gate (§18):** continuous coverage argument reflected in tests, no endpoint-only envelopes, incomplete bounds cannot authorize clearance, `M01–M02`/`B01` pass.

## Stage 3 — certified CCD and certificates

**Goal:** continuous pair classification with separation proofs, witnesses, onset brackets, machine-readable certificates and independent checker; CLI `pair` and `swept-boxes`.

**Work items**

1. `ccd.rs` partition (§8.3): intersect query window with simultaneous active domains, split at all segment boundaries of both motions, traverse segment pairs ascending by start, end, segment index; deterministic left-before-right subdivision; closed adjacent cells overlap intentionally; analytic handling of stationary/tail combinations; no bisection of `Forever`.
2. Certified cell test (§8.2) in fixed order: conservative closed AABB disjointness; exact midpoint static cores; midpoint `D2 <= rho²` witness; separation proof `D2 > (rho + deltaA + deltaB)²`; optional all-contact proof `rho >= delta` and `D2 <= (rho - delta)²` (still check midpoint witness first); else subdivide at exact midpoint within depth/min-width/work budget. For non-singleton cells not cleared by broad phase, check exact sample contacts in order start, midpoint, end (deduplicated) before the midpoint separation inequality. For all-stationary pairs, exact static decision terminates even for indefinite time.
3. `classify_pair` and `first_conflict_bounds` (§8.1): `PairOutcome::{CertifiedClear, Conflict, Undetermined}` with `CollisionWitness`, `OnsetBounds` (lower = verified conflict-free prefix end or window start; upper = witness time), `QueryStats`. No exact earliest contact claim unless actually proved (e.g. stationary conflict at overlap start); unresolved earlier cells prevent certifying earlier onset. No simultaneous active domain gives trivial `CertifiedClear`.
4. `certificate.rs` (§8.4): opt-in machine-readable separation certificate binding model/query/config/algorithm version, closed cell partition, part-pair proof type (AABB, squared-distance + displacement, stationary exact, no simultaneous active domain) and exact values; explicit byte/work cap returning `CertificateUnavailable` or explicit error, never truncated-as-full. Independent `verify_certificate` that recomputes poses, restricted hulls, distances and bounds from original immutable validated inputs, checks strict inequalities, complete gap-free partition, part/segment coverage and identity; rejects tamper, forged witnesses, stale trajectories, numeric failure.
5. CLI `validate`, `pair`, `swept-boxes`, `verify` with JSON input/output and exit codes 0/2/3/4/5 (§12).
6. Independent continuous linear-circle oracle (§15): exact `p + v*t` quadratic with clamped rational argmin over closed overlap; compare exact clear/collision to CCD (a CCD confirmed conflict when oracle says clear is a hard failure; oracle collision with CCD unknown is recorded as unknown rate). Add onset bracket checks.
7. Normative vectors `C01`–`C07` as executable fixtures, including zero-budget unknown (C05), isolated tangency at `t=1/3` never becoming clear, earlier unresolved cells in onset (C06), and certificate tamper suite (C07).

**Tests / evidence:** zero false `CertifiedClear` and zero false witnessed conflicts vs linear-circle oracle across seeded cases; C01–C07 pass; independent checker accepts valid certificates and rejects each tamper class; CLI exit codes verified.

**Exit gate (§18):** no false clear or false witnessed conflicts against the oracle, isolated tangency cannot become clear, unknown and numeric limits explicit, certificate checker independent of the producer.

## Stage 4 — indexed scenes and broad phase

**Goal:** immutable validated scene, reusable conservative spatiotemporal index, scene queries, deterministic broad phase.

**Work items**

1. `index.rs`: `Scene`, `SceneVersion`, `OccupancyId` (unique caller-supplied `u64`), frame/unit/model-limit metadata; immutable index of conservative timed boxes keyed by stable occupancy/part/segment IDs covering all active segments and `Forever` tails; sorted temporal sweep plus AABB filtering as the required baseline (deterministic BVH only if justified later, with longest-axis sorting x-wins-ties, centroid, stable IDs, median partition). Candidate order ascending IDs then segment/part IDs; deterministic dedup. Incomplete/unrepresentable bounds reject construction or remain unconditional candidates — never silently omitted. Bind index to immutable model/config identity and reject `WrongSceneVersion` or mismatched frame/units/limits/cache config.
2. Scene query `classify_scene` (§9): classify an occupancy against all others in a window with optional recorded exclusion IDs; result order independent of insertion order; any witnessed pair conflict suffices for `Conflict`, otherwise all relevant pairs must be certified clear; budget exhaustion before all candidates are considered yields `Undetermined`.
3. Brute all-pair oracle for differential testing; normative vectors `I01` (including input permutations and incomplete-bound handling) and `I02` (disjoint-time shared-space crossing: time-dependent clear, untimed swept-box lock overlap blocks).
4. Benchmarks: brute scan vs index candidate reduction across 10 / 100 / 1,000 / 10,000 occupancies (§16 workload 3).

**Tests / evidence:** no false negatives from broad phase across randomized scenes, tails, and boundary-touching boxes; permutation-invariant logical output and candidate order; version/config mismatch fails closed; measured candidate rejection rate.

**Exit gate (§18):** broad phase sound, stable result order, version/config mismatch fails closed, brute-vs-index differential tests and workload 3 benchmark recorded.

## Stage 5 — departure and stationary windows

**Implementation note:** the current baseline provides exact feasible-domain tightening, swept-box and midpoint-distance universal clearance, sample-and-displacement universal conflict across finite segments and stationary tails, singleton CCD, complete finite partitions, finite/`Forever` stationary-cell APIs, and an opt-in replay certificate with a bounded checker. Midpoint proofs require each product cell to lie within one motion segment or stationary tail; other cells continue through deterministic subdivision.

**Goal:** wholesale certified integer departure ranges, complete partitions, stationary tick cells and `Forever` tail handling; CLI `departures` and `stationary-windows`.

**Work items**

1. `departure.rs` core types: `DepartureQuery`, `DepartureClass`, `DepartureSpan`, `DepartureResult`, `Completion`, `TickRange`; convenience accessors for certified starts, blocked-for-authorization starts, earliest certified departure; empty query yields empty complete partition with zero work; validate `hi > lo`, `hi <= u64::MAX`, representability of `d + L` for every requested `d` (reject rather than drop); negative signed differences handled without underflow.
2. Universal clearance slabs (§10.3): for candidate span `D=[lo,hi)` use real closed `[lo, hi-1]` and local/absolute cells `U,V`; feasibility filter `[V.lo-U.hi, V.hi-U.lo] ∩ [lo,hi-1]` with exact signed arithmetic; tighten `V` to `[lo+U.lo, hi-1+U.hi]` and `U` to `[V.lo-(hi-1), V.hi-lo]`; clip stationary tails to finite `[lo,hi-1+L]`; conservative swept AABB disjointness; independent midpoint poses with `D2 > (rho + deltaA + deltaB)²` (midpoint is not a contact witness unless timing-feasible); bisect the longer time dimension (local `U` wins ties) within depth/min-width/budget.
3. Universal conflict (§10.4, required baseline): deterministic template samples (segment starts, midpoints, ends) against relevant absolute segments; for fixed `u*`, shifted absolute interval `[lo+u*, hi-1+u*]` entirely inside one fixed segment or tail; all-contact bound `D2 <= (rho - deltaB)²` with `rho >= deltaB`; stationary sample against indefinite stationary obstacle can classify large ranges in one operation.
4. Recursive subdivision and completeness: bisect `D` at `m = lo + floor((hi-lo)/2)`, process `[lo,m)` then `[m,hi)`; singleton runs §10.2/§8/§9 reference CCD; stop on depth/work/output limits and merge adjacent unknown spans; always return a sorted, disjoint, gap-free full partition of `[lo,hi)`. Reserve output capacity for unresolved suffixes or fall back to one whole-range `Indeterminate` span with explicit reason. Single witnessed conflict never labels neighbours `CertifiedConflict`.
5. `stationary_windows` (§10.6): stationary tick cells `[k,k+1]` over continuous closed boundaries, reusing departure machinery with constant local motion of duration 1. For `[N,Forever)`: finite prefix up to ceiling of last finite segment endpoint in scene (and tail start times), tail threshold `max(N, floor(max explicit endpoint)+1)` when representable; prove tail by exact static checks against all active indefinite tails; no horizon-based disappearance assumption; report indeterminate tail if threshold unrepresentable and no direct proof.
6. Optional opt-in departure replay certificate (§10.5): bind the complete partition to the immutable query and starting counters; the checker replays bounded classification, including feasible-domain coverage and universal clearance/conflict inequalities.
7. Exhaustive small-range departure oracle (§15): independent integer-start loop using the continuous linear-circle solver plus static tails (≥10,000 seeded cases in extended CI); sparse trillion-tick cases verifying sublinear work in numeric width.
8. Normative vectors `D01`–`D05` as executable fixtures.

**Tests / evidence:** every clear and conflict span agrees with the reference oracle; D01 exact conflict `0..5` / clear `5..8` including boundary touching; D02 `[0,10^12)` in one span with work insensitive to range; D03 complete partition under partial/zero budget; D04 closed-boundary stationary cells and `Forever` tail; D05 `u64::MAX` boundary validity and negative signed differences.

**Exit gate (§18):** every classified span sound, unknown never silently omitted, large eliminable ranges sublinear in numeric width, complete partitions under all budget limits.

## Stage 6 — hardening, benchmarks, publication

**Goal:** extended CI, fuzzing, `no_std`/WASM verification, benchmarks, integration cookbook, release checklist.

**Work items**

1. CI matrix (§15): `cargo fmt --all -- --check`; `cargo clippy --workspace --all-targets --all-features -- -D warnings`; debug and release `cargo test --workspace`; MSRV 1.85 check; `cargo check -p footprint --no-default-features`; `serde` without `std` where supported; `cargo doc --workspace --no-deps`; WASM `wasm32-unknown-unknown` compile + fixture replay where available; explicitly disclose unsupported targets rather than claiming portability. Native vs WASM logical output comparison before any portability claim.
2. Bounded fuzzing of external DTOs, numeric limits, polygon/trajectory constructors, CCD, certificates, and departure queries: no panics, no silently relaxed constraint, `Unknown` stays blocked.
3. Budget boundary tests, input-order permutation tests, repeated-run determinism with identical counters, regression corpus from oracle/shrinker failures under `tests/fixtures/`.
4. Benchmark programme (§16): workloads 1–6 in release builds; report hardware, compiler/features, allocator, model limits, seeds, bit lengths, budgets, repetitions, p50/p95/p99/max latency, throughput, counts, peak allocation where measurable, witness/proof/unknown fractions, and envelope tightness. Initial p99 < 1 ms target and ≥95% candidate rejection are measurement targets, not release gates; report actual values including unknowns. Document in `docs/benchmarks.md`.
5. Documentation and examples: `README.md` limitations and §0.3 safety boundary; `docs/model.md`, `docs/numerics.md`, `docs/integration.md`, `docs/benchmarks.md`, `docs/decisions.md`; standalone bridge/live-lock examples (§13) with no actual robot control; verify publishable packages (`cargo package --list` / dry run for both crates).
6. Walk the §18 release checklist item by item and record evidence.

**Exit gate (§18 release checklist):** all mandatory stages and normative vectors executable, exact predicates and oracles independent, certified clearance requires complete continuous coverage, contact includes touching/closed boundaries/inflation, unknown/budget/unsupported never clear, stable logical replay under permutations, complete departure partitions with explicit `Forever`, licenses/MSRV/`no_std`/CI verified with no first-party `unsafe`, benchmarks report actual values vs targets, README discloses limitations and no physical safety claims, no placeholder modules and every public proof/result type documented.

## Verification command set

Run from the workspace root; record actual output in `docs/decisions.md` / `docs/benchmarks.md` at each gate.

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace
cargo test --workspace --release
cargo check -p footprint --no-default-features
cargo check -p footprint --no-default-features --features serde
cargo doc --workspace --no-deps
cargo +1.85.0 test --workspace          # MSRV, install if needed
rustup target add wasm32-unknown-unknown
cargo check -p footprint --target wasm32-unknown-unknown --no-default-features
```

Extended CI additionally runs the ≥10,000-case seeded departure oracle, fuzz corpus replay, and WASM fixture replay.

## Normative vector coverage map

| Stage | Vectors |
|---|---|
| 0 | scalar/budget/DTO golden fixtures |
| 1 | S01, S02, S03, S04, S05, S06 |
| 2 | M01, M02, B01 |
| 3 | C01, C02, C03, C04, C05, C06, C07 |
| 4 | I01, I02 |
| 5 | D01, D02, D03, D04, D05 |
| 6 | full regression corpus, oracle suites (§15), workloads 1–6 (§16) |

## Open decisions and review items (§19)

Do not silently choose an interpretation that could weaken invariant F. Record resolution in `docs/decisions.md` before the relevant stage exits.

1. **Exact arithmetic backend (Stage 0):** `num-bigint`/`num-rational` vs bounded checked custom type; verify `no_std + alloc`, MSRV 1.85, and the exact scratch-bit preflight that guarantees no panic on ordinary intermediate operations while reporting `NumericLimit`.
2. **Budget accounting granularity (Stage 0/3/5):** §11.1 requires exact accounting in `docs/numerics.md` and golden fixtures; fix whether scalar comparison/normalization counts as one logical operation and where preflight bounds are charged, then freeze the version-1 counting rules.
3. **Universal conflict inequality asymmetry (Stage 5, resolved):** the candidate is frozen at each deterministic local sample, so `deltaA = 0`; obstacle displacement alone is bounded by `deltaB`. Segment starts, midpoints, and ends are sampled as §10.4 specifies. The finite-segment whole-range fixture verifies this proof path.
4. **Stationary window tail threshold at `u64::MAX` (Stage 5):** §10.6 says to report an indeterminate tail if `max(N, floor(max explicit endpoint)+1)` is unrepresentable; confirm whether any additional direct absence proof is allowed when the scene has no indefinite tails.
5. **Certificate and DTO v1 exact shapes (Stage 0/3, resolved by D-009):** pair/swept-box request fields, certificate proof tags, frame/unit metadata, and the typed/JSON certificate byte limits are published in `docs/model.md` and `docs/numerics.md`.
6. **Chart boundary continuity (Stage 2, resolved by D-008):** adjacent segments compare exact endpoint `(c, s)` pairs. The chart's `quadrant,z` input is retained because it defines the interior interpolation; equivalent endpoint representations remain distinct motion models.
7. **`serde` without `std` (Stage 0/6):** verify `serde` with `default-features = false, features = ["alloc", "derive"]` supports DTO validation under `no_std`; document if JSON DTOs require `std` in CLI only.

## Final report template (per §19)

At completion, report: implementation status per stage 0–6 with evidence; public API and model docs locations; CI commands and results including MSRV and `no_std`/WASM scope; benchmark environment and measured values (with unknown/contact/clear fractions); reproducible fixtures and seeds; known limitations; intentional deviations with documented reasons; unresolved risks and review items still open.
