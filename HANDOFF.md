# HANDOFF — Footprint repository state for the next agent

Date written: 2026-12-25. Written by the Stage 1 agent so work can continue
without conversation history. Read `AGENTS.md`, `docs/SPEC.md`, and
`docs/PLAN.md` before doing anything else; they are normative for this repo.

## 1. What this project is

`footprint` is a conservative continuous spatiotemporal geometry library for
moving 2D rigid bodies, written in Rust. It is deliberately independent of any
other ecosystem project (no Interlock/clearpath/Tempo/Swarm dependencies).
`docs/SPEC.md` is the normative contract; `docs/PLAN.md` is the staged build
order (Stages 0–6); `docs/numerics.md` freezes exact budget accounting;
`docs/decisions.md` records decisions and verification evidence.

### Invariant F (non-negotiable)

- `CertifiedClear`/separation requires **strict** disjointness at every real
  time. Touching (boundary contact) is a conflict, never clearance.
- Exact rationals only. No hidden tolerance, no rounding, no float predicates
  anywhere in classification.
- Numeric or budget limits produce `Undetermined`, **never** clearance.
- Deterministic canonical ordering, witness tie-breaking, and counter
  accounting must be reproducible; argument reversal must preserve
  classification and swap witness roles.
- Ambiguities that could weaken F must be flagged in `docs/PLAN.md` §9 and
  resolved in `docs/decisions.md` before a stage exits (SPEC §19). Never
  silently pick an interpretation.

### Hard constraints

- `#![forbid(unsafe_code)]` (workspace lint), `no_std + alloc` for the
  `footprint` library, MSRV 1.85, edition 2024.
- All comments/docs in American English.
- `// Rust guideline compliant YYYY-MM-DD` mark at the top of every `.rs`
  file under `crates/footprint/src/`.
- Public items need canonical docstrings (summary + `# Arguments`/`# Returns`/
  `# Errors`/`# Panics` where applicable).
- Structured logging only in production code; never `println!` for logging.

## 2. Current git state

- Branch `master`. Commits: `7e486a6` (initial) → `32d30d4` ("Implement Stage 0
  scaffold and exact numeric foundation") → `992da75` ("Implement Stage 1 exact
  static geometry", authored by mrorigo, 10 files, +3662 lines: `shape.rs`,
  `pose.rs`, `distance.rs`, `lib.rs`, both Stage 1 test files, the fixture,
  and the `README.md`/`docs/numerics.md`/`docs/decisions.md` updates).
- The committed tree is exactly the tree verified in §3 (same file set); the
  verification evidence below predates the commit but applies to it.
- Stage 2 was explicitly started by the user after Stage 1 was committed.
  `motion.rs` was reconciled and replaced with the reviewed exact motion API;
  `bounds.rs` is wired into `lib.rs`. Stage 2 remains uncommitted for review.
- The current Stage 2 working tree includes source, tests, and docs changes;
  `HANDOFF.md` is also untracked. Do not commit Stage 2 unless asked.
- Commit style when asked to commit: imperative one-line summary (see the two
  existing commit messages).

## 3. Verification status (re-run on 2026-12-25, all passing)

Toolchain: rustc/cargo 1.99.1, macOS aarch64. `cargo +1.85.0` and the
`wasm32-unknown-unknown` target are installed. Crates are cached; use
`--offline` on every cargo command.

| Command | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets --all-features --offline -- -D warnings` | pass |
| `cargo test --workspace --offline` | 24 tests across 7 binaries, all pass |
| `cargo test --workspace --release --offline` | pass |
| `cargo +1.85.0 test --workspace --all-features --offline` | pass (MSRV gate) |
| `cargo check -p footprint --no-default-features --offline` | pass (`no_std + alloc`) |
| `cargo check -p footprint --no-default-features --features serde --offline` | pass |
| `cargo doc --workspace --no-deps --offline` | pass |
| `cargo check -p footprint --target wasm32-unknown-unknown --no-default-features [--features serde] --offline` | pass (compile only) |

Test breakdown (debug and release identical): `footprint` lib 10 unit tests,
`stage0_golden` 3, `stage1_static` 5, `static_oracle` 3, `footprint-cli` 3,
plus empty doc-test binaries.

## 4. Stage 1 implementation summary

### Modules (`crates/footprint/src/`)

- `shape.rs`: `Point2`, `ConvexPolygon` (strictly convex, CCW, canonical
  rotation to lexicographically smallest `(x, y)` start; rejects <3 vertices,
  duplicates, zero signed area, non-strict-convexity; CW input is explicitly
  reversed), `ConvexCore` (Point | Polygon), `Part` (nonnegative radius; point
  core requires `r > 0`), `Footprint` (union of parts, canonical order;
  identical duplicate parts rejected; overlapping distinct parts remain a
  union, never a hull), `R_K = max(|x| + |y|)` over each core, `circle` and
  `rectangle` constructors.
- `pose.rs`: `UnitRotation::from_quadrant(q, limits, budget)` is fallible and
  requires exact `c² + s² = 1`; `Pose`; `Uncertainty` with conservative
  inflation `rho = r + e + c + R_K * min(alpha, 2)` (clearance `c` applied
  once); `PlacedFootprint` / `PlacedPart`.
- `distance.rs`: exact primitives `orientation`,
  `point_in_convex_polygon_inclusive`, `segment_intersection`,
  `point_segment_distance_sq`, `core_distance_sq`, and
  `static_relation` / `static_relation_with_ids`. Classification:
  `Separated` iff `D2 > rho_sum²`; `ContactOrOverlap` iff `D2 <= rho_sum²`
  (touching is conflict); limits yield `Undetermined { NumericLimit }` or
  `Undetermined { BudgetExhausted }`. `StaticOutcome::Classified` holds
  `Box<StaticRelation>` (boxed to satisfy `clippy::large_enum_variant`;
  `StaticRelation` is 392 bytes). NOTE: this file needs
  `use alloc::boxed::Box;` for the `no_std` build — that bug was already
  fixed, don't reintroduce it.
- Union diagnostics: on conflict, report the first canonical conflicting part
  pair's `(D2, rho_sum)` (SPEC §6/§14), not a global minimum; when clear,
  report the smallest exact core `D2` pair.
- `static_relation_with_ids` canonicalizes by ascending distinct occupancy ID
  (rejects equal IDs); plain `static_relation` canonicalizes by exact
  structural content. Reversal swaps witness roles and charges identical
  counters (tested).
- Witness tie-breaking (deterministic): canonical part order, then canonical
  vertex order — vertex containment in the other core, edge intersections
  (lexicographically smallest overlap endpoint for collinear cases), then
  first minimum of vertex-to-edge distances from each core. If cores
  intersect/touch, `witness.a == witness.b` is a common core point;
  inflated-disk-only contact never fabricates a common-core witness.

### Budget accounting (frozen in `docs/numerics.md`, Stage 1 section)

- Charged before the operation; a limit hit returns an error without mutating
  counters. `distance_primitive_tests` charges: `orientation` 1/call;
  `point_in_convex_polygon_inclusive` 1 per edge visited (early exit);
  `segment_intersection` 4 for the orientation screen plus 1 per collinear /
  endpoint / crossing branch; `point_segment_distance_sq` 1/call;
  `twice_signed_area` and `UnitRotation::new` 1 each; point/point
  `core_distance_sq` 1.
- `part_pair_static_calls` charged once per part pair in canonical order,
  before `classify_part_pair`; traversal stops at the first conflicting pair.
- Every fixture case in `tests/fixtures/stage1_static.json` carries a
  `counters` object with exact expected values; `stage1_static.rs` asserts
  zero counter drift per case AND reversal-charge equality.

### Key scalar decision (do not regress)

`Rational` intentionally has **no `Ord`**: exact ordering is only available as
`Rational::cmp_checked` so cross-multiplication obeys bit/budget limits. Never
add `Ord`/`PartialOrd` impls or compare via float conversion. The checked
small-integer fast path is deliberately deferred until after Stage 3
correctness gates.

## 5. Test and fixture inventory

- `tests/fixtures/stage0_scalar.json`, `tests/fixtures/stage0_validate.json`
  (Stage 0 goldens; `crates/footprint/tests/stage0_golden.rs`).
- `tests/fixtures/stage1_static.json`: 11 executable cases covering S01, S02,
  S03, S05, S06 from SPEC, each pinning classification, exact `D2`,
  `radius_sum`, and exact counters. S04 (canonicalization/malformed) is a
  separate test.
- `crates/footprint/tests/stage1_static.rs` (5 tests):
  `normative_static_vectors_s01_to_s06`,
  `s04_canonicalization_and_malformed_rejection`,
  `s03_crossing_rectangles_have_common_witness`,
  `s06_rotational_inflation_cap_and_uncertainty_validation`,
  `stage1_limits_yield_undetermined_never_clearance` (zero-budget pair call →
  `Undetermined { BudgetExhausted }` with unchanged counters; tight numeric
  limits → `Undetermined { NumericLimit }`, never clearance).
- `crates/footprint/tests/static_oracle.rs` (3 tests):
  `randomized_differential_against_independent_oracle` (300 fixed-seed cases,
  seed `0x5eed_1234_5678_9abc`; independent SAT separating axes for
  polygon/polygon, brute-force segment distance for polygon/circle, analytical
  circle/circle; does NOT reuse `footprint::distance`),
  `randomized_polygon_canonicalization_permutations` (80 hulls × 12
  rotations/reversals must canonicalize identically),
  `analytical_circle_circle_and_sat_axes`.
- Oracle lessons learned (already fixed; don't reintroduce):
  - `o_sat_polygons` must use a common origin per axis.
  - Edge-normal SAT for polygon-vs-circle is incomplete near sharp corners;
    it must also check `o_point_in_polygon` plus brute-force minimum
    segment distance `<= radius²`.
  - Test expectations: for conflicts, verify the reported `(D2, rho_sum)`
    matches some oracle part pair and `D2 <= rho_sum²`; only for clear cases
    must reported `D2` equal the global minimum.

### Regenerating fixture counters (if charges ever change legitimately)

1. Temporarily add `eprintln!("COUNTERS {id} {:?}", budget.counters());`
   after the `static_relation` call in `stage1_static.rs`.
2. Run `cargo test --test stage1_static normative_static --offline -- --nocapture`
   and pipe through a small script that parses `COUNTERS <id> BudgetCounters {...}`
   lines into the `counters` field of each case in
   `tests/fixtures/stage1_static.json`.
3. Remove the `eprintln!` and re-run the suite. The `fixture_counters` helper
   in the test file reconstructs `BudgetCounters` from the fixture.

## 6. Remaining work and next steps

1. **Docs sync (Stages 0–2).** `docs/numerics.md` has Stage 1 and 2
   accounting; `docs/decisions.md` has D-007/D-008 and verification evidence;
   `docs/model.md` covers motion and swept bounds; `README.md` describes
   Stages 0–2.
   Note: the `AGENTS.md` checklist references
   `docs/USER-GUIDE.md`, `docs/RUST_INTEGRATORS_GUIDE.md`,
   `docs/TYPESCRIPT_INTEGRATORS_GUIDE.md`, `.skills/warmplane/SKILL.md`, and
   a `ui/` bundle — **none of these exist in this repo**. Do not chase them;
   the applicable sync targets here are `docs/numerics.md`,
   `docs/decisions.md`, and `README.md`.
2. **Open review items**: six items remain in `docs/PLAN.md` §9 and
   `docs/decisions.md`. D-008 resolves chart continuity by exact endpoint
   `(c, s)` comparison while retaining each chart's `quadrant,z` interpolation.
   Stage 1–2 budget accounting is documented; remaining review concerns apply
   to later-stage boundaries, certificates, and DTOs.
3. **Stage 1 exit gate (PLAN §18)**: met and committed (`992da75`). No
   further Stage 1 work is pending unless review items below are reopened.
4. **Next stage (only when asked)**: Stage 3 — certified continuous collision
   detection and certificates, per `docs/PLAN.md`.

## 7. Environment and workflow notes

- Always use `--offline`; all dependencies are cached:
  `num-bigint 0.4.8`, `num-rational 0.4.2`, `num-integer 0.1.47`,
  `num-traits 0.2.19`, `serde 1.0.230`, `serde_json 1.0.157` (all
  `default-features = false`, MSRV-compatible, `no_std + alloc`). See D-001 in
  `docs/decisions.md` for the evidence table.
- Workspace lints (`Cargo.toml`): `unsafe_code = "forbid"`; clippy
  `all`+`pedantic` as warnings; `must_use_candidate`, `missing_errors_doc`,
  `missing_panics_doc` are **allowed** until the Stage 6 documentation pass —
  do not "fix" those by adding attributes now, and do not re-enable them
  without coordinating the Stage 6 plan. The accidental
  `missing_docs = "warn"` addition was already reverted; keep it out.
- `cargo fmt --all` rewrites are expected; the repo enforces
  `cargo fmt --all -- --check` in CI.
- Verification standard: never claim completion without visible command output
  showing tests/gates passing. Re-run the full table in §3 after any change.
- Pre-existing clippy gotchas already solved in Stage 1 tests (use
  `usize::try_from`/`u32::try_from`/`i64::try_from` instead of `as` casts on
  u64 values; keep functions ≤100 lines; avoid identical match arms; no
  redundant `BigInt::from` on already-`BigInt` values).

## 8. Quick orientation commands

```sh
git log --oneline -3          # 992da75 = Stage 1 (committed), 32d30d4 = Stage 0
git status --short            # Stage 2 changes and this handoff are uncommitted
cargo test --workspace --offline        # full suite, 29 tests
cargo clippy --workspace --all-targets --all-features --offline -- -D warnings
cargo +1.85.0 test --workspace --all-features --offline    # MSRV gate
```
