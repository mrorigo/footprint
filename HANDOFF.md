# Repository handoff

Updated: 2026-12-25. This note describes the current repository state; the
normative contract remains `docs/SPEC.md`, with acceptance work in
`docs/PLAN.md`.

## Invariants and constraints

- Clearance means strict disjointness at every real time. Touch is conflict.
- All predicates and proof arithmetic are exact rationals. No hidden tolerance,
  rounding, or floating-point predicate is allowed.
- Numeric or work limits produce `Undetermined`, never clearance.
- Ordering, witness selection, and counters are deterministic.
- The library forbids unsafe code and supports `no_std + alloc`; MSRV is 1.85.
- Avoid dependencies on other ecosystem projects.
- Rust source comments and public docs use American English and describe
  behavior rather than the repository's implementation schedule.

## Committed baseline

The current branch is `master`. The implementation commits are:

- `32d30d4` — exact numeric foundation.
- `992da75` — static geometry.
- `2ad6f19` — motion and swept bounds.
- `2fcdcc3` — continuous pair CCD foundation.

Changes after `2fcdcc3` are currently uncommitted. Do not commit additional
work unless the user asks.

## Current implementation

The `footprint` library includes exact rational arithmetic and budgets,
canonical convex parts, static distance/conflict predicates, exact piecewise
motion, conservative timed boxes, deterministic pair CCD, separation
certificates, certificate verification, and validating JSON DTOs. The CLI
implements `validate`, `pair`, `swept-boxes`, and `verify`.

Pair requests contain two occupancies with decimal-string IDs, exact parts,
uncertainty, motion, a finite closed window, and explicit limits. Inputs are
canonicalized by ID. Pair certificates embed the complete request; the CLI
verifier also requires the separately supplied original request to match.
See `docs/model.md` for the exchange shape and command exit codes.

The CCD test suite covers tunnelling, asynchronous crossing, boundary contact,
stationary tails, isolated tangency and budget exhaustion, unresolved onset
prefixes, certificate tampering, and a 240-case fixed-seed exact linear-circle
oracle. CLI tests cover result exit codes, swept boxes, certificate checking,
stale requests, and pair-order determinism.

## Verification

Run offline because dependencies are cached locally:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features --offline -- -D warnings
cargo test --workspace --offline
cargo test --workspace --release --offline
cargo +1.85.0 test --workspace --all-features --offline
cargo check -p footprint --no-default-features --offline
cargo check -p footprint --no-default-features --features serde --offline
cargo doc --workspace --no-deps --offline
cargo check -p footprint --target wasm32-unknown-unknown --no-default-features --offline
cargo check -p footprint --target wasm32-unknown-unknown --no-default-features --features serde --offline
```

The current full workspace, release, MSRV, `no_std`, docs, and WASM gates pass.
A passing compile gate is not proof of native/WASM output equivalence.

## Remaining work

1. Keep the remaining review items in `docs/PLAN.md` §9 visible. In particular,
   scratch-bit preflight tightness and exact counter accounting still need
   review; universal conflict and stationary-window work belongs to later
   features.
2. Cross-target logical output equivalence is not established by the WASM
   compile checks.
