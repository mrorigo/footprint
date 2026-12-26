# Numerics, limits, and deterministic accounting (version 1)

## Canonical scalar model

All normative geometric inputs and proof calculations use exact rational numbers in `crates/footprint/src/scalar.rs`, backed by `num-bigint` 0.4.8 and `num-rational` 0.4.2 (`BigRational` over `BigInt`).

- A `Rational` is reduced by `gcd`, has a strictly positive denominator, and represents zero as `0/1`. Canonical form is private; constructors are fallible.
- `PartialEq`, `Eq`, and `Hash` are structural comparisons of canonical form and need no arithmetic.
- Exact ordering is available only as `cmp_checked`: the `Ord` trait is intentionally not implemented because cross-multiplication must obey bit and budget limits. Never compare via lossy float conversion.
- Bit size is `BigInt::bits()` (bits of magnitude; zero has 0 bits), applied to numerator magnitude and denominator independently.
- Signed rationals are permitted as intermediates (e.g. time differences and feasibility filters). `Time` is exact nonnegative rational, bounded above by `NumericLimits::max_absolute_tick` (`u64::MAX` by default); `TimeEnd::Forever` is a distinct sentinel, not `u64::MAX`.
- Coordinates use a caller-defined length unit, times a caller-defined tick unit; one scene uses one Euclidean frame and one unit system. Positive angles are CCW.

`Rational::from_f64_exact` (`std` feature) converts finite binary floats exactly; NaN, infinities, and values whose exact denominator exceeds `input_bits` are rejected. Decimal strings are never silently treated as exact measurements; DTO strings must be canonical reduced rationals.

## Default limits

| Limit | Default | Meaning |
|---|---|---|
| `input_bits` | 64 | Max numerator magnitude and denominator bits for validated external inputs |
| `canonical_bits` | 512 | Max numerator magnitude and denominator bits for any produced canonical scalar |
| `scratch_bits` | 1024 | Max bits of any raw temporary allocated by an exact operation |
| `max_absolute_tick` | `u64::MAX` | Inclusive upper bound on explicit finite absolute timestamps |

Invariant: `1 <= input_bits <= canonical_bits <= scratch_bits`. A limit breach returns `ScalarError::NumericLimit`, mapped to `ModelError::InputLimit` during validation, `QueryError::NumericLimit` for defined-but-unrepresentable operations, or `UnknownReason::NumericLimit` for indeterminate cells.

`scratch_bits` is a resource bound, not a rounding rule. Preflight bounds are conservative over-approximations of `num-rational`'s raw temporaries:

| Operation | Raw numerator bound | Raw denominator bound |
|---|---|---|
| `add` / `sub` | `max(na + db, nb + da) + 1`, checked separately as `na + db + 1` and `nb + da + 1` | `da + db` (`lcm(da, db) <= da * db` in `num-rational`) |
| `mul` | `na + nb` | `da + db` |
| `div` (rhs != 0) | `na + db` | `da + nb` |
| `neg` | `na` | `da` |
| `cmp_checked` | `na + db` and `nb + da` | none produced |
| `new` (construct) | `bits(numer) <= input_bits`, `bits(denom) <= input_bits`; `gcd` scratch <= `input_bits` | same denominator bound |

Let `(na, da)` be the numerator/denominator bits of the left operand and `(nb, db)` of the right. Each preflight sum uses checked addition and must be `<= scratch_bits`; if it exceeds the bound, the operation is refused before any big-integer work is delegated. Every produced canonical scalar is checked against `canonical_bits`. gcd of two raw temporaries is bounded by the smaller input, so no raw gcd exceeds `scratch_bits`.

## Deterministic work accounting (v1)

`WorkBudget` holds caller-supplied `BudgetLimits` and mutable `BudgetCounters`. Every charge is a checked pre-increment of one counter; if `current + 1 > limit` or overflows `u64`, `BudgetError { counter }` is returned and **no counter changes**. No wall-clock time drives subdivision.

Charging rules (frozen for algorithm version 1):

| Operation | Charges |
|---|---|
| `Rational::new`, `from_i64`, `from_u64`, `parse_canonical`, `add`, `sub`, `mul`, `div`, `from_f64_exact` | `scalar_ops += 1`, then `scalar_normalizations += 1` (budget checked in that order) |
| `Rational::neg` | `scalar_ops += 1` |
| `Rational::cmp_checked`, `min_checked`, `max_checked` | `scalar_comparisons += 1` |
| `Time::new` | `scalar_comparisons += 1` (nonnegativity and timestamp bound checked together) |
| `TimeWindow::new` | one `cmp_checked` via `scalar_comparisons += 1` |
| Stage 1–5 operations (reserved counters) | `candidate_entries`, `segment_pair_visits`, `part_pair_static_calls`, `distance_primitive_tests`, `temporal_cell_evaluations`, `departure_slab_evaluations`, `envelope_cells`, `certificate_bytes` charged once per logical visit/evaluation/allocation at the start of the operation |

Constants `Rational::zero()` and `Rational::one()` and structural `Eq`/`Hash` are free. Every checked scalar operation and comparison charges before arithmetic; a budget rejection cannot produce a proof or alter completed counters.

`BudgetCounters::total()` sums all counters in `u128` for coarse reporting. `QueryStats` snapshots counters plus maximum refinement depth reached. Golden fixture `tests/fixtures/stage0_scalar.json` pins exact counter values for a fixed deterministic operation sequence; `tests/fixtures/stage1_static.json` pins exact counters for every S01–S06 static vector.

## Stage 1 exact geometry accounting (version 1)

All geometry uses `Point2` and `Rational` checked methods; structural `Eq`, `Hash`, and `Rational::zero()` / `Rational::one()` remain free. No float predicate or hidden tolerance participates in classification. A charged operation that hits a numeric or budget limit returns an error before mutating any counter; static queries map these to `StaticOutcome::Undetermined` with `NumericLimit` or `BudgetExhausted`, never `Separated`.

Explicit `distance_primitive_tests` charges, checked before the primitive's arithmetic:

| Primitive | `distance_primitive_tests` |
|---|---|
| `orientation` | 1 per call |
| `point_in_convex_polygon_inclusive` | 1 per edge visited (early exit on first outside edge) |
| `segment_intersection` | 4 for orientation screen; +1 for collinear overlap selection, endpoint resolution, or exact crossing computation |
| `point_segment_distance_sq` | 1 per call |
| `twice_signed_area` (`ConvexPolygon::new`) | 1 |
| `UnitRotation::new` | 1 |
| `core_distance_sq` (point/point) | 1 |
| `static_relation` / `static_relation_with_ids` | 1 per part-pair evaluation via `part_pair_static_calls`, charged before `classify_part_pair` |

`PartPairStaticCalls` is charged once per `(part_a, part_b)` pair in canonical part order, before distance primitives; traversal stops at the first conflicting pair. When no pair conflicts, the smallest exact `distance_sq_core` pair is reported as the separation diagnostic. `StaticOutcome::Classified` boxes its `StaticRelation` so outcomes stay small in `no_std` builds.

Validation and canonicalization rules:

- `ConvexPolygon::new` rejects fewer than three vertices, duplicate or repeated vertices, zero signed area, and any vertex not strictly left of a directed edge. Clockwise input is reversed before the strict convexity check, then vertices are rotated to the lexicographically smallest `(x, y)` start.
- `Footprint::from_parts` inserts parts into canonical order by core kind, canonical polygon vertices or point coordinates, and radius; duplicate identical parts are rejected. Overlapping distinct parts remain a union, never replaced by a convex hull.
- `UnitRotation::new` requires exact `c² + s² = 1`. `Uncertainty` requires nonnegative `e`, `alpha`, and `c`; effective radius is `rho = r + e + c + R_K * min(alpha, 2)` with `R_K = max(|x| + |y|)` over each core, and clearance `c` is applied once.
- `static_relation` canonicalizes the pair by exact structural content so argument reversal preserves classification, swaps witness roles, and charges identical counters. `static_relation_with_ids` canonicalizes by ascending distinct occupancy ID (rejecting equal IDs) with the same witness mapping.
- Deterministic witness tie-breaking follows canonical part order, then canonical vertex order: vertex containment in the other core, edge intersections (lexicographically smallest overlap endpoint for collinear cases), then first minimum of vertex-to-edge distances from the first core and from the second core. If cores intersect or touch, `witness.a == witness.b` is a common core point; inflated-disk-only contact never fabricates a common-core witness.

## Determinism

Identical validated input, configuration, numeric limits, work limits, and algorithm version produce identical logical outputs and counters. Ordered vectors and canonical sorting are used everywhere; no unordered maps, random tie-breaking, or wall clock in algorithmic code. Serde JSON semantic equality (not byte-level canonical serialization) is normative for DTO v1.

## Stage 2 motion and envelope accounting (version 1)

Motion evaluation uses the same checked rational operations and comparison
charges as Stage 0. `UnitRotation::new` charges one `DistancePrimitiveTests`
operation every time a chart pose is materialized; constant rotations reuse an
already validated value. `EnvelopeCells` is charged before each cell's
midpoint pose and enclosure are computed, including each attempted child in
left-before-right refinement. If a parent enclosure was completed but a child
charge is refused, that valid parent enclosure is returned with
`EnvelopeStatus::Coarse` and `BudgetExhausted`. If the first cell charge is
refused, or no valid bound can be constructed within numeric limits, the
result is `Indeterminate` with no envelope. A partial set of child boxes is
discarded when a parent coarse fallback is used.

Translation restrictions are exact de Casteljau splits. The translation
deformation term is the sum of maximum absolute x and y deviations of the
restricted control points from the interval midpoint translation. For chart
rotation, `Dz` is the maximum absolute difference between the midpoint `z` and
either interval endpoint `z`; the rotational term is
`min(2 * R_K, 2 * R_K * Dz)`. Static midpoint core AABBs are expanded by the
sum of this deformation and the part's effective radius. The box is valid for
all real times in the closed interval, including endpoints.

## Stage 3 continuous pair accounting (algorithm version 1)

`classify_pair` first computes the finite active overlap and inserts every
motion segment boundary in exact ascending order. It charges one
`SegmentPairVisits` per resulting root interval (a singleton active overlap is
one root interval), then one `TemporalCellEvaluations` at the start of every
visited proof cell. Adjacent cells are closed and intentionally share their
boundary. Subdivision is exact midpoint, left first. A rejected charge changes
no counter and records an unresolved cell.

For each temporal cell, the order is: construct both conservative swept
envelopes; if they are disjoint, retain an AABB proof; otherwise sample exact
static relations in start, midpoint, end order with duplicates removed; then
try the strict midpoint distance/displacement inequality for every canonical
part pair. That proof charges `PartPairStaticCalls` once before each
`core_distance_sq`. The inequality is `D2 > (rho_a + rho_b + delta_a +
delta_b)^2`; equality is not clearance. If it fails, exact subdivision follows
until a witness, proof, or explicit limit. A sampled `D2 <= (rho_a + rho_b)^2`
is a valid simultaneous conflict witness. An unsampled tangency remains
unresolved unless another exact proof decides it.

When a typed in-memory `SeparationCertificate` is requested, the library first
counts the byte length of its complete deterministic Rust `Debug`
representation, including both cloned occupancy identities, config, query,
and proof cells. The complete size is calculated before an atomic
`CertificateBytes` charge. The CLI then counts the exact serialized JSON
certificate size through a bounded counting writer before materializing the
wire value. It applies both `max_certificate_bytes` and the remaining
`certificate_bytes` budget to that wire size and atomically charges any amount
by which it exceeds the in-memory representation size. Thus CLI counters
report the larger of the typed representation and wire encoding; neither cap
can truncate a certificate and both failures mark the certificate unavailable
while preserving the independently established `CertifiedClear` result.

## Scene index accounting (version 1)

`index_box_visits` bounds broad-phase traversal independently of candidate narrow-phase work. Index construction charges one visit per scene entry before building that entry's conservative timed boxes. A scene query charges one visit before examining each time-sorted indexed box; exhaustion returns `Undetermined` with `BudgetExhausted`. `candidate_entries` charges once for each distinct scene occupancy admitted by a timed and inclusive-AABB hit, even when multiple segment/part boxes match. Exact start-time and interval comparisons charge `scalar_comparisons` through `Rational::cmp_checked`; exact AABB comparisons do likewise. Deterministic bottom-up index sorting performs exact comparisons and uses no unbudgeted floating-point key.

## Scene index workload evidence

`cargo run --release -p footprint --example scene_index_workload` on the local macOS aarch64 host (rustc/cargo 1.99.1, default features, one run per size) used sparse stationary circles at ten-unit spacing with unit radius and one query at the first occupancy. Results:

| Occupancies | Indexed boxes | Broad-phase candidates | Brute pair checks | Build ms | Query µs | Index box visits |
|---:|---:|---:|---:|---:|---:|---:|
| 10 | 10 | 1 | 10 | 0.259 | 57.666 | 10 |
| 100 | 100 | 1 | 100 | 2.047 | 76.500 | 100 |
| 1,000 | 1,000 | 1 | 1,000 | 22.851 | 224.791 | 1,000 |
| 10,000 | 10,000 | 1 | 10,000 | 123.937 | 943.041 | 10,000 |

This records candidate reduction for the sparse workload, not a latency guarantee. The baseline temporal sweep still inspects time-relevant boxes; a spatial hierarchy remains a separately measured optimization.

## Integer departure ranges

`DepartureSlabEvaluations` charges once before classifying each half-open candidate start range and once before inspecting every recursive product cell and deterministic universal-conflict sample/segment pair. Scene order is canonicalized before classification. Whole-range clearance recursively tightens local `U` and absolute `V` cells against the exact feasible relation `v-u in [lo, hi-1]`, then uses conservative swept-box separation. If boxes overlap and both windows fit one segment or stationary tail, independent midpoint poses and exact core distances are checked against the strict squared bound `(rhoA + rhoB + deltaA + deltaB)^2`. Product cells bisect the longer time dimension (local wins ties), with an eight-level internal cap or the caller's smaller refinement limit; unresolved products cause deterministic integer-range subdivision. Whole-range conflict samples template segment starts, midpoints, and ends. For each sample whose shifted absolute interval lies within one obstacle segment or tail, it places the obstacle at the interval midpoint and proves all-contact using exact core distance and the obstacle's deformation bound. Singleton starts use `classify_pair` with every template segment shifted by exact rational integer addition. Adjacent spans of equal class merge. If output limits are exceeded, the result falls back to one unresolved span over the complete requested range.

`certify_departures_with_certificate` optionally stores the immutable departure query, work limits, starting counter snapshot, completion state, and full span partition. Certificate storage is charged by its checked debug-representation byte length against both certificate caps; exceeding either cap omits the certificate while preserving the classification. `verify_departure_certificate` requires the original query and matching work limits, reconstructs the starting counters, and reruns the classifier under the supplied budget. It accepts only an identical complete ordered partition and completion state.

Stationary finite queries reuse the same unit-duration template. An explicit `Forever` query computes `max(start, floor(max explicit scene endpoint) + 1)` as the tail threshold. The finite prefix includes the cell ending at that threshold. The remaining tail is checked against every indefinite stationary scene tail using exact static predicates; a contact classifies the whole tail as conflict, all strict separations classify it clear, and numeric or representability limits leave it unresolved. If the threshold is not representable, the finite prefix ends at the largest representable tick and the remaining tail is unresolved.
