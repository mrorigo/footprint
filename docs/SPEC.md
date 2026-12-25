# Footprint — Conservative continuous spatiotemporal geometry

**Version:** 0.1.0-draft  
**Status:** Proposed normative specification  
**Date:** 2026-12-25  
**Language:** Rust  
**License:** MIT OR Apache-2.0 (proposed)  
**Audience:** Implementers, reviewers, integrators and autonomous coding agents

## 0. Implementation mandate

Implement Footprint as an independent, deterministic Rust library for constructing and querying the occupied space of moving two-dimensional rigid bodies. Its initial application is coordination of autonomous industrial vehicles, including changing payload profiles and noncircular footprints. The library MUST be useful without Interlock, clearpath, Tempo, Swarm, robot middleware or a physics engine.

Footprint answers three different questions:

1. What conservative spatial envelope contains a body over a specified time interval?
2. Can two modeled bodies intersect at the same instant, anywhere in a specified continuous-time interval?
3. Which integer departure times can be certified clear when a fixed local movement is shifted against one or more already scheduled occupancies?

These are distinct queries. Intersecting swept spatial envelopes do not imply simultaneous collision. Checking only sample poses does not prove a continuous trajectory clear. Checking one departure time does not establish that neighbouring departures are safe.

The primary deliverable is a library with a defensible clearance contract, deterministic work bounds, independently checked primitives and reproducible benchmarks. The implementation sequence in §18 is mandatory. Do not start with a graphical demonstration or a fast approximate collision detector and later attempt to infer correctness.

### 0.1 Normative language

MUST, MUST NOT, REQUIRED, SHALL and SHALL NOT denote mandatory requirements. SHOULD denotes a recommendation that may be departed from with a documented reason. MAY denotes an option. API snippets are semantic contracts, not already implemented code. Future and informative sections do not impose v0.1 functionality.

### 0.2 Scope

| Footprint owns | Footprint does not own |
|---|---|
| Validated 2D footprints and local reference frames | Finding spatial paths |
| Continuous rigid motion and finite/indefinite stationary occupancy | Time-parameterizing a path to satisfy vehicle dynamics |
| Conservative swept spatial bounds | Braking control, sensing, localization |
| Static and continuous collision/clearance queries | Traffic priorities, reservations, plan commitment |
| Spatiotemporal broad phase and collision witnesses | Persistent state authority, task assignment |
| Conservative certified departure windows | Multi-agent search or optimal routing |

No dependency on the other projects in the ecosystem. Integrations are separate crates/applications. Footprint does not invent a vehicle trajectory when one has not been supplied.

### 0.3 Safety boundary

Every result refers to the supplied mathematical bodies, continuous motions, conservative uncertainty bounds and numerical model. There is no claim of collision freedom in the physical world, hard real-time behaviour, emergency-stop performance, safety certification or conformance to a safety standard.

A caller must establish that nominal trajectories, loaded bodies, calibration, localization and tracking errors, timing uncertainty, stopping envelopes and environmental objects are represented conservatively. A model that omits an object or an interval cannot protect against it. Untrusted or incomplete input must not become an affirmative clearance result. Human safety and local safety mechanisms are independent obligations.

**Core clearance invariant F:** A result marked CertifiedClear over a specified domain means that for every time (and, for departure queries, every candidate departure) in that domain, the corresponding modeled occupied sets are strictly disjoint. Touching counts as conflict.

Conservative bounds may yield false positives or unknown results, never a false CertifiedClear under this model. An unknown result is not proof of contact, but must be treated as blocked by an authorization layer.

## 1. Design and packaging

### 1.1 Principles

- Exact reference arithmetic; conservative approximations only when explicitly justified.
- Explicit continuous-time semantics, including endpoints, tails and time shifting.
- Deterministic canonical representations and traversal order.
- Separate approximate broad phase, certified separation and witnessed contact.
- No silent success on exhausted work, unrepresentable numbers or unsupported geometry.
- Independent verification of certificates and differential tests against simple reference algorithms.
- Stateless queries over immutable models; indexing is an explicit reusable acceleration mechanism.
- Narrow interfaces for callers, not robotics-specific global state.

### 1.2 Workspace

```text
footprint/
  Cargo.toml
  SPEC.md
  README.md
  LICENSE-MIT
  LICENSE-APACHE
  crates/
    footprint/
    footprint-cli/
  docs/
    model.md
    numerics.md
    integration.md
    benchmarks.md
    decisions.md
  tests/fixtures/
  examples/
  .github/workflows/ci.yml
```

Core modules: `scalar`, `shape`, `pose`, `motion`, `occupancy`, `bounds`, `distance`, `ccd`, `index`, `departure`, `diagnostics`. Organize internals as necessary; do not prematurely split each module into a crate.

- Safe Rust, edition 2024, proposed MSRV 1.85. Document and test MSRV or document justified changes.
- Core builds as `no_std + alloc` with default features disabled. Default `std` supplies conveniences, optional `serde` supplies validating wire DTOs. No async requirement.
- First-party production code uses `#![forbid(unsafe_code)]`.
- No I/O, wall-clock reads, random seed generation, hidden threads or global mutable state inside algorithmic crates.
- Prefer established, compatible exact-integer/rational primitives (evaluate their no_std and MSRV support) rather than implementing a general big-integer library. Optional accelerated geometry backends may be tested later, but their approximate answers cannot be accepted as proof of separation without conservative verification.
- Support native and WASM compilation as test targets. Claim cross-target reproducibility only after verification.

## 2. Numeric contract

### 2.1 Scalar model

All normative geometric inputs and proof calculations use exact rational numbers. Coordinates are in a caller-defined length unit, times in a caller-defined tick unit. One scene uses one Euclidean coordinate frame and one unit system. No implicit scale, degrees-to-radians conversion or coordinate transform. Positive angles are counterclockwise in a right-handed Cartesian plane (x right, y up).

A canonical rational is an integer numerator / strictly positive integer denominator, reduced by gcd, zero represented as 0/1. Comparison and arithmetic are exact. Inputs default to a configurable maximum of 64 bits for numerator magnitude and denominator; intermediate normalized rationals default to 512 bits each. Use arbitrary precision internally with explicit limits, or a checked bounded exact type with equivalent documented limits. An intermediate limit is a resource bound, not a rounding rule. Never compare via lossy float conversion. Evaluate the bit-size bound on each produced canonical scalar; guard raw temporary growth using conservative preflight bounds and separately documented maximum scratch bits. Ensure scratch limit is sufficient for ordinary intermediate operations, and report a NumericLimit if it is not.

Rational arithmetic that cannot be completed within limits, including exact comparisons, cannot justify a proof. Return typed errors during validation and indeterminate cells during queries. Do not saturate coordinates, round roots, treat overflow as no collision or substitute an unchecked floating predicate.

For performance, a checked small-integer fast path with proven exact fallback SHOULD be added after correctness. Float input/output is an optional convenience only: exact conversion of finite binary values or outward interval conversion with explicit uncertainty. Do not silently interpret a rounded decimal as an exact measurement. NaN and infinities are invalid.

### 2.2 Time

```rust
pub struct Tick(pub u64);
pub struct Rational { /* canonical; private */ }
pub struct Time(/* exact nonnegative rational */);
pub enum TimeEnd { Finite(Time), Forever }
pub struct TimeWindow { /* start <= end, inclusive endpoints */ }
```

Geometric queries concern **real continuous time**, not only integer ticks. The exact rational representation describes parameters, boundaries and rational witnesses; the proof must cover irrational interior instants as well. A finite query window [a,b] is closed and may be a singleton a=b. End Forever is a distinct sentinel, not u64::MAX or floating infinity. Use checked addition/translation; an absolute time is bounded by u64::MAX inclusive for finite explicit timestamps in the integer-tick integration profile. Constant tails extend mathematically beyond this boundary. Rational intermediates may be signed (e.g. time differences), but explicit absolute timestamps must be nonnegative and within configured limits.

A trajectory is active precisely on its declared closed domain; optional stationary tail extends it to Forever. Outside the active domain the mathematical object is absent. This is a declared model fact, **not an inference of physical disappearance**. An integration must represent unconfirmed occupancy explicitly.

Interlock uses half-open integer intervals and integer departure decisions. Footprint uses closed geometric time checks, including coincident phase boundaries. It intentionally considers simultaneous touch at a shared endpoint a collision. See §13 for conservative conversion. Never attempt to import half-open boundary exclusion into the geometric proof by dropping a sample or subtracting an epsilon.

## 3. Footprints

### 3.1 Mathematical occupancy

A shape consists of one or more convex parts fixed to a common local reference frame. Each part is a compact convex core K (single point or strictly convex polygon) Minkowski-summed with a disk of radius r >= 0. A point core requires r > 0, representing a circle. A polygon may have r=0 or positive dilation. A rectangle is a polygon convenience constructor. A multi-part union may be nonconvex and represents the union of all parts, not its convex hull. Every part is checked against every relevant other part when necessary.

A pose is translation p and rotation R in SO(2). Exact nominal occupancy of a part is

```text
O(t) = p(t) + R(t) K ⊕ Disk(r + m)
```

where m is a fixed conservative inflation radius for that part/profile (§5). Full body occupancy is the union. Locations of cores are in body coordinates relative to the reference point, which need not be inside the shape. The disk is invariant under rotation. Allow explicit loaded/unloaded profiles as separate immutable shapes; mid-motion shape mutation unsupported. Supply a split motion with separately validated models and conservative boundary coverage if load changes; do not silently shrink an already issued envelope.

Suggested API:

```rust
pub struct Point2 { pub x: Rational, pub y: Rational }
pub enum ConvexCore { Point(Point2), Polygon(ConvexPolygon) }
pub struct Part { /* core, dilation radius */ }
pub struct Footprint { /* nonempty sorted validated parts */ }
impl Footprint {
    pub fn circle(center: Point2, radius: Rational) -> Result<Self, ModelError>;
    pub fn rectangle(min: Point2, max: Point2) -> Result<Self, ModelError>;
    pub fn from_parts(parts: Vec<Part>) -> Result<Self, ModelError>;
}
```

### 3.2 Validation and canonicalization

- Polygons have at least 3 distinct vertices, nonzero signed area, strictly convex CCW boundary and no self-intersection. Accept CW input only by explicit canonical reversal. Reject repeated first vertex, duplicate vertices, zero-length edges, collinear consecutive triples and nonconvex order; do not silently replace a concave shape with its convex hull.
- Validate strict convexity robustly: for each directed CCW edge, every vertex other than endpoints is strictly on its left. Exact orientation by cross product. This O(n²) initial validation is acceptable within configurable per-part input limits.
- Canonical polygon rotates vertex list to lexicographically smallest (x,y). Shapes sort parts by canonical content, reject identical duplicate parts (overlap between different parts allowed). Radii nonnegative; dimensions positive. Include local offset in radius bounds.
- Provide optional convex hull helper only if separately documented; hull is a conservative replacement, not equal geometry.
- Pose transforms preserve exact convexity because rotation matrices are orthogonal with determinant +1.
- No point/line degeneracies as physical polygon inputs; a point core with positive dilation is allowed.

Define a conservative rational radius bound R_K = max over core vertices (|x|+|y|), including point cores. This bounds Euclidean distance from reference origin; use it for rotation deviation. The additive disk radius does not require angular inflation since it is rotation-invariant about its translated centre/core.

## 4. Continuous motion

### 4.1 Rationale and representation

A linear interpolation of angle with arbitrary trigonometric floating-point evaluation is not the initial normative model. A design that claims exact clearance cannot hide transcendental rounding error. Use an exact rational chart for orientation and piecewise polynomial translation. This is a **specified motion interpolation**, not a claim that every external pose stream follows it.

Each piece has finite positive duration and normalized parameter u=(t-start)/(end-start) in [0,1]:

- translation: linear (two rational points) or cubic Bézier (four rational control points);
- rotation: constant exact rational unit rotation, or a quarter-turn chart with a linearly interpolated rational parameter z(u).

For the chart define

```text
z(u) = (1-u) z0 + u z1,    -1 <= z0,z1 <= 1
C(z) = (1-z²)/(1+z²)
S(z) = 2z/(1+z²)
R(u) = Q_q [[C,-S],[S,C]], q in {0,1,2,3}
```

Q_q is the exact integer rotation through q*pi/2. This parameterization represents a relative angle from -pi/2 to +pi/2; its angle derivative magnitude with respect to z is 2/(1+z²) <= 2. It therefore supplies a rational upper bound on angular displacement. A chart segment can sweep up to pi radians monotonically (or stay constant); larger rotations require multiple segments. Constant rational unit rotations validate c²+s²=1 exactly. Orientations at shared segment endpoints MUST have exactly identical (c,s), even when charts differ. Translation endpoints also match exactly. No pose discontinuities inside a trajectory.

Interpolate z, **not angle**. Motion angular speed is generally nonconstant. Tempo or another adapter must either generate this law or supply a conservative error envelope for approximating its own interpolation. Time alignment, not just geometric proximity, matters.

### 4.2 Translation evaluation and subdivision

Linear translation uses exact rational interpolation. Cubic translation uses exact de Casteljau evaluation and interval restriction. For any closed subinterval of normalized time, derive its restricted control polygon (split at its endpoints); translation lies in the convex hull of those controls. Singleton reduces to the exact evaluated point. Bound p(t) coordinatewise by control extrema; no sampling-only bounds. Use exact rational parameter arithmetic.

The shape reference point and motion interpolation are explicit. Cubic control points may define a nonconstant velocity and even a stationary curve; Footprint does not infer a maximum speed, feasible curvature or braking capability.

### 4.3 Trajectory and occupancy types

```rust
pub struct Pose { /* translation, validated unit rotation */ }
pub enum Translation { Linear([Point2;2]), Cubic([Point2;4]) }
pub enum Rotation {
    Constant(UnitRotation),
    Chart { quadrant: u8, z0: Rational, z1: Rational },
}
pub struct Segment { /* start, end, translation, rotation */ }
pub struct Motion { /* ordered contiguous segments; optional stationary tail */ }
pub struct Occupancy { /* shape, uncertainty, motion, stable ID */ }
```

A motion is one of:
- finite nonempty contiguous segments, active from first start to last end inclusive;
- same plus indefinite constant tail at final pose;
- stationary at an exact pose on a finite closed window or [start,Forever).

Segment starts/ends may be rational. A departure template is an immutable finite motion starting at local time 0 with explicit duration L; no Forever tail on a template queried by shifting (§10). It may contain stationary sections. Absolute occupancies may have tails. Closed endpoints may belong to two segments; evaluate both consistently or deduplicate identical endpoint results. No gaps in one motion. Multiple disjoint active periods require multiple occupancies.

Shape continuity and pose continuity are distinct; a motion is bound to an immutable footprint and uncertainty profile. Construction rejects gaps, overlap beyond shared boundaries, nonpositive duration, nonmatching endpoint poses and unsupported rotation.

## 5. Uncertainty and conservative inflation

Inputs per occupancy: nonnegative positional error radius e (Euclidean), angular error bound alpha (radians), and clearance contribution c. Angular bounds concern the absolute shortest orientation difference between nominal and actual pose at each modeled time. Use conservative radius per part

```text
m = e + c + R_K * min(alpha, 2)
```

because the chord displacement of a core point is bounded by both R_K*alpha and 2R_K. If alpha>=2, the rotational bound is 2R_K; this is conservative even for arbitrary heading. The inflated disk r+m is normative modeled occupancy, not a probability distribution. A pair's effective clearance margin is the sum of contributions; document this to avoid double application. Contact between inflated bodies is a modeled conflict even if nominal physical footprints are separated.

Measurement, payload shape uncertainty and calibration can be converted into a larger e or shape. Timestamp uncertainty is not automatically covered by position/angle margins. Caller must independently bound pose error at the **same absolute time** (e.g. through a proven time-shift displacement bound), enlarge the spatial envelope or represent a conservative time range. No automatic arbitrary timing jitter, covariance, correlated uncertainty or stochastic risk.

## 6. Exact static queries

### 6.1 Distance

For two transformed convex cores compute exact squared minimum Euclidean distance. For intersecting/touching cores distance is 0. Reference algorithm:

- exact segment intersection (including endpoints and collinear overlap) via orientation and bounding boxes;
- exact inclusive point-in-convex-polygon via edge signs;
- for disjoint cores, minimum of squared vertex-to-edge distances in both directions, including point/point as special case.

For a point P and segment AB, set w=B-A, lambda=dot(P-A,w)/dot(w,w), clamp lambda to [0,1], witness closest point A+lambda*w. Compute squared distance exactly. Handle zero-length segment defensively or reject invalid internal geometry. If cores overlap, return a valid contact witness (contained vertex, exact edge intersection point or lexicographically smallest overlap endpoint); do not fabricate an intersection witness if only inflated disks touch. Ties use fixed order of canonical part/vertex/edge IDs. For pair order canonicalize by occupancy ID (distinct IDs required in scene); reversal must preserve classification and swap witness roles.

For convex parts with effective radii rhoA,rhoB, let D2=distance squared between cores and rho=rhoA+rhoB. Static collision iff D2 <= rho². Return both closest core points and squared distance when disjoint cores; these are core witnesses, not necessarily actual contact points on rounded boundaries. For overlap use a common core point.

### 6.2 API outcomes

```rust
pub enum StaticRelation {
    Separated { distance_sq_core: Rational, radius_sum: Rational, witness: ClosestPair },
    ContactOrOverlap { distance_sq_core: Rational, radius_sum: Rational, witness: ClosestPair },
}
```

Static union query returns conflict if any part pair conflicts, clear if all separated; report first canonical conflicting pair. For a minimum-distance diagnostic across differently dilated parts, core squared distance alone is not the minimum distance of inflated sets; do not report it as such. Optional distance lower bounds may use exact squared comparisons or conservative root intervals. Never require sqrt for predicate correctness.

## 7. Swept bounds and spatial envelopes

### 7.1 Bounds over time

For a segment restricted to time cell I choose its exact rational midpoint t0 and evaluate pose there. Obtain rational bound Bp on Euclidean translation displacement from p(t0): use max absolute deviations of each coordinate of restricted control hull and sum them (L1 >= L2). For chart rotation choose max(|z(lo)-z(t0)|,|z(hi)-z(t0)|) = Dz. Rotational displacement is bounded by min(2R_K, 2R_K*Dz). Constant rotation bound 0.

```text
delta_K(I) = Bp + min(2R_K, 2R_K*Dz)
K(t) subset K(t0) ⊕ Disk(delta_K(I)) for all t in I
Hausdorff(K(t),K(t0)) <= delta_K(I)
```

Stationary intervals delta=0. This bound is valid for all real t, not just rationals. A part's swept bounding box is the exact transformed midpoint core AABB expanded by rho+delta in each axis. A time-independent alternative uses translation hull expanded by R_K+rho; intersect the two valid enclosures when convenient. Refine by deterministic subdivision; union of child boxes encloses the swept set. For multiple parts and segments use a union, not one box unless explicitly requested.

### 7.2 Spatial envelope API

```rust
pub struct Aabb { /* exact closed min/max */ }
pub struct TimedBox { pub time: TimeWindow, pub bounds: Aabb, /* source IDs */ }
pub struct SpatialEnvelope { /* validated nonempty union of closed boxes */ }
pub fn swept_boxes(occupancy: &Occupancy, window: &TimeWindow,
                   options: &EnvelopeOptions, budget: &mut WorkBudget)
    -> Result<EnvelopeResult, QueryError>;
```

EnvelopeResult indicates complete conservative coverage and optional tightness target achieved/unmet. Partial results MUST NOT masquerade as complete. If a valid coarse bound exists, budget exhaustion during refinement may return that coarse valid envelope (with explicit coarse flag). If no bound can be proven for some active interval, return indeterminate, not incomplete boxes marked safe. Infinite constant tail represented by its stationary AABB without subdivision.

Spatial envelope overlap: exact inclusive AABB overlap in both axes; disjoint iff every box pair disjoint. Overlap is a conservative conflict of envelopes, not proof of geometric collision. This query is crucial for live execution authorization where delays mean nominal time ordering cannot be trusted. Expose efficient index for complete untimed envelopes. Caller must also include any stopping/recovery envelope as needed; ordinary planned swept boxes alone need not cover it.

## 8. Continuous collision detection (CCD)

### 8.1 Result semantics

```rust
pub enum CellStatus {
    CertifiedClear,
    WitnessedConflict { time: Time, parts: PartPair, witness: ClosestPair },
    Undetermined { reason: UnknownReason },
}
pub enum PairOutcome {
    CertifiedClear { certificate: Option<SeparationCertificate>, stats: QueryStats },
    Conflict { witness: CollisionWitness, onset: OnsetBounds, stats: QueryStats },
    Undetermined { cells: Vec<TimeWindow>, reason: UnknownReason, stats: QueryStats },
}
```

CollisionWitness includes exact sample time, occupancies/parts, poses or reconstructible motion IDs, D2, radius sum and valid static witness. A sample is a witnessed conflict, not necessarily first contact. OnsetBounds lower bound is the end of a verified conflict-free prefix or query overlap start; upper bound is witness time. Closed boundaries where touching is possible MUST NOT be described as established clear. Report exact earliest contact only when actually proved, e.g. stationary conflict at overlap start. No claim that all contacts (especially isolated irrational tangencies) can be witnessed by rational subdivision.

Provide two APIs: classify_pair (any collision witness suffices) and first_conflict_bounds (refine earlier cells before declaring onset interval, subject to budgets). If a conflict is witnessed but duration/earliest bound cannot be refined, still report Conflict with conservative onset bracket, not an exact time. An unknown cell before witness prevents certifying later onset. When no witness and at least one unresolved cell, return Undetermined; when no simultaneous active time, CertifiedClear trivially.

### 8.2 Certified cell test

For simultaneous time cell I with each motion covered by one segment or constant tail, for each part pair:

1. If conservative closed AABBs are disjoint, certify clear.
2. Evaluate exact static cores at common midpoint t0 (tails use finite arbitrary representative, e.g. start; both stationary).
3. Compute D2 and radius sum rho. If D2 <= rho², midpoint is a contact witness.
4. Otherwise, compute deformation bounds deltaA,deltaB from §7. Let delta=deltaA+deltaB. If D2 > (rho+delta)², certify separation for every real t in I, by the distance/Hausdorff bound.
5. Optional all-contact certificate: if rho>=delta and D2 <= (rho-delta)², every time in the cell has modeled contact (distance upper bound). This is sufficient, not necessary. It is also valid when both cores stationary and overlap with zero combined radius.
6. Otherwise cell unresolved; subdivide at exact midpoint, unless singleton or refinement limits reached.

A midpoint static witness MUST be checked even when an all-contact certificate is available; use the witness to prove existence, and use interval certificate only for its stronger purpose. For union footprints certify all pairs; any witnessed conflict suffices. If unresolved and no conflict, recurse or return unknown. On non-singleton cells that were not already cleared by a broad-phase proof, check exact sample contacts in deterministic order start, midpoint, end (deduplicated); then use the midpoint separation inequality if no contact was found. This fixes witness order, including for the reference fixtures. A certified separation proof already covers endpoints. If all stationary, exact static predicate terminates even for indefinite time.

### 8.3 Partition and deterministic search

Intersect query window with simultaneous active domains. Split at every segment boundary of either motion. Segment pair traversal ascending by start time, end, segment index. Adjacent closed cells overlap at shared endpoint; this is intentional. Maintain a deterministic stack/queue (left before right, part pair canonical). For any-conflict, return first witness discovered in this traversal; do not present discovery order as chronological earliest. For onset, process earlier subcells first and refine unresolved cells up to explicit depth, minimum time width or work budget. Start of unresolved prefix remains lower bound. If a conflict at a shared boundary is witnessed, it is valid.

Limits: maximum subdivision depth, minimum rational cell width (nonnegative, 0 permitted), budget counters. Degenerate cells use static tests. For two stationary infinite tails, classify once at overlap start; any conflict is true at that start. Never bisect Forever; split at all finite motion endpoints, handle constant tails analytically. If one finite trajectory ends, intersection ends there.

### 8.4 Certificates

At minimum expose an opt-in machine-readable separation certificate with model/query identity, closed cell partition, part-pair proof type (AABB separation, squared-distance + displacement inequality, stationary exact separation, no simultaneous active domain), and exact constituent values. Independent checker MUST:
- reconstruct active overlap, part IDs, time-cell coverage without gaps;
- recompute poses, restricted hulls, distances and bounds from original validated inputs rather than trust cached numbers;
- verify strict inequalities and full partition;
- reject wrong shape/motion/configuration versions, missing cells/pairs, numeric failure or forged witnesses.

A query may omit certificate construction for performance, but correctness proof still required by algorithm. Checker uses separate straightforward traversal of provided cells and reference arithmetic. Certificate size is bounded; if caller asks for a full certificate and size limit exceeded, return explicit error or clear result explicitly marked certificate unavailable (never call truncated data a full certificate).

## 9. Spatiotemporal broad phase and scene queries

A Scene is an immutable validated collection of occupancies with unique caller-supplied u64 IDs in a common frame. No ownership or priority semantics. A SceneVersion is a caller-supplied identity for the immutable model, not an authorization token.

Build a reusable index of conservative timed boxes (per segment/part or coarser complete enclosure) keyed by stable occupancy/part/segment IDs. At minimum implement sorted temporal sweep plus AABB filtering; a deterministic spatial BVH is a later optimization within v0.1 if justified. For a BVH, sort by longest axis (x wins ties), centroid, stable IDs; use median partition and deterministic traversal. Bounds must fully cover tails and all active segments. No false negatives: closed time overlap and inclusive AABB overlap are necessary candidate conditions.

Index construction and querying must share a validated coordinate frame, units and model limits; attach frame/unit metadata at scene and conversion boundaries. An index with unrepresentable or incomplete bounds MUST reject construction or keep affected entries as unconditional candidates. It must not silently omit them. Querying an out-of-date index is invalid; bind to immutable model/configuration identity or retain ownership of exact source model. Candidate ordering is ascending IDs, then segment/part IDs. Duplicate broad-phase hits may be deduped deterministically. Budget exhaustion before all candidates considered yields unknown, not clearance.

Required scene query: classify an occupancy against all others in a supplied window. Optional explicit exclusion IDs are caller policy (e.g. self); record exclusions in result/certificate. Any witnessed pair conflict is sufficient for Conflict; otherwise all relevant pairs must be certified clear. Query order independent of insert order. Provide a brute all-pair oracle for index differential testing.

Scene builder rejects duplicate IDs and invalid models; changes create a new scene or explicit validated index update with fresh version. No ledger semantics. Cache reuse must never mix geometry, uncertainty configuration, numeric limits or interpolation versions.

## 10. Certified departure-time windows

### 10.1 Problem statement

Given finite local candidate motion M on [0,L], a scene of fixed absolute occupancies S, and integer start candidates d in a finite half-open integer range [lo,hi), determine which departures are safe over the complete traversal [d,d+L]. Candidate starts are integer ticks; candidate collision time remains continuous. hi>lo for nonempty input; hi<=u64::MAX; d+L must be representable in absolute time for every requested d. Invalid bounds reject rather than silently dropping a departure. No terminal hold is appended automatically. Waiting and post-arrival occupancy require separate checks.

```rust
pub struct DepartureQuery { /* template, scene, start range, exclusions, limits */ }
pub enum DepartureClass {
    CertifiedClear,
    CertifiedConflict,
    Indeterminate,
}
pub struct DepartureSpan { pub starts: TickRange, pub class: DepartureClass }
pub struct DepartureResult { pub spans: Vec<DepartureSpan>, pub stats: QueryStats,
                             pub completion: Completion }
```

Return a sorted, disjoint, gap-free partition of the specified integer departure range, merging adjacent equal classifications. CertifiedClear means **every integer start in span** has certified clearance against all relevant occupancies at every real instant of traversal. CertifiedConflict means every integer start in span has modeled contact (possibly at different instants), proved by singleton witness, uniform certificate, or another valid proof. Indeterminate includes unresolved candidates, numeric limits and work exhaustion. A witnessed conflict at one departure MUST NOT label all neighbours CertifiedConflict.

Expose convenience functions:
- certified starts = union of clear spans;
- blocked-for-authorization starts = union of conflict and indeterminate spans (conservative forbidden-departure cover);
- earliest certified departure = minimum integer of first clear span, not necessarily mathematically earliest feasible departure if earlier candidates are unknown.
- completion records whether all starts classified, budgets exhausted, refinement limit or numeric limit; conflict/unknown distinctions are preserved.
- empty query yields empty complete partition, no work.

### 10.2 Reference single-departure algorithm

Shift candidate motion by d and run §8/9 pair queries against every temporally relevant fixed occupancy. This is the reference oracle on small integer ranges only. The production interval algorithm MUST avoid a loop over every tick when ranges can be eliminated wholesale. Never derive neighboring safe starts by extrapolating one CCD result.

### 10.3 Certified universal-clearance slabs

For a candidate span D=[lo,hi) enclose integer starts in real closed range [lo,hi-1]. For each candidate segment on local interval U and each fixed segment on absolute interval V, feasible time pairs (u,v) satisfy:

```text
u in U, v in V, v-u in [lo,hi-1]
```

All simultaneous poses for departures in D occur in this domain. This is a conservative continuous enclosure even for integer-only departures.

Algorithm for a pair of finite segment cells:
1. If [V.lo-U.hi, V.hi-U.lo] disjoint from [lo,hi-1], discard cell. Differences may be negative; use exact signed arithmetic.
2. Restrict V to intersection with [lo+U.lo, hi-1+U.hi]; restrict U to intersection with [V.lo-(hi-1), V.hi-lo], using exact bounds (one or repeated tightening is safe). Empty intersection discards cell. For fixed stationary tails clip to finite [lo,hi-1+L]; no infinite subdivision.
3. Compute conservative swept AABB per part over U and V. If disjoint, certify all time pairs clear.
4. Evaluate independent midpoint poses of U and V (not necessarily simultaneous), calculate D2 of cores and independent displacement bounds deltaA(U), deltaB(V). If D2 > (rho+deltaA+deltaB)², certify separation for every pair in the product cell. The midpoint need not satisfy timing constraint for this universal separation proof. It MUST NOT be used as a contact witness unless v-u corresponds to an actual allowed start and the times are valid.
5. If not clear, bisect the longer time dimension (local U wins equality) at exact midpoint, within configured depth/minimum width. Recurse left first; every potentially simultaneous pair must be covered by certified subcells. If any subcell unresolved, this proof does not establish universal clearance of the span.

Apply to all relevant scene segment/part pairs. If all covered, mark whole D CertifiedClear. For exact d, use §10.2 instead of requiring a rectangular time-pair proof. If broad phase eliminates all scene entries, mark entire D clear.

The universal proof must consider correspondence v=d+u; sweeping the two bodies over independent time intervals without the temporal feasibility filter is sound but may be unnecessarily conservative. Shared spatial crossings at different times can thus be resolved without exact algebraic roots.

### 10.4 Certified universal conflict (required baseline)

For a fixed rational local time u* in template active domain, every departure in D encounters fixed occupancy at v in [lo+u*,hi-1+u*]. If that interval is entirely inside a fixed motion segment or stationary tail, evaluate candidate pose at u*, fixed midpoint at v*, and apply the all-contact bound D2 <= (rho-deltaB)² with rho>=deltaB. A valid certificate establishes collision for all starts in D, at their corresponding v. Try deterministic samples of template segment starts, midpoints, ends against relevant absolute segments; budget each pair. A stationary sample in conflict with an indefinite stationary obstacle may classify a very large range in one operation. Additional universal conflict algorithms MAY be added only with proof and fixtures.

If no universal proof resolves D, bisect D at integer midpoint m=lo+floor((hi-lo)/2); process [lo,m), [m,hi) in that order. Singleton runs reference CCD. Stop at explicit max departure depth, total work or result-span limit; mark remaining uncovered starts Indeterminate. A full valid partition is mandatory even on budget exhaustion; reserve output capacity for unresolved suffixes or merge unresolved adjacent intervals. If limits cannot express the requested result, return the whole range Indeterminate with explicit reason. Never return sparse successful spans as though all other starts were proved conflicting.

### 10.5 Departure proof obligations

For each whole-span clearance result, retain internal proof provenance or offer an opt-in certificate: integer departure bounds, segment/part IDs, and a covering partition of the clipped local-time/absolute-time product domain. A checker reconstructs the feasible relation v-u in [lo,hi-1], verifies coverage of all simultaneous pairs (including endpoints), and recomputes separation bounds. For universal conflict, verify the chosen local sample time, complete coverage of the shifted absolute interval and all-contact inequality. For singleton conflict, verify an actual simultaneous witness. A certificate may contain conservative supersets of the feasible domain, never omit a feasible pair. When using recursive departure subdivision, validate that child integer ranges exactly partition the parent. Unknown spans make no proof claim. Certificate construction/checking uses explicit size and work limits; absence of an exported certificate does not excuse the underlying proof.

### 10.6 Stationary safe windows

A second query computes integer tick cells [k,k+1] over which a supplied stationary footprint at fixed pose is certified clear against an absolute scene. Returned safe tick intervals [lo,hi) mean every included cell is clear continuously, including both boundaries. This is NOT a query at tick instants. Reuse departure query with constant local motion duration 1 and integer start range. For indefinite horizon [N,Forever), enumerate finite prefix up to ceiling of last finite segment endpoint in scene (and tail start times), then prove tail by exact static checks of all active indefinite tails. Use conservative checked rounding; evaluate closed endpoint N+1, validate max tick boundary. If a final finite endpoint is itself in conflict, no safe cell including it; separate the first strictly subsequent integer tick from the tail. Specifically set tail threshold to max(N, floor(max explicit endpoint)+1) if representable. If no finite endpoints exist and all occupancies stationary with known starts, use the same threshold rule on start times. If threshold cannot be represented, report indeterminate tail unless it can be proved by direct stationary/absence reasoning. Tail clearance must be proved; no horizon-based assumption of disappearance. Return certified safe interval set with unknown spans separately identified; Forever stays explicit.

## 11. Deterministic work limits and failure handling

### 11.1 Budgets

All important operations take caller-supplied explicit limits. Implement shared mutable WorkBudget with checked counters, usable across a scene or departure query. Suggested fields:
- candidate entry / segment-pair visits;
- part-pair static predicate calls;
- distance primitive tests (orientation, containment edge, vertex-edge, intersection);
- scalar arithmetic operations (including comparisons and normalization requests);
- temporal cell evaluations;
- departure slab evaluations;
- envelope cells;
- maximum refinement depths and result spans;
- model coordinate/bit limits, max parts/vertices/segments/scene entries and certificate bytes.

Count before each operation; exhausting a counter leaves completed work counters unchanged for rejected operation. Count big-integer operations logically, not CPU instructions; bound integer size separately. Specify exact accounting in docs/numerics.md and golden fixtures. Validation/sorting/allocation bounds documented separately; no hard real-time claim or guarantee of recovering from allocator failure. No wall-clock time drives subdivision. A caller may cancel externally, but discarded incomplete work never becomes proof.

Operations interrupted by numeric/work limits yield Undetermined cells. A previously completed witness remains valid when later onset refinement exhausts work. A completed universal clearance certificate remains valid when optional tighter envelope work exhausts. Never use a global "best guess" tolerance. Minimum subdivision width changes refinement, not collision semantics.

### 11.2 Errors

Typed model errors: InvalidRational, NonPositiveDuration, InvalidPolygon, InvalidRadius, InvalidRotation, DiscontinuousMotion, DuplicateId, MixedFrameOrUnits, InvalidWindow, UnsupportedModel, InputLimit. Typed query errors: InvalidQuery, WrongSceneVersion, InvalidCertificate, NumericLimit (when model/operation cannot be defined), InternalInvariantViolation. Unknown reasons: BudgetExhausted, RefinementLimit, NumericLimit, OutputLimit. Preserve distinction between malformed input, true modeled contact, unknown geometry result and proven separation. No panics from bounded malformed external input.

### 11.3 Determinism

Canonicalize all model ordering and tie-breaking, use exact rational arithmetic, fixed subdivision order and explicit algorithm decision version 1. Identical validated input, configuration, work limits and algorithm version must produce identical logical outputs and counters. No wall clock, random tie-breaking or iteration of unordered maps. Compare native/WASM outputs before claiming portable determinism. A result identity binds exact model and query, not merely a user-selected scene ID; hold immutable source references or use validated canonical model serialization equality for certificates.

## 12. Public API and exchange formats

Core API sketch:

```rust
pub fn static_relation(a: &PlacedFootprint, b: &PlacedFootprint,
                       budget: &mut WorkBudget) -> Result<StaticOutcome, QueryError>;
pub fn classify_pair(a: &Occupancy, b: &Occupancy, window: &TimeWindow,
                     config: &QueryConfig, budget: &mut WorkBudget)
    -> Result<PairOutcome, QueryError>;
pub fn first_conflict_bounds(/* same inputs */) -> Result<PairOutcome, QueryError>;
pub fn certify_departures(query: &DepartureQuery, budget: &mut WorkBudget)
    -> Result<DepartureResult, QueryError>;
pub fn stationary_windows(query: &StationaryQuery, budget: &mut WorkBudget)
    -> Result<StationaryResult, QueryError>;
pub fn verify_certificate(/* original immutable inputs, certificate, limits */)
    -> Result<VerificationOutcome, QueryError>;
```

Public constructors fallible. Private validated scalar/model storage. StaticOutcome adds Undetermined to the exact classification of §6. Scene indexes and query context may share immutable state; output values do not borrow mutable caches. Define iteration ordering and exact provenance for witnesses. API shapes illustrative but capabilities and invariants mandatory.

Optional serde JSON DTO v1: rational scalar is canonical string "numerator/denominator" (including "/1"), unsigned IDs/ticks are decimal strings, finite time rational strings, Forever null in an end field. Reject unknown fields and malformed rationals, duplicate IDs, numeric-limit violations, unrecognized variants. Include schema version, algorithm version, frame and units metadata, model configuration, limits and result. Do not deserialize directly into unchecked domain types. Canonical arrays sorted by IDs; segment order via time, polygon order via §3.2. JSON semantic equality is normative, byte-level canonical serialization not promised.

Minimal pair fixture (defaults shown conceptually; exact DTO shapes published and validated in docs/model.md):

```json
{
  "schema_version": 1,
  "frame": "warehouse",
  "length_unit": "m",
  "time_unit": "tick",
  "window": {"start":"0/1","end":"10/1"},
  "occupancies": [
    {"id":"1","parts":[{"point":["0/1","0/1"],"radius":"1/1"}],
     "uncertainty":{"position":"0/1","angle":"0/1","clearance":"0/1"},
     "motion":{"segments":[{"start":"0/1","end":"10/1",
       "translation":{"linear":[["-5/1","0/1"],["5/1","0/1"]]},
       "rotation":{"constant":["1/1","0/1"]}}],"tail":false}},
    {"id":"2","parts":[{"point":["0/1","0/1"],"radius":"1/1"}],
     "uncertainty":{"position":"0/1","angle":"0/1","clearance":"0/1"},
     "motion":{"stationary":{"start":"0/1","end":null,
       "translation":["0/1","0/1"],"rotation":["1/1","0/1"]}}}
  ]
}
```

Expected: modeled collision witnessed at time 5 (reference endpoint/midpoint order); true earliest contact is 3, but generic CCD need only return a bracket containing 3. No exact onset claim without proof. CLI may require explicit limits as arguments rather than DTO defaults; document them.

CLI commands: validate, pair, departures, stationary-windows, swept-boxes, verify. Each reads JSON, returns versioned structured output; no GUI/server in v0.1. Exit 0 successful certified query/valid model, 2 witnessed conflict (pair) or fully conflicting departure range, 3 indeterminate/partial query, 4 malformed input/I/O, 5 invariant or invalid certificate. Mixed classified spans without unknown return 0; consumers inspect status array. Document exact semantics.

## 13. Integration with reservation and path-planning systems

### 13.1 Separation of responsibility

Clearpath provides geometric centerline paths; Tempo may provide timing laws and vehicle orientation; Footprint validates the resulting modeled rigid motion against static and moving bodies. Conversion of a spatial cubic Bézier into Footprint's time-polynomial translation is valid only if normalized time follows the supplied curve parameterization. Arc-length time law or different orientation interpolation is generally not the same; use a piecewise representation with checked error bounds, not a naive reuse of control points.

Interlock can invoke stationary safe windows and certified departure spans, intersecting them with resource-safe windows. It retains authority, revisioning, priority and multi-agent policies. No direct library dependency either direction. A bridge crate implements the integration and binds all motion/profile/scene identities, time/frame units and exact proof assumptions.

### 13.2 Integer planning compatibility

For departure d and integer edge duration L, movement geometry covers closed [d,d+L]. Stationary wait for ledger interval [a,d) covers closed [a,d]; arrival hold [b,c) covers closed [b,c]. Terminal hold [b,Forever) covers closed [b,Forever). A zero-duration planning phase omitted by the planner does not permit a disappearance at boundaries; the adjacent movement includes the pose. SIPP minimum one-tick wait from Interlock is preserved.

The bridge deliberately rejects contacts even at simultaneous boundary instants, whereas resource load may release/acquire at the same tick. This stricter geometric constraint is additive. Never drop an endpoint to recover throughput. Stationary intervals from §10.6 are conservative safe waiting components. Departure spans certify whole movement; intersect with resource constraints and destination safe dwell.

Disjoint-time reservations can have overlapping untimed spatial envelopes. This is normal at planning time, but live execution cannot assume the planned schedule will be met. For each grant, reserve a complete untimed union of spatial boxes for the entire authorized motion, including supplied stopping/error envelope and source/destination occupancy; check disjointness against all retained live envelopes. Overlapping boxes block even if actual bodies might pass safely on time. Release only with trusted clearance evidence. This yields a conservative live-lock mechanism, not a safety certification or solution to uncertain asynchronous execution. More precise spatial union tests future.

### 13.3 Uncertainty and unsupported motion

A caller that lacks verified orientation or tracking bounds can choose a conservative orientation-invariant enclosing disk or refuse to certify. A caller with unknown delay cannot assert that a body vanished when the motion's nominal interval ends. Footprint exposes model absence only; never translates telemetry loss to clearance.

## 14. Normative conformance vectors

Use exact rationals; all unmentioned rotations identity, uncertainty zero, query active windows closed. Independent cases. For generic adaptive CCD expect CertifiedClear only with sufficient refinement/budget, or valid Conflict with witness when specified. No exact root guarantee. All witnesses and certificates independently verified.

**S01 — circle touch:** two circles radius 1 at (0,0),(2,0): contact, D2=4, rho=2. At (2+1/1000,0): separated. At same centre: overlap. Reverse input order preserves relation.

**S02 — rectangle/circle:** polygon rectangle [0,2]×[0,2], circle center (3,1), radius1: touching, D2=1; center (3,3) radius1: separated, D2=2. A circle centered inside polygon yields D2=0.

**S03 — crossing segments of rectangles:** horizontal rectangle [-2,2]×[-1/2,1/2], vertical rectangle [-1/2,1/2]×[-2,2]: overlap though no vertex contained in other. Exact edge intersections establish distance0.

**S04 — canonicalization:** rectangle vertices supplied in any cyclic rotation and reversed winding canonicalize identically. Bow tie, repeated vertex, concave order, zero area and duplicate part reject. Verify off-center circle radius bound includes offset.

**S05 — compound union:** two circles radius1 centered locally (-3,0),(3,0), other circle radius1 at (0,0): clear (do not replace union by convex hull in exact static test). Move other to (2,0): conflict.

**S06 — uncertainty:** nominal circles radius1 at distance 5/2, eA=1/4, cB=1/4: contact of inflated model. Remove cB: separated. Core vertex (3,4) yields L1 R=7; alpha=1/10 yields inflation 7/10; alpha=4 gives rotational bound14.

**M01 — chart endpoints:** q=0,z=-1 => (c,s)=(0,-1); z=0=> (1,0); z=1=> (0,1). q=1,z=0 equals q=0,z=1. z=1/2=> (3/5,4/5). Verify unit norm, exact continuity across charts and nonconstant angle interpolation. z outside [-1,1] rejected.

**M02 — cubic hull:** controls (0,0),(0,4),(4,4),(4,0). Midpoint (2,3). Restricted subinterval [0,1/2] computed by de Casteljau contains midpoint and all evaluated points; verify exact control hull, not sampling. Motion gap or endpoint translation/orientation mismatch rejected.

**B01 — rotating thin body:** rectangle [-2,2]×[-1/10,1/10] at origin, z from -1 to 1 over [0,2]. Endpoint poses vertical, midpoint horizontal; envelope must contain (2,0) at t=1. An endpoint-only bound fails. Against stationary radius1/10 circle at (2,0) witness t=1.

**C01 — tunnelling:** moving radius1/2 circle from (-5,0) to (5,0) over [0,10], stationary radius1/2 at origin. Endpoints clear, midpoint conflict; true contact onset4. Return witness5 and bracket containing4 (or earlier valid witness). For window [0,3] clear.

**C02 — asynchronous crossing:** circle A radius1/10 moves horizontally (-2,0)→(2,0) over [0,4]; B radius1/10 moves vertically (0,-2)→(0,2) over [2,6]. Shared swept space, simultaneous overlap domain [2,4]; closest nominal simultaneous centre distance sqrt(2), thus certified clear with adequate refinement. Check against independent linear-circle oracle.

**C03 — touching at time boundary:** stationary circle radius1 at origin active [0,2], other same circle active [2,4], conflict singleton t=2. Shift second start to 2+1/1000: no simultaneous domain, clear.

**C04 — infinite tail:** A static circle radius1 at origin [5,F], B same at (3,0) [0,F]: clear throughout overlap; move B to (2,0): conflict at5. A finite moving trajectory against B's stationary tail clips to finite end; no unbounded subdivision.

**C05 — unknown not clear:** C01 with zero work budget: unknown unless input-only proof of no simultaneous activity applies (not here). Construct near-contact nonwitnessed cells with max depth0; they MUST be unknown unless sound separation. For circle A radius1 at origin, B radius1 translating (-1,2)→(2,2) over [0,1], isolated contact at 1/3; dyadic subdivision may never sample it. Never return clear over full interval, irrespective of budgets. Exact analytic optional backend may prove conflict.

**C06 — first conflict bounds:** C01 plus earlier unresolved cells forced by tight limits. A witnessed time5 does not make earlier unresolved cell clear; onset lower <=4<=upper. Certificate cannot omit earlier active cells.

**C07 — certificate tamper:** valid clear query, remove one part pair/cell, alter identity, change a strict inequality to equality, or use stale trajectory. Independent checker rejects; irrelevant order permutations canonicalize. Test failed numeric recomputation.

**D01 — shifted corridor:** candidate circle radius1/2 travels (-2,0)→(2,0) over local [0,4]. Fixed circle radius1/2 at origin active [3,5]. Candidate intersects origin circle for local [1,3]. For d integers in [0,8), conflict iff [d+1,d+3] intersects [3,5], so d=0..4 conflict, d=5..7 clear. Reference oracle exact. Universal algorithm with sufficient budget should classify same; at d=0 and4 touching at boundary counts conflict.

**D02 — huge safe range:** same template, fixed circle radius1/2 at (100,100) forever; departures [0,10^12) all certified clear in a single span, work insensitive to numeric span. Fixed at origin forever instead: one conflict span proved by universal contact at u=2. No per-tick scan.

**D03 — partial budget:** D01 with work cut before all branches. Partition still covers [0,8), sorted/merged. Every clear span agrees with reference; every certified conflict agrees; unresolved starts explicitly unknown. Zero departure budget returns entire range unknown.

**D04 — stationary tick cells:** query stationary same circle as fixed at origin active [2,3], requested cells [0,6). Cells k=1,2,3 collide (closed endpoints); certified clear [0,1),[4,6). For scene with indefinite stationary tail starting 2, only [0,1) clear; no Forever safe tail. Move tail far away: all cells clear including Forever when no other constraints.

**D05 — range validity:** near MAX with duration4, d=MAX-4 valid ending MAX; d=MAX-3 invalid. Empty range returns empty; reversed bounds invalid. Negative temporal difference in feasibility filter handled exactly, no underflow.

**I01 — index oracle:** generate scenes with overlapping boxes, disjoint times, boundary-touching boxes, multiple parts and tails. All true part/segment contacts survive broad phase. Permute scene inputs; result and ordering identical. An incomplete bound becomes conservative candidate or typed construction failure.

**I02 — live envelope:** two trajectories visit same shared point at disjoint times (C02). Time-dependent query may be clear, but untimed swept boxes overlap. Envelope lock test blocks concurrent grants conservatively. Do not claim spatial envelope overlap is witnessed geometric collision.

## 15. Independent verification strategy

- Unit tests for exact scalars, signed comparisons, overflow/bit limits, shape canonicalization, chart identities, segment continuity and time boundaries.
- Static oracle: independent convex polygon separating-axis/contact tests for zero dilation plus independent exact segment-distance reference; analytical circle-circle checks. Do not reuse optimized distance code as its own oracle.
- Continuous linear-circle oracle: relative center position p+v*t, squared distance quadratic; minimize exactly via clamped rational argmin on closed overlap (endpoints and vertex). Compare exact clear/collision to CCD results; any certified clear must agree, any witness independently valid. If reference says collision and CCD returns unknown, record unknown rate, not correctness failure. If CCD says conflict and reference says clear, fail. For onset brackets use independent rational inequality at bounds or exact algebraic root enclosure.
- Random convex hulls as input generators (validate strictness); random chart segments, cubic controls, uncertainty margins, disjoint/time-contact fixtures. Sampled poses are useful lower-bound witnesses for envelope coverage tests but not evidence of universal correctness.
- Envelope oracle: independently restrict control hull and recompute midpoint pose/deviation proof; verify constructed union coverage structurally; randomized sampled poses included as additional bug detection.
- Departure oracle: exhaustive integer starts on small ranges with independent continuous linear-circle solver and reference static tails; compare partition soundness, report unknown rates. At least 10,000 seeded small cases in extended CI; shrink/store regressions. Use geometric cases with departure constraints spanning very large integer ranges.
- Fuzz bounded external DTOs, numeric limits, polygon/trajectory constructors, CCD/certificates and departure query. No panic or silently relaxed constraint.
- Test exact budget boundaries and output completeness, input order permutations, native repeated output and WASM fixture replay. Ensure every Unknown remains blocked in bridge example.
- Required CI: fmt, clippy workspace all targets/all features -D warnings, tests debug/release, MSRV, no-default-features, serde without std where supported, doc build and WASM compile/tests where available. Disclose unsupported target rather than asserting portability.

## 16. Performance and benchmark programme

Measure model construction, exact static tests, swept bounds, CCD and onset separately, index build/query, departure windows, stationary windows and certificate verification. Release builds; report hardware, compiler/features, allocator, model limits, seed, numeric bit lengths, budgets, repetitions, p50/p95/p99/max latency, throughput, counts, peak allocation where measurable, witness/proof/unknown fractions and envelope tightness. A fast unknown is not a successful collision-clearance query.

Workloads:
1. Static circle, rectangle and convex polygons with 4/8/16/32 vertices, multi-part payloads, separated, near-touch, intersecting.
2. Translation-only linear and cubic paths, chart rotations, thin bodies and off-axis loads. Vary time duration and minimum separation, include exact tangency and high uncertainty.
3. Scene 10/100/1,000/10,000 occupancies with temporal and spatial sparsity, dense intersection and tails; compare brute pair scan versus index candidate reduction.
4. Departure start range from 10 to 10^12 ticks with few active intervals, static conflict, asynchronous crossings, near-contact and fragmented scenes. Count slabs and unknown starts; verify no work proportional to range size in eliminable cases.
5. Mixed warehouse tracks with repeated query template, changing scene versions, reuse immutable index. Evaluate cost of conservative geometry vs coarser untimed lock overlap (not apples-to-apples collision accuracy).
6. Adversarial near contact, large rational bits, tiny intervals, large offset coordinates, degenerate invalid inputs; graceful unknown/error instead of false clear.

Initial proposed target (not release gate until measured): p99 below 1 ms for typical two-body linear/constant-orientation CCD with small polygons, well-separated or clear witnessed collision, on a documented workstation; 1,000-body broad-phase index query rejecting at least 95% of unrelated candidates in a specified sparse layout. Report actual unknown and proof rates. Exact rational reference may be slower; correctness must take precedence. Optimize arithmetic, static distance tests and hierarchy only with differential verification.

## 17. Future extensions (not v0.1 requirements)

- Certified analytic linear-circle entry/exit roots, polygon continuous SAT for restricted motion and stronger tangent handling.
- More efficient exact or outward-rounded interval arithmetic with proven fallback; generalized rotation/time interpolation with rigorous error enclosure; support Tempo-specific time laws.
- Tighter convex swept enclosures, disjointness of nonconvex swept unions and geometry-accurate live lock tests.
- Spatial/temporal BVH updates, persistent snapshots and cached departure certificates with verified invalidation.
- Arbitrary departure-time (continuous, not integer) certified interval sets and conflict-time ranges for continuous conflict-based search; distinguish algebraic roots and conservative bounds.
- Time-varying uncertainty, dynamic footprints/articulated bodies, 3D geometry, nonrigid objects. Each requires explicit mathematical semantics and new tests.
- Pluggable accelerated backend (e.g. an existing collision library) only as candidate/witness generator unless it supplies rigorously conservative separation proof. Evaluate actual dependency API/licenses before adoption.

## 18. Staged implementation and acceptance gates

### Stage 0 — scaffold

Set up Cargo workspace, README, CI, licensing, MSRV, no_std, decisions log, fixtures and validated numeric types. Evaluate exact arithmetic dependency with documented limits. Define deterministic accounting and canonical DTOs. No dependency on other ecosystem libraries.

### Stage 1 — shapes and exact static geometry

Implement exact scalar model, validated convex parts/unions, pose transforms, static distance/contact and witnesses. Implement S01–S06, independent static oracles, randomized tests.

**Exit:** exact classification on reference cases, no hidden tolerance, malformed models rejected, no_std build.

### Stage 2 — continuous motion and swept bounds

Implement chart rotation, linear/cubic translation, motion continuity, uncertainty, time tails, conservative bounds and envelopes. M01–M02, B01, independent bound verification. Publish representation rationale and adapters' obligations.

**Exit:** continuous coverage argument reflected in tests; no endpoint-only envelopes; incomplete bounds cannot be used for clearance.

### Stage 3 — certified CCD

Implement cell proof, deterministic depth/budget, witness, onset bracket, certificate and independent checker, C01–C07 and linear-circle oracle. Add CLI pair and swept-boxes.

**Exit:** no false clear or false witnessed conflicts against oracle; isolated tangency cannot become clear; unknown and numeric limits explicit.

### Stage 4 — indexed scenes

Implement validated immutable scene/index, pair and scene queries, deterministic broad phase, complete fallback, I01–I02. Benchmark brute vs index.

**Exit:** broad phase no false negatives, stable result order, version/config mismatch fails closed.

### Stage 5 — departure and stationary windows

Implement integer range slabs, universal separation and conflict, singleton fallback, complete partition, stationary cells and Forever tail handling. D01–D05, exhaustive small oracle and sparse trillion-tick tests. CLI departures and stationary-windows.

**Exit:** every classified span sound; unknown never silently omitted; large eliminable ranges sublinear in numeric width.

### Stage 6 — hardening and publication

Complete extended CI, fuzzing, benchmarks, no_std/WASM testing, API docs, integration cookbook with resource scheduler and conservative live locks (standalone examples, no actual robot control). Verify publishable package.

**Release checklist:**
- [ ] All mandatory stages and normative vectors present as executable tests (or explicitly documented procedures).
- [ ] Exact predicates and reference oracles independently implemented.
- [ ] Certified clearance requires complete continuous-domain coverage.
- [ ] Contact includes touching, closed boundaries and uncertainty inflation.
- [ ] Unknown/budget/unsupported motion never treated as clear.
- [ ] Stable logical replay under input permutations; platform scope disclosed.
- [ ] Complete departure partitions, sparse-time performance, explicit Forever semantics.
- [ ] Licenses/MSRV/no_std/CI verified; no first-party unsafe code.
- [ ] Benchmarks include unknown/contact/clear rates, actual values vs targets.
- [ ] README explains model limitations, reliability boundary, no physical safety claims.
- [ ] No mandatory placeholder modules; every public proof/result type documented.

## 19. Handoff instructions for Codex

Read entire SPEC before changing code. Inspect repository and preserve existing legitimate changes. Follow §18 in order; record stage plans, decisions, test results and benchmarks. Use small coherent commits where supported. Implement reference oracles and golden vectors before tuning. If ambiguity affects a clearance invariant, do not silently choose an easier interpretation; record alternatives and request review. Conservative refinements preserving invariants may be documented and tested. If exact arithmetic dependency/toolchain constraints require adjustments, record evidence and retain fail-closed semantics. Do not claim release readiness based on screenshot, sample animation or successful approximate detector.

Final report: implementation status per stage, API and model docs, CI commands/results, benchmark environment and measured values, reproducible fixtures, known limitations, intentional deviations and unresolved risks.

## Appendix A — deliberate choices

| Choice | Benefit | Cost |
|---|---|---|
| Exact rational predicates | No hidden numerical tolerance | Higher arithmetic cost and resource limits |
| Rational rotation chart | Rigorous bounds without transcendental rounding | Not constant angular velocity; adapters required |
| Convex cores + disk dilation + union | Exact static distances and conservative errors | Articulation/shape changes out of scope |
| Closed continuous time | Contact at shared boundaries detected | More conservative than half-open resources |
| Certified / conflict / unknown | Explicit proof status | May reject physically feasible plans |
| Integer departures, continuous collision time | Compatible with deterministic scheduler | Continuous departure optimization deferred |
| Untimed spatial envelope for live locks | No reliance on punctual execution | Potentially less concurrency |

This is a proposed engineering contract, not implementation evidence. All performance claims must be measured and every proof obligation tested in the implemented model.

