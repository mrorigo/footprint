# Motion and envelope model

## Stage 2 representation

`Translation` is either a linear pair of exact points or a cubic Bézier control
polygon. Cubic evaluation uses exact de Casteljau interpolation. A `Rotation`
is a validated rational unit rotation held constant, or a quarter-turn chart
with `quadrant` in `0..=3` and linearly interpolated `z` endpoints in `[-1, 1]`.
The chart uses `C=(1-z²)/(1+z²)`, `S=2z/(1+z²)` and the selected exact quarter
turn. Chart endpoints at `z=±1` are exact quarter turns; adjacent chart
segments must still produce exactly equal `(cos, sin)` values at a shared time.

A `Segment` has a positive closed time domain. A `Motion` is an ordered,
contiguous sequence of segments with exact translation and orientation
continuity, optionally followed by a stationary tail. `Occupancy` binds one
immutable footprint and uncertainty profile to that motion. Motion is a
specified interpolation law; it does not claim that a caller's controller
follows that law.

## Swept boxes

For each queried segment interval, `swept_boxes` evaluates the exact midpoint
pose. It restricts the linear or cubic translation controls to the interval and
uses the coordinatewise maximum deviations from the midpoint translation; the
sum of those deviations bounds Euclidean displacement. For chart rotation it
uses `min(2 R_K, 2 R_K Dz)`. The midpoint transformed core AABB is expanded by
that deformation bound plus the part's effective radius. Every generated box
therefore encloses the modeled part for every real time in its closed interval.

Subdivision is deterministic and left-first. The result status distinguishes a
requested tightness target met (`Complete`) from a valid coarse enclosure
retained after refinement limits (`Coarse`) and a failure to construct any
valid enclosure (`Indeterminate`). A coarse envelope remains conservative and
may prove clearance when every relevant closed AABB pair is disjoint; overlap
does not prove collision. An indeterminate result has no usable envelope. A
stationary tail is represented by its stationary spatial box over the tail
portion of the finite query window.

## Adapter obligations

An integration that supplies motion must preserve the declared time
parameterization. For each translation interval it must provide the exact
linear or cubic law it intends Footprint to certify. A source orientation law
must be represented by the rational chart or constant rotation; if an adapter
approximates another interpolation, it must enlarge the supplied spatial
uncertainty by a proven orientation error envelope. Sampling alone is not such
an envelope. Timing uncertainty also needs a separate same-time displacement
bound or explicit time range; angular and positional margins do not imply it.

The chart parameter is not linear angle. Its angular derivative magnitude with
respect to `z` is `2/(1+z²)`, at most `2`; callers must not treat a chart's `z`
rate as angular speed. Larger turns are represented by contiguous segments.

## Stage 2 test evidence

`crates/footprint/tests/stage2_motion_bounds.rs` covers exact chart endpoints
(M01), exact cubic midpoint and sample-based enclosure diagnostics (M02), and a
rotating thin body whose envelope contains its endpoint at `(2, 0)` and whose
endpoint pose contacts a stationary circle (B01). Sampling in M02 is a bug
detector only; the enclosure proof is the restricted-control and deformation
bound described above.
