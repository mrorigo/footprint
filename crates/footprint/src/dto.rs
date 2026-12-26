//! Canonical version 1 JSON DTOs and validating conversion into domain types.
//!
//! Rational scalars are canonical strings `"numerator/denominator"` including
//! `"/1"`; unsigned IDs and ticks are decimal strings; `Forever` is represented
//! by JSON `null` in an end field. Unknown fields and malformed rationals are
//! rejected. DTOs are never deserialized directly into unchecked domain types:
//! [`ValidateRequestDto::validate`] builds a [`QueryConfig`] and [`WorkBudget`]
//! and converts every scalar through checked constructors.

use crate::bounds::EnvelopeOptions;
use crate::ccd::{SeparationCell, SeparationCertificate, SeparationProof};
use crate::departure::{DepartureQuery, StationaryQuery, TickRange};
use crate::diagnostics::{
    ALGORITHM_VERSION, BudgetCounters, BudgetLimits, ModelError, ModelLimits, QueryConfig,
    QueryStats, WorkBudget,
};
use crate::motion::{Motion, Occupancy, Rotation, Segment, Translation};
use crate::pose::{Pose, Uncertainty, UnitRotation};
use crate::scalar::{NumericLimits, Rational, Tick, Time, TimeEnd, TimeWindow};
use crate::shape::{ConvexCore, ConvexPolygon, Footprint, Part, Point2};
use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::fmt;
use num_bigint::BigInt;
use num_integer::Integer;
use num_traits::One;
use serde::de::{self, Deserializer};
use serde::ser::Serializer;
use serde::{Deserialize, Serialize};

/// Schema version of the version 1 exchange format.
pub const SCHEMA_VERSION: u32 = 1;

/// Maximum decimal digit length accepted in a DTO integer token before
/// applying configured numeric limits.
const DTO_TOKEN_DIGIT_CAP: usize = 512;

/// Canonical rational string `"n/d"` (reduced, `d > 0`, zero = `"0/1"`).
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct RationalDto(String);

impl RationalDto {
    /// Encode a validated rational in canonical reduced form.
    ///
    /// # Returns
    /// A DTO containing the reduced numerator and positive denominator.
    #[must_use]
    pub fn from_rational(value: &Rational) -> Self {
        Self(value.to_canonical_string())
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }

    pub fn parse(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Rational, ModelError> {
        Ok(Rational::parse_canonical(&self.0, limits, budget)?)
    }
}

impl fmt::Display for RationalDto {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl Serialize for RationalDto {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.0)
    }
}

impl<'de> Deserialize<'de> for RationalDto {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        let (numer, denom) = text.split_once('/').ok_or_else(|| {
            de::Error::custom("rational must be canonical \"numerator/denominator\"")
        })?;
        if denom.contains('/')
            || !is_decimal_token(numer, true)
            || !is_decimal_token(denom, false)
            || (numer == "0" && denom != "1")
        {
            return Err(de::Error::custom("malformed canonical rational"));
        }
        if numer.len() > DTO_TOKEN_DIGIT_CAP || denom.len() > DTO_TOKEN_DIGIT_CAP {
            return Err(de::Error::custom("rational token exceeds DTO digit cap"));
        }
        let n: BigInt = numer
            .parse()
            .map_err(|_| de::Error::custom("bad numerator"))?;
        let d: BigInt = denom
            .parse()
            .map_err(|_| de::Error::custom("bad denominator"))?;
        if n.gcd(&d) != BigInt::one() {
            return Err(de::Error::custom("rational is not reduced"));
        }
        Ok(Self(text))
    }
}

/// Unsigned caller-supplied ID encoded as a canonical decimal string.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct UnsignedIdDto(String);

impl UnsignedIdDto {
    pub fn value(&self) -> u64 {
        // Validated during deserialization.
        self.0.parse::<u64>().expect("validated DTO id")
    }

    pub fn from_u64(value: u64) -> Self {
        Self(value.to_string())
    }
}

impl Serialize for UnsignedIdDto {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.0)
    }
}

impl<'de> Deserialize<'de> for UnsignedIdDto {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        if !is_decimal_token(&text, false) || text.parse::<u64>().is_err() {
            return Err(de::Error::custom(
                "ID must be a canonical decimal u64 string",
            ));
        }
        Ok(Self(text))
    }
}

/// Integer tick encoded as a canonical decimal string.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct TickDto(String);

impl TickDto {
    pub fn value(&self) -> Tick {
        Tick(self.0.parse::<u64>().expect("validated DTO tick"))
    }

    pub fn from_u64(value: u64) -> Self {
        Self(value.to_string())
    }
}

impl Serialize for TickDto {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.0)
    }
}

impl<'de> Deserialize<'de> for TickDto {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        if !is_decimal_token(&text, false) || text.parse::<u64>().is_err() {
            return Err(de::Error::custom(
                "tick must be a canonical decimal u64 string",
            ));
        }
        Ok(Self(text))
    }
}

/// Finite rational time end, or `null` for `Forever`.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub enum TimeEndDto {
    Finite(RationalDto),
    Forever,
}

impl Serialize for TimeEndDto {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self {
            Self::Finite(r) => r.serialize(serializer),
            Self::Forever => serializer.serialize_none(),
        }
    }
}

impl<'de> Deserialize<'de> for TimeEndDto {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        match Option::<RationalDto>::deserialize(deserializer)? {
            Some(r) => Ok(Self::Finite(r)),
            None => Ok(Self::Forever),
        }
    }
}

impl TimeEndDto {
    pub fn parse(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<TimeEnd, ModelError> {
        match self {
            Self::Finite(r) => Ok(TimeEnd::Finite(Time::new(
                r.parse(limits, budget)?,
                limits,
                budget,
            )?)),
            Self::Forever => Ok(TimeEnd::Forever),
        }
    }
}

fn is_decimal_token(text: &str, allow_negative: bool) -> bool {
    let digits = if allow_negative {
        text.strip_prefix('-').unwrap_or(text)
    } else {
        if text.starts_with('-') {
            return false;
        }
        text
    };
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return false;
    }
    digits.len() == 1 || !digits.starts_with('0')
}

/// Closed finite time window DTO.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct TimeWindowDto {
    pub start: RationalDto,
    pub end: RationalDto,
}

impl TimeWindowDto {
    pub fn parse(
        &self,
        limits: &NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<TimeWindow, ModelError> {
        let start = Time::new(self.start.parse(limits, budget)?, limits, budget)?;
        let end = Time::new(self.end.parse(limits, budget)?, limits, budget)?;
        TimeWindow::new(start, end, limits, budget)
    }
}

/// Explicit numeric limits DTO.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct NumericLimitsDto {
    pub input_bits: u64,
    pub canonical_bits: u64,
    pub scratch_bits: u64,
    pub max_absolute_tick: u64,
}

impl NumericLimitsDto {
    pub fn parse(&self) -> Result<NumericLimits, ModelError> {
        let limits = NumericLimits::new(self.input_bits, self.canonical_bits, self.scratch_bits)?;
        Ok(limits.with_max_absolute_tick(self.max_absolute_tick))
    }
}

/// Explicit deterministic work budget limits DTO.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BudgetLimitsDto {
    pub candidate_entries: u64,
    pub index_box_visits: u64,
    pub segment_pair_visits: u64,
    pub part_pair_static_calls: u64,
    pub distance_primitive_tests: u64,
    pub scalar_ops: u64,
    pub scalar_comparisons: u64,
    pub scalar_normalizations: u64,
    pub temporal_cell_evaluations: u64,
    pub departure_slab_evaluations: u64,
    pub envelope_cells: u64,
    pub certificate_bytes: u64,
    pub max_refinement_depth: u32,
    pub max_result_spans: u64,
}

impl BudgetLimitsDto {
    pub fn parse(&self) -> BudgetLimits {
        BudgetLimits {
            candidate_entries: self.candidate_entries,
            index_box_visits: self.index_box_visits,
            segment_pair_visits: self.segment_pair_visits,
            part_pair_static_calls: self.part_pair_static_calls,
            distance_primitive_tests: self.distance_primitive_tests,
            scalar_ops: self.scalar_ops,
            scalar_comparisons: self.scalar_comparisons,
            scalar_normalizations: self.scalar_normalizations,
            temporal_cell_evaluations: self.temporal_cell_evaluations,
            departure_slab_evaluations: self.departure_slab_evaluations,
            envelope_cells: self.envelope_cells,
            certificate_bytes: self.certificate_bytes,
            max_refinement_depth: self.max_refinement_depth,
            max_result_spans: self.max_result_spans,
        }
    }
}

/// Structural model limits DTO.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ModelLimitsDto {
    pub max_parts: usize,
    pub max_vertices_per_polygon: usize,
    pub max_segments: usize,
    pub max_scene_entries: usize,
    pub max_certificate_bytes: usize,
}

impl ModelLimitsDto {
    pub fn parse(&self) -> Result<ModelLimits, ModelError> {
        if self.max_parts == 0
            || self.max_vertices_per_polygon < 3
            || self.max_segments == 0
            || self.max_scene_entries == 0
        {
            return Err(ModelError::InputLimit);
        }
        Ok(ModelLimits {
            max_parts: self.max_parts,
            max_vertices_per_polygon: self.max_vertices_per_polygon,
            max_segments: self.max_segments,
            max_scene_entries: self.max_scene_entries,
            max_certificate_bytes: self.max_certificate_bytes,
        })
    }
}

/// Complete explicit limits DTO.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LimitsDto {
    pub numeric: NumericLimitsDto,
    pub budget: BudgetLimitsDto,
    pub model: ModelLimitsDto,
}

/// Version 1 `validate` request: model identity, explicit limits, closed
/// window, and canonical rational probe values.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ValidateRequestDto {
    pub schema_version: u32,
    pub algorithm_version: u32,
    pub frame: String,
    pub length_unit: String,
    pub time_unit: String,
    pub limits: LimitsDto,
    pub window: TimeWindowDto,
    pub rational_samples: Vec<RationalDto>,
}

/// A point encoded as the exact rational pair `[x, y]`.
pub type PointDto = [RationalDto; 2];

/// One validated convex part in a pair-query request.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PartDto {
    /// Point core for a circle; mutually exclusive with `polygon`.
    #[serde(default)]
    pub point: Option<PointDto>,
    /// Strictly convex polygon core; mutually exclusive with `point`.
    #[serde(default)]
    pub polygon: Option<Vec<PointDto>>,
    /// Nonnegative exact dilation radius.
    pub radius: RationalDto,
}

/// Per-occupancy conservative pose and clearance margins.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct UncertaintyDto {
    /// Euclidean positional error radius.
    pub position: RationalDto,
    /// Absolute angular error bound in radians.
    pub angle: RationalDto,
    /// Clearance contribution, applied once.
    pub clearance: RationalDto,
}

/// Linear or cubic Bézier translation controls for one segment.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct TranslationDto {
    /// Two endpoint controls for linear translation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linear: Option<[PointDto; 2]>,
    /// Four control points for cubic Bézier translation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cubic: Option<[PointDto; 4]>,
}

/// Constant exact rotation or rational quarter-turn chart.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RotationDto {
    /// Exact unit rotation `[cosine, sine]`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub constant: Option<[RationalDto; 2]>,
    /// Quarter-turn chart with a linear rational `z` range.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chart: Option<RotationChartDto>,
}

/// Quarter-turn chart parameters.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RotationChartDto {
    /// Quarter-turn quadrant in `0..=3`.
    pub quadrant: u8,
    /// Initial and final chart parameters, each in `[-1, 1]`.
    pub z: [RationalDto; 2],
}

/// One closed, positive-duration motion segment.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SegmentDto {
    /// Exact finite start time.
    pub start: RationalDto,
    /// Exact finite end time, greater than start.
    pub end: RationalDto,
    /// Translation interpolation law.
    pub translation: TranslationDto,
    /// Rotation interpolation law.
    pub rotation: RotationDto,
}

/// Explicit stationary motion representation.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StationaryMotionDto {
    /// Exact start time.
    pub start: RationalDto,
    /// Finite end time or `null` for a stationary tail.
    pub end: TimeEndDto,
    /// Fixed translation.
    pub translation: PointDto,
    /// Fixed exact unit rotation `[cosine, sine]`.
    pub rotation: [RationalDto; 2],
}

/// Piecewise or explicitly stationary occupancy motion.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MotionDto {
    /// Finite sequence of interpolation segments, mutually exclusive with `stationary`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub segments: Option<Vec<SegmentDto>>,
    /// Whether a segmented motion has a stationary tail.
    #[serde(default)]
    pub tail: bool,
    /// One stationary pose on a finite or infinite active domain.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stationary: Option<StationaryMotionDto>,
}

/// Complete immutable occupancy in a pair request.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct OccupancyDto {
    /// Stable unsigned occupancy ID encoded as a decimal string.
    pub id: UnsignedIdDto,
    /// Nonempty union of convex parts.
    pub parts: Vec<PartDto>,
    /// Conservative error and clearance margins.
    pub uncertainty: UncertaintyDto,
    /// Exact piecewise motion law.
    pub motion: MotionDto,
}

/// Version 1 pair query with explicit model, limits and finite query window.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PairRequestDto {
    /// Exchange schema version.
    pub schema_version: u32,
    /// Exact algorithm decision version.
    pub algorithm_version: u32,
    /// Shared Euclidean coordinate frame.
    pub frame: String,
    /// Shared length unit.
    pub length_unit: String,
    /// Shared time unit.
    pub time_unit: String,
    /// Numeric, work and structural limits.
    pub limits: LimitsDto,
    /// Closed finite time query window.
    pub window: TimeWindowDto,
    /// Exactly two occupancies, in caller order.
    pub occupancies: [OccupancyDto; 2],
    /// Whether to include a full separation certificate when clear.
    #[serde(default)]
    pub include_certificate: bool,
}

/// Versioned integer departure query against a fixed occupancy scene.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct DepartureRequestDto {
    /// Exchange schema version.
    pub schema_version: u32,
    /// Exact algorithm decision version.
    pub algorithm_version: u32,
    /// Shared Euclidean coordinate frame.
    pub frame: String,
    /// Shared length unit.
    pub length_unit: String,
    /// Shared time unit.
    pub time_unit: String,
    /// Numeric, work and structural limits.
    pub limits: LimitsDto,
    /// Template motion duration in integer ticks.
    pub duration: TickDto,
    /// Half-open departure start range.
    pub range: [TickDto; 2],
    /// Local candidate motion, whose finite domain must be `[0, duration]`.
    pub template: OccupancyDto,
    /// Absolute scene occupancies, uniquely identified by DTO ID.
    pub scene: Vec<OccupancyDto>,
    /// Conservative swept-box refinement settings.
    pub options: EnvelopeOptionsDto,
}

/// Stationary body over closed unit-width tick cells.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StationaryRequestDto {
    /// Exchange schema version.
    pub schema_version: u32,
    /// Exact algorithm decision version.
    pub algorithm_version: u32,
    /// Shared Euclidean coordinate frame.
    pub frame: String,
    /// Shared length unit.
    pub length_unit: String,
    /// Shared time unit.
    pub time_unit: String,
    /// Numeric, work and structural limits.
    pub limits: LimitsDto,
    /// Half-open tick range; `Forever` requests require an empty `[N, N)` range.
    pub range: [TickDto; 2],
    /// Whether to stop at the finite range or classify an explicit `Forever` tail.
    #[serde(default)]
    pub horizon: StationaryHorizonDto,
    /// Stationary candidate model; its first segment starts at zero.
    pub candidate: OccupancyDto,
    /// Absolute scene occupancies, uniquely identified by DTO ID.
    pub scene: Vec<OccupancyDto>,
    /// Conservative swept-box refinement settings.
    pub options: EnvelopeOptionsDto,
}

/// Stationary query horizon selected by the JSON request.
#[derive(Clone, Copy, Debug, Default, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StationaryHorizonDto {
    /// Classify only the finite half-open range.
    #[default]
    Finite,
    /// Classify from the first range tick through `Forever`.
    Forever,
}

/// Proof kind in a version 1 separation certificate.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SeparationProofDto {
    /// Recomputed conservative swept boxes are disjoint.
    SweptAabbDisjoint,
    /// Strict midpoint squared-distance displacement inequality.
    SquaredDistanceDisplacement,
    /// Both motions are stationary and exact static geometry is separated.
    StationaryExact,
    /// A singleton closed time is statically separated.
    StaticExact,
}

/// One closed time cell and its separation proof kind.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SeparationCellDto {
    /// Exact closed cell start.
    pub start: RationalDto,
    /// Exact closed cell end.
    pub end: RationalDto,
    /// Proof procedure to recompute.
    pub proof: SeparationProofDto,
}

/// Machine-readable certificate bound to the complete validated pair request.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SeparationCertificateDto {
    /// Exchange schema version.
    pub schema_version: u32,
    /// Exact algorithm decision version.
    pub algorithm_version: u32,
    /// Complete canonical source request, binding model, query, config, and limits.
    pub request: PairRequestDto,
    /// Whether active domains have no simultaneous time in the query window.
    pub no_simultaneous_active_time: bool,
    /// Complete ordered closed-cell proof partition when active time exists.
    pub cells: Vec<SeparationCellDto>,
}

/// Version 1 exact swept-box query for one occupancy.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SweptBoxesRequestDto {
    /// Exchange schema version.
    pub schema_version: u32,
    /// Exact algorithm decision version.
    pub algorithm_version: u32,
    /// Shared Euclidean coordinate frame.
    pub frame: String,
    /// Length unit.
    pub length_unit: String,
    /// Time unit.
    pub time_unit: String,
    /// Numeric, work and structural limits.
    pub limits: LimitsDto,
    /// Closed finite time query window.
    pub window: TimeWindowDto,
    /// One occupancy to enclose.
    pub occupancy: OccupancyDto,
    /// Requested maximum deformation and refinement depth.
    pub options: EnvelopeOptionsDto,
}

/// Exact conservative envelope refinement request.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct EnvelopeOptionsDto {
    /// Maximum allowed deformation for a fully refined cell.
    pub max_deviation: RationalDto,
    /// Maximum exact midpoint subdivision depth.
    pub max_depth: u32,
}

/// Validated swept-box request.
pub struct ValidatedSweptBoxesRequest {
    /// Shared frame, units and exact numeric/model limits.
    pub config: QueryConfig,
    /// Closed finite query window.
    pub window: TimeWindow,
    /// Stable occupancy ID.
    pub id: u64,
    /// Validated occupancy model.
    pub occupancy: Occupancy,
    /// Validated envelope refinement options.
    pub options: EnvelopeOptions,
    /// Work budget after model validation charges.
    pub budget: WorkBudget,
}

/// Validated pair request with immutable domain values and fresh work budget.
#[derive(Debug)]
pub struct ValidatedPairRequest {
    /// Shared frame, units and exact numeric/model limits.
    pub config: QueryConfig,
    /// Finite closed query window.
    pub window: TimeWindow,
    /// Canonically ordered validated occupancy IDs.
    pub ids: [u64; 2],
    /// Canonically ordered validated occupancy models.
    pub occupancies: [Occupancy; 2],
    /// Whether the caller requested a separation certificate.
    pub include_certificate: bool,
    /// Work budget after model validation charges.
    pub budget: WorkBudget,
}

/// Snapshot of work counters in versioned structured output.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CountersDto {
    pub candidate_entries: u64,
    pub index_box_visits: u64,
    pub segment_pair_visits: u64,
    pub part_pair_static_calls: u64,
    pub distance_primitive_tests: u64,
    pub scalar_ops: u64,
    pub scalar_comparisons: u64,
    pub scalar_normalizations: u64,
    pub temporal_cell_evaluations: u64,
    pub departure_slab_evaluations: u64,
    pub envelope_cells: u64,
    pub certificate_bytes: u64,
    pub total: u128,
}

impl From<&BudgetCounters> for CountersDto {
    fn from(c: &BudgetCounters) -> Self {
        Self {
            candidate_entries: c.candidate_entries,
            index_box_visits: c.index_box_visits,
            segment_pair_visits: c.segment_pair_visits,
            part_pair_static_calls: c.part_pair_static_calls,
            distance_primitive_tests: c.distance_primitive_tests,
            scalar_ops: c.scalar_ops,
            scalar_comparisons: c.scalar_comparisons,
            scalar_normalizations: c.scalar_normalizations,
            temporal_cell_evaluations: c.temporal_cell_evaluations,
            departure_slab_evaluations: c.departure_slab_evaluations,
            envelope_cells: c.envelope_cells,
            certificate_bytes: c.certificate_bytes,
            total: c.total(),
        }
    }
}

/// Versioned structured output for a validated rational-sample request.
#[derive(Clone, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ValidateOutcomeDto {
    pub schema_version: u32,
    pub algorithm_version: u32,
    pub status: &'static str,
    pub frame: String,
    pub length_unit: String,
    pub time_unit: String,
    pub window_start: String,
    pub window_end: String,
    pub accepted_rational_samples: Vec<String>,
    pub stats: StatsDto,
}

/// Query statistics in versioned structured output.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct StatsDto {
    pub counters: CountersDto,
    pub max_refinement_depth_reached: u32,
}

impl From<QueryStats> for StatsDto {
    fn from(stats: QueryStats) -> Self {
        Self {
            counters: CountersDto::from(&stats.counters),
            max_refinement_depth_reached: stats.max_refinement_depth_reached,
        }
    }
}

impl ValidateRequestDto {
    /// Validate all metadata, limits, window, and canonical scalar probes.
    /// Returns the immutable query configuration, the completed budget, and
    /// versioned structured output.
    pub fn validate(&self) -> Result<(QueryConfig, WorkBudget, ValidateOutcomeDto), ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut config = QueryConfig::new(
            self.frame.clone(),
            self.length_unit.clone(),
            self.time_unit.clone(),
        )?;
        config.numeric = self.limits.numeric.parse()?;
        config.model = self.limits.model.parse()?;
        let mut budget = WorkBudget::new(self.limits.budget.parse());
        let window = self.window.parse(&config.numeric, &mut budget)?;
        let mut accepted = Vec::with_capacity(self.rational_samples.len());
        for sample in &self.rational_samples {
            accepted.push(
                sample
                    .parse(&config.numeric, &mut budget)?
                    .to_canonical_string(),
            );
        }
        let outcome = ValidateOutcomeDto {
            schema_version: SCHEMA_VERSION,
            algorithm_version: ALGORITHM_VERSION,
            status: "valid",
            frame: config.frame.clone(),
            length_unit: config.length_unit.clone(),
            time_unit: config.time_unit.clone(),
            window_start: window.start().to_string(),
            window_end: window.end().to_string(),
            accepted_rational_samples: accepted,
            stats: budget.stats().into(),
        };
        Ok((config, budget, outcome))
    }
}

impl PairRequestDto {
    /// Return the request with its two occupancy entries sorted by numeric ID.
    #[must_use]
    pub fn canonicalized(&self) -> Self {
        let mut canonical = self.clone();
        if canonical.occupancies[0].id.value() > canonical.occupancies[1].id.value() {
            canonical.occupancies.swap(0, 1);
        }
        canonical
    }

    /// Validate the complete pair model and build its exact domain objects.
    ///
    /// Occupancies are sorted by ID before returning so argument order cannot
    /// affect output or counters.
    ///
    /// # Errors
    /// Returns [`ModelError`] for unsupported versions, duplicate IDs, invalid
    /// geometry or motion, or a numeric, model, or validation-budget limit.
    pub fn validate(&self) -> Result<ValidatedPairRequest, ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut config = QueryConfig::new(
            self.frame.clone(),
            self.length_unit.clone(),
            self.time_unit.clone(),
        )?;
        config.numeric = self.limits.numeric.parse()?;
        config.model = self.limits.model.parse()?;
        let mut budget = WorkBudget::new(self.limits.budget.parse());
        let window = self.window.parse(&config.numeric, &mut budget)?;
        let canonical = self.canonicalized();
        let input_ids = [
            canonical.occupancies[0].id.value(),
            canonical.occupancies[1].id.value(),
        ];
        if input_ids[0] == input_ids[1] {
            return Err(ModelError::DuplicateId);
        }
        let mut parsed = Vec::with_capacity(2);
        for (index, occupancy) in canonical.occupancies.iter().enumerate() {
            parsed.push((
                input_ids[index],
                parse_occupancy(occupancy, &config, &mut budget)?,
            ));
        }
        if parsed[0].0 > parsed[1].0 {
            parsed.swap(0, 1);
        }
        let [(id_a, occupancy_a), (id_b, occupancy_b)] = parsed
            .try_into()
            .map_err(|_| ModelError::UnsupportedModel)?;
        Ok(ValidatedPairRequest {
            config,
            window,
            ids: [id_a, id_b],
            occupancies: [occupancy_a, occupancy_b],
            include_certificate: self.include_certificate,
            budget,
        })
    }
}

impl DepartureRequestDto {
    /// Validate limits, unique scene IDs and exact departure-domain coverage.
    pub fn validate(&self) -> Result<(DepartureQuery, WorkBudget), ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut config = QueryConfig::new(
            self.frame.clone(),
            self.length_unit.clone(),
            self.time_unit.clone(),
        )?;
        config.numeric = self.limits.numeric.parse()?;
        config.model = self.limits.model.parse()?;
        let mut budget = WorkBudget::new(self.limits.budget.parse());
        let duration = self.duration.value();
        let range = TickRange::new(self.range[0].value(), self.range[1].value())?;
        let max_deviation = self
            .options
            .max_deviation
            .parse(&config.numeric, &mut budget)?;
        let options = EnvelopeOptions::new(max_deviation, self.options.max_depth)
            .map_err(|_| ModelError::InvalidRadius)?;
        let template = parse_occupancy(&self.template, &config, &mut budget)?;
        let mut ordered = self.scene.iter().collect::<Vec<_>>();
        ordered.sort_by_key(|occupancy| occupancy.id.value());
        if ordered
            .windows(2)
            .any(|pair| pair[0].id.value() == pair[1].id.value())
        {
            return Err(ModelError::DuplicateId);
        }
        let scene = ordered
            .into_iter()
            .map(|occupancy| parse_occupancy(occupancy, &config, &mut budget))
            .collect::<Result<Vec<_>, _>>()?;
        let query = DepartureQuery::new(
            template,
            duration,
            scene,
            range,
            config,
            options,
            &mut budget,
        )?;
        Ok((query, budget))
    }
}

impl StationaryRequestDto {
    /// Validate a stationary candidate and build its continuous unit-cell query.
    pub fn validate(&self) -> Result<(StationaryQuery, WorkBudget), ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut config = QueryConfig::new(
            self.frame.clone(),
            self.length_unit.clone(),
            self.time_unit.clone(),
        )?;
        config.numeric = self.limits.numeric.parse()?;
        config.model = self.limits.model.parse()?;
        let mut budget = WorkBudget::new(self.limits.budget.parse());
        let range = TickRange::new(self.range[0].value(), self.range[1].value())?;
        if self.horizon == StationaryHorizonDto::Forever && !range.is_empty() {
            return Err(ModelError::InvalidWindow);
        }
        let max_deviation = self
            .options
            .max_deviation
            .parse(&config.numeric, &mut budget)?;
        let options = EnvelopeOptions::new(max_deviation, self.options.max_depth)
            .map_err(|_| ModelError::InvalidRadius)?;
        let candidate = parse_occupancy(&self.candidate, &config, &mut budget)?;
        if !candidate.motion().is_stationary() || candidate.motion().start() != &Time::zero() {
            return Err(ModelError::UnsupportedModel);
        }
        let pose = candidate
            .motion()
            .pose_at(candidate.motion().start(), &config.numeric, &mut budget)
            .map_err(|_| ModelError::InvalidWindow)?;
        let mut ordered = self.scene.iter().collect::<Vec<_>>();
        ordered.sort_by_key(|occupancy| occupancy.id.value());
        if ordered
            .windows(2)
            .any(|pair| pair[0].id.value() == pair[1].id.value())
        {
            return Err(ModelError::DuplicateId);
        }
        let scene = ordered
            .into_iter()
            .map(|occupancy| parse_occupancy(occupancy, &config, &mut budget))
            .collect::<Result<Vec<_>, _>>()?;
        let query = match self.horizon {
            StationaryHorizonDto::Finite => StationaryQuery::new(
                candidate.footprint().clone(),
                pose,
                candidate.uncertainty().clone(),
                scene,
                range,
                config,
                options,
            )?,
            StationaryHorizonDto::Forever => StationaryQuery::new_forever(
                candidate.footprint().clone(),
                pose,
                candidate.uncertainty().clone(),
                scene,
                self.range[0].value(),
                config,
                options,
            )?,
        };
        Ok((query, budget))
    }
}

impl SeparationCertificateDto {
    /// Encode a typed in-memory certificate with its canonical source request.
    ///
    /// # Arguments
    /// * `request` — original request; occupancy entries are canonicalized by ID.
    /// * `certificate` — complete typed proof returned by the pair query.
    ///
    /// # Returns
    /// A serializable certificate DTO with exact cell endpoints and proof tags.
    pub fn from_certificate(request: &PairRequestDto, certificate: &SeparationCertificate) -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            algorithm_version: certificate.algorithm_version,
            request: request.canonicalized(),
            no_simultaneous_active_time: certificate.no_simultaneous_active_time,
            cells: certificate
                .cells
                .iter()
                .map(|cell| SeparationCellDto {
                    start: RationalDto::from_rational(cell.time.start().as_rational()),
                    end: RationalDto::from_rational(cell.time.end().as_rational()),
                    proof: match cell.proof {
                        SeparationProof::SweptAabbDisjoint => SeparationProofDto::SweptAabbDisjoint,
                        SeparationProof::SquaredDistanceDisplacement => {
                            SeparationProofDto::SquaredDistanceDisplacement
                        }
                        SeparationProof::StationaryExact => SeparationProofDto::StationaryExact,
                        SeparationProof::StaticExact => SeparationProofDto::StaticExact,
                    },
                })
                .collect(),
        }
    }

    /// Validate the bound request and rebuild a typed certificate for checking.
    ///
    /// # Errors
    /// Returns [`ModelError`] when versions, source models, cell endpoints, or
    /// validation limits are invalid.
    pub fn validate(&self) -> Result<(SeparationCertificate, ValidatedPairRequest), ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut validated = self.request.canonicalized().validate()?;
        let mut cells = Vec::with_capacity(self.cells.len());
        for cell in &self.cells {
            let start_value = cell
                .start
                .parse(&validated.config.numeric, &mut validated.budget)?;
            let start = Time::new(
                start_value,
                &validated.config.numeric,
                &mut validated.budget,
            )?;
            let end_value = cell
                .end
                .parse(&validated.config.numeric, &mut validated.budget)?;
            let end = Time::new(end_value, &validated.config.numeric, &mut validated.budget)?;
            let time =
                TimeWindow::new(start, end, &validated.config.numeric, &mut validated.budget)?;
            let proof = match cell.proof {
                SeparationProofDto::SweptAabbDisjoint => SeparationProof::SweptAabbDisjoint,
                SeparationProofDto::SquaredDistanceDisplacement => {
                    SeparationProof::SquaredDistanceDisplacement
                }
                SeparationProofDto::StationaryExact => SeparationProof::StationaryExact,
                SeparationProofDto::StaticExact => SeparationProof::StaticExact,
            };
            cells.push(SeparationCell { time, proof });
        }
        let certificate = SeparationCertificate {
            algorithm_version: self.algorithm_version,
            query: validated.window.clone(),
            occupancy_a: validated.occupancies[0].clone(),
            occupancy_b: validated.occupancies[1].clone(),
            config: validated.config.clone(),
            no_simultaneous_active_time: self.no_simultaneous_active_time,
            cells,
        };
        Ok((certificate, validated))
    }
}

impl SweptBoxesRequestDto {
    /// Validate one occupancy and its finite swept-envelope query.
    ///
    /// # Errors
    /// Returns [`ModelError`] for unsupported versions, invalid model data, or
    /// numeric, model, or validation-budget limits.
    pub fn validate(&self) -> Result<ValidatedSweptBoxesRequest, ModelError> {
        if self.schema_version != SCHEMA_VERSION || self.algorithm_version != ALGORITHM_VERSION {
            return Err(ModelError::UnsupportedModel);
        }
        let mut config = QueryConfig::new(
            self.frame.clone(),
            self.length_unit.clone(),
            self.time_unit.clone(),
        )?;
        config.numeric = self.limits.numeric.parse()?;
        config.model = self.limits.model.parse()?;
        let mut budget = WorkBudget::new(self.limits.budget.parse());
        let window = self.window.parse(&config.numeric, &mut budget)?;
        let max_deviation = self
            .options
            .max_deviation
            .parse(&config.numeric, &mut budget)?;
        let options = EnvelopeOptions::new(max_deviation, self.options.max_depth)
            .map_err(|_| ModelError::InputLimit)?;
        let id = self.occupancy.id.value();
        let occupancy = parse_occupancy(&self.occupancy, &config, &mut budget)?;
        Ok(ValidatedSweptBoxesRequest {
            config,
            window,
            id,
            occupancy,
            options,
            budget,
        })
    }
}

fn parse_occupancy(
    dto: &OccupancyDto,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<Occupancy, ModelError> {
    if dto.parts.is_empty() || dto.parts.len() > config.model.max_parts {
        return Err(ModelError::InputLimit);
    }
    let mut parts = Vec::with_capacity(dto.parts.len());
    for part in &dto.parts {
        let core = match (&part.point, &part.polygon) {
            (Some(point), None) => ConvexCore::Point(parse_point(point, &config.numeric, budget)?),
            (None, Some(vertices)) => {
                if vertices.len() > config.model.max_vertices_per_polygon {
                    return Err(ModelError::InputLimit);
                }
                let mut parsed = Vec::with_capacity(vertices.len());
                for vertex in vertices {
                    parsed.push(parse_point(vertex, &config.numeric, budget)?);
                }
                ConvexCore::Polygon(ConvexPolygon::new(
                    parsed,
                    &config.model,
                    &config.numeric,
                    budget,
                )?)
            }
            _ => return Err(ModelError::InvalidPolygon),
        };
        let radius = part.radius.parse(&config.numeric, budget)?;
        parts.push(Part::new(core, radius, &config.numeric, budget)?);
    }
    let footprint = Footprint::from_parts(parts, &config.model, &config.numeric, budget)?;
    let uncertainty = Uncertainty::new(
        dto.uncertainty.position.parse(&config.numeric, budget)?,
        dto.uncertainty.angle.parse(&config.numeric, budget)?,
        dto.uncertainty.clearance.parse(&config.numeric, budget)?,
        &config.numeric,
        budget,
    )?;
    let motion = parse_motion(&dto.motion, config, budget)?;
    Ok(Occupancy::new(footprint, uncertainty, motion))
}

fn parse_motion(
    dto: &MotionDto,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<Motion, ModelError> {
    match (&dto.segments, &dto.stationary) {
        (Some(segment_dtos), None) => {
            let mut segments = Vec::with_capacity(segment_dtos.len());
            for segment in segment_dtos {
                let start = Time::new(
                    segment.start.parse(&config.numeric, budget)?,
                    &config.numeric,
                    budget,
                )?;
                let end = Time::new(
                    segment.end.parse(&config.numeric, budget)?,
                    &config.numeric,
                    budget,
                )?;
                let translation = match (&segment.translation.linear, &segment.translation.cubic) {
                    (Some(linear), None) => Translation::Linear(alloc::boxed::Box::new([
                        parse_point(&linear[0], &config.numeric, budget)?,
                        parse_point(&linear[1], &config.numeric, budget)?,
                    ])),
                    (None, Some(cubic)) => Translation::Cubic(alloc::boxed::Box::new([
                        parse_point(&cubic[0], &config.numeric, budget)?,
                        parse_point(&cubic[1], &config.numeric, budget)?,
                        parse_point(&cubic[2], &config.numeric, budget)?,
                        parse_point(&cubic[3], &config.numeric, budget)?,
                    ])),
                    _ => return Err(ModelError::UnsupportedModel),
                };
                let rotation = parse_rotation(&segment.rotation, config, budget)?;
                segments.push(Segment::new(
                    start,
                    end,
                    translation,
                    rotation,
                    &config.numeric,
                    budget,
                )?);
            }
            Motion::new(segments, dto.tail, &config.model, &config.numeric, budget)
        }
        (None, Some(stationary)) if !dto.tail => {
            let start = Time::new(
                stationary.start.parse(&config.numeric, budget)?,
                &config.numeric,
                budget,
            )?;
            let translation = parse_point(&stationary.translation, &config.numeric, budget)?;
            let rotation = UnitRotation::new(
                stationary.rotation[0].parse(&config.numeric, budget)?,
                stationary.rotation[1].parse(&config.numeric, budget)?,
                &config.numeric,
                budget,
            )?;
            let pose = Pose::new(translation, rotation);
            match stationary.end.parse(&config.numeric, budget)? {
                TimeEnd::Finite(end) => {
                    Motion::stationary(&pose, start, end, &config.model, &config.numeric, budget)
                }
                TimeEnd::Forever => {
                    let max = Rational::from_u64(
                        config.numeric.max_absolute_tick,
                        &config.numeric,
                        budget,
                    )?;
                    let remaining = max.sub(start.as_rational(), &config.numeric, budget)?;
                    let one = Rational::one();
                    let duration = remaining
                        .min_checked(&one, &config.numeric, budget)?
                        .clone();
                    if duration.is_zero() {
                        return Err(ModelError::InputLimit);
                    }
                    let finite_end = Time::new(
                        start
                            .as_rational()
                            .add(&duration, &config.numeric, budget)?,
                        &config.numeric,
                        budget,
                    )?;
                    Motion::stationary_with_tail(
                        &pose,
                        start,
                        finite_end,
                        true,
                        &config.model,
                        &config.numeric,
                        budget,
                    )
                }
            }
        }
        _ => Err(ModelError::UnsupportedModel),
    }
}

fn parse_rotation(
    dto: &RotationDto,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<Rotation, ModelError> {
    match (&dto.constant, &dto.chart) {
        (Some(constant), None) => Ok(Rotation::Constant(UnitRotation::new(
            constant[0].parse(&config.numeric, budget)?,
            constant[1].parse(&config.numeric, budget)?,
            &config.numeric,
            budget,
        )?)),
        (None, Some(chart)) => Ok(Rotation::Chart {
            quadrant: chart.quadrant,
            z0: chart.z[0].parse(&config.numeric, budget)?,
            z1: chart.z[1].parse(&config.numeric, budget)?,
        }),
        _ => Err(ModelError::UnsupportedModel),
    }
}

fn parse_point(
    dto: &PointDto,
    limits: &NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Point2, ModelError> {
    Ok(Point2::new(
        dto[0].parse(limits, budget)?,
        dto[1].parse(limits, budget)?,
    ))
}

/// Versioned structured error output for malformed or limited input.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct ErrorOutcomeDto {
    pub schema_version: u32,
    pub algorithm_version: u32,
    pub status: &'static str,
    pub error: String,
}

impl ErrorOutcomeDto {
    pub fn new(error: impl fmt::Display) -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            algorithm_version: ALGORITHM_VERSION,
            status: "invalid",
            error: format!("{error}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn valid_request_rejects_unknown_fields_and_noncanonical_rationals() {
        let mut value = json!({
            "schema_version": 1,
            "algorithm_version": 1,
            "frame": "warehouse",
            "length_unit": "m",
            "time_unit": "tick",
            "limits": {
                "numeric": {"input_bits": 64, "canonical_bits": 512, "scratch_bits": 1024, "max_absolute_tick": 18_446_744_073_709_551_615_u64},
                "budget": {
                    "candidate_entries": 100, "index_box_visits": 1000, "segment_pair_visits": 100,
                    "part_pair_static_calls": 100, "distance_primitive_tests": 100,
                    "scalar_ops": 1000, "scalar_comparisons": 1000, "scalar_normalizations": 1000,
                    "temporal_cell_evaluations": 100, "departure_slab_evaluations": 100,
                    "envelope_cells": 100, "certificate_bytes": 1000,
                    "max_refinement_depth": 32, "max_result_spans": 100
                },
                "model": {"max_parts": 8, "max_vertices_per_polygon": 16,
                          "max_segments": 64, "max_scene_entries": 100, "max_certificate_bytes": 1000}
            },
            "window": {"start": "0/1", "end": "10/1"},
            "rational_samples": ["-2/3", "7/1"]
        });
        let dto: ValidateRequestDto = serde_json::from_value(value.clone()).unwrap();
        let (_config, _budget, outcome) = dto.validate().unwrap();
        assert_eq!(outcome.status, "valid");
        assert_eq!(outcome.accepted_rational_samples, ["-2/3", "7/1"]);
        assert_eq!(outcome.window_start, "0/1");
        assert_eq!(outcome.window_end, "10/1");

        value["extra"] = json!(1);
        assert!(serde_json::from_value::<ValidateRequestDto>(value).is_err());

        let mut bad = json!({
            "schema_version": 1,
            "algorithm_version": 1,
            "frame": "warehouse",
            "length_unit": "m",
            "time_unit": "tick",
            "limits": {
                "numeric": {"input_bits": 64, "canonical_bits": 512, "scratch_bits": 1024, "max_absolute_tick": 18_446_744_073_709_551_615_u64},
                "budget": {
                    "candidate_entries": 100, "index_box_visits": 1000, "segment_pair_visits": 100,
                    "part_pair_static_calls": 100, "distance_primitive_tests": 100,
                    "scalar_ops": 1000, "scalar_comparisons": 1000, "scalar_normalizations": 1000,
                    "temporal_cell_evaluations": 100, "departure_slab_evaluations": 100,
                    "envelope_cells": 100, "certificate_bytes": 1000,
                    "max_refinement_depth": 32, "max_result_spans": 100
                },
                "model": {"max_parts": 8, "max_vertices_per_polygon": 16,
                          "max_segments": 64, "max_scene_entries": 100, "max_certificate_bytes": 1000}
            },
            "window": {"start": "0/1", "end": "10/1"},
            "rational_samples": ["2/4"]
        });
        assert!(serde_json::from_value::<ValidateRequestDto>(bad.clone()).is_err());
        bad["rational_samples"] = json!([]);
        bad["limits"]["numeric"]["input_bits"] = json!(2);
        let dto: ValidateRequestDto = serde_json::from_value(bad).unwrap();
        assert_eq!(dto.validate(), Err(ModelError::InputLimit));
    }

    #[test]
    fn time_end_forever_is_null() {
        let end: TimeEndDto = serde_json::from_str("null").unwrap();
        assert_eq!(end, TimeEndDto::Forever);
        assert_eq!(serde_json::to_string(&end).unwrap(), "null");
        let finite: TimeEndDto = serde_json::from_str("\"5/1\"").unwrap();
        assert_eq!(finite, TimeEndDto::Finite(RationalDto("5/1".to_string())));
        assert_eq!(serde_json::to_string(&finite).unwrap(), "\"5/1\"");
    }

    #[test]
    fn pair_request_validates_stationary_models_and_canonicalizes_ids() {
        let limits = json!({
            "numeric": {"input_bits": 64, "canonical_bits": 512, "scratch_bits": 1024,
                        "max_absolute_tick": 18_446_744_073_709_551_615_u64},
            "budget": {"candidate_entries": 100, "index_box_visits": 1000, "segment_pair_visits": 100,
                       "part_pair_static_calls": 1000, "distance_primitive_tests": 1000,
                       "scalar_ops": 10000, "scalar_comparisons": 10000,
                       "scalar_normalizations": 10000, "temporal_cell_evaluations": 1000,
                       "departure_slab_evaluations": 100, "envelope_cells": 1000,
                       "certificate_bytes": 100_000, "max_refinement_depth": 16,
                       "max_result_spans": 100},
            "model": {"max_parts": 8, "max_vertices_per_polygon": 16,
                      "max_segments": 64, "max_scene_entries": 100,
                      "max_certificate_bytes": 100_000}
        });
        let occupancy = |id: &str, x: &str| {
            json!({
                "id": id,
                "parts": [{"point": [x, "0/1"], "radius": "1/1"}],
                "uncertainty": {"position": "0/1", "angle": "0/1", "clearance": "0/1"},
                "motion": {"stationary": {
                    "start": "0/1", "end": "1/1", "translation": ["0/1", "0/1"],
                    "rotation": ["1/1", "0/1"]
                }}
            })
        };
        let value = json!({
            "schema_version": 1,
            "algorithm_version": 1,
            "frame": "map", "length_unit": "m", "time_unit": "s",
            "limits": limits,
            "window": {"start": "0/1", "end": "1/1"},
            "occupancies": [occupancy("9", "2/1"), occupancy("3", "0/1")],
            "include_certificate": true
        });
        let request: PairRequestDto = serde_json::from_value(value).unwrap();
        let validated = request.validate().unwrap();
        assert_eq!(validated.ids, [3, 9]);
        assert_eq!(validated.occupancies[0].footprint().parts().len(), 1);
        assert!(request.validate().unwrap().include_certificate);
    }

    #[test]
    fn pair_request_rejects_duplicate_ids_and_ambiguous_parts() {
        let mut value = json!({
            "schema_version": 1,
            "algorithm_version": 1,
            "frame": "map", "length_unit": "m", "time_unit": "s",
            "limits": {
                "numeric": {"input_bits": 64, "canonical_bits": 512, "scratch_bits": 1024,
                            "max_absolute_tick": 18_446_744_073_709_551_615_u64},
                "budget": {"candidate_entries": 100, "index_box_visits": 1000, "segment_pair_visits": 100,
                           "part_pair_static_calls": 1000, "distance_primitive_tests": 1000,
                           "scalar_ops": 10000, "scalar_comparisons": 10000,
                           "scalar_normalizations": 10000, "temporal_cell_evaluations": 1000,
                           "departure_slab_evaluations": 100, "envelope_cells": 1000,
                           "certificate_bytes": 100_000, "max_refinement_depth": 16,
                           "max_result_spans": 100},
                "model": {"max_parts": 8, "max_vertices_per_polygon": 16,
                          "max_segments": 64, "max_scene_entries": 100,
                          "max_certificate_bytes": 100_000}
            },
            "window": {"start": "0/1", "end": "1/1"},
            "occupancies": [
                {"id": "1", "parts": [{"point": ["0/1", "0/1"], "polygon": [["0/1", "0/1"], ["1/1", "0/1"], ["0/1", "1/1"]], "radius": "1/1"}],
                 "uncertainty": {"position": "0/1", "angle": "0/1", "clearance": "0/1"},
                 "motion": {"stationary": {"start": "0/1", "end": "1/1", "translation": ["0/1", "0/1"], "rotation": ["1/1", "0/1"]}}},
                {"id": "1", "parts": [{"point": ["0/1", "0/1"], "radius": "1/1"}],
                 "uncertainty": {"position": "0/1", "angle": "0/1", "clearance": "0/1"},
                 "motion": {"stationary": {"start": "0/1", "end": "1/1", "translation": ["0/1", "0/1"], "rotation": ["1/1", "0/1"]}}}
            ]
        });
        let dto: PairRequestDto = serde_json::from_value(value.clone()).unwrap();
        assert_eq!(dto.validate().unwrap_err(), ModelError::DuplicateId);
        value["occupancies"][1]["id"] = json!("2");
        let dto: PairRequestDto = serde_json::from_value(value).unwrap();
        assert_eq!(dto.validate().unwrap_err(), ModelError::InvalidPolygon);
    }

    #[test]
    fn motion_dtos_reject_unknown_and_ambiguous_interpolation_fields() {
        assert!(
            serde_json::from_value::<MotionDto>(json!({
                "segments": [], "tail": false, "unexpected": true
            }))
            .is_err()
        );
        assert!(
            serde_json::from_value::<TranslationDto>(json!({
                "linear": [["0/1", "0/1"], ["1/1", "0/1"]],
                "unexpected": true
            }))
            .is_err()
        );
        let both: MotionDto = serde_json::from_value(json!({
            "segments": [],
            "stationary": {
                "start": "0/1", "end": "1/1", "translation": ["0/1", "0/1"],
                "rotation": ["1/1", "0/1"]
            }
        }))
        .unwrap();
        let mut budget = WorkBudget::new(BudgetLimits::default());
        let model = ModelLimits::default();
        let config = QueryConfig::new("map".to_owned(), "m".to_owned(), "s".to_owned())
            .unwrap()
            .with_model(model);
        assert_eq!(
            parse_motion(&both, &config, &mut budget).unwrap_err(),
            ModelError::UnsupportedModel
        );
    }

    #[test]
    fn decimal_string_ids_and_ticks() {
        let id: UnsignedIdDto = serde_json::from_str("\"18446744073709551615\"").unwrap();
        assert_eq!(id.value(), u64::MAX);
        let tick: TickDto = serde_json::from_str("\"0\"").unwrap();
        assert_eq!(tick.value(), Tick(0));
        assert!(serde_json::from_str::<UnsignedIdDto>("\"01\"").is_err());
        assert!(serde_json::from_str::<TickDto>("18446744073709551615").is_err());
        assert!(serde_json::from_str::<UnsignedIdDto>("\"18446744073709551616\"").is_err());
    }
}
