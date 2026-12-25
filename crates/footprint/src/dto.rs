//! Canonical version 1 JSON DTOs and validating conversion into domain types.
//!
//! Rational scalars are canonical strings `"numerator/denominator"` including
//! `"/1"`; unsigned IDs and ticks are decimal strings; `Forever` is represented
//! by JSON `null` in an end field. Unknown fields and malformed rationals are
//! rejected. DTOs are never deserialized directly into unchecked domain types:
//! [`ValidateRequestDto::validate`] builds a [`QueryConfig`] and [`WorkBudget`]
//! and converts every scalar through checked constructors.

use crate::diagnostics::{
    ALGORITHM_VERSION, BudgetCounters, BudgetLimits, ModelError, ModelLimits, QueryConfig,
    QueryStats, WorkBudget,
};
use crate::scalar::{NumericLimits, Rational, Tick, Time, TimeEnd, TimeWindow};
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
#[derive(Clone, Debug, Deserialize, Serialize)]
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
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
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
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BudgetLimitsDto {
    pub candidate_entries: u64,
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
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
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
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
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

/// Snapshot of work counters in versioned structured output.
#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CountersDto {
    pub candidate_entries: u64,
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

/// Versioned structured output for a validated Stage 0 request.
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
                    "candidate_entries": 100, "segment_pair_visits": 100,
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
                    "candidate_entries": 100, "segment_pair_visits": 100,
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
