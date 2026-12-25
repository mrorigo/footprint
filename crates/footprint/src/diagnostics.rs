//! Deterministic work accounting, configuration metadata, and typed errors.
//!
//! All algorithmic entry points take an explicit [`WorkBudget`]. Counters are
//! incremented *before* an operation is performed using checked arithmetic, so
//! exhausting a limit leaves all previously completed counts unchanged and the
//! rejected operation never produces proof.

use crate::scalar::{NumericLimits, Rational};
use alloc::string::String;

/// Algorithm decision version bound into configurations and certificates.
pub const ALGORITHM_VERSION: u32 = 1;

/// Counters charged by version 1 of the algorithm.
///
/// Each counter is incremented by one logical operation at a time (see
/// `docs/numerics.md` for exact accounting rules).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
pub struct BudgetCounters {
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
}

/// Identifier for a single checked counter.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum BudgetCounter {
    CandidateEntries,
    IndexBoxVisits,
    SegmentPairVisits,
    PartPairStaticCalls,
    DistancePrimitiveTests,
    ScalarOps,
    ScalarComparisons,
    ScalarNormalizations,
    TemporalCellEvaluations,
    DepartureSlabEvaluations,
    EnvelopeCells,
    CertificateBytes,
}

impl BudgetCounters {
    /// Sum of all counters, used for coarse progress reporting.
    pub fn total(&self) -> u128 {
        u128::from(self.candidate_entries)
            + u128::from(self.index_box_visits)
            + u128::from(self.segment_pair_visits)
            + u128::from(self.part_pair_static_calls)
            + u128::from(self.distance_primitive_tests)
            + u128::from(self.scalar_ops)
            + u128::from(self.scalar_comparisons)
            + u128::from(self.scalar_normalizations)
            + u128::from(self.temporal_cell_evaluations)
            + u128::from(self.departure_slab_evaluations)
            + u128::from(self.envelope_cells)
            + u128::from(self.certificate_bytes)
    }
}

/// Explicit caller-supplied limits for a query or validation run.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct BudgetLimits {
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

impl Default for BudgetLimits {
    /// Documented version 1 baseline for ordinary two-body and small-scene queries.
    fn default() -> Self {
        Self {
            candidate_entries: 100_000,
            index_box_visits: 1_000_000,
            segment_pair_visits: 100_000,
            part_pair_static_calls: 200_000,
            distance_primitive_tests: 1_000_000,
            scalar_ops: 4_000_000,
            scalar_comparisons: 1_000_000,
            scalar_normalizations: 2_000_000,
            temporal_cell_evaluations: 200_000,
            departure_slab_evaluations: 200_000,
            envelope_cells: 200_000,
            certificate_bytes: 16 * 1024 * 1024,
            max_refinement_depth: 64,
            max_result_spans: 100_000,
        }
    }
}

impl BudgetLimits {
    /// Zero limits: every charged operation is refused.
    pub const fn zero() -> Self {
        Self {
            candidate_entries: 0,
            index_box_visits: 0,
            segment_pair_visits: 0,
            part_pair_static_calls: 0,
            distance_primitive_tests: 0,
            scalar_ops: 0,
            scalar_comparisons: 0,
            scalar_normalizations: 0,
            temporal_cell_evaluations: 0,
            departure_slab_evaluations: 0,
            envelope_cells: 0,
            certificate_bytes: 0,
            max_refinement_depth: 0,
            max_result_spans: 0,
        }
    }
}

/// Shared mutable, checked work budget.
#[derive(Clone, Debug, Eq, PartialEq, Hash)]
pub struct WorkBudget {
    limits: BudgetLimits,
    counters: BudgetCounters,
}

/// A checked charge was refused; no counter was modified.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BudgetError {
    pub counter: BudgetCounter,
}

impl WorkBudget {
    pub fn new(limits: BudgetLimits) -> Self {
        Self {
            limits,
            counters: BudgetCounters::default(),
        }
    }

    pub fn limits(&self) -> &BudgetLimits {
        &self.limits
    }

    pub fn counters(&self) -> &BudgetCounters {
        &self.counters
    }

    pub fn stats(&self) -> QueryStats {
        QueryStats {
            counters: self.counters,
            max_refinement_depth_reached: 0,
        }
    }

    /// Charge one logical operation. On exhaustion, returns [`BudgetError`]
    /// without changing `self.counters`.
    pub fn charge(&mut self, counter: BudgetCounter) -> Result<(), BudgetError> {
        self.charge_many(counter, 1)
    }

    /// Atomically charge several logical operations of one counter.
    ///
    /// The counter is unchanged if the complete charge would exceed its
    /// configured limit. This is used for output sizes that are known before
    /// any bytes are emitted or retained.
    pub fn charge_many(&mut self, counter: BudgetCounter, amount: u64) -> Result<(), BudgetError> {
        let (current, limit) = self.slot(counter);
        let next = current.checked_add(amount).ok_or(BudgetError { counter })?;
        if next > limit {
            return Err(BudgetError { counter });
        }
        *current = next;
        Ok(())
    }

    fn slot(&mut self, counter: BudgetCounter) -> (&mut u64, u64) {
        match counter {
            BudgetCounter::CandidateEntries => (
                &mut self.counters.candidate_entries,
                self.limits.candidate_entries,
            ),
            BudgetCounter::IndexBoxVisits => (
                &mut self.counters.index_box_visits,
                self.limits.index_box_visits,
            ),
            BudgetCounter::SegmentPairVisits => (
                &mut self.counters.segment_pair_visits,
                self.limits.segment_pair_visits,
            ),
            BudgetCounter::PartPairStaticCalls => (
                &mut self.counters.part_pair_static_calls,
                self.limits.part_pair_static_calls,
            ),
            BudgetCounter::DistancePrimitiveTests => (
                &mut self.counters.distance_primitive_tests,
                self.limits.distance_primitive_tests,
            ),
            BudgetCounter::ScalarOps => (&mut self.counters.scalar_ops, self.limits.scalar_ops),
            BudgetCounter::ScalarComparisons => (
                &mut self.counters.scalar_comparisons,
                self.limits.scalar_comparisons,
            ),
            BudgetCounter::ScalarNormalizations => (
                &mut self.counters.scalar_normalizations,
                self.limits.scalar_normalizations,
            ),
            BudgetCounter::TemporalCellEvaluations => (
                &mut self.counters.temporal_cell_evaluations,
                self.limits.temporal_cell_evaluations,
            ),
            BudgetCounter::DepartureSlabEvaluations => (
                &mut self.counters.departure_slab_evaluations,
                self.limits.departure_slab_evaluations,
            ),
            BudgetCounter::EnvelopeCells => (
                &mut self.counters.envelope_cells,
                self.limits.envelope_cells,
            ),
            BudgetCounter::CertificateBytes => (
                &mut self.counters.certificate_bytes,
                self.limits.certificate_bytes,
            ),
        }
    }
}

/// Snapshot of completed work for a query result.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Hash)]
pub struct QueryStats {
    pub counters: BudgetCounters,
    pub max_refinement_depth_reached: u32,
}

/// Structural limits applied to validated models.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub struct ModelLimits {
    pub max_parts: usize,
    pub max_vertices_per_polygon: usize,
    pub max_segments: usize,
    pub max_scene_entries: usize,
    pub max_certificate_bytes: usize,
}

impl Default for ModelLimits {
    fn default() -> Self {
        Self {
            max_parts: 64,
            max_vertices_per_polygon: 64,
            max_segments: 4096,
            max_scene_entries: 10_000,
            max_certificate_bytes: 16 * 1024 * 1024,
        }
    }
}

/// Immutable model, frame, units, numeric limits, and algorithm identity.
///
/// An index, certificate, or query result is only valid against a configuration
/// with identical metadata and limits.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct QueryConfig {
    pub algorithm_version: u32,
    pub frame: String,
    pub length_unit: String,
    pub time_unit: String,
    pub numeric: NumericLimits,
    pub model: ModelLimits,
    /// Minimum permitted subdivision cell width. `None` means zero (no floor),
    /// which is permitted with an explicit depth/budget bound.
    pub min_cell_width: Option<Rational>,
}

impl QueryConfig {
    pub fn new(frame: String, length_unit: String, time_unit: String) -> Result<Self, ModelError> {
        if frame.is_empty() || length_unit.is_empty() || time_unit.is_empty() {
            return Err(ModelError::MixedFrameOrUnits);
        }
        Ok(Self {
            algorithm_version: ALGORITHM_VERSION,
            frame,
            length_unit,
            time_unit,
            numeric: NumericLimits::default(),
            model: ModelLimits::default(),
            min_cell_width: None,
        })
    }

    #[must_use]
    pub fn with_numeric(mut self, numeric: NumericLimits) -> Self {
        self.numeric = numeric;
        self
    }

    #[must_use]
    pub fn with_model(mut self, model: ModelLimits) -> Self {
        self.model = model;
        self
    }

    pub fn compatible_with(&self, other: &Self) -> bool {
        self.algorithm_version == other.algorithm_version
            && self.frame == other.frame
            && self.length_unit == other.length_unit
            && self.time_unit == other.time_unit
            && self.numeric == other.numeric
            && self.model == other.model
            && self.min_cell_width == other.min_cell_width
    }
}

/// Errors in externally supplied models or configuration.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ModelError {
    InvalidRational,
    NonPositiveDuration,
    InvalidPolygon,
    InvalidRadius,
    InvalidRotation,
    DiscontinuousMotion,
    DuplicateId,
    MixedFrameOrUnits,
    InvalidWindow,
    UnsupportedModel,
    InputLimit,
}

/// Errors during a query over validated models.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum QueryError {
    InvalidQuery,
    WrongSceneVersion,
    InvalidCertificate,
    NumericLimit,
    InternalInvariantViolation,
}

/// Why a cell, pair, or candidate could not be classified.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum UnknownReason {
    BudgetExhausted,
    RefinementLimit,
    NumericLimit,
    OutputLimit,
}

/// Completion status for partitioned results such as departure spans.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
pub enum Completion {
    Complete,
    BudgetExhausted,
    RefinementLimit,
    NumericLimit,
    OutputLimit,
}

/// Errors arising from exact scalar construction or arithmetic.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScalarError {
    InvalidRational,
    InvalidWindow,
    NumericLimit,
    BudgetExhausted,
}

impl From<BudgetError> for ScalarError {
    fn from(_: BudgetError) -> Self {
        Self::BudgetExhausted
    }
}

impl From<ScalarError> for ModelError {
    fn from(err: ScalarError) -> Self {
        match err {
            ScalarError::InvalidRational => Self::InvalidRational,
            ScalarError::InvalidWindow => Self::InvalidWindow,
            ScalarError::NumericLimit | ScalarError::BudgetExhausted => Self::InputLimit,
        }
    }
}

impl From<ScalarError> for QueryError {
    fn from(err: ScalarError) -> Self {
        match err {
            ScalarError::NumericLimit => Self::NumericLimit,
            ScalarError::InvalidRational
            | ScalarError::InvalidWindow
            | ScalarError::BudgetExhausted => Self::InvalidQuery,
        }
    }
}

impl From<ScalarError> for UnknownReason {
    fn from(err: ScalarError) -> Self {
        match err {
            ScalarError::BudgetExhausted => Self::BudgetExhausted,
            ScalarError::NumericLimit
            | ScalarError::InvalidRational
            | ScalarError::InvalidWindow => Self::NumericLimit,
        }
    }
}
