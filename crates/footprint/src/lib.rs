#![forbid(unsafe_code)]
#![cfg_attr(not(feature = "std"), no_std)]
#![doc = "Footprint: conservative continuous spatiotemporal geometry for moving 2D rigid bodies."]
//!
//! This crate provides exact rational scalars, validated work accounting, and
//! canonical exchange DTOs. All clearance results in later stages are bounded
//! by [`diagnostics::WorkBudget`] and [`scalar::NumericLimits`]; exhausted
//! work or numeric limits never produce `CertifiedClear`.
//!
//! The model is mathematical only. See `README.md` and `docs/SPEC.md` §0.3 for
//! the safety boundary.

extern crate alloc;

pub mod diagnostics;
pub mod scalar;

#[cfg(feature = "serde")]
pub mod dto;

pub use diagnostics::{
    ALGORITHM_VERSION, BudgetCounter, BudgetCounters, BudgetError, BudgetLimits, Completion,
    ModelError, ModelLimits, QueryConfig, QueryError, QueryStats, ScalarError, UnknownReason,
    WorkBudget,
};
pub use scalar::{NumericLimits, Rational, Tick, Time, TimeEnd, TimeWindow};

#[cfg(feature = "serde")]
pub use dto::SCHEMA_VERSION;
