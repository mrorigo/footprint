// Rust guideline compliant 2026-12-25
#![forbid(unsafe_code)]
#![cfg_attr(not(feature = "std"), no_std)]
#![doc = "Footprint: conservative continuous spatiotemporal geometry for moving 2D rigid bodies."]
//!
//! This crate provides exact rational scalars, validated convex footprints,
//! rigid poses with conservative uncertainty inflation, piecewise exact motion,
//! conservative swept spatial bounds, exact static distance and conflict
//! predicates, validated work accounting, and canonical exchange DTOs. Every
//! clearance result is bounded by [`diagnostics::WorkBudget`] and
//! [`scalar::NumericLimits`]; exhausted work or numeric limits never produce
//! `CertifiedClear`.
//!
//! The model is mathematical only. See `README.md` and `docs/SPEC.md` §0.3 for
//! the safety boundary.

extern crate alloc;

pub mod bounds;
pub mod ccd;
pub mod departure;
pub mod diagnostics;
pub mod distance;
pub mod index;
pub mod motion;
pub mod pose;
pub mod scalar;
pub mod shape;

#[cfg(feature = "serde")]
pub mod dto;

pub use bounds::{
    Aabb, EnvelopeOptions, EnvelopeResult, EnvelopeStatus, SpatialEnvelope, TimedBox, swept_boxes,
};
pub use ccd::{
    CollisionWitness, OnsetBounds, PairOutcome, SeparationCell, SeparationCertificate,
    SeparationProof, classify_pair, first_conflict_bounds, verify_certificate,
};
pub use departure::{
    DepartureCertificate, DepartureClass, DepartureQuery, DepartureResult, DepartureSpan,
    StationaryHorizon, StationaryQuery, StationaryResult, StationaryTailSpan, TickRange,
    certify_departures, certify_departures_with_certificate, stationary_windows,
    verify_departure_certificate,
};
pub use diagnostics::{
    ALGORITHM_VERSION, BudgetCounter, BudgetCounters, BudgetError, BudgetLimits, Completion,
    ModelError, ModelLimits, QueryConfig, QueryError, QueryStats, ScalarError, UnknownReason,
    WorkBudget,
};
pub use distance::{
    ClosestPair, StaticOutcome, StaticRelation, core_distance_sq,
    point_in_convex_polygon_inclusive, point_segment_distance_sq, segment_intersection,
    static_relation, static_relation_with_ids,
};
pub use index::{
    IndexBuildError, IndexedBox, OccupancyId, Scene, SceneEntry, SceneIndex, SceneOutcome,
    SceneVersion, classify_scene,
};
pub use motion::{Motion, Occupancy, Rotation, Segment, Translation};
pub use pose::{PlacedFootprint, PlacedPart, Pose, Uncertainty, UnitRotation};
pub use scalar::{NumericLimits, Rational, Tick, Time, TimeEnd, TimeWindow};
pub use shape::{ConvexCore, ConvexPolygon, Footprint, Part, Point2};

#[cfg(feature = "serde")]
pub use dto::SCHEMA_VERSION;
