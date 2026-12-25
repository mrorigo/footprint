// Rust guideline compliant 2026-12-25
//! Immutable scenes, conservative timed-box indexes, and scene classification.

use crate::bounds::{Aabb, EnvelopeOptions, EnvelopeResult, EnvelopeStatus, swept_boxes};
use crate::ccd::{CollisionWitness, OnsetBounds, PairOutcome, active_overlap, classify_pair};
use crate::diagnostics::{
    ALGORITHM_VERSION, BudgetCounter, ModelError, QueryConfig, QueryError, QueryStats, ScalarError,
    UnknownReason, WorkBudget,
};
use crate::motion::Occupancy;
use crate::scalar::{Time, TimeEnd, TimeWindow};
use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Stable caller-supplied identity for an immutable scene snapshot.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Hash)]
pub struct SceneVersion(u64);

impl SceneVersion {
    /// Create a scene version from a caller-owned monotonically assigned value.
    #[must_use]
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Numeric scene version value.
    #[must_use]
    pub const fn value(self) -> u64 {
        self.0
    }
}

/// Stable unsigned identifier for one occupancy in a scene.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Hash)]
pub struct OccupancyId(u64);

impl OccupancyId {
    /// Create an occupancy identity from a caller-supplied unsigned ID.
    #[must_use]
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Numeric occupancy ID.
    #[must_use]
    pub const fn value(self) -> u64 {
        self.0
    }
}

/// One immutable occupancy and its stable ID.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SceneEntry {
    id: OccupancyId,
    occupancy: Occupancy,
}

impl SceneEntry {
    /// Stable occupancy ID.
    #[must_use]
    pub const fn id(&self) -> OccupancyId {
        self.id
    }

    /// Validated immutable occupancy model.
    #[must_use]
    pub const fn occupancy(&self) -> &Occupancy {
        &self.occupancy
    }
}

/// Immutable, canonical collection of occupancies sharing one query config.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Scene {
    version: SceneVersion,
    config: QueryConfig,
    entries: Vec<SceneEntry>,
}

impl Scene {
    /// Validate unique IDs, entry limits, and canonical ID ordering.
    ///
    /// # Errors
    /// Returns `DuplicateId` for a repeated ID and `InputLimit` when the scene
    /// exceeds `config.model.max_scene_entries`.
    pub fn new(
        version: SceneVersion,
        entries: Vec<(OccupancyId, Occupancy)>,
        config: QueryConfig,
    ) -> Result<Self, ModelError> {
        if entries.len() > config.model.max_scene_entries {
            return Err(ModelError::InputLimit);
        }
        let mut canonical = entries
            .into_iter()
            .map(|(id, occupancy)| SceneEntry { id, occupancy })
            .collect::<Vec<_>>();
        canonical.sort_by_key(|entry| entry.id);
        if canonical.windows(2).any(|pair| pair[0].id == pair[1].id) {
            return Err(ModelError::DuplicateId);
        }
        Ok(Self {
            version,
            config,
            entries: canonical,
        })
    }

    /// Caller-supplied immutable scene version.
    #[must_use]
    pub const fn version(&self) -> SceneVersion {
        self.version
    }

    /// Shared frame, units and model/numeric limits.
    #[must_use]
    pub const fn config(&self) -> &QueryConfig {
        &self.config
    }

    /// Entries sorted by ascending occupancy ID.
    #[must_use]
    pub fn entries(&self) -> &[SceneEntry] {
        &self.entries
    }
}

/// Why an immutable broad-phase index could not be completed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IndexBuildError {
    /// An exact operation exceeded its configured numeric limit.
    NumericLimit,
    /// Required timed boxes could not be completed within the work budget.
    BudgetExhausted,
    /// A complete conservative envelope could not be constructed.
    InvalidBounds,
}

/// One conservative timed spatial bound stored in a scene index.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct IndexedBox {
    id: OccupancyId,
    start: Time,
    end: TimeEnd,
    bounds: Aabb,
    part_index: usize,
    segment_index: usize,
}

impl IndexedBox {
    /// Occupancy ID owning this conservative bound.
    #[must_use]
    pub const fn occupancy_id(&self) -> OccupancyId {
        self.id
    }

    /// Closed interval start.
    #[must_use]
    pub const fn start(&self) -> &Time {
        &self.start
    }

    /// Closed interval end or `Forever` for a stationary tail.
    #[must_use]
    pub const fn end(&self) -> &TimeEnd {
        &self.end
    }

    /// Conservative inclusive AABB.
    #[must_use]
    pub const fn bounds(&self) -> &Aabb {
        &self.bounds
    }

    /// Canonical part index in the occupancy footprint.
    #[must_use]
    pub const fn part_index(&self) -> usize {
        self.part_index
    }

    /// Motion segment index; tail bounds use the final segment index.
    #[must_use]
    pub const fn segment_index(&self) -> usize {
        self.segment_index
    }
}

/// Reusable immutable temporal sweep and AABB index bound to one scene snapshot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SceneIndex {
    version: SceneVersion,
    source: Scene,
    options: EnvelopeOptions,
    boxes: Vec<IndexedBox>,
}

impl SceneIndex {
    /// Build a complete conservative index for every scene entry and tail.
    ///
    /// Valid coarse boxes are retained because they remain conservative.
    /// Indeterminate bounds reject the index build; no scene entry is silently
    /// omitted.
    pub fn build(
        scene: &Scene,
        options: &EnvelopeOptions,
        budget: &mut WorkBudget,
    ) -> Result<Self, IndexBuildError> {
        if scene.config.algorithm_version != ALGORITHM_VERSION {
            return Err(IndexBuildError::InvalidBounds);
        }
        let mut indexed = Vec::new();
        for entry in &scene.entries {
            budget
                .charge(BudgetCounter::IndexBoxVisits)
                .map_err(|_| IndexBuildError::BudgetExhausted)?;
            let motion = entry.occupancy.motion();
            let full_window =
                TimeWindow::from_ordered(motion.start().clone(), motion.finite_end().clone());
            let envelope = swept_boxes(
                &entry.occupancy,
                &full_window,
                options,
                &scene.config.numeric,
                budget,
            )
            .map_err(|error| match error {
                QueryError::NumericLimit => IndexBuildError::NumericLimit,
                _ => IndexBuildError::InvalidBounds,
            })?;
            append_envelope_boxes(
                &mut indexed,
                entry.id,
                &envelope,
                motion.finite_end(),
                motion.segments().len() - 1,
                motion.has_stationary_tail(),
            )?;
        }
        sort_index_boxes(&mut indexed, &scene.config, budget)?;
        Ok(Self {
            version: scene.version,
            source: scene.clone(),
            options: options.clone(),
            boxes: indexed,
        })
    }

    /// Scene version captured during index construction.
    #[must_use]
    pub const fn scene_version(&self) -> SceneVersion {
        self.version
    }

    /// Number of stored conservative part/time bounds.
    #[must_use]
    pub fn box_count(&self) -> usize {
        self.boxes.len()
    }

    /// Conservative bounds in deterministic scene, segment, and part order.
    #[must_use]
    pub fn boxes(&self) -> &[IndexedBox] {
        &self.boxes
    }
}

/// Result of classifying one occupancy against every relevant scene entry.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SceneOutcome {
    /// Every nonexcluded broad-phase candidate is certified separated.
    CertifiedClear {
        /// Queried occupancy ID.
        candidate_id: OccupancyId,
        /// Ordered IDs considered by the narrow phase.
        candidate_ids: Vec<OccupancyId>,
        /// Canonically ordered explicit exclusions recorded by the query.
        exclusions: Vec<OccupancyId>,
        /// Completed deterministic work counters.
        stats: QueryStats,
    },
    /// One scene entry has a valid simultaneous conflict witness.
    Conflict {
        /// Queried occupancy ID.
        candidate_id: OccupancyId,
        /// First conflicting scene ID in canonical query order.
        occupancy_id: OccupancyId,
        /// Exact pair witness and core points.
        witness: Box<CollisionWitness>,
        /// Conservative onset bracket from the pair query.
        onset: OnsetBounds,
        /// Candidate IDs considered through the conflict witness.
        candidate_ids: Vec<OccupancyId>,
        /// Canonically ordered explicit exclusions recorded by the query.
        exclusions: Vec<OccupancyId>,
        /// Completed deterministic work counters.
        stats: QueryStats,
    },
    /// At least one relevant candidate or broad-phase operation was unresolved.
    Undetermined {
        /// Queried occupancy ID.
        candidate_id: OccupancyId,
        /// Ordered IDs whose narrow-phase result was unresolved.
        unresolved_ids: Vec<OccupancyId>,
        /// Ordered broad-phase candidates considered before stopping.
        candidate_ids: Vec<OccupancyId>,
        /// Canonically ordered explicit exclusions recorded by the query.
        exclusions: Vec<OccupancyId>,
        /// First unresolved reason in deterministic traversal order.
        reason: UnknownReason,
        /// Completed deterministic work counters.
        stats: QueryStats,
    },
}

/// Classify a candidate occupancy against a version-matched scene index.
///
/// Broad-phase hits are deduplicated and visited by ascending scene ID. Any
/// exact pair conflict suffices for `Conflict`; clearance requires every
/// relevant candidate to return `CertifiedClear`.
pub fn classify_scene(
    scene: &Scene,
    index: &SceneIndex,
    candidate_id: OccupancyId,
    candidate: &Occupancy,
    query: &TimeWindow,
    exclusions: &[OccupancyId],
    budget: &mut WorkBudget,
) -> Result<SceneOutcome, QueryError> {
    if scene.version != index.version
        || scene != &index.source
        || !scene.config.compatible_with(&index.source.config)
    {
        return Err(QueryError::WrongSceneVersion);
    }
    let mut canonical_exclusions = exclusions.to_vec();
    canonical_exclusions.sort_unstable();
    canonical_exclusions.dedup();
    let active = match active_overlap(candidate, candidate, query, &scene.config.numeric, budget) {
        Ok(active) => active,
        Err(error) => {
            return Ok(SceneOutcome::Undetermined {
                candidate_id,
                unresolved_ids: Vec::new(),
                candidate_ids: Vec::new(),
                exclusions: canonical_exclusions,
                reason: scalar_unknown(error),
                stats: budget.stats(),
            });
        }
    };
    let Some(active) = active else {
        return Ok(SceneOutcome::CertifiedClear {
            candidate_id,
            candidate_ids: Vec::new(),
            exclusions: canonical_exclusions,
            stats: budget.stats(),
        });
    };
    classify_active_scene(
        scene,
        index,
        candidate_id,
        candidate,
        query,
        &active,
        canonical_exclusions,
        budget,
    )
}

#[allow(clippy::too_many_arguments)]
fn classify_active_scene(
    scene: &Scene,
    index: &SceneIndex,
    candidate_id: OccupancyId,
    candidate: &Occupancy,
    query: &TimeWindow,
    active: &TimeWindow,
    canonical_exclusions: Vec<OccupancyId>,
    budget: &mut WorkBudget,
) -> Result<SceneOutcome, QueryError> {
    let candidate_envelope = swept_boxes(
        candidate,
        active,
        &index.options,
        &scene.config.numeric,
        budget,
    )?;
    let Some(candidate_envelope) = candidate_envelope.envelope() else {
        return Ok(SceneOutcome::Undetermined {
            candidate_id,
            unresolved_ids: Vec::new(),
            candidate_ids: Vec::new(),
            exclusions: canonical_exclusions,
            reason: candidate_envelope
                .reason()
                .unwrap_or(UnknownReason::NumericLimit),
            stats: budget.stats(),
        });
    };
    let candidate_ids = match collect_candidates(
        index,
        candidate_envelope,
        active,
        &scene.config,
        &canonical_exclusions,
        candidate_id,
        budget,
    ) {
        Ok(ids) => ids,
        Err(outcome) => return Ok(outcome),
    };
    let mut unresolved_ids = Vec::new();
    let mut first_reason = None;
    for id in &candidate_ids {
        let Some(entry) = scene.entries.iter().find(|entry| entry.id == *id) else {
            return Err(QueryError::InternalInvariantViolation);
        };
        match classify_pair(
            candidate,
            &entry.occupancy,
            query,
            &scene.config,
            false,
            budget,
        )? {
            PairOutcome::CertifiedClear { .. } => {}
            PairOutcome::Conflict { witness, onset, .. } => {
                return Ok(SceneOutcome::Conflict {
                    candidate_id,
                    occupancy_id: *id,
                    witness,
                    onset,
                    candidate_ids,
                    exclusions: canonical_exclusions,
                    stats: budget.stats(),
                });
            }
            PairOutcome::Undetermined { reason, .. } => {
                if first_reason.is_none() {
                    first_reason = Some(reason);
                }
                unresolved_ids.push(*id);
            }
        }
    }
    if let Some(reason) = first_reason {
        return Ok(SceneOutcome::Undetermined {
            candidate_id,
            unresolved_ids,
            candidate_ids,
            exclusions: canonical_exclusions,
            reason,
            stats: budget.stats(),
        });
    }
    Ok(SceneOutcome::CertifiedClear {
        candidate_id,
        candidate_ids,
        exclusions: canonical_exclusions,
        stats: budget.stats(),
    })
}

#[allow(clippy::result_large_err)]
fn collect_candidates(
    index: &SceneIndex,
    envelope: &crate::bounds::SpatialEnvelope,
    active: &TimeWindow,
    config: &QueryConfig,
    exclusions: &[OccupancyId],
    candidate_id: OccupancyId,
    budget: &mut WorkBudget,
) -> Result<Vec<OccupancyId>, SceneOutcome> {
    let mut candidate_ids = Vec::new();
    for indexed in &index.boxes {
        budget.charge(BudgetCounter::IndexBoxVisits).map_err(|_| {
            scene_unknown(
                candidate_id,
                Vec::new(),
                candidate_ids.clone(),
                exclusions.to_vec(),
                UnknownReason::BudgetExhausted,
                budget,
            )
        })?;
        let starts_after_query = indexed
            .start
            .as_rational()
            .cmp_checked(active.end().as_rational(), &config.numeric, budget)
            .map_err(|error| {
                scene_unknown(
                    candidate_id,
                    Vec::new(),
                    candidate_ids.clone(),
                    exclusions.to_vec(),
                    scalar_unknown(error),
                    budget,
                )
            })?
            == Ordering::Greater;
        if starts_after_query {
            break;
        }
        if exclusions.binary_search(&indexed.id).is_ok() {
            continue;
        }
        let mut hit = false;
        for query_box in envelope.boxes() {
            let overlaps_time =
                timed_box_overlaps(indexed, query_box, config, budget).map_err(|error| {
                    scene_unknown(
                        candidate_id,
                        alloc::vec![indexed.id],
                        candidate_ids.clone(),
                        exclusions.to_vec(),
                        scalar_unknown(error),
                        budget,
                    )
                })?;
            if overlaps_time
                && indexed
                    .bounds
                    .intersects(query_box.bounds(), &config.numeric, budget)
                    .map_err(|error| {
                        scene_unknown(
                            candidate_id,
                            alloc::vec![indexed.id],
                            candidate_ids.clone(),
                            exclusions.to_vec(),
                            scalar_unknown(error),
                            budget,
                        )
                    })?
            {
                hit = true;
                break;
            }
        }
        if hit {
            budget
                .charge(BudgetCounter::CandidateEntries)
                .map_err(|_| {
                    scene_unknown(
                        candidate_id,
                        alloc::vec![indexed.id],
                        candidate_ids.clone(),
                        exclusions.to_vec(),
                        UnknownReason::BudgetExhausted,
                        budget,
                    )
                })?;
            if let Err(position) = candidate_ids.binary_search(&indexed.id) {
                candidate_ids.insert(position, indexed.id);
            }
        }
    }
    Ok(candidate_ids)
}

fn append_envelope_boxes(
    output: &mut Vec<IndexedBox>,
    id: OccupancyId,
    result: &EnvelopeResult,
    finite_end: &Time,
    final_segment_index: usize,
    has_tail: bool,
) -> Result<(), IndexBuildError> {
    let Some(envelope) = result.envelope() else {
        return Err(match result.reason() {
            Some(UnknownReason::BudgetExhausted) => IndexBuildError::BudgetExhausted,
            Some(UnknownReason::NumericLimit) => IndexBuildError::NumericLimit,
            _ => IndexBuildError::InvalidBounds,
        });
    };
    if result.status() == EnvelopeStatus::Indeterminate {
        return Err(IndexBuildError::InvalidBounds);
    }
    for entry in envelope.boxes() {
        let is_tail_point = has_tail
            && entry.segment_index() == final_segment_index
            && entry.time().start() == finite_end
            && entry.time().end() == finite_end;
        output.push(IndexedBox {
            id,
            start: if is_tail_point {
                finite_end.clone()
            } else {
                entry.time().start().clone()
            },
            end: if is_tail_point {
                TimeEnd::Forever
            } else {
                TimeEnd::Finite(entry.time().end().clone())
            },
            bounds: entry.bounds().clone(),
            part_index: entry.part_index(),
            segment_index: entry.segment_index(),
        });
    }
    Ok(())
}

fn timed_box_overlaps(
    indexed: &IndexedBox,
    query_box: &crate::bounds::TimedBox,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<bool, ScalarError> {
    let limits = &config.numeric;
    let query_start = query_box.time().start().as_rational();
    let query_end = query_box.time().end().as_rational();
    if query_end.cmp_checked(indexed.start.as_rational(), limits, budget)? == Ordering::Less {
        return Ok(false);
    }
    match &indexed.end {
        TimeEnd::Forever => Ok(true),
        TimeEnd::Finite(end) => {
            Ok(end.as_rational().cmp_checked(query_start, limits, budget)? != Ordering::Less)
        }
    }
}

fn scalar_unknown(error: ScalarError) -> UnknownReason {
    match error {
        ScalarError::BudgetExhausted => UnknownReason::BudgetExhausted,
        _ => UnknownReason::NumericLimit,
    }
}

fn scene_unknown(
    candidate_id: OccupancyId,
    unresolved_ids: Vec<OccupancyId>,
    candidate_ids: Vec<OccupancyId>,
    exclusions: Vec<OccupancyId>,
    reason: UnknownReason,
    budget: &WorkBudget,
) -> SceneOutcome {
    SceneOutcome::Undetermined {
        candidate_id,
        unresolved_ids,
        candidate_ids,
        exclusions,
        reason,
        stats: budget.stats(),
    }
}

fn sort_index_boxes(
    boxes: &mut Vec<IndexedBox>,
    config: &QueryConfig,
    budget: &mut WorkBudget,
) -> Result<(), IndexBuildError> {
    let len = boxes.len();
    let mut width = 1usize;
    let mut scratch = Vec::with_capacity(len);
    while width < len {
        scratch.clear();
        let mut start = 0usize;
        while start < len {
            let middle = start.saturating_add(width).min(len);
            let end = middle.saturating_add(width).min(len);
            let (mut left, mut right) = (start, middle);
            while left < middle && right < end {
                budget
                    .charge(BudgetCounter::IndexBoxVisits)
                    .map_err(|_| IndexBuildError::BudgetExhausted)?;
                let ordering = boxes[left]
                    .start
                    .as_rational()
                    .cmp_checked(boxes[right].start.as_rational(), &config.numeric, budget)
                    .map_err(|_| IndexBuildError::NumericLimit)?;
                let take_left = ordering != Ordering::Greater
                    || (ordering == Ordering::Equal
                        && (
                            boxes[left].id,
                            boxes[left].segment_index,
                            boxes[left].part_index,
                        ) <= (
                            boxes[right].id,
                            boxes[right].segment_index,
                            boxes[right].part_index,
                        ));
                if take_left {
                    scratch.push(boxes[left].clone());
                    left += 1;
                } else {
                    scratch.push(boxes[right].clone());
                    right += 1;
                }
            }
            scratch.extend(boxes[left..middle].iter().cloned());
            scratch.extend(boxes[right..end].iter().cloned());
            start = end;
        }
        core::mem::swap(boxes, &mut scratch);
        width = width.saturating_mul(2);
    }
    Ok(())
}
