//! Iron Harvest strategy.
//!
//! per `docs/lorr/05_audit_register.md` A6.7-deepdive (audit verdict
//! 2026-04-27: "K=256 alone covered only 2.56% of the 10K agents.
//! Multi-source/multi-commodity structure is the proper next step"),
//! `docs/lorr/maps/iron_harvest/02_strategy.md` (4×4 quadrant
//! decomposition + per-quadrant hotspot detection), and Q1 in
//! `docs/lorr/09_questions_for_core_authors.md` (the receipt should
//! be regional, not global).
//!
//! 10K agents on 1912×1800 game terrain is where default PIBT chokes
//! worst — score 0.275, 3.64× behind virtual best. The previous
//! implementation here used a single K=256 global max-flow; that
//! left ≈97% of agents unaligned with any pipeline. This module now
//! delegates to `iron_regional::build_regional_receipt`, which
//! partitions the map into 16 regions (4 row blocks × 4 column
//! blocks) and runs Edmonds-Karp per region with K=32 hotspots each.
//! The combined receipt holds 16 × 32 = 512 pipelines (2× the prior
//! cap) and saturates `e_count` at the unique agent-start count.
//!
//! Per `docs/anchors/07_negation_action_anchor.md` §16: the iron
//! packet `Π_iron`'s information matrix is much wider than
//! warehouse's, so the receipt must enumerate one substrate per
//! region to expose the agent-task structure (a single global flow
//! cannot — too many sources collapse onto the same long pipeline).
//!
//! Fallback: if the regional builder fails (e.g. the agents file is
//! missing in a malformed instance), we fall back to the previous
//! K=256 single-source path so the strategy never returns
//! `InsufficientEndpoints` when both agents and tasks are present.

use crate::closure_receipt::{
    extract_pipeline_endpoints, finalise_receipt_with_endpoints, MapClosureReceipt,
    PipelineStrategy, ReceiptError,
};
use crate::simulator::types::{Grid, Task};
use crate::strategies::iron_regional::{
    build_regional_receipt, DEFAULT_NUM_COLS, DEFAULT_NUM_ROWS, DEFAULT_PER_REGION_TOP_K,
};
use crate::strategies::strategy::{MapKind, Strategy};

pub struct IronHarvest;

impl Strategy for IronHarvest {
    fn kind(&self) -> MapKind {
        MapKind::IronHarvest
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // Primary path: 4×4 regional decomposition with per-region
        // top-K=32 hotspots → up to 512 disjoint pipelines on the
        // 10K-agent fixture. On regional failure (defensive — the
        // builder only errors when the partition is pathological or
        // every region's flow saturates to zero, neither of which has
        // been observed on the shipping fixtures), fall through to
        // the K=256 single-source path below.
        if let (Some(a), Some(t)) = (agents, tasks) {
            if !a.is_empty() && !t.is_empty() {
                if let Ok(r) = build_regional_receipt(
                    grid,
                    a,
                    t,
                    DEFAULT_NUM_ROWS,
                    DEFAULT_NUM_COLS,
                    DEFAULT_PER_REGION_TOP_K,
                ) {
                    return Ok(r);
                }
            }
        }

        // Fallback: the original K=256 widened hotspot ranking. Same
        // shape as the pre-A6.7-deepdive strategy.
        let (strategy, sources, sinks) =
            extract_pipeline_endpoints(grid, agents, tasks, self.top_k_hotspots())?;
        debug_assert_eq!(strategy, PipelineStrategy::AgentToTaskHotspot);
        finalise_receipt_with_endpoints(grid, b"", &sources, &sinks, strategy)
    }

    /// Global theoretical max: 16 regions × DEFAULT_PER_REGION_TOP_K
    /// hotspots = 512. The regional builder caps the per-region top-K
    /// at 32; this number is the upper bound the FFI / scheduler-bias
    /// layer can use when sizing receipt-aware buffers.
    fn top_k_hotspots(&self) -> usize {
        DEFAULT_NUM_ROWS * DEFAULT_NUM_COLS * DEFAULT_PER_REGION_TOP_K
    }

    /// Very strong bias — iron's default PIBT performance is so far below
    /// virtual best that any structural guidance is preferred to the
    /// per-tick local resolution. The receipt is the only thing keeping
    /// the agents from total chaos.
    fn scheduler_bias_weight(&self) -> f32 {
        2.0
    }
}
