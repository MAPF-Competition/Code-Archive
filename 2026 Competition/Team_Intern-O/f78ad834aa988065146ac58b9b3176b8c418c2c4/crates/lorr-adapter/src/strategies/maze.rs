//! Maze strategy (32×32 narrow-corridor maps).
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Per-map strategy table"
//! and `docs/lorr/runs/per_map_analysis.md` (maze-A: 40 unique agent
//! starts, narrow corridors with single-tile width).
//!
//! Maze fixtures have very few unique agent starts (40 in maze-A) but
//! tight corridor topology. Pipeline structure is forced — there's only
//! one path through any narrow corridor, so the receipt is mostly
//! redundant with PIBT's local resolution. We:
//!
//! 1. Cap top-K aggressively at `min(|agents|, 32)` so the hotspot ranking
//!    doesn't pull sinks into far-away dead-ends.
//! 2. Set the scheduler bias weight LOW (0.5) — let PIBT do the corridor
//!    resolution work; the receipt is a hint, not a directive.

use crate::closure_receipt::{
    extract_pipeline_endpoints, finalise_receipt_with_endpoints, MapClosureReceipt,
    PipelineStrategy, ReceiptError,
};
use crate::simulator::types::{Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

pub struct Maze;

impl Maze {
    /// Cap top-K at `min(|agents|, 32)`. With <32 agent-starts the
    /// hotspot set must be small to avoid ranking distant cells.
    fn effective_top_k(agents: Option<&[u32]>) -> usize {
        let agent_count = agents.map(|a| a.len()).unwrap_or(0);
        agent_count.clamp(1, 32)
    }
}

impl Strategy for Maze {
    fn kind(&self) -> MapKind {
        MapKind::Maze
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        let k = Maze::effective_top_k(agents);
        let (strategy, sources, sinks) = extract_pipeline_endpoints(grid, agents, tasks, k)?;
        debug_assert_eq!(strategy, PipelineStrategy::AgentToTaskHotspot);
        finalise_receipt_with_endpoints(grid, b"", &sources, &sinks, strategy)
    }

    /// Default to 32; the actual cap is computed dynamically against the
    /// agent count via `effective_top_k`.
    fn top_k_hotspots(&self) -> usize {
        32
    }

    /// Weak bias — corridor topology is already deterministic; PIBT
    /// already resolves it well.
    fn scheduler_bias_weight(&self) -> f32 {
        0.5
    }
}
