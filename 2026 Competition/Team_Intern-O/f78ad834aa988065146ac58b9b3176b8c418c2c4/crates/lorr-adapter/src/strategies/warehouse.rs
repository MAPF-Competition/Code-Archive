//! Warehouse / fulfillment strategy.
//!
//! per `docs/anchors/06_physics_information_matrix.md` §X.3 — verified
//! `|E| = 352` on `warehouse_long_corridor_large.map`. Use E/S markers as
//! pipeline endpoints; `top_K = usize::MAX` (no clamp — every emitter is
//! a structural pipeline source).
//!
//! per `docs/lorr/05_audit_register.md` A6 (per-map receipt
//! generalization) §"Per-map strategy table": warehouse is the canonical
//! `EmitterToService` packet — pipelines are exact, scheduler bias is
//! strong (1.5×).

use crate::closure_receipt::{
    build_receipt_for_problem_with_map_bytes, MapClosureReceipt, ReceiptError,
};
use crate::simulator::types::{Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

/// The warehouse strategy unit struct. The implementation just calls
/// the existing dual-strategy builder — for a grid with E/S markers
/// `extract_pipeline_endpoints` always picks the `EmitterToService`
/// branch, which is exactly what we want.
pub struct Warehouse;

impl Strategy for Warehouse {
    fn kind(&self) -> MapKind {
        MapKind::Warehouse
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // E/S markers force the `EmitterToService` strategy in the
        // existing extractor. We pass agents/tasks through anyway so a
        // future hybrid strategy (e.g. weight emitters by reachable task
        // hotspots) is a one-line change.
        build_receipt_for_problem_with_map_bytes(grid, agents, tasks, b"")
    }

    /// No clamp — every emitter is a structural pipeline source. The
    /// `EmitterToService` extractor ignores `top_K` (it's a flag for the
    /// hotspot path), but we report `usize::MAX` here so callers reading
    /// the trait know the warehouse strategy is uncapped.
    fn top_k_hotspots(&self) -> usize {
        usize::MAX
    }

    /// Strong bias — for warehouse, the receipt's E→S pipelines are the
    /// exact constructive witness for the throughput upper bound.
    fn scheduler_bias_weight(&self) -> f32 {
        1.5
    }
}
