//! GameOrz strategy (orz900d-class game terrain, ~1491×656).
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Per-map strategy table"
//! and `docs/lorr/runs/per_map_analysis.md` (orz-1800 fixture —
//! medium-large game terrain, irregular obstacle structure).
//!
//! TODO(A6.X): terrain-aware top-K (~128) and bias weight tuning
//! similar to iron_harvest but with smaller scale. The orz maps
//! feature large open courtyards bordered by complex terrain — the
//! receipt should preferentially route through chokepoints between
//! courtyards rather than treat every task cell equally.
//! Until then, fall back to the generic `AgentToTaskHotspot` path.

use crate::closure_receipt::{build_receipt_for_problem, MapClosureReceipt, ReceiptError};
use crate::simulator::types::{Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

pub struct GameOrz;

impl Strategy for GameOrz {
    fn kind(&self) -> MapKind {
        MapKind::GameOrz
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // TODO(A6.X): terrain-aware K = ~128, courtyard-chokepoint sinks.
        build_receipt_for_problem(grid, agents, tasks)
    }
}
