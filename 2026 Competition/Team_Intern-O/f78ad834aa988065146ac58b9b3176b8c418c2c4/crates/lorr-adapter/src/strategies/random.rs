//! Random strategy (64×64, ≈10% obstacle density).
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Per-map strategy table"
//! and `docs/lorr/runs/per_map_analysis.md` (random-400 fixture —
//! ~10% random obstacles, otherwise uniformly free).
//!
//! TODO(A6.X): with ≈10% obstacles the cell graph is essentially open
//! and the natural pipeline structure is "agent → nearest task" — a
//! smaller K (~32) is plenty, and a stronger bias weight is safe
//! because the flow graph is well-connected. Until the dedicated
//! analysis lands we fall back to the generic `AgentToTaskHotspot`
//! path with default tunings.

use crate::closure_receipt::{build_receipt_for_problem, MapClosureReceipt, ReceiptError};
use crate::simulator::types::{Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

pub struct Random;

impl Strategy for Random {
    fn kind(&self) -> MapKind {
        MapKind::Random
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // TODO(A6.X): smaller K + stronger bias weight on near-open grids.
        build_receipt_for_problem(grid, agents, tasks)
    }
}
