//! City strategy (256×256 road-network maps, e.g. Boston_0_256).
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Per-map strategy table"
//! and `docs/lorr/runs/per_map_analysis.md` (bos-600 fixture — long
//! straights + crossroads, road-network signature).
//!
//! TODO(A6.X): road-network betweenness — sinks should be the
//! high-betweenness intersections (graph-theoretic centrality on the
//! cell graph), not just the most-frequent first-errand cells. The
//! current hotspot ranking under-counts the structural value of
//! crossroads that no single task lands on but every path crosses.
//! Until then, fall back to the generic `AgentToTaskHotspot` path.

use crate::closure_receipt::{build_receipt_for_problem, MapClosureReceipt, ReceiptError};
use crate::simulator::types::{Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

pub struct City;

impl Strategy for City {
    fn kind(&self) -> MapKind {
        MapKind::City
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // TODO(A6.X): betweenness-biased hotspot ranking on the road graph.
        build_receipt_for_problem(grid, agents, tasks)
    }
}
