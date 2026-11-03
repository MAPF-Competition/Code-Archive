//! Regional receipt construction for Iron Harvest.
//!
//! per `docs/lorr/maps/iron_harvest/02_strategy.md` (Quadrant
//! decomposition + per-quadrant hotspot detection),
//! `docs/lorr/09_questions_for_core_authors.md` Q1 (the receipt should
//! be regional, not global), and
//! `docs/lorr/05_audit_register.md` A6.7-deepdive (audit verdict
//! 2026-04-27: "K=256 alone covered only 2.56% of the 10K agents.
//! Multi-source/multi-commodity structure is the proper next step").
//!
//! Also per `docs/anchors/07_negation_action_anchor.md` §16 (each map is
//! its own information-matrix packet `Π_map`; the iron packet's matrix
//! is wide enough that a single source/sink set cannot expose the
//! agent-task structure — partition the map and decode one substrate
//! per region) and `docs/anchors/02_engg_anchor.md` §11 (adapters are
//! permitted, and recommended at scale, to specialise substrate
//! construction).
//!
//! ## Why regional
//!
//! 10K agents on a 1912×1800 grid (≈3.4M cells, ~2.2M traversable)
//! cannot be served by a single global K=256 max-flow: empirically only
//! ~2.56% of agents end up on a pipeline lane. Edmonds-Karp on the full
//! cell graph also wastes flow paths on long cross-map walks that no
//! agent will ever follow.
//!
//! Block-partitioning the bounding box of free cells into a small
//! number of rectangular regions, then running the existing
//! `extract_pipeline_endpoints` + Edmonds-Karp per region, gives:
//!
//! - far higher path counts (each region contributes its own disjoint
//!   family — the union easily exceeds the single-global K=256 cap),
//! - shorter, more locally-relevant pipelines (agents are matched to
//!   hotspots in their own region rather than across the map),
//! - amortised Edmonds-Karp work (smaller graphs per region).
//!
//! ## Disjointness trade-off
//!
//! Within a region, paths are vertex-disjoint by Edmonds-Karp's
//! unit-capacity guarantee (per `closure_receipt::max_flow_disjoint_paths`).
//! **Across regions**, paths are NOT guaranteed disjoint: cells lying
//! on a region boundary, or cells reachable by paths in two regions
//! whose source/sink sets happen to lead through them, can appear in
//! more than one path. Two factors mitigate this in practice:
//!
//! 1. Sources and sinks for region R live entirely inside R (we only
//!    consider agents whose start-cell falls in R, and tasks whose
//!    first-errand cell falls in R), so most paths stay locally
//!    contained.
//! 2. The C++ scheduler / executor still runs per-tick collision
//!    checks; the receipt is an upper-bound capacity claim plus a
//!    bias signal, not a hard reservation.
//!
//! This is a deliberate relaxation of the global vertex-disjointness
//! invariant in exchange for materially higher coverage (per
//! Q1 in `docs/lorr/09_questions_for_core_authors.md`: "the receipt
//! should be regional, not global"). Document it in the audit register
//! when wiring downstream callers.

use std::collections::{HashMap, HashSet};

use crate::closure_receipt::{
    extract_pipeline_endpoints, finalise_receipt_with_endpoints, MapClosureReceipt, PigeonHoleCut,
    PipelineStrategy, ReceiptError,
};
use crate::simulator::types::{Grid, Task};

// ---------------------------------------------------------------------------
// Tuning constants — see `docs/lorr/maps/iron_harvest/02_strategy.md`
// ---------------------------------------------------------------------------

/// Default partition shape for Iron Harvest: 4 row blocks × 4 column
/// blocks = 16 regions of ≈478×450 cells each (per
/// `docs/lorr/maps/iron_harvest/02_strategy.md` §"Receipt construction"
/// step 1). The strategy module passes this through to
/// `build_regional_receipt`; the constants are exposed so downstream
/// bias / planner code can reproduce the partition deterministically.
pub const DEFAULT_NUM_ROWS: usize = 4;
pub const DEFAULT_NUM_COLS: usize = 4;

/// Default per-region top-K hotspot cap. 16 regions × 32 hotspots = 512
/// global hotspot cells, comfortably above the prior single-global
/// K=256 ceiling (per the audit verdict in
/// `docs/lorr/05_audit_register.md` A6.7-deepdive: "K=256 alone covered
/// only 2.56% of the 10K agents").
pub const DEFAULT_PER_REGION_TOP_K: usize = 32;

/// Skip regions whose free-cell count is below this threshold. Avoids
/// degenerate corner regions where the grid has been carved out by
/// obstacles and no useful pipeline can decode.
pub const MIN_REGION_FREE_CELLS: usize = 50;

// ---------------------------------------------------------------------------
// Region representation
// ---------------------------------------------------------------------------

/// One partition cell of the Iron Harvest grid. `cells` lists the
/// linearised (`row*cols + col`) indices of every traversable cell
/// belonging to this region; obstacles are excluded so the count is
/// directly the "free cell" count used by `MIN_REGION_FREE_CELLS`.
///
/// `agents` and `task_hotspots` are the unique agent-start cells and
/// the top-K most-frequent first-errand cells **restricted to this
/// region**. They feed straight into
/// `closure_receipt::extract_pipeline_endpoints` for the per-region
/// Edmonds-Karp solve.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Region {
    /// Region id, row-major (`row_block * num_cols + col_block`).
    pub id: usize,
    /// Linearised indices (`row*cols + col`) of traversable cells in
    /// this region.
    pub cells: Vec<u32>,
    /// Unique agent-start cells whose location falls inside this
    /// region.
    pub agents: Vec<u32>,
    /// Top-K most-frequent first-errand cells inside this region.
    pub task_hotspots: Vec<u32>,
}

// ---------------------------------------------------------------------------
// partition_grid — block partition of traversable cells
// ---------------------------------------------------------------------------

/// Partition the grid into `num_rows × num_cols` rectangular blocks
/// over the **bounding box of free cells**. Returns one `Region` per
/// block (id = `row_block * num_cols + col_block`); regions with no
/// traversable cells are still emitted with empty `cells` so the index
/// math is stable for downstream callers.
///
/// per `docs/lorr/maps/iron_harvest/02_strategy.md` §"Receipt
/// construction" step 1 (Quadrant decomposition).
///
/// Note: `agents` and `task_hotspots` on the returned `Region`s are
/// always empty — `partition_grid` only knows about cells.
/// `build_regional_receipt` is responsible for populating those fields
/// after restricting the agent and task slices to each region.
pub fn partition_grid(grid: &Grid, num_rows: usize, num_cols: usize) -> Vec<Region> {
    assert!(num_rows >= 1, "num_rows must be >= 1");
    assert!(num_cols >= 1, "num_cols must be >= 1");

    let rows = grid.rows as usize;
    let cols = grid.cols as usize;

    // Bounding box of free cells. We could partition over the whole
    // grid, but bounding-box-based partitioning produces more balanced
    // block sizes when the map's traversable region is offset (a
    // common pattern for game terrain with a frame of obstacles).
    let mut min_r: usize = rows;
    let mut max_r: usize = 0;
    let mut min_c: usize = cols;
    let mut max_c: usize = 0;
    let mut any_free = false;
    for r in 0..rows {
        for c in 0..cols {
            let idx = r * cols + c;
            if !grid.cells[idx].is_traversable() {
                continue;
            }
            any_free = true;
            if r < min_r {
                min_r = r;
            }
            if r > max_r {
                max_r = r;
            }
            if c < min_c {
                min_c = c;
            }
            if c > max_c {
                max_c = c;
            }
        }
    }
    if !any_free {
        return (0..num_rows * num_cols)
            .map(|id| Region {
                id,
                cells: Vec::new(),
                agents: Vec::new(),
                task_hotspots: Vec::new(),
            })
            .collect();
    }

    // Inclusive bounding box dimensions.
    let bb_rows = max_r - min_r + 1;
    let bb_cols = max_c - min_c + 1;

    // Block sizes (ceil-div so the last block absorbs the remainder).
    let block_rows = bb_rows.div_ceil(num_rows).max(1);
    let block_cols = bb_cols.div_ceil(num_cols).max(1);

    let mut regions: Vec<Region> = (0..num_rows * num_cols)
        .map(|id| Region {
            id,
            cells: Vec::new(),
            agents: Vec::new(),
            task_hotspots: Vec::new(),
        })
        .collect();

    for r in min_r..=max_r {
        for c in min_c..=max_c {
            let idx = r * cols + c;
            if !grid.cells[idx].is_traversable() {
                continue;
            }
            let row_block = ((r - min_r) / block_rows).min(num_rows - 1);
            let col_block = ((c - min_c) / block_cols).min(num_cols - 1);
            let region_id = row_block * num_cols + col_block;
            regions[region_id].cells.push(idx as u32);
        }
    }

    regions
}

// ---------------------------------------------------------------------------
// Region lookup helper — used to bin agents and task hotspots
// ---------------------------------------------------------------------------

/// Map from cell linearised index → region id, for the partition
/// produced by `partition_grid` with the same `(num_rows, num_cols)`.
///
/// Returns a flat `Vec<i32>` of length `grid.rows * grid.cols`; cells
/// not in any region (out-of-bounds-box obstacles) get value `-1`.
fn build_region_lookup(grid: &Grid, regions: &[Region]) -> Vec<i32> {
    let n_cells = (grid.rows as usize) * (grid.cols as usize);
    let mut lookup = vec![-1i32; n_cells];
    for region in regions {
        for &cell in &region.cells {
            lookup[cell as usize] = region.id as i32;
        }
    }
    lookup
}

// ---------------------------------------------------------------------------
// build_regional_receipt — per-region Edmonds-Karp + union
// ---------------------------------------------------------------------------

/// Build per-region receipts then union them into a single global
/// `MapClosureReceipt`.
///
/// Algorithm:
///
/// 1. `partition_grid(grid, num_rows, num_cols)` → 16 regions (default).
/// 2. For each region with `>= MIN_REGION_FREE_CELLS` traversable
///    cells: restrict `agents` to those whose start cell is in the
///    region, and restrict `tasks` to those whose first-errand cell
///    is in the region.
/// 3. Call `extract_pipeline_endpoints(grid, region_agents,
///    region_tasks, per_region_top_k)` and then
///    `finalise_receipt_with_endpoints` — this reuses the existing
///    Edmonds-Karp + post-saturation decode (per
///    `closure_receipt::max_flow_disjoint_paths`). The flow runs on
///    the FULL cell graph; only the source/sink sets are restricted
///    to the region. This is intentional: a region's path may dip
///    briefly into a neighbour region to route around an obstacle,
///    but its endpoints are guaranteed to be inside the region.
/// 4. Combine: `paths = ∪ regional.paths`,
///    `e_count = Σ regional.e_count`,
///    `s_count = Σ regional.s_count`,
///    `makespan_bound = max regional.makespan_bound`,
///    `upper_cut.e_count = Σ regional.upper_cut.e_count`,
///    `strategy = AgentToTaskHotspot`.
///
/// The combined `upper_cut` is the **map-wide pigeon-hole cut**: the
/// sum of regional source-cardinalities is the global upper bound on
/// simultaneously active pipelines under the regional decomposition
/// (per `docs/anchors/06_physics_information_matrix.md` §X.3:
/// "pigeon-hole `|E|` cut"; the regional `|E|` are disjoint by
/// construction since each agent has exactly one start cell, so the
/// sum is a valid bound).
///
/// `upper_cut.map_hash` is left as the all-zero hash; callers that
/// need content-addressing should patch it via
/// `strategies::build_receipt_via_strategy_with_map_bytes` (already
/// done by the FFI integration path).
///
/// per `docs/lorr/maps/iron_harvest/02_strategy.md` §"Receipt
/// construction" steps 2–6, `docs/lorr/09_questions_for_core_authors.md`
/// Q1, `docs/lorr/05_audit_register.md` A6.7-deepdive.
pub fn build_regional_receipt(
    grid: &Grid,
    agents: &[u32],
    tasks: &[Task],
    num_rows: usize,
    num_cols: usize,
    per_region_top_k: usize,
) -> Result<MapClosureReceipt, ReceiptError> {
    if agents.is_empty() {
        return Err(ReceiptError::InsufficientEndpoints);
    }
    if tasks.is_empty() {
        return Err(ReceiptError::InsufficientEndpoints);
    }

    let regions = partition_grid(grid, num_rows, num_cols);
    let lookup = build_region_lookup(grid, &regions);

    // Bin agent starts into regions. Defensive: an agent whose start
    // cell is an obstacle (malformed instance) lands in `lookup == -1`
    // and is dropped.
    let n_cells = lookup.len();
    let mut agents_per_region: HashMap<usize, Vec<u32>> = HashMap::new();
    let mut seen_global: HashSet<u32> = HashSet::new();
    for &loc in agents {
        let idx = loc as usize;
        if idx >= n_cells {
            continue;
        }
        if !seen_global.insert(loc) {
            continue;
        }
        let region_id = lookup[idx];
        if region_id < 0 {
            continue;
        }
        agents_per_region
            .entry(region_id as usize)
            .or_default()
            .push(loc);
    }

    // Bin tasks into regions by their FIRST errand cell — the same
    // criterion `extract_pipeline_endpoints` uses globally. Tasks with
    // an empty location list, a negative first-errand, or an
    // out-of-grid first-errand are dropped (consistent with the global
    // hotspot extractor in `closure_receipt`).
    let mut tasks_per_region: HashMap<usize, Vec<Task>> = HashMap::new();
    for task in tasks {
        let Some(&first) = task.locations.first() else {
            continue;
        };
        if first < 0 {
            continue;
        }
        let idx = first as usize;
        if idx >= n_cells {
            continue;
        }
        let region_id = lookup[idx];
        if region_id < 0 {
            continue;
        }
        tasks_per_region
            .entry(region_id as usize)
            .or_default()
            .push(task.clone());
    }

    // Per-region Edmonds-Karp. Skip regions with too few free cells,
    // or with no agents or no tasks. We accumulate successful regional
    // receipts; if NO region produces a single path, surface
    // `InsufficientEndpoints` so the strategy layer can fall back.
    let mut combined_paths: Vec<Vec<u32>> = Vec::new();
    let mut combined_e_count: usize = 0;
    let mut combined_s_count: usize = 0;
    let mut combined_makespan: u32 = 0;

    for region in &regions {
        if region.cells.len() < MIN_REGION_FREE_CELLS {
            continue;
        }
        let region_agents = match agents_per_region.get(&region.id) {
            Some(v) if !v.is_empty() => v.as_slice(),
            _ => continue,
        };
        let region_tasks = match tasks_per_region.get(&region.id) {
            Some(v) if !v.is_empty() => v.as_slice(),
            _ => continue,
        };

        // Use the existing endpoint extractor; clamp `per_region_top_k`
        // to the region's source count so we don't over-request.
        let cap = per_region_top_k.max(1);
        let (strategy, sources, sinks) =
            match extract_pipeline_endpoints(grid, Some(region_agents), Some(region_tasks), cap) {
                Ok(triple) => triple,
                Err(_) => continue,
            };
        debug_assert_eq!(strategy, PipelineStrategy::AgentToTaskHotspot);

        let receipt = match finalise_receipt_with_endpoints(grid, b"", &sources, &sinks, strategy) {
            Ok(r) => r,
            Err(_) => continue,
        };

        combined_e_count += receipt.e_count;
        combined_s_count += receipt.s_count;
        if receipt.makespan_bound > combined_makespan {
            combined_makespan = receipt.makespan_bound;
        }
        combined_paths.extend(receipt.paths);
    }

    if combined_paths.is_empty() {
        return Err(ReceiptError::FlowBelowMinEs {
            flow: 0,
            min_es: combined_e_count.min(combined_s_count),
        });
    }

    Ok(MapClosureReceipt {
        paths: combined_paths,
        e_count: combined_e_count,
        s_count: combined_s_count,
        makespan_bound: combined_makespan,
        upper_cut: PigeonHoleCut {
            e_count: combined_e_count,
            map_hash: [0u8; 32],
        },
        strategy: PipelineStrategy::AgentToTaskHotspot,
    })
}

// ---------------------------------------------------------------------------
// Module-local tests (full iron_regional acceptance gate lives in
// tests/iron_regional.rs)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulator::parse::parse_map;

    #[test]
    fn partition_returns_requested_count() {
        // 8x8 free grid, partitioned 2x2 → 4 regions, each with 16
        // cells.
        let m = "type octile\nheight 8\nwidth 8\nmap\n\
                 ........\n........\n........\n........\n\
                 ........\n........\n........\n........\n";
        let g = parse_map(m).unwrap();
        let regions = partition_grid(&g, 2, 2);
        assert_eq!(regions.len(), 4);
        for r in &regions {
            assert_eq!(r.cells.len(), 16);
        }
    }

    #[test]
    fn partition_handles_all_obstacle_grid() {
        let m = "type octile\nheight 4\nwidth 4\nmap\n\
                 @@@@\n@@@@\n@@@@\n@@@@\n";
        let g = parse_map(m).unwrap();
        let regions = partition_grid(&g, 2, 2);
        assert_eq!(regions.len(), 4);
        for r in &regions {
            assert!(r.cells.is_empty());
        }
    }

    #[test]
    fn build_regional_empty_agents_errors() {
        let m = "type octile\nheight 4\nwidth 4\nmap\n....\n....\n....\n....\n";
        let g = parse_map(m).unwrap();
        let err = build_regional_receipt(&g, &[], &[], 2, 2, 4).unwrap_err();
        assert_eq!(err, ReceiptError::InsufficientEndpoints);
    }
}
