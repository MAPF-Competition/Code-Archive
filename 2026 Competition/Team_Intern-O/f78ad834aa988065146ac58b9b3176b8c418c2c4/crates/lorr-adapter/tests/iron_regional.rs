//! iron_regional acceptance gate.
//!
//! per `docs/lorr/05_audit_register.md` A6.7-deepdive (regional receipt
//! supersedes K=256 single-source for iron),
//! `docs/lorr/maps/iron_harvest/02_strategy.md` (4×4 = 16 quadrants,
//! per-region Edmonds-Karp), and
//! `docs/lorr/09_questions_for_core_authors.md` Q1 (the receipt should
//! be regional, not global).
//!
//! The thresholds here mirror the orchestrator brief: 16 regions for
//! the default 4×4 partition; ≥50 agents per region for the 10K
//! fixture (10000 / 16 ≈ 625 expected, ample slack); combined path
//! count must exceed the prior 256 cap; per-region paths must be
//! vertex-disjoint within the region (cross-region overlap is the
//! documented trade-off).

use std::collections::HashSet;
use std::path::PathBuf;

use lorr_adapter::closure_receipt::PipelineStrategy;
use lorr_adapter::simulator::parse::{parse_agents, parse_map, parse_tasks};
use lorr_adapter::simulator::types::{Grid, Task};
use lorr_adapter::strategies::iron_regional::{
    build_regional_receipt, partition_grid, DEFAULT_NUM_COLS, DEFAULT_NUM_ROWS,
    DEFAULT_PER_REGION_TOP_K,
};

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

fn load_iron_fixture() -> (Grid, Vec<u32>, Vec<Task>) {
    let root = fixture_root();
    let map_p = root.join("iron_harvest.domain/maps/scene_mp_2p_01.map");
    let agents_p = root.join("iron_harvest.domain/agents/iron-example_10000.agents");
    let tasks_p = root.join("iron_harvest.domain/tasks/iron-example_10000.tasks");

    let grid =
        parse_map(&std::fs::read_to_string(&map_p).expect("map readable")).expect("map parses");
    let agents_i32 = parse_agents(&std::fs::read_to_string(&agents_p).expect("agents readable"))
        .expect("agents parse");
    let agents_u32: Vec<u32> = agents_i32
        .into_iter()
        .filter(|&i| i >= 0)
        .map(|i| i as u32)
        .collect();
    let tasks_v = parse_tasks(&std::fs::read_to_string(&tasks_p).expect("tasks readable"))
        .expect("tasks parse");
    let tasks: Vec<Task> = tasks_v
        .into_iter()
        .enumerate()
        .map(|(i, locations)| Task {
            task_id: i as i32,
            locations,
            idx_next_loc: 0,
            t_revealed: 0,
            t_completed: None,
            agent_assigned: None,
        })
        .collect();

    (grid, agents_u32, tasks)
}

#[test]
fn iron_regional_partition_returns_16_blocks() {
    let (grid, _agents, _tasks) = load_iron_fixture();
    let regions = partition_grid(&grid, DEFAULT_NUM_ROWS, DEFAULT_NUM_COLS);
    assert_eq!(
        regions.len(),
        DEFAULT_NUM_ROWS * DEFAULT_NUM_COLS,
        "default 4×4 partition should yield 16 regions"
    );
    // Region ids are dense 0..16.
    let ids: HashSet<usize> = regions.iter().map(|r| r.id).collect();
    assert_eq!(ids.len(), 16, "region ids must be unique");
    for id in 0..16 {
        assert!(ids.contains(&id), "missing region id {}", id);
    }
}

#[test]
fn iron_regional_each_region_has_at_least_50_agents() {
    let (grid, agents, _tasks) = load_iron_fixture();
    let regions = partition_grid(&grid, DEFAULT_NUM_ROWS, DEFAULT_NUM_COLS);
    let cols = grid.cols as usize;

    // Build the same lookup the regional builder uses: cell -> region id.
    let n_cells = (grid.rows as usize) * cols;
    let mut lookup = vec![-1i32; n_cells];
    for region in &regions {
        for &cell in &region.cells {
            lookup[cell as usize] = region.id as i32;
        }
    }

    let mut counts = vec![0usize; regions.len()];
    let mut seen: HashSet<u32> = HashSet::new();
    for &loc in &agents {
        if !seen.insert(loc) {
            continue;
        }
        let idx = loc as usize;
        if idx >= n_cells {
            continue;
        }
        let rid = lookup[idx];
        if rid < 0 {
            continue;
        }
        counts[rid as usize] += 1;
    }

    // 10000 agents / 16 regions ≈ 625 average; >=50 is a comfortable
    // floor that guarantees every region contributes meaningfully.
    for (id, &c) in counts.iter().enumerate() {
        assert!(
            c >= 50,
            "region {} has only {} agents (expected >= 50 on the 10K fixture)",
            id,
            c
        );
    }
}

#[test]
fn iron_regional_combined_path_count_exceeds_256() {
    let (grid, agents, tasks) = load_iron_fixture();
    let receipt = build_regional_receipt(
        &grid,
        &agents,
        &tasks,
        DEFAULT_NUM_ROWS,
        DEFAULT_NUM_COLS,
        DEFAULT_PER_REGION_TOP_K,
    )
    .expect("regional receipt must build for the 10K fixture");

    assert_eq!(receipt.strategy, PipelineStrategy::AgentToTaskHotspot);
    assert!(
        receipt.paths.len() > 256,
        "regional path count {} should exceed the prior K=256 cap (per A6.7-deepdive)",
        receipt.paths.len()
    );

    // The combined upper-bound `e_count` must equal the sum of
    // per-region source-cell cardinalities and must be at least the
    // path count (every path consumes one source).
    assert!(
        receipt.upper_cut.e_count >= receipt.paths.len(),
        "upper_cut.e_count {} must be >= paths.len() {}",
        receipt.upper_cut.e_count,
        receipt.paths.len()
    );
}

#[test]
fn iron_regional_paths_are_disjoint_within_each_region() {
    // Cross-region paths can share cells (documented trade-off in
    // iron_regional.rs's module comment); within a region, the
    // Edmonds-Karp unit-capacity guarantee preserves vertex-disjointness.
    //
    // We verify this by binning each path by the region of its
    // start-cell (the path's source) and asserting that within each
    // bin the union of interior cells is exactly the sum of path
    // lengths (no shared cells).
    let (grid, agents, tasks) = load_iron_fixture();
    let regions = partition_grid(&grid, DEFAULT_NUM_ROWS, DEFAULT_NUM_COLS);
    let n_cells = (grid.rows as usize) * (grid.cols as usize);
    let mut lookup = vec![-1i32; n_cells];
    for region in &regions {
        for &cell in &region.cells {
            lookup[cell as usize] = region.id as i32;
        }
    }

    let receipt = build_regional_receipt(
        &grid,
        &agents,
        &tasks,
        DEFAULT_NUM_ROWS,
        DEFAULT_NUM_COLS,
        DEFAULT_PER_REGION_TOP_K,
    )
    .expect("regional receipt must build");

    // Bin paths by their source-cell region.
    let mut paths_per_region: std::collections::HashMap<i32, Vec<&Vec<u32>>> =
        std::collections::HashMap::new();
    for path in &receipt.paths {
        if let Some(&start) = path.first() {
            let rid = lookup[start as usize];
            paths_per_region.entry(rid).or_default().push(path);
        }
    }

    for (rid, region_paths) in paths_per_region.iter() {
        let mut total_cells = 0usize;
        let mut union: HashSet<u32> = HashSet::new();
        for p in region_paths {
            total_cells += p.len();
            for &c in p.iter() {
                union.insert(c);
            }
        }
        assert_eq!(
            union.len(),
            total_cells,
            "region {} has {} paths whose total cell count {} does not match the union size {} (within-region disjointness violated)",
            rid,
            region_paths.len(),
            total_cells,
            union.len()
        );
    }
}

#[test]
fn iron_regional_makespan_bound_is_per_region_max() {
    // The combined receipt's `makespan_bound` is defined as the
    // maximum over per-region makespan bounds (per the iron_regional
    // module doc). Equivalently, it equals the longest single path
    // length in the combined receipt.
    let (grid, agents, tasks) = load_iron_fixture();
    let receipt = build_regional_receipt(
        &grid,
        &agents,
        &tasks,
        DEFAULT_NUM_ROWS,
        DEFAULT_NUM_COLS,
        DEFAULT_PER_REGION_TOP_K,
    )
    .expect("regional receipt must build");

    let longest_path = receipt
        .paths
        .iter()
        .map(|p| p.len() as u32)
        .max()
        .unwrap_or(0);
    assert_eq!(
        receipt.makespan_bound, longest_path,
        "combined makespan_bound must equal the longest single path"
    );
    assert!(
        receipt.makespan_bound > 0,
        "makespan_bound must be positive when paths exist"
    );
}
