//! Per-domain acceptance gate for the A6 receipt generalization.
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 5. Tests",
//! `docs/lorr/runs/per_map_analysis.md` (the per-map dossier — every
//! non-warehouse fixture is classified as `AgentToTaskHotspot`),
//! `docs/anchors/02_engg_anchor.md` §11 (adapter contract — receipt is
//! a function of `Σ_Π`).
//!
//! For every non-warehouse fixture we:
//!   1. Parse `.map` + `.agents` + `.tasks`.
//!   2. Build the receipt via `build_receipt_for_problem`.
//!   3. Assert the strategy is `AgentToTaskHotspot` and `paths.len() > 0`.
//!   4. Assert all paths are vertex-disjoint, 4-connected, obstacle-free.
//!   5. Run `replay_receipt` and assert ReplayPASS (`all_reached`).
//!
//! Acceptance: zero panics across all six non-warehouse fixtures.

use std::collections::HashSet;
use std::path::PathBuf;

use lorr_adapter::closure_receipt::{build_receipt_for_problem, replay_receipt, PipelineStrategy};
use lorr_adapter::simulator::parse::{parse_agents, parse_map, parse_tasks};
use lorr_adapter::simulator::types::{CellKind, Task};

/// Every non-warehouse instance we ship under `example_problems/`.
/// Listed here explicitly so a missing file is a hard test failure
/// rather than silent skip.
fn non_warehouse_fixtures() -> Vec<(&'static str, &'static str, &'static str, &'static str)> {
    // (label, map_rel, agents_rel, tasks_rel)
    vec![
        (
            "city/bos-600",
            "city.domain/maps/Boston_0_256.map",
            "city.domain/agents/bos-example_600.agents",
            "city.domain/tasks/bos-example_600.tasks",
        ),
        (
            "game/orz-1800",
            "game.domain/maps/orz900d.map",
            "game.domain/agents/orz-example_1800.agents",
            "game.domain/tasks/orz-example_1800.tasks",
        ),
        (
            "maze/maze-40",
            "maze.domain/maps/maze-32-32-2.map",
            "maze.domain/agents/maze-example_40.agents",
            "maze.domain/tasks/maze-example_40.tasks",
        ),
        (
            "random/rand-400",
            "random.domain/maps/random-64-64-10.map",
            "random.domain/agents/random-example_400.agents",
            "random.domain/tasks/random-example_400.tasks",
        ),
        (
            "room/room-150",
            "room.domain/maps/room-64-64-16.map",
            "room.domain/agents/room-example_250.agents",
            "room.domain/tasks/room-example_250.tasks",
        ),
        // iron_harvest is covered separately by tests/iron_receipt.rs
        // because of its specific 10K-agent acceptance threshold.
    ]
}

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

fn read_str(p: &PathBuf) -> String {
    std::fs::read_to_string(p).unwrap_or_else(|e| panic!("failed to read {:?}: {}", p, e))
}

fn task_objects(locs_v: Vec<Vec<i32>>) -> Vec<Task> {
    locs_v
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
        .collect()
}

#[test]
fn non_warehouse_receipts_build_and_replay() {
    let root = fixture_root();
    for (label, map_rel, agents_rel, tasks_rel) in non_warehouse_fixtures() {
        let map_p = root.join(map_rel);
        let agents_p = root.join(agents_rel);
        let tasks_p = root.join(tasks_rel);

        let grid = parse_map(&read_str(&map_p)).expect("map parses");
        let agents_i32 = parse_agents(&read_str(&agents_p)).expect("agents parse");
        let agents_u32: Vec<u32> = agents_i32
            .into_iter()
            .filter(|&i| i >= 0)
            .map(|i| i as u32)
            .collect();
        let tasks = task_objects(parse_tasks(&read_str(&tasks_p)).expect("tasks parse"));

        let receipt = build_receipt_for_problem(&grid, Some(&agents_u32), Some(&tasks))
            .unwrap_or_else(|e| panic!("[{}] receipt build failed: {:?}", label, e));

        // Strategy is the agent-to-hotspot path (no E/S markers).
        assert_eq!(
            receipt.strategy,
            PipelineStrategy::AgentToTaskHotspot,
            "[{}] expected AgentToTaskHotspot",
            label
        );
        assert!(
            !receipt.paths.is_empty(),
            "[{}] receipt produced 0 paths — flow graph problem",
            label
        );

        // Vertex-disjointness across all paths.
        let mut all: HashSet<u32> = HashSet::new();
        for (i, path) in receipt.paths.iter().enumerate() {
            let unique: HashSet<u32> = path.iter().copied().collect();
            assert_eq!(
                unique.len(),
                path.len(),
                "[{}] path {} has duplicate cells",
                label,
                i
            );
            for &c in path {
                assert!(
                    all.insert(c),
                    "[{}] cell {} appears in two paths (vertex-disjointness violated)",
                    label,
                    c
                );
            }
        }

        // 4-connected steps + no obstacles.
        let cols = grid.cols as i32;
        for (i, path) in receipt.paths.iter().enumerate() {
            for &cell in path {
                let kind = grid.cell_at(cell as i32).expect("path within grid");
                assert!(
                    !matches!(kind, CellKind::Obstacle),
                    "[{}] path {} enters obstacle cell {}",
                    label,
                    i,
                    cell
                );
            }
            for w in path.windows(2) {
                let (a, b) = (w[0] as i32, w[1] as i32);
                let dr = (b / cols) - (a / cols);
                let dc = (b % cols) - (a % cols);
                assert_eq!(
                    dr.abs() + dc.abs(),
                    1,
                    "[{}] path {} step {}->{} is not 4-connected",
                    label,
                    i,
                    a,
                    b
                );
            }
        }

        // Replay must accept (no E/S endpoint requirement under
        // AgentToTaskHotspot — replay_receipt enforces traversable
        // endpoints + per-step 4-connectivity + engine::tick advance).
        let report = replay_receipt(&receipt, &grid)
            .unwrap_or_else(|e| panic!("[{}] replay failed: {:?}", label, e));
        assert!(
            report.all_reached,
            "[{}] not all receipt paths reached their hotspot under replay",
            label
        );

        // Sanity: e_count counts unique agent-start sources, s_count
        // counts hotspot sinks; both > 0 by construction.
        assert!(receipt.e_count > 0, "[{}] e_count must be > 0", label);
        assert!(receipt.s_count > 0, "[{}] s_count must be > 0", label);
        assert_eq!(
            receipt.upper_cut.e_count, receipt.e_count,
            "[{}] pigeon-hole cut must match source count",
            label
        );
    }
}

#[test]
fn no_agents_no_tasks_returns_insufficient_on_non_warehouse() {
    // Sanity: a non-warehouse grid without agents/tasks fails the strategy
    // classifier — the receipt is structurally undefined and the FFI must
    // see the error so it can fall back to default greedy.
    let m = "type octile\nheight 3\nwidth 3\nmap\n...\n...\n...\n";
    let g = parse_map(m).unwrap();
    let err = build_receipt_for_problem(&g, None, None).unwrap_err();
    assert_eq!(
        err,
        lorr_adapter::closure_receipt::ReceiptError::InsufficientEndpoints
    );
}

#[test]
fn empty_agents_returns_insufficient() {
    let m = "type octile\nheight 3\nwidth 3\nmap\n...\n...\n...\n";
    let g = parse_map(m).unwrap();
    let agents: Vec<u32> = Vec::new();
    let tasks: Vec<Task> = vec![Task {
        task_id: 0,
        locations: vec![4],
        idx_next_loc: 0,
        t_revealed: 0,
        t_completed: None,
        agent_assigned: None,
    }];
    let err = build_receipt_for_problem(&g, Some(&agents), Some(&tasks)).unwrap_err();
    assert_eq!(
        err,
        lorr_adapter::closure_receipt::ReceiptError::InsufficientEndpoints
    );
}

#[test]
fn agent_to_hotspot_tiny_grid() {
    // 5x5 fully open grid; 2 agents at distinct cells; tasks share a
    // hotspot. Expect 2 vertex-disjoint paths from agents to the hotspot.
    let m = "type octile\nheight 5\nwidth 5\nmap\n.....\n.....\n.....\n.....\n.....\n";
    let g = parse_map(m).unwrap();
    let agents: Vec<u32> = vec![0, 4]; // (0,0) and (0,4)
    let tasks: Vec<Task> = (0..3)
        .map(|i| Task {
            task_id: i,
            locations: vec![22], // (4,2) — central bottom-row hotspot
            idx_next_loc: 0,
            t_revealed: 0,
            t_completed: None,
            agent_assigned: None,
        })
        .collect();
    let r = build_receipt_for_problem(&g, Some(&agents), Some(&tasks)).unwrap();
    assert_eq!(r.strategy, PipelineStrategy::AgentToTaskHotspot);
    // 2 unique agent-start sources, 1 hotspot sink → flow can be at most
    // min(2, 1) = 1.
    assert_eq!(r.s_count, 1);
    assert_eq!(r.e_count, 2);
    assert!(r.paths.len() <= 1, "vertex-split constrains flow to 1");
    let report = replay_receipt(&r, &g).unwrap();
    assert!(report.all_reached);
}
