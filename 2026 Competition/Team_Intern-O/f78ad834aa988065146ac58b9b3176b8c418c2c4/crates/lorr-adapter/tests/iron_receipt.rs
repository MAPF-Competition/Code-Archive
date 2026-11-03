//! iron_harvest acceptance gate for the A6 receipt generalization.
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 5. Tests"
//! (iron is the lowest-scoring map in the breakdown — 0.275 — and the
//! place where vertex-disjoint pipelines should provide the largest
//! gain),
//! `docs/lorr/runs/per_map_analysis.md` (10K agents, 25K tasks, 2.2M
//! free cells; 0 E / 0 S markers → AgentToTaskHotspot strategy
//! mandated).
//!
//! The threshold (`paths.len() >= min(50, e_count)`) mirrors the
//! orchestrator brief: with 10K unique agent starts and 64 hotspot
//! sinks, max-flow on the cell graph should saturate well past 50.
//! Under-saturation means hotspot extraction is broken or the cell
//! graph is more disconnected than expected.

use std::path::PathBuf;

use lorr_adapter::closure_receipt::{build_receipt_for_problem, replay_receipt, PipelineStrategy};
use lorr_adapter::simulator::parse::{parse_agents, parse_map, parse_tasks};
use lorr_adapter::simulator::types::Task;

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

#[test]
fn iron_harvest_receipt_acceptance() {
    let root = fixture_root();
    let map_p = root.join("iron_harvest.domain/maps/scene_mp_2p_01.map");
    let agents_p = root.join("iron_harvest.domain/agents/iron-example_10000.agents");
    let tasks_p = root.join("iron_harvest.domain/tasks/iron-example_10000.tasks");

    let grid =
        parse_map(&std::fs::read_to_string(&map_p).expect("map readable")).expect("map parses");
    let agents_i32 = parse_agents(&std::fs::read_to_string(&agents_p).expect("agents readable"))
        .expect("agents");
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

    let r = build_receipt_for_problem(&grid, Some(&agents_u32), Some(&tasks))
        .expect("iron receipt must build (agents + tasks present, grid traversable)");

    assert_eq!(r.strategy, PipelineStrategy::AgentToTaskHotspot);

    // e_count = unique agent-start cells. iron has 10K agents but
    // possibly some coincident starts; we just require it's plausibly
    // close to the team size.
    assert!(
        r.e_count > 0,
        "iron e_count (unique agent starts) must be > 0"
    );

    // The acceptance bar from the orchestrator brief: at least 50
    // vertex-disjoint pipelines must decode on a 10K-agent map. Under-
    // saturation here would suggest hotspot extraction or graph-
    // connectivity is broken.
    let want = 50usize.min(r.e_count);
    assert!(
        r.paths.len() >= want,
        "iron pipeline count {} below acceptance threshold {} (e_count={}, s_count={})",
        r.paths.len(),
        want,
        r.e_count,
        r.s_count
    );

    // Receipt must replay cleanly — every path is 4-connected,
    // obstacle-free, and ends at a traversable hotspot.
    let report = replay_receipt(&r, &grid).expect("iron replay");
    assert!(
        report.all_reached,
        "iron replay: not all paths reached their hotspot"
    );
}
