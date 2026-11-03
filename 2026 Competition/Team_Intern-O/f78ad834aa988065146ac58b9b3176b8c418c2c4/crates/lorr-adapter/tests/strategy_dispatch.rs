//! Per-map strategy dispatch acceptance gate.
//!
//! per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 6. Strategy
//! registry tests": the registry must classify each LoRR fixture into
//! the right `MapKind` from grid+agents+tasks shape alone (no filename
//! hints), and the high-priority strategies must produce the
//! tuning-specified receipt path counts.
//!
//! Acceptance:
//! - warehouse_long_corridor_large.map → MapKind::Warehouse, |paths| ==
//!   |E| == 352.
//! - scene_mp_2p_01.map → MapKind::IronHarvest, |paths| > 64 (we widened
//!   K from 64 to 256, so the receipt should pull more pipelines than
//!   the previous default).
//! - maze-32-32-2.map → MapKind::Maze.

use std::path::PathBuf;

use lorr_adapter::closure_receipt::PipelineStrategy;
use lorr_adapter::simulator::parse::{parse_agents, parse_map, parse_tasks};
use lorr_adapter::simulator::types::Task;
use lorr_adapter::strategies::{build_receipt_via_strategy, detect_map_kind, MapKind};

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

fn read_str(p: &PathBuf) -> String {
    std::fs::read_to_string(p).unwrap_or_else(|e| panic!("read {:?} failed: {}", p, e))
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

fn load_problem(map_rel: &str, agents_rel: &str, tasks_rel: &str) -> (Vec<u32>, Vec<Task>, String) {
    let root = fixture_root();
    let map_str = read_str(&root.join(map_rel));
    let agents_i32 =
        parse_agents(&read_str(&root.join(agents_rel))).expect("agents file must parse");
    let agents_u32: Vec<u32> = agents_i32
        .into_iter()
        .filter(|&i| i >= 0)
        .map(|i| i as u32)
        .collect();
    let tasks =
        task_objects(parse_tasks(&read_str(&root.join(tasks_rel))).expect("tasks file must parse"));
    (agents_u32, tasks, map_str)
}

#[test]
fn detect_warehouse_from_e_s_markers() {
    let (agents, tasks, map_str) = load_problem(
        "warehouse.domain/maps/warehouse_long_corridor_large.map",
        "warehouse.domain/agents/fulfill-example_2500.agents",
        "warehouse.domain/tasks/fulfill-example_2500.tasks",
    );
    let grid = parse_map(&map_str).expect("warehouse map parses");
    let kind = detect_map_kind(&grid, Some(&agents), Some(&tasks));
    assert_eq!(
        kind,
        MapKind::Warehouse,
        "E/S markers must force the Warehouse classification"
    );
}

#[test]
fn detect_iron_from_size() {
    // We don't need agents/tasks for the size check, but pass empty
    // slices to mimic the FFI call shape.
    let map_str = read_str(&fixture_root().join("iron_harvest.domain/maps/scene_mp_2p_01.map"));
    let grid = parse_map(&map_str).expect("iron map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::IronHarvest,
        "1800x1912 game terrain must classify as IronHarvest"
    );
}

#[test]
fn detect_maze_from_size() {
    let map_str = read_str(&fixture_root().join("maze.domain/maps/maze-32-32-2.map"));
    let grid = parse_map(&map_str).expect("maze map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::Maze,
        "32x32 maze must classify as Maze (size signature)"
    );
}

#[test]
fn detect_room_from_density() {
    let map_str = read_str(&fixture_root().join("room.domain/maps/room-64-64-16.map"));
    let grid = parse_map(&map_str).expect("room map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::Room,
        "64x64 with high obstacle density must classify as Room"
    );
}

#[test]
fn detect_random_from_density() {
    let map_str = read_str(&fixture_root().join("random.domain/maps/random-64-64-10.map"));
    let grid = parse_map(&map_str).expect("random map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::Random,
        "64x64 with 10% obstacles must classify as Random"
    );
}

#[test]
fn detect_city_from_size() {
    let map_str = read_str(&fixture_root().join("city.domain/maps/Boston_0_256.map"));
    let grid = parse_map(&map_str).expect("city map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::City,
        "256x256 road-network must classify as City"
    );
}

#[test]
fn detect_game_orz_from_size() {
    let map_str = read_str(&fixture_root().join("game.domain/maps/orz900d.map"));
    let grid = parse_map(&map_str).expect("orz map parses");
    let kind = detect_map_kind(&grid, None, None);
    assert_eq!(
        kind,
        MapKind::GameOrz,
        "1491x656 game terrain must classify as GameOrz"
    );
}

#[test]
fn warehouse_strategy_returns_352() {
    // Regression: warehouse must still emit |E| = 352 vertex-disjoint
    // pipelines under the strategy dispatch path.
    let map_str =
        read_str(&fixture_root().join("warehouse.domain/maps/warehouse_long_corridor_large.map"));
    let grid = parse_map(&map_str).expect("warehouse map parses");
    let r = build_receipt_via_strategy(&grid, None, None).expect("warehouse receipt builds");
    assert_eq!(r.strategy, PipelineStrategy::EmitterToService);
    assert_eq!(r.e_count, 352, "warehouse |E| regression");
    assert_eq!(
        r.paths.len(),
        352,
        "warehouse strategy must keep emitting 352 paths under dispatch"
    );
}

#[test]
fn iron_strategy_returns_more_pipelines() {
    // Iron with the K=256 widening should produce strictly more than
    // the previous default of 64 vertex-disjoint pipelines (acceptance
    // threshold per orchestrator brief).
    let (agents, tasks, map_str) = load_problem(
        "iron_harvest.domain/maps/scene_mp_2p_01.map",
        "iron_harvest.domain/agents/iron-example_10000.agents",
        "iron_harvest.domain/tasks/iron-example_10000.tasks",
    );
    let grid = parse_map(&map_str).expect("iron map parses");
    let r = build_receipt_via_strategy(&grid, Some(&agents), Some(&tasks))
        .expect("iron receipt builds");
    assert_eq!(r.strategy, PipelineStrategy::AgentToTaskHotspot);
    // Empirically: K=256 → 256 paths against 10K agent starts + 256
    // hotspot sinks (the flow saturates at min(|sinks|, |sources|)).
    // Was 64 paths under the previous default K.
    assert!(
        r.paths.len() > 64,
        "iron K=256 strategy must emit > 64 pipelines (got {})",
        r.paths.len()
    );
    assert!(
        r.paths.len() >= 200,
        "iron K=256 strategy should saturate near 256 paths (got {})",
        r.paths.len()
    );
}
