//! Acceptance gate for the room (`MapKind::Room`) strategy.
//!
//! per `docs/lorr/05_audit_register.md` A6.2 (per-map receipt
//! generalization — room layout),
//! `docs/lorr/maps/room/00_overview.md` (16 rooms, 4×4 layout, ~24-32
//! doorways),
//! `docs/lorr/maps/room/02_strategy.md` §"Receipt construction".
//!
//! Acceptance:
//! - `detect_rooms` on `room-64-64-16.map` returns 16 rooms.
//! - Doorway count for the canonical map is in the documented 24-32
//!   range.
//! - Receipt for room-example_250 produces ≥ |doorways| paths and every
//!   path ends at a doorway cell.
//! - Strategy falls back gracefully on a non-room (maze) input.

use std::path::PathBuf;

use lorr_adapter::closure_receipt::PipelineStrategy;
use lorr_adapter::simulator::parse::{parse_agents, parse_map, parse_tasks};
use lorr_adapter::simulator::types::{Grid, Task};
use lorr_adapter::strategies::room::{detect_rooms, Room, NUM_ROOMS};
use lorr_adapter::strategies::Strategy;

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

fn load_room_grid() -> Grid {
    let map_str = read_str(&fixture_root().join("room.domain/maps/room-64-64-16.map"));
    parse_map(&map_str).expect("room map must parse")
}

fn load_room_problem() -> (Vec<u32>, Vec<Task>, Grid) {
    let root = fixture_root();
    let agents_i32 = parse_agents(&read_str(
        &root.join("room.domain/agents/room-example_250.agents"),
    ))
    .expect("agents file must parse");
    let agents_u32: Vec<u32> = agents_i32
        .into_iter()
        .filter(|&i| i >= 0)
        .map(|i| i as u32)
        .collect();
    let tasks = task_objects(
        parse_tasks(&read_str(
            &root.join("room.domain/tasks/room-example_250.tasks"),
        ))
        .expect("tasks file must parse"),
    );
    (agents_u32, tasks, load_room_grid())
}

#[test]
fn room_detect_returns_16_rooms() {
    let grid = load_room_grid();
    let (rooms, _doorways) = detect_rooms(&grid).expect("room map must classify as Room");
    assert_eq!(
        rooms.len(),
        NUM_ROOMS,
        "room-64-64-16 must decompose into 16 rooms"
    );
    for (idx, room) in rooms.iter().enumerate() {
        assert_eq!(room.id, idx, "room ids must be row-major contiguous");
        assert!(
            !room.interior_cells.is_empty(),
            "room {} has zero interior cells",
            idx
        );
    }
}

#[test]
fn room_doorway_count_is_24_to_32() {
    // Per `docs/lorr/maps/room/00_overview.md`: doorway count for the
    // canonical room-64-64-16.map sits in the 24-32 range.
    let grid = load_room_grid();
    let (_, doorways) = detect_rooms(&grid).expect("room map must classify as Room");
    let n = doorways.len();
    assert!(
        (24..=32).contains(&n),
        "doorway count {} not in documented 24-32 range",
        n
    );
    // Every doorway must connect two distinct adjacent rooms.
    for d in &doorways {
        assert!(d.from_room < d.to_room, "from_room must be < to_room");
        assert!(d.to_room < NUM_ROOMS, "to_room id out of range");
    }
    // Every doorway cell must be unique (no double-counting).
    let mut seen = std::collections::HashSet::new();
    for d in &doorways {
        assert!(
            seen.insert(d.cell),
            "doorway cell {} double-counted",
            d.cell
        );
    }
}

#[test]
fn room_interiors_are_disjoint_and_traversable() {
    let grid = load_room_grid();
    let (rooms, _) = detect_rooms(&grid).expect("room map must classify as Room");
    let mut all = std::collections::HashSet::new();
    for room in &rooms {
        for &c in &room.interior_cells {
            assert!(all.insert(c), "cell {} appears in two room interiors", c);
            let kind = grid.cell_at(c as i32).expect("interior cell within grid");
            assert!(
                kind.is_traversable(),
                "room interior cell {} is an obstacle",
                c
            );
        }
    }
}

#[test]
fn room_detect_rejects_non_room_map() {
    // Maze map (32×32) does not match the 4×4 room signature; a fully
    // open 64×64 grid likewise lacks the divider obstacles. Both must
    // be rejected so the `Strategy` impl can fall back gracefully.
    let root = fixture_root();
    let maze = parse_map(&read_str(&root.join("maze.domain/maps/maze-32-32-2.map")))
        .expect("maze map parses");
    assert!(
        detect_rooms(&maze).is_none(),
        "32x32 maze must not be classified as a 4×4 room layout"
    );
}

#[test]
fn room_receipt_path_count_at_least_24() {
    let (agents, tasks, grid) = load_room_problem();
    let (_, doorways) = detect_rooms(&grid).expect("room map must classify as Room");
    let receipt = Room
        .build_receipt(&grid, Some(&agents), Some(&tasks))
        .expect("room receipt must build");
    assert_eq!(
        receipt.strategy,
        PipelineStrategy::AgentToTaskHotspot,
        "room strategy uses the agent-to-hotspot pipeline shape"
    );
    assert!(
        receipt.paths.len() >= doorways.len(),
        "expected ≥ {} paths (one per doorway), got {}",
        doorways.len(),
        receipt.paths.len()
    );
    // pigeon-hole upper bound for the room receipt is the number of
    // unique agent-start sources (per `closure_receipt::finalise_receipt`).
    assert!(
        receipt.upper_cut.e_count >= doorways.len(),
        "upper_cut.e_count {} smaller than doorway count {}",
        receipt.upper_cut.e_count,
        doorways.len()
    );
}

#[test]
fn room_each_path_passes_through_at_least_one_doorway() {
    // Per `docs/lorr/maps/room/02_strategy.md` "every transit involves
    // at least one doorway". Sinks for the room receipt are exactly
    // doorway cells, so every path's terminal cell is a doorway, which
    // implies the path visits at least one doorway cell.
    let (agents, tasks, grid) = load_room_problem();
    let (_, doorways) = detect_rooms(&grid).expect("room map must classify as Room");
    let doorway_cells: std::collections::HashSet<u32> = doorways.iter().map(|d| d.cell).collect();

    let receipt = Room
        .build_receipt(&grid, Some(&agents), Some(&tasks))
        .expect("room receipt must build");
    for (i, path) in receipt.paths.iter().enumerate() {
        // Endpoint check: the terminal cell is a doorway.
        let &end = path.last().expect("path is non-empty");
        assert!(
            doorway_cells.contains(&end),
            "path {} ends at cell {} which is not a doorway",
            i,
            end
        );
        // Path-membership check: at least one cell on the path is a
        // doorway (trivially satisfied by the endpoint, but making
        // the invariant explicit for any future builder change).
        let visits_doorway = path.iter().any(|c| doorway_cells.contains(c));
        assert!(
            visits_doorway,
            "path {} (start={}, end={}) does not visit a doorway",
            i,
            path.first().copied().unwrap_or(u32::MAX),
            end
        );
    }
}

#[test]
fn room_strategy_falls_back_on_non_room_map() {
    // Maze map (32×32) does not match the 4×4 room signature; the
    // strategy must detect the mismatch and fall back to the generic
    // dual-strategy builder rather than panic.
    let root = fixture_root();
    let grid = parse_map(&read_str(&root.join("maze.domain/maps/maze-32-32-2.map")))
        .expect("maze map parses");
    let agents_i32 = parse_agents(&read_str(
        &root.join("maze.domain/agents/maze-example_40.agents"),
    ))
    .expect("agents parse");
    let agents_u32: Vec<u32> = agents_i32
        .into_iter()
        .filter(|&i| i >= 0)
        .map(|i| i as u32)
        .collect();
    let tasks = task_objects(
        parse_tasks(&read_str(
            &root.join("maze.domain/tasks/maze-example_40.tasks"),
        ))
        .expect("tasks parse"),
    );

    // The strategy must produce a valid receipt by falling through to
    // the AgentToTaskHotspot path — not an InsufficientEndpoints error.
    let receipt = Room
        .build_receipt(&grid, Some(&agents_u32), Some(&tasks))
        .expect("room strategy must fall back to a valid receipt on non-room maps");
    assert_eq!(
        receipt.strategy,
        PipelineStrategy::AgentToTaskHotspot,
        "fallback receipt is the generic agent-to-hotspot path"
    );
    assert!(
        !receipt.paths.is_empty(),
        "fallback receipt must produce at least one path"
    );
}
