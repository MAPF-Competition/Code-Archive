//! Room strategy (room-64-64-16: 4×4 grid of 16 rooms with doorways).
//!
//! per `docs/anchors/07_negation_action_anchor.md` §16-§17 (each map is
//! its own information-matrix packet `Π_map`; the goal-relevant atoms
//! for room are `agent_in_room`, `traverse_doorway`, and the per-room
//! pickup atoms),
//! `docs/lorr/maps/room/01_anchor_application.md` §"Information matrix"
//! (block-banded rank-1 sum: 16 diagonal room blocks + ~24-32 off-
//! diagonal doorway-coupling blocks),
//! `docs/lorr/maps/room/02_strategy.md` §"Receipt construction"
//! (doorway-aware receipt: sources = agent starts inside rooms, sinks
//! = doorway cells), and
//! `docs/lorr/maps/room/00_overview.md` §"Topology" (room-64-64-16 IS
//! specifically a 4×4 grid of 16 rooms — that fact is a property of
//! the map and is allowed to be hardcoded here per the orchestrator
//! brief; the doorway *positions* are detected from the .map bytes).
//!
//! ## Detection algorithm
//!
//! 1. **Wall rows/cols.** For a 64×64 room map the dividing wall rows
//!    are {16, 32, 48} and the dividing wall cols are {16, 32, 48}.
//!    The map's exterior boundary (row 0, row 63, col 0, col 63) is
//!    treated separately — it is not a divider between rooms.
//! 2. **Room interiors.** Block (rr, rc) ∈ {0..4}² occupies the cell
//!    rectangle `[rr*16+1 .. rr*16+15] × [rc*16+1 .. rc*16+15]` (the
//!    15×15 block strictly inside the surrounding walls). The set of
//!    `interior_cells` is the subset that is `Empty` (traversable) in
//!    the parsed grid.
//! 3. **Doorways.** A doorway is a free (`.`) cell on an *interior*
//!    dividing wall. There are two flavours:
//!    - Horizontal doorway between block (rr, rc) and block (rr+1, rc):
//!      a free cell at row `(rr+1)*16` within col span
//!      `[rc*16 .. rc*16+15]`.
//!    - Vertical doorway between block (rr, rc) and block (rr, rc+1):
//!      a free cell at col `(rc+1)*16` within row span
//!      `[rr*16 .. rr*16+15]`.
//!
//!    Per `docs/lorr/maps/room/00_overview.md`, the expected count for
//!    `room-64-64-16.map` is in the 24-32 range.
//!
//! Detection is a structural check — if the map does NOT match the
//! 4×4 16-room shape (e.g. wall rows/cols don't carry enough
//! obstacles), `detect_rooms` returns `None` and the `Strategy` impl
//! falls back to the generic `AgentToTaskHotspot` path so the FFI
//! never gets stuck.
//!
//! ## Receipt
//!
//! Sinks = ALL doorway cells; emitters = unique agent-start cells
//! filtered to traversable cells inside some room. Per
//! `docs/lorr/maps/room/01_anchor_application.md` §"Receipt shape" the
//! pigeon-hole upper cut is `|doorways|` (every cross-room transit
//! must occupy a doorway cell at some tick). The flow saturates near
//! `min(|sources|, |sinks|)` ≈ |doorways|.

use crate::closure_receipt::{
    build_receipt_for_problem, finalise_receipt_with_endpoints, MapClosureReceipt,
    PipelineStrategy, ReceiptError,
};
use crate::simulator::types::{CellKind, Grid, Task};
use crate::strategies::strategy::{MapKind, Strategy};

/// Number of room blocks along one axis for the canonical
/// `room-64-64-16.map`. Per `docs/lorr/maps/room/00_overview.md`:
/// 4×4 = 16 rooms.
pub const ROOMS_PER_AXIS: usize = 4;
/// Side length of one room block (including its surrounding wall
/// cells). The canonical layout has wall rows at multiples of
/// `ROOM_SIDE` (= 16).
pub const ROOM_SIDE: usize = 16;
/// Total room count for the canonical layout.
pub const NUM_ROOMS: usize = ROOMS_PER_AXIS * ROOMS_PER_AXIS;
/// Minimum fraction of wall cells that must be present on a candidate
/// dividing row/col for the 4×4 detection to succeed. Empirically, on
/// `room-64-64-16.map` each interior dividing row/col has ~50+ obstacles
/// out of 64 cells (≥ 75%). On the random map (random-64-64-10.map) the
/// same rows have ~3 obstacles out of 64. A 0.50 threshold cleanly
/// separates the two without being brittle.
pub const ROOM_DIVIDER_OBSTACLE_FRACTION: f32 = 0.50;

/// One room block of the 4×4 layout.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RoomBlock {
    /// Linear room id in `0..NUM_ROOMS`. Row-major: `id = rr*4 + rc`.
    pub id: usize,
    /// Top-left cell of the room rectangle (the wall corner). Useful
    /// for slicing into the grid.
    pub origin: (u32, u32),
    /// Free cells strictly inside the room (excludes the surrounding
    /// wall cells and any internal obstacles). Linearised cell ids
    /// (`row * cols + col`), sorted ascending so binary search works.
    pub interior_cells: Vec<u32>,
}

/// One doorway between two adjacent room blocks.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Doorway {
    /// The single free cell on the dividing wall (linearised).
    pub cell: u32,
    /// Room id of the side with smaller (rr, rc). Always `< to_room`.
    pub from_room: usize,
    /// Room id of the side with larger (rr, rc).
    pub to_room: usize,
}

/// Detect the 4×4 room partition + doorways for a `room-64-64-16`-style
/// grid. Returns `None` if the grid does not match the canonical shape:
/// - dimensions must be exactly `(ROOMS_PER_AXIS * ROOM_SIDE)` square,
/// - each interior dividing row/col must carry at least
///   `ROOM_DIVIDER_OBSTACLE_FRACTION` obstacle density.
///
/// The 4×4 partition is hardcoded because it is a *property of the map
/// family* (per `docs/lorr/maps/room/00_overview.md` — `room-64-64-16`
/// is by definition 16 rooms in a 4×4 arrangement). The doorway
/// *positions* are detected from the .map bytes and not hardcoded.
pub fn detect_rooms(grid: &Grid) -> Option<(Vec<RoomBlock>, Vec<Doorway>)> {
    let expected_side = (ROOMS_PER_AXIS * ROOM_SIDE) as u32;
    if grid.rows != expected_side || grid.cols != expected_side {
        return None;
    }
    let cols = grid.cols as i32;

    // Verify the 4×4 divider signature: rows {16, 32, 48} and cols
    // {16, 32, 48} must each carry sufficient obstacles. We refuse to
    // build a doorway-aware receipt if the map doesn't look like a
    // room layout — the caller falls back to the generic strategy.
    let threshold_row = ((grid.cols as f32) * ROOM_DIVIDER_OBSTACLE_FRACTION) as usize;
    for rr in 1..ROOMS_PER_AXIS {
        let row = (rr * ROOM_SIDE) as i32;
        let mut obstacles = 0usize;
        for c in 0..cols {
            if matches!(grid.cell_at(row * cols + c), Some(CellKind::Obstacle)) {
                obstacles += 1;
            }
        }
        if obstacles < threshold_row {
            return None;
        }
    }
    let threshold_col = ((grid.rows as f32) * ROOM_DIVIDER_OBSTACLE_FRACTION) as usize;
    for rc in 1..ROOMS_PER_AXIS {
        let col = (rc * ROOM_SIDE) as i32;
        let mut obstacles = 0usize;
        for r in 0..(grid.rows as i32) {
            if matches!(grid.cell_at(r * cols + col), Some(CellKind::Obstacle)) {
                obstacles += 1;
            }
        }
        if obstacles < threshold_col {
            return None;
        }
    }

    // Build rooms. Block (rr, rc) interior is the open rectangle
    // (rr*16+1 .. rr*16+16) × (rc*16+1 .. rc*16+16) — i.e. the 15×15
    // strictly-interior block excluding the four surrounding walls.
    let mut rooms: Vec<RoomBlock> = Vec::with_capacity(NUM_ROOMS);
    for rr in 0..ROOMS_PER_AXIS {
        for rc in 0..ROOMS_PER_AXIS {
            let row_lo = (rr * ROOM_SIDE) as i32 + 1;
            let row_hi = ((rr + 1) * ROOM_SIDE) as i32; // exclusive
            let col_lo = (rc * ROOM_SIDE) as i32 + 1;
            let col_hi = ((rc + 1) * ROOM_SIDE) as i32; // exclusive
            let mut interior: Vec<u32> = Vec::new();
            for r in row_lo..row_hi {
                for c in col_lo..col_hi {
                    let idx = r * cols + c;
                    if let Some(k) = grid.cell_at(idx) {
                        if k.is_traversable() {
                            interior.push(idx as u32);
                        }
                    }
                }
            }
            // Sorted by construction (row-major scan), but make the
            // contract explicit so callers can `binary_search`.
            interior.sort_unstable();
            rooms.push(RoomBlock {
                id: rr * ROOMS_PER_AXIS + rc,
                origin: ((rr * ROOM_SIDE) as u32, (rc * ROOM_SIDE) as u32),
                interior_cells: interior,
            });
        }
    }

    // Build doorways. We scan the *interior* dividing walls only —
    // wall rows {16, 32, 48} and wall cols {16, 32, 48}. The map's
    // outermost rows/cols (0 and 63) are treated as boundary, not as
    // doorway hosts (they don't connect two rooms — they connect a
    // room to "outside the grid", which has no rooms).
    //
    // For a horizontal divider at row R = rr*ROOM_SIDE (rr ∈ 1..4),
    // doorways within col span [rc*16 .. rc*16+15] (rc ∈ 0..4) connect
    // block (rr-1, rc) to block (rr, rc).
    let mut doorways: Vec<Doorway> = Vec::new();
    for rr in 1..ROOMS_PER_AXIS {
        let row = (rr * ROOM_SIDE) as i32;
        for rc in 0..ROOMS_PER_AXIS {
            let col_lo = (rc * ROOM_SIDE) as i32;
            let col_hi = ((rc + 1) * ROOM_SIDE) as i32; // exclusive
            for c in col_lo..col_hi {
                let idx = row * cols + c;
                if let Some(k) = grid.cell_at(idx) {
                    if k.is_traversable() {
                        // The pillar cells at corners (col multiple of
                        // ROOM_SIDE) sit at the intersection of a
                        // horizontal and vertical wall. If they are
                        // free we attribute them to the horizontal
                        // divider only (so vertical-divider scan below
                        // skips them) to avoid double-counting.
                        let from_id = (rr - 1) * ROOMS_PER_AXIS + rc;
                        let to_id = rr * ROOMS_PER_AXIS + rc;
                        doorways.push(Doorway {
                            cell: idx as u32,
                            from_room: from_id,
                            to_room: to_id,
                        });
                    }
                }
            }
        }
    }
    // For a vertical divider at col C = rc*ROOM_SIDE (rc ∈ 1..4),
    // doorways within row span [rr*16 .. rr*16+15] (rr ∈ 0..4) connect
    // block (rr, rc-1) to block (rr, rc). Skip cells on horizontal
    // divider rows to avoid double-counting the corner intersections.
    let horizontal_rows: std::collections::HashSet<i32> = (1..ROOMS_PER_AXIS)
        .map(|rr| (rr * ROOM_SIDE) as i32)
        .collect();
    for rc in 1..ROOMS_PER_AXIS {
        let col = (rc * ROOM_SIDE) as i32;
        for rr in 0..ROOMS_PER_AXIS {
            let row_lo = (rr * ROOM_SIDE) as i32;
            let row_hi = ((rr + 1) * ROOM_SIDE) as i32; // exclusive
            for r in row_lo..row_hi {
                if horizontal_rows.contains(&r) {
                    continue;
                }
                let idx = r * cols + col;
                if let Some(k) = grid.cell_at(idx) {
                    if k.is_traversable() {
                        let from_id = rr * ROOMS_PER_AXIS + (rc - 1);
                        let to_id = rr * ROOMS_PER_AXIS + rc;
                        doorways.push(Doorway {
                            cell: idx as u32,
                            from_room: from_id,
                            to_room: to_id,
                        });
                    }
                }
            }
        }
    }

    // Sanity: a healthy room map produces at least one doorway. If we
    // somehow detected zero we fall back.
    if doorways.is_empty() {
        return None;
    }
    Some((rooms, doorways))
}

/// Look up which room id (if any) contains cell `loc`. Returns `None`
/// if the cell sits on a dividing wall (non-interior) or is outside the
/// 4×4 partition.
pub fn room_of(rooms: &[RoomBlock], loc: u32) -> Option<usize> {
    for room in rooms {
        if room.interior_cells.binary_search(&loc).is_ok() {
            return Some(room.id);
        }
    }
    None
}

/// The room-strategy unit struct dispatched from
/// `strategies::build_receipt_via_strategy` when the grid is classified
/// as `MapKind::Room`.
pub struct Room;

impl Strategy for Room {
    fn kind(&self) -> MapKind {
        MapKind::Room
    }

    fn build_receipt(
        &self,
        grid: &Grid,
        agents: Option<&[u32]>,
        tasks: Option<&[Task]>,
    ) -> Result<MapClosureReceipt, ReceiptError> {
        // Detect the 4×4 layout. If the map doesn't match, fall back
        // to the generic dual-strategy builder so the FFI still gets a
        // valid receipt (per the orchestrator brief: graceful fall-
        // through is mandatory).
        let Some((rooms, doorways)) = detect_rooms(grid) else {
            return build_receipt_for_problem(grid, agents, tasks);
        };

        // Sources: unique agent-start cells filtered to free cells
        // that lie strictly INSIDE some room (the doorway-aware
        // receipt only flows from "in a room" to "at a doorway").
        // If no agent slice was given we cannot build the doorway-
        // aware receipt — fall back.
        let agent_slice = match agents {
            Some(a) if !a.is_empty() => a,
            _ => return build_receipt_for_problem(grid, agents, tasks),
        };
        let mut seen = std::collections::HashSet::new();
        let mut sources: Vec<u32> = Vec::new();
        for &loc in agent_slice {
            if !seen.insert(loc) {
                continue;
            }
            // Must be traversable + interior to some room. Agents
            // already on a doorway cell are skipped (a cell cannot be
            // both source and sink in the flow graph).
            if grid
                .cell_at(loc as i32)
                .map(|k| k.is_traversable())
                .unwrap_or(false)
                && room_of(&rooms, loc).is_some()
            {
                sources.push(loc);
            }
        }
        if sources.is_empty() {
            return build_receipt_for_problem(grid, agents, tasks);
        }

        // Sinks = ALL doorway cells (the room dossier prescribes
        // doorway cells as the constructive `Σ_Π` sinks).
        let sinks: Vec<u32> = doorways.iter().map(|d| d.cell).collect();
        if sinks.is_empty() {
            return build_receipt_for_problem(grid, agents, tasks);
        }

        finalise_receipt_with_endpoints(
            grid,
            b"",
            &sources,
            &sinks,
            PipelineStrategy::AgentToTaskHotspot,
        )
    }

    /// Reported as the canonical doorway cap per
    /// `docs/lorr/maps/room/02_strategy.md` §"Tuning constants" — the
    /// builder itself uses the doorway count as the actual sink-set
    /// size, not this value.
    fn top_k_hotspots(&self) -> usize {
        32
    }

    /// Medium-strong scheduler bias — doorways are the only structural
    /// chokepoint, but intra-room movement is unconstrained so the
    /// receipt isn't exact like warehouse's pipelines. Per
    /// `docs/lorr/maps/room/02_strategy.md` §"Tuning constants".
    fn scheduler_bias_weight(&self) -> f32 {
        1.2
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulator::parse::parse_map;

    fn open_64x64() -> Grid {
        let mut s = String::from("type octile\nheight 64\nwidth 64\nmap\n");
        for _ in 0..64 {
            s.push_str(&".".repeat(64));
            s.push('\n');
        }
        parse_map(&s).unwrap()
    }

    #[test]
    fn rejects_non_64x64() {
        let mut s = String::from("type octile\nheight 32\nwidth 32\nmap\n");
        for _ in 0..32 {
            s.push_str(&".".repeat(32));
            s.push('\n');
        }
        let g = parse_map(&s).unwrap();
        assert!(detect_rooms(&g).is_none());
    }

    #[test]
    fn rejects_open_grid_no_dividers() {
        let g = open_64x64();
        assert!(
            detect_rooms(&g).is_none(),
            "fully open 64x64 has no dividers and must not be classified as room"
        );
    }
}
