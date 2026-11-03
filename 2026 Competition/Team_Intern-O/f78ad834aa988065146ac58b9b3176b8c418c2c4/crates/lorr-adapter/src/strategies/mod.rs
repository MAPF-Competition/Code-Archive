//! Per-map strategies for closure-receipt construction and scheduler bias.
//!
//! per `docs/anchors/07_negation_action_anchor.md` §16: each map is its own
//! packet `Π_map`; this module dispatches receipt construction (and, in
//! the next session, scheduler bias) to the strategy specialised for the
//! detected map type.
//!
//! per `docs/lorr/05_audit_register.md` A6 (per-map receipt
//! generalization) §"Deliverables / 6. Strategy registry": the registry
//! is the single dispatch point so the FFI never has to hard-code a
//! per-domain branch.
//!
//! ## Detection heuristics
//!
//! Detection runs against `(Grid, Option<&[u32]> agents, Option<&[Task]>
//! tasks)`. We key on shape only — never on filenames, never on caller-
//! supplied hints — so a third party can re-derive the dispatch from
//! `(.map, .agents, .tasks)` alone (per CLAUDE.md §4 #6: byte-stable
//! receipts).
//!
//! 1. `≥1 E` AND `≥1 S` → `Warehouse` (warehouse / fulfillment domain).
//! 2. `rows*cols ≥ 1_000_000` AND no E/S → `IronHarvest` (only iron's
//!    1800×1912 = 3.4M crosses this bar in the LoRR fixture set).
//! 3. `rows*cols ≥ 500_000` AND no E/S → `GameOrz` (orz900d is
//!    1491×656 = 977K).
//! 4. `rows*cols ≥ 50_000` AND no E/S → `City` (Boston_0_256 = 65K).
//! 5. `rows == cols == 32` → `Maze` (maze-32-32-2.map signature).
//! 6. `rows == cols == 64` AND obstacle density ≈ 0.10 → `Random`.
//! 7. `rows == cols == 64` AND obstacle density > 0.10 → `Room`.
//! 8. else → `Generic` (falls back to the existing dual-strategy
//!    `build_receipt_for_problem`).
//!
//! Detection is total — every grid produces some `MapKind`. The
//! `Generic` fall-through guarantees the registry is forward-compatible
//! with future map families.

pub mod city;
pub mod game_orz;
pub mod iron_harvest;
pub mod iron_regional;
pub mod maze;
pub mod random;
pub mod room;
pub mod strategy;
pub mod warehouse;

use kernel_core::hash::sha256;

use crate::closure_receipt::{
    build_receipt_for_problem, build_receipt_for_problem_with_map_bytes, MapClosureReceipt,
    ReceiptError,
};
use crate::simulator::types::{CellKind, Grid, Task};

pub use strategy::{MapKind, Strategy};

/// Detect the map kind from grid + (optional) agents/tasks. Pure
/// function over shape; deterministic.
pub fn detect_map_kind(grid: &Grid, _agents: Option<&[u32]>, _tasks: Option<&[Task]>) -> MapKind {
    // 1. Warehouse signature: any E + any S markers.
    let mut has_e = false;
    let mut has_s = false;
    for k in grid.cells.iter() {
        match k {
            CellKind::Emitter => has_e = true,
            CellKind::ServicePoint => has_s = true,
            _ => {}
        }
    }
    if has_e && has_s {
        return MapKind::Warehouse;
    }

    let rows = grid.rows as u64;
    let cols = grid.cols as u64;
    let cells = rows.saturating_mul(cols);

    // 2. Iron Harvest signature: very large game terrain (≥1M cells).
    //    Only iron_harvest.domain crosses this bar in the LoRR fixtures.
    if cells >= 1_000_000 {
        return MapKind::IronHarvest;
    }

    // 3. GameOrz: medium-large terrain (≥500K cells).
    if cells >= 500_000 {
        return MapKind::GameOrz;
    }

    // 4. City: ≥50K cells (256×256 = 65,536 is the canonical bos map).
    if cells >= 50_000 {
        return MapKind::City;
    }

    // 5. Maze: 32×32 signature.
    if rows == 32 && cols == 32 {
        return MapKind::Maze;
    }

    // 6/7. 64×64 maps split by structural signature. Both random and
    //      room maps have similar overall obstacle density (~0.10 vs
    //      ~0.11), so we can't separate them on density alone. The
    //      reliable signal: a 16-room layout has obstacles concentrated
    //      on its three internal divider rows (row 16, 32, 48), forming
    //      a regular 4×4 partition. Random maps spread obstacles
    //      uniformly. We count obstacles on the divider rows:
    //      - room-64-64-16.map: 177 wall cells on those rows
    //      - random-64-64-10.map: 13 wall cells on those rows
    //      A threshold of 60 cleanly separates them.
    if rows == 64 && cols == 64 {
        let mut divider_obstacles: u64 = 0;
        for &row in &[16i32, 32, 48] {
            for col in 0..64i32 {
                let idx = (row * 64 + col) as usize;
                if matches!(grid.cells.get(idx).copied(), Some(CellKind::Obstacle)) {
                    divider_obstacles += 1;
                }
            }
        }
        if divider_obstacles >= 60 {
            return MapKind::Room;
        }
        return MapKind::Random;
    }

    MapKind::Generic
}

/// Dispatch receipt construction to the per-map strategy.
///
/// per `docs/anchors/02_engg_anchor.md` §11 (adapter contract: one
/// dispatch point; the FFI calls this and never branches on map kind).
pub fn build_receipt_via_strategy(
    grid: &Grid,
    agents: Option<&[u32]>,
    tasks: Option<&[Task]>,
) -> Result<MapClosureReceipt, ReceiptError> {
    match detect_map_kind(grid, agents, tasks) {
        MapKind::Warehouse => warehouse::Warehouse.build_receipt(grid, agents, tasks),
        MapKind::IronHarvest => iron_harvest::IronHarvest.build_receipt(grid, agents, tasks),
        MapKind::Maze => maze::Maze.build_receipt(grid, agents, tasks),
        MapKind::Room => room::Room.build_receipt(grid, agents, tasks),
        MapKind::Random => random::Random.build_receipt(grid, agents, tasks),
        MapKind::City => city::City.build_receipt(grid, agents, tasks),
        MapKind::GameOrz => game_orz::GameOrz.build_receipt(grid, agents, tasks),
        // Generic fall-through — the existing dual-strategy builder.
        MapKind::Generic => build_receipt_for_problem(grid, agents, tasks),
    }
}

/// `build_receipt_via_strategy` plus `.map` content addressing.
///
/// The strategy modules don't take map bytes themselves (the Strategy
/// trait stays focused on shape), so we post-process the
/// `PigeonHoleCut.map_hash` to reflect the actual `.map` file SHA-256.
/// For the `Warehouse` strategy we route through the existing
/// `build_receipt_for_problem_with_map_bytes` so the warehouse path
/// retains exact bit-equality with the previous FFI output.
///
/// per `docs/anchors/02_engg_anchor.md` §9 (receipt schema includes
/// content-addressed upper bound) and CLAUDE.md §4 #6 (byte-stable
/// receipts).
pub fn build_receipt_via_strategy_with_map_bytes(
    grid: &Grid,
    agents: Option<&[u32]>,
    tasks: Option<&[Task]>,
    map_bytes: &[u8],
) -> Result<MapClosureReceipt, ReceiptError> {
    let kind = detect_map_kind(grid, agents, tasks);
    // Warehouse keeps its existing exact-byte path through the
    // map-bytes-aware builder. All other strategies build through the
    // strategy trait and then we patch the hash post-hoc.
    if matches!(kind, MapKind::Warehouse) {
        return build_receipt_for_problem_with_map_bytes(grid, agents, tasks, map_bytes);
    }
    let mut receipt = build_receipt_via_strategy(grid, agents, tasks)?;
    receipt.upper_cut.map_hash = sha256(map_bytes);
    Ok(receipt)
}
