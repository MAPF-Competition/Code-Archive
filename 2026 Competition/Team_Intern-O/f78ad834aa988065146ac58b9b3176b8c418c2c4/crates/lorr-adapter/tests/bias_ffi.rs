//! FFI bias-wiring acceptance gate.
//!
//! per "Bias wiring" audit verdict 2026-04-27: `Strategy::kind()` and
//! `Strategy::scheduler_bias_weight()` exist in Rust but the FFI did not
//! surface them, so the C++ TaskScheduler was forced into boolean
//! pipeline-membership matching. These tests exercise the new symbols
//! end-to-end against the same fixtures `strategy_dispatch` uses.
//!
//! Discriminant ordering (must match `opoch_planner.h` and
//! `opoch_planner_get_map_kind` in `src/ffi.rs`):
//!   Warehouse=0, IronHarvest=1, GameOrz=2, Maze=3, Room=4, Random=5,
//!   City=6, Generic=7.
//!
//! Bias values (from each Strategy impl):
//!   Warehouse 1.5, IronHarvest 2.0, Maze 0.5; defaults 1.0 elsewhere.

use std::ffi::CString;
use std::path::PathBuf;
use std::ptr;

use lorr_adapter::ffi::{
    opoch_planner_free, opoch_planner_get_map_kind, opoch_planner_get_strategy_bias,
    opoch_planner_init_from_problem,
};

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

fn cstr(s: &str) -> CString {
    CString::new(s).expect("path must be NUL-free")
}

/// Build a context from a (map, agents, tasks) triple and return the
/// raw pointer. Caller must free.
fn init(map: &str, agents: &str, tasks: &str) -> *mut lorr_adapter::ffi::OpochPlannerCtx {
    let root = fixture_root();
    let m = cstr(root.join(map).to_str().unwrap());
    let a = cstr(root.join(agents).to_str().unwrap());
    let t = cstr(root.join(tasks).to_str().unwrap());
    unsafe { opoch_planner_init_from_problem(m.as_ptr(), a.as_ptr(), t.as_ptr()) }
}

#[test]
fn warehouse_kind_and_bias() {
    let ctx = init(
        "warehouse.domain/maps/warehouse_long_corridor_large.map",
        "warehouse.domain/agents/fulfill-example_2500.agents",
        "warehouse.domain/tasks/fulfill-example_2500.tasks",
    );
    assert!(!ctx.is_null(), "warehouse init must succeed");
    let kind = unsafe { opoch_planner_get_map_kind(ctx) };
    assert_eq!(kind, 0, "Warehouse discriminant must be 0");
    let bias = unsafe { opoch_planner_get_strategy_bias(ctx) };
    assert!(
        (bias - 1.5).abs() < f32::EPSILON,
        "Warehouse bias must be 1.5 (got {})",
        bias
    );
    unsafe { opoch_planner_free(ctx) };
}

#[test]
fn iron_kind_and_bias() {
    let ctx = init(
        "iron_harvest.domain/maps/scene_mp_2p_01.map",
        "iron_harvest.domain/agents/iron-example_10000.agents",
        "iron_harvest.domain/tasks/iron-example_10000.tasks",
    );
    assert!(!ctx.is_null(), "iron init must succeed");
    let kind = unsafe { opoch_planner_get_map_kind(ctx) };
    assert_eq!(kind, 1, "IronHarvest discriminant must be 1");
    let bias = unsafe { opoch_planner_get_strategy_bias(ctx) };
    assert!(
        (bias - 2.0).abs() < f32::EPSILON,
        "IronHarvest bias must be 2.0 (got {})",
        bias
    );
    unsafe { opoch_planner_free(ctx) };
}

#[test]
fn maze_kind_and_bias() {
    // Maze has no E/S markers and the size is 32×32 — strategy resolves
    // to Maze with the tightened bias of 0.5.
    let ctx = init(
        "maze.domain/maps/maze-32-32-2.map",
        "maze.domain/agents/maze-example_40.agents",
        "maze.domain/tasks/maze-example_40.tasks",
    );
    assert!(!ctx.is_null(), "maze init must succeed");
    let kind = unsafe { opoch_planner_get_map_kind(ctx) };
    assert_eq!(kind, 3, "Maze discriminant must be 3");
    let bias = unsafe { opoch_planner_get_strategy_bias(ctx) };
    assert!(
        (bias - 0.5).abs() < f32::EPSILON,
        "Maze bias must be 0.5 (got {})",
        bias
    );
    unsafe { opoch_planner_free(ctx) };
}

#[test]
fn null_ctx_returns_sentinels() {
    let kind = unsafe { opoch_planner_get_map_kind(ptr::null_mut()) };
    assert_eq!(kind, -1, "NULL ctx must return -1 for kind");
    let bias = unsafe { opoch_planner_get_strategy_bias(ptr::null_mut()) };
    assert!(
        (bias - 1.0).abs() < f32::EPSILON,
        "NULL ctx must return neutral bias 1.0 (got {})",
        bias
    );
}
