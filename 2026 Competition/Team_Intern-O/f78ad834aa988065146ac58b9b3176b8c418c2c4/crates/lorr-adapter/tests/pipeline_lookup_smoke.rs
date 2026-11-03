//! Pipeline-lookup smoke test (planner-A9, receipt-aware MAPFPlanner).
//!
//! per docs/lorr/05_audit_register.md item A9 (audit verdict 2026-04-27 —
//! "the receipt exists, but the planner barely consumes it"). This test
//! is the Rust-side acceptance gate for the FFI symbols that
//! default_planner/pibt.cpp consumes via the cross-component
//! opoch_singleton: build a planner ctx for the warehouse fixture and
//! confirm that for the first agent we get a valid pipeline id and that
//! the corresponding pickup is a valid grid cell.
//!
//! The C++ side will exercise the same symbols at link/runtime via
//! Docker — this test simply pins the contract on the Rust side so a
//! regression in `opoch_planner_get_pipeline_*` is caught by
//! `cargo test -p lorr-adapter` before Docker build.
//!
//! Distinct from `ffi_pipeline.rs` (which exercises the JSON entry
//! point `opoch_planner_init`) — this test takes the explicit-path
//! entry point used by Agent A's TaskScheduler::initialize() wiring.

use std::ffi::CString;
use std::path::PathBuf;

use lorr_adapter::ffi::{
    opoch_planner_free, opoch_planner_get_pipeline_for_robot,
    opoch_planner_get_pipeline_pickup, opoch_planner_init_from_problem,
};

fn fixture_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../example_problems")
}

fn cstr(s: &str) -> CString {
    CString::new(s).expect("path must be NUL-free")
}

#[test]
fn warehouse_pipeline_lookup_smoke() {
    let root = fixture_root();
    let m = cstr(
        root.join("warehouse.domain/maps/warehouse_long_corridor_large.map")
            .to_str()
            .unwrap(),
    );
    let a = cstr(
        root.join("warehouse.domain/agents/fulfill-example_2500.agents")
            .to_str()
            .unwrap(),
    );
    let t = cstr(
        root.join("warehouse.domain/tasks/fulfill-example_2500.tasks")
            .to_str()
            .unwrap(),
    );
    let ctx = unsafe { opoch_planner_init_from_problem(m.as_ptr(), a.as_ptr(), t.as_ptr()) };
    assert!(!ctx.is_null(), "warehouse init must succeed");

    // First agent at a representative cell on the warehouse map. The
    // exact pipeline id depends on receipt construction order, but it
    // MUST be in [0, |E|) for the warehouse fixture (|E| = 352 per
    // ffi_pipeline.rs).
    let cols = 500_i32;
    let robot_loc = cols + 4; // (row=1, col=4)
    let pipeline = unsafe { opoch_planner_get_pipeline_for_robot(ctx, 0, robot_loc) };
    assert!(
        pipeline >= 0,
        "first agent must resolve to a pipeline (got {})",
        pipeline
    );

    let pickup = unsafe { opoch_planner_get_pipeline_pickup(ctx, pipeline) };
    assert!(
        (0..(140 * 500)).contains(&pickup),
        "pickup must be a valid warehouse grid cell (got {})",
        pickup
    );

    unsafe { opoch_planner_free(ctx) };
}
