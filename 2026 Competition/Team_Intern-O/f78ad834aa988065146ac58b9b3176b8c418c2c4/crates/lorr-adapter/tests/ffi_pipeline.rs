//! FFI pipeline-lookup integration test (A2.3-receipt-scheduler).
//!
//! per `docs/lorr/05_audit_register.md` A2.3-receipt-scheduler. Exercises
//! `opoch_planner_init` end-to-end against the warehouse fixture: parse
//! the problem JSON, locate the map, build the receipt, look up
//! pipelines for several robot positions, free the context.

use std::ffi::CString;

use lorr_adapter::ffi::{
    opoch_planner_free, opoch_planner_get_e_count, opoch_planner_get_pipeline_for_robot,
    opoch_planner_get_pipeline_pickup, opoch_planner_init,
};

fn manifest_dir() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn ffi_init_decodes_warehouse_pipelines() {
    // The C++ start-kit reads the map path relative to its CWD. We mirror
    // that by switching CWD into the warehouse fixture root, then
    // restoring on exit. Tests run serially per Cargo default for now;
    // if parallelism becomes an issue, gate behind a Mutex.
    let repo_root = manifest_dir().join("../..");
    let domain_root = repo_root.join("example_problems/warehouse.domain");
    let prev_cwd = std::env::current_dir().unwrap();
    std::env::set_current_dir(&domain_root).unwrap();

    let json_str = std::fs::read_to_string(domain_root.join("fulfill-example_2500.json")).unwrap();
    let c_json = CString::new(json_str).unwrap();
    let ctx = unsafe { opoch_planner_init(c_json.as_ptr()) };
    assert!(
        !ctx.is_null(),
        "init must succeed against the warehouse fixture"
    );

    let e = unsafe { opoch_planner_get_e_count(ctx) };
    assert_eq!(e, 352, "FFI must surface |E|=352");

    // Pick a robot near (row=1, col=4) — that's roughly the first emitter
    // strip on the warehouse map. The L1-nearest emitter must yield a
    // valid pipeline id.
    let cols = 500i32; // warehouse width per its .map header
    let robot_loc = cols + 4; // (row=1, col=4)
    let p = unsafe { opoch_planner_get_pipeline_for_robot(ctx, 0, robot_loc) };
    assert!(p >= 0 && p < e, "pipeline id must be in [0, |E|)");

    // Cached on second call.
    let p2 = unsafe { opoch_planner_get_pipeline_for_robot(ctx, 0, robot_loc) };
    assert_eq!(p, p2, "pipeline assignment must be cached per robot_id");

    // Pickup cell must be a valid grid index.
    let pickup = unsafe { opoch_planner_get_pipeline_pickup(ctx, p) };
    assert!(pickup >= 0, "pickup cell must be a valid index");
    assert!(pickup < 140 * 500, "pickup cell within warehouse grid");

    unsafe { opoch_planner_free(ctx) };
    std::env::set_current_dir(prev_cwd).unwrap();
}
