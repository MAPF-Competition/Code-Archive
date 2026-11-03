//! Smoke tests for the `lorr-adapter` FFI surface (audit-register A3 +
//! A2.3-receipt-scheduler — minimum useful slice).
//!
//! These tests pin the FFI contract from the C++ side's perspective. The
//! `unsafe` blocks are required because every FFI entrypoint is now
//! `unsafe extern "C"` (audit A2.3-receipt-scheduler — the receipt path
//! lookups dereference `ctx`).

use std::ptr;

use lorr_adapter::ffi::{
    opoch_planner_free, opoch_planner_get_e_count, opoch_planner_get_pipeline_for_robot,
    opoch_planner_get_pipeline_pickup, opoch_planner_init, opoch_planner_plan, OpochStatus,
};

#[test]
fn ffi_init_returns_null_on_null_input() {
    let ctx = unsafe { opoch_planner_init(ptr::null()) };
    assert!(
        ctx.is_null(),
        "init must return NULL when shared_env_json is NULL"
    );
    unsafe { opoch_planner_free(ctx) };
}

#[test]
fn ffi_pipeline_lookups_handle_null_ctx() {
    let p = unsafe { opoch_planner_get_pipeline_for_robot(ptr::null_mut(), 0, 0) };
    assert_eq!(p, -1);
    let pu = unsafe { opoch_planner_get_pipeline_pickup(ptr::null(), 0) };
    assert_eq!(pu, -1);
    let n = unsafe { opoch_planner_get_e_count(ptr::null()) };
    assert_eq!(n, 0);
}

#[test]
fn ffi_plan_returns_not_implemented() {
    let mut buf: [i32; 1] = [0];
    let mut len: i32 = 1;
    let status =
        unsafe { opoch_planner_plan(ptr::null_mut(), 100, buf.as_mut_ptr(), &mut len as *mut i32) };
    assert_eq!(status as i32, OpochStatus::NotImplemented as i32);
}

#[test]
#[allow(clippy::assertions_on_constants)]
fn workspace_link() {
    // Confirms the crate compiles and is reachable from the workspace.
    assert!(true);
}
