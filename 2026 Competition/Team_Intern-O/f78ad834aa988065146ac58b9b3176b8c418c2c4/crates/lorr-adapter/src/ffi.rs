//! Rust ↔ C++ FFI bridge surface.
//!
//! per `docs/lorr/04_submission_pipeline_2026.md` §4 — Rust ↔ C++ bridge,
//! `docs/lorr/05_audit_register.md` A2.3-receipt-scheduler (this is the
//! minimum useful slice: receipt-driven pipeline lookup the C++ scheduler
//! biases task assignment with),
//! `docs/anchors/02_engg_anchor.md` §10 (per-domain authoring contract:
//! the adapter is the only place the kernel meets warehouse semantics).
//!
//! ## Surface (extended for A2.3-receipt-scheduler)
//!
//! - `opoch_planner_init(shared_env_json)` — parse the SharedEnvironment
//!   JSON, locate and parse the `.map` file, decode the `MapClosureReceipt`
//!   for that map (per A2.2-receipt), index each emitter cell to a
//!   pipeline id `[0, e_count)`. Returns NULL if the JSON is malformed,
//!   the map can't be read/parsed, or the receipt cannot be built (no E
//!   cells, etc.) — the C++ side then falls back to the default scheduler.
//! - `opoch_planner_get_pipeline_for_robot(ctx, robot_id, robot_loc)` —
//!   given a robot's current cell, return the pipeline id whose emitter
//!   cell is nearest by L1 distance, OR `-1` if no pipeline is suitable.
//!   The result is cached per `robot_id`.
//! - `opoch_planner_get_pipeline_pickup(ctx, pipeline_id)` — return the
//!   emitter cell at the head of pipeline `pipeline_id`, OR `-1`.
//! - `opoch_planner_plan` — kept as a stub (full plan-level FFI is later
//!   A2.3 work; the scheduler bias is the minimum useful slice today).
//! - `opoch_planner_free(ctx)` — drop the boxed context.
//!
//! Per CLAUDE.md §4 #1, the pipeline lookup is a function of `Σ_Π` (the
//! receipt's vertex-disjoint paths), not a sidecar heuristic. The C++
//! scheduler uses it as a deterministic preference ordering.

use std::ffi::{c_char, CStr};

use crate::closure_receipt::{build_receipt_with_map_bytes, MapClosureReceipt};
use crate::simulator::parse::{parse_agents, parse_map, parse_problem_json, parse_tasks};
use crate::simulator::types::Task;
use crate::strategies::strategy::{MapKind, Strategy};
use crate::strategies::{
    build_receipt_via_strategy_with_map_bytes, city, detect_map_kind, game_orz, iron_harvest, maze,
    random, room, warehouse,
};

/// Opaque planner context owned by Rust. The C++ side only ever holds a
/// `*mut OpochPlannerCtx` — never inspects the layout.
pub struct OpochPlannerCtx {
    receipt: MapClosureReceipt,
    /// Per-robot cached pipeline assignment (`-1` = not yet computed,
    /// `-2` = computed but no pipeline match). Keyed by robot id.
    robot_pipeline: std::collections::HashMap<i32, i32>,
    /// Grid columns — needed to compute L1 distances on flat cell ids.
    cols: i32,
    /// Detected map kind discriminant — captured at init so the C++ side
    /// can read the strategy classification without re-detecting from the
    /// grid. Surfaced via `opoch_planner_get_map_kind`.
    ///
    /// per `docs/lorr/05_audit_register.md` "Bias wiring" (audit verdict
    /// 2026-04-27): the receipt exists but the planner barely consumes
    /// it — the FFI must surface the strategy `kind()` so the C++
    /// scheduler can wire weighted scoring.
    kind: MapKind,
    /// Per-strategy scheduler bias weight, captured at init from
    /// `Strategy::scheduler_bias_weight()`. `1.0` is neutral; `>1.0`
    /// trusts the receipt; `<1.0` lets PIBT win. Surfaced via
    /// `opoch_planner_get_strategy_bias`.
    ///
    /// per `crates/lorr-adapter/src/strategies/strategy.rs` (the trait
    /// hook). Per-strategy values: Warehouse 1.5, IronHarvest 2.0,
    /// Maze 0.5, all others 1.0.
    bias: f32,
}

/// Status returned across the FFI boundary. Stable, C-compatible.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OpochStatus {
    Ok = 0,
    NotImplemented = 1,
    InvalidInput = 2,
    InternalError = 3,
}

/// Initialise a planner context directly from a map file path. The C++
/// side typically gets the resolved absolute path via the start-kit's
/// `base_folder + mapFile` chain (see `src/driver.cpp` lines 71–128) —
/// passing the path directly bypasses re-deriving it from the
/// SharedEnvironment.
///
/// Returns `NULL` on any failure (missing file, parse error, receipt
/// build error). Backward-compat: this entry point only attempts the
/// `EmitterToService` warehouse strategy. For non-warehouse maps use
/// `opoch_planner_init_from_problem(map, agents, tasks)`.
///
/// # Safety
///
/// `map_file_path` must be a valid, NUL-terminated UTF-8 C string OR
/// `NULL`. The pointer is read but not retained.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_init_from_map(
    map_file_path: *const c_char,
) -> *mut OpochPlannerCtx {
    if map_file_path.is_null() {
        return std::ptr::null_mut();
    }
    let c_str = unsafe { CStr::from_ptr(map_file_path) };
    let path = match c_str.to_str() {
        Ok(s) => s,
        Err(_) => return std::ptr::null_mut(),
    };
    let map_bytes = match std::fs::read(path) {
        Ok(b) => b,
        Err(_) => return std::ptr::null_mut(),
    };
    init_from_bytes(&map_bytes)
}

/// Initialise a planner context from the full LoRR problem triple:
/// `.map` + `.agents` + `.tasks`. This is the A6 entry point — when
/// the C++ TaskScheduler can resolve all three paths it should call
/// this; the receipt then automatically picks the right strategy
/// (`EmitterToService` for warehouse maps with E/S markers, or
/// `AgentToTaskHotspot` for every other LoRR domain — city, game,
/// iron_harvest, maze, random, room).
///
/// per `docs/lorr/05_audit_register.md` A6 §"Deliverables / 3. Extend
/// FFI", and `docs/lorr/runs/per_map_analysis.md` (the per-map
/// classification dossier).
///
/// `agents_path` and `tasks_path` may be `NULL` — in that case the
/// receipt falls back to the `EmitterToService` strategy and behaves
/// identically to `opoch_planner_init_from_map`. This matches the
/// brief's backward-compat requirement.
///
/// Returns `NULL` on any failure (missing file, parse error, receipt
/// build error). C++ caller MUST handle NULL by falling back to the
/// default scheduler.
///
/// # Safety
///
/// `map_path` / `agents_path` / `tasks_path` must each be either NULL
/// or a valid NUL-terminated UTF-8 C string. The pointers are read
/// but not retained.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_init_from_problem(
    map_path: *const c_char,
    agents_path: *const c_char,
    tasks_path: *const c_char,
) -> *mut OpochPlannerCtx {
    if map_path.is_null() {
        return std::ptr::null_mut();
    }
    let map_path_owned = match unsafe { c_str_to_owned(map_path) } {
        Some(s) => s,
        None => return std::ptr::null_mut(),
    };
    let map_bytes = match std::fs::read(&map_path_owned) {
        Ok(b) => b,
        Err(_) => return std::ptr::null_mut(),
    };

    let agents_bytes = unsafe { read_optional_path(agents_path) };
    let tasks_bytes = unsafe { read_optional_path(tasks_path) };

    init_from_bytes_with_problem(&map_bytes, agents_bytes.as_deref(), tasks_bytes.as_deref())
}

unsafe fn c_str_to_owned(p: *const c_char) -> Option<String> {
    if p.is_null() {
        return None;
    }
    let c_str = unsafe { CStr::from_ptr(p) };
    c_str.to_str().ok().map(|s| s.to_owned())
}

unsafe fn read_optional_path(p: *const c_char) -> Option<Vec<u8>> {
    let path = unsafe { c_str_to_owned(p) }?;
    std::fs::read(path).ok()
}

fn init_from_bytes(map_bytes: &[u8]) -> *mut OpochPlannerCtx {
    init_from_bytes_with_problem(map_bytes, None, None)
}

/// Resolve a `MapKind` to the concrete `Strategy::scheduler_bias_weight()`.
///
/// per "Bias wiring" audit verdict 2026-04-27: rather than carrying a
/// `Box<dyn Strategy>` in the ctx (which would force trait-object
/// allocation in a `#[no_mangle]` boundary), we resolve the bias once at
/// init time using each strategy's static method. The mapping is
/// authoritative — adding a new strategy means adding an arm here.
fn bias_for_kind(kind: MapKind) -> f32 {
    match kind {
        MapKind::Warehouse => warehouse::Warehouse.scheduler_bias_weight(),
        MapKind::IronHarvest => iron_harvest::IronHarvest.scheduler_bias_weight(),
        MapKind::Maze => maze::Maze.scheduler_bias_weight(),
        MapKind::Room => room::Room.scheduler_bias_weight(),
        MapKind::Random => random::Random.scheduler_bias_weight(),
        MapKind::City => city::City.scheduler_bias_weight(),
        MapKind::GameOrz => game_orz::GameOrz.scheduler_bias_weight(),
        // Generic fall-through has no Strategy impl — neutral 1.0.
        MapKind::Generic => 1.0,
    }
}

fn init_from_bytes_with_problem(
    map_bytes: &[u8],
    agents_bytes: Option<&[u8]>,
    tasks_bytes: Option<&[u8]>,
) -> *mut OpochPlannerCtx {
    let map_str = match std::str::from_utf8(map_bytes) {
        Ok(s) => s.to_string(),
        Err(_) => return std::ptr::null_mut(),
    };
    let grid = match parse_map(&map_str) {
        Ok(g) => g,
        Err(_) => return std::ptr::null_mut(),
    };
    let cols = grid.cols as i32;

    // Best-effort parse of the agents/tasks files. A parse failure on
    // either downgrades us to the warehouse-only path (the C++ side
    // already handles a NULL ctx by falling back to default greedy, so
    // we'd rather emit a partial receipt than drop the warehouse path
    // when only one sibling file is malformed).
    let agents_u32: Option<Vec<u32>> = agents_bytes
        .and_then(|b| std::str::from_utf8(b).ok())
        .and_then(|s| parse_agents(s).ok())
        .map(|v| {
            v.into_iter()
                .filter(|&i| i >= 0)
                .map(|i| i as u32)
                .collect()
        });

    let tasks_owned: Option<Vec<Task>> = tasks_bytes
        .and_then(|b| std::str::from_utf8(b).ok())
        .and_then(|s| parse_tasks(s).ok())
        .map(|v| {
            v.into_iter()
                .enumerate()
                .map(|(i, locs)| Task {
                    task_id: i as i32,
                    locations: locs,
                    idx_next_loc: 0,
                    t_revealed: 0,
                    t_completed: None,
                    agent_assigned: None,
                })
                .collect()
        });

    // Dispatch through the per-map strategy registry. Per A6.X this
    // routes warehouse maps through the EmitterToService path,
    // iron_harvest through the K=256 hotspot path, maze through the
    // tightened K=min(|agents|,32) path, and every other detected map
    // kind through the relevant Strategy impl (the four stubs in
    // strategies/{room,random,city,game_orz}.rs currently fall back to
    // the generic AgentToTaskHotspot builder, flagged TODO(A6.X)).
    //
    // If strategy dispatch fails (e.g. InsufficientEndpoints because
    // agents/tasks parsed empty on a non-warehouse map), retry the
    // warehouse-only path so behaviour is unchanged when only the
    // .map file is available.
    let receipt = match build_receipt_via_strategy_with_map_bytes(
        &grid,
        agents_u32.as_deref(),
        tasks_owned.as_deref(),
        map_bytes,
    ) {
        Ok(r) => r,
        Err(_) => match build_receipt_with_map_bytes(&grid, map_bytes) {
            Ok(r) => r,
            Err(_) => return std::ptr::null_mut(),
        },
    };

    // Capture the strategy classification + bias at init time (Bias
    // wiring audit verdict 2026-04-27). Detection is the same pure
    // function the strategy registry uses — kind() and bias here are
    // guaranteed to match the kind that built the receipt.
    let kind = detect_map_kind(&grid, agents_u32.as_deref(), tasks_owned.as_deref());
    let bias = bias_for_kind(kind);

    let ctx = Box::new(OpochPlannerCtx {
        receipt,
        robot_pipeline: std::collections::HashMap::new(),
        cols,
        kind,
        bias,
    });
    Box::into_raw(ctx)
}

/// Initialise a planner context from a JSON snapshot of the problem
/// instance (the `fulfill-example_*.json` shape — `mapFile`, `agentFile`,
/// `taskFile`, `teamSize`, etc.). The map file path is resolved relative
/// to the current working directory of the C++ process (the start-kit
/// itself loads maps the same way).
///
/// Returns `NULL` on any failure (malformed JSON, missing map file,
/// receipt build error). C++ caller MUST handle NULL by falling back to
/// the default scheduler.
///
/// per `docs/lorr/05_audit_register.md` A2.3-receipt-scheduler DoD §1.
///
/// # Safety
///
/// `shared_env_json` must be a valid, NUL-terminated UTF-8 C string OR
/// `NULL`. The pointer is read but not retained.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_init(
    shared_env_json: *const c_char,
) -> *mut OpochPlannerCtx {
    if shared_env_json.is_null() {
        return std::ptr::null_mut();
    }
    let c_str = unsafe { CStr::from_ptr(shared_env_json) };
    let json = match c_str.to_str() {
        Ok(s) => s,
        Err(_) => return std::ptr::null_mut(),
    };
    let problem = match parse_problem_json(json) {
        Ok(p) => p,
        Err(_) => return std::ptr::null_mut(),
    };
    // Resolve mapFile relative to CWD; the start-kit reads it the same way.
    let map_bytes = match std::fs::read(&problem.map_file) {
        Ok(b) => b,
        Err(_) => return std::ptr::null_mut(),
    };
    // Best-effort agents/tasks read — A6 generic path. If sibling files
    // can't be read we still get a warehouse receipt for warehouse maps;
    // for non-warehouse maps the build will fail and the FFI returns
    // NULL (default greedy fallback).
    let agents_bytes = std::fs::read(&problem.agent_file).ok();
    let tasks_bytes = std::fs::read(&problem.task_file).ok();
    init_from_bytes_with_problem(&map_bytes, agents_bytes.as_deref(), tasks_bytes.as_deref())
}

/// Look up the pipeline id for a robot at cell `robot_loc`. Returns
/// `pipeline_id ∈ [0, e_count)` or `-1` if no pipeline is suitable
/// (or the context is NULL).
///
/// The pipeline assignment is a deterministic L1-distance argmin over the
/// receipt's emitter cells, cached per robot_id so reassignment is stable
/// across ticks. Per CLAUDE.md §4 #1 (internality): the receipt's E
/// cells are a function of `Σ_Π`; L1 distance is the natural cell-level
/// metric on the master substrate (per `01_problem_formulation.md` §6.3).
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_get_pipeline_for_robot(
    ctx: *mut OpochPlannerCtx,
    robot_id: i32,
    robot_loc: i32,
) -> i32 {
    if ctx.is_null() {
        return -1;
    }
    let ctx_ref: &mut OpochPlannerCtx = unsafe { &mut *ctx };
    if let Some(&cached) = ctx_ref.robot_pipeline.get(&robot_id) {
        return if cached < 0 { -1 } else { cached };
    }
    let cols = ctx_ref.cols;
    if cols <= 0 || ctx_ref.receipt.paths.is_empty() {
        ctx_ref.robot_pipeline.insert(robot_id, -2);
        return -1;
    }
    let r_row = robot_loc / cols;
    let r_col = robot_loc % cols;
    let mut best: (i32, i32) = (-1, i32::MAX);
    for (idx, path) in ctx_ref.receipt.paths.iter().enumerate() {
        if path.is_empty() {
            continue;
        }
        let e_loc = path[0] as i32;
        let e_row = e_loc / cols;
        let e_col = e_loc % cols;
        let d = (r_row - e_row).abs() + (r_col - e_col).abs();
        if d < best.1 {
            best = (idx as i32, d);
        }
    }
    if best.0 < 0 {
        ctx_ref.robot_pipeline.insert(robot_id, -2);
        return -1;
    }
    ctx_ref.robot_pipeline.insert(robot_id, best.0);
    best.0
}

/// Return the head (emitter) cell of pipeline `pipeline_id`, or `-1` if
/// out of range / context NULL.
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_get_pipeline_pickup(
    ctx: *const OpochPlannerCtx,
    pipeline_id: i32,
) -> i32 {
    if ctx.is_null() || pipeline_id < 0 {
        return -1;
    }
    let ctx_ref: &OpochPlannerCtx = unsafe { &*ctx };
    let idx = pipeline_id as usize;
    if idx >= ctx_ref.receipt.paths.len() || ctx_ref.receipt.paths[idx].is_empty() {
        return -1;
    }
    ctx_ref.receipt.paths[idx][0] as i32
}

/// Return the emitter count `|E|` decoded into the receipt, or `0` if
/// the context is NULL. Useful for the C++ side to pre-size its
/// pipeline-tracking vectors.
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_get_e_count(ctx: *const OpochPlannerCtx) -> i32 {
    if ctx.is_null() {
        return 0;
    }
    let ctx_ref: &OpochPlannerCtx = unsafe { &*ctx };
    ctx_ref.receipt.e_count as i32
}

/// Return the detected `MapKind` discriminant captured at init time:
///
/// - Warehouse  = 0
/// - IronHarvest = 1
/// - GameOrz    = 2
/// - Maze       = 3
/// - Room       = 4
/// - Random     = 5
/// - City       = 6
/// - Generic    = 7
///
/// Returns `-1` if `ctx` is NULL. The discriminant ordering is part of
/// the FFI ABI — adding a new `MapKind` variant requires appending to the
/// end (existing values must not shift).
///
/// per "Bias wiring" audit verdict 2026-04-27 — `Strategy::kind()` exists
/// in Rust but the FFI did not surface it. The C++ TaskScheduler reads
/// this so it can log + apply per-strategy weighted scoring.
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_get_map_kind(ctx: *mut OpochPlannerCtx) -> i32 {
    if ctx.is_null() {
        return -1;
    }
    let ctx_ref: &OpochPlannerCtx = unsafe { &*ctx };
    match ctx_ref.kind {
        MapKind::Warehouse => 0,
        MapKind::IronHarvest => 1,
        MapKind::GameOrz => 2,
        MapKind::Maze => 3,
        MapKind::Room => 4,
        MapKind::Random => 5,
        MapKind::City => 6,
        MapKind::Generic => 7,
    }
}

/// Return the strategy's per-map scheduler bias weight. `1.0` is neutral.
/// Returns `1.0` if `ctx` is NULL or kind is `Generic` (the generic path
/// has no Strategy impl and thus no tuned bias).
///
/// per `crates/lorr-adapter/src/strategies/strategy.rs` —
/// `scheduler_bias_weight()` defaults to `1.0`. Per-strategy overrides:
/// Warehouse 1.5, IronHarvest 2.0, Maze 0.5; the four stub strategies
/// (City / Room / Random / GameOrz) currently default to 1.0.
///
/// per "Bias wiring" audit verdict 2026-04-27 — the value is reserved
/// for the C++ TaskScheduler's weighted scoring formula.
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_get_strategy_bias(ctx: *mut OpochPlannerCtx) -> f32 {
    if ctx.is_null() {
        return 1.0;
    }
    let ctx_ref: &OpochPlannerCtx = unsafe { &*ctx };
    if matches!(ctx_ref.kind, MapKind::Generic) {
        return 1.0;
    }
    ctx_ref.bias
}

/// Run a planning episode under `time_limit_ms`. Writes up to `*out_len`
/// action ints into `out_actions_buf` and updates `*out_len` with the
/// number actually written.
///
/// **Stub** — full plan-level FFI is later A2.3 work. The minimum useful
/// slice today is the scheduler bias; this function still returns
/// `NotImplemented` so callers know to keep using the default planner.
///
/// # Safety
///
/// All pointers must be either NULL or valid for the documented duration
/// of the call. This stub does not dereference any of them.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_plan(
    ctx: *mut OpochPlannerCtx,
    time_limit_ms: i32,
    out_actions_buf: *mut i32,
    out_len: *mut i32,
) -> OpochStatus {
    let _ = ctx;
    let _ = time_limit_ms;
    let _ = out_actions_buf;
    let _ = out_len;
    OpochStatus::NotImplemented
}

/// Free a planner context previously returned by `opoch_planner_init`.
/// Safe to call with `NULL` (no-op).
///
/// # Safety
///
/// `ctx` must be either NULL or a pointer previously returned by
/// `opoch_planner_init` and not yet freed. Double-free is undefined
/// behaviour.
#[no_mangle]
pub unsafe extern "C" fn opoch_planner_free(ctx: *mut OpochPlannerCtx) {
    if ctx.is_null() {
        return;
    }
    let _ = unsafe { Box::from_raw(ctx) };
}
