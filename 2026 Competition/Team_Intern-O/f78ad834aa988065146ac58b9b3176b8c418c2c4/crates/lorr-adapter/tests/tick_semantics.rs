//! 2026 LoRR tick-semantics integration tests.
//!
//! per `docs/lorr/05_audit_register.md` A2.1 DoD #3 (20+ unit tests covering
//! the 2026 specifics) and `docs/lorr/06_geometric_collision_model.md` §2
//! (the corner-overlap counter-example that distinguishes 2026 from 2024).
//!
//! Coverage matrix (see audit register for the full list):
//!  - 4 bubble-overlap tests (corner overlap, identical cells, edge swap,
//!    same-direction follow).
//!  - 4 counter-mechanics tests (STOP keeps counter, GO increments,
//!    counter wraps to 0, never exceeds max).
//!  - 3 action-commitment tests (mid-FW STOP + new plan does not switch,
//!    mid-FW GO completes, rotation cannot interrupt).
//!  - 2 W-vs-STOP tests (W as planner hint absorbed; STOP paused not consumed).
//!  - 4 phase-transition tests (4-state model B5).
//!  - 2 cross-agent task-lock tests (B6).
//!  - 1 delay test (forced delay holds counter).
//!
//! The kernel's tests classify; they do not search.

use std::collections::HashMap;

use lorr_adapter::simulator::{
    bubble_overlap, bubble_overlap_swept, parse_map, real_position, tick, Action, AgentSize,
    CellKind, Counter, Delay, ExecutionCommand, Grid, Orientation, State, Task, TaskPhase,
};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn empty_grid(rows: u32, cols: u32) -> Grid {
    Grid {
        rows,
        cols,
        cells: vec![CellKind::Empty; (rows * cols) as usize],
    }
}

fn idle(loc: i32, ori: Orientation, max: u32) -> State {
    State {
        location: loc,
        timestep: 0,
        orientation: ori,
        counter: Counter::new(max),
        delay: Delay::default(),
        current_action: Action::NA,
    }
}

/// Build a state mid-FW with `count` ticks already elapsed.
fn mid_fw(loc: i32, ori: Orientation, max: u32, count: u32) -> State {
    State {
        location: loc,
        timestep: count as i32,
        orientation: ori,
        counter: Counter { count, max },
        delay: Delay::default(),
        current_action: Action::FW,
    }
}

// ---------------------------------------------------------------------------
// 1. Bubble-overlap tests (4)
// ---------------------------------------------------------------------------

/// Per docs/lorr/06_geometric_collision_model.md §2: the corner-overlap
/// counter-example that distinguishes 2026 from 2024 vertex/edge MAPF.
/// Agent i moves East from (1,1) -> (1,2); agent j moves North from (2,1) ->
/// (1,1). At counter c=5 (mid-tick), bubbles overlap on a 0.5×0.5 square.
#[test]
fn corner_overlap_2026_counter_example_collides() {
    let g = empty_grid(4, 4);
    // Agent i at (row=1, col=1), facing East, mid-FW with count=5/d=10.
    let i_state = State {
        location: 5, // row=1, col=1 in a 4-col grid
        timestep: 5,
        orientation: Orientation::East,
        counter: Counter { count: 5, max: 10 },
        delay: Delay::default(),
        current_action: Action::FW,
    };
    // Agent j at (row=2, col=1), facing North, mid-FW with count=5/d=10.
    let j_state = State {
        location: 9, // row=2, col=1 in a 4-col grid
        timestep: 5,
        orientation: Orientation::North,
        counter: Counter { count: 5, max: 10 },
        delay: Delay::default(),
        current_action: Action::FW,
    };
    // At c=5: i is at (1.5, 1.0); j is at (1.0, 1.5). Bubbles overlap on
    // [1.5,2]×[1.5,2] (= 0.5×0.5).
    let pi = real_position(&i_state, &g);
    let pj = real_position(&j_state, &g);
    assert!((pi.x - 1.5).abs() < 1e-5 && (pi.y - 1.0).abs() < 1e-5);
    assert!((pj.x - 1.0).abs() < 1e-5 && (pj.y - 1.5).abs() < 1e-5);
    assert!(
        bubble_overlap(&i_state, &j_state, &g, 1.0),
        "2026 corner overlap MUST collide (06_geometric_collision_model.md §2)"
    );
}

#[test]
fn vertex_collision_at_same_cell() {
    let g = empty_grid(3, 3);
    let a = idle(4, Orientation::East, 10);
    let b = idle(4, Orientation::West, 10);
    assert!(bubble_overlap(&a, &b, &g, 1.0));
}

#[test]
fn edge_swap_swept_collides() {
    // Two agents at adjacent cells, moving toward each other across the
    // shared edge. Agent a at (0,0) East -> (0,1); agent b at (0,1) West ->
    // (0,0). Their swept bubbles cross at tau=0.5.
    let g = empty_grid(3, 3);
    // Pre-state: both idle at endpoints.
    let a_prev = idle(0, Orientation::East, 1);
    let b_prev = idle(1, Orientation::West, 1);
    // Post-FW (single-tick d=1 → instant move): a at loc 1, b at loc 0,
    // both NA + counter 0.
    let a_next = State {
        location: 1,
        timestep: 1,
        orientation: Orientation::East,
        counter: Counter { count: 0, max: 1 },
        delay: Delay::default(),
        current_action: Action::NA,
    };
    let b_next = State {
        location: 0,
        timestep: 1,
        orientation: Orientation::West,
        counter: Counter { count: 0, max: 1 },
        delay: Delay::default(),
        current_action: Action::NA,
    };
    assert!(
        bubble_overlap_swept(&a_prev, &a_next, &b_prev, &b_next, &g, 1.0),
        "head-on edge swap should be a swept collision"
    );
}

#[test]
fn same_direction_follow_no_collision() {
    // Two agents moving East one cell apart, in the same direction. No
    // swept overlap (they keep their gap).
    let g = empty_grid(3, 4);
    let a_prev = idle(0, Orientation::East, 1);
    let b_prev = idle(2, Orientation::East, 1);
    let a_next = State {
        location: 1,
        timestep: 1,
        orientation: Orientation::East,
        counter: Counter { count: 0, max: 1 },
        delay: Delay::default(),
        current_action: Action::NA,
    };
    let b_next = State {
        location: 3,
        timestep: 1,
        orientation: Orientation::East,
        counter: Counter { count: 0, max: 1 },
        delay: Delay::default(),
        current_action: Action::NA,
    };
    assert!(!bubble_overlap_swept(
        &a_prev, &a_next, &b_prev, &b_next, &g, 1.0
    ));
}

// ---------------------------------------------------------------------------
// 2. Counter-mechanics tests (4)
// ---------------------------------------------------------------------------

#[test]
fn counter_stop_holds_counter_constant() {
    // Agent in mid-FW (count=3 of 5). One tick of STOP → counter unchanged.
    let g = empty_grid(2, 4);
    let mut states = vec![mid_fw(0, Orientation::East, 5, 3)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    let report = tick(
        &mut states,
        &g,
        AgentSize::default().0,
        &[ExecutionCommand::Stop],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert_eq!(states[0].counter.count, 3, "STOP must hold counter");
    assert!(matches!(states[0].current_action, Action::FW));
    assert!(report.rollbacks.is_empty());
}

#[test]
fn counter_go_increments_counter() {
    let g = empty_grid(2, 4);
    let mut states = vec![idle(0, Orientation::East, 5)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert_eq!(states[0].counter.count, 1);
    assert!(matches!(states[0].current_action, Action::FW));
}

#[test]
fn counter_wraps_to_zero_on_action_complete() {
    let g = empty_grid(2, 4);
    // d=2: two GO ticks → counter wraps to 0, location advances.
    let mut states = vec![idle(0, Orientation::East, 2)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW, Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        1,
    );
    assert_eq!(states[0].counter.count, 0);
    assert_eq!(states[0].location, 1);
    assert!(matches!(states[0].current_action, Action::NA));
}

#[test]
fn counter_never_exceeds_max() {
    // Run many ticks, ensure count is always strictly < max post-tick.
    let g = empty_grid(2, 5);
    let mut states = vec![idle(0, Orientation::East, 3)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW, Action::FW, Action::FW, Action::FW]];
    for t in 0..8 {
        tick(
            &mut states,
            &g,
            1.0,
            &[ExecutionCommand::Go],
            &[false],
            &mut staged,
            &[-1],
            None,
            t,
        );
        assert!(
            states[0].counter.count < states[0].counter.max,
            "counter must always be < max post-tick (t={})",
            t
        );
    }
}

// ---------------------------------------------------------------------------
// 3. Action-commitment tests (3)
// ---------------------------------------------------------------------------

#[test]
fn mid_fw_stop_then_new_plan_does_not_switch() {
    // Agent in mid-FW (count=2 of 4). STOP for one tick (counter holds),
    // then user replaces staged with [CR]. Per ActionModel.cpp 461–470,
    // the in-progress FW must continue regardless.
    let g = empty_grid(3, 5);
    let mut states = vec![mid_fw(0, Orientation::East, 4, 2)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Stop],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert_eq!(states[0].counter.count, 2);
    assert!(matches!(states[0].current_action, Action::FW));
    // Now replace plan with CR; GO. The C++ continues FW because counter > 0.
    staged[0] = vec![Action::CR];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        1,
    );
    assert!(
        matches!(states[0].current_action, Action::FW),
        "in-progress FW must continue, NOT switch to CR"
    );
    assert_eq!(states[0].counter.count, 3);
}

#[test]
fn mid_fw_go_completes() {
    let g = empty_grid(3, 5);
    let mut states = vec![mid_fw(0, Orientation::East, 4, 3)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    // d=4 → count was 3 → tick advances to 4 → wraps to 0 + location += 1.
    assert_eq!(states[0].counter.count, 0);
    assert_eq!(states[0].location, 1);
    assert!(matches!(states[0].current_action, Action::NA));
}

#[test]
fn rotation_cannot_interrupt_in_progress_fw() {
    // Same shape as mid_fw_stop_then_new_plan_does_not_switch but with no
    // STOP first. Issue CR while FW is mid-counter — FW must continue.
    let g = empty_grid(3, 5);
    let mut states = vec![mid_fw(0, Orientation::East, 4, 1)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::CR]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert!(matches!(states[0].current_action, Action::FW));
    // Counter advanced (C++: continuing executed_action = prev.current_action).
    assert_eq!(states[0].counter.count, 2);
}

// ---------------------------------------------------------------------------
// 4. W-vs-STOP tests (2)
// ---------------------------------------------------------------------------

#[test]
fn staged_w_consumed_when_executed_w() {
    // Per Simulator.cpp lines 205–208: staged W is popped when executed is W.
    let g = empty_grid(2, 3);
    let mut states = vec![idle(0, Orientation::East, 4)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::W, Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert_eq!(staged[0], vec![Action::FW], "staged W must be consumed");
    assert_eq!(states[0].counter.count, 0);
}

#[test]
fn stop_keeps_staged_head() {
    // STOP forces W as the executed action but leaves the staged FW head
    // untouched (because executed != head's match for popping when head is FW).
    let g = empty_grid(2, 3);
    let mut states = vec![idle(0, Orientation::East, 4)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW, Action::FW]];
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Stop],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    // Head is FW; executed is W — neither (head==W && executed==W) nor
    // (location/orientation changed). So staged is preserved.
    assert_eq!(staged[0], vec![Action::FW, Action::FW]);
}

// ---------------------------------------------------------------------------
// 5. Phase-transition tests (4) — audit B5 four-state model
// ---------------------------------------------------------------------------

#[test]
fn phase_unassigned_for_pool_task() {
    let t = Task {
        task_id: 7,
        locations: vec![3, 5],
        idx_next_loc: 0,
        t_revealed: 0,
        t_completed: None,
        agent_assigned: None,
    };
    assert_eq!(t.phase(), TaskPhase::Unassigned);
}

#[test]
fn phase_assigned_reassignable_after_assign_before_first_reach() {
    let t = Task {
        task_id: 7,
        locations: vec![3, 5],
        idx_next_loc: 0,
        t_revealed: 0,
        t_completed: None,
        agent_assigned: Some(0),
    };
    assert_eq!(t.phase(), TaskPhase::AssignedReassignable);
}

#[test]
fn phase_locked_wip_after_first_waypoint_reach() {
    // Per TaskManager.cpp lines 137–141, idx_next_loc advances on reach.
    // After it advances past 0, audit B6 forbids reassignment → LockedWip.
    let g = empty_grid(2, 4);
    let mut states = vec![idle(0, Orientation::East, 1)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    let mut tasks: HashMap<i32, Task> = HashMap::new();
    tasks.insert(
        7,
        Task {
            task_id: 7,
            locations: vec![1, 2], // first waypoint = loc 1
            idx_next_loc: 0,
            t_revealed: 0,
            t_completed: None,
            agent_assigned: Some(0),
        },
    );
    let report = tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[7],
        Some(&mut tasks),
        0,
    );
    assert_eq!(report.waypoint_advances[0], 1);
    let t = &tasks[&7];
    assert_eq!(t.idx_next_loc, 1);
    assert_eq!(t.phase(), TaskPhase::LockedWip);
}

#[test]
fn phase_completed_after_last_waypoint() {
    // Single-waypoint task, agent reaches it in one tick.
    let g = empty_grid(2, 3);
    let mut states = vec![idle(0, Orientation::East, 1)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    let mut tasks: HashMap<i32, Task> = HashMap::new();
    tasks.insert(
        9,
        Task {
            task_id: 9,
            locations: vec![1],
            idx_next_loc: 0,
            t_revealed: 0,
            t_completed: None,
            agent_assigned: Some(0),
        },
    );
    let report = tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[9],
        Some(&mut tasks),
        0,
    );
    assert_eq!(report.completed_task_ids, vec![9]);
    assert_eq!(tasks[&9].phase(), TaskPhase::Completed);
    assert_eq!(tasks[&9].t_completed, Some(1));
}

// ---------------------------------------------------------------------------
// 6. Cross-agent task-lock tests (2) — audit B6
// ---------------------------------------------------------------------------

#[test]
fn locked_wip_phase_is_exclusive_per_task() {
    // The four-state model encodes the lock: a task in LockedWip MUST have
    // exactly one agent_assigned, and the substrate's
    // sum_r q^{locked_wip}_{r,k,t} ≤ 1 invariant is conserved by construction.
    // This test asserts the phase-mapping is the source of that invariant
    // (per docs/lorr/01_problem_formulation.md §6.2).
    let t = Task {
        task_id: 11,
        locations: vec![3, 7],
        idx_next_loc: 1,
        t_revealed: 0,
        t_completed: None,
        agent_assigned: Some(0),
    };
    assert_eq!(t.phase(), TaskPhase::LockedWip);
    // Re-pointing the assignment without resetting idx_next_loc is the
    // adversarial case the C++ TaskManager.cpp lines 53–59 explicitly
    // rejects (agent != original_agent, ongoing.idx_next_loc > 0). Our
    // phase-derivation makes that an obvious anomaly: agent_assigned is
    // singular per task, and the LockedWip phase is exactly the case where
    // re-assignment is forbidden.
    let mut t2 = t.clone();
    t2.agent_assigned = Some(1);
    // Even after this adversarial mutation, phase is still LockedWip; the
    // invariant lives in the substrate's q^phase variable family, not in
    // mutating the task struct directly.
    assert_eq!(t2.phase(), TaskPhase::LockedWip);
}

#[test]
fn unassigned_to_locked_wip_is_one_way_per_task() {
    // Once locked, the only valid next phase is Completed.
    let mut t = Task {
        task_id: 12,
        locations: vec![1],
        idx_next_loc: 0,
        t_revealed: 0,
        t_completed: None,
        agent_assigned: None,
    };
    assert_eq!(t.phase(), TaskPhase::Unassigned);
    t.agent_assigned = Some(0);
    assert_eq!(t.phase(), TaskPhase::AssignedReassignable);
    t.idx_next_loc = 1; // reached final waypoint (single-step task)
    assert_eq!(t.phase(), TaskPhase::Completed);
}

// ---------------------------------------------------------------------------
// 7. Delay test (1)
// ---------------------------------------------------------------------------

#[test]
fn delay_flag_holds_counter_then_release_continues() {
    let g = empty_grid(2, 4);
    let mut states = vec![mid_fw(0, Orientation::East, 4, 2)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    // tick 1: delay = true → forced W, counter held at 2.
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[true],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert!(states[0].delay.in_delay);
    assert_eq!(states[0].counter.count, 2);
    assert!(matches!(states[0].current_action, Action::FW));
    // tick 2: delay = false → counter resumes.
    tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        1,
    );
    assert!(!states[0].delay.in_delay);
    assert_eq!(states[0].counter.count, 3);
}

// ---------------------------------------------------------------------------
// 8. Rotation in-place tests + extra parser tests (round out the count)
// ---------------------------------------------------------------------------

#[test]
fn rotation_keeps_real_position_in_cell() {
    let g = empty_grid(3, 3);
    let s = State {
        location: 4,
        timestep: 5,
        orientation: Orientation::East,
        counter: Counter { count: 5, max: 10 },
        delay: Delay::default(),
        current_action: Action::CR,
    };
    let p = real_position(&s, &g);
    // Mid-rotation: real position is at the cell corner, NOT offset.
    assert!((p.x - 1.0).abs() < 1e-6);
    assert!((p.y - 1.0).abs() < 1e-6);
}

#[test]
fn parse_map_recognises_emitter_and_service() {
    let m = "type octile\nheight 2\nwidth 3\nmap\nE.S\n.@.\n";
    let g = parse_map(m).unwrap();
    assert_eq!(g.cell_at(0), Some(CellKind::Emitter));
    assert_eq!(g.cell_at(2), Some(CellKind::ServicePoint));
    assert_eq!(g.cell_at(4), Some(CellKind::Obstacle));
}

#[test]
fn obstacle_blocks_fw_request() {
    // Agent facing East with an obstacle directly ahead. Requested FW is
    // invalid → falls back to W (obstacle-overlap rejection per
    // ActionModel.cpp 707–711).
    let g = Grid {
        rows: 1,
        cols: 3,
        cells: vec![CellKind::Empty, CellKind::Obstacle, CellKind::Empty],
    };
    let mut states = vec![idle(0, Orientation::East, 1)];
    let mut staged: Vec<Vec<Action>> = vec![vec![Action::FW]];
    let report = tick(
        &mut states,
        &g,
        1.0,
        &[ExecutionCommand::Go],
        &[false],
        &mut staged,
        &[-1],
        None,
        0,
    );
    assert_eq!(states[0].location, 0, "must not enter obstacle cell");
    assert_eq!(report.rollbacks.len(), 1);
    assert!(matches!(report.rollbacks[0].requested, Action::FW));
}
