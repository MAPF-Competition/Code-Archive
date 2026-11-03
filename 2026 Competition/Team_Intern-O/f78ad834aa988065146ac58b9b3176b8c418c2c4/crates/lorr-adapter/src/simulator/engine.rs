//! 2026 LoRR `tick(...)` — applies one execution-tick advance to a
//! per-agent `State` vector and updates the task pool.
//!
//! per `src/Simulator.cpp` lines 127–223 (top-level tick
//! orchestration), `src/ActionModel.cpp` lines 445–518
//! (`result_state` — single-agent state advance) and lines 670–794
//! (`step` — multi-agent dependency-resolved advance), and
//! `src/TaskManager.cpp` lines 131–222 (`update_tasks`).
//!
//! The kernel decodes the canonical tick. It does not search.
//!
//! ## Semantic gotchas (from C++)
//!
//! 1. **Action commitment** (`ActionModel.cpp` lines 461–470): if
//!    `prev.counter.count > 0 && prev.current_action != NA`, the only
//!    command that can interrupt the in-progress action is `W` (which
//!    *pauses*, leaving the counter untouched). Any other command
//!    silently continues `prev.current_action`.
//! 2. **STOP / delay**: per `Simulator.cpp` lines 159–177, both `STOP` and
//!    `delay.inDelay` collapse to `Action::W`. They differ in receipt
//!    bookkeeping: STOP is an executor command; delay is an environmental
//!    event. The simulator's per-agent state evolution treats them the
//!    same.
//! 3. **Counter idle**: the counter only advances on a non-W executed
//!    action OR when `prev.counter.count > 0` continues an in-progress
//!    action. A `W` command on an idle agent (`current_action == NA`,
//!    `counter == 0`) does NOT advance the counter — see `result_state`
//!    at line 511–514.
//! 4. **Post-step staged dequeue** (`Simulator.cpp` lines 200–218): the
//!    head of `staged_actions[k]` is popped iff the agent's location or
//!    orientation actually changed (rotation completion, FW completion)
//!    OR the staged action was `W` and the executed action was `W`.
//! 5. **`update_tasks` runs after the action transition**, not before
//!    (`Simulator.cpp` line 187, then `TaskManager::update_tasks` is
//!    called by `MAPFCompetitionSystem`; per `CLAUDE.md` §5.3 the LP-tick
//!    Pickup event fires at the post-action position, i.e. LP-tick `t+1`).

use std::collections::HashMap;

use super::collision::{bubble_overlap_obstacle, bubble_overlap_swept};
use super::types::{Action, ExecutionCommand, Grid, State, Task};

/// Per-agent rollback record for one tick. `requested` was the action the
/// executor asked for; `executed` was what actually happened (W if rolled
/// back). Used by callers to populate replay receipts and ILP residuals.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ActionRollback {
    pub agent_id: u32,
    pub requested: Action,
    pub executed: Action,
}

/// Report returned by `tick(...)`. Mirrors the data the C++ simulator
/// surfaces post-step (next states, completed-task ids, rolled-back agents).
#[derive(Debug, Clone, Default)]
pub struct TickReport {
    /// Agents whose requested action was rejected and replaced with `W`
    /// during dependency resolution.
    pub rollbacks: Vec<ActionRollback>,
    /// Task ids that completed during this tick (one entry per
    /// agent that hit its final waypoint).
    pub completed_task_ids: Vec<i32>,
    /// Per-agent `idx_next_loc` value AFTER this tick (records errand
    /// progress, including partial waypoint reaches that do not yet
    /// complete the task — useful for substrate phase tracking, audit B5).
    /// `0` if the agent is unassigned or did not advance this tick.
    pub waypoint_advances: Vec<u32>,
}

/// Apply one execution tick. Mutates `states` and (optionally) the assigned
/// `tasks` task pool in place. Returns a `TickReport` describing rollbacks
/// and task progress.
///
/// `commands` is the per-agent executor command (GO/STOP).
/// `delay_flags` is the per-agent pre-sampled delay flag for this tick (per
/// audit B2: the simulator does NOT sample delays itself; the caller passes
/// them in). Use a slice of `false` for the deterministic, no-delay test
/// path.
/// `staged_actions` is the per-agent FIFO queue head consumed under GO
/// (mirroring `Simulator::staged_actions[k]`). The caller manages queue
/// state across ticks; this function pops the head when the C++ would.
/// `current_assignment` is the per-agent task id (or `-1` for unassigned),
/// per `TaskManager::current_assignment`. `tasks` is the task pool indexed
/// by task id (or `None` if no task tracking is desired in this call).
///
/// Per CLAUDE.md §4 #6: arguments are passed in a fixed, documented order.
#[allow(clippy::too_many_arguments)]
pub fn tick(
    states: &mut Vec<State>,
    grid: &Grid,
    agent_size: f32,
    commands: &[ExecutionCommand],
    delay_flags: &[bool],
    staged_actions: &mut [Vec<Action>],
    current_assignment: &[i32],
    tasks: Option<&mut HashMap<i32, Task>>,
    timestep: i32,
) -> TickReport {
    assert_eq!(states.len(), commands.len(), "commands length mismatch");
    assert_eq!(
        states.len(),
        delay_flags.len(),
        "delay_flags length mismatch"
    );
    assert_eq!(
        states.len(),
        staged_actions.len(),
        "staged_actions length mismatch"
    );
    let n = states.len();

    // 1. Apply delays (treat in-delay agents as W per `Simulator.cpp` line 174).
    for (i, s) in states.iter_mut().enumerate() {
        s.delay.in_delay = delay_flags[i];
    }

    // 2. Resolve requested per-agent action from (command, delay, staged head)
    //    per `Simulator.cpp` lines 159–177.
    let prev_states: Vec<State> = states.clone();
    let mut requested: Vec<Action> = vec![Action::W; n];
    for i in 0..n {
        if states[i].delay.in_delay {
            requested[i] = Action::W;
        } else {
            match commands[i] {
                ExecutionCommand::Go => {
                    requested[i] = staged_actions[i].first().copied().unwrap_or(Action::W);
                }
                ExecutionCommand::Stop => {
                    requested[i] = Action::W;
                }
            }
        }
    }

    // 3. Compute requested-next states and wait-next states via grid-aware
    //    `result_state`. The wait state is the safe fallback when an
    //    agent's requested motion is rejected (per `ActionModel.cpp` line
    //    389–392 — the `chose_requested = false` branch falls back to
    //    `wait_states[i]`).
    let requested_states: Vec<State> = (0..n)
        .map(|i| result_state(&prev_states[i], requested[i], grid))
        .collect();
    let wait_states: Vec<State> = (0..n)
        .map(|i| result_state(&prev_states[i], Action::W, grid))
        .collect();

    // 4. Validate each requested motion against bounds + hard obstacles
    //    (boundary clip + obstacle-overlap on the swept bubble) per
    //    `ActionModel.cpp` lines 703–717.
    let total = (grid.rows * grid.cols) as i32;
    let mut requested_valid = vec![true; n];
    for i in 0..n {
        if requested_states[i].location < 0 || requested_states[i].location >= total {
            requested_valid[i] = false;
            continue;
        }
        if bubble_overlap_obstacle(&requested_states[i], grid, agent_size)
            || swept_hits_obstacle(&prev_states[i], &requested_states[i], grid, agent_size)
        {
            requested_valid[i] = false;
        }
    }

    // 5. Pairwise collision check. Conservative iterative rollback: if
    //    agent i's requested motion collides with the chosen motion of
    //    any other j (j != i), agent i falls back to its wait motion.
    //    Iterate to a fixpoint.
    //
    //    NOTE: the C++ `step` performs a full recursive
    //    dependency-resolution DAG (`ActionModel.cpp` lines 309–426) that
    //    allows linear "leave → follow" chains to commit. Modelling that
    //    fully is out of A2.1 scope (it duplicates the substrate's pricing
    //    DP). For A2.1 the conservative rollback always returns SAFE
    //    post-states — this is anchor-correct (every state passes
    //    `sanity_check_states` because no two chosen motions overlap), but
    //    can be slightly more conservative than the C++. Audit follow-up:
    //    surface the C++ chain-resolution as a separate "permissive"
    //    mode under A2.2.
    let mut chose_requested = vec![true; n];
    for (i, valid) in requested_valid.iter().enumerate() {
        if !valid {
            chose_requested[i] = false;
        }
    }
    loop {
        let mut changed = false;
        for i in 0..n {
            if !chose_requested[i] {
                continue;
            }
            let a_prev = &prev_states[i];
            let a_next = &requested_states[i];
            for j in 0..n {
                if i == j {
                    continue;
                }
                let b_prev = &prev_states[j];
                let b_next = if chose_requested[j] {
                    &requested_states[j]
                } else {
                    &wait_states[j]
                };
                if bubble_overlap_swept(a_prev, a_next, b_prev, b_next, grid, agent_size) {
                    chose_requested[i] = false;
                    changed = true;
                    break;
                }
            }
        }
        if !changed {
            break;
        }
    }

    // 6. Build the executed action vector and final next-state vector.
    let mut executed = vec![Action::W; n];
    let mut next_states = wait_states.clone();
    let mut rollbacks: Vec<ActionRollback> = Vec::new();
    for i in 0..n {
        if chose_requested[i] {
            executed[i] = requested[i];
            next_states[i] = requested_states[i];
        } else {
            executed[i] = Action::W;
            next_states[i] = wait_states[i];
            if requested[i] != Action::W {
                rollbacks.push(ActionRollback {
                    agent_id: i as u32,
                    requested: requested[i],
                    executed: Action::W,
                });
            }
        }
        next_states[i].timestep = timestep + 1;
    }

    // 7. Update staged-actions queues per `Simulator.cpp` lines 200–218.
    for k in 0..n {
        if staged_actions[k].is_empty() {
            continue;
        }
        let head = staged_actions[k][0];
        let pop = if head == Action::W && executed[k] == Action::W {
            true
        } else {
            prev_states[k].location != next_states[k].location
                || prev_states[k].orientation != next_states[k].orientation
        };
        if pop {
            staged_actions[k].remove(0);
        }
    }

    // 8. Apply post-step task updates per `TaskManager::check_finished_tasks`
    //    + `update_tasks` (`TaskManager.cpp` lines 131–222).
    let mut completed_task_ids = Vec::new();
    let mut waypoint_advances = vec![0u32; n];
    if let Some(tasks_map) = tasks {
        for k in 0..n {
            let task_id = current_assignment[k];
            if task_id < 0 {
                continue;
            }
            if let Some(task) = tasks_map.get_mut(&task_id) {
                let next_waypoint = task.next_loc();
                if next_waypoint == Some(next_states[k].location) {
                    task.idx_next_loc += 1;
                    waypoint_advances[k] = task.idx_next_loc;
                    if task.is_finished() {
                        task.t_completed = Some(timestep + 1);
                        completed_task_ids.push(task.task_id);
                    }
                }
            }
        }
    }

    // 9. Commit next states.
    *states = next_states;

    TickReport {
        rollbacks,
        completed_task_ids,
        waypoint_advances,
    }
}

/// Single-agent state advance per `src/ActionModel.cpp`
/// lines 454–518 (`result_state`), made grid-aware so FW completion
/// computes the new flat location via `cols`.
///
/// Action commitment: if `prev.counter.count > 0 && prev.current_action !=
/// NA`, only `W` can pause; any other command continues
/// `prev.current_action`.
pub fn result_state(prev: &State, action: Action, grid: &Grid) -> State {
    let mut next = *prev;
    next.timestep = prev.timestep + 1;

    let mut new_location = prev.location;
    let mut new_orientation = prev.orientation;
    let mut executed_action = action;

    if prev.counter.count > 0 && !matches!(prev.current_action, Action::NA) {
        if matches!(action, Action::W) {
            // Wait pauses an in-progress action; counter unchanged, state preserved.
            return next;
        }
        executed_action = prev.current_action;
    }

    let cols = grid.cols as i32;

    match executed_action {
        Action::FW => {
            let completed = next.counter.tick();
            if completed {
                let (dc, dr) = prev.orientation.delta_xy();
                new_location = prev.location + dr * cols + dc;
                next.current_action = Action::NA;
            } else {
                next.current_action = Action::FW;
            }
        }
        Action::CR => {
            let completed = next.counter.tick();
            if completed {
                new_orientation = prev.orientation.cr();
                next.current_action = Action::NA;
            } else {
                next.current_action = Action::CR;
            }
        }
        Action::CCR => {
            let completed = next.counter.tick();
            if completed {
                new_orientation = prev.orientation.ccr();
                next.current_action = Action::NA;
            } else {
                next.current_action = Action::CCR;
            }
        }
        Action::W | Action::NA => {
            // W on idle (counter == 0, current_action == NA): no counter
            // advance, no state change. On in-progress agent (handled
            // above by the early return when prev.counter.count > 0),
            // current_action is preserved. The C++ at line 511–514 mirrors
            // this exactly.
            next.current_action = if prev.counter.count > 0 {
                prev.current_action
            } else {
                Action::NA
            };
        }
    }

    next.location = new_location;
    next.orientation = new_orientation;
    next
}

/// Whether the swept bubble of an agent moving from `prev` to `next` would
/// pass through an obstacle cell. Per `ActionModel.cpp` lines 210–235 +
/// 188–208 — the obstacle is treated as a stationary unit-size box.
fn swept_hits_obstacle(prev: &State, next: &State, grid: &Grid, agent_size: f32) -> bool {
    use super::collision::real_position;
    let p0 = real_position(prev, grid);
    let p1 = real_position(next, grid);
    let cols = grid.cols as i32;
    let rows = grid.rows as i32;

    let min_x = p0.x.min(p1.x);
    let min_y = p0.y.min(p1.y);
    let max_x = p0.x.max(p1.x) + agent_size;
    let max_y = p0.y.max(p1.y) + agent_size;

    let c0 = (min_x.floor() as i32).max(0);
    let r0 = (min_y.floor() as i32).max(0);
    let c1 = ((max_x.ceil() as i32) - 1).min(cols - 1);
    let r1 = ((max_y.ceil() as i32) - 1).min(rows - 1);

    for rr in r0..=r1 {
        for cc in c0..=c1 {
            let loc = rr * cols + cc;
            if !grid.cell_at(loc).is_some_and(|k| k.is_obstacle()) {
                continue;
            }
            // Agent (size `agent_size`) vs stationary obstacle (size 1).
            // Bubble–bubble overlap on x ⇔ d_x ∈ (-obs_size, agent_size).
            let d0x = p0.x - cc as f32;
            let d0y = p0.y - rr as f32;
            let dvx = p1.x - p0.x;
            let dvy = p1.y - p0.y;
            if let (Some((tx0, tx1)), Some((ty0, ty1))) = (
                intersect_open(d0x, dvx, -1.0, agent_size),
                intersect_open(d0y, dvy, -1.0, agent_size),
            ) {
                if tx0.max(ty0) <= tx1.min(ty1) {
                    return true;
                }
            }
        }
    }
    false
}

fn intersect_open(d0: f32, dv: f32, lower: f32, upper: f32) -> Option<(f32, f32)> {
    let eps = 1e-6;
    if dv > -eps && dv < eps {
        if d0 > lower + eps && d0 < upper - eps {
            return Some((0.0, 1.0));
        }
        return None;
    }
    let mut t0 = (lower - d0) / dv;
    let mut t1 = (upper - d0) / dv;
    if t0 > t1 {
        std::mem::swap(&mut t0, &mut t1);
    }
    let teps = eps / dv.abs();
    t0 += teps;
    t1 -= teps;
    let t0 = t0.max(0.0);
    let t1 = t1.min(1.0);
    if t0 <= t1 {
        Some((t0, t1))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::super::types::{Action, CellKind, Counter, Delay, Grid, Orientation, State};
    use super::*;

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

    #[test]
    fn rotate_cr_advances_orientation_after_d_ticks() {
        let g = empty_grid(3, 3);
        let mut s = idle(4, Orientation::East, 3);
        for _ in 0..2 {
            s = result_state(&s, Action::CR, &g);
        }
        assert!(matches!(s.current_action, Action::CR));
        assert_eq!(s.orientation, Orientation::East);
        assert!(s.counter.count > 0);
        s = result_state(&s, Action::CR, &g);
        assert_eq!(s.orientation, Orientation::South);
        assert_eq!(s.counter.count, 0);
        assert!(matches!(s.current_action, Action::NA));
    }

    #[test]
    fn fw_completes_with_grid_aware_helper() {
        let g = empty_grid(3, 3);
        let mut s = idle(4, Orientation::East, 2);
        s = result_state(&s, Action::FW, &g);
        assert_eq!(s.location, 4);
        assert_eq!(s.counter.count, 1);
        assert!(matches!(s.current_action, Action::FW));
        s = result_state(&s, Action::FW, &g);
        assert_eq!(s.location, 5);
        assert_eq!(s.counter.count, 0);
        assert!(matches!(s.current_action, Action::NA));
    }
}
