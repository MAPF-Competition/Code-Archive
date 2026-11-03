//! 2026 LoRR simulator core types.
//!
//! per `inc/States.h` (`State`, `Action`, `ExecutionCommand`),
//! `inc/Counter.h` (`Counter`), `inc/Delay.h` (`Delay`),
//! `inc/Plan.h` (`Plan`), `inc/Tasks.h` (`Task`),
//! `src/Grid.cpp` (map parser format), and
//! `docs/lorr/01_problem_formulation.md` §6.1 (four-state phase model).
//!
//! Field order in the Rust types mirrors the C++ structs so a future canonical
//! serializer (Phase 0 already provides the byte-stable serializer; the
//! adapter only needs to enumerate fields in a fixed, documented order — see
//! `CLAUDE.md` §4 #6 — no silent endianness/ordering assumptions).

use std::convert::TryFrom;

/// Cardinal orientation per `inc/States.h` lines 7–14:
/// `0:east, 1:south, 2:west, 3:north`. The integer encoding is load-bearing
/// because rotations advance via `(prev.orientation + 1) % 4` (CR) and
/// `(prev.orientation - 1 + 4) % 4` (CCR), per
/// `src/ActionModel.cpp` lines 484–510.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum Orientation {
    East = 0,
    South = 1,
    West = 2,
    North = 3,
}

impl Orientation {
    /// Returns `(dcol, drow)` per `src/ActionModel.cpp` lines 538–545:
    /// east = +x (col +1), south = +y (row +1), west = -x, north = -y.
    pub fn delta_xy(self) -> (i32, i32) {
        match self {
            Orientation::East => (1, 0),
            Orientation::South => (0, 1),
            Orientation::West => (-1, 0),
            Orientation::North => (0, -1),
        }
    }

    /// Clockwise rotation per ActionModel.cpp line 488: `(prev + 1) % 4`.
    pub fn cr(self) -> Orientation {
        match self {
            Orientation::East => Orientation::South,
            Orientation::South => Orientation::West,
            Orientation::West => Orientation::North,
            Orientation::North => Orientation::East,
        }
    }

    /// Counter-clockwise per ActionModel.cpp lines 501–504.
    pub fn ccr(self) -> Orientation {
        match self {
            Orientation::East => Orientation::North,
            Orientation::North => Orientation::West,
            Orientation::West => Orientation::South,
            Orientation::South => Orientation::East,
        }
    }
}

impl TryFrom<i32> for Orientation {
    type Error = ();

    fn try_from(v: i32) -> Result<Self, ()> {
        match v {
            0 => Ok(Orientation::East),
            1 => Ok(Orientation::South),
            2 => Ok(Orientation::West),
            3 => Ok(Orientation::North),
            _ => Err(()),
        }
    }
}

/// Action set per `inc/common.h` line 48: `{FW, CR, CCR, W, NA}`.
///
/// `NA` = no current action (used in `State.current_action` to mark "between
/// actions"; never appears as a planner request). Wait (`W`) is both a
/// planner-emitted action and the implicit fallback under STOP / delay (per
/// `src/Simulator.cpp` lines 159–177).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum Action {
    /// Forward — translate one cell along the current orientation.
    FW = 0,
    /// Clockwise rotate (90 degrees).
    CR = 1,
    /// Counter-clockwise rotate (90 degrees).
    CCR = 2,
    /// Wait (no-op).
    W = 3,
    /// Not-an-action — only valid in `State.current_action` between completed actions.
    NA = 4,
}

/// Per-tick command from the executor to a single agent, per
/// `inc/common.h` line 50 and `Simulator.cpp` line 159.
///
/// `GO` consumes the head of the staged-actions queue; `STOP` forces a wait
/// (the staged action stays, counter unchanged for in-progress actions).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ExecutionCommand {
    Go = 0,
    Stop = 1,
}

/// Counter per `inc/Counter.h` lines 4–22.
///
/// `count` advances 0..max; on `count >= max` the action completes and the
/// counter resets to 0. `max <= 0` is invalid (the C++ throws). Per `CLAUDE.md`
/// §4 #6 we keep field order stable; per audit B4, `Counter` is part of the
/// state the pricing DP must respect (action commitment).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Counter {
    pub count: u32,
    pub max: u32,
}

impl Counter {
    pub fn new(max: u32) -> Counter {
        Counter { count: 0, max }
    }

    /// Increment the counter; returns `true` if the action completes (count
    /// rolls over to 0). Mirrors `Counter::tick` at `Counter.h` lines 9–22.
    pub fn tick(&mut self) -> bool {
        debug_assert!(self.max > 0, "max counter must be > 0");
        self.count += 1;
        if self.count >= self.max {
            self.count = 0;
            true
        } else {
            false
        }
    }
}

/// Default agent counter `d = 10`, per `Input_Output_Format.md` line 41
/// (`agentCounter` default).
pub const DEFAULT_MAX_COUNTER: u32 = 10;

/// Convenience wrapper for the per-instance max counter (`agentCounter`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct MaxCounter(pub u32);

impl Default for MaxCounter {
    fn default() -> Self {
        MaxCounter(DEFAULT_MAX_COUNTER)
    }
}

/// Delay flag per `inc/Delay.h`. Only `inDelay` is observed by the
/// participant code (the `min/max` fields are runtime state of the C++
/// generator, hidden per `Input_Output_Format.md` line 66).
///
/// Per audit B2 / CLAUDE.md spec: the simulator does NOT generate delays
/// itself. `tick(...)` accepts a pre-sampled `delay_flags: &[bool]` slice.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub struct Delay {
    pub in_delay: bool,
}

/// Per-agent simulator state per `inc/States.h` lines 7–14.
///
/// `location` is the row-major flat index (`row * cols + col`) per
/// `Grid.cpp` line 59. `orientation` is the canonical 0..3 enum.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct State {
    pub location: i32,
    pub timestep: i32,
    pub orientation: Orientation,
    pub counter: Counter,
    pub delay: Delay,
    pub current_action: Action,
}

impl State {
    /// Construct a fresh, idle state at the given `location` / `orientation`
    /// with `current_action = NA` and `counter.count = 0`. Mirrors the C++
    /// default state used at simulator init (`States.h` line 50–55).
    pub fn at(location: i32, orientation: Orientation, max_counter: u32) -> State {
        State {
            location,
            timestep: 0,
            orientation,
            counter: Counter::new(max_counter),
            delay: Delay::default(),
            current_action: Action::NA,
        }
    }
}

/// Cell type per `Input_Output_Format.md` lines 79–87.
///
/// `Empty` (`.`), `Obstacle` (`@` or `T`), `Emitter` (`E` — delivery point),
/// `ServicePoint` (`S` — pickup point). Emitters and service points are
/// traversable; obstacles are not. The C++ collapses E/S into "free" in
/// `Grid.cpp` lines 59–63 (we keep them distinct for the substrate's
/// task-service gadgets, per `01_problem_formulation.md` §6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CellKind {
    Empty,
    Obstacle,
    Emitter,
    ServicePoint,
}

impl CellKind {
    /// Whether the cell is traversable. Mirrors the C++ map[id] != 1 check
    /// (`ActionModel.cpp` line 223).
    pub fn is_traversable(self) -> bool {
        !matches!(self, CellKind::Obstacle)
    }

    /// Whether the cell is an obstacle. Equivalent to `map[id] == 1`.
    pub fn is_obstacle(self) -> bool {
        matches!(self, CellKind::Obstacle)
    }
}

/// Grid map per `src/Grid.cpp` (header `type octile / height / width
/// / map`, then `rows` lines of cell symbols, row-major).
#[derive(Debug, Clone)]
pub struct Grid {
    pub rows: u32,
    pub cols: u32,
    /// Row-major flat array of length `rows * cols`. `cells[r*cols + c]` is
    /// the cell at (row=r, col=c).
    pub cells: Vec<CellKind>,
}

impl Grid {
    /// Returns the cell kind at flat location `loc = row*cols + col`.
    pub fn cell_at(&self, loc: i32) -> Option<CellKind> {
        if loc < 0 {
            return None;
        }
        self.cells.get(loc as usize).copied()
    }

    pub fn rows_cols(&self) -> (u32, u32) {
        (self.rows, self.cols)
    }

    /// Convert a (row, col) pair to a flat location index. Returns `None` if
    /// out of bounds.
    pub fn flat(&self, row: i32, col: i32) -> Option<i32> {
        if row < 0 || col < 0 || (row as u32) >= self.rows || (col as u32) >= self.cols {
            return None;
        }
        Some(row * self.cols as i32 + col)
    }

    /// Decompose a flat location into `(row, col)`.
    pub fn rc(&self, loc: i32) -> (i32, i32) {
        let cols = self.cols as i32;
        (loc / cols, loc % cols)
    }
}

/// Plan staged for execution per `inc/Plan.h` lines 1–10.
///
/// `actions[agent_id]` is a FIFO queue of pending atomic actions for that
/// agent. The executor consumes the head on every `GO` tick (per
/// `Simulator.cpp` lines 161–168), and the simulator pops it after the
/// agent has actually committed to that action's transition (post-step
/// dequeue at `Simulator.cpp` lines 200–218).
#[derive(Debug, Clone, Default)]
pub struct Plan {
    pub actions: Vec<Vec<Action>>,
}

impl Plan {
    pub fn new(num_agents: usize) -> Plan {
        Plan {
            actions: vec![Vec::new(); num_agents],
        }
    }
}

/// Four-state phase model per `docs/lorr/01_problem_formulation.md` §6.1
/// and `inc/Tasks.h` + `src/TaskManager.cpp` semantics
/// (specifically `idx_next_loc`, `agent_assigned`, `t_completed`).
///
/// - `Unassigned`: task in the pool, no agent committed.
/// - `AssignedReassignable`: assigned to an agent but `idx_next_loc == 0`
///   (first errand not yet reached). Per `TaskManager.cpp` line 46, the
///   scheduler may reassign while in this phase.
/// - `LockedWip`: `idx_next_loc > 0` — agent has reached at least the first
///   waypoint; reassignment is now forbidden (`TaskManager.cpp` lines 46–51,
///   53–59). Audit B6: `Σ_r q^{locked_wip}_{r,k,t} ≤ 1`.
/// - `Completed`: every waypoint reached; `t_completed` set; task removed
///   from `ongoing_tasks` (`TaskManager.cpp` lines 142–148).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TaskPhase {
    Unassigned,
    AssignedReassignable,
    LockedWip,
    Completed,
}

/// Task per `inc/Tasks.h` lines 4–62.
///
/// `locations` is the ordered errand sequence (pickup → ... → delivery);
/// `idx_next_loc` advances each time the assigned agent reaches the next
/// waypoint (`TaskManager.cpp` lines 137–141). When `idx_next_loc ==
/// locations.len()`, the task is `Completed`.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct Task {
    pub task_id: i32,
    pub locations: Vec<i32>,
    pub idx_next_loc: u32,
    pub t_revealed: i32,
    pub t_completed: Option<i32>,
    pub agent_assigned: Option<i32>,
}

impl Task {
    /// Phase derived from `idx_next_loc`, `agent_assigned`, `t_completed`,
    /// per the mapping in `01_problem_formulation.md` §6.1 and
    /// `TaskManager.cpp` field semantics.
    pub fn phase(&self) -> TaskPhase {
        if self.t_completed.is_some() || self.idx_next_loc as usize >= self.locations.len() {
            TaskPhase::Completed
        } else if self.agent_assigned.is_none() {
            TaskPhase::Unassigned
        } else if self.idx_next_loc == 0 {
            TaskPhase::AssignedReassignable
        } else {
            TaskPhase::LockedWip
        }
    }

    /// Mirror of `Task::is_finished` (`Tasks.h` lines 30–33).
    pub fn is_finished(&self) -> bool {
        self.idx_next_loc as usize >= self.locations.len()
    }

    /// Mirror of `Task::get_next_loc` (`Tasks.h` lines 17–28). Returns
    /// `None` if already finished.
    pub fn next_loc(&self) -> Option<i32> {
        self.locations.get(self.idx_next_loc as usize).copied()
    }
}

/// Per-instance agent-bubble side length, default `1.0` per
/// `Input_Output_Format.md` line 40.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AgentSize(pub f32);

impl Default for AgentSize {
    fn default() -> Self {
        AgentSize(1.0)
    }
}
