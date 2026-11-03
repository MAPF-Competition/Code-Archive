//! 2026 geometric square-bubble collision predicate.
//!
//! per `docs/lorr/06_geometric_collision_model.md` §1, §3
//! (bubble overlap + cross-reference to the C++ check),
//! `src/ActionModel.cpp` lines 137–208 (the canonical predicate),
//! and `src/ActionModel.cpp` lines 520–553 (`get_real_locations`).
//!
//! These functions classify whether two agent bubbles overlap. They never
//! search; they evaluate a closed-form predicate. Per `CLAUDE.md` §4 #1
//! (internality), the predicate is a function of `Σ_Π` (`y` variables in
//! §12 of the engg anchor) — no sidecar collision penalties.
//!
//! The `static` variants (`bubble_overlap`) check the discrete-tick
//! snapshot. The `swept` variant (`bubble_overlap_swept`) checks the
//! continuous-tick window between two state snapshots.

use super::types::{Action, Grid, Orientation, State};

/// Tolerance per `inc/ActionModel.h` line 49 (`_overlap_eps`).
pub const OVERLAP_EPS: f32 = 1e-4;

/// Inner tolerance for the linear-interval intersection per
/// `ActionModel.cpp` line 162 (`eps = 1e-6f`).
const INTERVAL_EPS: f32 = 1e-6;

/// The continuous "real position" `(x, y)` of a state per
/// `ActionModel.cpp` lines 520–553 (`get_real_locations`).
///
/// Only `current_action == FW` with `counter > 0` produces a translational
/// offset (rotations stay in-cell). Coordinates: `+x = east, +y = south`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RealPosition {
    pub x: f32,
    pub y: f32,
}

/// Compute the real position of a single agent's state.
///
/// per `src/ActionModel.cpp` lines 520–553. Returns `(col, row)`
/// at the cell corner plus a `counter / max` offset along the orientation
/// axis when (and only when) `current_action == FW` with `counter > 0`.
pub fn real_position(state: &State, grid: &Grid) -> RealPosition {
    let cols = grid.cols as i32;
    let row = state.location / cols;
    let col = state.location % cols;
    let mut x = col as f32;
    let mut y = row as f32;

    if matches!(state.current_action, Action::FW)
        && state.counter.max > 0
        && state.counter.count > 0
    {
        let frac = state.counter.count as f32 / state.counter.max as f32;
        match state.orientation {
            Orientation::East => x += frac,
            Orientation::South => y += frac,
            Orientation::West => x -= frac,
            Orientation::North => y -= frac,
        }
    }
    RealPosition { x, y }
}

/// Static (post-step / snapshot) bubble-overlap predicate per
/// `ActionModel.cpp` lines 656–658 — the body of `sanity_check_states`.
///
/// Equivalent to:
/// ```text
/// ri.min_x < rj.max_x - eps && ri.max_x > rj.min_x + eps &&
/// ri.min_y < rj.max_y - eps && ri.max_y > rj.min_y + eps
/// ```
///
/// where `ri.min_{x,y} = real_i.{x,y}` and `ri.max_{x,y} = real_i.{x,y} +
/// agent_size` (corner-anchored, NOT centered — see
/// `06_geometric_collision_model.md` §3.3).
pub fn bubble_overlap(a: &State, b: &State, grid: &Grid, agent_size: f32) -> bool {
    let ra = real_position(a, grid);
    let rb = real_position(b, grid);
    let eps = OVERLAP_EPS;

    let a_min_x = ra.x;
    let a_max_x = ra.x + agent_size;
    let a_min_y = ra.y;
    let a_max_y = ra.y + agent_size;
    let b_min_x = rb.x;
    let b_max_x = rb.x + agent_size;
    let b_min_y = rb.y;
    let b_max_y = rb.y + agent_size;

    a_min_x < b_max_x - eps
        && a_max_x > b_min_x + eps
        && a_min_y < b_max_y - eps
        && a_max_y > b_min_y + eps
}

/// Open-linear-interval intersection per `ActionModel.cpp` lines 160–186
/// (`intersect_open_linear_interval`). Returns `Some((t0, t1))` with the
/// (clipped, eps-tightened) `[t0, t1]` interval where the relative
/// position `d0 + t * dv` stays strictly inside `(lower, upper)`. `None`
/// means no intersection.
fn intersect_open_linear_interval(d0: f32, dv: f32, lower: f32, upper: f32) -> Option<(f32, f32)> {
    let eps = INTERVAL_EPS;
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

/// Swept-bubble overlap per `ActionModel.cpp` lines 188–208
/// (`moving_boxes_collide`). Tests whether the two bubbles overlap at any
/// `tau in [0, 1]` along linear motion from `(a_prev, b_prev)` to
/// `(a_next, b_next)`.
///
/// Implementation must match the C++ byte-for-byte (modulo `f32` arithmetic
/// equivalence). The `lower / upper` bounds are `(-a.size, b.size)` per
/// the C++ literal at line 202.
pub fn bubble_overlap_swept(
    a_prev: &State,
    a_next: &State,
    b_prev: &State,
    b_next: &State,
    grid: &Grid,
    agent_size: f32,
) -> bool {
    let pa0 = real_position(a_prev, grid);
    let pa1 = real_position(a_next, grid);
    let pb0 = real_position(b_prev, grid);
    let pb1 = real_position(b_next, grid);

    // Sweep-AABB prefilter (ActionModel.cpp lines 137–149, 190–193).
    let (a_min_x, a_max_x) = (pa0.x.min(pa1.x), pa0.x.max(pa1.x) + agent_size);
    let (a_min_y, a_max_y) = (pa0.y.min(pa1.y), pa0.y.max(pa1.y) + agent_size);
    let (b_min_x, b_max_x) = (pb0.x.min(pb1.x), pb0.x.max(pb1.x) + agent_size);
    let (b_min_y, b_max_y) = (pb0.y.min(pb1.y), pb0.y.max(pb1.y) + agent_size);
    let aabb_overlap =
        a_min_x < b_max_x && a_max_x > b_min_x && a_min_y < b_max_y && a_max_y > b_min_y;
    if !aabb_overlap {
        return false;
    }

    let d0x = pa0.x - pb0.x;
    let d0y = pa0.y - pb0.y;
    let dvx = (pa1.x - pa0.x) - (pb1.x - pb0.x);
    let dvy = (pa1.y - pa0.y) - (pb1.y - pb0.y);

    // Note: the C++ uses `-a.size` and `+b.size` literally; for equal
    // bubble sizes both are `agent_size` in magnitude. We mirror that.
    let lower = -agent_size;
    let upper = agent_size;
    let (tx0, tx1) = match intersect_open_linear_interval(d0x, dvx, lower, upper) {
        Some(v) => v,
        None => return false,
    };
    let (ty0, ty1) = match intersect_open_linear_interval(d0y, dvy, lower, upper) {
        Some(v) => v,
        None => return false,
    };
    tx0.max(ty0) <= tx1.min(ty1)
}

/// Whether the agent's bubble (at its real position, side `agent_size`)
/// overlaps any obstacle cell in the grid. Mirrors the obstacle-overlap
/// half of `sanity_check_states` at `ActionModel.cpp` lines 584–609.
pub fn bubble_overlap_obstacle(state: &State, grid: &Grid, agent_size: f32) -> bool {
    let r = real_position(state, grid);
    let r_min_x = r.x;
    let r_max_x = r.x + agent_size;
    let r_min_y = r.y;
    let r_max_y = r.y + agent_size;

    let cols = grid.cols as i32;
    let rows = grid.rows as i32;
    let c0 = (r_min_x.floor() as i32).max(0);
    let r0 = (r_min_y.floor() as i32).max(0);
    let c1 = ((r_max_x.ceil() as i32) - 1).min(cols - 1);
    let r1 = ((r_max_y.ceil() as i32) - 1).min(rows - 1);

    for rr in r0..=r1 {
        for cc in c0..=c1 {
            let loc = rr * cols + cc;
            let kind = match grid.cell_at(loc) {
                Some(k) => k,
                None => continue,
            };
            if !kind.is_obstacle() {
                continue;
            }
            let o_min_x = cc as f32;
            let o_max_x = (cc as f32) + 1.0;
            let o_min_y = rr as f32;
            let o_max_y = (rr as f32) + 1.0;
            let overlap = r_min_x < o_max_x - OVERLAP_EPS
                && r_max_x > o_min_x + OVERLAP_EPS
                && r_min_y < o_max_y - OVERLAP_EPS
                && r_max_y > o_min_y + OVERLAP_EPS;
            if overlap {
                return true;
            }
        }
    }
    false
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

    fn idle_state(loc: i32, ori: Orientation) -> State {
        State {
            location: loc,
            timestep: 0,
            orientation: ori,
            counter: Counter::new(10),
            delay: Delay::default(),
            current_action: Action::NA,
        }
    }

    #[test]
    fn idle_adjacent_cells_do_not_collide() {
        // Two stationary agents at adjacent cells with size=1 share an edge
        // — eps tolerance treats this as non-conflict (06 §1.3).
        let g = empty_grid(4, 4);
        let a = idle_state(5, Orientation::East); // (1, 1)
        let b = idle_state(6, Orientation::East); // (1, 2)
        assert!(!bubble_overlap(&a, &b, &g, 1.0));
    }

    #[test]
    fn idle_same_cell_collides() {
        let g = empty_grid(4, 4);
        let a = idle_state(5, Orientation::East);
        let b = idle_state(5, Orientation::West);
        assert!(bubble_overlap(&a, &b, &g, 1.0));
    }
}
