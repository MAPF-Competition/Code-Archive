#pragma once

// SchedOrient: rotation-aware PICKUP-leg cost for the custom task
// scheduler (src/TaskScheduler.cpp).
//
// Why: the scheduler ranks a free agent's candidate tasks by
//   pickup_dist + task_internal_cost + biases,
// where pickup_dist was a pure grid distance (get_h / DistOracle ALT).
// The 2026 robots carry an orientation and pay a timestep per rotation,
// so the TRUE cost of "this agent → that pickup cell" depends on the
// agent's CURRENT facing: two equidistant pickups differ when one needs
// a U-turn and the other does not. Distance-only ties them; this term
// separates them and prefers the no-turn task.
//
// Mechanism: reuse OrientH (src/dp_fork/orient_h.h) — the LoRR24
// winner's exact (pos, dir) heuristic — for the pickup leg. We call its
// goal_table()/table_lookup() DIRECTLY (not OrientH::h), so this stays
// decoupled from the planner's LORR_ORIENT gate: those table APIs need
// only OrientH::init() (s.ready), never OrientH::enabled(). That lets an
// A/B toggle the scheduler term independently of the planner term.
//
// Scope (v1): the PICKUP leg only, where the agent's orientation is
// KNOWN (current free agent). The internal task legs (pickup → delivery)
// keep their distance-only cost — the arrival orientation at the pickup
// is path-dependent and unknown at assignment time. early_finish
// reservations target a FUTURE finish cell with an unknown future
// orientation, so they are out of scope too.
//
// Gate: LORR_SCHED_ORIENT (three-state, the global_assign.h precedent):
//   on/1 -> true, off/0 -> false, unset -> per-map default (map_default,
//   ships false on every map per R3 — no map flips it yet). The
//   [Knobs] banner calls enabled() directly so the log cannot lie.
//
// Cost / fallback: OrientH builds a per-goal table lazily (Dijkstra over
// 4x walkable, LRU-bounded, never above kBuildWalkableLimit ~ iron
// scale). When a table is unavailable (not built, wall goal, over the
// limit) pickup_cost returns -1 and the caller falls back to its
// distance estimate — so this is never a wrong overestimate, only a
// refinement when the exact table exists (the small/mid maps where the
// scheduler already runs the CUSTOM route).
//
// Solver-owned file (dp_fork): legal in the combined track.

#include <cstdlib>
#include <cstring>

#include "SharedEnv.h"
#include "orient_h.h"

namespace DPFork {
namespace SchedOrient {

// Per-map default, applied at init before the gate/banner read it (the
// global_assign.h / idle_dwell.h precedent). Ships false everywhere.
inline bool& map_default() {
    static bool d = false;
    return d;
}

// THE single gate (R2). Three-state env override, read fresh each call
// (NOT cached): map_default() is set at runtime init, so a cached first
// read — possibly before init — would freeze the wrong default (the
// global_assign.h convention; OrientH caches because it has no map
// default). Strict token convention: on/1 -> true, off/0 -> false,
// unset -> map_default().
inline bool enabled() {
    const char* p = std::getenv("LORR_SCHED_ORIENT");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return map_default();
}

// Build OrientH's remap + LRU budget so the table APIs below are usable
// (sets OrientH s.ready). Call once from the scheduler's initialize path
// when enabled(); idempotent (rebuilds and drops cached tables). Shares
// DistOracle's walkable remap when present.
inline void init(const SharedEnvironment* env) {
    OrientH::init(env);
}

// Oriented pickup cost from (loc, dir) to the pickup cell, in the same
// step units as the distance terms it replaces (move 1, rotation 1).
// Returns -1 when the OrientH table is unavailable (not init'd, wall
// goal, bad dir, or above the build limit) — callers fall back to their
// distance estimate. The GATE IS NOT CHECKED HERE: callers read
// enabled() once per plan() and gate the hot per-candidate loop, so this
// avoids a getenv per candidate.
inline int pickup_cost(const SharedEnvironment* env, int loc, int dir,
                       int pickup) {
    return OrientH::table_lookup(OrientH::goal_table(env, pickup), loc, dir);
}

}  // namespace SchedOrient
}  // namespace DPFork
