// wlns.h — Windowed A*-LNS planner ("WLNS") for the LoRR 2026 staged kit.
//
// ☠ GRAVEYARDED (June 2026) — see HANDOFF.md §5 before touching this.
// Benchmarked dead at contest scale: loses to the tuned pipeline on every
// map family (orz −7% best case, fulfill −61% worst). Both flow-guidance
// integrations (distance-to-trajectory h, flow edge costs) made it WORSE
// (orz 96–175 vs 230 base). Root cause: compute-bound — per-agent windowed
// A* cannot match PIBT's O(agents)/step inside the episode budget, and the
// flow phase competes for that same budget. Gated behind WLNS_ON=1; inert
// in contest builds.
//
// WPPL-style architecture (Jiang et al. 2024, LoRR'23 winner) adapted to the
// 2026 executor-driven staged-plan model and stochastic delays:
//   * persistent W-step windowed paths per agent over a space-time
//     reservation table, planned from env->start_states
//   * each planner call emits the first num_steps actions of every path
//   * paths are shifted/repaired across calls (warm start); agents whose
//     realized state diverged (delays) are replanned
//   * agents inferred frozen (no progress despite planned FW) become
//     full-window static obstacles so traffic routes AROUND them
//   * all remaining time in the call is burned on anytime LNS over
//     windowed paths (destroy a neighborhood, replan, accept if better)
//
// Guidance: shares the kit's lazy per-goal BFS heuristic tables
// (global_heuristictable / get_heuristic), i.e. true grid distances.
// Swapping in the congestion-aware traj heuristic is a follow-on (see
// guidance_h hook).
//
// Gated behind WLNS_ON=1; the default planner is untouched otherwise.

#pragma once
#include <vector>
#include <functional>
#include "Types.h"

namespace DefaultPlanner {
namespace wlns {

struct Config {
    bool   enabled        = false; // WLNS_ON=1
    int    window         = 15;    // WLNS_W       planning horizon (ticks)
    int    nb_size        = 12;    // WLNS_NB      LNS neighborhood size
    int    stuck_k        = 4;     // WLNS_STUCK_K stalled ticks (despite planned FW) => frozen
    int    max_expansions = 1500;  // WLNS_MAX_EXP per-agent A* expansion cap
    double time_frac      = 0.80;  // WLNS_TIME_FRAC fraction of call budget usable
};
extern Config cfg;

// Heuristic hook: cost-to-go estimate from `loc` toward `goal` for `agent`.
// Default (set in initialize) = kit lazy BFS tables. Replace with a
// congestion-aware h (e.g. traj-based) without touching the planner core.
extern std::function<int(int agent, int loc, int goal)> guidance_h;

// Flow edge-cost hook: extra cost for the directed move from `from` to
// `to` while facing `dir` (kit convention 0=E,1=S,2=W,3=N). Wired to the
// Frank-Wolfe flow field's contraflow + vertex-crowding penalty (WPPL
// guidance-graph style). Unset => no flow term in the A* edge cost.
// Scaled by WLNS_FLOW_DIV (0 disables), capped at WLNS_FLOW_CAP.
extern std::function<int(int from, int to, int dir)> flow_cost;

// Call once, AFTER DefaultPlanner::initialize (needs heuristic globals).
void initialize(SharedEnvironment* env);

bool active(); // WLNS_ON=1

// Same contract as DefaultPlanner::plan: fill actions[agent] with a
// sequence of num_steps actions, planning from env->start_states.
// Does not mutate env.
void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps);

} // namespace wlns
} // namespace DefaultPlanner
