#pragma once
// ============================================================================
// src/dp_fork/lacam_prod.h -- the production binding layer between the
// framework-independent LaCAM(loc,ori) core and a real SharedEnvironment.
//
// This is the ONE file in the LaCAM stack that depends on framework headers; it
// converts the framework's map / agent states / goals into the core's Grid +
// Config + goals, and supplies a CostToGo backed by the shipped orientation-
// aware heuristic (OrientH::h, which itself falls back to DistOracle -> ALT ->
// Manhattan). The heuristic is served ON DEMAND, so no full (loc,ori) table is
// ever materialised -- essential at iron scale (3.44M cells x 4 orientations).
//
// Conventions verified against the framework: env->map[loc]==0 is walkable
// (==1 is an obstacle, default_planner/utils.cpp); State.orientation uses
// 0=E,1=S,2=W,3=N (inc/States.h), identical to the core's encoding.
// ============================================================================

#include <vector>

#include "SharedEnv.h"
#include "States.h"
#include "dist_oracle.h"
#include "lacam_grid.h"
#include "lacam_state.h"
#include "orient_h.h"

namespace DPFork {
namespace Lacam {

// Build a (loc,ori) Grid from the framework occupancy map.
inline Grid grid_from_env(const SharedEnvironment* env) {
    Grid g(env->rows, env->cols);
    const int cells = env->rows * env->cols;
    for (int i = 0; i < cells; ++i)
        g.walk[i] = (env->map[i] == 0) ? 1 : 0;
    return g;
}

// A CostToGo backed by the shipped orientation-aware heuristic. O(1) per query
// after the per-goal table build; OrientH::h internally degrades gracefully to
// DistOracle / Manhattan when its tables are unavailable, so this is safe to
// use unconditionally.
inline CostToGo orient_cost_to_go(const SharedEnvironment* env) {
    return [env](int goal_loc, int loc, int ori) -> int {
        return OrientH::h(env, loc, ori, goal_loc);
    };
}

// LNS owns a (loc,ori) successor space, so it needs orientation-aware h even
// when the global LORR_ORIENT experiment knob is OFF. Build only OrientH's
// cheap remap/LRU state here; per-goal tables remain lazy and still decline to
// build on oversized maps, falling back to DistOracle::dist.
inline void ensure_lns_orient_ready(const SharedEnvironment* env) {
    OrientH::State& s = OrientH::st();
    const int cells = env->rows * env->cols;
    if (!s.ready || s.rows != env->rows || s.cols != env->cols ||
        s.cells != cells) {
        OrientH::init(env);
    }
}

inline CostToGo lns_orient_cost_to_go(const SharedEnvironment* env) {
    return [env](int goal_loc, int loc, int ori) -> int {
        const int d = OrientH::table_lookup(OrientH::goal_table(env, goal_loc),
                                            loc, ori);
        return d >= 0 ? d : DistOracle::dist(env, loc, goal_loc);
    };
}

// The current joint configuration from the framework agent states (orientation
// clamped to a valid heading defensively).
inline Config starts_from_env(const SharedEnvironment* env) {
    Config c(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; ++i) {
        const auto& s = env->curr_states[i];
        int ori = s.orientation;
        if (ori < 0 || ori > 3) ori = 0;
        c[i] = State{s.location, ori};
    }
    return c;
}

// Each agent's current goal cell (its first/active errand location); an agent
// with no task holds its current cell (h == 0, contributes nothing to move).
inline std::vector<int> goals_from_env(const SharedEnvironment* env) {
    std::vector<int> goals(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (!env->goal_locations[i].empty())
            goals[i] = env->goal_locations[i].front().first;
        else
            goals[i] = env->curr_states[i].location;
    }
    return goals;
}

}  // namespace Lacam
}  // namespace DPFork
