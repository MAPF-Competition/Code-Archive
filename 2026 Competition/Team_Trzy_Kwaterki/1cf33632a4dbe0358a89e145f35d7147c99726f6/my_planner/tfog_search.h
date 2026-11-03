// FORK of default_planner/search.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#ifndef TFOG_search_hpp
#define TFOG_search_hpp

#include "tfog_Types.h"
#include "tfog_utils.h"
#include "tfog_Memory.h"
#include "tfog_heap.h"
#include "tfog_search_node.h"
#include "tfog_heuristics.h"

namespace TFOG{
//a astar minimized the opposide traffic flow with existing traffic flow

// subtract_self: read the flow as (global − this agent's own old path contribution),
// using `traj` (the agent's CURRENT path at entry) as the self-footprint. Lets the
// parallel batch keep every OTHER agent's path visible while removing only self —
// the correct "remove-self-only" relaxation (E58). Default false = caller already
// removed self from `flow` (sequential / legacy remove-whole-batch path).
s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns, const TimePoint* deadline = nullptr,
    bool subtract_self = false);

// LORR_TFOG_DENSW: rebuild the per-tile PHYSICAL agent-occupancy field from live
// positions once per planning round. The guide search then taxes routing through
// over-full tiles (a room, at the 16-cell default) so agents steer AROUND a
// forming jam instead of piling into it — the planned-flow contraflow term lags
// reality, this is the instantaneous signal. No-op when DENSW=0.
void update_phys_density(SharedEnvironment* env);

// Per-map bake of guide-search flow weights (set at preprocess from MAPFPlanner,
// gated to a specific map; env knobs LORR_TFOG_OPW/TURNW still take precedence
// because MAPFPlanner only calls these when the env var is unset). set_opw raises
// the head-on CONTRAFLOW weight (warehouse 1-wide aisles); set_turnw prices turns.
void set_opw(int w);
void set_turnw(int w);
void set_oneway(int w);      // 1 = directional-lane hard gate in the guide search
void set_densw(int w);       // physical-density guide tax weight (warehouse jam detour)
void set_dens_stuck(int v);  // 1 = count only STUCK agents into the density field
void set_waitw(int w);       // learned delay-field weight (decayed per-cell stuck mass)
void set_waitdec(int d);     // delay-field decay denominator (half-life ~0.7*d rounds)
}

#endif
