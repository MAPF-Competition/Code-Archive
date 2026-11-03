// Session 7: phantom-waypoint routing for warehouse maps.
//
// The warehouse has alternating directional corridors (E/W rows, N/S cols)
// pre-computed offline by utils/lane_analysis/assign_directions.py and
// loaded via lanes.cpp. To exploit them, agents need to be routed onto
// corridors flowing in the direction they need to travel — not just biased
// per cell, which fails on round-trip traffic.
//
// The mechanism is "phantom waypoints": at the start of each plan() call
// we inject an intermediate goal into env->goal_locations[i] for any
// agent that should detour through a directional corridor. The default
// planner naturally routes through that waypoint, then continues to the
// real task. State persists across ticks via module-scope storage; the
// kit hands us a fresh env each tick, but our per-agent route state
// remembers what we promised.
//
// Per-map dispatch: only fires on warehouses with direction data loaded.
// Other maps are no-ops.
//
// The data flow:
//   build_corridor_index(env)   ← once per map, after lanes::load_for_map
//   inject_phantoms(env)        ← every plan() call, before setup
//   reset_state(num_agents)     ← on agent count change / initialise

#ifndef ROUTES_H
#define ROUTES_H

#include "SharedEnv.h"

namespace DefaultPlanner {
namespace routes {

// Build sorted lists of north-flowing / south-flowing vertical corridor
// columns and east/west-flowing horizontal corridor rows by scanning the
// already-loaded direction data. Safe to call multiple times; the second
// call rebuilds.
void build_corridor_index(const SharedEnvironment* env);

// Re-size and clear per-agent route state. Called from initialise() once
// the agent count is known.
void reset_state(int num_agents);

// Inject phantom waypoints into env->goal_locations for agents whose
// current task target would benefit from a directional corridor detour.
// Called at the start of plan(), before guide-path computation.
// No-op if direction data is unavailable.
void inject_phantoms(SharedEnvironment* env);

// Returns true iff routing is currently active (direction data loaded
// and corridor index built).
bool active();

}  // namespace routes
}  // namespace DefaultPlanner

#endif  // ROUTES_H
