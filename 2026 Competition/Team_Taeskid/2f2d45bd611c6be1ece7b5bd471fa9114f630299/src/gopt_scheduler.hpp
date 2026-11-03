#pragma once
// gopt_scheduler — Global min-cost matching task scheduler (GRAND's strong baseline),
// optionally biased by a learned per-zone target distribution (GRAND skeleton).
//
// This is a SCHEDULER only: it decides which free agent takes which free task. The C++
// PIBT/TrajLNS planner is untouched, so collision-safety is unchanged. We reuse the
// start-kit's shortest-path heuristic DefaultPlanner::get_h for assignment costs.
//
// Modes via env LORR_SCHED:
//   "gopt"      : global min-cost matching, cost = get_h(agent->pickup) + intra-task.
//   "gopt_cong" : gopt + per-zone congestion penalty (current agent occupancy).
//   "gopt_learn": gopt + learned per-zone "desirability" loaded from a weights file
//                 (rebalancing: bias toward zones the model predicts are high-value).
// Anything else -> caller should fall back to the default scheduler.
//
// Scaling: we do NOT build a full agents x tasks matrix. Each free agent proposes its K
// nearest tasks; the Hungarian runs on (free agents) x (union of proposed tasks), with
// non-proposed cells set to a BIG cost. This keeps the matrix small even at 1800 agents.

#include "SharedEnv.h"
#include <vector>
#include <string>

namespace GOpt {

// Fill proposed_schedule[agent] = task_id (or leave -1) for currently free agents.
// end_time_ms: wall-clock budget already accounted by the caller (we self-check).
void schedule(SharedEnvironment* env, std::vector<int>& proposed_schedule,
              int time_limit_ms);

// True for low-branching, warehouse-style corridor maps where the global min-sum
// matching loses to the per-agent nearest assignment (measured). The caller routes
// these to the shipped greedy scheduler. Computed once from the map and cached.
bool is_corridor_map(SharedEnvironment* env);

}  // namespace GOpt
