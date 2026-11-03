#pragma once
// Participant scheduler core (Scheduling track).
//
// Heap-based global greedy assignment: every free agent proposes its K best
// candidate tasks (found via a coarse spatial bucket grid over first-errand
// locations), and a global min-heap commits the globally cheapest
// (agent, task) pair first, with lazy re-proposal for losers.
// Cost(agent, task) = h(agent_loc, first_errand) + tail(task), where
// tail(task) = sum of h between consecutive errands is agent-independent and
// cached once per task.

#include "SharedEnv.h"

namespace SchedCore {

void initialize(int preprocess_time_limit, SharedEnvironment* env);
void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env);

}
