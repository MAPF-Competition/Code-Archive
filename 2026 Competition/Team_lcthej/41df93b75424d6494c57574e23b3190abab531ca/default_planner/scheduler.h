#ifndef SCHEDULER
#define SCHEDULER

// LoRR26 SmartScheduler V1.
//
// Replaces the baseline unordered per-agent greedy assignment with a bounded,
// task-aware matching layer. Current accepted assignments are preserved for
// safety; newly free agents are matched to revealed unassigned tasks using
// global candidates on small/medium instances and spatial buckets on large
// instances.

#include "Types.h"
#include "SharedEnv.h"
#include "heuristics.h"
#include <random>

namespace DefaultPlanner{

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env);
void schedule_plan(int time_limit, std::vector<int> & proposed_schedule, SharedEnvironment* env);

}

#endif
