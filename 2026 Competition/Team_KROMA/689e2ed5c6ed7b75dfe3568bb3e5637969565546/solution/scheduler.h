#ifndef SCHEDULER
#define SCHEDULER

// ETA scheduler with idle-agent-order visible assignment and scheduler-local future reservations.
//
// The framework API exposes one current task per agent through
// proposed_schedule. scheduler.cpp keeps additional hidden per-agent queues and
// only publishes a queue head when the owning agent is free.

#include "Types.h"
#include "SharedEnv.h"
#include "heuristics.h"
#include <random>

namespace DefaultPlanner{

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env);

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env);

}

#endif
