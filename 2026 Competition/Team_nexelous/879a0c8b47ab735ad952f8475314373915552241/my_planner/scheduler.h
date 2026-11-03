#ifndef MY_PLANNER_SCHEDULER_H
#define MY_PLANNER_SCHEDULER_H

#include "SharedEnv.h"
#include <unordered_set>

namespace MyPlanner
{
    void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env);

    void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                       SharedEnvironment* env);
}

#endif
