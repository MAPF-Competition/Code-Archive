#ifndef MY_PLANNER_PLANNER_H
#define MY_PLANNER_PLANNER_H

#include "SharedEnv.h"
#include "Plan.h"

namespace MyPlanner
{
    void initialize(int preprocess_time_limit, SharedEnvironment* env);

    void plan(int time_limit, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps = 10);
}

#endif
