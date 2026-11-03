#pragma once

#include "SharedEnv.h"
#include "Types.h"

namespace IronSILLMRuntime {

void initialize_scheduler(int preprocess_time_limit, SharedEnvironment* env);

void plan_schedule(int time_limit,
                   std::vector<int>& proposed_schedule,
                   SharedEnvironment* env);

void initialize_planner(int preprocess_time_limit, SharedEnvironment* env);

void plan_actions(int time_limit,
                  std::vector<std::vector<Action>>& actions,
                  SharedEnvironment* env,
                  int num_steps);

} // namespace IronSILLMRuntime
