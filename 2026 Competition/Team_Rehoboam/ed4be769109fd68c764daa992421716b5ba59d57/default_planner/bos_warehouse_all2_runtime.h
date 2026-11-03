#pragma once

#include "SharedEnv.h"
#include "ActionModel.h"

#include <vector>

namespace BosWarehouseAll2Runtime {

void initialize_planner(int preprocess_time_limit, SharedEnvironment* env);

void plan_actions(int time_limit,
                  std::vector<std::vector<Action>>& actions,
                  SharedEnvironment* env,
                  int num_steps);

} // namespace BosWarehouseAll2Runtime
