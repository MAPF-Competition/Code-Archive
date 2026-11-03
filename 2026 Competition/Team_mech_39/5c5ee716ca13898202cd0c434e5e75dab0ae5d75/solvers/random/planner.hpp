#pragma once
#include "SharedEnv.h"
#include "ActionModel.h"
#include <vector>

namespace random_map {

bool handles(SharedEnvironment* env);

void plan_initialize(int time_limit_ms, SharedEnvironment* env);
void plan(int time_limit_ms, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps);

}
