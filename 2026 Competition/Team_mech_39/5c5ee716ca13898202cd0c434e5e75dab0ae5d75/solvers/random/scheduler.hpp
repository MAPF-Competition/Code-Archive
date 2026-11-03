#pragma once
#include "SharedEnv.h"
#include <vector>

namespace random_map {

void schedule_initialize(int time_limit_ms, SharedEnvironment* env);
void schedule_plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env);

}
