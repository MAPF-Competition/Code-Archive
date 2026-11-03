#pragma once
#include "SharedEnv.h"
#include <vector>

namespace warehouse {

void schedule_initialize(int time_limit_ms, SharedEnvironment* env);
void schedule_plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env);

}
