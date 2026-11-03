#pragma once

#include "SharedEnv.h"

namespace Iron1Scheduler {

void initialize(int preprocess_time_limit, SharedEnvironment* env);

void plan(int time_limit,
          std::vector<int>& proposed_schedule,
          SharedEnvironment* env);

} // namespace Iron1Scheduler
