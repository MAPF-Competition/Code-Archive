#pragma once

#include "SharedEnv.h"

namespace LORR24SchedulerAdapter {

void initialize_runtime(SharedEnvironment* env, int preprocess_time_limit);

void plan_schedule(SharedEnvironment* env,
                   int time_limit,
                   std::vector<int>& proposed_schedule);

} // namespace LORR24SchedulerAdapter
