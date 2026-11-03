#pragma once

#include "Plan.h"
#include "SharedEnv.h"

namespace LORR24Adapter {

void initialize_runtime(SharedEnvironment* env, int preprocess_time_limit);

void plan_with_epibt(SharedEnvironment* env, int time_limit, Plan& plan);

} // namespace LORR24Adapter
