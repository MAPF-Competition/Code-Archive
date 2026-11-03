#pragma once

#include "RuntimeConfig.h"
#include "SharedEnv.h"

namespace DefaultPlanner
{

struct RuntimeProfile
{
    bool enable_guidance = false;
    int guidance_weight = 0;
};

void initialize_runtime(SharedEnvironment* env);
const RuntimeConfig& get_runtime_config(SharedEnvironment* env);
RuntimeStats& get_runtime_stats(SharedEnvironment* env);
const std::string& get_map_hash(const SharedEnvironment* env);
RuntimeProfile get_runtime_profile(const SharedEnvironment* env);
int get_scheduler_budget_ms(int time_limit, SharedEnvironment* env);
bool profiling_enabled(const SharedEnvironment* env);
std::string compute_map_hash(const SharedEnvironment* env);

}
