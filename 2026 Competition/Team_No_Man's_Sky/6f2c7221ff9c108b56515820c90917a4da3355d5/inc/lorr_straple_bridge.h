#pragma once

#include <vector>

class SharedEnvironment;
struct Plan;

void straple_lorr_init_if_needed(SharedEnvironment *env, int preprocess_time_limit_ms);

void straple_lorr_schedule_plan(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env);

void straple_lorr_path_plan(int time_limit_ms, Plan &plan, SharedEnvironment *env);
