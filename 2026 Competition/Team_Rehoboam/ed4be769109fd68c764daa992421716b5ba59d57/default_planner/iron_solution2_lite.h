#pragma once

#include <vector>

#include "SharedEnv.h"

namespace IronSolution2Lite {

void initialize(int preprocess_time_limit, SharedEnvironment* env);

int execution_window_cap(int requested_steps);

void begin_episode(SharedEnvironment* env,
                   const std::vector<double>& base_priority,
                   std::vector<double>& local_priority,
                   std::vector<int>& clearance_penalty);

void refresh_step(SharedEnvironment* env,
                  int step_index,
                  const std::vector<int>& guide_deviation,
                  const std::vector<int>& goal_endpoint,
                  const std::vector<int>& location_pressure,
                  const std::vector<double>& base_priority,
                  std::vector<double>& local_priority,
                  std::vector<int>& clearance_penalty);

bool agent_is_active(int agent);

int guide_build_cap(int fallback_cap);

int guide_repair_cap(int fallback_cap);

int local_repair_cap(int fallback_cap);

int local_repair_window_cap(int fallback_window);

int seed_agent_cap(int fallback_cap);

int seed_window_cap(int fallback_window);

int seed_rank(int agent);

} // namespace IronSolution2Lite
