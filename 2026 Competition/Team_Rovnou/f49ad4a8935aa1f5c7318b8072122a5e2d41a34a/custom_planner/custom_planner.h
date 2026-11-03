#pragma once
// Custom planner: same pipeline as DefaultPlanner but with direction-aware flow cost.
// Reuses DefaultPlanner's PIBT, heuristics, and TrajLNS data structures.

#include "SharedEnv.h"
#include "ActionModel.h"
#include <vector>

namespace CustomPlanner {

void initialize(int preprocess_time_limit, SharedEnvironment* env);

void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps = 10);

} // namespace CustomPlanner
