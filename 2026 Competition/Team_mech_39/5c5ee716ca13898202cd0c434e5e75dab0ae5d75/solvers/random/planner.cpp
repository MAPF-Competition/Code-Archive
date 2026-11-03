#include "random/planner.hpp"
#include "planner.h"

namespace random_map {

void plan_initialize(int time_limit_ms, SharedEnvironment* env) {
    DefaultPlanner::initialize(time_limit_ms, env);
}

void plan(int time_limit, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps) {
    DefaultPlanner::plan(time_limit, actions, env, num_steps);
}

}
