#pragma once
#include "SharedEnv.h"
#include "ActionModel.h"
#include <cstdint>
#include <vector>

namespace city_map {

bool handles(SharedEnvironment* env);

void plan_initialize(int time_limit_ms, SharedEnvironment* env);
void plan(int time_limit_ms, std::vector<std::vector<Action>>& actions,
          SharedEnvironment* env, int num_steps);

namespace core {

void build_once(int time_limit_ms, SharedEnvironment* env);

bool ready();

uint32_t graph_node(int location, int orientation);

uint32_t dist(uint32_t source_node, int target_location);

}

}
