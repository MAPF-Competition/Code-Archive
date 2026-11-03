#pragma once

#include "SharedEnv.h"
#include <string>

namespace DefaultPlanner
{

void initialize_assets(SharedEnvironment* env);
bool assets_loaded();
std::string asset_directory(const SharedEnvironment* env);
int estimate_location_distance(const SharedEnvironment* env, int source, int target);
int estimate_assignment_eta(const SharedEnvironment* env, const State& state, int target);
int get_location_penalty(int location);
int get_directional_penalty(int location, int direction);

}
