#pragma once

#include "SharedEnv.h"

#include <string>
#include <vector>

namespace CombinedTrackGuidance {

struct EdgePenalty
{
    int from = -1;
    int to = -1;
    int penalty = 0;
};

void initialize(const SharedEnvironment& env);
void reset_for_testing();
bool available();
bool loaded_from_asset();
std::string source_description();
int transition_penalty(int from, int to);
int shortest_path_cost(const SharedEnvironment& env, int start, int goal);
int cached_goal_distance(const SharedEnvironment& env, int start, int goal);
int sequence_cost(const SharedEnvironment& env, const std::vector<int>& locations);
std::vector<EdgePenalty> export_edge_penalties();
std::vector<int> export_directional_penalties();

} // namespace CombinedTrackGuidance
