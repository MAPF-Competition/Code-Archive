// FORK of default_planner/heuristics.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#ifndef TFOG_heuristics_hpp
#define TFOG_heuristics_hpp

#include "tfog_Types.h"
#include "tfog_utils.h"
#include <queue>
#include "tfog_TrajLNS.h"
#include "tfog_search_node.h"

namespace TFOG{

void init_heuristics(SharedEnvironment* env);

void init_neighbor(SharedEnvironment* env);

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location);

int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns);

int get_h(SharedEnvironment* env, int source, int target);


void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path);

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

}
#endif