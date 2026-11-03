
#ifndef OPTPLAN_BOS_HIGHWAY_V1_heuristics_hpp
#define OPTPLAN_BOS_HIGHWAY_V1_heuristics_hpp

#include "Types.h"
#include "utils.h"
#include <queue>
#include <cstdint>
#include "TrajLNS.h"
#include "search_node.h"

namespace OptPlanBosHighwayV1{

extern std::uint64_t D2P_CNT_cache_hit;
extern std::uint64_t D2P_CNT_cache_miss;
extern std::uint64_t D2P_CNT_expanded;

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
