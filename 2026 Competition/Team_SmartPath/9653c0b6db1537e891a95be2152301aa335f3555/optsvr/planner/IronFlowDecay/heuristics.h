
#ifndef IRON_FLOW_DECAY_heuristics_hpp
#define IRON_FLOW_DECAY_heuristics_hpp

#include "Types.h"
#include "utils.h"
#include <queue>
#include "TrajLNS.h"
#include "search_node.h"

namespace IronFlowDecayPlan{

void init_heuristics(SharedEnvironment* env);

void init_neighbor(SharedEnvironment* env);

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location);

int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns);

int get_h(SharedEnvironment* env, int source, int target);


void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path);

// dist2path is expanded backwards from the guide.  Therefore an expansion
// current -> predecessor is valid only when predecessor -> current is a legal
// forward edge in the same hard-direction graph used by guide A* and PIBT.
bool dist2path_predecessor_allowed(const SharedEnvironment* env,
                                   int predecessor, int current);

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

}
#endif
