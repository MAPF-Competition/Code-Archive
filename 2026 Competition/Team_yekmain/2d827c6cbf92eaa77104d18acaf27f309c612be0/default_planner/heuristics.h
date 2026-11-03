
#ifndef heuristics_hpp
#define heuristics_hpp

#include "Types.h"
#include "utils.h"
#include <queue>
#include "TrajLNS.h"
#include "search_node.h"
#include "runtime.h"

namespace DefaultPlanner{

void init_heuristics(SharedEnvironment* env);

void init_neighbor(SharedEnvironment* env);

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location);

int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns);

int get_h(SharedEnvironment* env, int source, int target);


void complete_heuristic(HeuristicTable& ht, SharedEnvironment* env, Neighbors* ns);

bool complete_heuristic_budgeted(HeuristicTable& ht, SharedEnvironment* env, Neighbors* ns,
                                 TimePoint deadline, int max_expansions);

bool is_heuristic_complete(const HeuristicTable& ht);

void precompute_heuristics(SharedEnvironment* env, int time_limit_ms);

void init_guidance(SharedEnvironment* env);

int get_guidance_edge_penalty(int from, int to, const SharedEnvironment* env);

int get_cell_degree(int location);

int choose_checkpoint_goal(SharedEnvironment* env, int source, int target, int horizon);

void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path);

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

}
#endif
