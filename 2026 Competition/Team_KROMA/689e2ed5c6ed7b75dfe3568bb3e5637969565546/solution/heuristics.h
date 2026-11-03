
#ifndef heuristics_hpp
#define heuristics_hpp

#include "Types.h"
#include "utils.h"
#include <queue>
#include "TrajLNS.h"
#include "search_node.h"

namespace DefaultPlanner{

struct TrajLNS;

void init_heuristics(SharedEnvironment* env);

void init_neighbor(SharedEnvironment* env);

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location);

int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns);

int get_h(SharedEnvironment* env, int source, int target);


void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path);

void try_shift_progress(Dist2Path& dp, SharedEnvironment* env, int togo_returned);

void begin_dist2path_episode(SharedEnvironment* env, TimePoint episode_deadline);

TimePoint get_dist2path_deadline();

void set_dist2path_deadline(TimePoint deadline);

void finish_dist2path_episode(SharedEnvironment* env, TrajLNS& lns);

void apply_dist2path_cache_policy(TrajLNS& lns);

void reset_dist_2_path_cache(Dist2Path& dp, SharedEnvironment* env, Traj& path);

bool try_get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns,
                           std::pair<int,int>& result);

bool try_get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns,
                         int& result);

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns);

}
#endif
