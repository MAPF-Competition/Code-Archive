
#ifndef flow_hpp
#define flow_hpp
#include "my_Types.h"
#include "my_search.h"
#include "my_TrajLNS.h"
#include "my_heuristics.h"

#include <random>
#include <unordered_set>

namespace MyPlanner{

void prepare_flow_weight_cache(int max_steps);

//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent);

void add_traj(TrajLNS& lns, int agent);


void get_deviation(TrajLNS& lns);

void update_fw_metrics(TrajLNS& lns);

void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit);

void update_dist_2_path(TrajLNS& lns, int i);

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount);

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline = nullptr,
                 int max_path_steps = -1);


}
#endif
