
#ifndef DP_FORK_flow_hpp
#define DP_FORK_flow_hpp
#include "Types.h"
#include "search.h"
#include "TrajLNS.h"
#include "heuristics.h"

#include <random>
#include <unordered_set>

#include "dp_common.h"

namespace DPFork{

//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent);

void add_traj(TrajLNS& lns, int agent);


void get_deviation(TrajLNS& lns);

void update_fw_metrics(TrajLNS& lns, const TimePoint* deadline = nullptr,
                       int active_n = -1);
bool fw_enabled();
bool& fw_map_default();
int& fw_ms_map_default();
int fw_ms_cap();
int& fw_replan_cap_map_default();
int fw_replan_cap();
bool fw_jacobi_enabled();
bool& fw_jacobi_map_default();
int fw_jacobi_threads_for(int work_size);
int fw_jacobi_batch_size(int work_size);
bool fw_multistart_enabled();
int fw_multistart_count();
unsigned long long flow_sumsq(const std::vector<Int4>& flow);

void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit);

void update_dist_2_path(TrajLNS& lns, int i);

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount);

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline = nullptr);


}
#endif
