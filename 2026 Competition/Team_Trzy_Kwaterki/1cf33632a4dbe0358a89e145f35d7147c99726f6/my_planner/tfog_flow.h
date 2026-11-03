// FORK of default_planner/flow.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#ifndef TFOG_flow_hpp
#define TFOG_flow_hpp
#include "tfog_Types.h"
#include "tfog_search.h"
#include "tfog_TrajLNS.h"
#include "tfog_heuristics.h"

#include <random>
#include <unordered_set>

namespace TFOG{

// E55 profiler accumulators (filled by the serial bootstrap loop in
// tfog_planner.cpp; printed inside frank_wolfe under LORR_TFOG_PROF=1).
extern long long g_prof_boot_us, g_prof_boot_replans;

//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent);

void add_traj(TrajLNS& lns, int agent);


void get_deviation(TrajLNS& lns);

void update_fw_metrics(TrajLNS& lns);

void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit);

// E55b: batched-parallel replan of a fixed agent set (the init bootstrap),
// reusing the frank_wolfe relaxation. Returns successful replan count.
long long batch_bootstrap(TrajLNS& lns, const std::vector<int>& agents, TimePoint deadline);
int tfog_nthreads();

// Bake a per-map ceiling on the batched-FW batch size (the staleness dose).
// Called at preprocess (e.g. orz-class). 0 = no cap. The explicit
// LORR_TFOG_BMAX env still overrides outright; otherwise bmax is held to
// min(nthreads*8, cap) so the 30-thread eval box can't over-batch.
void tfog_set_bmax_cap(int cap);

void update_dist_2_path(TrajLNS& lns, int i);

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount);

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline = nullptr);


}
#endif
