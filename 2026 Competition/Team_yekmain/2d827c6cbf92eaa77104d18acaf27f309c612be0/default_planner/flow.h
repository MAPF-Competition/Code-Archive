
#ifndef flow_hpp
#define flow_hpp
#include "Types.h"
#include "search.h"
#include "TrajLNS.h"
#include "heuristics.h"

#include <random>
#include <unordered_set>

namespace DefaultPlanner{

struct FlowRuntimeOptions {
    int max_iterations = INT_MAX;
    int replan_subset_limit = 0; // 0 means all agents
    int early_stop_rounds = 0;   // number of no-improvement rounds before stopping
};

struct FlowRuntimeStats {
    int iterations = 0;
    int replans = 0;
    int rounds = 0;
    bool early_stopped = false;
};

//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent);

void add_traj(TrajLNS& lns, int agent);


void get_deviation(TrajLNS& lns);

void update_fw_metrics(TrajLNS& lns);

void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit);

void set_flow_runtime_options(const FlowRuntimeOptions& options);
void reset_flow_runtime_stats();
FlowRuntimeStats get_flow_runtime_stats();

void update_dist_2_path(TrajLNS& lns, int i);

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount);

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline = nullptr);


}
#endif
