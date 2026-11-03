#include <planner/causal_pibt/traj_lns.hpp>


namespace straple {

namespace CausalPlanner {
    extern std::vector<HeuristicTable> global_heuristictable;
    extern Neighbors global_neighbors;
};// namespace CausalPlanner

using namespace CausalPlanner;

FW_Metric::FW_Metric(int i, int d, int l)
    : id(i), deviation(d), last_replan_t(l) {
}

void TrajLNS::init_mem() {
    mem.init(env->map.size());
}

TrajLNS::TrajLNS(Environment *env, std::vector<HeuristicTable> &heuristics, Neighbors &neighbors)
    : env(env),
      trajs(env->num_of_agents),
      tasks(env->num_of_agents),
      flow(env->map.size(), Int4({0, 0, 0, 0})), heuristics(heuristics),
      traj_dists(env->num_of_agents), goal_nodes(env->num_of_agents),
      fw_metrics(env->num_of_agents), neighbors(neighbors){};


TrajLNS::TrajLNS() : heuristics(global_heuristictable), neighbors(global_neighbors) {
}

} // namespace straple

