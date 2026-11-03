

#include "my_flow.h"
#include "my_const.h"
#include "RuntimeConfig.h"


#include <random>
#include <unordered_set>
#include <algorithm>
#include <cmath>

namespace MyPlanner{

std::mt19937 g(0);

namespace {
struct DecayWeightCache {
    float decay = -1.0f;
    int scale = -1;
    double exact_tail = 0.0;
    std::vector<int> weights{0};

    void prepare(float next_decay, int next_scale, int max_steps) {
        next_decay = std::max(0.0f, std::min(1.0f, next_decay));
        next_scale = std::max(1, next_scale);
        if (decay != next_decay || scale != next_scale) {
            decay = next_decay;
            scale = next_scale;
            exact_tail = 1.0;
            weights.assign(2, 0);
            weights[1] = scale;
        }
        max_steps = std::max(1, max_steps);
        while (static_cast<int>(weights.size()) <= max_steps) {
            exact_tail *= static_cast<double>(decay);
            weights.push_back(std::max(0, static_cast<int>(std::lround(
                exact_tail * static_cast<double>(scale)))));
        }
    }

    int get(int step) const { return weights[step]; }
};

DecayWeightCache g_decay_weights;

bool window_flow_mode() {
    return optsvr::cfg().planner_mode == 18;
}

int flow_weight(int step) {
    if (!window_flow_mode()) return 1;
    g_decay_weights.prepare(optsvr::cfg().game_guide_window_decay,
                            optsvr::cfg().game_guide_window_scale, step);
    return g_decay_weights.get(step);
}
} // namespace

void prepare_flow_weight_cache(int max_steps) {
    if (!window_flow_mode()) return;
    g_decay_weights.prepare(optsvr::cfg().game_guide_window_decay,
                            optsvr::cfg().game_guide_window_scale, max_steps);
}


//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent){
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    lns.soc -= static_cast<int>(lns.trajs[agent].size()) - 1;
    int loc, prev_loc, diff, d, to;

    to = lns.trajs[agent].size();

    for (int j = 1; j < to; j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);


        lns.flow[prev_loc].d[d] -= flow_weight(j);

    }
}

void add_traj(TrajLNS& lns, int agent){

    //update last replan time for agent
    lns.fw_metrics[agent].last_replan_t = lns.env->curr_timestep;

    if (lns.trajs[agent].size() <= 1){
        return;
    }
    lns.soc += static_cast<int>(lns.trajs[agent].size()) - 1;
    int loc, prev_loc, diff, d;
    for (int j = 1; j < lns.trajs[agent].size(); j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);

        lns.flow[prev_loc].d[d] += flow_weight(j);

    }
}


void get_deviation(TrajLNS& lns){
    lns.deviation_agents.clear();
    for  (int i=0; i< lns.env->num_of_agents;i++){
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;

        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));

        if (dists.first > 0){
            lns.deviation_agents.emplace_back(dists.first, i);
        }
    }

    std::sort(lns.deviation_agents.begin(), lns.deviation_agents.end(),
        [](std::pair<int,int>& a, std::pair<int,int>& b)
		{
            return a.first > b.first;
        });
    return;
}

void update_fw_metrics(TrajLNS& lns){
    for  (int i=0; i< lns.env->num_of_agents;i++){
        lns.fw_metrics[i].id = i;
        lns.fw_metrics[i].rand = rand();
        lns.fw_metrics[i].deviation = 0;
        if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
            continue;
        std::pair<int,int> dists =  get_source_2_path(lns.traj_dists[i], lns.env, lns.env->curr_states[i].location, &(lns.neighbors));
        assert(dists.first >= 0 );
        lns.fw_metrics[i].deviation = dists.first;
    }
    return;
}


void frank_wolfe(TrajLNS& lns,std::unordered_set<int>& updated, TimePoint timelimit){
    update_fw_metrics(lns);
    std::vector<FW_Metric> replan_order = lns.fw_metrics;
    assert(replan_order.size() == lns.env->num_of_agents);

    std::sort(replan_order.begin(), replan_order.end(),
    [](FW_Metric& a, FW_Metric& b)
    {
        if (a.deviation > b.deviation)
            return true;
        else if ( a.deviation < b.deviation)
            return false;
        
        if (a.last_replan_t < b.last_replan_t)
            return true;
        else if (a.last_replan_t > b.last_replan_t)
            return false;

        return a.rand > b.rand;
    });

    int count=0;
    int a, index;
    while (std::chrono::steady_clock::now() < timelimit){
        index = count%lns.env->num_of_agents;
        a = replan_order[index].id;
        count++;
        if (lns.traj_dists[a].empty() || lns.trajs[a].empty()){
            continue;
        }
        if (lns.guide_update_on_cooldown(a)){
            continue;
        }
        std::vector<int> old_traj = lns.trajs[a];
        remove_traj(lns,a);
        if (!update_traj(lns,a, &timelimit)){
            lns.trajs[a] = old_traj;
            add_traj(lns,a);
            if (std::chrono::steady_clock::now() >= timelimit){
                break;
            }
            lns.mark_guide_update_failed(a, GUIDE_UPDATE_FAILURE_COOLDOWN_STEPS);
            continue;
        }
        updated.insert(a);
        
    }
    return;

}




void update_dist_2_path(TrajLNS& lns, int i){
    init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
}

//compute distance table for each traj
void init_dist_table(TrajLNS& lns, int amount){

    int count = 0;
    for (int i=0 ; i <lns.env->num_of_agents; i++){
                // std::cout<<i<<";";
        if (count >= amount){
            break;
        }
        if(!lns.trajs[i].empty() && lns.trajs[i].size() == get_heuristic(lns.heuristics[lns.trajs[i].back()], lns.env,lns.trajs[i].front(),&(lns.neighbors)))
            continue;
        if(!lns.trajs[i].empty() && lns.traj_dists[i].empty()){
            init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
            count++;
            lns.dist2path_inited++;
        }

    }
}

//update traj and distance table for agent i
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline, int max_path_steps){
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    s_node goal_node = astar(lns.env, lns.flow, lns.heuristics[goal], lns.trajs[i],
                             lns.mem, start, goal, &(lns.neighbors), deadline,
                             max_path_steps);
    if (goal_node.id == -1){
        return false;
    }
    lns.goal_nodes[i] = goal_node;
    add_traj(lns,i);
    update_dist_2_path(lns,i);
    lns.clear_guide_update_failed(i);
    return true;
}

}
