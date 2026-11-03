

#include "flow.h"


#include <random>
#include <unordered_set>
#include <cstdlib>
#include <cstdio>

namespace DefaultPlanner{

std::mt19937 g(0);


//remove flow for each location's outgoing edge according to the traj
void remove_traj(TrajLNS& lns, int agent){
    lns.soc -= lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d, to;

    to = lns.trajs[agent].size();

    for (int j = 1; j < to; j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);


        lns.flow[prev_loc].d[d] -= 1;

    }
}

void add_traj(TrajLNS& lns, int agent){

    //update last replan time for agent.
    // 2026 kit: env->curr_timestep is 0 at plan() entry and only counts the
    // inner rollout step (restored afterwards), so on its own it resets
    // every episode and the frank_wolfe "least-recently-replanned" ordering
    // never actually rotated across episodes. Anchor to the real clock
    // (system_timestep) so recency is monotone across the whole run.
    lns.fw_metrics[agent].last_replan_t = lns.env->system_timestep + lns.env->curr_timestep;

    lns.soc += lns.trajs[agent].size() - 1;
    if (lns.trajs[agent].size() <= 1){
        return;
    }
    int loc, prev_loc, diff, d;
    for (int j = 1; j < lns.trajs[agent].size(); j++){
        loc = lns.trajs[agent][j];
        prev_loc = lns.trajs[agent][j-1];
        diff = loc - prev_loc;
        d = get_d(diff, lns.env);

        lns.flow[prev_loc].d[d] += 1;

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

    // Optional convergence trace (zero cost unless FW_TRACE is set). Best-
    // response traffic assignment is NOT guaranteed to converge — it can
    // oscillate, leaving a noisy guide field at timeout. This dumps, per full
    // pass over all agents, the total edge congestion (sum of squared edge
    // flows — minimised near a Wardrop equilibrium) and how many agents
    // actually re-routed, so we can SEE whether it converges, plateaus, or
    // cycles before touching the algorithm.
    static const bool fw_trace = (std::getenv("FW_TRACE") != nullptr);

    // Plateau early-stop (session: FW convergence). Best-response limit-cycles:
    // on random the field congestion bottoms out by ~pass 3 then oscillates in
    // a +-1% band for ~45 more passes, re-routing ~50 agents/pass with zero net
    // convergence, and PIBT receives whatever random oscillation phase the
    // timeout lands on. We track total edge congestion per pass and break once
    // it fails to set a new (eps-meaningful) best for `patience` consecutive
    // passes — freezing the field near its best and handing the remaining
    // budget to PIBT. At high load NO pass completes within budget, so this
    // never triggers and behaviour is byte-identical to baseline there.
    //
    // DEFAULT ON as of the FW-convergence session. Validated by multi-seed
    // paired A/B (eval_harness, 6 seeds @500t + warehouse re-confirm 8 seeds
    // @2000t): +3.5% game, +4.0% maze, +1.6% room, +1.2% city, +0.6% random,
    // neutral iron_harvest, neutral warehouse (-0.2%, the -21.9% at 500t was
    // pure warmup noise — mechanism perturbs the warehouse field by only
    // ~0.04%). Opt out via FW_NO_EARLYSTOP=1 to reproduce exact baseline for
    // A/B. patience=3, eps=0.005 are the validated defaults.
    static const bool fw_earlystop = (std::getenv("FW_NO_EARLYSTOP") == nullptr);
    static const int fw_patience = [](){
        const char* p = std::getenv("FW_PATIENCE");
        int v = p ? std::atoi(p) : 3;
        return v > 0 ? v : 3;
    }();
    static const double fw_eps = [](){
        const char* p = std::getenv("FW_EPS");
        double v = p ? std::atof(p) : 0.005;
        return v > 0.0 ? v : 0.005;
    }();
    const bool track_cong = fw_trace || fw_earlystop;

    const int N = lns.env->num_of_agents;
    auto total_congestion = [&lns]() -> long long {
        long long s = 0;
        for (const auto& f : lns.flow)
            for (int j = 0; j < 4; j++)
                s += (long long)f.d[j] * (long long)f.d[j];
        return s;
    };
    const auto fw_start = std::chrono::steady_clock::now();
    int pass = 0, changes_this_pass = 0;
    long long best_cong = -1;
    int since_improve = 0;
    if (track_cong) {
        best_cong = total_congestion();
        if (fw_trace)
            fprintf(stderr, "[fw] t=%d pass=0 cong=%lld (start)\n",
                    lns.env->system_timestep, best_cong);
    }

    int count=0;
    int a, index;
    while (std::chrono::steady_clock::now() < timelimit){
        if (track_cong && count > 0 && count % N == 0){
            pass++;
            long long cong = total_congestion();
            if (fw_trace) {
                long long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - fw_start).count();
                fprintf(stderr, "[fw] t=%d pass=%d cong=%lld changes=%d ms=%lld\n",
                        lns.env->system_timestep, pass, cong,
                        changes_this_pass, ms);
                changes_this_pass = 0;
            }
            if (fw_earlystop) {
                // A meaningful improvement is a new best below best*(1-eps).
                long long thresh = best_cong - (long long)(best_cong * fw_eps);
                if (cong < thresh) {
                    best_cong = cong;
                    since_improve = 0;
                } else {
                    if (cong < best_cong) best_cong = cong;  // track true min
                    if (++since_improve >= fw_patience)
                        break;
                }
            }
        }
        index = count%lns.env->num_of_agents;
        a = replan_order[index].id;
        count++;
        if (lns.traj_dists[a].empty() || lns.trajs[a].empty()){
            continue;
        }
        std::vector<int> old_traj = lns.trajs[a];
        remove_traj(lns,a);
        if (!update_traj(lns,a, &timelimit)){
            lns.trajs[a] = old_traj;
            add_traj(lns,a);
            break;
        }
        if (fw_trace && lns.trajs[a] != old_traj)
            changes_this_pass++;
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
bool update_traj(TrajLNS& lns, int i, const TimePoint* deadline){
    int start = lns.env->curr_states[i].location;
    int goal = lns.tasks[i];
    s_node goal_node = astar(lns.env,lns.flow, lns.heuristics[goal],lns.trajs[i],lns.mem,start,goal, &(lns.neighbors), deadline);
    if (goal_node.id == -1){
        return false;
    }
    lns.goal_nodes[i] = goal_node;
    add_traj(lns,i);
    update_dist_2_path(lns,i);
    return true;
}

}
