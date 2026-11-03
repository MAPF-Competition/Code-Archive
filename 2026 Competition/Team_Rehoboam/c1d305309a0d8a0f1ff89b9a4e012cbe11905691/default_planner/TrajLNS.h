#ifndef TRAJ_LNS_H
#define TRAJ_LNS_H

#include "Types.h"
#include "Memory.h"
#include "search_node.h"
#include "heap.h"
#include "heuristics.h"
#include <iostream>

#include <set>

namespace DefaultPlanner{
// enum ADAPTIVE {RANDOM, CONGESTION, COUNT};
enum ADAPTIVE {RANDOM, CONGESTION, DEVIATION, COUNT};

extern std::vector<HeuristicTable> global_heuristictable;
extern Neighbors global_neighbors;

struct FW_Metric{
    int id;
    int deviation;
    int last_replan_t;
    int rand;

    FW_Metric(int i, int d, int l) : id(i), deviation(d),last_replan_t(l){};
    FW_Metric(){};
};

struct FlowHeuristic{
    HeuristicTable* h; 
    int target;
    int origin;
    pqueue_min_of open;
    MemoryPool mem;


    bool empty(){
        return mem.generated() == 0;
    }
    void reset(){
        // op_flows.clear();
        // depths.clear();
        // dists.clear();
        open.clear();
        mem.reset();
    }

};

class TrajLNS{
public:
    SharedEnvironment* env;
    std::vector<int> tasks;

    TimePoint start_time;
    int t_ms = 0;

    std::vector<Traj> trajs;
    std::vector<std::pair<int,int>> deviation_agents;

    std::vector<Int4> flow;
    std::vector<int> vertex_heat;
    std::vector<Int4> edge_heat;
    std::vector<bool> is_corridor;

    std::vector<HeuristicTable>& heuristics;
    std::vector<Dist2Path> traj_dists;
    std::vector<s_node> goal_nodes;
    std::vector<FW_Metric> fw_metrics;
    Neighbors& neighbors;

    int heat_decay_num = 8;
    int heat_decay_den = 10;
    int corridor_heat_threshold = 3;
    double astar_vertex_heat_weight = 0.5;
    double astar_edge_heat_weight = 1.0;
    double astar_corridor_multiplier = 2.5;
    double pibt_heat_weight = 0.3;

    int traj_inited = 0;
    int dist2path_inited = 0;
    int soc = 0;

    MemoryPool mem;

    void init_mem(){
        mem.init(env->map.size());
    }

    TrajLNS(SharedEnvironment* env, std::vector<HeuristicTable>& heuristics, Neighbors& neighbors)
        : env(env),
          tasks(env->num_of_agents),
          trajs(env->num_of_agents),
          flow(env->map.size(), Int4{{0,0,0,0}}),
          vertex_heat(env->map.size(), 0),
          edge_heat(env->map.size(), Int4{{0,0,0,0}}),
          is_corridor(env->map.size(), false),
          heuristics(heuristics),
          traj_dists(env->num_of_agents),
          goal_nodes(env->num_of_agents),
          fw_metrics(env->num_of_agents),
          neighbors(neighbors) {
    }

    TrajLNS() : heuristics(global_heuristictable), neighbors(global_neighbors) {}
};

}
#endif