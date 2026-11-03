// FORK of default_planner/planner.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.
#ifndef TFOG_PLANNER
#define TFOG_PLANNER

// Default planner baseline used by src/MAPFPlanner.cpp.
//
// Implements Traffic Flow Optimised Guided PIBT: an anytime planner that first
// optimises traffic-flow guide paths, then runs PIBT to produce collision-free
// multi-step actions. More planning time yields higher-quality solutions.
//
// References:
//   Chen, Z., Harabor, D., Li, J., & Stuckey, P. J. (2024). Traffic flow
//   optimisation for lifelong multi-agent path finding. AAAI Conference on
//   Artificial Intelligence, Vol. 38, No. 18, pp. 20674-20682.
//   https://ojs.aaai.org/index.php/AAAI/article/view/30054/31856
//
//   Okumura, K., et al. (2022). Priority Inheritance with Backtracking (PIBT)
//   for iterative multi-agent path finding. Artificial Intelligence, Vol. 310.

#include "tfog_Types.h"
#include "tfog_TrajLNS.h"
#include <random>


namespace TFOG{

    
    void initialize(int preprocess_time_limit, SharedEnvironment* env);

    void plan(int time_limit, std::vector<std::vector<Action>> & actions,
                        SharedEnvironment* env, int num_steps=10);

    // total Frank-Wolfe outgoing-edge flow through a cell (scheduler reads this
    // as a real congestion signal; 0 before the first plan / off-grid)
    int cell_flow(int loc);

    // peak directional contraflow f[v->nbr]*f[nbr->v] over a cell's edges
    // (the guide-path astar's op_flow term; the two-way-corridor signal)
    int cell_contraflow(int loc);

    // opposing FW flow on directed edge from->to (flow leaving `to` toward
    // `from`) = the head-on traffic a from->to mover would fight
    int opposing_flow(int from, int to);

}
#endif