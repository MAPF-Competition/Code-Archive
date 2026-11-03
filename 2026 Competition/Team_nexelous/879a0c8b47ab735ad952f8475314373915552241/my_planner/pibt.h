#ifndef MY_PLANNER_PIBT_H
#define MY_PLANNER_PIBT_H

#include "SharedEnv.h"
#include "ActionModel.h"
#include <vector>
#include <algorithm>
#include <random>

namespace MyPlanner
{

struct PIBTState {
    std::vector<int> occupied_now;
    std::vector<int> occupied_next;
    std::vector<float> tie_breakers;
    std::mt19937 rng;

    PIBTState() : rng(0) {}
    void resize(int map_size) {
        occupied_now.assign(map_size, -1);
        occupied_next.assign(map_size, -1);
        tie_breakers.resize(map_size);
    }
};

struct Operation
{
    std::vector<Action> actions;
    int end_location;
    int end_orientation;
    int heuristic;
};

void pibt_plan(int time_limit, std::vector<std::vector<Action>>& actions,
               SharedEnvironment* env, int num_steps);

// Single-step config generator for LaCAM: takes arbitrary positions/orientations
// and returns the next-step positions/orientations + first actions after one ePIBT step.
// If lns_agent >= 0, that agent gets highest priority (for per-step LNS refinement).
void epibt_single_step_config(
    const std::vector<int>& start_locs,
    const std::vector<int>& start_oris,
    std::vector<int>& next_locs,
    std::vector<int>& next_oris,
    std::vector<Action>& first_actions,
    std::vector<std::vector<Action>>& inherited_ops_input,
    std::vector<std::vector<Action>>& inherited_ops_output,
    SharedEnvironment* env,
    const std::vector<int>& goal_locs,
    const std::vector<bool>& has_goal,
    int lns_agent = -1);

// Guidance hint from local guidance: preferred next location per agent
extern std::vector<int> pibt_guidance_next;

}

#endif
