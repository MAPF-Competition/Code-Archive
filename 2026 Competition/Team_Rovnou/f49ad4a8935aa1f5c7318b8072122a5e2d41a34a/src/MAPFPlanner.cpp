#include <Entry.h>

#include "planner.h"
#include "const.h"
#include "custom_planner.h"

#include <string>
#include <algorithm>

using milliseconds = std::chrono::milliseconds;
using SteadyClock = std::chrono::steady_clock;

// Map-classification-aware PIBT step count.
// Analysis (pibt_map_classification_test.cpp):
//   - warehouse/sortation: corridor bottleneck → fewer steps, more FW time
//   - large maps (800+ agents): FW iterations expensive → fewer steps
//   - small open maps: FW is fast → more steps OK
//
// Key trade-off: more PIBT steps = better local collision resolution
//                more FW time = better guide path quality (global)
// For warehouse, guide path quality matters more than local PIBT steps.
static int classify_optimal_steps(SharedEnvironment* env, int min_plan_steps) {
    std::string name = env->map_name;
    auto slash = name.find_last_of("/\\");
    if (slash != std::string::npos) name = name.substr(slash + 1);

    int optimal;
    if (name.find("warehouse") != std::string::npos ||
        name.find("sortation") != std::string::npos) {
        // Corridor maps: minimize PIBT steps to maximize FW guide path quality.
        // 5000 agents: even fewer steps (PIBT budget = 50ms * steps).
        optimal = (env->num_of_agents > 1000) ? 2 : 4;
    } else if (env->rows * env->cols > 50000) {
        // Large open maps (paris, brc202d): FW iterations expensive, balance needed.
        optimal = 8;
    } else {
        // Small open maps (random_32_32): FW is fast, more PIBT steps OK.
        optimal = 6;
    }

    // Never go below the system-mandated minimum.
    return std::max(min_plan_steps, optimal);
}

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit -
        std::chrono::duration_cast<milliseconds>(
            SteadyClock::now() - env->plan_start_time
        ).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    if (DefaultPlanner::USE_CUSTOM_PLANNER) {
        CustomPlanner::initialize(limit, env);
    } else {
        DefaultPlanner::initialize(limit, env);
    }
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    int limit = time_limit -
        std::chrono::duration_cast<milliseconds>(
            SteadyClock::now() - env->plan_start_time
        ).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps =
        static_cast<int>(env->min_planner_communication_time /
                         (env->action_time * env->max_counter)) + 1;

    if (DefaultPlanner::USE_CUSTOM_PLANNER) {
        CustomPlanner::plan(limit, plan.actions, env, min_plan_steps);
    } else {
        DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    }
}
