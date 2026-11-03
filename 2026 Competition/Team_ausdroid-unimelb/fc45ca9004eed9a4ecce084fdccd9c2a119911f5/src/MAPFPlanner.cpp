#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

#include <Objects/Environment/environment.hpp>

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 * 
 * This function call the planner initialize function with a time limit fore preprocessing.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // DefaultPlanner::initialize(limit, env);
    init_environment(*env);

    return;
}

/**
 * Plans a path using default planner
 * 
 * This function performs path planning within the timelimit given, and call the plan function in default planner.
 * The planned actions are output to the provided actions vector.
 * 
 * @param time_limit The time limit allocated for planning (in milliseconds).
 * @param actions A reference to a vector that will be populated with the planned actions (next action for each agent).
 */
void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    auto start = std::chrono::steady_clock::now();

    std::cout << "=== EPLANNER START ===" << std::endl;

    TimePoint end_time = env->plan_start_time + Milliseconds(time_limit - 50);

    update_environment(*env);

    auto [p, desired_plan, operations_plan] = eplanner.plan(end_time);

    auto end = std::chrono::steady_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end - start
    ).count();

    std::cout << "Planner runtime: "
              << duration
              << " ms"
              << std::endl;

    plan.actions.clear();
    plan.actions.resize(operations_plan.size());

    for (int i = 0; i < operations_plan.size(); i++) {
        plan.actions[i] = std::vector<Action>(
            operations_plan[i].begin(),
            operations_plan[i].end()
        );
    }

    std::cout << "=== EPLANNER END ===" << std::endl;
}