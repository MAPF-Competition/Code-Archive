#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 * 
 * This function call the planner initialize function with a time limit fore preprocessing.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (env == nullptr)
        return;

    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int elapsed = std::chrono::duration_cast<milliseconds>(
        std::chrono::steady_clock::now() - env->plan_start_time).count();
    int limit = preprocess_time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    limit = std::max(1, limit);

    DefaultPlanner::initialize(limit, env);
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
    if (env == nullptr)
        return;

    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int elapsed = std::chrono::duration_cast<milliseconds>(
        std::chrono::steady_clock::now() - env->plan_start_time).count();
    int limit = time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    limit = std::max(1, limit);

    int denom = env->action_time * env->max_counter;
    int min_plan_steps = 2;
    if (denom > 0)
        min_plan_steps = (int)(env->min_planner_communication_time / denom) + 1;
    min_plan_steps = std::max(1, min_plan_steps);

    DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps);
    return;
}
