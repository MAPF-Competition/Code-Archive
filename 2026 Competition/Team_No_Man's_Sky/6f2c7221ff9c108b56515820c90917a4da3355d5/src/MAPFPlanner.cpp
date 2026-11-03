#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

#include "lorr_straple_bridge.h"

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
#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER
    straple_lorr_init_if_needed(env, preprocess_time_limit);
#else
    DefaultPlanner::initialize(limit, env);
#endif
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
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

#if defined(LORR_STRAPLE_USE_STRAPLE_PLANNER) && LORR_STRAPLE_USE_STRAPLE_PLANNER
    straple_lorr_path_plan(time_limit, plan, env);
#else
    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps);
#endif
}
