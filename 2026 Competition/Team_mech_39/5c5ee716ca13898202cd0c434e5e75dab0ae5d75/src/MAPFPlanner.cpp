#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

#include "maze/planner.hpp"
#include "room/planner.hpp"
#include "warehouse/planner.hpp"
#include "game/planner.hpp"
#include "iron/planner.hpp"
#include "random/planner.hpp"
#include "city/planner.hpp"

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
    if (maze::handles(env))
        maze::plan_initialize(limit, env);
    else if (room::handles(env))
        room::plan_initialize(limit, env);
    else if (warehouse::handles(env))
        warehouse::plan_initialize(limit, env);
    else if (game::handles(env))
        game::plan_initialize(limit, env);
    else if (iron::handles(env))
        iron::plan_initialize(limit, env);
    else if (random_map::handles(env))
        random_map::plan_initialize(limit, env);
    else if (city_map::handles(env))
        city_map::plan_initialize(limit, env);
    else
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
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    if (maze::handles(env))
        maze::plan(limit, plan.actions, env, min_plan_steps);
    else if (room::handles(env))
        room::plan(limit, plan.actions, env, min_plan_steps);
    else if (warehouse::handles(env))
        warehouse::plan(limit, plan.actions, env, min_plan_steps);
    else if (game::handles(env))
        game::plan(limit, plan.actions, env, min_plan_steps);
    else if (iron::handles(env))
        iron::plan(limit, plan.actions, env, min_plan_steps);
    else if (random_map::handles(env))
        random_map::plan(limit, plan.actions, env, min_plan_steps);
    else if (city_map::handles(env))
        city_map::plan(limit, plan.actions, env, min_plan_steps);
    else
        DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    return;
}
