#include <cstdlib>
#include <random>
#include <Entry.h>

//default planner includes
#include "pp/planner.h"
#include "pp/const.h"

// EPIBT planner (vendored from the NMS 2024 winning entry, MIT — see
// src/epibt/LICENSE), enabled per map family.
#include "epibt/epibt_planner.hpp"

// Decided once per run in initialize(): EPIBT handles the 2026
// maze / random / room / warehouse (fulfill) families; everything else
// (Boston, orz900d, iron, unknown maps) stays on the existing planner.
static bool use_epibt = false;

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 * 
 * This function call the planner initialize function with a time limit fore preprocessing.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    use_epibt = epibt::is_epibt_map(env);
    // local A/B testing escape hatches; unset in evaluation, where the map
    // family alone decides. EPIBT_MAPS=+random,+room etc. edits the enabled
    // family set inside is_epibt_map; EPIBT_DISABLE trumps everything.
    if (std::getenv("EPIBT_DISABLE") != nullptr)
    {
        use_epibt = false;
    }
    if (use_epibt)
    {
        epibt::initialize(env, preprocess_time_limit);
        return;
    }

    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - MyPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    MyPlanner::initialize(limit, env);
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
    if (use_epibt)
    {
        epibt::plan(env, time_limit, plan);
        return;
    }

    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - MyPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    MyPlanner::plan(limit, plan.actions, env,min_plan_steps);
    return;
}
