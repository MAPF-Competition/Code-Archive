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
    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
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

    // Target deeper rollout than default's 2 steps to give the executor more delay-tolerance buffer.
    // Cap at 8 and only when PIBT can fit in <=25% of budget so FW phase keeps its working majority;
    // planner bails on episode_deadline so over-asking is safe.
    int default_min_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    int per_step_pibt_ms = std::max(1, DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100);
    int safe_max_steps = std::max(1, std::max(0, limit) / 4 / per_step_pibt_ms);
    int min_plan_steps = std::max(default_min_steps, std::min(8, safe_max_steps));
    DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps);
    return;
}
