#include <random>
#include <Entry.h>

#include "default_planner/planner.h"
#include "default_planner/const.h"

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(limit, env);
    return;
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    return;
}
