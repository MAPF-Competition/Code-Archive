#include <random>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"

#include <bridge/shared_env_bridge.hpp>
#include <algorithm>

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
    const int clamped_limit = std::max(0, limit);

    // Тест явно отключён? — никакой код не запускается. Не строим heuristics,
    // не зовём ни DEFAULT, ни наш planner. Это нужно чтобы preprocessing на
    // отключённой карте занимал ~0 (особенно важно для iron, где default
    // heuristics инициализируется секундами). plan() будет возвращать W для
    // всех агентов.
    if (straple::is_test_disabled(env)) {
        return;
    }

    if (straple::use_straple_planner(env)) {
        straple::init_from_shared_env(env, clamped_limit);
    } else {
        DefaultPlanner::initialize(clamped_limit, env);
    }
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
    const int clamped_limit = std::max(0, limit);

    // Тест отключён → dummy plan: пустые vectors per-agent (executor увидит
    // staged_actions пустыми и вернёт W для всех агентов, как при empty plan
    // от DEFAULT'а; см. comments в Executor.cpp).
    if (straple::is_test_disabled(env)) {
        plan.actions.assign(static_cast<size_t>(env->num_of_agents), {});
        return;
    }

    if (straple::use_straple_planner(env)) {
        straple::plan_paths_from_shared_env(clamped_limit, plan, env);
    } else {
        int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
        DefaultPlanner::plan(clamped_limit, plan.actions, env, min_plan_steps);
    }
}
