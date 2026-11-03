#include <Entry.h>

#include "bos_warehouse_all2_runtime.h"
#include "const.h"
#include "evaluation_map_switches.h"
#include "iron_sillm_runtime.h"
#include "lite_map_runtime.h"
#include "planner.h"
#include "map_strategy.h"
#include "lorr24_adapter.h"

namespace {

int compute_default_plan_horizon(const SharedEnvironment* env)
{
    if (env == nullptr || env->action_time <= 0 || env->max_counter <= 0)
        return 1;
    int horizon = std::max(
        1,
        env->min_planner_communication_time /
            (env->action_time * env->max_counter) +
            1);
    if (DefaultPlanner::is_warehouse_map(env))
        horizon = std::min(horizon, 2);
    return horizon;
}

} // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (DefaultPlanner::is_city_map(env))
    {
        int limit = preprocess_time_limit -
                    std::chrono::duration_cast<milliseconds>(
                        std::chrono::steady_clock::now() - env->plan_start_time)
                        .count() -
                    DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        BosWarehouseAll2Runtime::initialize_planner(limit, env);
        return;
    }

    if (DefaultPlanner::is_warehouse_map(env) ||
        DefaultPlanner::is_orz_map(env))
    {
        DefaultPlanner::initialize(preprocess_time_limit, env);
        return;
    }

    if (DefaultPlanner::is_iron_map(env))
    {
        int limit = preprocess_time_limit -
                    std::chrono::duration_cast<milliseconds>(
                        std::chrono::steady_clock::now() - env->plan_start_time)
                        .count() -
                    DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        IronSILLMRuntime::initialize_planner(limit, env);
        return;
    }

    LORR24Adapter::initialize_runtime(env, preprocess_time_limit);
}

void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    if (DefaultPlanner::is_city_map(env))
    {
        int limit = time_limit -
                    std::chrono::duration_cast<milliseconds>(
                        std::chrono::steady_clock::now() - env->plan_start_time)
                        .count() -
                    DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        BosWarehouseAll2Runtime::plan_actions(
            limit,
            plan.actions,
            env,
            compute_default_plan_horizon(env));
        return;
    }

    if (DefaultPlanner::is_warehouse_map(env) ||
        DefaultPlanner::is_orz_map(env))
    {
        DefaultPlanner::plan(
            time_limit,
            plan.actions,
            env,
            compute_default_plan_horizon(env));
        return;
    }

    if (DefaultPlanner::is_iron_map(env))
    {
        int limit = time_limit -
                    std::chrono::duration_cast<milliseconds>(
                        std::chrono::steady_clock::now() - env->plan_start_time)
                        .count() -
                    DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        int min_plan_steps =
            env->min_planner_communication_time /
                (env->action_time * env->max_counter) +
            1;
        IronSILLMRuntime::plan_actions(limit, plan.actions, env, min_plan_steps);
        return;
    }

    LORR24Adapter::plan_with_epibt(env, time_limit, plan);
}
