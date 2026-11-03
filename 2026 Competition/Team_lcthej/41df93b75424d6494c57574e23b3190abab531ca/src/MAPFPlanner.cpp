#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <random>
#include <string>
#include <Entry.h>

#include "SotaContext.h"
#include "SotaPlanner.h"
#include "Metrics.h"

#include "planner.h"
#include "const.h"
#include "lorr_online.h"

namespace {

bool env_flag_enabled(const char* name)
{
    const char* value = std::getenv(name);
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

bool sota_planner_enabled()
{
    if (env_flag_enabled("LORR_SOTA_DISABLE")) return false;
    if (env_flag_enabled("LORR_SOTA_PLANNER_DISABLE")) return false;
    return env_flag_enabled("LORR_SOTA_PLANNER_ENABLE");
}

} // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlinePlannerInitialize(env, preprocess_time_limit))
    {
        lorr_metrics::record_runtime("planner", "initialize", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("planner", "sillm", "default_or_sota", env);

    const bool use_sota_planner = sota_planner_enabled();
    if (use_sota_planner)
    {
        sota::SotaPlanner sota_planner;
        sota_planner.initialize(preprocess_time_limit, env);
    }

    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (limit < 0) limit = 0;
    DefaultPlanner::initialize(limit, env);
    lorr_metrics::record_runtime("planner", "initialize", env, metrics_timer.elapsed_us(), true, false, use_sota_planner, attempted_sillm || use_sota_planner);
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlinePlan(env, time_limit, plan))
    {
        lorr_metrics::record_plan("planner", "plan", env, plan);
        lorr_metrics::record_runtime("planner", "plan", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("planner", "sillm", "default_or_sota", env);

    sota::SotaPlanner sota_planner;
    const bool use_sota_planner = sota_planner_enabled();
    if (use_sota_planner)
    {
        auto context = sota::SotaContext::for_environment(env);
        sota::ScopedTimer timer(context.get(), sota::SotaComponent::Planner);
        if (sota_planner.plan(time_limit, plan, env))
        {
            sota_planner.observe_plan(plan, env);
            lorr_metrics::record_plan("planner", "plan", env, plan);
            lorr_metrics::record_runtime("planner", "plan", env, metrics_timer.elapsed_us(), false, false, true, false);
            return;
        }
        lorr_metrics::record_fallback("planner", "sota", "default", env);
    }

    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (limit < 0) limit = 0;
    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    if (use_sota_planner) sota_planner.observe_plan(plan, env);
    lorr_metrics::record_plan("planner", "plan", env, plan);
    lorr_metrics::record_runtime("planner", "plan", env, metrics_timer.elapsed_us(), true, false, false, attempted_sillm || use_sota_planner);
}
