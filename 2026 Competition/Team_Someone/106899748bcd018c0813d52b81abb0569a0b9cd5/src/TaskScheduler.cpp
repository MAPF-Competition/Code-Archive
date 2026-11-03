#include "TaskScheduler.h"

#include "LorrPreprocess.h"
#include "scheduler.h"
#include "const.h"

#include <algorithm>
#include <cstdlib>
#include <string>

namespace {
std::string lorr_scheduler_variant()
{
    const char* raw = std::getenv("LORR_SCHED_VARIANT");
    return raw ? std::string(raw) : std::string("smart");
}

bool lorr_use_default_scheduler()
{
    const std::string v = lorr_scheduler_variant();
    return v == "default" || v == "baseline" || v == "original";
}
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    if (lorr_use_default_scheduler())
    {
        int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_initialize(std::max(1, limit), env);
        return;
    }

    // Spend preprocessing on map structure/oracles once. The default scheduler
    // initializer is kept for compatibility but receives only a tiny budget.
    int custom_limit = std::max(1, preprocess_time_limit - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    LORR::initialize_preprocessing(env, custom_limit);
    DefaultPlanner::schedule_initialize(1, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    if (lorr_use_default_scheduler())
    {
        int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_plan(std::max(1, limit), proposed_schedule, env);
        return;
    }

    // The planner is anytime; keep scheduling bounded and deterministic.
    // For very large teams we still cap the scheduler so the traffic-flow/PIBT
    // phase receives most of the communication window.
    const std::string variant = lorr_scheduler_variant();
    int budget = std::max(5, std::min(time_limit / 4, 220));
    if (env != nullptr && env->num_of_agents >= 5000)
        budget = std::max(10, std::min(time_limit / 5, 260));
    else if (env != nullptr && env->num_of_agents <= 500)
        budget = std::max(10, std::min(time_limit / 3, 160));

    const LORR::MapKind kind = LORR::map_kind();
    const bool auto_fast_budget = (variant.find("smart") != std::string::npos) &&
        (kind == LORR::MapKind::Maze || kind == LORR::MapKind::Room || kind == LORR::MapKind::Game);

    if (variant == "fast" || variant == "low_budget" || auto_fast_budget)
        budget = std::max(5, std::min(time_limit / 8, 80));
    else if (variant == "slow" || variant == "high_budget")
        budget = std::max(20, std::min(time_limit / 2, 420));

    LORR::SchedulerStats stats;
    if (!LORR::smart_schedule_plan(budget, proposed_schedule, env, &stats))
    {
        int fallback_limit = std::max(1, std::min(time_limit / 8, 50));
        DefaultPlanner::schedule_plan(fallback_limit, proposed_schedule, env);
    }
}
