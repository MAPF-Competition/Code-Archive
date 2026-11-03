#include <random>
#include <Entry.h>

#include "planner.h"
#include "const.h"
#include "LorrPreprocess.h"

#include <algorithm>
#include <cstdlib>
#include <string>

namespace {
std::string lorr_scheduler_variant()
{
    const char* raw = std::getenv("LORR_SCHED_VARIANT");
    return raw ? std::string(raw) : std::string("smart");
}

bool lorr_use_default_mode()
{
    const std::string v = lorr_scheduler_variant();
    return v == "default" || v == "baseline" || v == "original";
}
}

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (lorr_use_default_mode())
    {
        int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(
            std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::initialize(std::max(1, limit), env);
        return;
    }

    int elapsed = std::chrono::duration_cast<milliseconds>(
        std::chrono::steady_clock::now() - env->plan_start_time).count();
    int remaining = preprocess_time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (remaining > 0)
    {
        // Idempotent: if the scheduler already built the map data, this is a no-op.
        LORR::initialize_preprocessing(env, std::min(remaining / 2, 2000));
    }

    elapsed = std::chrono::duration_cast<milliseconds>(
        std::chrono::steady_clock::now() - env->plan_start_time).count();
    int limit = preprocess_time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(std::max(1, limit), env);
}

void MAPFPlanner::plan(int time_limit, Plan & plan) 
{
    int elapsed = std::chrono::duration_cast<milliseconds>(
        std::chrono::steady_clock::now() - env->plan_start_time).count();
    int limit = time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    if (!lorr_use_default_mode())
    {
        // On small exact maps, move the protected planner's per-goal BFS work into
        // our precomputed all-pairs oracle. Keep the budget tiny and only for goals
        // that have not been warmed before.
        if (limit > 30)
        {
            int warm_budget = std::min(20, std::max(0, limit / 20));
            LORR::warm_default_planner_heuristics(env, warm_budget);
            elapsed = std::chrono::duration_cast<milliseconds>(
                std::chrono::steady_clock::now() - env->plan_start_time).count();
            limit = time_limit - elapsed - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        }
    }

    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    DefaultPlanner::plan(std::max(1, limit), plan.actions, env, min_plan_steps);
}
