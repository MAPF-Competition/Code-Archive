#include <random>
#include <type_traits>
#include <utility>
#include <Entry.h>

//default planner includes
#include "planner.h"
#include "const.h"
#include "log_flags.h"

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 * 
 * This function call the planner initialize function with a time limit fore preprocessing.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    LogFlags::init_and_log();   // unconditional; exactly one [LOG-FLAGS] stderr line per run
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
// Compile-time detection: Plan::guide_paths is a local-only debug/visualization
// member (added in inc/Plan.h). At evaluation time the server resets inc/Plan.h
// to upstream v3.1.0 (which lacks the member), so guard the assign via SFINAE
// to keep this file compile-compatible post-reset.
template <typename, typename = void>
struct _has_guide_paths : std::false_type {};
template <typename T>
struct _has_guide_paths<T, std::void_t<decltype(std::declval<T&>().guide_paths)>> : std::true_type {};

template <typename P, typename V>
std::enable_if_t<_has_guide_paths<P>::value>
_maybe_set_guide_paths(P& p, const V& gp) {
    p.guide_paths.assign(gp.begin(), gp.end());
}
template <typename P, typename V>
std::enable_if_t<!_has_guide_paths<P>::value>
_maybe_set_guide_paths(P&, const V&) {}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    const int min_plan_steps = min_plan_steps_for_window(
        env->min_planner_communication_time,
        env->action_time,
        env->max_counter);
    DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps);

    if (LogFlags::plan()) {
        _maybe_set_guide_paths(plan, DefaultPlanner::get_guide_paths());
    }
    return;
}
