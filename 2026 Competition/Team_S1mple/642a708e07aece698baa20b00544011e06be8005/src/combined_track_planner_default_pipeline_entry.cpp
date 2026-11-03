#include "combined_track_planner_default_pipeline_entry.hpp"

#include "Profile.h"
#include "combined_track_planner_runtime_support.hpp"
#include "planner.h"

namespace CombinedTrackPlanner {

void run_primary_pipeline_default_plan(
    MAPFPlanner& planner,
    int limit,
    int min_plan_steps,
    Plan& plan)
{
    planner_debug_marker("plan.before_prewarm");
    prewarm_planner_heuristics(*planner.env, limit, min_plan_steps);
    planner_debug_marker("plan.after_prewarm");
    const int city_flow_budget_cap_ms =
        city_default_planner_flow_budget_cap_ms(*planner.env);
    int default_plan_limit = limit;
    if (city_flow_budget_cap_ms >= 0 &&
        city_default_planner_flow_budget_cap_enabled(*planner.env))
    {
        default_plan_limit =
            default_planner_limit_for_flow_budget_cap(
                *planner.env,
                limit,
                min_plan_steps,
                city_flow_budget_cap_ms);
        LORR_PROFILE_ADD(
            "combined.planner.city_default_flow_budget_cap_ms",
            city_flow_budget_cap_ms);
        LORR_PROFILE_ADD(
            "combined.planner.city_default_flow_budget_cap_limit_delta_ms",
            limit - default_plan_limit);
        LORR_PROFILE_COUNT(
            "combined.planner.city_default_flow_budget_cap_applied");
    }
    else if (city_flow_budget_cap_ms >= 0)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.city_default_flow_budget_cap_skipped_unavailable");
    }
    DefaultPlanner::plan(
        default_plan_limit,
        plan.actions,
        planner.env,
        min_plan_steps);
    const int sanitized =
        sanitize_default_pipeline_actions(*planner.env, plan.actions);
    if (sanitized > 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.sanitized_invalid_forward",
            sanitized);
    }
    planner_debug_marker("plan.after_default_plan");
}

}  // namespace CombinedTrackPlanner
