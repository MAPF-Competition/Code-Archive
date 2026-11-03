#include "combined_track_planner_primary_pipeline_entry.hpp"

#include <iostream>

#include "Profile.h"
#include "combined_track_cuda.h"
#include "combined_track_planner_default_pipeline_entry.hpp"
#include "combined_track_planner_external_facade.hpp"
#include "combined_track_planner_external_policy.hpp"
#include "combined_track_planner_facade_commit_helpers.hpp"
#include "combined_track_planner_facade_fallback_controller.hpp"
#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_primary_pipeline_diagnostics.hpp"
#include "combined_track_planner_runtime_support.hpp"

namespace CombinedTrackPlanner {

void run_primary_pipeline_entry(
    MAPFPlanner& planner,
    int time_limit,
    int limit,
    int min_plan_steps,
    Plan& plan)
{
    if (planner_frontier_score_enabled())
    {
        planner_debug_marker("plan.before_score_frontier");
        CombinedTrackCuda::score_planner_frontier(*planner.env, limit, min_plan_steps);
        planner_debug_marker("plan.after_score_frontier");
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.score_frontier_skipped_no_consumer");
    }

    if (try_run_external_primary_pipeline(
            planner,
            time_limit,
            min_plan_steps,
            plan))
    {
        return;
    }

    run_primary_pipeline_default_plan(
        planner,
        limit,
        min_plan_steps,
        plan);
}

}  // namespace CombinedTrackPlanner
