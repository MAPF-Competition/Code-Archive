#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

void run_primary_pipeline_default_plan(
    MAPFPlanner& planner,
    int limit,
    int min_plan_steps,
    Plan& plan);

}  // namespace CombinedTrackPlanner
