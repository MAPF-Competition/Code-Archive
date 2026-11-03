#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

ExternalPlannerProposal try_plan_external_facade(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms);
void run_epibt_macro_shadow_diagnostic(
    SharedEnvironment& env,
    int min_plan_steps);

}  // namespace CombinedTrackPlanner
