#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool build_external_base_window(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    int initial_active_agents,
    int min_plan_steps,
    ExternalFacadeBuildResult& build_result,
    int max_horizon_override = -1);
ExternalPlannerProposal evaluate_external_base_window(
    const ExternalFacadeBuildResult& build_result);

}  // namespace CombinedTrackPlanner
