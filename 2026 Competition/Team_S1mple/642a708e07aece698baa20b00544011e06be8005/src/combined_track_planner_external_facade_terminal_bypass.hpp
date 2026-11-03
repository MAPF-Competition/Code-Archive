#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool try_handle_external_facade_terminal_bypass(
    SharedEnvironment& env,
    int min_plan_steps,
    PrimaryPlannerFrame& frame,
    ExternalPlannerProposal& proposal);

}  // namespace CombinedTrackPlanner
