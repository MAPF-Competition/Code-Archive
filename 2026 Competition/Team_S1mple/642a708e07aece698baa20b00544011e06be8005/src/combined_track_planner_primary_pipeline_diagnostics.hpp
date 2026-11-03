#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

void log_external_planner_decision(
    const ExternalPlannerProposal& proposal,
    bool used_facade);
void record_external_planner_decision(
    const ExternalPlannerProposal& proposal,
    bool used_facade);
void reset_external_planner_episode_diagnostics();

}  // namespace CombinedTrackPlanner
