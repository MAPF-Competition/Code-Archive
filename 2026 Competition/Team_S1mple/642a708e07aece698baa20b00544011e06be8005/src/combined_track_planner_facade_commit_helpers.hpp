#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

void commit_primary_pipeline_actions(
    SharedEnvironment& env,
    std::vector<std::vector<Action>>&& actions,
    Plan& plan);
void commit_primary_pipeline_proposal(
    SharedEnvironment& env,
    ExternalPlannerProposal&& proposal,
    bool used_facade,
    Plan& plan);
void record_external_facade_success_metrics(
    const ExternalPlannerProposal& proposal);

}  // namespace CombinedTrackPlanner
