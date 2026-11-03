#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool try_commit_external_facade_legacy_repair_fallbacks(
    MAPFPlanner& planner,
    ExternalPlannerProposal& proposal,
    int min_plan_steps,
    Plan& plan);
bool try_run_external_primary_pipeline(
    MAPFPlanner& planner,
    int time_limit,
    int min_plan_steps,
    Plan& plan);

}  // namespace CombinedTrackPlanner
