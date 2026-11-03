#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool select_city_strict_subset_primary_agents(
    const ShortHorizonSubsetContext& context,
    CitySubsetPrimarySelection& selection,
    std::string* skip_reason = nullptr,
    bool record_selector_diagnostics = true);
bool try_plan_city_strict_subset_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
ExternalPlannerProposal run_external_facade_repair_orchestration(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms,
    PrimaryPlannerFrame& frame,
    ExternalPlannerProposal evaluated_proposal);

}  // namespace CombinedTrackPlanner
