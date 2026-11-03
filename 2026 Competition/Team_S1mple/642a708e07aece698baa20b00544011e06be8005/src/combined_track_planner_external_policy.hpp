#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

ExternalPlannerPolicy choose_external_planner_policy(
    const SharedEnvironment& env,
    int initial_active_agents);
int external_planner_horizon_for_policy(
    const ExternalPlannerPolicy& policy,
    int min_plan_steps);
bool should_skip_arena_external_facade(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy);
void update_arena_external_facade_cooldown(
    SharedEnvironment& env,
    const ExternalPlannerProposal& proposal);

}  // namespace CombinedTrackPlanner
