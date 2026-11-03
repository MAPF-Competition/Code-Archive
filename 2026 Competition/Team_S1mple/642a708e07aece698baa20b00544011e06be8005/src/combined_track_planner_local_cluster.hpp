#pragma once

#include "combined_track_planner_internal.hpp"

bool try_plan_local_cluster_terminal_controller(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
