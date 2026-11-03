#include "combined_track_planner_facade_commit_helpers.hpp"

#include "Profile.h"
#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_primary_pipeline_diagnostics.hpp"

namespace CombinedTrackPlanner {

void commit_primary_pipeline_actions(
    SharedEnvironment& env,
    std::vector<std::vector<Action>>&& actions,
    Plan& plan)
{
    const int sanitized =
        CombinedTrackPlanner::FacadeSupport::sanitize_invalid_forward_actions(env, actions);
    if (sanitized > 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.sanitized_invalid_forward",
            sanitized);
    }
    plan.actions = std::move(actions);
}

void commit_primary_pipeline_proposal(
    SharedEnvironment& env,
    ExternalPlannerProposal&& proposal,
    bool used_facade,
    Plan& plan)
{
    record_external_planner_decision(proposal, used_facade);
    log_external_planner_decision(proposal, used_facade);
    commit_primary_pipeline_actions(env, std::move(proposal.actions), plan);
}

void record_external_facade_success_metrics(const ExternalPlannerProposal& proposal)
{
    LORR_PROFILE_COUNT("combined.planner.external_facade_success");
    LORR_PROFILE_ADD("combined.planner.external_facade_active_slots", proposal.active_slots);
    LORR_PROFILE_ADD(
        "combined.planner.external_facade_actionful_slots", proposal.actionful_slots);
    LORR_PROFILE_ADD(
        "combined.planner.external_facade_requested_forward",
        proposal.requested_forward);
    LORR_PROFILE_ADD(
        "combined.planner.external_facade_accepted_forward",
        proposal.accepted_forward);
    LORR_PROFILE_ADD(
        "combined.planner.external_facade_blocked_forward",
        proposal.blocked_forward);
}

}  // namespace CombinedTrackPlanner
