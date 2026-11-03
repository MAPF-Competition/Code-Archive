#include "combined_track_planner_arbitration.hpp"
#include "combined_track_planner_facade_support.hpp"

namespace CombinedTrackPlanner {

bool try_plan_local_cluster_terminal_controller(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool try_plan_windowed_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal);
OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal);
OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms);
ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms);

namespace FacadeSupport {

bool try_plan_local_cluster_terminal_controller(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::try_plan_local_cluster_terminal_controller(
        env,
        rejected_proposal,
        min_plan_steps,
        proposal);
}

bool try_plan_windowed_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::try_plan_windowed_subset_repair(
        env,
        rejected_proposal,
        min_plan_steps,
        proposal);
}

bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal)
{
    return CombinedTrackPlanner::should_use_open_structured_shadow_repair(
        policy,
        env,
        rejected_proposal);
}

OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal)
{
    return CombinedTrackPlanner::analyze_open_structured_repair_shape(
        env,
        policy,
        base_proposal);
}

OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal)
{
    return CombinedTrackPlanner::evaluate_open_structured_rollout_admission(
        env,
        base_proposal,
        repair_proposal);
}

OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal)
{
    return CombinedTrackPlanner::evaluate_epibt_macro_rollout_admission(
        env,
        base_proposal,
        macro_proposal);
}

int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms)
{
    return CombinedTrackPlanner::planner_remaining_budget_ms(env, planner_time_limit_ms);
}

ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    return CombinedTrackPlanner::make_proposal_arbitration_rollout_base_cache(
        env,
        base_proposal);
}

ProposalArbitrationCandidate make_budget_skipped_arbitration_candidate(
    const ExternalPlannerProposal& base_proposal,
    const std::string& source,
    int remaining_ms,
    int required_ms,
    const std::string& reason)
{
    return CombinedTrackPlanner::make_budget_skipped_arbitration_candidate(
        base_proposal,
        source,
        remaining_ms,
        required_ms,
        reason);
}

ProposalArbitrationCandidate make_proposal_arbitration_candidate(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::string& source,
    bool is_base_window,
    const ProposalArbitrationRolloutBaseCache* base_cache)
{
    return CombinedTrackPlanner::make_proposal_arbitration_candidate(
        env,
        base_proposal,
        proposal,
        source,
        is_base_window,
        base_cache);
}

bool proposal_arbitration_candidate_better(
    const ProposalArbitrationCandidate& lhs,
    const ProposalArbitrationCandidate& rhs)
{
    return CombinedTrackPlanner::proposal_arbitration_candidate_better(lhs, rhs);
}

void emit_proposal_arbitration_trace(
    const SharedEnvironment& env,
    const std::vector<ProposalArbitrationCandidate>& candidates,
    const std::string& selected_source)
{
    CombinedTrackPlanner::emit_proposal_arbitration_trace(env, candidates, selected_source);
}

bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms)
{
    return CombinedTrackPlanner::should_skip_low_priority_arbitration_proposal_for_budget(
        env,
        planner_time_limit_ms,
        required_remaining_ms,
        remaining_ms);
}

}  // namespace FacadeSupport
}  // namespace CombinedTrackPlanner
