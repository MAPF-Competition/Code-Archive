#pragma once

#include "combined_track_planner_internal.hpp"
#include "combined_track_planner_scoped_env.hpp"

bool is_windowed_subset_repair_reason(const std::string& reason);
bool should_try_windowed_subset_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
bool try_plan_windowed_subset_repair_impl(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    const std::string& profile_suffix,
    PrimaryPlannerLane lane,
    bool record_sparse_diagnostics,
    const ExternalPlannerProposal* action_reference_proposal = nullptr);
bool try_plan_windowed_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool should_try_windowed_primary_subset_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
bool is_open_structured_repair_reason(const std::string& reason);
bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal);
std::vector<State> rollout_proposal_prefix_for_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal,
    int apply_steps);
OpenStructuredRolloutShadowMetrics project_downstream_frontier_shadow(
    const SharedEnvironment& env,
    const std::vector<State>& initial_states,
    int rollout_steps);
OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal);
OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
bool should_skip_proposal_arbitration_rollout_pre_gate(
    const std::string& source,
    int immediate_accepted_gain,
    int immediate_blocked_reduction,
    int immediate_actionful_gain);
ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms);
bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms);
