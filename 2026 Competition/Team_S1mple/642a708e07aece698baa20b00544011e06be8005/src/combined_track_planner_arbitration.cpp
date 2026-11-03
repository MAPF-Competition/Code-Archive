#include "combined_track_planner_arbitration.hpp"
#include "combined_track_planner_runtime_support.hpp"

#include <algorithm>
#include <iostream>

namespace CombinedTrackPlanner {

std::vector<State> rollout_proposal_prefix_for_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal,
    int apply_steps);
OpenStructuredRolloutShadowMetrics project_downstream_frontier_shadow(
    const SharedEnvironment& env,
    const std::vector<State>& initial_states,
    int rollout_steps);
bool should_skip_proposal_arbitration_rollout_pre_gate(
    const std::string& source,
    int immediate_accepted_gain,
    int immediate_blocked_reduction,
    int immediate_actionful_gain);
bool planner_benchmark_diag_enabled();
int current_planner_cycle();

ProposalArbitrationCandidate make_budget_skipped_arbitration_candidate(
    const ExternalPlannerProposal& base_proposal,
    const std::string& source,
    int remaining_ms,
    int required_ms,
    const std::string& reason)
{
    ProposalArbitrationCandidate candidate;
    candidate.source = source;
    candidate.proposal = base_proposal;
    candidate.proposal.success = false;
    candidate.proposal.policy_name =
        base_proposal.policy_name.empty() ? source : base_proposal.policy_name;
    candidate.proposal.rejection_reason = reason;
    candidate.proposal.shadow_diagnostic_reason = reason;
    candidate.proposal.structural_lane = source + "_budget_skip";
    candidate.budget_skipped = true;
    candidate.budget_remaining_ms = remaining_ms;
    candidate.budget_required_ms = required_ms;
    candidate.budget_skip_reason = reason;
    return candidate;
}

OpenStructuredRolloutShadowSummary evaluate_proposal_arbitration_rollout(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& candidate_proposal,
    const ProposalArbitrationRolloutBaseCache* base_cache,
    bool* base_cache_hit)
{
    if (base_cache_hit != nullptr)
        *base_cache_hit = false;
    OpenStructuredRolloutShadowSummary summary;
    const int shared_horizon =
        std::min(base_proposal.horizon, candidate_proposal.horizon);
    if (shared_horizon <= 0)
        return summary;

    summary.checked = true;
    summary.apply_steps =
        std::max(1, std::min(arbitration_rollout_apply_steps(), shared_horizon));
    summary.rollout_steps = arbitration_rollout_admission_steps();

    if (base_cache != nullptr && base_cache->ready &&
        base_cache->apply_steps == summary.apply_steps &&
        base_cache->rollout_steps == summary.rollout_steps)
    {
        summary.base = base_cache->metrics;
        if (base_cache_hit != nullptr)
            *base_cache_hit = true;
    }
    else
    {
        const std::vector<State> base_states = rollout_proposal_prefix_for_shadow(
            env, base_proposal, summary.apply_steps);
        summary.base =
            project_downstream_frontier_shadow(env, base_states, summary.rollout_steps);
    }
    const std::vector<State> candidate_states = rollout_proposal_prefix_for_shadow(
        env, candidate_proposal, summary.apply_steps);
    summary.repair =
        project_downstream_frontier_shadow(env, candidate_states, summary.rollout_steps);

    summary.immediate_accepted_gain =
        candidate_proposal.accepted_forward - base_proposal.accepted_forward;
    summary.immediate_actionful_gain =
        candidate_proposal.actionful_slots - base_proposal.actionful_slots;
    summary.immediate_blocked_reduction =
        base_proposal.blocked_forward - candidate_proposal.blocked_forward;
    summary.rollout_accepted_gain =
        summary.repair.accepted_forward - summary.base.accepted_forward;
    summary.rollout_actionful_gain =
        summary.repair.actionful_slots - summary.base.actionful_slots;
    summary.rollout_blocked_reduction =
        summary.base.blocked_forward - summary.repair.blocked_forward;
    summary.combined_accepted_gain =
        summary.immediate_accepted_gain + summary.rollout_accepted_gain;
    summary.combined_actionful_gain =
        summary.immediate_actionful_gain + summary.rollout_actionful_gain;
    summary.combined_blocked_reduction =
        summary.immediate_blocked_reduction + summary.rollout_blocked_reduction;

    if (summary.repair.accepted_forward < summary.base.accepted_forward)
        summary.gate_reason = "arbitration_rollout_worse_accepted";
    else if (
        summary.repair.actionful_slots < summary.base.actionful_slots &&
        !arbitration_actionful_preserved_or_supported_by_accepted_yield(
            summary.base.actionful_slots,
            summary.repair.actionful_slots,
            summary.combined_accepted_gain))
    {
        summary.gate_reason = "arbitration_rollout_worse_actionful";
    }
    else if (summary.repair.blocked_forward > summary.base.blocked_forward)
        summary.gate_reason = "arbitration_rollout_worse_blocked";
    else
        summary.gate_reason = "accepted";

    return summary;
}

ProposalArbitrationCandidate make_proposal_arbitration_candidate(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::string& source,
    bool is_base_window,
    const ProposalArbitrationRolloutBaseCache* base_cache)
{
    ProposalArbitrationCandidate candidate;
    candidate.source = source;
    candidate.proposal = proposal;
    candidate.is_base_window = is_base_window;
    if (!proposal.success)
        return candidate;

    if (is_base_window)
    {
        candidate.eligible = true;
        return candidate;
    }

    candidate.combined_accepted_gain =
        proposal.accepted_forward - base_proposal.accepted_forward;
    candidate.combined_blocked_reduction =
        base_proposal.blocked_forward - proposal.blocked_forward;
    candidate.combined_actionful_gain =
        proposal.actionful_slots - base_proposal.actionful_slots;
    if (should_skip_proposal_arbitration_rollout_pre_gate(
            source,
            candidate.combined_accepted_gain,
            candidate.combined_blocked_reduction,
            candidate.combined_actionful_gain))
    {
        candidate.rollout_pre_gate_skipped = true;
        candidate.rollout_summary.gate_reason = "arbitration_pre_gate_actionful_only";
        return candidate;
    }

    candidate.rollout_summary =
        evaluate_proposal_arbitration_rollout(
            env,
            base_proposal,
            proposal,
            base_cache,
            &candidate.rollout_base_cache_hit);
    if (candidate.rollout_summary.checked)
    {
        candidate.combined_accepted_gain =
            candidate.rollout_summary.combined_accepted_gain;
        candidate.combined_blocked_reduction =
            candidate.rollout_summary.combined_blocked_reduction;
        candidate.combined_actionful_gain =
            candidate.rollout_summary.combined_actionful_gain;
        const bool immediate_no_regression =
            arbitration_proposal_metrics_no_regression_with_gain(
                proposal,
                base_proposal);
        const bool strong_rollout_yield =
            candidate.combined_accepted_gain >=
                arbitration_secondary_low_quality_min_combined_accepted_gain() &&
            candidate.combined_blocked_reduction >=
                arbitration_secondary_low_quality_min_combined_blocked_reduction();
        candidate.eligible =
            candidate.rollout_summary.gate_reason == "accepted" &&
            candidate.combined_accepted_gain >= 0 &&
            candidate.combined_blocked_reduction >= 0 &&
            (candidate.combined_accepted_gain > 0 ||
             candidate.combined_blocked_reduction > 0 ||
             candidate.combined_actionful_gain > 0 ||
             immediate_no_regression) &&
            (immediate_no_regression || strong_rollout_yield);
        return candidate;
    }

    candidate.eligible = arbitration_proposal_metrics_no_regression_with_gain(
        proposal, base_proposal);
    return candidate;
}

bool proposal_arbitration_candidate_better(
    const ProposalArbitrationCandidate& candidate,
    const ProposalArbitrationCandidate& current)
{
    if (candidate.eligible != current.eligible)
        return candidate.eligible;
    if (!candidate.eligible)
        return false;
    if (candidate.combined_accepted_gain != current.combined_accepted_gain)
    {
        return candidate.combined_accepted_gain >
               current.combined_accepted_gain;
    }
    if (candidate.combined_blocked_reduction !=
        current.combined_blocked_reduction)
    {
        return candidate.combined_blocked_reduction >
               current.combined_blocked_reduction;
    }
    if (candidate.combined_actionful_gain != current.combined_actionful_gain)
    {
        return candidate.combined_actionful_gain >
               current.combined_actionful_gain;
    }
    if (candidate.proposal.accepted_forward != current.proposal.accepted_forward)
        return candidate.proposal.accepted_forward > current.proposal.accepted_forward;
    if (candidate.proposal.blocked_forward != current.proposal.blocked_forward)
        return candidate.proposal.blocked_forward < current.proposal.blocked_forward;
    if (candidate.proposal.actionful_slots != current.proposal.actionful_slots)
        return candidate.proposal.actionful_slots > current.proposal.actionful_slots;
    if (candidate.is_base_window != current.is_base_window)
        return current.is_base_window;
    return candidate.source < current.source;
}

void emit_proposal_arbitration_trace(
    const SharedEnvironment& env,
    const std::vector<ProposalArbitrationCandidate>& candidates,
    const std::string& selected_source)
{
    if (!planner_benchmark_diag_enabled())
        return;
    for (const ProposalArbitrationCandidate& candidate : candidates)
    {
        std::cout << "[LORR_PROPOSAL_ARBITRATION]"
                  << " timestep=" << env.curr_timestep
                  << " planner_cycle=" << current_planner_cycle()
                  << " selected_source=" << selected_source
                  << " source=" << candidate.source
                  << " eligible=" << (candidate.eligible ? 1 : 0)
                  << " success=" << (candidate.proposal.success ? 1 : 0)
                  << " profile=" << candidate.proposal.policy_name
                  << " lane=" << candidate.proposal.structural_lane
                  << " accepted_fw=" << candidate.proposal.accepted_forward
                  << " blocked_fw=" << candidate.proposal.blocked_forward
                  << " actionful_slots=" << candidate.proposal.actionful_slots
                  << " rollout_checked="
                  << (candidate.rollout_summary.checked ? 1 : 0)
                  << " rollout_pre_gate_skipped="
                  << (candidate.rollout_pre_gate_skipped ? 1 : 0)
                  << " rollout_base_cache_hit="
                  << (candidate.rollout_base_cache_hit ? 1 : 0)
                  << " budget_skipped="
                  << (candidate.budget_skipped ? 1 : 0)
                  << " budget_remaining_ms="
                  << candidate.budget_remaining_ms
                  << " budget_required_ms="
                  << candidate.budget_required_ms
                  << " budget_skip_reason="
                  << candidate.budget_skip_reason
                  << " rollout_gate_reason="
                  << candidate.rollout_summary.gate_reason
                  << " combined_accepted_gain="
                  << candidate.combined_accepted_gain
                  << " combined_blocked_reduction="
                  << candidate.combined_blocked_reduction
                  << " combined_actionful_gain="
                  << candidate.combined_actionful_gain
                  << std::endl;
    }
}

}  // namespace CombinedTrackPlanner
