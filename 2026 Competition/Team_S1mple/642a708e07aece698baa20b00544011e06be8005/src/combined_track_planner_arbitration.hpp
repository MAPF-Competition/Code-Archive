#pragma once

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

ProposalArbitrationCandidate make_budget_skipped_arbitration_candidate(
    const ExternalPlannerProposal& base_proposal,
    const std::string& source,
    int remaining_ms,
    int required_ms,
    const std::string& reason);
OpenStructuredRolloutShadowSummary evaluate_proposal_arbitration_rollout(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& candidate_proposal,
    const ProposalArbitrationRolloutBaseCache* base_cache,
    bool* base_cache_hit);
ProposalArbitrationCandidate make_proposal_arbitration_candidate(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::string& source,
    bool is_base_window,
    const ProposalArbitrationRolloutBaseCache* base_cache = nullptr);
bool proposal_arbitration_candidate_better(
    const ProposalArbitrationCandidate& lhs,
    const ProposalArbitrationCandidate& rhs);
void emit_proposal_arbitration_trace(
    const SharedEnvironment& env,
    const std::vector<ProposalArbitrationCandidate>& candidates,
    const std::string& selected_source);

}  // namespace CombinedTrackPlanner
