#pragma once

#include "combined_track_planner_internal.hpp"
#include "combined_track_planner_scoped_env.hpp"

EpibtMacroBaseAdmissionSummary evaluate_epibt_macro_base_admission(
    const ExternalPlannerProposal& evaluated_base_proposal);
EpibtMacroPreRolloutAdmissionSummary evaluate_epibt_macro_pre_rollout_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
EpibtMacroSecondaryAdmissionSummary evaluate_epibt_macro_secondary_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const OpenStructuredRolloutShadowSummary& rollout_summary);
bool try_plan_windowed_primary_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    bool* attempted = nullptr);
