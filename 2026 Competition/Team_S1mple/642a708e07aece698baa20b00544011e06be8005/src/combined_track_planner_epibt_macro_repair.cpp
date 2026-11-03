#include "combined_track_planner_epibt_macro_repair.hpp"

EpibtMacroBaseAdmissionSummary evaluate_epibt_macro_base_admission(
    const ExternalPlannerProposal& evaluated_base_proposal)
{
    EpibtMacroBaseAdmissionSummary summary;
    if (!epibt_macro_base_admission_enabled())
    {
        summary.checked = true;
        summary.admitted = true;
        summary.reason = "accepted_base_gate_disabled";
        return summary;
    }

    summary.checked = true;
    summary.base_actionful_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.actionful_slots,
        evaluated_base_proposal.active_slots);
    summary.base_blocked_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.blocked_forward,
        evaluated_base_proposal.requested_forward);
    summary.fallback_imminent =
        !evaluated_base_proposal.success ||
        !evaluated_base_proposal.rejection_reason.empty();
    summary.high_blocked_count =
        evaluated_base_proposal.blocked_forward >=
        epibt_macro_base_admission_blocked_forward_min();
    summary.low_actionful_ratio =
        summary.base_actionful_ratio_milli <=
        epibt_macro_base_admission_low_actionful_ratio_milli();
    summary.high_blocked_ratio =
        summary.base_blocked_ratio_milli >=
        epibt_macro_base_admission_high_blocked_ratio_milli();

    if (summary.high_blocked_count)
    {
        summary.admitted = true;
        summary.reason = "accepted_base_high_blocked_count";
    }
    else if (summary.low_actionful_ratio)
    {
        summary.admitted = true;
        summary.reason = "accepted_base_low_actionful_ratio";
    }
    else if (summary.high_blocked_ratio)
    {
        summary.admitted = true;
        summary.reason = "accepted_base_high_blocked_ratio";
    }
    else
    {
        summary.admitted = false;
        summary.reason = "epibt_macro_base_gate_reject";
    }

    return summary;
}

EpibtMacroPreRolloutAdmissionSummary evaluate_epibt_macro_pre_rollout_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal)
{
    EpibtMacroPreRolloutAdmissionSummary summary;
    if (!epibt_macro_pre_rollout_admission_enabled())
    {
        summary.checked = true;
        summary.admitted = true;
        summary.reason = "accepted_pre_rollout_disabled";
        return summary;
    }

    summary.checked = true;
    summary.base_actionful_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.actionful_slots,
        evaluated_base_proposal.active_slots);
    summary.base_blocked_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.blocked_forward,
        evaluated_base_proposal.requested_forward);
    summary.immediate_accepted_gain =
        macro_proposal.accepted_forward - base_proposal.accepted_forward;
    summary.immediate_blocked_reduction =
        base_proposal.blocked_forward - macro_proposal.blocked_forward;

    const int actionful_threshold = std::max(
        epibt_macro_secondary_low_actionful_ratio_milli(),
        static_cast<int>(std::llround((policy.min_actionful_ratio + 0.04) * 1000.0)));
    const int blocked_threshold = std::max(
        epibt_macro_secondary_high_blocked_ratio_milli(),
        static_cast<int>(std::llround(
            std::max(0.0, policy.max_blocked_forward_ratio - 0.05) * 1000.0)));
    const int severe_blocked_ratio_threshold = std::max(
        epibt_macro_secondary_severe_blocked_ratio_milli(),
        static_cast<int>(std::llround(
            std::max(0.0, policy.max_blocked_forward_ratio - 0.03) * 1000.0)));

    summary.fallback_imminent =
        !evaluated_base_proposal.success ||
        !evaluated_base_proposal.rejection_reason.empty();
    summary.low_actionful_high_blocked =
        summary.base_actionful_ratio_milli <= actionful_threshold &&
        summary.base_blocked_ratio_milli >= blocked_threshold;
    summary.severe_blocked =
        evaluated_base_proposal.blocked_forward >=
            epibt_macro_secondary_severe_blocked_forward_min() &&
        summary.base_blocked_ratio_milli >= severe_blocked_ratio_threshold;
    summary.immediate_strong_gain =
        summary.immediate_accepted_gain >=
            epibt_macro_pre_rollout_min_immediate_accepted_gain() &&
        summary.immediate_blocked_reduction >=
            epibt_macro_pre_rollout_min_immediate_blocked_reduction();
    summary.low_quality_immediate_supported =
        summary.immediate_accepted_gain >=
            epibt_macro_pre_rollout_low_quality_min_immediate_accepted_gain() ||
        summary.immediate_blocked_reduction >=
            epibt_macro_pre_rollout_low_quality_min_immediate_blocked_reduction();

    if (summary.fallback_imminent && summary.low_actionful_high_blocked &&
        summary.low_quality_immediate_supported)
    {
        summary.admitted = true;
        summary.reason = "accepted_pre_rollout_fallback_low_actionful_high_blocked";
    }
    else if (summary.fallback_imminent && summary.severe_blocked)
    {
        summary.admitted = true;
        summary.reason = "accepted_pre_rollout_fallback_severe_blocked";
    }
    else if (summary.immediate_strong_gain)
    {
        summary.admitted = true;
        summary.reason = "accepted_pre_rollout_immediate_gain";
    }
    else
    {
        summary.admitted = false;
        summary.reason = "epibt_macro_pre_rollout_gate_reject";
    }

    return summary;
}

EpibtMacroSecondaryAdmissionSummary evaluate_epibt_macro_secondary_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const OpenStructuredRolloutShadowSummary& rollout_summary)
{
    EpibtMacroSecondaryAdmissionSummary summary;
    if (!epibt_macro_secondary_admission_enabled())
    {
        summary.checked = true;
        summary.admitted = true;
        summary.reason = "accepted_secondary_disabled";
        return summary;
    }

    summary.checked = true;
    summary.base_actionful_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.actionful_slots,
        evaluated_base_proposal.active_slots);
    summary.base_blocked_ratio_milli = ratio_milli_or_zero(
        evaluated_base_proposal.blocked_forward,
        evaluated_base_proposal.requested_forward);

    const int actionful_threshold = std::max(
        epibt_macro_secondary_low_actionful_ratio_milli(),
        static_cast<int>(std::llround((policy.min_actionful_ratio + 0.04) * 1000.0)));
    const int blocked_threshold = std::max(
        epibt_macro_secondary_high_blocked_ratio_milli(),
        static_cast<int>(std::llround(
            std::max(0.0, policy.max_blocked_forward_ratio - 0.05) * 1000.0)));
    const int severe_blocked_ratio_threshold = std::max(
        epibt_macro_secondary_severe_blocked_ratio_milli(),
        static_cast<int>(std::llround(
            std::max(0.0, policy.max_blocked_forward_ratio - 0.03) * 1000.0)));

    summary.fallback_imminent =
        !evaluated_base_proposal.success ||
        !evaluated_base_proposal.rejection_reason.empty();
    summary.low_actionful_high_blocked =
        summary.base_actionful_ratio_milli <= actionful_threshold &&
        summary.base_blocked_ratio_milli >= blocked_threshold;
    summary.severe_blocked =
        evaluated_base_proposal.blocked_forward >=
            epibt_macro_secondary_severe_blocked_forward_min() &&
        summary.base_blocked_ratio_milli >= severe_blocked_ratio_threshold;
    summary.high_rollout_gain =
        rollout_summary.checked &&
        rollout_summary.gate_reason == "accepted" &&
        rollout_summary.combined_accepted_gain >=
            epibt_macro_secondary_min_combined_accepted_gain() &&
        rollout_summary.combined_blocked_reduction >=
            epibt_macro_secondary_min_combined_blocked_reduction();
    summary.low_quality_combined_supported =
        rollout_summary.checked &&
        rollout_summary.gate_reason == "accepted" &&
        rollout_summary.combined_accepted_gain >=
            epibt_macro_secondary_low_quality_min_combined_accepted_gain() &&
        rollout_summary.combined_blocked_reduction >=
            epibt_macro_secondary_low_quality_min_combined_blocked_reduction();

    if (summary.fallback_imminent && summary.high_rollout_gain)
    {
        summary.admitted = true;
        summary.reason = "accepted_fallback_high_rollout_gain";
    }
    else if (summary.high_rollout_gain)
    {
        summary.admitted = true;
        summary.reason = "accepted_high_rollout_gain";
    }
    else if (
        summary.fallback_imminent &&
        summary.low_actionful_high_blocked &&
        summary.low_quality_combined_supported)
    {
        summary.admitted = true;
        summary.reason = "accepted_fallback_low_actionful_high_blocked";
    }
    else if (
        summary.fallback_imminent &&
        summary.severe_blocked &&
        summary.low_quality_combined_supported)
    {
        summary.admitted = true;
        summary.reason = "accepted_fallback_severe_blocked";
    }
    else
    {
        summary.admitted = false;
        summary.reason = "epibt_macro_secondary_gate_reject";
    }

    return summary;
}

void emit_open_structured_repair_trace(
    const SharedEnvironment& env,
    const OpenStructuredRepairShapeSummary& shape_summary,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal,
    bool candidate_success,
    bool committed,
    const std::string& gate_reason,
    const OpenStructuredRolloutShadowSummary& rollout_summary,
    const ExternalPlannerProposal* competing_proposal)
{
    const std::string repair_reason =
        repair_proposal.rejection_reason.empty()
            ? std::string("accepted")
            : repair_proposal.rejection_reason;
    std::cout << "[LORR_OPEN_STRUCTURED_REPAIR_TRACE]"
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " eligible=" << (shape_summary.eligible ? 1 : 0)
              << " reason_bucket=" << shape_summary.reason_bucket
              << " shape=" << shape_summary.shape
              << " base_profile=" << base_proposal.policy_name
              << " base_reason=" << base_proposal.rejection_reason
              << " base_shadow_reason=" << base_proposal.shadow_diagnostic_reason
              << " candidate_success=" << (candidate_success ? 1 : 0)
              << " committed=" << (committed ? 1 : 0)
              << " gate_reason=" << gate_reason
              << " rollout_checked=" << (rollout_summary.checked ? 1 : 0)
              << " rollout_apply_steps=" << rollout_summary.apply_steps
              << " rollout_steps=" << rollout_summary.rollout_steps
              << " rollout_gate_reason=" << rollout_summary.gate_reason
              << " repair_reason=" << repair_reason
              << " focus_agents=" << shape_summary.step0_focus_stats.focus_agents
              << " unresolved_forward_agents="
              << shape_summary.step0_focus_stats.unresolved_forward_agents
              << " contested_forward_agents="
              << shape_summary.step0_focus_stats.contested_forward_agents
              << " terminal_wait_agents="
              << shape_summary.step0_focus_stats.terminal_wait_agents
              << " cluster_count=" << shape_summary.step0_cluster_count
              << " max_cluster_size=" << shape_summary.step0_max_cluster_size
              << " singleton_cluster_count="
              << shape_summary.step0_singleton_cluster_count
              << " large_cluster_count=" << shape_summary.step0_large_cluster_count
              << " base_actionful_slots=" << base_proposal.actionful_slots
              << " repair_actionful_slots=" << repair_proposal.actionful_slots
              << " base_accepted_fw=" << base_proposal.accepted_forward
              << " repair_accepted_fw=" << repair_proposal.accepted_forward
              << " base_blocked_fw=" << base_proposal.blocked_forward
              << " repair_blocked_fw=" << repair_proposal.blocked_forward
              << " competitor_profile="
              << (competing_proposal != nullptr ? competing_proposal->policy_name : "none")
              << " competitor_actionful_slots="
              << (competing_proposal != nullptr ? competing_proposal->actionful_slots : 0)
              << " competitor_accepted_fw="
              << (competing_proposal != nullptr ? competing_proposal->accepted_forward : 0)
              << " competitor_blocked_fw="
              << (competing_proposal != nullptr ? competing_proposal->blocked_forward : 0)
              << " base_rollout_actionful_slots="
              << rollout_summary.base.actionful_slots
              << " repair_rollout_actionful_slots="
              << rollout_summary.repair.actionful_slots
              << " base_rollout_accepted_fw="
              << rollout_summary.base.accepted_forward
              << " repair_rollout_accepted_fw="
              << rollout_summary.repair.accepted_forward
              << " base_rollout_blocked_fw="
              << rollout_summary.base.blocked_forward
              << " repair_rollout_blocked_fw="
              << rollout_summary.repair.blocked_forward
              << " base_rollout_active_slots="
              << rollout_summary.base.active_slots
              << " repair_rollout_active_slots="
              << rollout_summary.repair.active_slots
              << " base_rollout_requested_fw="
              << rollout_summary.base.requested_forward
              << " repair_rollout_requested_fw="
              << rollout_summary.repair.requested_forward
              << " immediate_accepted_gain="
              << rollout_summary.immediate_accepted_gain
              << " immediate_actionful_gain="
              << rollout_summary.immediate_actionful_gain
              << " immediate_blocked_reduction="
              << rollout_summary.immediate_blocked_reduction
              << " rollout_accepted_gain="
              << rollout_summary.rollout_accepted_gain
              << " rollout_actionful_gain="
              << rollout_summary.rollout_actionful_gain
              << " rollout_blocked_reduction="
              << rollout_summary.rollout_blocked_reduction
              << " combined_accepted_gain="
              << rollout_summary.combined_accepted_gain
              << " combined_actionful_gain="
              << rollout_summary.combined_actionful_gain
              << " combined_blocked_reduction="
              << rollout_summary.combined_blocked_reduction
              << std::endl;
}

bool room_windowed_primary_subset_rollout_admission_enabled(
    const SharedEnvironment& env)
{
    return room_windowed_primary_subset_repair_enabled(env) &&
           env_scoped_flag_enabled(
               env,
               "ROOM_WINDOWED_PRIMARY_SUBSET_ROLLOUT_ADMISSION_ENABLE",
               env_flag_enabled(
                   "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ROLLOUT_ADMISSION_ENABLE",
                   false));
}

bool room_windowed_primary_subset_strict_gain_enabled(
    const SharedEnvironment& env)
{
    return room_windowed_primary_subset_repair_enabled(env) &&
           env_scoped_flag_enabled(
               env,
               "ROOM_WINDOWED_PRIMARY_SUBSET_STRICT_GAIN_ENABLE",
               env_flag_enabled(
                   "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_STRICT_GAIN_ENABLE",
                   false));
}

bool try_plan_windowed_primary_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    bool* attempted)
{
    if (attempted != nullptr)
        *attempted = false;
    const bool structured_open =
        CombinedTrackPlanner::FacadeSupport::should_use_open_structured_shadow_repair(
            policy,
            env,
            base_proposal);
    const bool primary_subset_allowed =
        should_try_windowed_primary_subset_repair(policy, env, base_proposal);
    if (!structured_open && !primary_subset_allowed)
        return false;
    if (attempted != nullptr)
        *attempted = true;

    auto finalize_windowed_primary_subset = [&](ExternalPlannerProposal& candidate) {
        const bool no_worse_blocked = candidate.blocked_forward <= base_proposal.blocked_forward;
        const bool improved =
            candidate.accepted_forward > base_proposal.accepted_forward ||
            candidate.actionful_slots > base_proposal.actionful_slots ||
            candidate.blocked_forward < base_proposal.blocked_forward;
        if (!no_worse_blocked || !improved)
        {
            candidate.success = false;
            candidate.rejection_reason =
                no_worse_blocked ? "windowed_primary_subset_no_gain"
                                 : "windowed_primary_subset_worse_blocked";
            return false;
        }

        if (room_windowed_primary_subset_strict_gain_enabled(env) &&
            candidate.accepted_forward <= base_proposal.accepted_forward &&
            candidate.blocked_forward >= base_proposal.blocked_forward)
        {
            candidate.success = false;
            candidate.rejection_reason =
                "room_windowed_primary_subset_actionful_only_gain";
            candidate.shadow_diagnostic_reason = candidate.rejection_reason;
            LORR_PROFILE_COUNT(
                "combined.planner.room_windowed_primary_subset_actionful_only_rejected");
            return false;
        }

        if (room_windowed_primary_subset_rollout_admission_enabled(env))
        {
            const OpenStructuredRolloutShadowSummary rollout_summary =
                CombinedTrackPlanner::FacadeSupport::evaluate_open_structured_rollout_admission(
                    env,
                    base_proposal,
                    candidate);
            if (rollout_summary.checked &&
                rollout_summary.gate_reason != "accepted")
            {
                candidate.success = false;
                candidate.rejection_reason =
                    "room_windowed_primary_subset_" + rollout_summary.gate_reason;
                candidate.shadow_diagnostic_reason = candidate.rejection_reason;
                LORR_PROFILE_COUNT(
                    "combined.planner.room_windowed_primary_subset_rollout_rejected");
                return false;
            }
            if (rollout_summary.checked)
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.room_windowed_primary_subset_rollout_accepted");
            }
        }

        candidate.success = true;
        candidate.rejection_reason.clear();
        candidate.shadow_diagnostic_reason = "accepted";
        return true;
    };

    if (!structured_open)
    {
        const bool candidate_success = try_plan_windowed_subset_repair_impl(
            env,
            policy,
            base_proposal,
            min_plan_steps,
            proposal,
            "_windowed_primary_subset",
            PrimaryPlannerLane::windowed_primary_subset_repair,
            false,
            nullptr);
        if (!candidate_success)
            return false;
        return finalize_windowed_primary_subset(proposal);
    }

    ExternalPlannerProposal primary_subset_proposal;
    bool primary_subset_ready = false;
    if (primary_subset_allowed)
    {
        const bool primary_candidate_success = try_plan_windowed_subset_repair_impl(
            env,
            policy,
            base_proposal,
            min_plan_steps,
            primary_subset_proposal,
            "_windowed_primary_subset",
            PrimaryPlannerLane::windowed_primary_subset_repair,
            false,
            nullptr);
        if (primary_candidate_success)
            primary_subset_ready = finalize_windowed_primary_subset(primary_subset_proposal);
    }

    const OpenStructuredRepairShapeSummary shape_summary =
        CombinedTrackPlanner::FacadeSupport::analyze_open_structured_repair_shape(
            env,
            policy,
            base_proposal);
    const ExternalPlannerProposal& structured_reference =
        primary_subset_ready ? primary_subset_proposal : base_proposal;
    const ExternalPlannerProposal* structured_action_reference =
        primary_subset_ready ? &primary_subset_proposal : nullptr;
    ExternalPlannerProposal structured_proposal;
    const bool structured_candidate_success = try_plan_windowed_subset_repair_impl(
        env,
        policy,
        base_proposal,
        min_plan_steps,
        structured_proposal,
        "_structured_shadow_repair",
        PrimaryPlannerLane::open_structured_shadow_repair,
        false,
        structured_action_reference);

    OpenStructuredRolloutShadowSummary rollout_summary;
    std::string structured_gate_reason;
    bool structured_ready = false;
    if (!structured_candidate_success)
    {
        structured_gate_reason =
            structured_proposal.rejection_reason.empty()
                ? std::string("open_structured_repair_unavailable")
                : structured_proposal.rejection_reason;
    }
    else
    {
        const bool no_worse_accepted =
            structured_proposal.accepted_forward >= structured_reference.accepted_forward;
        const int structured_accepted_gain =
            structured_proposal.accepted_forward - structured_reference.accepted_forward;
        const bool no_worse_actionful =
            actionful_preserved_or_supported_by_accepted_yield(
                structured_reference.actionful_slots,
                structured_proposal.actionful_slots,
                structured_accepted_gain);
        const bool no_worse_blocked =
            structured_proposal.blocked_forward <= structured_reference.blocked_forward;
        const bool improved =
            structured_proposal.accepted_forward > structured_reference.accepted_forward ||
            structured_proposal.actionful_slots > structured_reference.actionful_slots ||
            structured_proposal.blocked_forward < structured_reference.blocked_forward;
        if (!no_worse_accepted || !no_worse_actionful || !no_worse_blocked || !improved)
        {
            structured_proposal.success = false;
            if (!no_worse_accepted)
                structured_proposal.rejection_reason = "open_structured_repair_worse_accepted";
            else if (!no_worse_actionful)
                structured_proposal.rejection_reason = "open_structured_repair_worse_actionful";
            else if (!no_worse_blocked)
                structured_proposal.rejection_reason = "open_structured_repair_worse_blocked";
            else
                structured_proposal.rejection_reason = "open_structured_repair_no_gain";
            structured_gate_reason = structured_proposal.rejection_reason;
        }
        else
        {
            rollout_summary =
                CombinedTrackPlanner::FacadeSupport::evaluate_open_structured_rollout_admission(
                    env,
                    structured_reference,
                    structured_proposal);
            if (rollout_summary.checked && rollout_summary.gate_reason != "accepted")
            {
                structured_proposal.success = false;
                structured_proposal.rejection_reason = rollout_summary.gate_reason;
                structured_gate_reason = structured_proposal.rejection_reason;
            }
            else
            {
                structured_ready = true;
                structured_gate_reason = "accepted";
                structured_proposal.success = true;
                structured_proposal.rejection_reason.clear();
                structured_proposal.shadow_diagnostic_reason = "accepted";
            }
        }
    }

    OpenStructuredRolloutShadowSummary primary_arbitration_rollout_summary;
    bool primary_arbitration_rollout_allowed = true;
    if (structured_ready && primary_subset_ready)
    {
        primary_arbitration_rollout_summary =
            CombinedTrackPlanner::FacadeSupport::evaluate_open_structured_rollout_admission(
                env,
                primary_subset_proposal,
                structured_proposal);
        if (primary_arbitration_rollout_summary.checked)
        {
            primary_arbitration_rollout_allowed =
                primary_arbitration_rollout_summary.gate_reason == "accepted" &&
                primary_arbitration_rollout_summary.combined_accepted_gain > 0;
        }
    }
    const bool structured_beats_primary_subset =
        !primary_subset_ready ||
        (should_choose_open_structured_over_windowed_primary_subset(
             structured_proposal, primary_subset_proposal) &&
         primary_arbitration_rollout_allowed);
    const bool choose_structured = structured_ready && structured_beats_primary_subset;
    const ExternalPlannerProposal* competing_proposal =
        primary_subset_ready ? &primary_subset_proposal : nullptr;
    const bool trace_uses_primary_arbitration_rollout =
        structured_ready && primary_subset_ready;
    const OpenStructuredRolloutShadowSummary& trace_rollout_summary =
        trace_uses_primary_arbitration_rollout ? primary_arbitration_rollout_summary
                                               : rollout_summary;
    if (choose_structured)
    {
        emit_open_structured_repair_trace(
            env,
            shape_summary,
            base_proposal,
            structured_proposal,
            true,
            true,
            "accepted",
            trace_rollout_summary,
            competing_proposal);
        proposal = std::move(structured_proposal);
        return true;
    }

    if (structured_ready && primary_subset_ready)
    {
        structured_gate_reason = primary_arbitration_rollout_allowed
                                     ? "open_structured_lost_to_windowed_primary_subset"
                                     : "open_structured_lost_to_primary_rollout";
        structured_proposal.success = false;
        structured_proposal.rejection_reason = structured_gate_reason;
    }
    emit_open_structured_repair_trace(
        env,
        shape_summary,
        base_proposal,
        structured_proposal,
        structured_candidate_success,
        false,
        structured_gate_reason,
        trace_rollout_summary,
        competing_proposal);

    if (primary_subset_ready)
    {
        proposal = std::move(primary_subset_proposal);
        return true;
    }

    proposal = structured_candidate_success ? std::move(structured_proposal)
                                            : std::move(primary_subset_proposal);
    return false;
}
