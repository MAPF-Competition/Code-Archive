void log_external_planner_decision(const ExternalPlannerProposal& proposal, bool used_facade)
{
    if (!planner_benchmark_diag_enabled())
        return;

    std::cout << "[LORR_EXTERNAL_PLANNER_DECISION]"
              << " used_facade=" << (used_facade ? 1 : 0)
              << " horizon=" << proposal.horizon
              << " active_slots=" << proposal.active_slots
              << " actionful_slots=" << proposal.actionful_slots
              << " requested_fw=" << proposal.requested_forward
              << " accepted_fw=" << proposal.accepted_forward
              << " blocked_fw=" << proposal.blocked_forward
              << " blocked_fw_penalty=" << proposal.blocked_forward_penalty
              << " primary_lane="
              << (proposal.structural_lane.empty() ? "unassigned" : proposal.structural_lane)
              << " arbitration_handled_repair_fallbacks="
              << (proposal.proposal_arbitration_handled_repair_fallbacks ? 1 : 0)
              << " reason=" << (proposal.rejection_reason.empty() ? "accepted"
                                                                   : proposal.rejection_reason)
              << std::endl;
}

void record_external_planner_decision(const ExternalPlannerProposal& proposal, bool used_facade)
{
    if (used_facade)
    {
        external_planner_diagnostics_accumulator.facade_successes += 1;
        external_planner_diagnostics_accumulator.primary_pipeline_structural_commits += 1;
    }
    else
    {
        external_planner_diagnostics_accumulator.facade_fallbacks += 1;
        external_planner_diagnostics_accumulator.primary_pipeline_default_fallbacks += 1;
    }

    external_planner_diagnostics_accumulator.active_slots += proposal.active_slots;
    external_planner_diagnostics_accumulator.actionful_slots += proposal.actionful_slots;
    external_planner_diagnostics_accumulator.requested_forward += proposal.requested_forward;
    external_planner_diagnostics_accumulator.accepted_forward += proposal.accepted_forward;
    external_planner_diagnostics_accumulator.blocked_forward += proposal.blocked_forward;
    external_planner_diagnostics_accumulator.last_used_facade = used_facade ? 1 : 0;
    external_planner_diagnostics_accumulator.last_horizon = proposal.horizon;
    external_planner_diagnostics_accumulator.last_profile = proposal.policy_name;
    external_planner_diagnostics_accumulator.last_reason =
        proposal.rejection_reason.empty() ? "accepted" : proposal.rejection_reason;
    external_planner_diagnostics_accumulator.last_shadow_diagnostic_reason =
        proposal.shadow_diagnostic_reason.empty() ? "n/a" : proposal.shadow_diagnostic_reason;
    external_planner_diagnostics_accumulator.last_primary_pipeline_lane =
        proposal.structural_lane.empty() ? "unassigned" : proposal.structural_lane;
}

void reset_external_planner_episode_diagnostics()
{
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_probe = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_solved_clusters = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_improved_clusters = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_cluster_agents = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_baseline_actionful = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_baseline_accepted_forward =
        0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_step2_actionful = 0;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_step2_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_probe = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_solved_clusters = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_improved_clusters = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_cluster_agents = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_baseline_actionful = 0;
    external_planner_diagnostics_accumulator
        .last_destroy_repair_shadow_baseline_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_repair_actionful = 0;
    external_planner_diagnostics_accumulator
        .last_destroy_repair_shadow_repair_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_probe = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_solved_clusters = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_improved_clusters = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_cluster_agents = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_baseline_actionful = 0;
    external_planner_diagnostics_accumulator
        .last_blocked_forward_shadow_baseline_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_repair_actionful = 0;
    external_planner_diagnostics_accumulator
        .last_blocked_forward_shadow_repair_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_probe = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_improved_probe = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_cluster_agents = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_cluster_count = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_actionful = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_accepted_forward =
        0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_blocked_forward = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_actionful = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_blocked_forward = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_probe = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_improved_probe = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_cluster_agents = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_overlap_agents = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_step0_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_step1_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_actionful = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_blocked_forward = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_actionful = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_blocked_forward = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_episode = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_focus_agents = 0;
    external_planner_diagnostics_accumulator
        .last_windowed_subset_profile_unresolved_forward_agents = 0;
    external_planner_diagnostics_accumulator
        .last_windowed_subset_profile_contested_forward_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_terminal_wait_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_cluster_count = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_repaired_clusters = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_improved_clusters = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_repaired_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_attempt = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_commit = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_preattempt_shadow_hit = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_focus_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_unresolved_forward_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_contested_forward_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_terminal_wait_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_cluster_count = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_repaired_clusters = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_improved_clusters = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_repaired_agents = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_active_slots = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_actionful_slots = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_requested_forward = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_accepted_forward = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_blocked_forward = 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_reason.clear();
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_checked = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_admitted = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_focus_agents = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_near_goal_agents = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_contested_agents = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_cluster_count = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_profile.clear();
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_attempt = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_commit = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_frontier_size = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_subset_size = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_horizon = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_accepted_forward = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_accepted_forward = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_blocked_forward = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_blocked_forward = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_actionful_slots = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_actionful_slots = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_changed_agents = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_changed_slots = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_solved_clusters = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_cluster_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_max_cluster_size = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_near_goal_agents = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_contested_agents = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_bucket_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count = 0;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_profile.clear();
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_reason.clear();
    external_planner_diagnostics_accumulator.last_primary_pipeline_policy_enabled = 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_build_attempted = 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_build_succeeded = 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_initial_active_agents = 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_min_plan_steps = 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_lane.clear();
    external_planner_diagnostics_accumulator.last_epibt_macro_diagnostic_invocation = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_catalog_depth3_ops = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_catalog_depth4_ops = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_frontier_size = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_candidate_agents = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_agents_with_valid_ops = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_valid_ops = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_footprint_conflicts = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_endpoint_conflicts = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_score = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_agent = -1;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_depth = 0;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_forward_steps = 0;
}

ExternalPlannerProposal try_plan_external_facade(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms);
void run_epibt_macro_shadow_diagnostic(
    SharedEnvironment& env,
    int min_plan_steps);
void prewarm_planner_heuristics(
    SharedEnvironment& env,
    int time_limit,
    int min_plan_steps);

#include "combined_track_planner_external_facade.inc"

#include "combined_track_planner_facade_commit_helpers.inc"

#include "combined_track_planner_facade_fallback_controller.inc"

#include "combined_track_planner_default_pipeline_entry.inc"

void run_primary_pipeline_entry(
    MAPFPlanner& planner,
    int time_limit,
    int limit,
    int min_plan_steps,
    Plan& plan)
{
    if (planner_frontier_score_enabled())
    {
        planner_debug_marker("plan.before_score_frontier");
        CombinedTrackCuda::score_planner_frontier(*planner.env, limit, min_plan_steps);
        planner_debug_marker("plan.after_score_frontier");
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.score_frontier_skipped_no_consumer");
    }

    if (try_run_external_primary_pipeline(
            planner,
            time_limit,
            min_plan_steps,
            plan))
    {
        return;
    }

    run_primary_pipeline_default_plan(
        planner,
        limit,
        min_plan_steps,
        plan);
}
