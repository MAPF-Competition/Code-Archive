bool try_commit_external_facade_legacy_repair_fallbacks(
    MAPFPlanner& planner,
    ExternalPlannerProposal& proposal,
    int min_plan_steps,
    Plan& plan)
{
    if (proposal.proposal_arbitration_handled_repair_fallbacks)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.external_facade_arbitration_skip_legacy_repair_fallbacks");
        return false;
    }

    ExternalPlannerProposal windowed_primary_subset_proposal;
    bool windowed_primary_subset_attempted = false;
    const ExternalPlannerPolicy active_policy =
        choose_external_planner_policy(
            *planner.env, count_initial_active_agents(*planner.env));
    if (try_plan_windowed_primary_subset_repair(
            *planner.env,
            active_policy,
            proposal,
            min_plan_steps,
            windowed_primary_subset_proposal,
            &windowed_primary_subset_attempted))
    {
        ExternalPlannerProposal local_cluster_proposal;
        if (try_plan_local_cluster_terminal_controller(
                *planner.env, proposal, min_plan_steps, local_cluster_proposal) &&
            !should_choose_repair_candidate_over_local_cluster(
                windowed_primary_subset_proposal,
                local_cluster_proposal))
        {
            LORR_PROFILE_COUNT(
                "combined.planner.external_facade_windowed_primary_subset_lost_to_local_cluster");
            commit_primary_pipeline_proposal(
                *planner.env,
                std::move(local_cluster_proposal),
                true,
                plan);
            return true;
        }

        LORR_PROFILE_COUNT(
            "combined.planner.external_facade_windowed_primary_subset_success");
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(windowed_primary_subset_proposal),
            true,
            plan);
        return true;
    }
    if (windowed_primary_subset_attempted)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.external_facade_windowed_primary_subset_fallback");
    }

    ExternalPlannerProposal windowed_subset_proposal;
    if (try_plan_windowed_subset_repair(
            *planner.env, proposal, min_plan_steps, windowed_subset_proposal))
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_windowed_subset_success");
        record_destroy_repair_shadow_probe(*planner.env, windowed_subset_proposal);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(windowed_subset_proposal),
            true,
            plan);
        return true;
    }

    LORR_PROFILE_COUNT(
        "combined.planner.external_facade_windowed_subset_fallback");
    ExternalPlannerProposal local_cluster_proposal;
    if (try_plan_local_cluster_terminal_controller(
            *planner.env, proposal, min_plan_steps, local_cluster_proposal))
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_local_cluster_success");
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(local_cluster_proposal),
            true,
            plan);
        return true;
    }

    LORR_PROFILE_COUNT("combined.planner.external_facade_local_cluster_fallback");
    return false;
}

bool try_run_external_primary_pipeline(
    MAPFPlanner& planner,
    int time_limit,
    int min_plan_steps,
    Plan& plan)
{
    if (!external_planner_enabled())
    {
        run_epibt_macro_shadow_diagnostic(*planner.env, min_plan_steps);
        return false;
    }

    planner_debug_marker("plan.before_external_facade");
    ExternalPlannerProposal proposal =
        try_plan_external_facade(*planner.env, min_plan_steps, time_limit);
    planner_debug_marker("plan.after_external_facade");
    update_arena_external_facade_cooldown(*planner.env, proposal);
    if (proposal.success)
    {
        record_external_facade_success_metrics(proposal);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(proposal),
            true,
            plan);
        return true;
    }
    if (should_commit_goal_close_bypass(proposal))
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_goal_close_bypass");
        proposal.success = true;
        proposal.rejection_reason = "goal_close_bypass";
        set_primary_planner_lane(proposal, PrimaryPlannerLane::goal_close_bypass);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(proposal),
            true,
            plan);
        return true;
    }

    const GoalCloseTerminalDecision goal_close_decision =
        choose_goal_close_terminal_decision(proposal);
    if (goal_close_decision == GoalCloseTerminalDecision::commit)
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_goal_close_selector_commit");
        proposal.success = true;
        proposal.policy_name += "_terminal_selector";
        proposal.rejection_reason = "goal_close_selector_commit";
        set_primary_planner_lane(proposal, PrimaryPlannerLane::goal_close_terminal_selector);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(proposal),
            true,
            plan);
        return true;
    }
    if (goal_close_decision == GoalCloseTerminalDecision::fallback)
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_goal_close_selector_fallback");
        proposal.rejection_reason = "goal_close_selector_fallback";
    }

    if (should_probe_blocked_forward_shadow(*planner.env, proposal))
        record_blocked_forward_shadow_probe(*planner.env, proposal);
    if (should_commit_open_blocked_bypass(proposal, *planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_open_blocked_bypass");
        proposal.success = true;
        proposal.rejection_reason = "open_blocked_bypass";
        set_primary_planner_lane(proposal, PrimaryPlannerLane::open_blocked_bypass);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(proposal),
            true,
            plan);
        return true;
    }
    if (should_commit_sparse_step0_bypass(proposal, *planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.external_facade_sparse_step0_bypass");
        proposal.success = true;
        proposal.rejection_reason = "sparse_step0_bypass";
        set_primary_planner_lane(proposal, PrimaryPlannerLane::sparse_step0_bypass);
        commit_primary_pipeline_proposal(
            *planner.env,
            std::move(proposal),
            true,
            plan);
        return true;
    }
    if (try_commit_external_facade_legacy_repair_fallbacks(
            planner,
            proposal,
            min_plan_steps,
            plan))
    {
        return true;
    }

    LORR_PROFILE_COUNT("combined.planner.external_facade_fallback");
    set_primary_planner_lane(proposal, PrimaryPlannerLane::default_planner_fallback);
    record_external_planner_decision(proposal, false);
    log_external_planner_decision(proposal, false);
    return false;
}
