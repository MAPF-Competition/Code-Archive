#include "combined_track_planner_external_facade_terminal_bypass.hpp"

#include "combined_track_planner_external_facade_proposal_build.hpp"
#include "combined_track_planner_external_facade_repair_orchestration.hpp"
#include "combined_track_planner_external_policy.hpp"
#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_runtime_support.hpp"

namespace CombinedTrackPlanner {

bool try_handle_external_facade_terminal_bypass(
    SharedEnvironment& env,
    int min_plan_steps,
    PrimaryPlannerFrame& frame,
    ExternalPlannerProposal& proposal)
{
    proposal = {};
    const ExternalPlannerPolicy& policy = frame.policy;
    proposal.policy_name = policy.name;
    proposal.shadow_diagnostic_reason = "n/a";
    if (should_skip_arena_external_facade(env, policy))
    {
        proposal.horizon = external_planner_horizon_for_policy(policy, min_plan_steps);
        proposal.rejection_reason = "arena_episode_cooldown";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            proposal,
            PrimaryPlannerLane::arena_cooldown);
        return true;
    }

    if (!policy.enabled)
    {
        if (policy.name != "city_strict")
        {
            proposal.horizon = external_planner_horizon_for_policy(policy, min_plan_steps);
            proposal.rejection_reason = "disabled";
            proposal.shadow_diagnostic_reason = proposal.rejection_reason;
            CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
                proposal,
                PrimaryPlannerLane::policy_disabled);
            return true;
        }

        int disabled_city_strict_max_horizon = 1;
        env_override_int(
            "LORR_CITY_STRICT_DISABLED_BASE_WINDOW_HORIZON_CAP",
            disabled_city_strict_max_horizon);
        disabled_city_strict_max_horizon =
            policy.name == "city_strict"
                ? std::max(1, std::min(2, disabled_city_strict_max_horizon))
                : -1;
        const bool build_succeeded = build_external_base_window(
            env,
            policy,
            frame.initial_active_agents,
            min_plan_steps,
            frame.build_result,
            disabled_city_strict_max_horizon);
        CombinedTrackPlanner::FacadeSupport::record_primary_pipeline_build_result(
            frame,
            build_succeeded);
        if (build_succeeded)
        {
            CombinedTrackPlanner::FacadeSupport::record_epibt_macro_diagnostic(
                env,
                frame.build_result);
        }
        CitySubsetPrimarySelection trace_selection;
        std::string selector_skip_reason;
        select_city_strict_subset_primary_agents(
            frame.build_result.subset_context,
            trace_selection,
            &selector_skip_reason,
            false);
        CombinedTrackPlanner::FacadeSupport::copy_city_strict_builder_bridge_to_proposal(
            proposal,
            frame.build_result,
            build_succeeded,
            trace_selection,
            selector_skip_reason);
        proposal.rejection_reason = "disabled";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        proposal.horizon = frame.build_result.proposal.horizon;
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            proposal,
            PrimaryPlannerLane::city_strict_disabled_bridge);
        CombinedTrackPlanner::FacadeSupport::emit_city_strict_builder_bridge_trace(
            env,
            frame.build_result,
            build_succeeded,
            trace_selection,
            selector_skip_reason);
        if (build_succeeded)
        {
            CombinedTrackPlanner::FacadeSupport::emit_short_horizon_subset_primary_trace(
                env,
                frame.build_result.subset_context,
                trace_selection,
                {});
            ExternalPlannerProposal subset_primary_proposal;
            if (try_plan_city_strict_subset_primary(
                    env, frame.build_result, min_plan_steps, subset_primary_proposal))
            {
                if (!trace_selection.selector_contested_pair_cluster_agent_ids.empty())
                {
                    ExternalPlannerProposal local_cluster_proposal;
                    if (CombinedTrackPlanner::FacadeSupport::
                            try_plan_local_cluster_terminal_controller(
                            env, proposal, min_plan_steps, local_cluster_proposal))
                    {
                        const bool choose_subset_primary =
                            CombinedTrackPlanner::FacadeSupport::
                                should_choose_city_subset_primary_over_local_cluster(
                                subset_primary_proposal,
                                local_cluster_proposal);
                        CombinedTrackPlanner::FacadeSupport::
                            emit_city_strict_subset_primary_arbitration_trace(
                            env,
                            subset_primary_proposal,
                            local_cluster_proposal,
                            choose_subset_primary ? "subset_primary" : "local_cluster");
                        if (!choose_subset_primary)
                        {
                            CombinedTrackPlanner::FacadeSupport::
                                mark_city_subset_primary_lost_to_local_cluster_arbitration();
                            CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
                                local_cluster_proposal,
                                PrimaryPlannerLane::city_strict_local_cluster_arbitration);
                            proposal = std::move(local_cluster_proposal);
                            return true;
                        }
                    }
                }
                CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
                    subset_primary_proposal,
                    PrimaryPlannerLane::city_strict_subset_primary);
                proposal = std::move(subset_primary_proposal);
                return true;
            }
            ExternalPlannerProposal windowed_primary_subset_proposal;
            if (CombinedTrackPlanner::FacadeSupport::try_plan_windowed_primary_subset_repair(
                    env,
                    policy,
                    frame.build_result.proposal,
                    min_plan_steps,
                    windowed_primary_subset_proposal))
            {
                ExternalPlannerProposal local_cluster_proposal;
                if (CombinedTrackPlanner::FacadeSupport::
                        try_plan_local_cluster_terminal_controller(
                        env, proposal, min_plan_steps, local_cluster_proposal) &&
                    !CombinedTrackPlanner::FacadeSupport::
                        should_choose_repair_candidate_over_local_cluster(
                        windowed_primary_subset_proposal,
                        local_cluster_proposal))
                {
                    proposal = std::move(local_cluster_proposal);
                    return true;
                }
                proposal = std::move(windowed_primary_subset_proposal);
                return true;
            }
            proposal.horizon = frame.build_result.proposal.horizon;
        }
        proposal.rejection_reason = "disabled";
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            proposal,
            PrimaryPlannerLane::city_strict_disabled_bridge);
        return true;
    }

    if (!build_external_base_window(
            env,
            policy,
            frame.initial_active_agents,
            min_plan_steps,
            frame.build_result))
    {
        CombinedTrackPlanner::FacadeSupport::record_primary_pipeline_build_result(
            frame,
            false);
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            frame.build_result.proposal,
            PrimaryPlannerLane::base_window_build_reject);
        proposal = frame.build_result.proposal;
        return true;
    }
    CombinedTrackPlanner::FacadeSupport::record_primary_pipeline_build_result(frame, true);
    CombinedTrackPlanner::FacadeSupport::record_epibt_macro_diagnostic(
        env,
        frame.build_result);

    proposal = evaluate_external_base_window(frame.build_result);
    if (CombinedTrackPlanner::FacadeSupport::should_commit_dense_structured_shadow_window(
            policy,
            proposal))
    {
        proposal.success = true;
        proposal.policy_name += "_shadow_commit";
        proposal.rejection_reason.clear();
        proposal.shadow_diagnostic_reason = "accepted";
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            proposal,
            PrimaryPlannerLane::dense_structured_shadow_commit);
        return true;
    }

    return false;
}

}  // namespace CombinedTrackPlanner
