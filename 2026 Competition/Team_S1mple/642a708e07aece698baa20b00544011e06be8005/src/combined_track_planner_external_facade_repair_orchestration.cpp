#include "combined_track_planner_external_facade_repair_orchestration.hpp"

#include "combined_track_cuda.h"
#include "combined_track_planner_facade_support.hpp"

namespace CombinedTrackPlanner {

bool select_city_strict_subset_primary_agents(
    const ShortHorizonSubsetContext& context,
    CitySubsetPrimarySelection& selection,
    std::string* skip_reason,
    bool record_selector_diagnostics)
{
    selection = {};
    auto set_skip_reason = [&](const std::string& reason) {
        if (skip_reason != nullptr)
            *skip_reason = reason;
    };
    if (!context.step0_ready)
    {
        set_skip_reason("step0_not_ready");
        return false;
    }

    const LocalFocusClusterSummary& summary = context.step0_local_focus_summary;
    if (!CombinedTrackPlanner::FacadeSupport::should_admit_city_strict_short_horizon_local_cluster(
            context.frontier_size, summary))
    {
        set_skip_reason("local_cluster_gate_reject");
        return false;
    }
    if (summary.max_cluster_size > 3)
    {
        set_skip_reason("cluster_shape_gate_reject");
        return false;
    }
    if (context.step0_focus_stats.focus_agents <= 0 || context.step0_focus_stats.focus_agents > 24)
    {
        set_skip_reason("focus_stats_gate_reject");
        return false;
    }

    const std::unordered_set<int> near_goal_agents(
        context.step0_near_goal_agent_ids.begin(), context.step0_near_goal_agent_ids.end());
    const std::unordered_set<int> contested_agents(
        context.step0_contested_next_hop_agent_ids.begin(),
        context.step0_contested_next_hop_agent_ids.end());
    int selector_pair_plus_one_selected_count = 0;
    int selector_contested_pair_selected_count = 0;
    for (const auto& cluster_agent_ids : context.step0_local_cluster_agent_ids)
    {
        if (cluster_agent_ids.size() < 2 || cluster_agent_ids.size() > 3)
            continue;
        std::vector<int> cluster_pair_agents;
        std::vector<int> blocker_candidates;
        for (int agent_id : cluster_agent_ids)
        {
            if (near_goal_agents.find(agent_id) != near_goal_agents.end())
                cluster_pair_agents.push_back(agent_id);
            else
                blocker_candidates.push_back(agent_id);
        }
        if (cluster_agent_ids.size() == 2)
        {
            if (cluster_pair_agents.empty())
                continue;
            for (int agent_id : cluster_agent_ids)
            {
                selection.dependency_target_agent_ids.insert(agent_id);
                selection.repair_agent_ids.insert(agent_id);
            }
            continue;
        }

        if (cluster_pair_agents.size() != 2 || blocker_candidates.size() != 1)
            continue;
        for (int agent_id : cluster_pair_agents)
        {
            selection.dependency_target_agent_ids.insert(agent_id);
            selection.repair_agent_ids.insert(agent_id);
        }
        selection.repair_agent_ids.insert(blocker_candidates.front());
        std::vector<int> selector_pair_plus_one_cluster = cluster_pair_agents;
        selector_pair_plus_one_cluster.push_back(blocker_candidates.front());
        std::sort(
            selector_pair_plus_one_cluster.begin(), selector_pair_plus_one_cluster.end());
        selection.selector_pair_plus_one_cluster_agent_ids.push_back(
            std::move(selector_pair_plus_one_cluster));
        selector_pair_plus_one_selected_count += 1;
    }

    if (selection.dependency_target_agent_ids.empty() &&
        CombinedTrackPlanner::FacadeSupport::should_admit_city_strict_contested_pair_selector(
            context))
    {
        const std::size_t candidate_count = std::min(
            context.step0_selector_candidate_cluster_agent_ids.size(),
            std::min(
                context.step0_selector_candidate_near_goal_counts.size(),
                context.step0_selector_candidate_contested_counts.size()));
        for (std::size_t i = 0; i < candidate_count; ++i)
        {
            const std::vector<int>& cluster_agent_ids =
                context.step0_selector_candidate_cluster_agent_ids[i];
            if (!CombinedTrackPlanner::FacadeSupport::is_step0_contested_only_selector_candidate(
                    context,
                    i))
                continue;

            bool all_contested = true;
            for (int agent_id : cluster_agent_ids)
            {
                if (near_goal_agents.find(agent_id) != near_goal_agents.end() ||
                    contested_agents.find(agent_id) == contested_agents.end())
                {
                    all_contested = false;
                    break;
                }
            }
            if (!all_contested)
                continue;

            for (int agent_id : cluster_agent_ids)
            {
                selection.dependency_target_agent_ids.insert(agent_id);
                selection.repair_agent_ids.insert(agent_id);
            }
            selection.selector_contested_pair_cluster_agent_ids.push_back(cluster_agent_ids);
            selector_contested_pair_selected_count += 1;
        }
    }

    if (record_selector_diagnostics)
    {
        CombinedTrackPlanner::FacadeSupport::
            record_short_horizon_subset_primary_selector_diagnostics(
            context,
            selector_pair_plus_one_selected_count,
            selector_contested_pair_selected_count);
    }

    if (selection.dependency_target_agent_ids.empty() || selection.repair_agent_ids.empty())
    {
        set_skip_reason("empty_selection");
        return false;
    }
    if (selection.dependency_target_agent_ids.size() > 24)
    {
        set_skip_reason("too_many_dependency_targets");
        return false;
    }
    if (selection.repair_agent_ids.size() > 24)
    {
        set_skip_reason("too_many_repair_agents");
        return false;
    }
    if (selection.repair_agent_ids.size() >= static_cast<std::size_t>(context.frontier_size))
    {
        set_skip_reason("full_frontier_selection");
        return false;
    }
    set_skip_reason("selected");
    return true;
}

bool try_plan_city_strict_subset_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    const ExternalPlannerPolicy& policy = build_result.policy;
    if (policy.name != "city_strict")
        return false;

    CitySubsetPrimarySelection selection;
    std::string selector_skip_reason;
    if (!select_city_strict_subset_primary_agents(
            build_result.subset_context, selection, &selector_skip_reason))
    {
        return false;
    }

    proposal = build_result.proposal;
    proposal.success = false;
    proposal.policy_name = policy.name + "_short_horizon_subset_primary";
    proposal.rejection_reason = "short_horizon_subset_primary_unavailable";
    CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
        proposal,
        PrimaryPlannerLane::city_strict_subset_primary);

    const int horizon = std::max(1, std::min({2, min_plan_steps, build_result.proposal.horizon}));
    proposal.horizon = horizon;
    proposal.actions.assign(env.num_of_agents, std::vector<Action>(horizon, Action::W));
    proposal.active_slots = 0;
    proposal.actionful_slots = 0;
    proposal.requested_forward = 0;
    proposal.accepted_forward = 0;
    proposal.blocked_forward = 0;
    proposal.blocked_forward_penalty = 0.0;
    proposal.raw_blocked_forward_penalty = 0.0;

    const LocalFocusClusterSummary& summary = build_result.subset_context.step0_local_focus_summary;
    std::vector<State> simulated_states = env.curr_states;
    int solved_clusters = 0;
    std::unordered_set<int> attempt_repair_agent_ids = selection.repair_agent_ids;
    std::vector<std::vector<int>> executor_pair_plus_one_clusters_for_trace;

    for (int step = 0; step < horizon; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            CombinedTrackPlanner::FacadeSupport::collect_active_frontier(
                env,
                simulated_states);
        if (frontier.empty())
            break;

        proposal.active_slots += static_cast<int>(frontier.size());

        std::vector<int> unique_goals;
        std::vector<int> agent_locations;
        std::vector<int> agent_goal_indices;
        std::unordered_map<int, int> goal_to_index;
        unique_goals.reserve(frontier.size());
        agent_locations.reserve(frontier.size());
        agent_goal_indices.reserve(frontier.size());
        for (PlannerFrontierCandidate& candidate : frontier)
        {
            auto [it, inserted] =
                goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
            if (inserted)
                unique_goals.push_back(candidate.goal_location);
            candidate.goal_index = it->second;
            agent_locations.push_back(candidate.agent_location);
            agent_goal_indices.push_back(candidate.goal_index);
        }

        CombinedTrackCuda::PlannerPathBatch batched_paths =
            CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);

        std::unordered_map<int, int> next_request_counts;
        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            frontier[i].lower_bound = batched_paths.exact_distances[i];
            frontier[i].next_location = batched_paths.next_locations[i];
            next_request_counts[frontier[i].next_location] += 1;
        }
        for (PlannerFrontierCandidate& candidate : frontier)
            candidate.next_conflict = next_request_counts[candidate.next_location];

        std::vector<Action> step_actions(env.num_of_agents, Action::W);
        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);
        std::unordered_set<int> applied_selected_agents;
        std::unordered_set<int> expanded_step_agent_ids;
        std::unordered_set<int> cluster_planned_agent_ids;

        const std::vector<std::vector<LocalClusterAgent>> clusters =
            CombinedTrackPlanner::FacadeSupport::build_selected_local_clusters(
                frontier,
                simulated_states,
                env,
                selection.repair_agent_ids,
                selection.dependency_target_agent_ids,
                step,
                build_result.proposal,
                &expanded_step_agent_ids);
        if (step == 0)
        {
            const std::vector<std::vector<int>> executor_pair_plus_one_clusters =
                CombinedTrackPlanner::FacadeSupport::
                    collect_short_horizon_subset_primary_executor_pair_plus_one_clusters(
                        clusters,
                        selection.dependency_target_agent_ids);
            executor_pair_plus_one_clusters_for_trace = executor_pair_plus_one_clusters;
            CombinedTrackPlanner::FacadeSupport::
                record_short_horizon_subset_primary_executor_diagnostics(
                static_cast<int>(executor_pair_plus_one_clusters.size()));
            CombinedTrackPlanner::FacadeSupport::emit_short_horizon_subset_primary_trace(
                env,
                build_result.subset_context,
                selection,
                executor_pair_plus_one_clusters);
        }
        attempt_repair_agent_ids.insert(
            expanded_step_agent_ids.begin(), expanded_step_agent_ids.end());

        for (const auto& cluster : clusters)
        {
            if (cluster.empty() || cluster.size() > 4)
                continue;

            std::set<int> cluster_reserved = reserved_locations;
            for (const LocalClusterAgent& agent : cluster)
                cluster_reserved.erase(simulated_states[agent.agent_id].location);

            std::unordered_map<int, LocalActionOption> cluster_solution;
            if (!CombinedTrackPlanner::FacadeSupport::solve_local_cluster_joint_step(
                    cluster,
                    simulated_states,
                    env,
                    false,
                    next_request_counts,
                    cluster_reserved,
                    accepted_edges,
                    cluster_solution))
            {
                continue;
            }

            solved_clusters += 1;
            for (const LocalClusterAgent& agent : cluster)
            {
                auto it = cluster_solution.find(agent.agent_id);
                if (it == cluster_solution.end())
                    continue;
                applied_selected_agents.insert(agent.agent_id);
                cluster_planned_agent_ids.insert(agent.agent_id);
                const State& prev_state = simulated_states[agent.agent_id];
                step_actions[agent.agent_id] = it->second.action;
                next_states[agent.agent_id] = it->second.next_state;
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(it->second.next_state.location);
                if (it->second.moved)
                {
                    accepted_edges.emplace(
                        prev_state.location, it->second.next_state.location);
                }
            }
        }

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (selection.repair_agent_ids.find(candidate.agent_id) ==
                selection.repair_agent_ids.end())
                continue;
            if (applied_selected_agents.find(candidate.agent_id) != applied_selected_agents.end())
                continue;

            const State& prev_state = simulated_states[candidate.agent_id];
            const Action base_action =
                CombinedTrackPlanner::FacadeSupport::base_window_action_for_step(
                    build_result.proposal,
                    candidate.agent_id,
                    step);
            const State base_next_state =
                CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                    prev_state,
                    base_action,
                    env);
            const auto reverse_edge =
                std::make_pair(base_next_state.location, prev_state.location);
            const bool moved = base_next_state.location != prev_state.location;
            const bool blocked_by_reservation =
                reserved_locations.find(base_next_state.location) != reserved_locations.end();
            const bool blocked_by_edge =
                moved && accepted_edges.find(reverse_edge) != accepted_edges.end();
            if (!moved || (!blocked_by_reservation && !blocked_by_edge))
            {
                step_actions[candidate.agent_id] = base_action;
                next_states[candidate.agent_id] = base_next_state;
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(base_next_state.location);
                if (moved)
                    accepted_edges.emplace(prev_state.location, base_next_state.location);
            }
            else
            {
                step_actions[candidate.agent_id] = Action::W;
                next_states[candidate.agent_id] =
                    CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                        prev_state,
                        Action::W,
                        env);
            }
        }

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (selection.repair_agent_ids.find(candidate.agent_id) !=
                selection.repair_agent_ids.end())
                continue;
            if (cluster_planned_agent_ids.find(candidate.agent_id) != cluster_planned_agent_ids.end())
                continue;

            const State& prev_state = simulated_states[candidate.agent_id];
            const Action base_action =
                CombinedTrackPlanner::FacadeSupport::base_window_action_for_step(
                    build_result.proposal,
                    candidate.agent_id,
                    step);
            const State base_next_state =
                CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                    prev_state,
                    base_action,
                    env);
            const auto reverse_edge =
                std::make_pair(base_next_state.location, prev_state.location);
            const bool moved = base_next_state.location != prev_state.location;
            const bool blocked_by_reservation =
                reserved_locations.find(base_next_state.location) != reserved_locations.end();
            const bool blocked_by_edge =
                moved && accepted_edges.find(reverse_edge) != accepted_edges.end();
            if (!moved || (!blocked_by_reservation && !blocked_by_edge))
            {
                step_actions[candidate.agent_id] = base_action;
                next_states[candidate.agent_id] = base_next_state;
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(base_next_state.location);
                if (moved)
                    accepted_edges.emplace(prev_state.location, base_next_state.location);
            }
            else
            {
                step_actions[candidate.agent_id] = Action::W;
                next_states[candidate.agent_id] =
                    CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                        prev_state,
                        Action::W,
                        env);
            }
        }

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            const State& prev_state = simulated_states[candidate.agent_id];
            const Action chosen_action = step_actions[candidate.agent_id];
            const State& chosen_next_state = next_states[candidate.agent_id];
            Action guided_action = Action::W;
            const bool valid_guided =
                CombinedTrackPlanner::FacadeSupport::try_resolve_action_for_next_location(
                    prev_state,
                    candidate.next_location,
                    env,
                    guided_action);
            const bool requested_forward = valid_guided && guided_action == Action::FW;
            if (requested_forward)
                proposal.requested_forward += 1;
            if (requested_forward && chosen_action == Action::FW &&
                chosen_next_state.location == candidate.next_location)
            {
                proposal.accepted_forward += 1;
            }
            else if (requested_forward)
            {
                proposal.blocked_forward += 1;
                proposal.blocked_forward_penalty += 0.3;
                proposal.raw_blocked_forward_penalty += 0.3;
            }
            if (chosen_action != Action::W)
                proposal.actionful_slots += 1;
            proposal.actions[candidate.agent_id][step] = chosen_action;
        }

        simulated_states.swap(next_states);
    }

    const bool no_worse_blocked =
        proposal.blocked_forward <= build_result.subset_context.base_blocked_forward;
    const bool improved_acceptance =
        proposal.accepted_forward > build_result.subset_context.base_accepted_forward;
    const bool improved_actionful =
        proposal.actionful_slots > build_result.subset_context.base_actionful_slots;
    const auto [changed_agents, changed_slots] =
        CombinedTrackPlanner::FacadeSupport::count_short_horizon_subset_primary_deltas(
            build_result.proposal,
            proposal,
            attempt_repair_agent_ids,
            horizon);
    const bool committed = solved_clusters > 0 && no_worse_blocked &&
                           (improved_acceptance || improved_actionful);
    std::string attempt_reason = "accepted";
    if (!committed)
    {
        if (solved_clusters <= 0)
            attempt_reason = "subset_unsolved";
        else if (!no_worse_blocked)
            attempt_reason = "subset_worse_blocked";
        else if (changed_slots <= 0)
            attempt_reason = "subset_no_change";
        else
            attempt_reason = "subset_metrics_flat";
    }

    CombinedTrackPlanner::FacadeSupport::record_short_horizon_subset_primary_attempt(
        proposal.policy_name,
        committed,
        attempt_reason,
        build_result.subset_context.frontier_size,
        static_cast<int>(attempt_repair_agent_ids.size()),
        horizon,
        build_result.subset_context.base_accepted_forward,
        proposal.accepted_forward,
        build_result.subset_context.base_blocked_forward,
        proposal.blocked_forward,
        build_result.subset_context.base_actionful_slots,
        proposal.actionful_slots,
        changed_agents,
        changed_slots,
        solved_clusters,
        summary);

    if (!committed)
    {
        proposal.rejection_reason = "short_horizon_subset_primary_" + attempt_reason;
        return false;
    }

    proposal.success = true;
    proposal.rejection_reason.clear();
    proposal.shadow_diagnostic_reason = "accepted";
    CombinedTrackPlanner::FacadeSupport::emit_short_horizon_subset_primary_trace(
        env,
        build_result.subset_context,
        selection,
        executor_pair_plus_one_clusters_for_trace,
        true,
        "accepted");
    return true;
}

ExternalPlannerProposal run_external_facade_repair_orchestration(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms,
    PrimaryPlannerFrame& frame,
    ExternalPlannerProposal evaluated_proposal)
{
    const ExternalPlannerPolicy& policy = frame.policy;
    if (CombinedTrackPlanner::FacadeSupport::is_epibt_macro_primary_policy(policy, env))
    {
        ExternalPlannerProposal base_candidate = evaluated_proposal;
        CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
            base_candidate,
            base_candidate.success ? PrimaryPlannerLane::base_window_commit
                                   : PrimaryPlannerLane::base_window_reject);

        std::vector<ProposalArbitrationCandidate> arbitration_candidates;
        arbitration_candidates.reserve(5);
        const ProposalArbitrationRolloutBaseCache arbitration_rollout_base_cache =
            CombinedTrackPlanner::FacadeSupport::
                make_proposal_arbitration_rollout_base_cache(env, base_candidate);
        auto add_candidate = [&](const std::string& source,
                                 const ExternalPlannerProposal& candidate,
                                 bool is_base_window = false) {
            arbitration_candidates.push_back(
                CombinedTrackPlanner::FacadeSupport::make_proposal_arbitration_candidate(
                    env,
                    base_candidate,
                    candidate,
                    source,
                    is_base_window,
                    &arbitration_rollout_base_cache));
        };
        auto add_budget_skipped_candidate = [&](const std::string& source,
                                                int remaining_ms,
                                                int required_ms,
                                                const std::string& reason) {
            arbitration_candidates.push_back(
                CombinedTrackPlanner::FacadeSupport::make_budget_skipped_arbitration_candidate(
                    base_candidate, source, remaining_ms, required_ms, reason));
        };
        auto budget_allows_low_priority = [&](const std::string& source,
                                              int required_ms) {
            int remaining_ms = 0;
            if (CombinedTrackPlanner::FacadeSupport::
                    should_skip_low_priority_arbitration_proposal_for_budget(
                    env,
                    planner_time_limit_ms,
                    required_ms,
                    remaining_ms))
            {
                add_budget_skipped_candidate(
                    source,
                    remaining_ms,
                    required_ms,
                    "arbitration_time_budget_skip");
                return false;
            }
            return true;
        };
        add_candidate("base_window", base_candidate, true);

        ExternalPlannerProposal epibt_macro_proposal;
        if (CombinedTrackPlanner::FacadeSupport::try_plan_epibt_macro_primary(
                env,
                frame.build_result,
                evaluated_proposal,
                min_plan_steps,
                epibt_macro_proposal))
        {
            add_candidate("epibt_macro", epibt_macro_proposal);
        }

        ExternalPlannerProposal windowed_primary_subset_proposal;
        if (budget_allows_low_priority(
                "windowed_primary_subset_repair",
                CombinedTrackPlanner::FacadeSupport::
                    proposal_arbitration_windowed_primary_min_remaining_ms()) &&
            CombinedTrackPlanner::FacadeSupport::try_plan_windowed_primary_subset_repair(
                    env,
                    policy,
                    evaluated_proposal,
                    min_plan_steps,
                    windowed_primary_subset_proposal))
        {
            add_candidate(
                windowed_primary_subset_proposal.structural_lane.empty()
                    ? std::string("windowed_primary_subset")
                    : windowed_primary_subset_proposal.structural_lane,
                windowed_primary_subset_proposal);
        }

        ExternalPlannerProposal windowed_subset_proposal;
        if (budget_allows_low_priority(
                "windowed_subset",
                CombinedTrackPlanner::FacadeSupport::
                    proposal_arbitration_windowed_subset_min_remaining_ms()) &&
            CombinedTrackPlanner::FacadeSupport::try_plan_windowed_subset_repair(
                    env, evaluated_proposal, min_plan_steps, windowed_subset_proposal))
        {
            add_candidate("windowed_subset", windowed_subset_proposal);
        }

        ExternalPlannerProposal local_cluster_proposal;
        if (budget_allows_low_priority(
                "local_cluster",
                CombinedTrackPlanner::FacadeSupport::
                    proposal_arbitration_local_cluster_min_remaining_ms()) &&
            CombinedTrackPlanner::FacadeSupport::try_plan_local_cluster_terminal_controller(
                    env, evaluated_proposal, min_plan_steps, local_cluster_proposal))
        {
            add_candidate("local_cluster", local_cluster_proposal);
        }

        int best_index = 0;
        for (int i = 1; i < static_cast<int>(arbitration_candidates.size()); ++i)
        {
            if (CombinedTrackPlanner::FacadeSupport::proposal_arbitration_candidate_better(
                    arbitration_candidates[i],
                    arbitration_candidates[best_index]))
            {
                best_index = i;
            }
        }
        const ProposalArbitrationCandidate& selected_candidate =
            arbitration_candidates[best_index];
        CombinedTrackPlanner::FacadeSupport::emit_proposal_arbitration_trace(
            env, arbitration_candidates, selected_candidate.source);
        if (selected_candidate.proposal.success)
            return selected_candidate.proposal;
        evaluated_proposal.proposal_arbitration_handled_repair_fallbacks = true;
    }

    CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
        evaluated_proposal,
        evaluated_proposal.success ? PrimaryPlannerLane::base_window_commit
                                   : PrimaryPlannerLane::base_window_reject);
    return evaluated_proposal;
}

}  // namespace CombinedTrackPlanner
