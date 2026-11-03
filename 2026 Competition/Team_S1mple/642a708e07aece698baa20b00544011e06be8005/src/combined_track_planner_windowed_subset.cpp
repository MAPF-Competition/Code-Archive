#include "combined_track_planner_windowed_subset.hpp"

bool is_windowed_subset_repair_reason(const std::string& reason)
{
    static const std::unordered_set<std::string> repairable_reasons = {
        "blocked_forward_ratio",
        "raw_blocked_forward_ratio",
        "low_actionful_ratio",
        "frontier_collapse_low_actionful",
        "goal_close_selector_fallback",
        "sparse_step0_early_fallback",
        "sparse_low_actionful_ratio",
        "sparse_low_acceptance_ratio",
    };
    return repairable_reasons.find(reason) != repairable_reasons.end();
}

int room_windowed_primary_subset_cluster_max_size(const SharedEnvironment& env)
{
    int value = 4;
    if (room_windowed_primary_subset_repair_enabled(env))
    {
        env_scoped_override_int(
            env,
            "ROOM_WINDOWED_PRIMARY_SUBSET_CLUSTER_MAX_SIZE",
            value);
        env_override_int("LORR_ROOM_WINDOWED_PRIMARY_SUBSET_CLUSTER_MAX_SIZE", value);
    }
    return std::max(1, std::min(value, 6));
}

int room_windowed_primary_subset_option_limit(const SharedEnvironment& env)
{
    int value = 5;
    if (room_windowed_primary_subset_repair_enabled(env))
    {
        env_scoped_override_int(
            env,
            "ROOM_WINDOWED_PRIMARY_SUBSET_OPTION_MAX",
            value);
        env_override_int("LORR_ROOM_WINDOWED_PRIMARY_SUBSET_OPTION_MAX", value);
    }
    return std::max(1, std::min(value, 8));
}

bool room_windowed_primary_subset_actionful_only_progress_enabled(
    const SharedEnvironment& env)
{
    return room_windowed_primary_subset_repair_enabled(env) &&
           env_scoped_flag_enabled(
               env,
               "ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_PROGRESS_ENABLE",
               env_flag_enabled(
                   "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_PROGRESS_ENABLE",
                   false));
}

int room_windowed_primary_subset_actionful_only_max_cluster_size(
    const SharedEnvironment& env)
{
    int value = 0;
    if (room_windowed_primary_subset_repair_enabled(env))
    {
        env_scoped_override_int(
            env,
            "ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_MAX_CLUSTER_SIZE",
            value);
        env_override_int(
            "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_ACTIONFUL_ONLY_MAX_CLUSTER_SIZE",
            value);
    }
    return std::max(0, std::min(value, 6));
}

bool room_windowed_primary_subset_timestep_allowed(const SharedEnvironment& env)
{
    if (!room_windowed_primary_subset_repair_enabled(env))
    {
        return true;
    }

    int start_timestep = -1;
    int end_timestep = -1;
    env_scoped_override_int(
        env,
        "ROOM_WINDOWED_PRIMARY_SUBSET_START_TIMESTEP",
        start_timestep);
    env_scoped_override_int(
        env,
        "ROOM_WINDOWED_PRIMARY_SUBSET_END_TIMESTEP",
        end_timestep);
    env_override_int(
        "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_START_TIMESTEP",
        start_timestep);
    env_override_int(
        "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_END_TIMESTEP",
        end_timestep);

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (start_timestep >= 0 && observed_timestep < start_timestep)
        return false;
    if (end_timestep >= 0 && observed_timestep > end_timestep)
        return false;
    return true;
}

bool should_try_windowed_subset_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal)
{
    if (!windowed_subset_repair_enabled())
        return false;
    if (!is_openish_policy(policy))
        return false;
    if (rejected_proposal.horizon < 2 || rejected_proposal.active_slots <= 0)
        return false;
    if (policy.name == "sparse_open_balanced" && !is_sparse_open_map(env))
        return false;
    if (policy.name != "sparse_open_balanced" &&
        !is_generic_open_family_policy(policy, env) &&
        !CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Random))
    {
        return false;
    }

    return is_windowed_subset_repair_reason(rejected_proposal.rejection_reason);
}

bool try_plan_windowed_subset_repair_impl(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    const std::string& profile_suffix,
    PrimaryPlannerLane lane,
    bool record_sparse_diagnostics,
    const ExternalPlannerProposal* action_reference_proposal)
{
    const int horizon =
        std::max(1, std::min({min_plan_steps, policy.max_horizon, rejected_proposal.horizon}));
    proposal = rejected_proposal;
    proposal.success = false;
    proposal.policy_name = policy.name + profile_suffix;
    proposal.rejection_reason = "windowed_subset_unavailable";
    set_primary_planner_lane(proposal, lane);
    proposal.horizon = horizon;
    proposal.actions.assign(env.num_of_agents, std::vector<Action>(horizon, Action::W));
    proposal.active_slots = 0;
    proposal.actionful_slots = 0;
    proposal.requested_forward = 0;
    proposal.accepted_forward = 0;
    proposal.blocked_forward = 0;
    proposal.blocked_forward_penalty = 0.0;
    proposal.raw_blocked_forward_penalty = 0.0;

    const bool sparse_mode = is_sparse_open_map(env);
    std::vector<State> simulated_states = env.curr_states;
    int repaired_clusters = 0;
    int improved_clusters = 0;
    int repaired_agents = 0;
    int focus_agents_total = 0;
    int unresolved_forward_total = 0;
    int contested_forward_total = 0;
    int terminal_wait_total = 0;
    int cluster_count_total = 0;
    int max_cluster_size = 0;
    bool two_cluster_shadow_snapshot_ready = false;
    int two_cluster_shadow_snapshot_max_cluster_size = 0;
    int two_cluster_shadow_snapshot_cluster_count = 0;
    std::vector<State> two_cluster_shadow_states;
    std::unordered_map<int, int> two_cluster_shadow_next_request_counts;
    std::vector<std::vector<LocalClusterAgent>> two_cluster_shadow_clusters;
    WindowedSubsetFocusStats two_cluster_shadow_focus_stats;
    bool carry_over_step0_snapshot_ready = false;
    bool carry_over_step1_snapshot_ready = false;
    std::vector<LocalClusterAgent> carry_over_step0_cluster;
    std::vector<LocalClusterAgent> carry_over_step1_cluster;
    std::vector<State> carry_over_step1_states;
    std::unordered_map<int, int> carry_over_step1_next_request_counts;
    WindowedSubsetFocusStats carry_over_step0_focus_stats;
    WindowedSubsetFocusStats carry_over_step1_focus_stats;
    const bool protect_base_forward_acceptance =
        lane == PrimaryPlannerLane::open_structured_shadow_repair;
    const ExternalPlannerProposal& action_reference =
        action_reference_proposal != nullptr ? *action_reference_proposal : rejected_proposal;
    const int local_cluster_max_size = room_windowed_primary_subset_cluster_max_size(env);
    const int local_option_limit = room_windowed_primary_subset_option_limit(env);
    const bool room_actionful_only_requires_progress =
        room_windowed_primary_subset_actionful_only_progress_enabled(env);
    const int room_actionful_only_max_cluster_size =
        room_windowed_primary_subset_actionful_only_max_cluster_size(env);
    auto record_attempt_if_sparse = [&](bool committed, const std::string& reason) {
        if (!record_sparse_diagnostics || policy.name != "sparse_open_balanced")
            return;
        const bool preattempt_shadow_hit =
            unresolved_forward_total >= 5 &&
            unresolved_forward_total == focus_agents_total &&
            terminal_wait_total == 0 &&
            cluster_count_total >= 4;
        const bool low_forward_mass_shadow_hit =
            focus_agents_total == 6 &&
            unresolved_forward_total == 6 &&
            terminal_wait_total == 0 &&
            cluster_count_total == 4 &&
            max_cluster_size <= 2 &&
            proposal.requested_forward <= 1 &&
            proposal.accepted_forward <= 1 &&
            proposal.blocked_forward == 0 &&
            proposal.actionful_slots <= 2;
        const bool singleton_fragmented_shadow_hit =
            focus_agents_total > 0 &&
            max_cluster_size <= 1;
        record_windowed_subset_attempt(
            preattempt_shadow_hit,
            low_forward_mass_shadow_hit,
            singleton_fragmented_shadow_hit,
            committed,
            reason,
            focus_agents_total,
            unresolved_forward_total,
            contested_forward_total,
            terminal_wait_total,
            cluster_count_total,
            max_cluster_size,
            repaired_clusters,
            improved_clusters,
            repaired_agents,
            proposal);
    };

    for (int step = 0; step < horizon; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            collect_active_frontier(env, simulated_states);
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

        std::unordered_map<int, PlannerFrontierCandidate> frontier_by_agent;
        frontier_by_agent.reserve(frontier.size());
        for (const PlannerFrontierCandidate& candidate : frontier)
            frontier_by_agent.emplace(candidate.agent_id, candidate);

        std::vector<std::vector<LocalClusterAgent>> clusters =
            build_windowed_subset_clusters(
                frontier,
                simulated_states,
                env,
                next_request_counts,
                rejected_proposal,
                step);
        const WindowedSubsetFocusStats focus_stats = summarize_windowed_subset_focus(
            frontier, simulated_states, rejected_proposal, step);
        focus_agents_total += focus_stats.focus_agents;
        unresolved_forward_total += focus_stats.unresolved_forward_agents;
        contested_forward_total += focus_stats.contested_forward_agents;
        terminal_wait_total += focus_stats.terminal_wait_agents;
        cluster_count_total += static_cast<int>(clusters.size());
        for (const auto& cluster : clusters)
            max_cluster_size = std::max(max_cluster_size, static_cast<int>(cluster.size()));
        int step_two_cluster_max = 0;
        for (const auto& cluster : clusters)
            step_two_cluster_max = std::max(step_two_cluster_max, static_cast<int>(cluster.size()));
        planner_debug_kv(
            "windowed_subset_step",
            "step=" + std::to_string(step) + " profile=" + policy.name + " focus=" +
                std::to_string(focus_stats.focus_agents) + " unresolved=" +
                std::to_string(focus_stats.unresolved_forward_agents) + " contested=" +
                std::to_string(focus_stats.contested_forward_agents) + " terminal_wait=" +
                std::to_string(focus_stats.terminal_wait_agents) + " clusters=" +
                std::to_string(static_cast<int>(clusters.size())) + " max_cluster=" +
                std::to_string(step_two_cluster_max));
        if (step == 0 && is_single_large_cluster_unresolved_step(focus_stats, clusters))
        {
            carry_over_step0_snapshot_ready = true;
            carry_over_step0_cluster = clusters.front();
            carry_over_step0_focus_stats = focus_stats;
            planner_debug_kv(
                "carry_over_step0_snapshot",
                "focus=" + std::to_string(focus_stats.focus_agents) + " unresolved=" +
                    std::to_string(focus_stats.unresolved_forward_agents) + " clusters=1" +
                    " max_cluster=" + std::to_string(step_two_cluster_max));
        }
        if (step == 1 && is_single_large_cluster_unresolved_step(focus_stats, clusters))
        {
            carry_over_step1_snapshot_ready = true;
            carry_over_step1_cluster = clusters.front();
            carry_over_step1_states = simulated_states;
            carry_over_step1_next_request_counts = next_request_counts;
            carry_over_step1_focus_stats = focus_stats;
            planner_debug_kv(
                "carry_over_step1_snapshot",
                "focus=" + std::to_string(focus_stats.focus_agents) + " unresolved=" +
                    std::to_string(focus_stats.unresolved_forward_agents) + " clusters=1" +
                    " max_cluster=" + std::to_string(step_two_cluster_max));
        }
        const bool pure_two_cluster_snapshot_candidate =
            step == 0 && is_pure_unresolved_low_cluster_count_attempt(focus_stats, clusters);
        if (pure_two_cluster_snapshot_candidate)
        {
            const bool better_snapshot =
                !two_cluster_shadow_snapshot_ready ||
                step_two_cluster_max > two_cluster_shadow_snapshot_max_cluster_size ||
                (step_two_cluster_max == two_cluster_shadow_snapshot_max_cluster_size &&
                 static_cast<int>(clusters.size()) > two_cluster_shadow_snapshot_cluster_count);
            if (better_snapshot)
            {
                two_cluster_shadow_snapshot_ready = true;
                two_cluster_shadow_snapshot_max_cluster_size = step_two_cluster_max;
                two_cluster_shadow_snapshot_cluster_count = static_cast<int>(clusters.size());
                two_cluster_shadow_states = simulated_states;
                two_cluster_shadow_next_request_counts = next_request_counts;
                two_cluster_shadow_clusters = clusters;
                two_cluster_shadow_focus_stats = focus_stats;
                planner_debug_kv(
                    "two_cluster_snapshot",
                    "step=" + std::to_string(step) + " focus=" +
                        std::to_string(focus_stats.focus_agents) + " unresolved=" +
                        std::to_string(focus_stats.unresolved_forward_agents) +
                        " terminal_wait=" +
                        std::to_string(focus_stats.terminal_wait_agents) + " clusters=" +
                        std::to_string(static_cast<int>(clusters.size())) + " max_cluster=" +
                        std::to_string(step_two_cluster_max));
            }
        }

        std::size_t focus_agents = 0;
        int step_max_cluster_size = 0;
        for (const auto& cluster : clusters)
        {
            focus_agents += cluster.size();
            step_max_cluster_size =
                std::max(step_max_cluster_size, static_cast<int>(cluster.size()));
        }
        if (step == 0)
        {
            switch (dispatch_windowed_subset_step0(
                policy,
                focus_stats,
                clusters,
                static_cast<int>(frontier.size())))
            {
            case WindowedSubsetDispatchDecision::skip_cluster_count_gate:
                proposal.rejection_reason = "windowed_subset_cluster_count_gate";
                record_attempt_if_sparse(false, proposal.rejection_reason);
                return false;
            case WindowedSubsetDispatchDecision::skip_too_wide:
                proposal.rejection_reason = "windowed_subset_too_wide";
                record_attempt_if_sparse(false, proposal.rejection_reason);
                return false;
            case WindowedSubsetDispatchDecision::proceed:
                break;
            }
        }

        std::unordered_set<int> cluster_agent_ids;
        std::vector<Action> step_actions(env.num_of_agents, Action::W);
        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);

        for (const std::vector<LocalClusterAgent>& raw_cluster : clusters)
        {
            const std::vector<LocalClusterAgent>* cluster_ptr = &raw_cluster;
            std::vector<LocalClusterAgent> global_base_objective_cluster;
            if (protect_base_forward_acceptance)
            {
                global_base_objective_cluster = raw_cluster;
                for (LocalClusterAgent& agent : global_base_objective_cluster)
                {
                    auto frontier_it = frontier_by_agent.find(agent.agent_id);
                    if (frontier_it == frontier_by_agent.end())
                        continue;
                    Action guided_action = Action::W;
                    agent.requested_forward =
                        try_resolve_action_for_next_location(
                            simulated_states[agent.agent_id],
                            frontier_it->second.next_location,
                            env,
                            guided_action) &&
                        guided_action == Action::FW;
                    agent.next_location = frontier_it->second.next_location;
                    agent.base_action =
                        base_window_action_for_step(action_reference, agent.agent_id, step);
                }
                cluster_ptr = &global_base_objective_cluster;
            }
            const std::vector<LocalClusterAgent>& cluster = *cluster_ptr;
            if (cluster.empty() ||
                static_cast<int>(cluster.size()) > local_cluster_max_size)
                continue;

            std::set<int> cluster_reserved = reserved_locations;
            for (const LocalClusterAgent& agent : cluster)
                cluster_reserved.erase(simulated_states[agent.agent_id].location);
            std::set<std::pair<int, int>> protected_accepted_edges;
            const std::set<std::pair<int, int>>* cluster_accepted_edges = &accepted_edges;

            if (protect_base_forward_acceptance)
            {
                protected_accepted_edges = accepted_edges;
                cluster_accepted_edges = &protected_accepted_edges;
                std::unordered_set<int> cluster_agent_ids_for_protection;
                cluster_agent_ids_for_protection.reserve(cluster.size());
                for (const LocalClusterAgent& agent : cluster)
                    cluster_agent_ids_for_protection.insert(agent.agent_id);

                for (const PlannerFrontierCandidate& candidate : frontier)
                {
                    if (cluster_agent_ids_for_protection.find(candidate.agent_id) !=
                        cluster_agent_ids_for_protection.end())
                    {
                        continue;
                    }
                    const State& prev_state = simulated_states[candidate.agent_id];
                    const Action base_action =
                        base_window_action_for_step(action_reference, candidate.agent_id, step);
                    if (base_action != Action::FW)
                        continue;

                    const State base_next_state =
                        rollout_next_state_simple(prev_state, base_action, env);
                    if (base_next_state.location == prev_state.location)
                        continue;

                    const auto reverse_edge =
                        std::make_pair(base_next_state.location, prev_state.location);
                    const bool base_forward_accepts =
                        cluster_reserved.find(base_next_state.location) ==
                            cluster_reserved.end() &&
                        protected_accepted_edges.find(reverse_edge) ==
                            protected_accepted_edges.end();
                    if (!base_forward_accepts)
                        continue;

                    cluster_reserved.insert(base_next_state.location);
                    protected_accepted_edges.emplace(prev_state.location, base_next_state.location);
                }
            }

            const LocalClusterShadowEvaluation baseline =
                evaluate_local_cluster_baseline(
                    cluster, simulated_states, env, cluster_reserved, *cluster_accepted_edges);
            std::unordered_map<int, LocalActionOption> cluster_solution;
            if (!solve_local_cluster_joint_step(
                    cluster,
                    simulated_states,
                    env,
                    sparse_mode,
                    next_request_counts,
                    cluster_reserved,
                    *cluster_accepted_edges,
                    cluster_solution,
                    protect_base_forward_acceptance ? &baseline : nullptr,
                    local_cluster_max_size,
                    local_option_limit))
            {
                continue;
            }

            const LocalClusterShadowEvaluation solution =
                evaluate_local_cluster_solution(cluster, cluster_solution);
            const bool improved =
                protect_base_forward_acceptance
                    ? repair_yields_accepted_forward(baseline, solution)
                    : (solution.accepted_forward > baseline.accepted_forward ||
                       (solution.accepted_forward == baseline.accepted_forward &&
                        solution.actionful > baseline.actionful));
            if (!improved)
                continue;
            if (room_actionful_only_max_cluster_size > 0 &&
                solution.accepted_forward == baseline.accepted_forward &&
                solution.actionful > baseline.actionful &&
                static_cast<int>(cluster.size()) > room_actionful_only_max_cluster_size)
            {
                continue;
            }
            if (room_actionful_only_requires_progress &&
                solution.accepted_forward == baseline.accepted_forward &&
                solution.blocked_forward >= baseline.blocked_forward &&
                solution.actionful > baseline.actionful)
            {
                bool has_progress = false;
                for (const auto& [agent_id, option] : cluster_solution)
                {
                    (void)agent_id;
                    if (option.goal_progress || option.goal_reached)
                    {
                        has_progress = true;
                        break;
                    }
                }
                if (!has_progress)
                    continue;
            }

            repaired_clusters += 1;
            improved_clusters += 1;
            for (const LocalClusterAgent& agent : cluster)
            {
                cluster_agent_ids.insert(agent.agent_id);
                repaired_agents += 1;
                const PlannerFrontierCandidate& candidate = frontier_by_agent.at(agent.agent_id);
                const State& prev_state = simulated_states[agent.agent_id];
                const LocalActionOption& option = cluster_solution.at(agent.agent_id);
                step_actions[agent.agent_id] = option.action;
                next_states[agent.agent_id] = option.next_state;

                Action guided_action = Action::W;
                const bool guided_valid = try_resolve_action_for_next_location(
                    prev_state, candidate.next_location, env, guided_action);
                const bool requested_forward = guided_valid && guided_action == Action::FW;
                if (requested_forward)
                    proposal.requested_forward += 1;
                if (requested_forward && option.action == Action::FW &&
                    option.next_state.location == candidate.next_location)
                {
                    proposal.accepted_forward += 1;
                }
                else if (requested_forward)
                {
                    proposal.blocked_forward += 1;
                    proposal.blocked_forward_penalty += 0.25;
                    proposal.raw_blocked_forward_penalty += 0.25;
                }
                if (option.action != Action::W)
                    proposal.actionful_slots += 1;

                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(option.next_state.location);
                if (option.moved)
                    accepted_edges.emplace(prev_state.location, option.next_state.location);
            }
        }

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (cluster_agent_ids.find(candidate.agent_id) != cluster_agent_ids.end())
                continue;

            const State& prev_state = simulated_states[candidate.agent_id];
            const Action base_action =
                base_window_action_for_step(action_reference, candidate.agent_id, step);
            const bool requested_forward = base_action == Action::FW;
            if (requested_forward)
                proposal.requested_forward += 1;

            State candidate_state = rollout_next_state_simple(prev_state, base_action, env);
            bool accept_forward = false;
            if (requested_forward && candidate_state.location != prev_state.location)
            {
                const auto reverse_edge =
                    std::make_pair(candidate_state.location, prev_state.location);
                if (reserved_locations.find(candidate_state.location) == reserved_locations.end() &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end())
                {
                    accept_forward = true;
                }
            }

            if (accept_forward)
            {
                step_actions[candidate.agent_id] = base_action;
                next_states[candidate.agent_id] = candidate_state;
                proposal.accepted_forward += 1;
                proposal.actionful_slots += 1;
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(candidate_state.location);
                accepted_edges.emplace(prev_state.location, candidate_state.location);
                continue;
            }

            if (requested_forward)
            {
                proposal.blocked_forward += 1;
                proposal.blocked_forward_penalty += 0.40;
                proposal.raw_blocked_forward_penalty += 0.40;
                step_actions[candidate.agent_id] = Action::W;
                next_states[candidate.agent_id] =
                    rollout_next_state_simple(prev_state, Action::W, env);
                continue;
            }

            step_actions[candidate.agent_id] = base_action;
            next_states[candidate.agent_id] = candidate_state;
            if (base_action != Action::W)
                proposal.actionful_slots += 1;
        }

        for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
            proposal.actions[agent_id][step] = step_actions[agent_id];
        simulated_states.swap(next_states);
    }

    if (repaired_clusters == 0 || improved_clusters == 0 || repaired_agents == 0)
    {
        proposal.rejection_reason = "windowed_subset_no_gain";
        const bool pure_unresolved_low_cluster_count_attempt =
            focus_agents_total > 0 &&
            unresolved_forward_total == focus_agents_total &&
            terminal_wait_total == 0 &&
            cluster_count_total < 4 &&
            max_cluster_size >= 2;
        planner_debug_kv(
            "two_cluster_no_gain_decision",
            "snapshot_ready=" +
                std::to_string(two_cluster_shadow_snapshot_ready ? 1 : 0) + " focus_total=" +
                std::to_string(focus_agents_total) + " unresolved_total=" +
                std::to_string(unresolved_forward_total) + " terminal_total=" +
                std::to_string(terminal_wait_total) + " cluster_count_total=" +
                std::to_string(cluster_count_total) + " max_cluster_size=" +
                std::to_string(max_cluster_size) + " snapshot_clusters=" +
                std::to_string(two_cluster_shadow_snapshot_cluster_count) +
                " snapshot_max_cluster=" +
                std::to_string(two_cluster_shadow_snapshot_max_cluster_size) +
                " snapshot_focus=" +
                std::to_string(two_cluster_shadow_focus_stats.focus_agents) +
                " snapshot_unresolved=" +
                std::to_string(two_cluster_shadow_focus_stats.unresolved_forward_agents) +
                " snapshot_terminal=" +
                std::to_string(two_cluster_shadow_focus_stats.terminal_wait_agents));
        planner_debug_kv(
            "carry_over_no_gain_decision",
            "step0_ready=" + std::to_string(carry_over_step0_snapshot_ready ? 1 : 0) +
                " step1_ready=" + std::to_string(carry_over_step1_snapshot_ready ? 1 : 0) +
                " step0_focus=" + std::to_string(carry_over_step0_focus_stats.focus_agents) +
                " step0_unresolved=" +
                std::to_string(carry_over_step0_focus_stats.unresolved_forward_agents) +
                " step0_cluster_size=" +
                std::to_string(static_cast<int>(carry_over_step0_cluster.size())) +
                " step1_focus=" + std::to_string(carry_over_step1_focus_stats.focus_agents) +
                " step1_unresolved=" +
                std::to_string(carry_over_step1_focus_stats.unresolved_forward_agents) +
                " step1_cluster_size=" +
                std::to_string(static_cast<int>(carry_over_step1_cluster.size())));
        if (two_cluster_shadow_snapshot_ready)
        {
            record_two_cluster_shadow_probe(
                env,
                two_cluster_shadow_states,
                rejected_proposal,
                0,
                two_cluster_shadow_next_request_counts,
                two_cluster_shadow_clusters,
                two_cluster_shadow_focus_stats);
        }
        if (pure_unresolved_low_cluster_count_attempt && carry_over_step0_snapshot_ready &&
            carry_over_step1_snapshot_ready)
        {
            record_carry_over_shadow_probe(
                env,
                carry_over_step1_states,
                rejected_proposal,
                1,
                carry_over_step1_next_request_counts,
                carry_over_step0_cluster,
                carry_over_step1_cluster,
                carry_over_step0_focus_stats,
                carry_over_step1_focus_stats);
        }
        record_attempt_if_sparse(false, proposal.rejection_reason);
        return false;
    }
    if (proposal.active_slots == 0)
    {
        proposal.rejection_reason = "windowed_subset_inactive";
        record_attempt_if_sparse(false, proposal.rejection_reason);
        return false;
    }

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_ratio = proposal_blocked_forward_ratio(proposal);
    const bool open_structured_forward_yield =
        protect_base_forward_acceptance &&
        proposal.accepted_forward > action_reference.accepted_forward &&
        actionful_preserved_or_supported_by_accepted_yield(
            action_reference.actionful_slots,
            proposal.actionful_slots,
            proposal.accepted_forward - action_reference.accepted_forward) &&
        proposal.blocked_forward <= action_reference.blocked_forward;
    if (!open_structured_forward_yield &&
        actionful_ratio < std::max(0.14, policy.min_actionful_ratio - 0.08))
    {
        proposal.rejection_reason = "windowed_subset_low_actionful";
        record_attempt_if_sparse(false, proposal.rejection_reason);
        return false;
    }
    if (acceptance_ratio < 0.48)
    {
        proposal.rejection_reason = "windowed_subset_low_acceptance";
        record_attempt_if_sparse(false, proposal.rejection_reason);
        return false;
    }
    if (blocked_ratio > std::max(0.42, policy.max_blocked_forward_ratio + 0.10))
    {
        proposal.rejection_reason = "windowed_subset_high_blocked";
        record_attempt_if_sparse(false, proposal.rejection_reason);
        return false;
    }

    if (policy.name == "sparse_open_balanced")
    {
        record_windowed_subset_profile(
            focus_agents_total,
            unresolved_forward_total,
            contested_forward_total,
            terminal_wait_total,
            cluster_count_total,
            max_cluster_size,
            repaired_clusters,
            improved_clusters,
            repaired_agents);
    }

    record_attempt_if_sparse(true, "accepted");
    proposal.success = true;
    proposal.rejection_reason.clear();
    return true;
}

bool try_plan_windowed_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    const ExternalPlannerPolicy policy =
        choose_external_planner_policy(env, static_cast<int>(collect_active_frontier(env).size()));
    if (!should_try_windowed_subset_repair(policy, env, rejected_proposal))
        return false;

    return try_plan_windowed_subset_repair_impl(
        env,
        policy,
        rejected_proposal,
        min_plan_steps,
        proposal,
        "_windowed_subset",
        PrimaryPlannerLane::windowed_subset_repair,
        true);
}

bool should_try_windowed_primary_subset_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    if (!windowed_primary_subset_repair_enabled())
        return false;
    if (!is_windowed_primary_subset_policy(policy, env))
        return false;
    if (!room_windowed_primary_subset_timestep_allowed(env))
        return false;
    if (base_proposal.success || base_proposal.horizon < 2 || base_proposal.active_slots <= 0)
        return false;
    if (base_proposal.actions.empty())
        return false;

    const double blocked_ratio = proposal_blocked_forward_ratio(base_proposal);
    const double actionful_ratio = proposal_actionful_ratio(base_proposal);
    const bool repairable_reason =
        is_windowed_subset_repair_reason(base_proposal.rejection_reason);
    const bool room_windowed_primary =
        room_windowed_primary_subset_repair_enabled(env);
    int room_blocked_forward_min = 4;
    env_scoped_override_int(
        env,
        "ROOM_WINDOWED_PRIMARY_SUBSET_BLOCKED_FORWARD_MIN",
        room_blocked_forward_min);
    env_override_int(
        "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_BLOCKED_FORWARD_MIN",
        room_blocked_forward_min);
    room_blocked_forward_min = std::max(1, room_blocked_forward_min);
    const int blocked_forward_min =
        room_windowed_primary
            ? room_blocked_forward_min
            : (policy.name == "city_strict" ? 3 : 4);
    const bool blocked_pressure =
        base_proposal.blocked_forward >= blocked_forward_min ||
        blocked_ratio >= std::min(0.34, policy.max_blocked_forward_ratio + 0.08);
    const bool low_actionful_with_pressure =
        base_proposal.blocked_forward >= 2 &&
        actionful_ratio < std::max(0.18, policy.min_actionful_ratio);

    return repairable_reason || blocked_pressure || low_actionful_with_pressure;
}

bool is_open_structured_repair_reason(const std::string& reason)
{
    return reason == "low_actionful_ratio" ||
           reason == "frontier_collapse_low_actionful" ||
           reason == "turn_setup_low_actionful" ||
           reason == "blocked_forward_ratio" ||
           reason == "raw_blocked_forward_ratio";
}

std::string open_structured_reason_bucket(const ExternalPlannerProposal& base_proposal)
{
    if (base_proposal.rejection_reason == "blocked_forward_ratio" ||
        base_proposal.rejection_reason == "raw_blocked_forward_ratio")
    {
        return "blocked_forward";
    }
    if (base_proposal.rejection_reason == "low_actionful_ratio" ||
        base_proposal.rejection_reason == "frontier_collapse_low_actionful" ||
        base_proposal.rejection_reason == "turn_setup_low_actionful")
    {
        return "low_actionful";
    }
    return "other";
}

bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    if (!open_structured_shadow_repair_enabled())
        return false;
    if (!windowed_primary_subset_repair_enabled())
        return false;
    if (!is_windowed_primary_subset_policy(policy, env))
        return false;
    if (policy.name != "open_relaxed")
        return false;
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Random))
        return false;
    if (base_proposal.success || base_proposal.horizon < 2 || base_proposal.active_slots <= 0)
        return false;
    if (base_proposal.actions.empty())
        return false;
    return is_open_structured_repair_reason(base_proposal.rejection_reason);
}

OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal)
{
    OpenStructuredRepairShapeSummary summary;
    summary.eligible =
        should_use_open_structured_shadow_repair(policy, env, base_proposal);
    summary.reason_bucket = open_structured_reason_bucket(base_proposal);
    if (!summary.eligible)
        return summary;

    std::vector<State> simulated_states = env.curr_states;
    std::vector<PlannerFrontierCandidate> frontier =
        collect_active_frontier(env, simulated_states);
    if (frontier.empty())
    {
        summary.shape = summary.reason_bucket + "_empty_frontier";
        return summary;
    }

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

    const std::vector<std::vector<LocalClusterAgent>> clusters =
        build_windowed_subset_clusters(
            frontier, simulated_states, env, next_request_counts, base_proposal, 0);
    summary.step0_focus_stats =
        summarize_windowed_subset_focus(frontier, simulated_states, base_proposal, 0);
    summary.step0_cluster_count = static_cast<int>(clusters.size());
    for (const auto& cluster : clusters)
    {
        const int cluster_size = static_cast<int>(cluster.size());
        summary.step0_max_cluster_size =
            std::max(summary.step0_max_cluster_size, cluster_size);
        if (cluster_size <= 1)
            summary.step0_singleton_cluster_count += 1;
        if (cluster_size >= 2)
            summary.step0_large_cluster_count += 1;
    }

    if (base_proposal.shadow_diagnostic_reason == "frontier_collapse_low_actionful")
        summary.shape = "low_actionful_frontier_collapse";
    else if (base_proposal.shadow_diagnostic_reason == "turn_setup_low_actionful")
        summary.shape = "low_actionful_turn_setup";
    else if (summary.step0_focus_stats.focus_agents == 0)
        summary.shape = summary.reason_bucket + "_no_focus";
    else if (summary.step0_max_cluster_size <= 1)
        summary.shape = summary.reason_bucket + "_fragmented";
    else if (summary.step0_focus_stats.contested_forward_agents >=
             summary.step0_focus_stats.unresolved_forward_agents)
        summary.shape = summary.reason_bucket + "_contested_dominant";
    else if (summary.step0_focus_stats.unresolved_forward_agents >
             summary.step0_focus_stats.contested_forward_agents)
        summary.shape = summary.reason_bucket + "_unresolved_dominant";
    else
        summary.shape = summary.reason_bucket + "_clustered";

    return summary;
}

std::unordered_map<int, int> populate_frontier_guidance_for_shadow(
    const SharedEnvironment& env,
    std::vector<PlannerFrontierCandidate>& frontier)
{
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

    return next_request_counts;
}

void sort_shadow_frontier_by_base_window_priority(
    std::vector<PlannerFrontierCandidate>& frontier,
    const std::unordered_map<int, int>& next_request_counts)
{
    std::sort(frontier.begin(), frontier.end(), [&](const auto& lhs, const auto& rhs) {
        const int lhs_conflict =
            next_request_counts.count(lhs.next_location) == 0
                ? 0
                : next_request_counts.at(lhs.next_location);
        const int rhs_conflict =
            next_request_counts.count(rhs.next_location) == 0
                ? 0
                : next_request_counts.at(rhs.next_location);
        if (lhs_conflict != rhs_conflict)
            return lhs_conflict < rhs_conflict;
        if (lhs.lower_bound != rhs.lower_bound)
            return lhs.lower_bound < rhs.lower_bound;
        return lhs.agent_id < rhs.agent_id;
    });
}

std::vector<State> rollout_proposal_prefix_for_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal,
    int apply_steps)
{
    std::vector<State> simulated_states = env.curr_states;
    const int steps = std::max(0, std::min(apply_steps, proposal.horizon));
    for (int step = 0; step < steps; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            collect_active_frontier(env, simulated_states);
        if (frontier.empty())
            break;

        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            const int agent_id = candidate.agent_id;
            const State& prev_state = simulated_states[agent_id];
            const Action action = base_window_action_for_step(proposal, agent_id, step);
            State next_state = rollout_next_state_simple(prev_state, action, env);
            const bool moved = next_state.location != prev_state.location;
            bool accepted = true;

            if (action == Action::FW)
            {
                const auto reverse_edge =
                    std::make_pair(next_state.location, prev_state.location);
                accepted =
                    moved &&
                    reserved_locations.find(next_state.location) == reserved_locations.end() &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end();
            }

            if (!accepted)
            {
                next_states[agent_id] =
                    rollout_next_state_simple(prev_state, Action::W, env);
                continue;
            }

            next_states[agent_id] = next_state;
            if (moved)
            {
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(next_state.location);
                accepted_edges.emplace(prev_state.location, next_state.location);
            }
        }

        simulated_states.swap(next_states);
    }
    return simulated_states;
}

OpenStructuredRolloutShadowMetrics project_downstream_frontier_shadow(
    const SharedEnvironment& env,
    const std::vector<State>& initial_states,
    int rollout_steps)
{
    OpenStructuredRolloutShadowMetrics metrics;
    std::vector<State> simulated_states = initial_states;
    const bool sparse_mode = is_sparse_open_map(env);

    for (int step = 0; step < rollout_steps; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            collect_active_frontier(env, simulated_states);
        if (frontier.empty())
            break;

        metrics.active_slots += static_cast<int>(frontier.size());
        const std::unordered_map<int, int> next_request_counts =
            populate_frontier_guidance_for_shadow(env, frontier);
        sort_shadow_frontier_by_base_window_priority(frontier, next_request_counts);

        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            const State& prev_state = simulated_states[candidate.agent_id];
            Action action = Action::W;
            if (!try_resolve_action_for_next_location(
                    prev_state, candidate.next_location, env, action))
            {
                continue;
            }

            const bool requested_forward = action == Action::FW;
            if (requested_forward)
                metrics.requested_forward += 1;

            if (!requested_forward)
            {
                next_states[candidate.agent_id] =
                    rollout_next_state_simple(prev_state, action, env);
                if (action != Action::W)
                    metrics.actionful_slots += 1;
                continue;
            }

            const State forward_state = rollout_next_state_simple(prev_state, action, env);
            const auto reverse_edge =
                std::make_pair(forward_state.location, prev_state.location);
            const bool accept_forward =
                forward_state.location != prev_state.location &&
                reserved_locations.find(forward_state.location) == reserved_locations.end() &&
                accepted_edges.find(reverse_edge) == accepted_edges.end();

            if (accept_forward)
            {
                next_states[candidate.agent_id] = forward_state;
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(forward_state.location);
                accepted_edges.emplace(prev_state.location, forward_state.location);
                metrics.accepted_forward += 1;
                metrics.actionful_slots += 1;
                continue;
            }

            metrics.blocked_forward += 1;
            const DetourChoice detour = try_find_generic_open_detour(
                prev_state,
                candidate.goal_location,
                candidate.next_location,
                env,
                sparse_mode,
                candidate.next_conflict,
                next_request_counts,
                reserved_locations,
                accepted_edges);
            if (!detour.found)
            {
                next_states[candidate.agent_id] =
                    rollout_next_state_simple(prev_state, Action::W, env);
                continue;
            }

            next_states[candidate.agent_id] = detour.next_state;
            if (detour.action != Action::W)
                metrics.actionful_slots += 1;
            if (detour.moved)
            {
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(detour.next_location);
                accepted_edges.emplace(prev_state.location, detour.next_location);
            }
        }

        simulated_states.swap(next_states);
    }

    return metrics;
}

OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal)
{
    OpenStructuredRolloutShadowSummary summary;
    if (!open_structured_rollout_admission_enabled())
        return summary;

    const int shared_horizon = std::min(base_proposal.horizon, repair_proposal.horizon);
    if (shared_horizon <= 0)
        return summary;

    summary.checked = true;
    summary.apply_steps =
        std::max(1, std::min(open_structured_rollout_apply_steps(), shared_horizon));
    summary.rollout_steps = open_structured_rollout_admission_steps();

    const std::vector<State> base_states = rollout_proposal_prefix_for_shadow(
        env, base_proposal, summary.apply_steps);
    const std::vector<State> repair_states = rollout_proposal_prefix_for_shadow(
        env, repair_proposal, summary.apply_steps);
    summary.base =
        project_downstream_frontier_shadow(env, base_states, summary.rollout_steps);
    summary.repair =
        project_downstream_frontier_shadow(env, repair_states, summary.rollout_steps);
    summary.immediate_accepted_gain =
        repair_proposal.accepted_forward - base_proposal.accepted_forward;
    summary.immediate_actionful_gain =
        repair_proposal.actionful_slots - base_proposal.actionful_slots;
    summary.immediate_blocked_reduction =
        base_proposal.blocked_forward - repair_proposal.blocked_forward;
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
        summary.gate_reason = "open_structured_rollout_worse_accepted";
    else if (
        summary.repair.actionful_slots < summary.base.actionful_slots &&
        !actionful_preserved_or_supported_by_accepted_yield(
            summary.base.actionful_slots,
            summary.repair.actionful_slots,
            summary.combined_accepted_gain))
    {
        summary.gate_reason = "open_structured_rollout_worse_actionful";
    }
    else if (summary.repair.blocked_forward > summary.base.blocked_forward)
        summary.gate_reason = "open_structured_rollout_worse_blocked";
    else if (std::max(0, summary.combined_actionful_gain) > 0 &&
             summary.combined_accepted_gain <= 0)
        summary.gate_reason = "open_structured_rollout_no_combined_accepted_gain";
    else if (std::max(0, summary.combined_actionful_gain) >
             open_structured_rollout_actionful_gain_per_accepted_forward_cap() *
                 std::max(1, summary.combined_accepted_gain))
        summary.gate_reason = "open_structured_rollout_low_accepted_yield";
    else
        summary.gate_reason = "accepted";

    return summary;
}

OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal)
{
    OpenStructuredRolloutShadowSummary summary;
    if (!epibt_macro_rollout_admission_enabled())
        return summary;

    const int shared_horizon = std::min(base_proposal.horizon, macro_proposal.horizon);
    if (shared_horizon <= 0)
        return summary;

    summary.checked = true;
    summary.apply_steps =
        std::max(1, std::min(epibt_macro_rollout_apply_steps(), shared_horizon));
    summary.rollout_steps = epibt_macro_rollout_admission_steps();

    const std::vector<State> base_states = rollout_proposal_prefix_for_shadow(
        env, base_proposal, summary.apply_steps);
    const std::vector<State> macro_states = rollout_proposal_prefix_for_shadow(
        env, macro_proposal, summary.apply_steps);
    summary.base =
        project_downstream_frontier_shadow(env, base_states, summary.rollout_steps);
    summary.repair =
        project_downstream_frontier_shadow(env, macro_states, summary.rollout_steps);
    summary.immediate_accepted_gain =
        macro_proposal.accepted_forward - base_proposal.accepted_forward;
    summary.immediate_actionful_gain =
        macro_proposal.actionful_slots - base_proposal.actionful_slots;
    summary.immediate_blocked_reduction =
        base_proposal.blocked_forward - macro_proposal.blocked_forward;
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
        summary.gate_reason = "epibt_macro_rollout_worse_accepted";
    else if (
        summary.repair.actionful_slots < summary.base.actionful_slots &&
        !actionful_preserved_or_supported_by_accepted_yield(
            summary.base.actionful_slots,
            summary.repair.actionful_slots,
            summary.combined_accepted_gain))
    {
        summary.gate_reason = "epibt_macro_rollout_worse_actionful";
    }
    else if (summary.repair.blocked_forward > summary.base.blocked_forward)
        summary.gate_reason = "epibt_macro_rollout_worse_blocked";
    else if (std::max(0, summary.combined_actionful_gain) > 0 &&
             summary.combined_accepted_gain <= 0)
        summary.gate_reason = "epibt_macro_rollout_no_combined_accepted_gain";
    else if (std::max(0, summary.combined_actionful_gain) >
             epibt_macro_rollout_actionful_gain_per_accepted_forward_cap() *
                 std::max(1, summary.combined_accepted_gain))
        summary.gate_reason = "epibt_macro_rollout_low_accepted_yield";
    else
        summary.gate_reason = "accepted";

    return summary;
}

ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    ProposalArbitrationRolloutBaseCache cache;
    if (!proposal_arbitration_rollout_cache_enabled())
        return cache;
    if (base_proposal.horizon <= 0)
        return cache;

    cache.apply_steps =
        std::max(1, std::min(epibt_macro_rollout_apply_steps(), base_proposal.horizon));
    cache.rollout_steps = epibt_macro_rollout_admission_steps();
    const std::vector<State> base_states = rollout_proposal_prefix_for_shadow(
        env, base_proposal, cache.apply_steps);
    cache.metrics =
        project_downstream_frontier_shadow(env, base_states, cache.rollout_steps);
    cache.ready = true;
    return cache;
}

bool should_skip_proposal_arbitration_rollout_pre_gate(
    const std::string& source,
    int immediate_accepted_gain,
    int immediate_blocked_reduction,
    int immediate_actionful_gain)
{
    if (!proposal_arbitration_actionful_only_pre_gate_enabled())
        return false;

    // Macro already paid for and passed its own rollout gate. The cheap gate is
    // only meant to prevent weaker repair lanes from churning actionful slots.
    if (source == "epibt_macro")
        return false;

    return immediate_accepted_gain <= 0 &&
           immediate_blocked_reduction <= 0 &&
           immediate_actionful_gain > 0;
}

int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms)
{
    if (planner_time_limit_ms <= 0)
        return 0;
    const int elapsed_ms =
        static_cast<int>(std::chrono::duration_cast<milliseconds>(
                             std::chrono::steady_clock::now() - env.plan_start_time)
                             .count());
    return planner_time_limit_ms - elapsed_ms -
           DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
}

bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms)
{
    remaining_ms = planner_remaining_budget_ms(env, planner_time_limit_ms);
    if (!proposal_arbitration_time_budget_enabled())
        return false;
    if (planner_time_limit_ms <= 0)
        return false;
    return remaining_ms < required_remaining_ms;
}
