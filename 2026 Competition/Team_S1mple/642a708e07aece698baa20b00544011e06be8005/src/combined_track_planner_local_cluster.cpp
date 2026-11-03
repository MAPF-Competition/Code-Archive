#include "combined_track_planner_local_cluster.hpp"

bool try_plan_local_cluster_terminal_controller(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    const ExternalPlannerPolicy policy =
        choose_external_planner_policy(env, static_cast<int>(collect_active_frontier(env).size()));
    const bool strict_profile = is_strict_profile(policy);
    if (!(strict_profile || is_generic_open_family_policy(policy, env) ||
          policy.name == "sparse_open_balanced"))
        return false;
    if (strict_profile && rejected_proposal.rejection_reason != "disabled")
        return false;

    proposal = rejected_proposal;
    proposal.success = false;
    proposal.policy_name =
        strict_profile ? policy.name + "_short_horizon_local_cluster" : policy.name + "_local_cluster";
    proposal.rejection_reason =
        strict_profile ? "strict_short_horizon_unavailable" : "local_cluster_unavailable";
    set_primary_planner_lane(proposal, PrimaryPlannerLane::local_cluster_terminal);

    int horizon_cap = policy.max_horizon;
    if (strict_profile)
        horizon_cap = std::min(horizon_cap, 2);
    if (policy.name == "city_strict" &&
        rejected_proposal.rejection_reason == "disabled")
    {
        int city_strict_disabled_horizon_cap = 1;
        env_override_int(
            "LORR_CITY_STRICT_DISABLED_LOCAL_CLUSTER_HORIZON_CAP",
            city_strict_disabled_horizon_cap);
        horizon_cap = std::min(
            horizon_cap,
            std::max(1, std::min(2, city_strict_disabled_horizon_cap)));
    }
    const int horizon = std::max(1, std::min(min_plan_steps, horizon_cap));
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
    int local_cluster_steps = 0;
    int terminal_steps = 0;
    LocalFocusClusterSummary step0_local_cluster_trace_summary;
    CityStep0PairCandidateSummary step0_city_pair_trace_summary;
    int step0_trace_frontier_size = 0;
    bool step0_trace_ready = false;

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
        for (const PlannerFrontierCandidate& candidate : frontier)
            frontier_by_agent.emplace(candidate.agent_id, candidate);

        std::vector<std::vector<LocalClusterAgent>> clusters =
            build_local_focus_clusters(frontier, simulated_states, env, next_request_counts);
        if (strict_profile && step == 0)
        {
            const LocalFocusClusterSummary summary = summarize_local_focus_clusters(clusters);
            step0_local_cluster_trace_summary = summary;
            step0_trace_frontier_size = static_cast<int>(frontier.size());
            if (policy.name == "city_strict")
            {
                step0_city_pair_trace_summary = analyze_city_step0_pair_candidates(
                    frontier, clusters, simulated_states, env);
            }
            step0_trace_ready = true;

            const bool admitted = should_admit_strict_short_horizon_local_cluster(
                policy, static_cast<int>(frontier.size()), summary);
            record_strict_short_horizon_gate_decision(policy, summary, admitted);
            if (!admitted)
            {
                return false;
            }
        }
        std::unordered_set<int> cluster_agent_ids;
        for (const auto& cluster : clusters)
        {
            for (const auto& agent : cluster)
                cluster_agent_ids.insert(agent.agent_id);
        }

        std::vector<Action> step_actions(env.num_of_agents, Action::W);
        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);

        for (const std::vector<LocalClusterAgent>& cluster : clusters)
        {
            std::set<int> cluster_reserved = reserved_locations;
            for (const LocalClusterAgent& agent : cluster)
                cluster_reserved.erase(simulated_states[agent.agent_id].location);

            std::unordered_map<int, LocalActionOption> cluster_solution;
            if (!solve_local_cluster_joint_step(
                    cluster,
                    simulated_states,
                    env,
                    sparse_mode,
                    next_request_counts,
                    cluster_reserved,
                    accepted_edges,
                    cluster_solution))
            {
                continue;
            }

            local_cluster_steps += 1;
            for (const LocalClusterAgent& agent : cluster)
            {
                const PlannerFrontierCandidate& candidate = frontier_by_agent.at(agent.agent_id);
                const State& prev_state = simulated_states[agent.agent_id];
                const LocalActionOption& option = cluster_solution.at(agent.agent_id);
                step_actions[agent.agent_id] = option.action;
                next_states[agent.agent_id] = option.next_state;

                Action base_action = Action::W;
                const bool base_valid = try_resolve_action_for_next_location(
                    prev_state, candidate.next_location, env, base_action);
                const bool requested_forward = base_valid && base_action == Action::FW;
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
                    proposal.blocked_forward_penalty += 0.3;
                    proposal.raw_blocked_forward_penalty += 0.3;
                }
                if (option.action != Action::W)
                    proposal.actionful_slots += 1;
                if (candidate.lower_bound <= 2 && option.goal_progress)
                    terminal_steps += 1;

                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(option.next_state.location);
                if (option.moved)
                    accepted_edges.emplace(prev_state.location, option.next_state.location);
            }
        }

        std::vector<PlannerFrontierCandidate> remainder = frontier;
        std::sort(remainder.begin(), remainder.end(), [&](const auto& lhs, const auto& rhs) {
            if (lhs.next_conflict != rhs.next_conflict)
                return lhs.next_conflict < rhs.next_conflict;
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            return lhs.agent_id < rhs.agent_id;
        });

        for (const PlannerFrontierCandidate& candidate : remainder)
        {
            if (cluster_agent_ids.find(candidate.agent_id) != cluster_agent_ids.end())
                continue;

            const State& prev_state = simulated_states[candidate.agent_id];
            Action action = Action::W;
            if (!try_resolve_action_for_next_location(
                    prev_state, candidate.next_location, env, action))
            {
                continue;
            }

            const bool requested_forward = action == Action::FW;
            if (requested_forward)
                proposal.requested_forward += 1;

            bool accept_forward = false;
            if (requested_forward)
            {
                const auto reverse_edge =
                    std::make_pair(candidate.next_location, prev_state.location);
                if (reserved_locations.find(candidate.next_location) == reserved_locations.end() &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end())
                {
                    accept_forward = true;
                }
            }

            if (accept_forward)
            {
                proposal.accepted_forward += 1;
                proposal.actionful_slots += 1;
                step_actions[candidate.agent_id] = action;
                next_states[candidate.agent_id] =
                    rollout_next_state_simple(prev_state, action, env);
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(candidate.next_location);
                accepted_edges.emplace(prev_state.location, candidate.next_location);
                continue;
            }

            if (requested_forward)
            {
                proposal.blocked_forward += 1;
                proposal.blocked_forward_penalty += 0.5;
                proposal.raw_blocked_forward_penalty += 0.5;

                if (candidate.lower_bound <= 2)
                {
                    terminal_steps += 1;
                    proposal.actions[candidate.agent_id][step] = Action::W;
                    next_states[candidate.agent_id] =
                        rollout_next_state_simple(prev_state, Action::W, env);
                    continue;
                }
            }

            step_actions[candidate.agent_id] = action;
            next_states[candidate.agent_id] =
                rollout_next_state_simple(prev_state, action, env);
            if (action != Action::W)
                proposal.actionful_slots += 1;
        }

        for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
            proposal.actions[agent_id][step] = step_actions[agent_id];
        simulated_states.swap(next_states);
    }

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    if (local_cluster_steps == 0 && terminal_steps == 0)
        return false;
    if (proposal.active_slots == 0)
        return false;
    if (actionful_ratio < 0.12)
    {
        proposal.rejection_reason = "local_cluster_low_actionful";
        return false;
    }
    proposal.success = true;
    proposal.rejection_reason.clear();
    if (step0_trace_ready)
    {
        emit_city_strict_local_cluster_bridge_trace(
            env,
            rejected_proposal,
            step0_local_cluster_trace_summary,
            step0_city_pair_trace_summary,
            proposal);
        emit_city_strict_local_cluster_pair_trace(
            env,
            policy,
            step0_trace_frontier_size,
            step0_local_cluster_trace_summary,
            step0_city_pair_trace_summary,
            proposal);
    }
    return true;
}
