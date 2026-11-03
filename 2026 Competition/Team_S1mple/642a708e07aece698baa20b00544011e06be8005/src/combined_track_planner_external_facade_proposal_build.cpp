#include "combined_track_planner_external_facade_proposal_build.hpp"

#include "Profile.h"
#include "combined_track_cuda.h"
#include "combined_track_planner_external_policy.hpp"
#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_runtime_support.hpp"

namespace CombinedTrackPlanner {

bool build_external_base_window(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    int initial_active_agents,
    int min_plan_steps,
    ExternalFacadeBuildResult& build_result,
    int max_horizon_override)
{
    build_result = {};
    build_result.policy = policy;
    build_result.allow_generic_open_detour =
        CombinedTrackPlanner::FacadeSupport::is_generic_open_family_policy(policy, env) ||
        policy.name == "sparse_open_balanced";
    build_result.sparse_mode = CombinedTrackPlanner::FacadeSupport::is_sparse_open_map(env);
    build_result.require_sparse_detour_streak = build_result.sparse_mode;
    build_result.proposal.policy_name = policy.name;
    build_result.proposal.shadow_diagnostic_reason = "n/a";
    CombinedTrackPlanner::FacadeSupport::set_primary_planner_lane(
        build_result.proposal,
        PrimaryPlannerLane::unassigned);

    int horizon = external_planner_horizon_for_policy(policy, min_plan_steps);
    if (max_horizon_override > 0)
        horizon = std::min(horizon, max_horizon_override);
    build_result.proposal.horizon = horizon;
    build_result.proposal.actions.assign(
        env.num_of_agents, std::vector<Action>(horizon, Action::W));
    build_result.subset_context.horizon = horizon;

    std::vector<State> simulated_states = env.curr_states;
    std::vector<int> blocked_forward_streak(env.num_of_agents, 0);

    if (initial_active_agents < policy.min_active_agents)
    {
        build_result.proposal.rejection_reason = "few_active_agents";
        CombinedTrackPlanner::FacadeSupport::finalize_short_horizon_subset_context(
            build_result.subset_context,
            build_result.proposal);
        return false;
    }

    for (int step = 0; step < horizon; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            CombinedTrackPlanner::FacadeSupport::collect_active_frontier(env, simulated_states);
        if (frontier.empty())
            break;

        build_result.proposal.active_slots += static_cast<int>(frontier.size());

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

        CombinedTrackCuda::PlannerPathBatch batched_paths;
        const bool use_guided_batch_cache =
            CombinedTrackPlanner::FacadeSupport::arena_guided_batch_cache_enabled() &&
            arena_cheap_mode_enabled() &&
            policy.name == "arena_balanced";
        const bool cache_hit =
            use_guided_batch_cache &&
            CombinedTrackCuda::get_cached_guided_path_batch(
                agent_locations, unique_goals, agent_goal_indices, batched_paths);
        if (cache_hit)
        {
            LORR_PROFILE_COUNT("combined.planner.external_facade_guided_batch_cache_hits");
        }
        else
        {
            if (use_guided_batch_cache)
                LORR_PROFILE_COUNT("combined.planner.external_facade_guided_batch_cache_misses");
            batched_paths = CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);
        }

        std::unordered_map<int, int> next_request_counts;
        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            frontier[i].lower_bound = batched_paths.exact_distances[i];
            frontier[i].next_location = batched_paths.next_locations[i];
            next_request_counts[frontier[i].next_location] += 1;
        }
        for (PlannerFrontierCandidate& candidate : frontier)
            candidate.next_conflict = next_request_counts[candidate.next_location];

        std::sort(frontier.begin(), frontier.end(), [&](const auto& lhs, const auto& rhs) {
            if (next_request_counts[lhs.next_location] != next_request_counts[rhs.next_location])
            {
                return next_request_counts[lhs.next_location] <
                       next_request_counts[rhs.next_location];
            }
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            return lhs.agent_id < rhs.agent_id;
        });

        if (step == 0)
        {
            build_result.step0_stats =
                CombinedTrackPlanner::FacadeSupport::analyze_step0_frontier(
                frontier, simulated_states, env, next_request_counts);
            build_result.proposal.step0_active_slots = build_result.step0_stats.active_slots;
            build_result.proposal.step0_goal_close_agents =
                build_result.step0_stats.goal_close_agents;
        }

        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        for (const State& state : simulated_states)
            reserved_locations.insert(state.location);

        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            const State prev_state = simulated_states[candidate.agent_id];
            Action action = Action::W;
            if (!CombinedTrackPlanner::FacadeSupport::try_resolve_action_for_next_location(
                    prev_state, candidate.next_location, env, action))
            {
                build_result.proposal.rejection_reason = "invalid_next_location";
                CombinedTrackPlanner::FacadeSupport::finalize_short_horizon_subset_context(
                    build_result.subset_context, build_result.proposal);
                return false;
            }

            const bool requested_forward = action == Action::FW;
            if (requested_forward)
                build_result.proposal.requested_forward += 1;
            const double blocked_penalty_weight =
                CombinedTrackPlanner::FacadeSupport::blocked_forward_penalty_weight(
                    step,
                    std::max(1, horizon));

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
                reserved_locations.erase(prev_state.location);
                reserved_locations.insert(candidate.next_location);
                accepted_edges.emplace(prev_state.location, candidate.next_location);
                build_result.proposal.actions[candidate.agent_id][step] = action;
                next_states[candidate.agent_id] =
                    CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                        prev_state,
                        action,
                        env);
                build_result.proposal.accepted_forward += 1;
                build_result.proposal.actionful_slots += 1;
                blocked_forward_streak[candidate.agent_id] = 0;
                continue;
            }

            if (requested_forward)
            {
                build_result.proposal.blocked_forward += 1;
                blocked_forward_streak[candidate.agent_id] += 1;
                const int conflict_cluster_size = std::max(1, candidate.next_conflict);
                build_result.blocked_cluster_mass += conflict_cluster_size;
                double penalty = blocked_penalty_weight;
                build_result.proposal.raw_blocked_forward_penalty +=
                    blocked_penalty_weight *
                    CombinedTrackPlanner::FacadeSupport::raw_blocked_cluster_tier_multiplier(
                        conflict_cluster_size);
                if (build_result.allow_generic_open_detour)
                {
                    const bool sparse_detour_ready =
                        !build_result.require_sparse_detour_streak ||
                        (blocked_forward_streak[candidate.agent_id] >= 2 &&
                         candidate.next_conflict >= 3);
                    const DetourChoice detour =
                        CombinedTrackPlanner::FacadeSupport::try_find_generic_open_detour(
                            prev_state,
                            candidate.goal_location,
                            candidate.next_location,
                            env,
                            build_result.sparse_mode,
                            candidate.next_conflict,
                            next_request_counts,
                            reserved_locations,
                            accepted_edges);
                    if (detour.found && sparse_detour_ready)
                    {
                        penalty *= 0.45;
                        build_result.proposal.actions[candidate.agent_id][step] = detour.action;
                        next_states[candidate.agent_id] = detour.next_state;
                        if (detour.moved)
                        {
                            reserved_locations.erase(prev_state.location);
                            reserved_locations.insert(detour.next_location);
                            accepted_edges.emplace(prev_state.location, detour.next_location);
                        }
                        if (detour.action != Action::W)
                            build_result.proposal.actionful_slots += 1;
                        build_result.proposal.blocked_forward_penalty += penalty;
                        blocked_forward_streak[candidate.agent_id] = 0;
                        continue;
                    }
                }
                build_result.proposal.actions[candidate.agent_id][step] = Action::W;
                next_states[candidate.agent_id] =
                    CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                        prev_state,
                        Action::W,
                        env);
                build_result.proposal.blocked_forward_penalty += penalty;
                continue;
            }

            build_result.proposal.actions[candidate.agent_id][step] = action;
            next_states[candidate.agent_id] =
                CombinedTrackPlanner::FacadeSupport::rollout_next_state_simple(
                    prev_state,
                    action,
                    env);
            if (action != Action::W)
                build_result.proposal.actionful_slots += 1;
            blocked_forward_streak[candidate.agent_id] = 0;
        }

        if (step <= 1)
        {
            CombinedTrackPlanner::FacadeSupport::snapshot_short_horizon_subset_context(
                build_result.subset_context,
                frontier,
                simulated_states,
                env,
                next_request_counts,
                build_result.proposal,
                step);
        }

        simulated_states.swap(next_states);

        if (build_result.sparse_mode && step == 0 && build_result.proposal.requested_forward > 0)
        {
            const double step0_actionful_ratio =
                static_cast<double>(build_result.proposal.actionful_slots) /
                build_result.proposal.active_slots;
            const double step0_acceptance_ratio =
                static_cast<double>(build_result.proposal.accepted_forward) /
                build_result.proposal.requested_forward;
            const double step0_raw_blocked_ratio =
                build_result.proposal.raw_blocked_forward_penalty /
                build_result.proposal.requested_forward;
            const double step0_mean_blocked_cluster =
                build_result.proposal.blocked_forward == 0
                    ? 1.0
                    : build_result.blocked_cluster_mass / build_result.proposal.blocked_forward;
            const bool step0_blocking_bad =
                step0_raw_blocked_ratio >
                CombinedTrackPlanner::FacadeSupport::raw_blocked_forward_ratio_cap(
                    policy,
                    step0_mean_blocked_cluster) -
                    0.02;
            const bool step0_acceptance_bad =
                step0_acceptance_ratio <
                CombinedTrackPlanner::FacadeSupport::sparse_step0_early_acceptance_floor();
            const bool step0_actionful_bad =
                step0_actionful_ratio <
                CombinedTrackPlanner::FacadeSupport::sparse_step0_early_actionful_floor();

            if ((step0_blocking_bad && step0_acceptance_bad) ||
                (step0_blocking_bad && step0_actionful_bad))
            {
                CombinedTrackPlanner::FacadeSupport::record_sparse_step0_shadow_probe(
                    simulated_states,
                    env);
                build_result.proposal.rejection_reason = "sparse_step0_early_fallback";
                CombinedTrackPlanner::FacadeSupport::finalize_short_horizon_subset_context(
                    build_result.subset_context, build_result.proposal);
                return false;
            }
        }
    }

    if (build_result.proposal.active_slots == 0)
    {
        build_result.proposal.rejection_reason = "no_active_agents";
        CombinedTrackPlanner::FacadeSupport::finalize_short_horizon_subset_context(
            build_result.subset_context,
            build_result.proposal);
        return false;
    }

    CombinedTrackPlanner::FacadeSupport::finalize_short_horizon_subset_context(
        build_result.subset_context,
        build_result.proposal);
    return true;
}

ExternalPlannerProposal evaluate_external_base_window(
    const ExternalFacadeBuildResult& build_result)
{
    ExternalPlannerProposal proposal = build_result.proposal;
    const ExternalPlannerPolicy& policy = build_result.policy;

    const double raw_blocked_forward_ratio =
        proposal.requested_forward == 0
            ? 0.0
            : proposal.raw_blocked_forward_penalty / proposal.requested_forward;
    const double blocked_forward_ratio =
        proposal.requested_forward == 0
            ? 0.0
            : (CombinedTrackPlanner::FacadeSupport::uses_weighted_blocked_forward_penalty(policy)
                   ? proposal.blocked_forward_penalty / proposal.requested_forward
                   : raw_blocked_forward_ratio);
    const double actionful_ratio =
        static_cast<double>(proposal.actionful_slots) / proposal.active_slots;
    const double mean_blocked_cluster_size =
        proposal.blocked_forward == 0 ? 1.0 : build_result.blocked_cluster_mass / proposal.blocked_forward;

    if (raw_blocked_forward_ratio >
        CombinedTrackPlanner::FacadeSupport::raw_blocked_forward_ratio_cap(
            policy,
            mean_blocked_cluster_size))
    {
        proposal.rejection_reason = "raw_blocked_forward_ratio";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        return proposal;
    }
    if (blocked_forward_ratio > policy.max_blocked_forward_ratio)
    {
        proposal.rejection_reason = "blocked_forward_ratio";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        return proposal;
    }
    if (actionful_ratio < policy.min_actionful_ratio)
    {
        proposal.shadow_diagnostic_reason =
            CombinedTrackPlanner::FacadeSupport::low_actionful_reason_for_step0(
                build_result.step0_stats);
        proposal.rejection_reason =
            build_result.allow_generic_open_detour
                ? CombinedTrackPlanner::FacadeSupport::low_actionful_reason_for_step0(
                      build_result.step0_stats)
                : "low_actionful_ratio";
        return proposal;
    }
    if (build_result.sparse_mode &&
        actionful_ratio < CombinedTrackPlanner::FacadeSupport::sparse_actionful_ratio_floor(policy))
    {
        proposal.rejection_reason = "sparse_low_actionful_ratio";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        return proposal;
    }
    if (build_result.sparse_mode && proposal.requested_forward > 0 &&
        static_cast<double>(proposal.accepted_forward) / proposal.requested_forward < 0.58)
    {
        proposal.rejection_reason = "sparse_low_acceptance_ratio";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        return proposal;
    }

    if (!policy.commit_facade)
    {
        proposal.rejection_reason = "shadow_mode";
        proposal.shadow_diagnostic_reason = "accepted";
        return proposal;
    }

    proposal.success = true;
    proposal.shadow_diagnostic_reason = "accepted";
    return proposal;
}

}  // namespace CombinedTrackPlanner
