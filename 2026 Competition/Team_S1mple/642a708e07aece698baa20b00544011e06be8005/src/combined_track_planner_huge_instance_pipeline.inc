bool huge_instance_bounded_frontier_trace_matches(
    const SharedEnvironment& env,
    int step)
{
    int trace_step = -1;
    int trace_cycle = -1;
    int trace_timestep = -1;
    int trace_begin_timestep = -1;
    int trace_end_timestep = -1;
    bool configured = false;
    configured =
        env_override_int("LORR_HUGE_BOUNDED_FRONTIER_TRACE_STEP", trace_step) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_PLANNER_CYCLE",
            trace_cycle) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP",
            trace_timestep) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_BEGIN",
            trace_begin_timestep) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_END",
            trace_end_timestep) ||
        configured;
    if (!configured)
        return false;
    if (trace_step >= 0 && step != trace_step)
        return false;
    if (trace_cycle >= 0 && current_planner_cycle_value != trace_cycle)
        return false;

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (trace_timestep >= 0)
        return observed_timestep == trace_timestep;
    if (trace_begin_timestep >= 0 && trace_end_timestep >= 0)
    {
        const int lo = std::min(trace_begin_timestep, trace_end_timestep);
        const int hi = std::max(trace_begin_timestep, trace_end_timestep);
        return observed_timestep >= lo && observed_timestep <= hi;
    }
    return true;
}

void mix_large_instance_trace_value(std::uint64_t& hash, int value)
{
    const std::uint64_t mixed =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(value));
    hash ^= mixed + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
}

int large_instance_action_trace_value(Action action)
{
    switch (action)
    {
    case Action::FW:
        return 1;
    case Action::CR:
        return 2;
    case Action::CCR:
        return 3;
    case Action::W:
        return 4;
    case Action::NA:
    default:
        return 0;
    }
}

void emit_large_instance_bounded_frontier_trace(
    const SharedEnvironment& env,
    int step,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<int>& unique_goals,
    const std::vector<char>& opened_wait_priority_agent,
    const std::vector<char>& opened_wait_guided_follow_agent,
    int active_cap,
    int guided_goal_cap,
    int opened_wait_guided_budget,
    int opened_wait_guided_deadend_budget,
    int opened_wait_guided_blocked_retry_budget,
    bool task_frontier_continuation_enabled,
    int task_frontier_simulated_advances)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, step))
        return;

    std::uint64_t frontier_hash = 1469598103934665603ULL;
    int opened_wait_priority_count = 0;
    int opened_wait_follow_count = 0;
    int task_frontier_handoff_count = 0;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        mix_large_instance_trace_value(frontier_hash, candidate.agent_id);
        mix_large_instance_trace_value(frontier_hash, candidate.agent_location);
        mix_large_instance_trace_value(frontier_hash, candidate.goal_location);
        mix_large_instance_trace_value(frontier_hash, candidate.goal_index);
        mix_large_instance_trace_value(
            frontier_hash, candidate.task_frontier_handoff ? 1 : 0);
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_priority_agent.size()) &&
            opened_wait_priority_agent[candidate.agent_id])
        {
            opened_wait_priority_count += 1;
            mix_large_instance_trace_value(frontier_hash, 17);
        }
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_guided_follow_agent.size()) &&
            opened_wait_guided_follow_agent[candidate.agent_id])
        {
            opened_wait_follow_count += 1;
            mix_large_instance_trace_value(frontier_hash, 31);
        }
        if (candidate.task_frontier_handoff)
            task_frontier_handoff_count += 1;
    }

    std::uint64_t goal_hash = 1469598103934665603ULL;
    for (int goal_location : unique_goals)
        mix_large_instance_trace_value(goal_hash, goal_location);

    int head_cap = 12;
    env_override_int("LORR_HUGE_BOUNDED_FRONTIER_TRACE_HEAD_CAP", head_cap);
    head_cap = std::max(0, std::min(512, head_cap));
    std::ostringstream head;
    const int head_count =
        std::min(head_cap, static_cast<int>(frontier.size()));
    for (int i = 0; i < head_count; ++i)
    {
        const PlannerFrontierCandidate& candidate = frontier[i];
        if (i > 0)
            head << ",";
        head << candidate.agent_id << ":" << candidate.agent_location << ">"
             << candidate.goal_location << "#" << candidate.goal_index;
        if (candidate.task_frontier_handoff)
            head << ":handoff";
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_priority_agent.size()) &&
            opened_wait_priority_agent[candidate.agent_id])
        {
            head << ":opened";
        }
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_guided_follow_agent.size()) &&
            opened_wait_guided_follow_agent[candidate.agent_id])
        {
            head << ":follow";
        }
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_FRONTIER_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " step=" << step
              << " frontier=" << frontier.size()
              << " active_cap=" << active_cap
              << " unique_goals=" << unique_goals.size()
              << " guided_goal_cap=" << guided_goal_cap
              << " opened_wait_priority=" << opened_wait_priority_count
              << " opened_wait_follow=" << opened_wait_follow_count
              << " task_frontier_handoff=" << task_frontier_handoff_count
              << " continuation=" << (task_frontier_continuation_enabled ? 1 : 0)
              << " simulated_advances=" << task_frontier_simulated_advances
              << " guided_budget=" << opened_wait_guided_budget
              << " deadend_budget=" << opened_wait_guided_deadend_budget
              << " blocked_retry_budget="
              << opened_wait_guided_blocked_retry_budget
              << " frontier_hash=" << frontier_hash
              << " goal_hash=" << goal_hash
              << " head=" << head.str()
              << std::endl;
}

void emit_large_instance_bounded_step_trace(
    const SharedEnvironment& env,
    int step,
    const std::vector<State>& simulated_states,
    const std::vector<std::vector<Action>>& actions,
    const std::vector<char>& action_assigned,
    int total_actionful,
    int total_forward,
    int total_blocked_forward)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, step))
        return;

    std::uint64_t state_hash = 1469598103934665603ULL;
    for (int agent_id = 0; agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        const State& state = simulated_states[agent_id];
        mix_large_instance_trace_value(state_hash, agent_id);
        mix_large_instance_trace_value(state_hash, state.location);
        mix_large_instance_trace_value(state_hash, state.orientation);
        mix_large_instance_trace_value(
            state_hash, state.delay.inDelay ? 1 : 0);
    }

    std::uint64_t action_hash = 1469598103934665603ULL;
    int assigned = 0;
    int fw = 0;
    int cr = 0;
    int ccr = 0;
    int wait = 0;
    const int agent_count = static_cast<int>(actions.size());
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const Action action =
            step >= 0 && step < static_cast<int>(actions[agent_id].size())
                ? actions[agent_id][step]
                : Action::W;
        mix_large_instance_trace_value(action_hash, agent_id);
        mix_large_instance_trace_value(
            action_hash, large_instance_action_trace_value(action));
        if (agent_id < static_cast<int>(action_assigned.size()) &&
            action_assigned[agent_id])
        {
            assigned += 1;
        }
        if (action == Action::FW)
            fw += 1;
        else if (action == Action::CR)
            cr += 1;
        else if (action == Action::CCR)
            ccr += 1;
        else
            wait += 1;
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_STEP_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " step=" << step
              << " assigned=" << assigned
              << " fw=" << fw
              << " cr=" << cr
              << " ccr=" << ccr
              << " wait=" << wait
              << " total_actionful=" << total_actionful
              << " total_forward=" << total_forward
              << " total_blocked_forward=" << total_blocked_forward
              << " action_hash=" << action_hash
              << " state_hash=" << state_hash
              << std::endl;
}

void emit_large_instance_bounded_plan_trace(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions,
    int total_selected,
    int total_actionful,
    int total_forward,
    int total_blocked_forward,
    bool quality_rejected)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, -1))
        return;

    std::uint64_t plan_hash = 1469598103934665603ULL;
    std::vector<std::uint64_t> step_hashes;
    const int agent_count = static_cast<int>(actions.size());
    const int horizon =
        actions.empty() ? 0 : static_cast<int>(actions.front().size());
    step_hashes.assign(horizon, 1469598103934665603ULL);
    int nonwait = 0;
    int fw = 0;
    int cr = 0;
    int ccr = 0;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        mix_large_instance_trace_value(plan_hash, agent_id);
        mix_large_instance_trace_value(
            plan_hash, static_cast<int>(actions[agent_id].size()));
        for (int step = 0; step < static_cast<int>(actions[agent_id].size());
             ++step)
        {
            const Action action = actions[agent_id][step];
            const int action_value = large_instance_action_trace_value(action);
            mix_large_instance_trace_value(plan_hash, step);
            mix_large_instance_trace_value(plan_hash, action_value);
            if (step < static_cast<int>(step_hashes.size()))
            {
                mix_large_instance_trace_value(step_hashes[step], agent_id);
                mix_large_instance_trace_value(step_hashes[step], action_value);
            }
            if (action != Action::W && action != Action::NA)
                nonwait += 1;
            if (action == Action::FW)
                fw += 1;
            else if (action == Action::CR)
                cr += 1;
            else if (action == Action::CCR)
                ccr += 1;
        }
    }

    std::ostringstream step_hashes_text;
    for (int step = 0; step < static_cast<int>(step_hashes.size()); ++step)
    {
        if (step > 0)
            step_hashes_text << ",";
        step_hashes_text << step << ":" << step_hashes[step];
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_PLAN_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " horizon=" << horizon
              << " agents=" << agent_count
              << " selected=" << total_selected
              << " total_actionful=" << total_actionful
              << " total_forward=" << total_forward
              << " total_blocked_forward=" << total_blocked_forward
              << " nonwait=" << nonwait
              << " fw=" << fw
              << " cr=" << cr
              << " ccr=" << ccr
              << " quality_rejected=" << (quality_rejected ? 1 : 0)
              << " plan_hash=" << plan_hash
              << " step_hashes=" << step_hashes_text.str()
              << std::endl;
}

bool try_plan_huge_instance_bounded(
    SharedEnvironment& env,
    int min_plan_steps,
    Plan& plan)
{
    last_huge_instance_bounded_quality_rejected = false;
    if (!huge_instance_bounded_planner_enabled())
        return false;

    active_huge_instance_profile = select_huge_instance_profile(env);
    if (active_huge_instance_profile == HugeInstanceProfile::iron_harvest)
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_profile_iron_harvest");
        external_planner_diagnostics_accumulator
            .huge_bounded_profile_iron_harvest_invocations += 1;
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_profile_generic");
        external_planner_diagnostics_accumulator
            .huge_bounded_profile_generic_invocations += 1;
    }
    const HugeInstancePhasePolicy huge_phase_policy =
        select_huge_instance_phase_policy(env);
    if (huge_phase_policy.kind ==
        HugeInstancePhasePolicyKind::warehouse_early_bounded)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_phase_policy_warehouse_early_bounded");
    }
    else if (huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_phase_policy_iron_harvest");
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_phase_policy_generic");
    }

    update_large_instance_task_progress_observer(env);
    refresh_large_instance_yield_conversion_probes(env);
    refresh_large_instance_requester_corridors(env);
    refresh_large_instance_opened_wait_guided_follows(env);
    const LargeInstanceOpenedFrontierWaitSummary opened_wait_summary =
        refresh_large_instance_opened_frontier_waits(env);
    const int planner_trace_agent_id = large_instance_planner_trace_agent();
    if (planner_trace_agent_id >= 0 &&
        planner_trace_agent_id < static_cast<int>(env.curr_states.size()))
    {
        emit_large_instance_planner_agent_trace(
            env,
            planner_trace_agent_id,
            "after_refresh",
            -1,
            -1,
            &env.curr_states[planner_trace_agent_id]);
    }

    std::vector<PlannerFrontierCandidate> initial_frontier =
        collect_active_frontier(env);
    if (initial_frontier.empty())
        return false;

    LORR_PROFILE_SCOPE("combined.planner.huge_instance_bounded_plan");
    const int active_cap = huge_instance_planner_active_cap(env);
    const int horizon = std::max(
        1,
        std::min(std::max(1, min_plan_steps), huge_instance_planner_horizon_cap()));
    const int guided_goal_cap = huge_instance_planner_guided_goal_cap();
    const int blocker_chain_depth = huge_instance_blocker_chain_depth();
    const bool allow_active_blocker_yield =
        huge_instance_active_blocker_yield_enabled();

    plan.actions.assign(
        env.num_of_agents,
        std::vector<Action>(horizon, Action::W));

    std::vector<State> simulated_states = env.curr_states;
    LargeInstanceLocalReservationTargets local_reservation_targets(horizon);
    int total_selected = 0;
    int total_actionful = 0;
    int total_forward = 0;
    int total_blocked_forward = 0;
    LargeInstanceYieldStats total_yield_stats;
    int task_frontier_simulated_advances = 0;
    int task_frontier_continuation_actions = 0;
    int opened_frontier_wait_selected = 0;
    int opened_frontier_wait_actions = 0;
    int opened_frontier_wait_guided_actions = 0;
    int opened_frontier_wait_guided_deadend_actions = 0;
    int opened_frontier_wait_guided_follow_selected = 0;
    int opened_frontier_wait_guided_follow_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions = 0;
    int opened_wait_guided_budget =
        huge_instance_task_frontier_opened_wait_guided_escape_budget();
    int opened_wait_guided_deadend_budget =
        huge_instance_task_frontier_deadend_guided_budget();
    int opened_wait_guided_blocked_retry_budget =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_budget();
    const bool opened_wait_guided_follow_enabled =
        huge_instance_task_frontier_opened_wait_guided_follow_enabled();
    std::vector<char> opened_wait_guided_rollout_follow_agent(
        env.num_of_agents, 0);
    std::vector<int> simulated_task_indices =
        initialize_large_instance_simulated_task_indices(env);
    const bool requested_task_frontier_continuation_enabled =
        huge_instance_task_frontier_continuation_enabled();
    int task_frontier_continuation_start_timestep = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_START_TIMESTEP",
        task_frontier_continuation_start_timestep);
    task_frontier_continuation_start_timestep =
        std::max(
            0,
            std::min(1000000, task_frontier_continuation_start_timestep));
    int task_frontier_continuation_end_timestep = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_END_TIMESTEP",
        task_frontier_continuation_end_timestep);
    task_frontier_continuation_end_timestep =
        std::max(-1, std::min(1000000, task_frontier_continuation_end_timestep));
    const int task_frontier_continuation_now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    IronContinuationAssignmentGuardStats
        task_frontier_continuation_assignment_guard_stats =
            evaluate_iron_continuation_assignment_guard(env);
    const bool task_frontier_continuation_enabled =
        requested_task_frontier_continuation_enabled &&
        task_frontier_continuation_now >=
            task_frontier_continuation_start_timestep &&
        (task_frontier_continuation_end_timestep < 0 ||
         task_frontier_continuation_now <=
             task_frontier_continuation_end_timestep) &&
        !task_frontier_continuation_assignment_guard_stats
             .disabled_continuation;
    const bool task_frontier_continuation_merge_active =
        task_frontier_continuation_enabled &&
        huge_instance_task_frontier_continuation_merge_active_enabled();
    const bool task_frontier_continuation_final_target_only =
        huge_instance_task_frontier_continuation_final_target_only();
    const int task_frontier_continuation_max_target_distance =
        huge_instance_task_frontier_continuation_max_target_distance();
    const bool task_frontier_continuation_require_corridor =
        huge_instance_task_frontier_continuation_require_corridor();
    const int task_frontier_continuation_max_staged_nonwait =
        huge_instance_task_frontier_continuation_max_staged_nonwait();
    const int noncritical_local_yield_budget_per_step =
        huge_instance_noncritical_local_yield_budget_per_step();
    const bool noncritical_local_yield_opened_wait_only =
        huge_instance_noncritical_local_yield_opened_wait_only();
    const bool noncritical_local_yield_progress_gate =
        huge_instance_noncritical_local_yield_require_progress_evidence();
    const int noncritical_local_yield_progress_fallback_budget_per_step =
        huge_instance_noncritical_local_yield_progress_fallback_budget_per_step();
    const bool opened_wait_guided_blocked_retry_enabled =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_enabled();
    const bool opened_wait_guided_blocked_retry_requester_corridor_enabled =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_enabled();
    const bool opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only();
    const int opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks();
    const std::vector<int> staged_nonwait_counts =
        count_large_instance_staged_nonwait_actions(env);
    int noncritical_local_yield_progress_gate_rejects = 0;
    int noncritical_local_yield_progress_fallback_uses = 0;

    for (int step = 0; step < horizon; ++step)
    {
        int noncritical_local_yield_budget_used = 0;
        int noncritical_local_yield_progress_fallback_budget_used = 0;
        if (task_frontier_continuation_enabled)
        {
            advance_large_instance_simulated_task_indices(
                env,
                simulated_states,
                simulated_task_indices,
                task_frontier_simulated_advances);
        }
        std::vector<PlannerFrontierCandidate> frontier;
        if (task_frontier_continuation_merge_active)
        {
            frontier = collect_active_frontier(env, simulated_states);
            apply_large_instance_simulated_task_frontier_continuation(
                env,
                simulated_states,
                simulated_task_indices,
                task_frontier_continuation_require_corridor,
                staged_nonwait_counts,
                task_frontier_continuation_max_staged_nonwait,
                task_frontier_continuation_final_target_only,
                task_frontier_continuation_max_target_distance,
                frontier);
        }
        else
        {
            frontier =
                task_frontier_continuation_enabled
                    ? collect_large_instance_simulated_task_frontier(
                          env,
                          simulated_states,
                          simulated_task_indices,
                          task_frontier_continuation_require_corridor,
                          staged_nonwait_counts,
                          task_frontier_continuation_max_staged_nonwait)
                    : collect_active_frontier(env, simulated_states);
        }
        if (frontier.empty())
            break;
        trim_large_instance_frontier(env, simulated_states, frontier, active_cap);
        LargeInstanceYieldStats proactive_corridor_stats;
        seed_large_instance_proactive_requester_corridors(
            env, simulated_states, frontier, proactive_corridor_stats);
        accumulate_large_instance_yield_stats(
            total_yield_stats, proactive_corridor_stats);
        prioritize_large_instance_frontier_for_local_pibt(
            env, simulated_states, frontier);
        std::vector<char> opened_wait_priority_agent(env.num_of_agents, 0);
        std::vector<char> opened_wait_guided_follow_agent(env.num_of_agents, 0);
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (candidate.agent_id < 0 ||
                candidate.agent_id >= static_cast<int>(simulated_states.size()) ||
                candidate.agent_id >= env.num_of_agents)
            {
                continue;
            }

            const LargeInstanceTaskFrontierInfo info =
                large_instance_task_frontier_info(
                    env,
                    candidate.agent_id,
                    simulated_states[candidate.agent_id]);
            if (info.opened_wait_priority)
            {
                opened_wait_priority_agent[candidate.agent_id] = 1;
                opened_frontier_wait_selected += 1;
            }
            if (opened_wait_guided_follow_enabled &&
                (!huge_instance_task_frontier_opened_wait_guided_follow_require_priority() ||
                 info.opened_wait_priority) &&
                (info.opened_wait_guided_follow ||
                 (candidate.agent_id <
                      static_cast<int>(
                          opened_wait_guided_rollout_follow_agent.size()) &&
                  opened_wait_guided_rollout_follow_agent[candidate.agent_id])))
            {
                opened_wait_guided_follow_agent[candidate.agent_id] = 1;
                opened_frontier_wait_guided_follow_selected += 1;
            }
            emit_large_instance_planner_agent_trace(
                env,
                candidate.agent_id,
                "selected_frontier",
                step,
                candidate.goal_location,
                &simulated_states[candidate.agent_id]);
        }
        total_selected += static_cast<int>(frontier.size());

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
                goal_to_index.emplace(
                    candidate.goal_location,
                    static_cast<int>(unique_goals.size()));
            if (inserted)
                unique_goals.push_back(candidate.goal_location);
            candidate.goal_index = it->second;
            agent_locations.push_back(candidate.agent_location);
            agent_goal_indices.push_back(candidate.goal_index);
        }
        emit_large_instance_bounded_frontier_trace(
            env,
            step,
            frontier,
            unique_goals,
            opened_wait_priority_agent,
            opened_wait_guided_follow_agent,
            active_cap,
            guided_goal_cap,
            opened_wait_guided_budget,
            opened_wait_guided_deadend_budget,
            opened_wait_guided_blocked_retry_budget,
            task_frontier_continuation_enabled,
            task_frontier_simulated_advances);

        CombinedTrackCuda::PlannerPathBatch batched_paths;
        const bool use_guided =
            guided_goal_cap > 0 &&
            static_cast<int>(unique_goals.size()) <= guided_goal_cap &&
            CombinedTrackCuda::runtime_available();
        if (use_guided)
        {
            batched_paths = CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);
        }

        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        std::unordered_map<int, int> occupant_by_location;
        occupant_by_location.reserve(simulated_states.size() * 2);
        for (const State& state : simulated_states)
        {
            reserved_locations.insert(state.location);
        }
        for (int agent_id = 0;
             agent_id < static_cast<int>(simulated_states.size());
             ++agent_id)
        {
            const int location = simulated_states[agent_id].location;
            if (location >= 0 && location < static_cast<int>(env.map.size()))
                occupant_by_location[location] = agent_id;
        }

        std::vector<char> selected_active(env.num_of_agents, 0);
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (candidate.agent_id >= 0 && candidate.agent_id < env.num_of_agents)
                selected_active[candidate.agent_id] = 1;
        }
        std::vector<char> action_assigned(env.num_of_agents, 0);

        LargeInstanceYieldStats corridor_stats;
        record_large_instance_persistent_requester_corridor_reservations(
            step,
            env,
            simulated_states,
            local_reservation_targets,
            corridor_stats);
        accumulate_large_instance_yield_stats(total_yield_stats, corridor_stats);

        if (step < static_cast<int>(local_reservation_targets.size()) &&
            !local_reservation_targets[step].empty())
        {
            std::vector<std::pair<int, int>> local_targets(
                local_reservation_targets[step].begin(),
                local_reservation_targets[step].end());
            std::sort(
                local_targets.begin(),
                local_targets.end(),
                [&](const auto& lhs, const auto& rhs) {
                    const int lhs_priority =
                        large_instance_local_reservation_priority(
                            env, lhs.first, simulated_states);
                    const int rhs_priority =
                        large_instance_local_reservation_priority(
                            env, rhs.first, simulated_states);
                    if (lhs_priority != rhs_priority)
                        return lhs_priority > rhs_priority;
                    return lhs.first < rhs.first;
                });
            for (const auto& [agent_id, target_location] : local_targets)
            {
                const int local_chain_depth =
                    agent_id >= 0 &&
                            agent_id <
                                static_cast<int>(simulated_states.size())
                        ? large_instance_requester_corridor_chain_depth_for_state(
                              env,
                              agent_id,
                              simulated_states[agent_id],
                              blocker_chain_depth)
                        : blocker_chain_depth;
                LargeInstanceYieldStats reservation_stats;
                if (try_large_instance_apply_local_reservation(
                        agent_id,
                        target_location,
                        step,
                        local_chain_depth,
                        env,
                        plan,
                        simulated_states,
                        next_states,
                        reserved_locations,
                        accepted_edges,
                        occupant_by_location,
                        selected_active,
                        action_assigned,
                        allow_active_blocker_yield,
                        local_reservation_targets,
                        reservation_stats))
                {
                    total_actionful +=
                        count_large_instance_yield_actions(reservation_stats);
                    accumulate_large_instance_yield_stats(
                        total_yield_stats, reservation_stats);
                }
            }
        }

        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            const PlannerFrontierCandidate& candidate = frontier[i];
            if (candidate.agent_id < 0 ||
                candidate.agent_id >= static_cast<int>(simulated_states.size()))
            {
                continue;
            }
            if (candidate.agent_id < static_cast<int>(action_assigned.size()) &&
                action_assigned[candidate.agent_id])
            {
                continue;
            }

            const State& prev_state = simulated_states[candidate.agent_id];
            Action action = Action::W;
            int intended_location = -1;
            bool has_intended_location = false;
            bool used_batched_guided_step = false;
            bool used_opened_wait_guided_step = false;
            const bool opened_wait_guided_follow =
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(opened_wait_guided_follow_agent.size()) &&
                opened_wait_guided_follow_agent[candidate.agent_id];
            const bool opened_wait_priority =
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(opened_wait_priority_agent.size()) &&
                opened_wait_priority_agent[candidate.agent_id];
            const bool active_requester_corridor =
                candidate.agent_id >= 0 &&
                large_instance_has_active_requester_corridor(
                    env, candidate.agent_id);
            const bool active_requester_corridor_eta_due =
                active_requester_corridor &&
                large_instance_requester_corridor_eta_due(
                    env, candidate.agent_id);
            int active_requester_corridor_eta_ticks =
                std::numeric_limits<int>::max() / 4;
            bool active_requester_corridor_eta_near = false;
            if (active_requester_corridor &&
                (opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only ||
                 opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks >= 0))
            {
                const auto corridor_it =
                    large_instance_requester_corridors.find(candidate.agent_id);
                if (corridor_it != large_instance_requester_corridors.end())
                {
                    const State& eta_state =
                        large_instance_requester_eta_state(
                            env, candidate.agent_id, prev_state);
                    active_requester_corridor_eta_ticks =
                        large_instance_exact_requester_eta_ticks(
                            env,
                            eta_state.location,
                            corridor_it->second.target_location);
                    active_requester_corridor_eta_near =
                        active_requester_corridor_eta_ticks <=
                        huge_instance_requester_reachable_window_ticks() +
                            huge_instance_requester_reachable_probe_margin_ticks();
                }
            }
            const bool active_requester_corridor_eta_ready =
                active_requester_corridor_eta_due ||
                active_requester_corridor_eta_near;
            const bool active_requester_corridor_eta_within_retry =
                active_requester_corridor &&
                (opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks < 0 ||
                 active_requester_corridor_eta_ticks <=
                     opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks);
            const bool requester_corridor_blocked_retry_eligible =
                opened_wait_guided_blocked_retry_requester_corridor_enabled &&
                active_requester_corridor &&
                (active_requester_corridor_eta_ready ||
                 (!opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only &&
                  active_requester_corridor) ||
                 (opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks >= 0 &&
                  active_requester_corridor_eta_within_retry));
            if (use_guided &&
                i < batched_paths.next_locations.size() &&
                batched_paths.next_locations[i] >= 0)
            {
                intended_location = batched_paths.next_locations[i];
                has_intended_location =
                    intended_location != prev_state.location;
                (void) try_resolve_action_for_next_location(
                    prev_state,
                    intended_location,
                    env,
                    action);
                used_batched_guided_step = action != Action::W;
            }
            if (action == Action::W &&
                opened_wait_guided_follow &&
                opened_wait_guided_budget > 0 &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep guided_step =
                    choose_large_instance_guided_step(
                        prev_state, candidate.goal_location, env, true);
                if (guided_step.has_target &&
                    guided_step.action != Action::W)
                {
                    action = guided_step.action;
                    intended_location = guided_step.target_location;
                    has_intended_location =
                        intended_location != prev_state.location;
                    opened_frontier_wait_guided_actions += 1;
                    opened_frontier_wait_guided_follow_actions += 1;
                    opened_wait_guided_budget -= 1;
                    used_opened_wait_guided_step = true;
                }
            }
            if (action == Action::W && prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep greedy_step =
                    choose_large_instance_greedy_step(
                        prev_state, candidate.goal_location, env);
                action = greedy_step.action;
                intended_location = greedy_step.target_location;
                has_intended_location =
                    greedy_step.has_target &&
                    intended_location != prev_state.location;
            }
            if (action == Action::W &&
                !used_batched_guided_step &&
                huge_instance_task_frontier_deadend_guided_step_enabled() &&
                opened_wait_guided_deadend_budget > 0 &&
                opened_wait_priority &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstanceTaskFrontierInfo deadend_info =
                    large_instance_task_frontier_info(
                        env, candidate.agent_id, prev_state);
                if (deadend_info.assigned &&
                    deadend_info.final_leg &&
                    deadend_info.next_location == candidate.goal_location &&
                    deadend_info.distance_to_next <=
                        huge_instance_task_frontier_deadend_guided_max_distance())
                {
                    const LargeInstancePreferredStep guided_step =
                        choose_large_instance_guided_step(
                            prev_state, candidate.goal_location, env, true);
                    if (guided_step.has_target &&
                        guided_step.action != Action::W)
                    {
                        action = guided_step.action;
                        intended_location = guided_step.target_location;
                        has_intended_location =
                            intended_location != prev_state.location;
                        opened_frontier_wait_guided_actions += 1;
                        opened_frontier_wait_guided_deadend_actions += 1;
                        opened_wait_guided_deadend_budget -= 1;
                        used_opened_wait_guided_step = true;
                    }
                }
            }
            if (action == Action::W &&
                opened_wait_priority &&
                (huge_instance_task_frontier_opened_wait_guided_step_enabled() ||
                 huge_instance_task_frontier_opened_wait_guided_escape_enabled()) &&
                opened_wait_guided_budget > 0 &&
                large_instance_opened_wait_guided_follow_can_start(
                    env, candidate.agent_id) &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep guided_step =
                    choose_large_instance_guided_step(
                        prev_state, candidate.goal_location, env, true);
                if (guided_step.has_target &&
                    guided_step.action != Action::W)
                {
                    action = guided_step.action;
                    intended_location = guided_step.target_location;
                    has_intended_location =
                        intended_location != prev_state.location;
                    opened_frontier_wait_guided_actions += 1;
                    opened_wait_guided_budget -= 1;
                    used_opened_wait_guided_step = true;
                }
            }

            if (has_intended_location &&
                action != Action::W &&
                action != Action::FW)
            {
                const int requester_chain_depth =
                    large_instance_requester_corridor_chain_depth_for_state(
                        env,
                        candidate.agent_id,
                        prev_state,
                        blocker_chain_depth);
                LargeInstanceYieldStats pre_yield_stats;
                if (try_large_instance_prepare_blocker_for_target(
                        candidate.agent_id,
                        intended_location,
                        step,
                        requester_chain_depth,
                        env,
                        plan,
                        simulated_states,
                        next_states,
                        reserved_locations,
                        accepted_edges,
                        occupant_by_location,
                        selected_active,
                        action_assigned,
                        allow_active_blocker_yield,
                        local_reservation_targets,
                        pre_yield_stats))
                {
                    total_actionful +=
                        count_large_instance_yield_actions(pre_yield_stats);
                }
                accumulate_large_instance_yield_stats(
                    total_yield_stats, pre_yield_stats);
            }

            State candidate_next =
                rollout_next_state_simple(prev_state, action, env);
            if (action == Action::FW)
            {
                total_forward += 1;
                const auto reverse_edge =
                    std::make_pair(candidate_next.location, prev_state.location);
                const bool moved = candidate_next.location != prev_state.location;
                bool blocked =
                    !moved ||
                    reserved_locations.find(candidate_next.location) !=
                        reserved_locations.end() ||
                    accepted_edges.find(reverse_edge) != accepted_edges.end();
                if (blocked && moved &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end() &&
                    candidate_next.location >= 0)
                {
                    const auto blocker_it =
                        occupant_by_location.find(candidate_next.location);
                    const int blocker_id =
                        blocker_it == occupant_by_location.end()
                            ? -1
                            : blocker_it->second;
                    std::vector<char> chain_visited(env.num_of_agents, 0);
                    LargeInstanceYieldStats step_yield_stats;
                    LargeInstanceTaskFrontierInfo requester_info;
                    const bool requester_critical =
                        large_instance_requester_is_task_critical(
                            env,
                            candidate.agent_id,
                            simulated_states,
                            &requester_info);
                    const bool requester_opened_wait_local_yield =
                        large_instance_opened_wait_local_yield_ready(
                            env,
                            candidate.agent_id,
                            prev_state,
                            requester_info);
                    const bool noncritical_progress_supported =
                        !noncritical_local_yield_progress_gate ||
                        large_instance_noncritical_yield_has_progress_evidence(
                            env,
                            candidate,
                            requester_info,
                            simulated_task_indices,
                            task_frontier_continuation_enabled);
                    const bool noncritical_progress_fallback_available =
                        noncritical_local_yield_progress_gate &&
                        !noncritical_progress_supported &&
                        noncritical_local_yield_progress_fallback_budget_per_step > 0 &&
                        noncritical_local_yield_progress_fallback_budget_used <
                            noncritical_local_yield_progress_fallback_budget_per_step;
                    const bool noncritical_progress_allowed =
                        noncritical_progress_supported ||
                        noncritical_progress_fallback_available;
                    const bool controlled_noncritical_yield_eligible =
                        !requester_critical &&
                        !requester_opened_wait_local_yield &&
                        noncritical_local_yield_budget_per_step > 0 &&
                        noncritical_progress_allowed &&
                        (!noncritical_local_yield_opened_wait_only ||
                         requester_info.opened_wait_priority);
                    bool controlled_noncritical_yield = false;
                    if (blocker_id >= 0 &&
                        !requester_critical &&
                        !requester_opened_wait_local_yield &&
                        noncritical_local_yield_budget_per_step > 0 &&
                        !noncritical_progress_allowed)
                    {
                        noncritical_local_yield_progress_gate_rejects += 1;
                    }
                    if (blocker_id >= 0 &&
                        controlled_noncritical_yield_eligible &&
                        noncritical_local_yield_budget_used <
                            noncritical_local_yield_budget_per_step)
                    {
                        controlled_noncritical_yield = true;
                        noncritical_local_yield_budget_used += 1;
                        if (noncritical_progress_fallback_available)
                        {
                            noncritical_local_yield_progress_fallback_budget_used += 1;
                            noncritical_local_yield_progress_fallback_uses += 1;
                        }
                    }
                    const bool can_try_local_yield =
                        !huge_instance_task_frontier_gate_enabled() ||
                        requester_critical ||
                        requester_opened_wait_local_yield ||
                        controlled_noncritical_yield;
                    const int requester_chain_depth =
                        large_instance_requester_corridor_chain_depth_for_state(
                            env,
                            candidate.agent_id,
                            prev_state,
                            blocker_chain_depth);
                    if (blocker_id >= 0 && !can_try_local_yield)
                        step_yield_stats.noncritical_yield_skips += 1;
                    if (blocker_id >= 0 && requester_critical)
                        step_yield_stats.critical_requester_attempts += 1;
                    const bool displaced =
                        blocker_id >= 0 &&
                        can_try_local_yield &&
                            try_large_instance_displace_blocker_chain(
                            blocker_id,
                            prev_state.location,
                            requester_chain_depth,
                            step,
                            env,
                            plan,
                            simulated_states,
                            next_states,
                            reserved_locations,
                            accepted_edges,
                            occupant_by_location,
                            selected_active,
                            action_assigned,
                            chain_visited,
                            allow_active_blocker_yield,
                            step_yield_stats);
                    if (displaced)
                    {
                        step_yield_stats.chain_successes += 1;
                        if (requester_critical)
                            step_yield_stats.critical_requester_successes += 1;
                        const bool record_corridor_for_probe =
                            !requester_info.opened_wait_priority ||
                            large_instance_has_active_requester_corridor(
                                env, candidate.agent_id);
                        record_large_instance_yield_conversion_probe(
                            env,
                            candidate.agent_id,
                            record_corridor_for_probe);
                        total_actionful +=
                            count_large_instance_yield_actions(step_yield_stats);
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                        blocked =
                            reserved_locations.find(candidate_next.location) !=
                                reserved_locations.end() ||
                            accepted_edges.find(reverse_edge) != accepted_edges.end();
                    }
                    else if (blocker_id >= 0 && can_try_local_yield)
                    {
                        step_yield_stats.chain_failures += 1;
                        if (try_large_instance_rotate_blocker_toward_escape(
                                blocker_id,
                                candidate.agent_id,
                                prev_state.location,
                                step,
                                env,
                                plan,
                                simulated_states,
                                next_states,
                                reserved_locations,
                                action_assigned,
                                local_reservation_targets,
                                step_yield_stats))
                        {
                            if (requester_critical)
                                step_yield_stats.critical_requester_successes += 1;
                            const bool record_corridor_for_probe =
                                !requester_info.opened_wait_priority ||
                                large_instance_has_active_requester_corridor(
                                    env, candidate.agent_id);
                            record_large_instance_yield_conversion_probe(
                                env,
                                candidate.agent_id,
                                record_corridor_for_probe);
                            record_large_instance_requester_frontier_reservations(
                                candidate.agent_id,
                                candidate_next.location,
                                step + 2,
                                env,
                                simulated_states,
                                local_reservation_targets,
                                step_yield_stats);
                            total_actionful +=
                                count_large_instance_yield_actions(step_yield_stats);
                        }
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                    }
                    else if (blocker_id >= 0)
                    {
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                    }
                }
                if (blocked &&
                    moved &&
                    opened_wait_guided_blocked_retry_enabled &&
                    opened_wait_guided_blocked_retry_budget > 0 &&
                    (opened_wait_guided_follow ||
                     opened_wait_priority ||
                     requester_corridor_blocked_retry_eligible) &&
                    prev_state.location != candidate.goal_location)
                {
                    opened_frontier_wait_guided_blocked_retry_attempts += 1;
                    if (requester_corridor_blocked_retry_eligible)
                    {
                        opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts +=
                            1;
                        if (active_requester_corridor_eta_ready)
                        {
                            opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts +=
                                1;
                        }
                    }
                    opened_wait_guided_blocked_retry_budget -= 1;
                    const LargeInstancePreferredStep retry_step =
                        choose_large_instance_guided_step(
                            prev_state, candidate.goal_location, env, true);
                    if (retry_step.has_target &&
                        retry_step.action != Action::W &&
                        retry_step.action != Action::FW)
                    {
                        action = retry_step.action;
                        intended_location = retry_step.target_location;
                        has_intended_location =
                            intended_location != prev_state.location;
                        candidate_next =
                            rollout_next_state_simple(prev_state, action, env);
                        blocked = false;
                        total_forward -= 1;
                        opened_frontier_wait_guided_actions += 1;
                        opened_frontier_wait_guided_blocked_retry_actions += 1;
                        if (requester_corridor_blocked_retry_eligible)
                        {
                            opened_frontier_wait_guided_blocked_retry_requester_corridor_actions +=
                                1;
                            if (active_requester_corridor_eta_ready)
                            {
                                opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions +=
                                    1;
                            }
                        }
                        if (opened_wait_guided_follow)
                            opened_frontier_wait_guided_follow_actions += 1;
                        used_opened_wait_guided_step = true;
                    }
                }
                if (blocked)
                {
                    action = Action::W;
                    candidate_next =
                        rollout_next_state_simple(prev_state, Action::W, env);
                    total_blocked_forward += 1;
                }
                else if (action == Action::FW)
                {
                    reserved_locations.erase(prev_state.location);
                    occupant_by_location.erase(prev_state.location);
                    reserved_locations.insert(candidate_next.location);
                    occupant_by_location[candidate_next.location] = candidate.agent_id;
                    accepted_edges.emplace(prev_state.location, candidate_next.location);
                }
            }

            if (action != Action::W)
            {
                total_actionful += 1;
                if (candidate.agent_id >= 0 &&
                    candidate.agent_id <
                        static_cast<int>(opened_wait_priority_agent.size()) &&
                    opened_wait_priority_agent[candidate.agent_id])
                {
                    opened_frontier_wait_actions += 1;
                }
                if (candidate.task_frontier_handoff ||
                    (task_frontier_continuation_enabled &&
                     large_instance_candidate_uses_simulated_task_frontier(
                         env, candidate, simulated_task_indices)))
                {
                    task_frontier_continuation_actions += 1;
                }
            }
            if (action != Action::W &&
                opened_wait_guided_follow_enabled &&
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(
                        opened_wait_guided_rollout_follow_agent.size()) &&
                used_opened_wait_guided_step)
            {
                opened_wait_guided_rollout_follow_agent[candidate.agent_id] = 1;
                record_large_instance_opened_wait_guided_follow(
                    env, candidate.agent_id, candidate.goal_location);
            }
            emit_large_instance_planner_agent_trace(
                env,
                candidate.agent_id,
                "planned_action",
                step,
                candidate.goal_location,
                &prev_state,
                action);
            plan.actions[candidate.agent_id][step] = action;
            next_states[candidate.agent_id] = candidate_next;
            action_assigned[candidate.agent_id] = 1;
        }

        simulated_states.swap(next_states);
        emit_large_instance_bounded_step_trace(
            env,
            step,
            simulated_states,
            plan.actions,
            action_assigned,
            total_actionful,
            total_forward,
            total_blocked_forward);
    }

    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_active_cap", active_cap);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_horizon", horizon);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_selected", total_selected);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_actionful", total_actionful);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_forward", total_forward);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_blocked_forward",
        total_blocked_forward);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_idle_pushes",
        total_yield_stats.pushes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_idle_rotations",
        total_yield_stats.rotations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_forced_local_moves",
        total_yield_stats.forced_moves);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_active_yields",
        total_yield_stats.active_yields);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_local_reservations",
        total_yield_stats.local_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_yield_chain_successes",
        total_yield_stats.chain_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_yield_chain_failures",
        total_yield_stats.chain_failures);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_attempts",
        total_yield_stats.pre_yield_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_successes",
        total_yield_stats.pre_yield_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_failures",
        total_yield_stats.pre_yield_failures);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_critical_requester_attempts",
        total_yield_stats.critical_requester_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_critical_requester_successes",
        total_yield_stats.critical_requester_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_yield_skips",
        total_yield_stats.noncritical_yield_skips);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_progress_gate_rejects",
        noncritical_local_yield_progress_gate_rejects);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_progress_fallback_uses",
        noncritical_local_yield_progress_fallback_uses);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_agents",
        total_yield_stats.requester_corridor_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_reservations",
        total_yield_stats.requester_corridor_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_agents",
        total_yield_stats.requester_corridor_contract_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_reservations",
        total_yield_stats.requester_corridor_contract_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_eta_ready_agents",
        total_yield_stats.requester_corridor_contract_eta_ready_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_deadend_agents",
        total_yield_stats.requester_corridor_contract_deadend_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_deferred",
        total_yield_stats.requester_corridor_contract_deferred);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_candidates",
        total_yield_stats.proactive_requester_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_corridors",
        total_yield_stats.proactive_requester_corridors);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_active_limit_skips",
        total_yield_stats.proactive_requester_active_limit_skips);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_task_frontier_simulated_advances",
        task_frontier_simulated_advances);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_task_frontier_continuation_actions",
        task_frontier_continuation_actions);
    if (task_frontier_continuation_assignment_guard_stats.enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_active_assignments",
            task_frontier_continuation_assignment_guard_stats
                .active_assignments);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_final_leg_assignments",
            task_frontier_continuation_assignment_guard_stats
                .final_leg_assignments);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_final_leg_pct",
            task_frontier_continuation_assignment_guard_stats.final_leg_pct);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_min_active_required",
            task_frontier_continuation_assignment_guard_stats
                .min_active_required);
        if (task_frontier_continuation_assignment_guard_stats
                .disabled_continuation)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_disabled");
        }
    }
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_agents",
        opened_wait_summary.agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_ready_agents",
        opened_wait_summary.ready_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_selected",
        opened_frontier_wait_selected);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_actions",
        opened_frontier_wait_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_actions",
        opened_frontier_wait_guided_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_deadend_actions",
        opened_frontier_wait_guided_deadend_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_follow_selected",
        opened_frontier_wait_guided_follow_selected);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_follow_actions",
        opened_frontier_wait_guided_follow_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_attempts",
        opened_frontier_wait_guided_blocked_retry_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_actions",
        opened_frontier_wait_guided_blocked_retry_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_actions",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions);
    external_planner_diagnostics_accumulator.huge_bounded_invocations += 1;
    external_planner_diagnostics_accumulator.huge_bounded_selected += total_selected;
    external_planner_diagnostics_accumulator.huge_bounded_actionful += total_actionful;
    external_planner_diagnostics_accumulator.huge_bounded_forward += total_forward;
    external_planner_diagnostics_accumulator.huge_bounded_blocked_forward +=
        total_blocked_forward;
    external_planner_diagnostics_accumulator.huge_bounded_idle_pushes +=
        total_yield_stats.pushes;
    external_planner_diagnostics_accumulator.huge_bounded_idle_rotations +=
        total_yield_stats.rotations;
    external_planner_diagnostics_accumulator.huge_bounded_forced_local_moves +=
        total_yield_stats.forced_moves;
    external_planner_diagnostics_accumulator.huge_bounded_active_yields +=
        total_yield_stats.active_yields;
    external_planner_diagnostics_accumulator.huge_bounded_local_reservations +=
        total_yield_stats.local_reservations;
    external_planner_diagnostics_accumulator.huge_bounded_yield_chain_successes +=
        total_yield_stats.chain_successes;
    external_planner_diagnostics_accumulator.huge_bounded_yield_chain_failures +=
        total_yield_stats.chain_failures;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_attempts +=
        total_yield_stats.pre_yield_attempts;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_successes +=
        total_yield_stats.pre_yield_successes;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_failures +=
        total_yield_stats.pre_yield_failures;
    external_planner_diagnostics_accumulator.huge_bounded_critical_requester_attempts +=
        total_yield_stats.critical_requester_attempts;
    external_planner_diagnostics_accumulator.huge_bounded_critical_requester_successes +=
        total_yield_stats.critical_requester_successes;
    external_planner_diagnostics_accumulator.huge_bounded_noncritical_yield_skips +=
        total_yield_stats.noncritical_yield_skips;
    external_planner_diagnostics_accumulator
        .huge_bounded_noncritical_progress_gate_rejects +=
        noncritical_local_yield_progress_gate_rejects;
    external_planner_diagnostics_accumulator
        .huge_bounded_noncritical_progress_fallback_uses +=
        noncritical_local_yield_progress_fallback_uses;
    external_planner_diagnostics_accumulator.huge_bounded_requester_corridor_agents +=
        total_yield_stats.requester_corridor_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_reservations +=
        total_yield_stats.requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_agents +=
        total_yield_stats.requester_corridor_contract_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_reservations +=
        total_yield_stats.requester_corridor_contract_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_eta_ready_agents +=
        total_yield_stats.requester_corridor_contract_eta_ready_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_deadend_agents +=
        total_yield_stats.requester_corridor_contract_deadend_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_deferred +=
        total_yield_stats.requester_corridor_contract_deferred;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_candidates +=
        total_yield_stats.proactive_requester_candidates;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_corridors +=
        total_yield_stats.proactive_requester_corridors;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_active_limit_skips +=
        total_yield_stats.proactive_requester_active_limit_skips;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_simulated_advances +=
        task_frontier_simulated_advances;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_continuation_actions +=
        task_frontier_continuation_actions;
    if (task_frontier_continuation_assignment_guard_stats.enabled)
    {
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_checks += 1;
        if (task_frontier_continuation_assignment_guard_stats
                .disabled_continuation)
        {
            external_planner_diagnostics_accumulator
                .huge_bounded_task_frontier_continuation_guard_disabled += 1;
        }
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_active_assignment_sum +=
            task_frontier_continuation_assignment_guard_stats
                .active_assignments;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_final_leg_assignment_sum +=
            task_frontier_continuation_assignment_guard_stats
                .final_leg_assignments;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_final_leg_pct_sum +=
            task_frontier_continuation_assignment_guard_stats.final_leg_pct;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_min_active_required_max =
            std::max<std::int64_t>(
                external_planner_diagnostics_accumulator
                    .huge_bounded_task_frontier_continuation_guard_min_active_required_max,
                task_frontier_continuation_assignment_guard_stats
                    .min_active_required);
    }
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_agents +=
        opened_wait_summary.agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_ready_agents +=
        opened_wait_summary.ready_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_selected +=
        opened_frontier_wait_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_actions +=
        opened_frontier_wait_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_actions +=
        opened_frontier_wait_guided_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_deadend_actions +=
        opened_frontier_wait_guided_deadend_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_follow_selected +=
        opened_frontier_wait_guided_follow_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_follow_actions +=
        opened_frontier_wait_guided_follow_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_attempts +=
        opened_frontier_wait_guided_blocked_retry_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_actions +=
        opened_frontier_wait_guided_blocked_retry_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_actions +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions;
    external_planner_diagnostics_accumulator.huge_bounded_yield_success_pending =
        static_cast<std::int64_t>(large_instance_yield_conversion_probes.size());
    const bool quality_rejected =
        huge_instance_bounded_plan_rejected_by_quality(
            total_selected,
            total_actionful,
            total_forward,
            total_blocked_forward);
    emit_large_instance_bounded_plan_trace(
        env,
        plan.actions,
        total_selected,
        total_actionful,
        total_forward,
        total_blocked_forward,
        quality_rejected);
    if (quality_rejected)
    {
        last_huge_instance_bounded_quality_rejected = true;
        external_planner_diagnostics_accumulator.huge_bounded_quality_rejected += 1;
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_bounded_quality_rejected");
        return false;
    }
    return true;
}
