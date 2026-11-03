#include "combined_track_planner_huge_instance_route.hpp"

#include "combined_track_iron_architecture.hpp"

State rollout_next_state_simple(
    const State& state,
    Action action,
    const SharedEnvironment& env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env.cols;
    else if (state.orientation == 2)
        delta = -1;
    else if (state.orientation == 3)
        delta = -env.cols;

    const int next_location = state.location + delta;
    if (next_location >= 0 &&
        next_location < static_cast<int>(env.map.size()) &&
        DefaultPlanner::validateMove(state.location, next_location, &env))
    {
        next.location = next_location;
    }
    return next;
}

bool try_forward_next_location(
    const SharedEnvironment& env,
    const State& state,
    int& next_location)
{
    if (state.location < 0 ||
        state.location >= static_cast<int>(env.map.size()) ||
        state.orientation < 0 ||
        state.orientation >= 4)
    {
        return false;
    }

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env.cols;
    else if (state.orientation == 2)
        delta = -1;
    else if (state.orientation == 3)
        delta = -env.cols;

    next_location = state.location + delta;
    return next_location >= 0 &&
           next_location < static_cast<int>(env.map.size()) &&
           next_location != state.location &&
           DefaultPlanner::validateMove(state.location, next_location, &env);
}

int sanitize_invalid_forward_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    const int agent_count =
        std::min<int>(env.num_of_agents, static_cast<int>(actions.size()));
    int sanitized = 0;
    for (int agent = 0; agent < agent_count; ++agent)
    {
        if (agent >= static_cast<int>(env.curr_states.size()))
            break;

        State simulated_state = env.curr_states[agent];
        for (Action& action : actions[agent])
        {
            if (action == Action::FW)
            {
                int next_location = -1;
                if (!try_forward_next_location(env, simulated_state, next_location))
                {
                    action = Action::W;
                    sanitized += 1;
                    simulated_state = rollout_next_state_simple(
                        simulated_state, Action::W, env);
                    continue;
                }
            }
            simulated_state = rollout_next_state_simple(simulated_state, action, env);
        }
    }
    return sanitized;
}

bool try_resolve_action_for_next_location(
    const State& prev_state,
    int next_location,
    const SharedEnvironment& env,
    Action& action)
{
    if (prev_state.location == next_location)
    {
        action = Action::W;
        return true;
    }

    if (next_location < 0 || next_location >= static_cast<int>(env.map.size()) ||
        !DefaultPlanner::validateMove(prev_state.location, next_location, &env))
    {
        return false;
    }

    const int diff = next_location - prev_state.location;
    int target_orientation = -1;
    if (diff == 1)
        target_orientation = 0;
    else if (diff == env.cols)
        target_orientation = 1;
    else if (diff == -1)
        target_orientation = 2;
    else if (diff == -env.cols)
        target_orientation = 3;
    else
        return false;

    if (target_orientation == prev_state.orientation)
    {
        action = Action::FW;
        return true;
    }
    if (target_orientation == (prev_state.orientation + 1) % 4)
    {
        action = Action::CR;
        return true;
    }
    if (target_orientation == (prev_state.orientation + 3) % 4)
    {
        action = Action::CCR;
        return true;
    }
    if (target_orientation == (prev_state.orientation + 2) % 4)
    {
        action = Action::CR;
        return true;
    }
    return false;
}

int large_instance_manhattan_distance(
    const SharedEnvironment& env,
    int lhs,
    int rhs)
{
    if (env.cols <= 0 || lhs < 0 || rhs < 0 ||
        lhs >= static_cast<int>(env.map.size()) ||
        rhs >= static_cast<int>(env.map.size()))
    {
        return std::numeric_limits<int>::max() / 4;
    }
    const int lhs_row = lhs / env.cols;
    const int lhs_col = lhs % env.cols;
    const int rhs_row = rhs / env.cols;
    const int rhs_col = rhs % env.cols;
    return std::abs(lhs_row - rhs_row) + std::abs(lhs_col - rhs_col);
}

std::uint64_t large_instance_exact_eta_key(int from_location, int target_location)
{
    return (static_cast<std::uint64_t>(
                static_cast<std::uint32_t>(from_location))
            << 32) ^
           static_cast<std::uint64_t>(
               static_cast<std::uint32_t>(target_location));
}

int large_instance_exact_eta_distance_cells(
    const SharedEnvironment& env,
    int from_location,
    int target_location,
    int manhattan_distance)
{
    if (!huge_instance_requester_exact_eta_enabled() ||
        from_location == target_location)
    {
        return manhattan_distance;
    }
    if (manhattan_distance >
        huge_instance_requester_exact_eta_max_manhattan())
    {
        return manhattan_distance;
    }
    if (env.cols <= 0 ||
        from_location < 0 ||
        target_location < 0 ||
        from_location >= static_cast<int>(env.map.size()) ||
        target_location >= static_cast<int>(env.map.size()) ||
        env.map[from_location] != 0 ||
        env.map[target_location] != 0)
    {
        return std::numeric_limits<int>::max() / 4;
    }

    if (large_instance_exact_eta_cache_map_size !=
        static_cast<int>(env.map.size()))
    {
        large_instance_exact_eta_cache.clear();
        large_instance_exact_eta_cache_map_size =
            static_cast<int>(env.map.size());
    }

    const std::uint64_t key =
        large_instance_exact_eta_key(from_location, target_location);
    const auto cached = large_instance_exact_eta_cache.find(key);
    if (cached != large_instance_exact_eta_cache.end())
        return cached->second;

    const int max_expansions =
        huge_instance_requester_exact_eta_max_expansions();
    if (max_expansions <= 0)
        return manhattan_distance;

    auto remember = [&](int value) {
        const int cache_limit = huge_instance_requester_exact_eta_cache_limit();
        if (cache_limit > 0 &&
            static_cast<int>(large_instance_exact_eta_cache.size()) >=
                cache_limit)
        {
            large_instance_exact_eta_cache.clear();
        }
        if (cache_limit > 0)
            large_instance_exact_eta_cache[key] = value;
        return value;
    };

    using QueueItem = std::pair<int, int>;
    std::priority_queue<
        QueueItem,
        std::vector<QueueItem>,
        std::greater<QueueItem>>
        open;
    std::unordered_map<int, int> best_g;
    best_g.reserve(1024);
    best_g[from_location] = 0;
    open.emplace(manhattan_distance, from_location);

    int expansions = 0;
    auto capped_frontier_lower_bound = [&]() {
        while (!open.empty())
        {
            const auto [estimated_total, location] = open.top();
            const auto g_it = best_g.find(location);
            if (g_it != best_g.end())
            {
                const int current_h =
                    large_instance_manhattan_distance(
                        env, location, target_location);
                if (estimated_total == g_it->second + current_h)
                {
                    return std::max(manhattan_distance, estimated_total);
                }
            }
            open.pop();
        }
        return std::numeric_limits<int>::max() / 4;
    };

    while (!open.empty() && expansions < max_expansions)
    {
        const auto [estimated_total, location] = open.top();
        open.pop();
        const auto g_it = best_g.find(location);
        if (g_it == best_g.end())
            continue;
        const int current_g = g_it->second;
        const int current_h =
            large_instance_manhattan_distance(env, location, target_location);
        if (estimated_total != current_g + current_h)
            continue;
        if (location == target_location)
            return remember(current_g);

        expansions += 1;
        const int row = location / env.cols;
        const int col = location % env.cols;
        const int neighbors[4] = {
            row > 0 ? location - env.cols : -1,
            row + 1 < env.rows ? location + env.cols : -1,
            col > 0 ? location - 1 : -1,
            col + 1 < env.cols ? location + 1 : -1,
        };
        for (int next : neighbors)
        {
            if (next < 0 ||
                next >= static_cast<int>(env.map.size()) ||
                env.map[next] != 0)
            {
                continue;
            }
            const int next_g = current_g + 1;
            const auto next_it = best_g.find(next);
            if (next_it != best_g.end() && next_it->second <= next_g)
                continue;
            best_g[next] = next_g;
            const int next_h =
                large_instance_manhattan_distance(env, next, target_location);
            open.emplace(next_g + next_h, next);
        }
    }

    if (!open.empty())
        return remember(capped_frontier_lower_bound());

    return remember(std::numeric_limits<int>::max() / 4);
}

int large_instance_manhattan_eta_ticks(
    const SharedEnvironment& env,
    int from_location,
    int target_location)
{
    const int distance =
        large_instance_manhattan_distance(env, from_location, target_location);
    if (distance >= std::numeric_limits<int>::max() / 8)
        return std::numeric_limits<int>::max() / 4;
    return distance * std::max(1, env.max_counter);
}

int large_instance_exact_requester_eta_ticks(
    const SharedEnvironment& env,
    int from_location,
    int target_location)
{
    const int distance =
        large_instance_manhattan_distance(env, from_location, target_location);
    if (distance >= std::numeric_limits<int>::max() / 8)
        return std::numeric_limits<int>::max() / 4;
    const int exact_distance =
        large_instance_exact_eta_distance_cells(
            env, from_location, target_location, distance);
    if (exact_distance >= std::numeric_limits<int>::max() / 8)
        return std::numeric_limits<int>::max() / 4;
    return exact_distance * std::max(1, env.max_counter);
}

int large_instance_min_eta_ticks(
    const SharedEnvironment& env,
    int from_location,
    int target_location)
{
    return large_instance_manhattan_eta_ticks(env, from_location, target_location);
}

bool large_instance_valid_location(
    const SharedEnvironment& env,
    int location)
{
    return location >= 0 && location < static_cast<int>(env.map.size());
}

const State& large_instance_requester_eta_state(
    const SharedEnvironment& env,
    int agent_id,
    const State& fallback_state)
{
    if (agent_id >= 0 &&
        agent_id < static_cast<int>(env.system_states.size()) &&
        large_instance_valid_location(env, env.system_states[agent_id].location))
    {
        return env.system_states[agent_id];
    }
    return fallback_state;
}

int large_instance_requester_eta_location(
    const SharedEnvironment& env,
    int agent_id)
{
    if (agent_id >= 0 &&
        agent_id < static_cast<int>(env.system_states.size()) &&
        large_instance_valid_location(env, env.system_states[agent_id].location))
    {
        return env.system_states[agent_id].location;
    }
    if (agent_id >= 0 &&
        agent_id < static_cast<int>(env.curr_states.size()) &&
        large_instance_valid_location(env, env.curr_states[agent_id].location))
    {
        return env.curr_states[agent_id].location;
    }
    return -1;
}

bool large_instance_agent_goal(
    const SharedEnvironment& env,
    int agent_id,
    int& goal_location)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.goal_locations.size()) ||
        env.goal_locations[agent_id].empty())
    {
        return false;
    }
    goal_location = env.goal_locations[agent_id].front().first;
    return true;
}

bool large_instance_has_active_requester_corridor(
    const SharedEnvironment& env,
    int agent_id,
    int task_id = -1,
    int task_index = -1)
{
    const auto corridor_it = large_instance_requester_corridors.find(agent_id);
    if (corridor_it == large_instance_requester_corridors.end())
        return false;

    const LargeInstanceRequesterCorridor& corridor = corridor_it->second;
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (corridor.expire_timestep < now)
        return false;
    if (task_id >= 0 && corridor.task_id != task_id)
        return false;
    if (task_index >= 0 && corridor.task_index != task_index)
        return false;
    return true;
}

bool large_instance_requester_corridor_eta_due(
    const SharedEnvironment& env,
    int agent_id)
{
    if (!large_instance_has_active_requester_corridor(env, agent_id))
        return false;

    const auto corridor_it = large_instance_requester_corridors.find(agent_id);
    if (corridor_it == large_instance_requester_corridors.end())
        return false;

    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    return now >= corridor_it->second.eta_due_timestep;
}

bool large_instance_requester_corridor_eta_overdue(
    const SharedEnvironment& env,
    int agent_id)
{
    if (!large_instance_has_active_requester_corridor(env, agent_id))
        return false;

    const auto corridor_it = large_instance_requester_corridors.find(agent_id);
    if (corridor_it == large_instance_requester_corridors.end())
        return false;

    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    return now >
           corridor_it->second.eta_due_timestep +
               huge_instance_requester_reachable_window_ticks();
}

bool large_instance_requester_corridor_eta_near(
    const SharedEnvironment& env,
    int agent_id,
    const State& state)
{
    if (!large_instance_has_active_requester_corridor(env, agent_id))
        return false;

    const auto corridor_it = large_instance_requester_corridors.find(agent_id);
    if (corridor_it == large_instance_requester_corridors.end())
        return false;

    const LargeInstanceRequesterCorridor& corridor = corridor_it->second;
    const State& eta_state =
        large_instance_requester_eta_state(env, agent_id, state);
    return large_instance_exact_requester_eta_ticks(
               env, eta_state.location, corridor.target_location) <=
           huge_instance_requester_reachable_window_ticks() +
               huge_instance_requester_reachable_probe_margin_ticks();
}

bool large_instance_opened_wait_local_yield_ready(
    const SharedEnvironment& env,
    int agent_id,
    const State& state,
    const LargeInstanceTaskFrontierInfo& info)
{
    if (!huge_instance_task_frontier_opened_wait_local_yield_enabled() ||
        !info.opened_wait_priority ||
        info.next_location < 0)
    {
        return false;
    }

    if (large_instance_has_active_requester_corridor(env, agent_id) &&
        (large_instance_requester_corridor_eta_due(env, agent_id) ||
         large_instance_requester_corridor_eta_near(env, agent_id, state)))
    {
        return true;
    }

    const State& eta_state =
        large_instance_requester_eta_state(env, agent_id, state);
    const int min_eta_ticks =
        large_instance_exact_requester_eta_ticks(
            env, eta_state.location, info.next_location);
    return min_eta_ticks <=
           huge_instance_task_frontier_opened_wait_local_yield_max_eta_ticks();
}

int large_instance_requester_corridor_chain_depth_for_state(
    const SharedEnvironment& env,
    int agent_id,
    const State& state,
    int default_chain_depth)
{
    if (!large_instance_has_active_requester_corridor(env, agent_id))
        return default_chain_depth;

    const int corridor_depth = huge_instance_requester_corridor_chain_depth();
    const bool eta_ready =
        large_instance_requester_corridor_eta_due(env, agent_id) ||
        large_instance_requester_corridor_eta_near(env, agent_id, state);
    if (!eta_ready)
    {
        if (huge_instance_requester_corridor_contract_enabled())
        {
            const LargeInstanceTaskFrontierInfo info =
                large_instance_task_frontier_info(env, agent_id, state);
            const bool deadend_ready =
                info.assigned &&
                info.final_leg &&
                info.distance_to_next <=
                    huge_instance_task_frontier_deadend_guided_max_distance();
            if (!deadend_ready)
                return default_chain_depth;
        }
        return corridor_depth;
    }

    return std::max(corridor_depth, huge_instance_requester_ready_chain_depth());
}

int large_instance_agent_staged_nonwait_count(
    const SharedEnvironment& env,
    int agent_id,
    int stop_after = std::numeric_limits<int>::max())
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.staged_actions.size()))
    {
        return 0;
    }

    int staged_nonwait = 0;
    for (Action action : env.staged_actions[agent_id])
    {
        if (action != Action::W && action != Action::NA)
        {
            staged_nonwait += 1;
            if (staged_nonwait > stop_after)
                break;
        }
    }
    return staged_nonwait;
}

bool large_instance_agent_staged_nonwait_at_most(
    const SharedEnvironment& env,
    int agent_id,
    int max_staged_nonwait)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.staged_actions.size()))
    {
        return true;
    }

    const int staged_nonwait =
        large_instance_agent_staged_nonwait_count(
            env, agent_id, max_staged_nonwait);
    return staged_nonwait <= max_staged_nonwait;
}

bool large_instance_agent_staged_actions_empty(
    const SharedEnvironment& env,
    int agent_id)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.staged_actions.size()))
    {
        return true;
    }

    return env.staged_actions[agent_id].empty();
}

int large_instance_opened_frontier_wait_age(
    const SharedEnvironment& env,
    int agent_id,
    int task_id,
    int task_index,
    int target_location)
{
    const auto wait_it = large_instance_opened_frontier_waits.find(agent_id);
    if (wait_it == large_instance_opened_frontier_waits.end())
        return -1;

    const LargeInstanceOpenedFrontierWait& wait = wait_it->second;
    if (wait.task_id != task_id ||
        wait.task_index != task_index ||
        wait.target_location != target_location)
    {
        return -1;
    }

    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    return std::max(0, now - wait.first_empty_timestep);
}

bool large_instance_opened_wait_guided_follow_active_for(
    const SharedEnvironment& env,
    int agent_id,
    int task_id,
    int task_index,
    int target_location,
    int distance_to_next)
{
    if (!huge_instance_task_frontier_opened_wait_guided_escape_enabled() ||
        !huge_instance_task_frontier_opened_wait_guided_follow_enabled())
        return false;
    const auto follow_it =
        large_instance_opened_wait_guided_follows.find(agent_id);
    if (follow_it == large_instance_opened_wait_guided_follows.end())
        return false;

    const LargeInstanceOpenedWaitGuidedFollow& follow = follow_it->second;
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (follow.expire_timestep < now ||
        follow.task_id != task_id ||
        follow.task_index != task_index ||
        follow.target_location != target_location)
    {
        return false;
    }
    return distance_to_next <=
           huge_instance_task_frontier_opened_wait_guided_follow_max_distance();
}

void refresh_large_instance_opened_wait_guided_follows(
    const SharedEnvironment& env)
{
    if (!huge_instance_task_frontier_opened_wait_guided_follow_enabled())
    {
        large_instance_opened_wait_guided_follows.clear();
        return;
    }
    if (large_instance_opened_wait_guided_follows.empty())
        return;

    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    for (auto it = large_instance_opened_wait_guided_follows.begin();
         it != large_instance_opened_wait_guided_follows.end();)
    {
        const int agent_id = it->first;
        const LargeInstanceOpenedWaitGuidedFollow& follow = it->second;
        bool erase = follow.expire_timestep < now ||
                     agent_id < 0 ||
                     agent_id >= static_cast<int>(env.curr_task_schedule.size());
        if (!erase)
        {
            const int task_id = env.curr_task_schedule[agent_id];
            const auto task_it = env.task_pool.find(task_id);
            erase =
                task_id < 0 ||
                task_it == env.task_pool.end() ||
                task_it->second.idx_next_loc != follow.task_index ||
                follow.task_index < 0 ||
                follow.task_index >=
                    static_cast<int>(task_it->second.locations.size()) ||
                task_it->second.locations[follow.task_index] !=
                    follow.target_location;
        }

        if (erase)
            it = large_instance_opened_wait_guided_follows.erase(it);
        else
            ++it;
    }
}

bool large_instance_opened_wait_guided_follow_can_start(
    const SharedEnvironment& env,
    int agent_id)
{
    if (!huge_instance_task_frontier_opened_wait_guided_follow_enabled())
        return false;

    if (large_instance_opened_wait_guided_follows.find(agent_id) !=
        large_instance_opened_wait_guided_follows.end())
    {
        return true;
    }

    const int active_cap =
        huge_instance_task_frontier_opened_wait_guided_follow_active_cap();
    if (active_cap <= 0)
        return false;

    int active = 0;
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    for (const auto& [_, follow] : large_instance_opened_wait_guided_follows)
    {
        if (follow.expire_timestep >= now)
            active += 1;
    }
    return active < active_cap;
}

void record_large_instance_opened_wait_guided_follow(
    const SharedEnvironment& env,
    int agent_id,
    int target_location)
{
    if (!huge_instance_task_frontier_opened_wait_guided_escape_enabled() ||
        !huge_instance_task_frontier_opened_wait_guided_follow_enabled() ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return;
    }

    const int task_id = env.curr_task_schedule[agent_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return;

    const Task& task = task_it->second;
    if (task.idx_next_loc <= 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
        task.locations[task.idx_next_loc] != target_location)
    {
        return;
    }

    if (!large_instance_opened_wait_guided_follow_can_start(env, agent_id))
        return;

    if (!huge_instance_task_frontier_opened_wait_guided_follow_refresh_enabled() &&
        large_instance_opened_wait_guided_follows.find(agent_id) !=
            large_instance_opened_wait_guided_follows.end())
    {
        return;
    }

    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    large_instance_opened_wait_guided_follows[agent_id] = {
        task_id,
        task.idx_next_loc,
        target_location,
        now + huge_instance_task_frontier_opened_wait_guided_follow_ttl()};
}

int large_instance_opened_wait_priority_max_distance_for_env(
    const SharedEnvironment& env)
{
    int value = huge_instance_task_frontier_opened_wait_priority_max_distance();
    if (!huge_instance_iron_harvest_profile_active() ||
        !env_flag_enabled("LORR_IRON_OPENED_WAIT_LATE_DISTANCE_ENABLE", false))
    {
        return value;
    }

    int start_timestep = 1000;
    env_override_int(
        "LORR_IRON_OPENED_WAIT_LATE_DISTANCE_START_TIMESTEP",
        start_timestep);
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (now < start_timestep)
        return value;

    int late_value = 128;
    env_override_int(
        "LORR_IRON_OPENED_WAIT_LATE_DISTANCE_MAX_DISTANCE",
        late_value);
    return std::max(value, std::min(4096, late_value));
}

int large_instance_opened_wait_priority_max_distance_for_candidate(
    const SharedEnvironment& env,
    bool final_leg,
    int opened_wait_age)
{
    const int base_value =
        large_instance_opened_wait_priority_max_distance_for_env(env);
    if (!huge_instance_iron_harvest_profile_active() ||
        !env_flag_enabled(
            "LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_ENABLE", false))
    {
        return base_value;
    }

    if (!final_leg)
        return base_value;

    int start_timestep = 1000;
    env_override_int(
        "LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_START_TIMESTEP",
        start_timestep);
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (now < start_timestep)
        return base_value;

    int min_wait_age = 10;
    env_override_int(
        "LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_MIN_WAIT_AGE",
        min_wait_age);
    min_wait_age = std::max(0, std::min(512, min_wait_age));
    if (opened_wait_age < min_wait_age)
        return base_value;

    int late_value = 128;
    env_override_int(
        "LORR_IRON_OPENED_WAIT_LATE_FINAL_LEG_DISTANCE_MAX_DISTANCE",
        late_value);
    return std::max(base_value, std::min(4096, late_value));
}

LargeInstanceTaskFrontierInfo large_instance_task_frontier_info(
    const SharedEnvironment& env,
    int agent_id,
    const State& state)
{
    LargeInstanceTaskFrontierInfo info;
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return info;
    }

    const int task_id = env.curr_task_schedule[agent_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return info;

    const Task& task = task_it->second;
    if (task.locations.empty() ||
        task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return info;
    }

    info.assigned = true;
    info.task_id = task_id;
    info.next_index = task.idx_next_loc;
    info.task_size = static_cast<int>(task.locations.size());
    info.next_location = task.locations[task.idx_next_loc];
    info.distance_to_next =
        large_instance_manhattan_distance(env, state.location, info.next_location);
    info.final_leg = task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
    info.close_to_next =
        info.distance_to_next <= huge_instance_task_frontier_close_distance();
    const bool final_leg_within_local_repair =
        info.final_leg &&
        info.distance_to_next <= huge_instance_task_frontier_final_distance();
    const State& eta_state =
        large_instance_requester_eta_state(env, agent_id, state);
    const int final_leg_eta_ticks =
        final_leg_within_local_repair
            ? large_instance_min_eta_ticks(
                  env, eta_state.location, info.next_location)
            : std::numeric_limits<int>::max() / 4;
    const int final_leg_local_yield_eta_limit =
        huge_instance_task_frontier_final_local_yield_eta_ticks();
    const bool final_leg_local_yield_ready =
        final_leg_within_local_repair &&
        (final_leg_local_yield_eta_limit < 0 ||
         final_leg_eta_ticks <= final_leg_local_yield_eta_limit);
    const bool active_corridor =
        large_instance_has_active_requester_corridor(
            env, agent_id, task_id, task.idx_next_loc);
    bool active_corridor_eta_ready = false;
    bool active_corridor_deadend_ready = false;
    if (active_corridor)
    {
        active_corridor_eta_ready =
            large_instance_requester_corridor_eta_due(env, agent_id) ||
            large_instance_requester_corridor_eta_near(env, agent_id, state);
        active_corridor_deadend_ready =
            info.final_leg &&
            info.distance_to_next <=
                huge_instance_task_frontier_deadend_guided_max_distance();
    }
    const bool active_corridor_contract_ready =
        active_corridor &&
        (!huge_instance_requester_corridor_contract_enabled() ||
         active_corridor_eta_ready ||
         active_corridor_deadend_ready);
    const bool opened_idle_frontier =
        huge_instance_task_frontier_idle_critical_enabled() &&
        task.idx_next_loc > 0 &&
        info.distance_to_next <=
            huge_instance_task_frontier_idle_critical_distance() &&
        large_instance_agent_staged_nonwait_at_most(
            env,
            agent_id,
            huge_instance_task_frontier_idle_critical_max_staged_nonwait());
    const int opened_staged_priority_max_staged =
        huge_instance_task_frontier_opened_staged_priority_max_staged_nonwait();
    const int opened_staged_priority_max_distance =
        huge_instance_task_frontier_opened_staged_priority_max_distance();
    const int opened_staged_nonwait =
        huge_instance_task_frontier_opened_staged_priority_enabled()
            ? large_instance_agent_staged_nonwait_count(
                  env, agent_id, opened_staged_priority_max_staged)
            : opened_staged_priority_max_staged + 1;
    const bool opened_staged_frontier =
        huge_instance_task_frontier_opened_staged_priority_enabled() &&
        task.idx_next_loc > 0 &&
        info.final_leg &&
        info.distance_to_next <= opened_staged_priority_max_distance &&
        opened_staged_nonwait <= opened_staged_priority_max_staged;
    const int opened_wait_age =
        huge_instance_task_frontier_opened_wait_priority_enabled()
            ? large_instance_opened_frontier_wait_age(
                  env,
                  agent_id,
                  task_id,
                  task.idx_next_loc,
                  info.next_location)
            : -1;
    const int opened_wait_threshold =
        huge_instance_task_frontier_opened_wait_priority_threshold_ticks();
    const int opened_wait_max_distance =
        large_instance_opened_wait_priority_max_distance_for_candidate(
            env,
            info.final_leg,
            opened_wait_age);
    const bool opened_wait_frontier =
        opened_wait_age >= opened_wait_threshold &&
        task.idx_next_loc > 0 &&
        info.distance_to_next <= opened_wait_max_distance;
    info.opened_wait_priority = opened_wait_frontier;
    info.opened_wait_guided_follow =
        large_instance_opened_wait_guided_follow_active_for(
            env,
            agent_id,
            task_id,
            task.idx_next_loc,
            info.next_location,
            info.distance_to_next) &&
        (!huge_instance_task_frontier_opened_wait_guided_follow_require_priority() ||
         opened_wait_frontier);
    info.critical = info.close_to_next || final_leg_local_yield_ready ||
                    active_corridor_contract_ready || opened_idle_frontier ||
                    info.opened_wait_guided_follow;

    if (info.assigned)
        info.priority_score += 100;
    if (task.idx_next_loc > 0)
        info.priority_score += 120;
    if (opened_idle_frontier)
    {
        info.priority_score += 1400;
        info.priority_score +=
            4 * (huge_instance_task_frontier_idle_critical_distance() + 1 -
                 std::min(
                     huge_instance_task_frontier_idle_critical_distance() + 1,
                     std::max(0, info.distance_to_next)));
    }
    if (opened_staged_frontier)
    {
        info.priority_score += 900;
        info.priority_score +=
            80 * (opened_staged_priority_max_staged + 1 -
                  std::min(
                      opened_staged_priority_max_staged + 1,
                      std::max(0, opened_staged_nonwait)));
        info.priority_score +=
            (opened_staged_priority_max_distance + 1 -
             std::min(
                 opened_staged_priority_max_distance + 1,
                 std::max(0, info.distance_to_next))) /
            16;
    }
    if (opened_wait_frontier)
    {
        const int capped_age =
            std::min(
                huge_instance_task_frontier_opened_wait_priority_max_age_ticks(),
                std::max(0, opened_wait_age));
        const int effective_age =
            std::max(0, capped_age - opened_wait_threshold);
        info.priority_score +=
            huge_instance_task_frontier_opened_wait_priority_base();
        info.priority_score +=
            huge_instance_task_frontier_opened_wait_priority_per_tick() *
            effective_age;
        info.priority_score +=
            (opened_wait_max_distance + 1 -
             std::min(
                 opened_wait_max_distance + 1,
                 std::max(0, info.distance_to_next))) /
            16;
    }
    if (info.opened_wait_guided_follow)
    {
        info.priority_score += 2200;
        info.priority_score +=
            (huge_instance_task_frontier_opened_wait_guided_follow_max_distance() +
             1 -
             std::min(
                 huge_instance_task_frontier_opened_wait_guided_follow_max_distance() +
                     1,
                 std::max(0, info.distance_to_next))) /
            8;
    }
    if (final_leg_within_local_repair)
    {
        info.priority_score += 500;
        info.priority_score +=
            6 * (huge_instance_task_frontier_final_distance() + 1 -
                 std::min(
                     huge_instance_task_frontier_final_distance() + 1,
                     std::max(0, info.distance_to_next)));
    }
    if (active_corridor_contract_ready)
    {
        info.priority_score += 900;
        if (large_instance_requester_corridor_eta_overdue(env, agent_id))
        {
            info.priority_score += 4000;
        }
        else if (large_instance_requester_corridor_eta_due(env, agent_id))
        {
            info.priority_score += 2500;
        }
        else if (active_corridor_eta_ready)
        {
            info.priority_score += 1800;
        }
        if (active_corridor_deadend_ready)
            info.priority_score += 1400;
    }
    if (info.close_to_next)
    {
        info.priority_score +=
            20 * (huge_instance_task_frontier_close_distance() + 1 -
                  std::min(
                      huge_instance_task_frontier_close_distance() + 1,
                      std::max(0, info.distance_to_next)));
    }
    return info;
}

bool large_instance_requester_is_task_critical(
    const SharedEnvironment& env,
    int requester_id,
    const std::vector<State>& simulated_states,
    LargeInstanceTaskFrontierInfo* out_info = nullptr)
{
    LargeInstanceTaskFrontierInfo info;
    if (requester_id >= 0 &&
        requester_id < static_cast<int>(simulated_states.size()))
    {
        info = large_instance_task_frontier_info(
            env, requester_id, simulated_states[requester_id]);
    }
    if (out_info != nullptr)
        *out_info = info;
    return info.critical;
}

bool large_instance_location_on_manhattan_corridor(
    const SharedEnvironment& env,
    int start,
    int goal,
    int location,
    int slack)
{
    const int direct = large_instance_manhattan_distance(env, start, goal);
    const int via =
        large_instance_manhattan_distance(env, start, location) +
        large_instance_manhattan_distance(env, location, goal);
    if (direct >= std::numeric_limits<int>::max() / 8 ||
        via >= std::numeric_limits<int>::max() / 8)
    {
        return false;
    }
    return via <= direct + std::max(0, slack);
}

int large_instance_open_neighbor_count(
    const SharedEnvironment& env,
    int location,
    const std::set<int>& reserved_locations)
{
    if (location < 0 || location >= static_cast<int>(env.map.size()))
        return 0;

    int open_neighbors = 0;
    const int deltas[4] = {1, env.cols, -1, -env.cols};
    for (int delta : deltas)
    {
        const int next_location = location + delta;
        if (next_location >= 0 &&
            next_location < static_cast<int>(env.map.size()) &&
            reserved_locations.find(next_location) == reserved_locations.end() &&
            DefaultPlanner::validateMove(location, next_location, &env))
        {
            open_neighbors += 1;
        }
    }
    return open_neighbors;
}

int score_large_instance_escape_location(
    const SharedEnvironment& env,
    const State& blocker_state,
    int avoid_location,
    int escape_location,
    const std::set<int>& reserved_locations,
    int blocker_goal_location,
    const LargeInstanceTaskFrontierInfo& requester_info,
    int requester_location)
{
    if (escape_location == avoid_location ||
        escape_location < 0 ||
        escape_location >= static_cast<int>(env.map.size()) ||
        reserved_locations.find(escape_location) != reserved_locations.end() ||
        !DefaultPlanner::validateMove(
            blocker_state.location, escape_location, &env))
    {
        return std::numeric_limits<int>::min() / 4;
    }

    const int open_neighbors =
        large_instance_open_neighbor_count(env, escape_location, reserved_locations);
    const int away_from_requester =
        large_instance_manhattan_distance(env, escape_location, avoid_location);
    int goal_progress = 0;
    if (blocker_goal_location >= 0)
    {
        goal_progress =
            large_instance_manhattan_distance(
                env, blocker_state.location, blocker_goal_location) -
            large_instance_manhattan_distance(env, escape_location, blocker_goal_location);
    }

    int requester_clearance = 0;
    if (requester_info.assigned && requester_info.next_location >= 0)
    {
        const int current_to_goal =
            large_instance_manhattan_distance(
                env, blocker_state.location, requester_info.next_location);
        const int escape_to_goal =
            large_instance_manhattan_distance(
                env, escape_location, requester_info.next_location);
        requester_clearance += (escape_to_goal - current_to_goal) * 16;
        if (escape_location == requester_info.next_location)
            requester_clearance -= 600;

        const bool current_on_corridor =
            large_instance_location_on_manhattan_corridor(
                env,
                requester_location,
                requester_info.next_location,
                blocker_state.location,
                1);
        const bool escape_on_corridor =
            large_instance_location_on_manhattan_corridor(
                env,
                requester_location,
                requester_info.next_location,
                escape_location,
                1);
        if (current_on_corridor && !escape_on_corridor)
            requester_clearance += 160;
        else if (!current_on_corridor && escape_on_corridor)
            requester_clearance -= 120;
    }

    return open_neighbors * 100 +
           away_from_requester * 12 +
           goal_progress * 18 +
           requester_clearance;
}

int choose_large_instance_escape_location(
    const SharedEnvironment& env,
    int blocker_id,
    int requester_id,
    int avoid_location,
    const std::vector<State>& simulated_states,
    const std::set<int>& reserved_locations)
{
    if (blocker_id < 0 ||
        blocker_id >= static_cast<int>(simulated_states.size()))
    {
        return -1;
    }

    int goal_location = -1;
    (void) large_instance_agent_goal(env, blocker_id, goal_location);
    LargeInstanceTaskFrontierInfo requester_info;
    int requester_location = avoid_location;
    if (requester_id >= 0 &&
        requester_id < static_cast<int>(simulated_states.size()))
    {
        requester_location = simulated_states[requester_id].location;
        requester_info = large_instance_task_frontier_info(
            env, requester_id, simulated_states[requester_id]);
    }
    const State& blocker_state = simulated_states[blocker_id];
    int best_location = -1;
    int best_score = std::numeric_limits<int>::min() / 4;
    const int deltas[4] = {1, env.cols, -1, -env.cols};
    for (int delta : deltas)
    {
        const int next_location = blocker_state.location + delta;
        const int score = score_large_instance_escape_location(
            env,
            blocker_state,
            avoid_location,
            next_location,
            reserved_locations,
            goal_location,
            requester_info,
            requester_location);
        if (score == std::numeric_limits<int>::min() / 4)
            continue;
        if (score > best_score ||
            (score == best_score &&
             (best_location < 0 || next_location < best_location)))
        {
            best_score = score;
            best_location = next_location;
        }
    }
    return best_location;
}

struct LargeInstancePreferredStep
{
    Action action = Action::W;
    int target_location = -1;
    bool has_target = false;
};

std::uint64_t large_instance_opened_wait_guided_step_key(
    int location,
    int orientation,
    int goal_location)
{
    std::uint64_t key =
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(location)) << 32);
    key ^= (static_cast<std::uint64_t>(static_cast<std::uint32_t>(goal_location)) << 2);
    key ^= static_cast<std::uint64_t>(std::max(0, orientation) & 3);
    return key;
}

LargeInstancePreferredStep choose_large_instance_guided_step(
    const State& state,
    int goal_location,
    const SharedEnvironment& env,
    bool force_enabled = false)
{
    LargeInstancePreferredStep step;
    if ((!force_enabled &&
         !huge_instance_task_frontier_opened_wait_guided_step_enabled()) ||
        state.location == goal_location ||
        !CombinedTrackGuidance::available())
    {
        return step;
    }

    const std::uint64_t key =
        large_instance_opened_wait_guided_step_key(
            state.location, state.orientation, goal_location);
    const auto cached =
        large_instance_opened_wait_guided_next_location_cache.find(key);
    if (cached != large_instance_opened_wait_guided_next_location_cache.end())
    {
        if (cached->second >= 0 &&
            try_resolve_action_for_next_location(
                state, cached->second, env, step.action) &&
            step.action != Action::W)
        {
            step.target_location = cached->second;
            step.has_target = true;
        }
        return step;
    }

    const int current_cost =
        CombinedTrackGuidance::cached_goal_distance(
            env, state.location, goal_location);
    if (current_cost >= std::numeric_limits<int>::max() / 8)
    {
        large_instance_opened_wait_guided_next_location_cache[key] = -1;
        return step;
    }

    int best_location = -1;
    int best_score = std::numeric_limits<int>::max() / 4;
    Action best_action = Action::W;
    for (int neighbor : adjacent_locations(env, state.location))
    {
        Action action = Action::W;
        if (!try_resolve_action_for_next_location(state, neighbor, env, action) ||
            action == Action::W)
        {
            continue;
        }

        const int future_cost =
            CombinedTrackGuidance::cached_goal_distance(
                env, neighbor, goal_location);
        if (future_cost >= std::numeric_limits<int>::max() / 8)
            continue;

        const int transition_penalty =
            CombinedTrackGuidance::transition_penalty(
                state.location, neighbor);
        const int turn_penalty = action == Action::FW ? 0 : 2;
        const int score =
            future_cost * 16 + transition_penalty * 4 + turn_penalty;
        const bool better =
            score < best_score ||
            (score == best_score &&
             ((action == Action::FW && best_action != Action::FW) ||
              (action == best_action &&
               (best_location < 0 || neighbor < best_location))));
        if (better)
        {
            best_score = score;
            best_location = neighbor;
            best_action = action;
        }
    }

    const int cache_limit =
        huge_instance_task_frontier_opened_wait_guided_cache_limit();
    if (cache_limit > 0 &&
        static_cast<int>(
            large_instance_opened_wait_guided_next_location_cache.size()) >
            cache_limit)
    {
        large_instance_opened_wait_guided_next_location_cache.clear();
    }
    large_instance_opened_wait_guided_next_location_cache[key] = best_location;

    if (best_location < 0 || best_action == Action::W)
        return step;

    step.action = best_action;
    step.target_location = best_location;
    step.has_target = true;
    return step;
}

LargeInstancePreferredStep choose_large_instance_greedy_step(
    const State& state,
    int goal_location,
    const SharedEnvironment& env)
{
    LargeInstancePreferredStep step;
    if (state.location == goal_location)
        return step;

    int best_location = -1;
    int best_distance = large_instance_manhattan_distance(
        env, state.location, goal_location);
    int forward_location = -1;
    const bool has_forward = try_forward_next_location(env, state, forward_location);

    const int deltas[4] = {1, env.cols, -1, -env.cols};
    for (int delta : deltas)
    {
        const int next_location = state.location + delta;
        if (next_location < 0 ||
            next_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(state.location, next_location, &env))
        {
            continue;
        }
        const int distance = large_instance_manhattan_distance(
            env, next_location, goal_location);
        const bool forward_tie =
            has_forward && next_location == forward_location &&
            distance == best_distance;
        if (distance < best_distance || forward_tie)
        {
            best_distance = distance;
            best_location = next_location;
        }
    }

    if (best_location < 0)
        return step;

    Action action = Action::W;
    if (!try_resolve_action_for_next_location(state, best_location, env, action))
        return step;

    step.action = action;
    step.target_location = best_location;
    step.has_target = true;
    return step;
}

Action choose_large_instance_greedy_action(
    const State& state,
    int goal_location,
    const SharedEnvironment& env)
{
    return choose_large_instance_greedy_step(state, goal_location, env).action;
}

bool large_instance_pre_fallback_final_leg_reverse_turn_candidate(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const PlannerFrontierCandidate& candidate,
    int min_distance,
    int& distance,
    int& desired_orientation);

int large_instance_frontier_local_pibt_priority(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const std::unordered_map<int, int>& occupant_by_location,
    const PlannerFrontierCandidate& candidate)
{
    if (candidate.agent_id < 0 ||
        candidate.agent_id >= static_cast<int>(simulated_states.size()))
    {
        return 5;
    }

    const LargeInstancePreferredStep step =
        choose_large_instance_greedy_step(
            simulated_states[candidate.agent_id],
            candidate.goal_location,
            env);
    if (!step.has_target)
        return 4;

    const bool target_occupied =
        occupant_by_location.find(step.target_location) !=
        occupant_by_location.end();
    if (step.action == Action::FW && target_occupied)
        return 0;
    if ((step.action == Action::CR || step.action == Action::CCR) &&
        target_occupied)
    {
        return 1;
    }
    if (step.action == Action::FW)
        return 2;
    if (step.action != Action::W)
        return 3;
    return 4;
}

int large_instance_frontier_task_priority(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const PlannerFrontierCandidate& candidate)
{
    if (candidate.agent_id < 0 ||
        candidate.agent_id >= static_cast<int>(simulated_states.size()))
    {
        return 0;
    }
    int priority =
        large_instance_task_frontier_info(
            env,
            candidate.agent_id,
            simulated_states[candidate.agent_id])
            .priority_score;
    if (huge_instance_iron_harvest_profile_active() &&
        env_flag_enabled(
            "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_PRIORITY_BONUS_ENABLE",
            false))
    {
        int start_timestep = 500;
        env_override_int(
            "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_PRIORITY_BONUS_START_TIMESTEP",
            start_timestep);
        start_timestep = std::max(0, std::min(20000, start_timestep));
        if (observed_timestep(env) >= start_timestep)
        {
            int min_distance = 64;
            env_override_int(
                "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_PRIORITY_BONUS_MIN_DISTANCE",
                min_distance);
            min_distance = std::max(0, std::min(4096, min_distance));
            int bonus = 250;
            env_override_int(
                "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_PRIORITY_BONUS",
                bonus);
            bonus = std::max(0, std::min(100000, bonus));
            int distance = 0;
            int desired_orientation = -1;
            if (large_instance_pre_fallback_final_leg_reverse_turn_candidate(
                    env,
                    simulated_states,
                    candidate,
                    min_distance,
                    distance,
                    desired_orientation))
            {
                priority += bonus;
            }
        }
    }
    if (CombinedTrackIronArchitecture::long_admission_owner_frontier_priority_enabled(env) &&
        observed_timestep(env) >=
            CombinedTrackIronArchitecture::long_admission_owner_frontier_priority_start_timestep(env) &&
        candidate.agent_id >= 0 &&
        candidate.agent_id < static_cast<int>(env.curr_task_schedule.size()))
    {
        const int task_id = env.curr_task_schedule[candidate.agent_id];
        if (task_id >= 0 &&
            CombinedTrackIronArchitecture::is_long_admission_owner(
                env,
                observed_timestep(env),
                candidate.agent_id,
                task_id))
        {
            priority +=
                CombinedTrackIronArchitecture::long_admission_owner_frontier_priority_bonus(env);
            LORR_PROFILE_COUNT(
                "combined.planner.iron_long_admission_owner_frontier_priority_hit");
        }
    }
    return priority;
}

bool huge_instance_warehouse_early_bounded_relaxed_phase(
    const SharedEnvironment& env)
{
    const HugeInstancePhasePolicy policy =
        select_huge_instance_phase_policy(env);
    if (policy.kind != HugeInstancePhasePolicyKind::warehouse_early_bounded ||
        !policy.task_frontier_handoff_enabled_default)
    {
        return false;
    }
    const int now = observed_timestep(env);
    return now <= std::max(0, policy.task_frontier_handoff_relaxed_until_timestep);
}

bool huge_instance_dynamic_fresh_handoff_default_enabled(
    const SharedEnvironment& env)
{
    const HugeInstancePhasePolicy policy =
        select_huge_instance_phase_policy(env);
    if (!policy.task_frontier_handoff_enabled_default)
        return false;
    if (policy.kind == HugeInstancePhasePolicyKind::iron_harvest)
        return true;
    return huge_instance_warehouse_early_bounded_relaxed_phase(env);
}

bool huge_instance_dynamic_fresh_handoff_budget_enabled(
    const SharedEnvironment& env)
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_DYNAMIC_FRESH_HANDOFF_ENABLE",
        huge_instance_dynamic_fresh_handoff_default_enabled(env));
}

int huge_instance_dynamic_fresh_handoff_budget(
    int active_cap,
    int critical_requesters,
    int opened_wait_requesters)
{
    int value = std::max(8, std::min(128, std::max(16, active_cap / 4)));
    value -= critical_requesters / 4;
    value -= opened_wait_requesters / 2;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_DYNAMIC_FRESH_HANDOFF_BUDGET",
        value);
    return std::max(0, std::min(std::max(8, active_cap), value));
}

int large_instance_fresh_handoff_proposal_score(
    const LargeInstanceTaskFrontierInfo& info,
    int staged_nonwait)
{
    int score = info.priority_score;
    if (info.critical)
        score += 4000;
    if (info.opened_wait_guided_follow)
        score += 3000;
    if (info.opened_wait_priority)
        score += 2000;
    if (info.close_to_next)
        score += 1200;
    if (info.final_leg)
        score += 800;
    score -= 64 * std::max(0, staged_nonwait);
    return score;
}

bool large_instance_frontier_is_deferred_handoff(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const PlannerFrontierCandidate& candidate)
{
    if (!candidate.task_frontier_handoff ||
        !huge_instance_warehouse_early_bounded_relaxed_phase(env) ||
        candidate.agent_id < 0 ||
        candidate.agent_id >= static_cast<int>(simulated_states.size()))
    {
        return false;
    }

    const LargeInstanceTaskFrontierInfo info =
        large_instance_task_frontier_info(
            env,
            candidate.agent_id,
            simulated_states[candidate.agent_id]);
    return !info.critical && !info.opened_wait_priority;
}

int large_instance_planner_trace_agent()
{
    int value = -1;
    env_override_int("LORR_PLANNER_TRACE_AGENT", value);
    return value;
}

const char* large_instance_action_name(Action action)
{
    switch (action)
    {
    case Action::FW:
        return "FW";
    case Action::CR:
        return "CR";
    case Action::CCR:
        return "CCR";
    case Action::W:
        return "W";
    case Action::NA:
    default:
        return "NA";
    }
}

void emit_large_instance_planner_agent_trace(
    const SharedEnvironment& env,
    int agent_id,
    const char* phase,
    int step = -1,
    int candidate_goal = -1,
    const State* state = nullptr,
    Action action = Action::NA)
{
    if (agent_id != large_instance_planner_trace_agent())
        return;

    int task_id = -1;
    int task_index = -1;
    int target_location = -1;
    int wait_age = -1;
    int priority_score = 0;
    int opened_wait_priority = 0;
    int distance_to_next = -1;
    if (agent_id >= 0 &&
        agent_id < static_cast<int>(env.curr_task_schedule.size()))
    {
        task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id >= 0 && task_it != env.task_pool.end())
        {
            const Task& task = task_it->second;
            task_index = task.idx_next_loc;
            if (task.idx_next_loc >= 0 &&
                task.idx_next_loc < static_cast<int>(task.locations.size()))
            {
                target_location = task.locations[task.idx_next_loc];
                wait_age =
                    large_instance_opened_frontier_wait_age(
                        env,
                        agent_id,
                        task_id,
                        task.idx_next_loc,
                        target_location);
            }
        }
    }

    if (state != nullptr)
    {
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(env, agent_id, *state);
        priority_score = info.priority_score;
        opened_wait_priority = info.opened_wait_priority ? 1 : 0;
        distance_to_next =
            info.distance_to_next < std::numeric_limits<int>::max() / 8
                ? info.distance_to_next
                : -1;
    }

    const int curr_location =
        agent_id >= 0 && agent_id < static_cast<int>(env.curr_states.size())
            ? env.curr_states[agent_id].location
            : -1;
    const int system_location =
        agent_id >= 0 && agent_id < static_cast<int>(env.system_states.size())
            ? env.system_states[agent_id].location
            : -1;
    const int state_location =
        state != nullptr ? state->location : -1;
    const bool curr_delay =
        agent_id >= 0 && agent_id < static_cast<int>(env.curr_states.size()) &&
        env.curr_states[agent_id].delay.inDelay;
    const bool system_delay =
        agent_id >= 0 &&
        agent_id < static_cast<int>(env.system_states.size()) &&
        env.system_states[agent_id].delay.inDelay;
    const int staged_nonwait =
        large_instance_agent_staged_nonwait_count(env, agent_id, 16);
    const std::size_t staged_count =
        agent_id >= 0 && agent_id < static_cast<int>(env.staged_actions.size())
            ? env.staged_actions[agent_id].size()
            : 0;

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_PLANNER_TRACE]"
              << " timestep=" << observed_timestep
              << " agent=" << agent_id
              << " phase=" << phase
              << " step=" << step
              << " task=" << task_id
              << " task_index=" << task_index
              << " target=" << target_location
              << " candidate_goal=" << candidate_goal
              << " curr_location=" << curr_location
              << " system_location=" << system_location
              << " state_location=" << state_location
              << " staged_count=" << staged_count
              << " staged_nonwait=" << staged_nonwait
              << " curr_delay=" << (curr_delay ? 1 : 0)
              << " system_delay=" << (system_delay ? 1 : 0)
              << " wait_age=" << wait_age
              << " distance_to_next=" << distance_to_next
              << " opened_wait_priority=" << opened_wait_priority
              << " priority_score=" << priority_score
              << " action=" << large_instance_action_name(action)
              << std::endl;
}

void prioritize_large_instance_frontier_for_local_pibt(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<PlannerFrontierCandidate>& frontier)
{
    const bool pibt_priority_enabled = huge_instance_local_pibt_priority_enabled();
    const bool task_priority_enabled = huge_instance_task_frontier_gate_enabled();
    const bool owner_priority_enabled =
        CombinedTrackIronArchitecture::long_admission_owner_frontier_priority_enabled(env);
    if ((!pibt_priority_enabled && !task_priority_enabled && !owner_priority_enabled) ||
        frontier.size() <= 1)
        return;

    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(simulated_states.size() * 2);
    for (int agent_id = 0; agent_id < static_cast<int>(simulated_states.size()); ++agent_id)
    {
        const int location = simulated_states[agent_id].location;
        if (location >= 0 && location < static_cast<int>(env.map.size()))
            occupant_by_location[location] = agent_id;
    }

    std::unordered_map<int, int> task_priority_by_agent;
    task_priority_by_agent.reserve(frontier.size() * 2);
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        task_priority_by_agent[candidate.agent_id] =
            large_instance_frontier_task_priority(env, simulated_states, candidate);
    }

    std::unordered_map<int, int> priority_by_agent;
    if (pibt_priority_enabled)
    {
        priority_by_agent.reserve(frontier.size() * 2);
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            priority_by_agent[candidate.agent_id] =
                large_instance_frontier_local_pibt_priority(
                    env, simulated_states, occupant_by_location, candidate);
        }
    }

    std::stable_sort(
        frontier.begin(),
        frontier.end(),
        [&](const PlannerFrontierCandidate& lhs,
            const PlannerFrontierCandidate& rhs) {
            const int lhs_task_priority = task_priority_by_agent[lhs.agent_id];
            const int rhs_task_priority = task_priority_by_agent[rhs.agent_id];
            if (lhs_task_priority != rhs_task_priority)
                return lhs_task_priority > rhs_task_priority;
            if (pibt_priority_enabled)
            {
                const int lhs_priority = priority_by_agent[lhs.agent_id];
                const int rhs_priority = priority_by_agent[rhs.agent_id];
                if (lhs_priority != rhs_priority)
                    return lhs_priority < rhs_priority;
            }
            return lhs.agent_id < rhs.agent_id;
        });
}

int large_instance_pre_fallback_lane_delta_for_orientation(
    const SharedEnvironment& env,
    int orientation)
{
    if (orientation == 0)
        return 1;
    if (orientation == 1)
        return env.cols;
    if (orientation == 2)
        return -1;
    if (orientation == 3)
        return -env.cols;
    return 0;
}

int large_instance_pre_fallback_final_leg_desired_orientation(
    const SharedEnvironment& env,
    const State& state,
    int target_location)
{
    if (env.cols <= 0 || state.location < 0 || target_location < 0)
        return -1;
    const int row = state.location / env.cols;
    const int col = state.location % env.cols;
    const int target_row = target_location / env.cols;
    const int target_col = target_location % env.cols;
    const int row_delta = target_row - row;
    const int col_delta = target_col - col;

    std::vector<int> preferred_orientations;
    preferred_orientations.reserve(4);
    const auto push_unique = [&](int orientation) {
        if (orientation < 0)
            return;
        if (std::find(
                preferred_orientations.begin(),
                preferred_orientations.end(),
                orientation) == preferred_orientations.end())
        {
            preferred_orientations.push_back(orientation);
        }
    };

    const int horizontal_orientation =
        col_delta > 0 ? 0 : (col_delta < 0 ? 2 : -1);
    const int vertical_orientation =
        row_delta > 0 ? 1 : (row_delta < 0 ? 3 : -1);
    if (std::abs(col_delta) >= std::abs(row_delta))
    {
        push_unique(horizontal_orientation);
        push_unique(vertical_orientation);
    }
    else
    {
        push_unique(vertical_orientation);
        push_unique(horizontal_orientation);
    }
    if (state.orientation >= 0)
        push_unique(state.orientation);
    push_unique(0);
    push_unique(1);
    push_unique(2);
    push_unique(3);

    const int current_distance =
        large_instance_manhattan_distance(env, state.location, target_location);
    for (int orientation : preferred_orientations)
    {
        const int next_location =
            state.location +
            large_instance_pre_fallback_lane_delta_for_orientation(
                env,
                orientation);
        if (next_location < 0 ||
            next_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(state.location, next_location, &env))
        {
            continue;
        }
        const int next_distance =
            large_instance_manhattan_distance(
                env,
                next_location,
                target_location);
        if (next_distance < current_distance)
            return orientation;
    }
    return -1;
}

bool large_instance_pre_fallback_final_leg_reverse_turn_candidate(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const PlannerFrontierCandidate& candidate,
    int min_distance,
    int& distance,
    int& desired_orientation)
{
    distance = 0;
    desired_orientation = -1;
    if (!huge_instance_iron_harvest_profile_active() ||
        candidate.agent_id < 0 ||
        candidate.agent_id >= static_cast<int>(simulated_states.size()))
    {
        return false;
    }
    const State& state = simulated_states[candidate.agent_id];
    const LargeInstanceTaskFrontierInfo info =
        large_instance_task_frontier_info(env, candidate.agent_id, state);
    if (!info.assigned || !info.final_leg || info.next_location < 0)
        return false;
    distance =
        large_instance_manhattan_distance(
            env,
            state.location,
            info.next_location);
    if (distance < min_distance)
        return false;
    desired_orientation =
        large_instance_pre_fallback_final_leg_desired_orientation(
            env,
            state,
            info.next_location);
    return desired_orientation >= 0 &&
           state.orientation >= 0 &&
           state.orientation < 4 &&
           desired_orientation == (state.orientation + 2) % 4;
}

void trim_large_instance_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<PlannerFrontierCandidate>& frontier,
    int active_cap)
{
    const bool final_leg_feeder_mix_enabled =
        huge_instance_iron_harvest_profile_active() &&
        env_flag_enabled(
            "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_ENABLE",
            false);
    int final_leg_feeder_mix_start_timestep = 500;
    env_override_int(
        "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_START_TIMESTEP",
        final_leg_feeder_mix_start_timestep);
    final_leg_feeder_mix_start_timestep =
        std::max(0, std::min(1000000, final_leg_feeder_mix_start_timestep));
    const bool final_leg_feeder_mix_active =
        final_leg_feeder_mix_enabled &&
        observed_timestep(env) >= final_leg_feeder_mix_start_timestep;
    if (static_cast<int>(frontier.size()) <= active_cap &&
        !final_leg_feeder_mix_active)
    {
        return;
    }
    std::vector<int> task_priority_by_agent(env.num_of_agents, 0);
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        if (candidate.agent_id >= 0 && candidate.agent_id < env.num_of_agents)
        {
            task_priority_by_agent[candidate.agent_id] =
                large_instance_frontier_task_priority(
                    env, simulated_states, candidate);
        }
    }
    const auto compare_candidate =
        [&](const PlannerFrontierCandidate& lhs,
            const PlannerFrontierCandidate& rhs) {
            const bool lhs_deferred_handoff =
                large_instance_frontier_is_deferred_handoff(
                    env, simulated_states, lhs);
            const bool rhs_deferred_handoff =
                large_instance_frontier_is_deferred_handoff(
                    env, simulated_states, rhs);
            if (lhs_deferred_handoff != rhs_deferred_handoff)
                return rhs_deferred_handoff;
            const int lhs_priority =
                lhs.agent_id >= 0 && lhs.agent_id < env.num_of_agents
                    ? task_priority_by_agent[lhs.agent_id]
                    : 0;
            const int rhs_priority =
                rhs.agent_id >= 0 && rhs.agent_id < env.num_of_agents
                    ? task_priority_by_agent[rhs.agent_id]
                    : 0;
            if (lhs_priority != rhs_priority)
                return lhs_priority > rhs_priority;
            return lhs.agent_id < rhs.agent_id;
        };

    const bool reverse_turn_reserve_enabled =
        huge_instance_iron_harvest_profile_active() &&
        env_flag_enabled(
            "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_ENABLE",
            false);
    int reverse_turn_reserve_start_timestep = 500;
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_START_TIMESTEP",
        reverse_turn_reserve_start_timestep);
    reverse_turn_reserve_start_timestep =
        std::max(0, std::min(20000, reverse_turn_reserve_start_timestep));
    if (reverse_turn_reserve_enabled &&
        observed_timestep(env) >= reverse_turn_reserve_start_timestep)
    {
        int reserve_budget = 64;
        env_override_int(
            "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_BUDGET",
            reserve_budget);
        reserve_budget = std::max(0, std::min(active_cap, reserve_budget));
        int min_distance = 64;
        env_override_int(
            "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_MIN_DISTANCE",
            min_distance);
        min_distance = std::max(0, std::min(4096, min_distance));

        std::vector<PlannerFrontierCandidate> reverse_bucket;
        std::vector<PlannerFrontierCandidate> regular_bucket;
        reverse_bucket.reserve(frontier.size());
        regular_bucket.reserve(frontier.size());
        std::unordered_map<int, int> reverse_distance_by_agent;
        reverse_distance_by_agent.reserve(frontier.size());
        int reverse_seen = 0;
        int no_orientation = 0;
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            int distance = 0;
            int desired_orientation = -1;
            if (large_instance_pre_fallback_final_leg_reverse_turn_candidate(
                    env,
                    simulated_states,
                    candidate,
                    min_distance,
                    distance,
                    desired_orientation))
            {
                reverse_bucket.push_back(candidate);
                reverse_distance_by_agent[candidate.agent_id] = distance;
                reverse_seen += 1;
            }
            else
            {
                if (desired_orientation < 0)
                    no_orientation += 1;
                regular_bucket.push_back(candidate);
            }
        }

        const auto compare_reverse_candidate =
            [&](const PlannerFrontierCandidate& lhs,
                const PlannerFrontierCandidate& rhs) {
                const int lhs_distance =
                    reverse_distance_by_agent.count(lhs.agent_id) > 0
                        ? reverse_distance_by_agent[lhs.agent_id]
                        : 0;
                const int rhs_distance =
                    reverse_distance_by_agent.count(rhs.agent_id) > 0
                        ? reverse_distance_by_agent[rhs.agent_id]
                        : 0;
                if (lhs_distance != rhs_distance)
                    return lhs_distance > rhs_distance;
                return compare_candidate(lhs, rhs);
            };

        const int reverse_keep =
            std::min(
                reserve_budget,
                std::min(active_cap, static_cast<int>(reverse_bucket.size())));
        const int regular_keep = std::max(0, active_cap - reverse_keep);
        if (reverse_keep > 0 &&
            static_cast<int>(reverse_bucket.size()) > reverse_keep)
        {
            std::partial_sort(
                reverse_bucket.begin(),
                reverse_bucket.begin() + reverse_keep,
                reverse_bucket.end(),
                compare_reverse_candidate);
        }
        else if (reverse_keep > 0)
        {
            std::sort(
                reverse_bucket.begin(),
                reverse_bucket.end(),
                compare_reverse_candidate);
        }
        if (regular_keep > 0 &&
            static_cast<int>(regular_bucket.size()) > regular_keep)
        {
            std::partial_sort(
                regular_bucket.begin(),
                regular_bucket.begin() + regular_keep,
                regular_bucket.end(),
                compare_candidate);
        }
        else if (regular_keep > 0)
        {
            std::sort(
                regular_bucket.begin(),
                regular_bucket.end(),
                compare_candidate);
        }

        std::vector<PlannerFrontierCandidate> trimmed;
        trimmed.reserve(active_cap);
        for (int i = 0; i < reverse_keep; ++i)
            trimmed.push_back(reverse_bucket[i]);
        for (int i = 0;
             i < regular_keep && i < static_cast<int>(regular_bucket.size());
             ++i)
        {
            trimmed.push_back(regular_bucket[i]);
        }
        frontier.swap(trimmed);

        LORR_PROFILE_ADD(
            "combined.planner.iron_pre_fallback_reverse_turn_frontier_reserve_seen",
            reverse_seen);
        LORR_PROFILE_ADD(
            "combined.planner.iron_pre_fallback_reverse_turn_frontier_reserve_kept",
            reverse_keep);
        LORR_PROFILE_ADD(
            "combined.planner.iron_pre_fallback_reverse_turn_frontier_reserve_no_orientation",
            no_orientation);
        if (env_flag_enabled(
                "LORR_IRON_PRE_FALLBACK_REVERSE_TURN_FRONTIER_RESERVE_STDOUT",
                false))
        {
            std::cout << "[LORR_IRON_REVERSE_TURN_FRONTIER_RESERVE]"
                      << " timestep=" << observed_timestep(env)
                      << " active_cap=" << active_cap
                      << " budget=" << reserve_budget
                      << " min_distance=" << min_distance
                      << " reverse_seen=" << reverse_seen
                      << " reverse_kept=" << reverse_keep
                      << " regular_kept=" << regular_keep
                      << " no_orientation=" << no_orientation
                      << std::endl;
        }
        return;
    }

    if (final_leg_feeder_mix_active)
    {
        int final_leg_budget = std::max(32, active_cap / 8);
        env_override_int(
            "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FINAL_BUDGET",
            final_leg_budget);
        final_leg_budget = std::max(0, std::min(active_cap, final_leg_budget));

        int feeder_budget = std::max(64, active_cap / 4);
        env_override_int(
            "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FEEDER_BUDGET",
            feeder_budget);
        feeder_budget =
            std::max(0, std::min(active_cap - final_leg_budget, feeder_budget));

        int min_final_distance = 256;
        env_override_int(
            "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_MIN_FINAL_DISTANCE",
            min_final_distance);
        min_final_distance = std::max(0, std::min(4096, min_final_distance));

        int feeder_radius = 32;
        env_override_int(
            "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_FEEDER_RADIUS",
            feeder_radius);
        feeder_radius = std::max(0, std::min(4096, feeder_radius));

        std::vector<PlannerFrontierCandidate> final_leg_bucket;
        std::vector<PlannerFrontierCandidate> regular_bucket;
        final_leg_bucket.reserve(frontier.size());
        regular_bucket.reserve(frontier.size());
        std::unordered_map<int, int> final_distance_by_agent;
        final_distance_by_agent.reserve(frontier.size());
        int final_seen = 0;
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            bool long_final_leg = false;
            if (candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(simulated_states.size()))
            {
                const LargeInstanceTaskFrontierInfo info =
                    large_instance_task_frontier_info(
                        env,
                        candidate.agent_id,
                        simulated_states[candidate.agent_id]);
                long_final_leg =
                    info.assigned &&
                    info.final_leg &&
                    info.distance_to_next >= min_final_distance;
                if (long_final_leg)
                {
                    final_distance_by_agent[candidate.agent_id] =
                        info.distance_to_next;
                }
            }
            if (long_final_leg)
            {
                final_leg_bucket.push_back(candidate);
                final_seen += 1;
            }
            else
            {
                regular_bucket.push_back(candidate);
            }
        }

        const auto compare_final_leg_candidate =
            [&](const PlannerFrontierCandidate& lhs,
                const PlannerFrontierCandidate& rhs) {
                const int lhs_distance =
                    final_distance_by_agent.count(lhs.agent_id) > 0
                        ? final_distance_by_agent[lhs.agent_id]
                        : 0;
                const int rhs_distance =
                    final_distance_by_agent.count(rhs.agent_id) > 0
                        ? final_distance_by_agent[rhs.agent_id]
                        : 0;
                if (lhs_distance != rhs_distance)
                    return lhs_distance > rhs_distance;
                return compare_candidate(lhs, rhs);
            };

        const int final_keep =
            std::min(final_leg_budget, static_cast<int>(final_leg_bucket.size()));
        if (final_keep > 0 &&
            static_cast<int>(final_leg_bucket.size()) > final_keep)
        {
            std::partial_sort(
                final_leg_bucket.begin(),
                final_leg_bucket.begin() + final_keep,
                final_leg_bucket.end(),
                compare_final_leg_candidate);
        }
        else if (final_keep > 0)
        {
            std::sort(
                final_leg_bucket.begin(),
                final_leg_bucket.end(),
                compare_final_leg_candidate);
        }

        std::vector<int> selected_final_locations;
        selected_final_locations.reserve(final_keep * 2);
        for (int i = 0; i < final_keep; ++i)
        {
            const PlannerFrontierCandidate& candidate = final_leg_bucket[i];
            if (candidate.agent_id < 0 ||
                candidate.agent_id >=
                    static_cast<int>(simulated_states.size()))
            {
                continue;
            }
            selected_final_locations.push_back(
                simulated_states[candidate.agent_id].location);
            selected_final_locations.push_back(candidate.goal_location);
        }

        std::vector<PlannerFrontierCandidate> feeder_bucket;
        std::vector<PlannerFrontierCandidate> other_bucket;
        feeder_bucket.reserve(regular_bucket.size());
        other_bucket.reserve(regular_bucket.size());
        int feeder_seen = 0;
        for (const PlannerFrontierCandidate& candidate : regular_bucket)
        {
            bool feeder = false;
            if (candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(simulated_states.size()) &&
                !selected_final_locations.empty())
            {
                const int agent_location =
                    simulated_states[candidate.agent_id].location;
                for (int reference_location : selected_final_locations)
                {
                    if (large_instance_manhattan_distance(
                            env, agent_location, reference_location) <=
                            feeder_radius ||
                        large_instance_manhattan_distance(
                            env, candidate.goal_location, reference_location) <=
                            feeder_radius)
                    {
                        feeder = true;
                        break;
                    }
                }
            }
            if (feeder)
            {
                feeder_bucket.push_back(candidate);
                feeder_seen += 1;
            }
            else
            {
                other_bucket.push_back(candidate);
            }
        }

        const int feeder_keep =
            std::min(
                feeder_budget,
                std::min(
                    std::max(0, active_cap - final_keep),
                    static_cast<int>(feeder_bucket.size())));
        const int other_keep = std::max(0, active_cap - final_keep - feeder_keep);
        if (feeder_keep > 0 &&
            static_cast<int>(feeder_bucket.size()) > feeder_keep)
        {
            std::partial_sort(
                feeder_bucket.begin(),
                feeder_bucket.begin() + feeder_keep,
                feeder_bucket.end(),
                compare_candidate);
        }
        else if (feeder_keep > 0)
        {
            std::sort(
                feeder_bucket.begin(),
                feeder_bucket.end(),
                compare_candidate);
        }
        if (other_keep > 0 &&
            static_cast<int>(other_bucket.size()) > other_keep)
        {
            std::partial_sort(
                other_bucket.begin(),
                other_bucket.begin() + other_keep,
                other_bucket.end(),
                compare_candidate);
        }
        else if (other_keep > 0)
        {
            std::sort(other_bucket.begin(), other_bucket.end(), compare_candidate);
        }

        std::vector<PlannerFrontierCandidate> trimmed;
        trimmed.reserve(active_cap);
        std::vector<char> selected_agent(env.num_of_agents, 0);
        auto append_candidate = [&](const PlannerFrontierCandidate& candidate) {
            if (static_cast<int>(trimmed.size()) >= active_cap ||
                candidate.agent_id < 0 ||
                candidate.agent_id >= env.num_of_agents ||
                selected_agent[candidate.agent_id])
            {
                return;
            }
            selected_agent[candidate.agent_id] = 1;
            trimmed.push_back(candidate);
        };
        for (int i = 0; i < final_keep; ++i)
            append_candidate(final_leg_bucket[i]);
        for (int i = 0; i < feeder_keep; ++i)
            append_candidate(feeder_bucket[i]);
        for (int i = 0;
             i < other_keep && i < static_cast<int>(other_bucket.size());
             ++i)
        {
            append_candidate(other_bucket[i]);
        }
        for (const PlannerFrontierCandidate& candidate : other_bucket)
            append_candidate(candidate);
        for (const PlannerFrontierCandidate& candidate : feeder_bucket)
            append_candidate(candidate);
        for (const PlannerFrontierCandidate& candidate : final_leg_bucket)
            append_candidate(candidate);
        frontier.swap(trimmed);

        LORR_PROFILE_ADD(
            "combined.planner.iron_bounded_final_leg_feeder_mix_final_seen",
            final_seen);
        LORR_PROFILE_ADD(
            "combined.planner.iron_bounded_final_leg_feeder_mix_final_kept",
            final_keep);
        LORR_PROFILE_ADD(
            "combined.planner.iron_bounded_final_leg_feeder_mix_feeder_seen",
            feeder_seen);
        LORR_PROFILE_ADD(
            "combined.planner.iron_bounded_final_leg_feeder_mix_feeder_kept",
            feeder_keep);
        if (env_flag_enabled(
                "LORR_IRON_BOUNDED_FINAL_LEG_FEEDER_MIX_STDOUT",
                false))
        {
            std::cout << "[LORR_IRON_FINAL_LEG_FEEDER_MIX]"
                      << " timestep=" << observed_timestep(env)
                      << " active_cap=" << active_cap
                      << " final_budget=" << final_leg_budget
                      << " feeder_budget=" << feeder_budget
                      << " min_final_distance=" << min_final_distance
                      << " feeder_radius=" << feeder_radius
                      << " final_seen=" << final_seen
                      << " final_kept=" << final_keep
                      << " feeder_seen=" << feeder_seen
                      << " feeder_kept=" << feeder_keep
                      << " total_kept=" << static_cast<int>(frontier.size())
                      << std::endl;
        }
        return;
    }

    const int reserve_now = observed_timestep(env);
    const bool unopened_one_step_reserve_enabled =
        huge_instance_warehouse_early_bounded_relaxed_phase(env) &&
        env_flag_enabled(
            "LORR_HUGE_UNOPENED_ONE_STEP_RESERVE_ENABLE",
            true) &&
        reserve_now <= 1;
    int late_unopened_close_reserve_start = 3000;
    env_override_int(
        "LORR_HUGE_UNOPENED_CLOSE_RESERVE_START_TIMESTEP",
        late_unopened_close_reserve_start);
    late_unopened_close_reserve_start =
        std::max(0, std::min(1000000, late_unopened_close_reserve_start));
    int late_unopened_close_reserve_end = 0;
    env_override_int(
        "LORR_HUGE_UNOPENED_CLOSE_RESERVE_END_TIMESTEP",
        late_unopened_close_reserve_end);
    late_unopened_close_reserve_end =
        std::max(0, std::min(1000000, late_unopened_close_reserve_end));
    const bool late_unopened_close_reserve_enabled =
        env_flag_enabled(
            "LORR_HUGE_UNOPENED_CLOSE_RESERVE_ENABLE",
            false) &&
        reserve_now >= late_unopened_close_reserve_start &&
        (late_unopened_close_reserve_end <= 0 ||
         reserve_now < late_unopened_close_reserve_end);
    const bool unopened_close_reserve_enabled =
        unopened_one_step_reserve_enabled ||
        late_unopened_close_reserve_enabled;
    if (!unopened_close_reserve_enabled)
    {
        std::partial_sort(
            frontier.begin(),
            frontier.begin() + active_cap,
            frontier.end(),
            compare_candidate);
        frontier.resize(active_cap);
        return;
    }

    int reserve_budget = 64;
    if (late_unopened_close_reserve_enabled)
        env_override_int(
            "LORR_HUGE_UNOPENED_CLOSE_RESERVE_BUDGET",
            reserve_budget);
    else
        env_override_int(
            "LORR_HUGE_UNOPENED_ONE_STEP_RESERVE_BUDGET",
            reserve_budget);
    reserve_budget = std::max(0, std::min(active_cap, reserve_budget));
    int reserve_max_distance = 1;
    if (late_unopened_close_reserve_enabled)
    {
        reserve_max_distance = 4;
        env_override_int(
            "LORR_HUGE_UNOPENED_CLOSE_RESERVE_MAX_DISTANCE",
            reserve_max_distance);
        reserve_max_distance =
            std::max(1, std::min(128, reserve_max_distance));
    }

    const bool unopened_far_cap_enabled =
        env_flag_enabled("LORR_HUGE_UNOPENED_FAR_CAP_ENABLE", true);
    int unopened_far_cap = 0;
    if (unopened_far_cap_enabled)
    {
        unopened_far_cap = std::max(0, active_cap / 8);
        env_override_int("LORR_HUGE_UNOPENED_FAR_CAP_BUDGET", unopened_far_cap);
        unopened_far_cap = std::max(0, std::min(active_cap, unopened_far_cap));
    }

    std::vector<PlannerFrontierCandidate> reserved_bucket;
    std::vector<PlannerFrontierCandidate> far_bucket;
    std::vector<PlannerFrontierCandidate> regular_bucket;
    reserved_bucket.reserve(frontier.size());
    far_bucket.reserve(frontier.size());
    regular_bucket.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        bool reserve = false;
        bool far_unopened = false;
        if (!candidate.task_frontier_handoff &&
            candidate.agent_id >= 0 &&
            candidate.agent_id < static_cast<int>(simulated_states.size()))
        {
            const LargeInstanceTaskFrontierInfo info =
                large_instance_task_frontier_info(
                    env,
                    candidate.agent_id,
                    simulated_states[candidate.agent_id]);
            reserve =
                info.assigned &&
                info.next_index == 0 &&
                !info.final_leg &&
                info.distance_to_next <= reserve_max_distance;
            far_unopened =
                !reserve &&
                info.assigned &&
                info.next_index == 0 &&
                !info.final_leg &&
                !info.close_to_next;
        }
        if (reserve)
        {
            reserved_bucket.push_back(candidate);
        }
        else if (unopened_far_cap_enabled && far_unopened)
        {
            far_bucket.push_back(candidate);
        }
        else
        {
            regular_bucket.push_back(candidate);
        }
    }

    const int reserved_keep =
        std::min(reserve_budget, static_cast<int>(reserved_bucket.size()));
    const int far_keep =
        unopened_far_cap_enabled
            ? std::min(
                  unopened_far_cap,
                  std::min(
                      std::max(0, active_cap - reserved_keep),
                      static_cast<int>(far_bucket.size())))
            : 0;
    const int regular_keep =
        std::max(0, active_cap - reserved_keep - far_keep);

    if (reserved_keep > 0)
    {
        std::partial_sort(
            reserved_bucket.begin(),
            reserved_bucket.begin() + reserved_keep,
            reserved_bucket.end(),
            compare_candidate);
    }
    if (regular_keep > 0 &&
        static_cast<int>(regular_bucket.size()) > regular_keep)
    {
        std::partial_sort(
            regular_bucket.begin(),
            regular_bucket.begin() + regular_keep,
            regular_bucket.end(),
            compare_candidate);
    }
    else if (regular_keep > 0)
    {
        std::sort(
            regular_bucket.begin(),
            regular_bucket.end(),
            compare_candidate);
    }
    if (far_keep > 0 &&
        static_cast<int>(far_bucket.size()) > far_keep)
    {
        std::partial_sort(
            far_bucket.begin(),
            far_bucket.begin() + far_keep,
            far_bucket.end(),
            compare_candidate);
    }
    else if (far_keep > 0)
    {
        std::sort(
            far_bucket.begin(),
            far_bucket.end(),
            compare_candidate);
    }

    std::vector<PlannerFrontierCandidate> trimmed;
    trimmed.reserve(active_cap);
    for (int i = 0; i < reserved_keep; ++i)
        trimmed.push_back(reserved_bucket[i]);
    for (int i = 0;
         i < regular_keep && i < static_cast<int>(regular_bucket.size());
         ++i)
    {
        trimmed.push_back(regular_bucket[i]);
    }
    for (int i = 0;
         i < far_keep && i < static_cast<int>(far_bucket.size());
         ++i)
    {
        trimmed.push_back(far_bucket[i]);
    }
    if (static_cast<int>(trimmed.size()) < active_cap)
    {
        int remaining = active_cap - static_cast<int>(trimmed.size());
        if (remaining > 0 &&
            static_cast<int>(regular_bucket.size()) > regular_keep)
        {
            std::sort(
                regular_bucket.begin() + regular_keep,
                regular_bucket.end(),
                compare_candidate);
            const int regular_remaining =
                std::min(
                    remaining,
                    static_cast<int>(regular_bucket.size()) - regular_keep);
            for (int i = 0; i < regular_remaining; ++i)
                trimmed.push_back(regular_bucket[regular_keep + i]);
            remaining -= regular_remaining;
        }
        if (remaining > 0 &&
            static_cast<int>(far_bucket.size()) > far_keep)
        {
            std::sort(
                far_bucket.begin() + far_keep,
                far_bucket.end(),
                compare_candidate);
            const int far_remaining =
                std::min(
                    remaining,
                    static_cast<int>(far_bucket.size()) - far_keep);
            for (int i = 0; i < far_remaining; ++i)
                trimmed.push_back(far_bucket[far_keep + i]);
            remaining -= far_remaining;
        }
        if (remaining > 0 &&
            static_cast<int>(reserved_bucket.size()) > reserved_keep)
        {
            std::sort(
                reserved_bucket.begin() + reserved_keep,
                reserved_bucket.end(),
                compare_candidate);
            const int reserved_remaining =
                std::min(
                    remaining,
                    static_cast<int>(reserved_bucket.size()) - reserved_keep);
            for (int i = 0; i < reserved_remaining; ++i)
                trimmed.push_back(reserved_bucket[reserved_keep + i]);
        }
    }
    frontier = std::move(trimmed);
    LORR_PROFILE_ADD(
        "combined.planner.huge_unopened_close_reserve_seen",
        static_cast<int>(reserved_bucket.size()));
    LORR_PROFILE_ADD(
        "combined.planner.huge_unopened_close_reserve_kept",
        reserved_keep);
    LORR_PROFILE_ADD(
        "combined.planner.huge_unopened_close_reserve_max_distance",
        reserve_max_distance);
    if (env_flag_enabled("LORR_HUGE_UNOPENED_CLOSE_RESERVE_STDOUT", false))
    {
        std::cout << "[LORR_HUGE_UNOPENED_CLOSE_RESERVE]"
                  << " timestep=" << reserve_now
                  << " active_cap=" << active_cap
                  << " enabled="
                  << (late_unopened_close_reserve_enabled ? "late" : "early")
                  << " budget=" << reserve_budget
                  << " max_distance=" << reserve_max_distance
                  << " reserved_seen="
                  << static_cast<int>(reserved_bucket.size())
                  << " reserved_kept=" << reserved_keep
                  << " far_seen=" << static_cast<int>(far_bucket.size())
                  << " far_kept=" << far_keep
                  << " regular_seen="
                  << static_cast<int>(regular_bucket.size())
                  << " total_kept=" << static_cast<int>(frontier.size())
                  << std::endl;
    }
}

std::vector<int> initialize_large_instance_simulated_task_indices(
    const SharedEnvironment& env)
{
    std::vector<int> indices(env.num_of_agents, -1);
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id >= static_cast<int>(env.curr_task_schedule.size()))
            continue;
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }
        indices[agent_id] = task.idx_next_loc;
    }
    return indices;
}

std::vector<int> count_large_instance_staged_nonwait_actions(
    const SharedEnvironment& env)
{
    std::vector<int> counts(env.num_of_agents, 0);
    for (int agent_id = 0;
         agent_id < env.num_of_agents &&
         agent_id < static_cast<int>(env.staged_actions.size());
         ++agent_id)
    {
        int count = 0;
        for (Action action : env.staged_actions[agent_id])
        {
            if (action != Action::W && action != Action::NA)
                count += 1;
        }
        counts[agent_id] = count;
    }
    return counts;
}

void advance_large_instance_simulated_task_indices(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<int>& simulated_task_indices,
    int& simulated_advances)
{
    for (int agent_id = 0;
         agent_id < env.num_of_agents &&
         agent_id < static_cast<int>(simulated_states.size()) &&
         agent_id < static_cast<int>(simulated_task_indices.size());
         ++agent_id)
    {
        int& task_index = simulated_task_indices[agent_id];
        if (task_index < 0 ||
            agent_id >= static_cast<int>(env.curr_task_schedule.size()))
        {
            continue;
        }
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        while (task_index >= 0 &&
               task_index < static_cast<int>(task.locations.size()) &&
               simulated_states[agent_id].location == task.locations[task_index])
        {
            task_index += 1;
            simulated_advances += 1;
        }
    }
}

std::vector<PlannerFrontierCandidate>
collect_large_instance_simulated_task_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& states,
    const std::vector<int>& simulated_task_indices,
    bool require_corridor_for_continuation,
    const std::vector<int>& staged_nonwait_counts,
    int max_staged_nonwait_for_continuation)
{
    std::vector<PlannerFrontierCandidate> frontier;
    frontier.reserve(env.num_of_agents);
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id >= static_cast<int>(states.size()) ||
            agent_id >= static_cast<int>(simulated_task_indices.size()) ||
            agent_id >= static_cast<int>(env.curr_task_schedule.size()))
        {
            continue;
        }
        const int task_index = simulated_task_indices[agent_id];
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task_index < 0 ||
            task_index >= static_cast<int>(task.locations.size()))
        {
            continue;
        }
        if (task_index > task.idx_next_loc)
        {
            const bool has_corridor =
                large_instance_has_active_requester_corridor(
                    env, agent_id, task_id, task.idx_next_loc);
            const bool has_staged_slack =
                max_staged_nonwait_for_continuation >= 0 &&
                agent_id < static_cast<int>(staged_nonwait_counts.size()) &&
                staged_nonwait_counts[agent_id] <=
                    max_staged_nonwait_for_continuation;
            if (require_corridor_for_continuation &&
                !has_corridor &&
                !has_staged_slack)
            {
                continue;
            }
        }

        PlannerFrontierCandidate candidate;
        candidate.agent_id = agent_id;
        candidate.agent_location = states[agent_id].location;
        candidate.goal_location = task.locations[task_index];
        candidate.task_frontier_simulated_continuation =
            task_index > task.idx_next_loc;
        frontier.push_back(candidate);
    }
    return frontier;
}

void apply_large_instance_simulated_task_frontier_continuation(
    const SharedEnvironment& env,
    const std::vector<State>& states,
    const std::vector<int>& simulated_task_indices,
    bool require_corridor_for_continuation,
    const std::vector<int>& staged_nonwait_counts,
    int max_staged_nonwait_for_continuation,
    bool final_target_only,
    int max_target_distance,
    std::vector<PlannerFrontierCandidate>& frontier)
{
    for (PlannerFrontierCandidate& candidate : frontier)
    {
        const int agent_id = candidate.agent_id;
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(states.size()) ||
            agent_id >= static_cast<int>(simulated_task_indices.size()) ||
            agent_id >= static_cast<int>(env.curr_task_schedule.size()))
        {
            continue;
        }
        const int task_index = simulated_task_indices[agent_id];
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task_index <= task.idx_next_loc ||
            task_index < 0 ||
            task_index >= static_cast<int>(task.locations.size()))
        {
            continue;
        }
        if (final_target_only &&
            task_index + 1 < static_cast<int>(task.locations.size()))
        {
            continue;
        }
        const bool has_corridor =
            large_instance_has_active_requester_corridor(
                env, agent_id, task_id, task.idx_next_loc);
        const bool has_staged_slack =
            max_staged_nonwait_for_continuation >= 0 &&
            agent_id < static_cast<int>(staged_nonwait_counts.size()) &&
            staged_nonwait_counts[agent_id] <=
                max_staged_nonwait_for_continuation;
        if (require_corridor_for_continuation &&
            !has_corridor &&
            !has_staged_slack)
        {
            continue;
        }
        const int target_location = task.locations[task_index];
        if (max_target_distance >= 0)
        {
            const int distance =
                large_instance_manhattan_distance(
                    env, states[agent_id].location, target_location);
            if (distance > max_target_distance)
                continue;
        }
        candidate.goal_location = target_location;
        candidate.task_frontier_simulated_continuation = true;
    }
}

bool large_instance_candidate_uses_simulated_task_frontier(
    const SharedEnvironment& env,
    const PlannerFrontierCandidate& candidate,
    const std::vector<int>& simulated_task_indices)
{
    (void)env;
    (void)simulated_task_indices;
    return candidate.task_frontier_simulated_continuation;
}

bool large_instance_noncritical_yield_has_progress_evidence(
    const SharedEnvironment& env,
    const PlannerFrontierCandidate& candidate,
    const LargeInstanceTaskFrontierInfo& requester_info,
    const std::vector<int>& simulated_task_indices,
    bool task_frontier_continuation_enabled)
{
    if (!requester_info.assigned)
        return false;
    if (candidate.task_frontier_handoff)
        return true;
    if (task_frontier_continuation_enabled &&
        large_instance_candidate_uses_simulated_task_frontier(
            env, candidate, simulated_task_indices))
    {
        return true;
    }
    if (large_instance_has_active_requester_corridor(
            env,
            candidate.agent_id,
            requester_info.task_id,
            requester_info.next_index))
    {
        return true;
    }
    return requester_info.final_leg &&
           requester_info.distance_to_next <=
               large_instance_opened_wait_priority_max_distance_for_env(env);
}

struct LargeInstanceYieldStats
{
    int pushes = 0;
    int rotations = 0;
    int forced_moves = 0;
    int active_yields = 0;
    int local_reservations = 0;
    int chain_successes = 0;
    int chain_failures = 0;
    int pre_yield_attempts = 0;
    int pre_yield_successes = 0;
    int pre_yield_failures = 0;
    int critical_requester_attempts = 0;
    int critical_requester_successes = 0;
    int noncritical_yield_skips = 0;
    int requester_corridor_agents = 0;
    int requester_corridor_reservations = 0;
    int requester_corridor_contract_agents = 0;
    int requester_corridor_contract_reservations = 0;
    int requester_corridor_contract_eta_ready_agents = 0;
    int requester_corridor_contract_deadend_agents = 0;
    int requester_corridor_contract_deferred = 0;
    int proactive_requester_candidates = 0;
    int proactive_requester_corridors = 0;
    int proactive_requester_active_limit_skips = 0;
    int early_final_leg_owner_candidates = 0;
    int early_final_leg_owner_corridors = 0;
    int early_final_leg_owner_active_limit_skips = 0;
};

using LargeInstanceLocalReservationTargets =
    std::vector<std::unordered_map<int, int>>;

void accumulate_large_instance_yield_stats(
    LargeInstanceYieldStats& total,
    const LargeInstanceYieldStats& delta)
{
    total.pushes += delta.pushes;
    total.rotations += delta.rotations;
    total.forced_moves += delta.forced_moves;
    total.active_yields += delta.active_yields;
    total.local_reservations += delta.local_reservations;
    total.chain_successes += delta.chain_successes;
    total.chain_failures += delta.chain_failures;
    total.pre_yield_attempts += delta.pre_yield_attempts;
    total.pre_yield_successes += delta.pre_yield_successes;
    total.pre_yield_failures += delta.pre_yield_failures;
    total.critical_requester_attempts += delta.critical_requester_attempts;
    total.critical_requester_successes += delta.critical_requester_successes;
    total.noncritical_yield_skips += delta.noncritical_yield_skips;
    total.requester_corridor_agents += delta.requester_corridor_agents;
    total.requester_corridor_reservations += delta.requester_corridor_reservations;
    total.requester_corridor_contract_agents +=
        delta.requester_corridor_contract_agents;
    total.requester_corridor_contract_reservations +=
        delta.requester_corridor_contract_reservations;
    total.requester_corridor_contract_eta_ready_agents +=
        delta.requester_corridor_contract_eta_ready_agents;
    total.requester_corridor_contract_deadend_agents +=
        delta.requester_corridor_contract_deadend_agents;
    total.requester_corridor_contract_deferred +=
        delta.requester_corridor_contract_deferred;
    total.proactive_requester_candidates += delta.proactive_requester_candidates;
    total.proactive_requester_corridors += delta.proactive_requester_corridors;
    total.proactive_requester_active_limit_skips +=
        delta.proactive_requester_active_limit_skips;
    total.early_final_leg_owner_candidates +=
        delta.early_final_leg_owner_candidates;
    total.early_final_leg_owner_corridors +=
        delta.early_final_leg_owner_corridors;
    total.early_final_leg_owner_active_limit_skips +=
        delta.early_final_leg_owner_active_limit_skips;
}

int count_large_instance_yield_actions(const LargeInstanceYieldStats& stats)
{
    return stats.pushes + stats.rotations + stats.forced_moves;
}

int ratio_milli(int numerator, int denominator)
{
    if (denominator <= 0)
        return 0;
    return static_cast<int>(
        std::max<long long>(
            0,
            std::min<long long>(
                1000,
                (static_cast<long long>(numerator) * 1000LL) / denominator)));
}

bool huge_instance_bounded_plan_rejected_by_quality(
    int selected,
    int actionful,
    int forward,
    int blocked_forward)
{
    if (!huge_instance_bounded_quality_fallback_to_default_enabled())
        return false;

    const int min_selected = huge_instance_bounded_quality_min_selected();
    if (selected < min_selected)
        return false;

    const int actionful_ratio_milli = ratio_milli(actionful, selected);
    const int blocked_ratio_milli = ratio_milli(blocked_forward, forward);
    const int min_actionful_ratio =
        huge_instance_bounded_quality_min_actionful_ratio_milli();
    const int max_blocked_forward_ratio =
        huge_instance_bounded_quality_max_blocked_forward_ratio_milli();

    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_quality_actionful_ratio_milli",
        actionful_ratio_milli);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_quality_blocked_forward_ratio_milli",
        blocked_ratio_milli);

    const bool low_actionful =
        min_actionful_ratio > 0 &&
        actionful_ratio_milli < min_actionful_ratio;
    const bool high_blocked =
        forward > 0 &&
        max_blocked_forward_ratio < 1000 &&
        blocked_ratio_milli > max_blocked_forward_ratio;
    if (low_actionful)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_bounded_quality_reject_low_actionful");
    }
    if (high_blocked)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_bounded_quality_reject_high_blocked");
    }
    return low_actionful || high_blocked;
}

bool large_instance_agent_can_yield(
    int agent_id,
    const std::vector<State>& simulated_states,
    const std::vector<char>& selected_active,
    const std::vector<char>& action_assigned,
    const std::vector<char>& chain_visited,
    bool allow_active_blocker_yield)
{
    return agent_id >= 0 &&
           agent_id < static_cast<int>(simulated_states.size()) &&
           agent_id < static_cast<int>(selected_active.size()) &&
           agent_id < static_cast<int>(action_assigned.size()) &&
           agent_id < static_cast<int>(chain_visited.size()) &&
           (allow_active_blocker_yield || !selected_active[agent_id]) &&
           !action_assigned[agent_id] &&
           !chain_visited[agent_id];
}

bool try_large_instance_displace_blocker_chain(
    int blocker_id,
    int requester_location,
    int remaining_depth,
    int step,
    const SharedEnvironment& env,
    Plan& plan,
    const std::vector<State>& simulated_states,
    std::vector<State>& next_states,
    std::set<int>& reserved_locations,
    std::set<std::pair<int, int>>& accepted_edges,
    std::unordered_map<int, int>& occupant_by_location,
    const std::vector<char>& selected_active,
    std::vector<char>& action_assigned,
    std::vector<char>& chain_visited,
    bool allow_active_blocker_yield,
    LargeInstanceYieldStats& yield_stats)
{
    if (remaining_depth <= 0 ||
        !large_instance_agent_can_yield(
            blocker_id,
            simulated_states,
            selected_active,
            action_assigned,
            chain_visited,
            allow_active_blocker_yield))
    {
        return false;
    }

    chain_visited[blocker_id] = 1;
    const State& blocker_state = simulated_states[blocker_id];
    int blocker_next_location = -1;
    if (!try_forward_next_location(env, blocker_state, blocker_next_location) ||
        blocker_next_location == requester_location)
    {
        chain_visited[blocker_id] = 0;
        return false;
    }

    if (accepted_edges.find(std::make_pair(blocker_next_location, blocker_state.location)) !=
        accepted_edges.end())
    {
        chain_visited[blocker_id] = 0;
        return false;
    }

    if (reserved_locations.find(blocker_next_location) != reserved_locations.end())
    {
        const auto nested_it = occupant_by_location.find(blocker_next_location);
        const int nested_blocker_id =
            nested_it == occupant_by_location.end() ? -1 : nested_it->second;
        if (nested_blocker_id < 0 || nested_blocker_id == blocker_id ||
            !try_large_instance_displace_blocker_chain(
                nested_blocker_id,
                blocker_state.location,
                remaining_depth - 1,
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
                yield_stats))
        {
            chain_visited[blocker_id] = 0;
            return false;
        }
    }

    if (reserved_locations.find(blocker_next_location) != reserved_locations.end())
    {
        chain_visited[blocker_id] = 0;
        return false;
    }

    State blocker_next = rollout_next_state_simple(blocker_state, Action::FW, env);
    if (blocker_next.location != blocker_next_location)
    {
        chain_visited[blocker_id] = 0;
        return false;
    }

    plan.actions[blocker_id][step] = Action::FW;
    next_states[blocker_id] = blocker_next;
    action_assigned[blocker_id] = 1;
    reserved_locations.erase(blocker_state.location);
    occupant_by_location.erase(blocker_state.location);
    reserved_locations.insert(blocker_next.location);
    occupant_by_location[blocker_next.location] = blocker_id;
    accepted_edges.emplace(blocker_state.location, blocker_next.location);
    yield_stats.pushes += 1;
    int goal_location = -1;
    if (large_instance_agent_goal(env, blocker_id, goal_location))
        yield_stats.active_yields += 1;
    chain_visited[blocker_id] = 0;
    return true;
}

bool try_large_instance_rotate_blocker_toward_escape(
    int blocker_id,
    int requester_id,
    int avoid_location,
    int step,
    const SharedEnvironment& env,
    Plan& plan,
    const std::vector<State>& simulated_states,
    std::vector<State>& next_states,
    std::set<int>& reserved_locations,
    std::vector<char>& action_assigned,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_blocker_rotation_yield_enabled())
        return false;
    if (blocker_id < 0 ||
        blocker_id >= static_cast<int>(simulated_states.size()) ||
        blocker_id >= static_cast<int>(action_assigned.size()) ||
        action_assigned[blocker_id])
    {
        return false;
    }

    const State& blocker_state = simulated_states[blocker_id];
    const int best_location = choose_large_instance_escape_location(
        env, blocker_id, requester_id, avoid_location, simulated_states, reserved_locations);

    if (best_location < 0)
        return false;

    Action rotation_action = Action::W;
    if (!try_resolve_action_for_next_location(
            blocker_state, best_location, env, rotation_action) ||
        rotation_action == Action::FW ||
        rotation_action == Action::W)
    {
        return false;
    }

    plan.actions[blocker_id][step] = rotation_action;
    next_states[blocker_id] =
        rollout_next_state_simple(blocker_state, rotation_action, env);
    action_assigned[blocker_id] = 1;
    if (huge_instance_local_reservation_enabled())
    {
        reserved_locations.insert(best_location);
        if (step + 1 < static_cast<int>(local_reservation_targets.size()))
            local_reservation_targets[step + 1][blocker_id] = best_location;
        yield_stats.local_reservations += 1;
    }
    yield_stats.rotations += 1;
    int goal_location = -1;
    if (large_instance_agent_goal(env, blocker_id, goal_location))
        yield_stats.active_yields += 1;
    return true;
}

void record_large_instance_local_reservation(
    int agent_id,
    int target_location,
    int step,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_local_reservation_enabled() ||
        target_location < 0 ||
        step < 0 ||
        step >= static_cast<int>(local_reservation_targets.size()))
    {
        return;
    }

    auto [it, inserted] =
        local_reservation_targets[step].emplace(agent_id, target_location);
    if (!inserted)
        it->second = target_location;
    yield_stats.local_reservations += 1;
}

int large_instance_observed_timestep(const SharedEnvironment& env)
{
    return env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
}

struct LargeInstanceOpenedFrontierWaitSummary
{
    int agents = 0;
    int ready_agents = 0;
    int late_final_leg_extended_agents = 0;
};

LargeInstanceOpenedFrontierWaitSummary
refresh_large_instance_opened_frontier_waits(const SharedEnvironment& env)
{
    LargeInstanceOpenedFrontierWaitSummary summary;
    if (!huge_instance_task_frontier_opened_wait_priority_enabled() ||
        env.num_of_agents < 5000 ||
        env.map.size() < 1000000)
    {
        large_instance_opened_frontier_waits.clear();
        return summary;
    }

    const int now = large_instance_observed_timestep(env);
    const int base_max_distance =
        large_instance_opened_wait_priority_max_distance_for_env(env);
    const int ready_threshold =
        huge_instance_task_frontier_opened_wait_priority_threshold_ticks();
    const bool require_empty_staged =
        huge_instance_task_frontier_opened_wait_require_empty_staged();
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id >= static_cast<int>(env.curr_task_schedule.size()))
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        if (task.idx_next_loc <= 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        const bool curr_delayed =
            agent_id < static_cast<int>(env.curr_states.size()) &&
            env.curr_states[agent_id].delay.inDelay;
        const bool system_delayed =
            agent_id < static_cast<int>(env.system_states.size()) &&
            env.system_states[agent_id].delay.inDelay;
        if (curr_delayed || system_delayed)
            continue;

        if (require_empty_staged &&
            !large_instance_agent_staged_actions_empty(env, agent_id))
        {
            continue;
        }
        if (large_instance_agent_staged_nonwait_count(env, agent_id, 0) > 0)
            continue;

        const int requester_location =
            large_instance_requester_eta_location(env, agent_id);
        const int target_location = task.locations[task.idx_next_loc];
        const int distance_to_next =
            large_instance_manhattan_distance(
                env, requester_location, target_location);
        const bool final_leg =
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        const int previous_wait_age =
            large_instance_opened_frontier_wait_age(
                env,
                agent_id,
                task_id,
                task.idx_next_loc,
                target_location);
        const int max_distance =
            large_instance_opened_wait_priority_max_distance_for_candidate(
                env,
                final_leg,
                previous_wait_age);
        if (distance_to_next > max_distance)
            continue;
        if (max_distance > base_max_distance &&
            distance_to_next > base_max_distance)
        {
            summary.late_final_leg_extended_agents += 1;
        }

        LargeInstanceOpenedFrontierWait& wait =
            large_instance_opened_frontier_waits[agent_id];
        if (wait.task_id != task_id ||
            wait.task_index != task.idx_next_loc ||
            wait.target_location != target_location)
        {
            wait.task_id = task_id;
            wait.task_index = task.idx_next_loc;
            wait.target_location = target_location;
            wait.first_empty_timestep = now;
        }
        wait.last_seen_timestep = now;

        summary.agents += 1;
        if (now - wait.first_empty_timestep >= ready_threshold)
            summary.ready_agents += 1;
    }

    for (auto it = large_instance_opened_frontier_waits.begin();
         it != large_instance_opened_frontier_waits.end();)
    {
        if (it->second.last_seen_timestep != now)
            it = large_instance_opened_frontier_waits.erase(it);
        else
            ++it;
    }
    return summary;
}

void update_large_instance_task_progress_observer(const SharedEnvironment& env)
{
    const int now = large_instance_observed_timestep(env);
    std::unordered_map<int, int> current_indices;
    current_indices.reserve(env.task_pool.size() * 2 + 1);
    for (const auto& [task_id, task] : env.task_pool)
        current_indices[task_id] = task.idx_next_loc;

    if (large_instance_task_progress_observer_initialized)
    {
        bool saw_event = false;
        for (const auto& [task_id, index] : current_indices)
        {
            const auto previous = large_instance_last_task_indices.find(task_id);
            if (previous != large_instance_last_task_indices.end() &&
                index > previous->second)
            {
                saw_event = true;
                break;
            }
        }
        if (!saw_event)
        {
            for (const auto& [task_id, previous_index] :
                 large_instance_last_task_indices)
            {
                (void) previous_index;
                if (current_indices.find(task_id) == current_indices.end())
                {
                    saw_event = true;
                    break;
                }
            }
        }
        if (saw_event)
            large_instance_last_any_task_event_timestep = now;
    }

    large_instance_last_task_indices.swap(current_indices);
    large_instance_task_progress_observer_initialized = true;
}

bool large_instance_probe_requester_task_progressed(
    const SharedEnvironment& env,
    const LargeInstanceYieldConversionProbe& probe)
{
    const auto task_it = env.task_pool.find(probe.task_id);
    if (task_it == env.task_pool.end())
        return true;
    return task_it->second.idx_next_loc > probe.start_task_index;
}

int large_instance_probe_target_location(
    const SharedEnvironment& env,
    const LargeInstanceYieldConversionProbe& probe)
{
    const auto task_it = env.task_pool.find(probe.task_id);
    if (task_it == env.task_pool.end())
        return -1;
    const Task& task = task_it->second;
    if (probe.start_task_index < 0 ||
        probe.start_task_index >= static_cast<int>(task.locations.size()) ||
        task.idx_next_loc != probe.start_task_index)
    {
        return -1;
    }
    return task.locations[probe.start_task_index];
}

void refresh_large_instance_yield_conversion_probes(const SharedEnvironment& env)
{
    if (large_instance_yield_conversion_probes.empty())
        return;

    const int now = large_instance_observed_timestep(env);
    std::vector<LargeInstanceYieldConversionProbe> retained;
    retained.reserve(large_instance_yield_conversion_probes.size());

    for (LargeInstanceYieldConversionProbe probe :
         large_instance_yield_conversion_probes)
    {
        const int age = now - probe.start_timestep;
        const bool requester_progressed =
            large_instance_probe_requester_task_progressed(env, probe);
        const bool any_progressed =
            large_instance_last_any_task_event_timestep > probe.start_timestep &&
            large_instance_last_any_task_event_timestep <= now;
        const bool requester_curr_in_delay =
            probe.requester_id >= 0 &&
            probe.requester_id < static_cast<int>(env.curr_states.size()) &&
            env.curr_states[probe.requester_id].delay.inDelay;
        const bool requester_system_in_delay =
            probe.requester_id >= 0 &&
            probe.requester_id < static_cast<int>(env.system_states.size()) &&
            env.system_states[probe.requester_id].delay.inDelay;
        const bool requester_in_delay =
            requester_curr_in_delay || requester_system_in_delay;
        if (probe.requester_delay_sample_timestep < 0)
            probe.requester_delay_sample_timestep = probe.start_timestep;
        const int delay_sample_delta =
            std::max(0, now - probe.requester_delay_sample_timestep);
        if (delay_sample_delta > 0 &&
            (probe.requester_delay_sample_in_delay || requester_in_delay))
        {
            probe.requester_observed_delay_ticks += delay_sample_delta;
        }
        probe.requester_delay_sample_timestep = now;
        probe.requester_delay_sample_in_delay = requester_in_delay;
        const int delay_adjusted_age =
            std::max(0, age - probe.requester_observed_delay_ticks);
        const int delay_adjusted_eta_due_age =
            probe.start_min_eta_ticks < std::numeric_limits<int>::max() / 8
                ? delay_adjusted_age - probe.start_min_eta_ticks
                : std::numeric_limits<int>::max() / 4;
        if (!probe.requester_eta_due_probe_started &&
            probe.start_min_eta_ticks < std::numeric_limits<int>::max() / 8 &&
            age >= probe.start_min_eta_ticks)
        {
            probe.requester_eta_due_probe_started = true;
            probe.requester_eta_due_start_timestep =
                probe.start_timestep + probe.start_min_eta_ticks;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_eta_due_probes += 1;
        }
        if (probe.requester_eta_due_probe_started &&
            !probe.requester_eta_due_delay_seen &&
            requester_in_delay &&
            now - probe.requester_eta_due_start_timestep <=
                huge_instance_requester_reachable_window_ticks())
        {
            probe.requester_eta_due_delay_seen = true;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_eta_due_delayed += 1;
        }
        if (!probe.requester_reachable50_probe_started && !requester_progressed &&
            probe.requester_id >= 0)
        {
            const int target_location =
                large_instance_probe_target_location(env, probe);
            const int requester_location =
                large_instance_requester_eta_location(env, probe.requester_id);
            const int min_eta_ticks =
                target_location >= 0 && requester_location >= 0
                    ? large_instance_exact_requester_eta_ticks(
                          env,
                          requester_location,
                          target_location)
                    : std::numeric_limits<int>::max() / 4;
            if (min_eta_ticks <=
                huge_instance_requester_reachable_window_ticks() +
                    huge_instance_requester_reachable_probe_margin_ticks())
            {
                probe.requester_reachable50_probe_started = true;
                probe.requester_reachable50_start_timestep = now;
                probe.requester_reachable50_start_min_eta_ticks = min_eta_ticks;
                probe.requester_reachable50_start_observed_delay_ticks =
                    probe.requester_observed_delay_ticks;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_reachable50_probes += 1;
            }
        }
        if (probe.requester_reachable50_probe_started &&
            !probe.requester_reachable50_delay_seen &&
            requester_in_delay &&
            now - probe.requester_reachable50_start_timestep <=
                huge_instance_requester_reachable_window_ticks() +
                    huge_instance_requester_reachable_probe_margin_ticks())
        {
            probe.requester_reachable50_delay_seen = true;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_reachable50_delayed += 1;
        }

        if (requester_progressed)
        {
            if (!probe.requester_task_event_10 && age <= 10)
            {
                probe.requester_task_event_10 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_task_event_10 += 1;
            }
            if (!probe.requester_task_event_50 && age <= 50)
            {
                probe.requester_task_event_50 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_task_event_50 += 1;
            }
            if (!probe.requester_task_event_200 && age <= 200)
            {
                probe.requester_task_event_200 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_task_event_200 += 1;
            }
            if (!probe.requester_task_event_300 && age <= 300)
            {
                probe.requester_task_event_300 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_task_event_300 += 1;
            }
            if (!probe.requester_eta_slack50_task_event &&
                probe.start_min_eta_ticks < std::numeric_limits<int>::max() / 8 &&
                age <= probe.start_min_eta_ticks +
                    huge_instance_requester_reachable_window_ticks())
            {
                probe.requester_eta_slack50_task_event = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_eta_slack50_task_event += 1;
            }
            if (!probe.requester_delay_adjusted_eta_slack50_task_event &&
                probe.start_min_eta_ticks < std::numeric_limits<int>::max() / 8 &&
                delay_adjusted_age <= probe.start_min_eta_ticks +
                    huge_instance_requester_reachable_window_ticks())
            {
                probe.requester_delay_adjusted_eta_slack50_task_event = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_delay_adjusted_eta_slack50_task_event +=
                    1;
            }
            if (probe.requester_eta_due_probe_started &&
                !probe.requester_eta_due_task_event_10 &&
                now - probe.requester_eta_due_start_timestep <= 10)
            {
                probe.requester_eta_due_task_event_10 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_eta_due_task_event_10 += 1;
            }
            if (probe.requester_eta_due_probe_started &&
                !probe.requester_eta_due_task_event_50 &&
                now - probe.requester_eta_due_start_timestep <=
                    huge_instance_requester_reachable_window_ticks())
            {
                probe.requester_eta_due_task_event_50 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_eta_due_task_event_50 += 1;
            }
            if (probe.requester_eta_due_probe_started &&
                !probe.requester_eta_due_delay_adjusted_task_event_50 &&
                delay_adjusted_eta_due_age <=
                    huge_instance_requester_reachable_window_ticks())
            {
                probe.requester_eta_due_delay_adjusted_task_event_50 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_eta_due_delay_adjusted_task_event_50 +=
                    1;
            }
            if (probe.requester_reachable50_probe_started &&
                !probe.requester_reachable50_task_event_50 &&
                now - probe.requester_reachable50_start_timestep <=
                    huge_instance_requester_reachable_window_ticks())
            {
                probe.requester_reachable50_task_event_50 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_reachable50_task_event_50 +=
                    1;
            }
            if (probe.requester_reachable50_probe_started &&
                !probe.requester_reachable50_task_event_50_with_margin &&
                now - probe.requester_reachable50_start_timestep <=
                    huge_instance_requester_reachable_window_ticks() +
                        huge_instance_requester_reachable_probe_margin_ticks())
            {
                probe.requester_reachable50_task_event_50_with_margin = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_reachable50_task_event_50_with_margin +=
                    1;
            }
            if (probe.requester_reachable50_probe_started &&
                !probe.requester_reachable50_eta_slack_task_event &&
                probe.requester_reachable50_start_min_eta_ticks <
                    std::numeric_limits<int>::max() / 8 &&
                now - probe.requester_reachable50_start_timestep <=
                    probe.requester_reachable50_start_min_eta_ticks +
                        huge_instance_requester_reachable_probe_margin_ticks())
            {
                probe.requester_reachable50_eta_slack_task_event = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_reachable50_eta_slack_task_event +=
                    1;
            }
            const int reachable_delay_adjusted_age =
                probe.requester_reachable50_probe_started
                    ? std::max(
                          0,
                          now - probe.requester_reachable50_start_timestep -
                              std::max(
                                  0,
                                  probe.requester_observed_delay_ticks -
                                      probe.requester_reachable50_start_observed_delay_ticks))
                    : 0;
            if (probe.requester_reachable50_probe_started &&
                !probe.requester_reachable50_delay_adjusted_eta_slack_task_event &&
                probe.requester_reachable50_start_min_eta_ticks <
                    std::numeric_limits<int>::max() / 8 &&
                reachable_delay_adjusted_age <=
                    probe.requester_reachable50_start_min_eta_ticks +
                        huge_instance_requester_reachable_probe_margin_ticks())
            {
                probe.requester_reachable50_delay_adjusted_eta_slack_task_event = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event +=
                    1;
            }
        }

        if (any_progressed || requester_progressed)
        {
            if (!probe.any_task_event_10 && age <= 10)
            {
                probe.any_task_event_10 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_any_task_event_10 += 1;
            }
            if (!probe.any_task_event_50 && age <= 50)
            {
                probe.any_task_event_50 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_any_task_event_50 += 1;
            }
            if (!probe.any_task_event_200 && age <= 200)
            {
                probe.any_task_event_200 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_any_task_event_200 += 1;
            }
            if (!probe.any_task_event_300 && age <= 300)
            {
                probe.any_task_event_300 = true;
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_any_task_event_300 += 1;
            }
        }

        const bool retain_yield_window =
            age <= 300 && !probe.requester_task_event_300;
        if (probe.requester_eta_due_probe_started &&
            !requester_progressed &&
            !probe.requester_eta_due_expired &&
            now - probe.requester_eta_due_start_timestep >
                huge_instance_requester_reachable_window_ticks())
        {
            probe.requester_eta_due_expired = true;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_eta_due_expired += 1;
        }
        if (probe.requester_eta_due_probe_started &&
            !requester_progressed &&
            !probe.requester_eta_due_delay_adjusted_expired &&
            delay_adjusted_eta_due_age >
                huge_instance_requester_reachable_window_ticks())
        {
            probe.requester_eta_due_delay_adjusted_expired = true;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_eta_due_delay_adjusted_expired +=
                1;
        }
        const bool retain_eta_due_window =
            probe.requester_eta_due_probe_started &&
            !probe.requester_eta_due_task_event_50 &&
            now - probe.requester_eta_due_start_timestep <=
                huge_instance_requester_reachable_window_ticks();
        const bool retain_delay_adjusted_eta_due_window =
            probe.requester_eta_due_probe_started &&
            !probe.requester_eta_due_delay_adjusted_task_event_50 &&
            delay_adjusted_eta_due_age <=
                huge_instance_requester_reachable_window_ticks();
        if (probe.requester_reachable50_probe_started &&
            !requester_progressed &&
            !probe.requester_reachable50_expired &&
            now - probe.requester_reachable50_start_timestep >
                huge_instance_requester_reachable_window_ticks() +
                    huge_instance_requester_reachable_probe_margin_ticks())
        {
            probe.requester_reachable50_expired = true;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_requester_reachable50_expired += 1;
        }
        const bool retain_reachable_window =
            probe.requester_reachable50_probe_started &&
            !probe.requester_reachable50_task_event_50_with_margin &&
            !probe.requester_reachable50_eta_slack_task_event &&
            !probe.requester_reachable50_delay_adjusted_eta_slack_task_event &&
            now - probe.requester_reachable50_start_timestep <=
                std::max(
                    huge_instance_requester_reachable_window_ticks() +
                        huge_instance_requester_reachable_probe_margin_ticks(),
                    probe.requester_reachable50_start_min_eta_ticks +
                        huge_instance_requester_reachable_probe_margin_ticks());
        const bool retain_probe =
            retain_yield_window || retain_eta_due_window ||
            retain_delay_adjusted_eta_due_window || retain_reachable_window;
        if (retain_probe)
        {
            if (probe.requester_eta_due_probe_started && !requester_progressed)
            {
                external_planner_diagnostics_accumulator
                    .huge_bounded_yield_success_requester_eta_due_pending += 1;
            }
            retained.push_back(probe);
        }
    }

    large_instance_yield_conversion_probes.swap(retained);
    external_planner_diagnostics_accumulator.huge_bounded_yield_success_pending =
        static_cast<std::int64_t>(large_instance_yield_conversion_probes.size());
}

void refresh_large_instance_requester_corridors(const SharedEnvironment& env)
{
    if (large_instance_requester_corridors.empty())
        return;

    const int now = large_instance_observed_timestep(env);
    for (auto it = large_instance_requester_corridors.begin();
         it != large_instance_requester_corridors.end();)
    {
        const LargeInstanceRequesterCorridor& corridor = it->second;
        const auto task_it = env.task_pool.find(corridor.task_id);
        const bool expired = corridor.expire_timestep < now;
        const bool task_missing = task_it == env.task_pool.end();
        const bool task_progressed =
            !task_missing && task_it->second.idx_next_loc != corridor.task_index;
        const bool task_target_changed =
            !task_missing &&
            corridor.task_index >= 0 &&
            corridor.task_index < static_cast<int>(task_it->second.locations.size()) &&
            task_it->second.locations[corridor.task_index] != corridor.target_location;

        if (expired || task_missing || task_progressed || task_target_changed)
            it = large_instance_requester_corridors.erase(it);
        else
            ++it;
    }
}

bool record_large_instance_requester_corridor(
    const SharedEnvironment& env,
    int requester_id)
{
    if (requester_id < 0 ||
        requester_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return false;
    }

    const int task_id = env.curr_task_schedule[requester_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return false;

    const Task& task = task_it->second;
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return false;
    }

    const bool was_active =
        large_instance_has_active_requester_corridor(
            env, requester_id, task_id, task.idx_next_loc);
    LargeInstanceRequesterCorridor corridor;
    corridor.agent_id = requester_id;
    corridor.task_id = task_id;
    corridor.task_index = task.idx_next_loc;
    corridor.target_location = task.locations[task.idx_next_loc];
    const int requester_location =
        large_instance_requester_eta_location(env, requester_id);
    const int min_eta_ticks =
        large_instance_exact_requester_eta_ticks(
            env, requester_location, corridor.target_location);
    if (min_eta_ticks >= std::numeric_limits<int>::max() / 8)
        return false;
    const int now = large_instance_observed_timestep(env);
    corridor.eta_due_timestep = now + min_eta_ticks;
    const int ttl =
        std::max(
            huge_instance_requester_corridor_ttl(),
            std::min(
                450,
                min_eta_ticks + huge_instance_requester_reachable_window_ticks() +
                    huge_instance_requester_eta_due_corridor_extension()));
    corridor.expire_timestep = now + ttl;
    large_instance_requester_corridors[requester_id] = corridor;
    return !was_active;
}

int count_large_instance_active_requester_corridors(const SharedEnvironment& env)
{
    int active_count = 0;
    for (const auto& [agent_id, corridor] : large_instance_requester_corridors)
    {
        if (large_instance_has_active_requester_corridor(
                env, agent_id, corridor.task_id, corridor.task_index))
        {
            active_count += 1;
        }
    }
    return active_count;
}

struct LargeInstanceProactiveRequesterCandidate
{
    int agent_id = -1;
    int priority_score = 0;
    int min_eta_ticks = std::numeric_limits<int>::max() / 4;
    int distance_to_next = std::numeric_limits<int>::max() / 4;
};

bool iron_early_final_leg_corridor_owner_enabled()
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_ENABLE",
               false);
}

int iron_early_final_leg_corridor_owner_budget()
{
    int value = 16;
    env_override_int(
        "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_BUDGET",
        value);
    return std::max(0, std::min(256, value));
}

int iron_early_final_leg_corridor_owner_active_limit()
{
    int value = 64;
    env_override_int(
        "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_ACTIVE_LIMIT",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_early_final_leg_corridor_owner_min_distance()
{
    int value = 64;
    env_override_int(
        "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_early_final_leg_corridor_owner_max_eta_ticks()
{
    int value = 450;
    env_override_int(
        "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_MAX_ETA_TICKS",
        value);
    return std::max(1, std::min(2000, value));
}

int iron_early_final_leg_corridor_owner_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

bool iron_early_final_leg_corridor_owner_stdout_enabled()
{
    return iron_early_final_leg_corridor_owner_enabled() &&
           env_flag_enabled(
               "LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER_STDOUT",
               false);
}

void seed_iron_early_final_leg_corridor_owners(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const std::vector<PlannerFrontierCandidate>& frontier,
    LargeInstanceYieldStats& yield_stats)
{
    if (!iron_early_final_leg_corridor_owner_enabled())
        return;

    const int observed = large_instance_observed_timestep(env);
    if (observed < iron_early_final_leg_corridor_owner_start_timestep())
        return;

    const int create_limit = iron_early_final_leg_corridor_owner_budget();
    const int active_limit = iron_early_final_leg_corridor_owner_active_limit();
    if (create_limit <= 0 || active_limit <= 0 || frontier.empty())
        return;

    int active_corridors = count_large_instance_active_requester_corridors(env);
    if (active_corridors >= active_limit)
    {
        yield_stats.early_final_leg_owner_active_limit_skips +=
            static_cast<int>(frontier.size());
        return;
    }

    const int min_distance =
        iron_early_final_leg_corridor_owner_min_distance();
    const int max_eta_ticks =
        iron_early_final_leg_corridor_owner_max_eta_ticks();
    std::vector<LargeInstanceProactiveRequesterCandidate> candidates;
    candidates.reserve(std::min(static_cast<int>(frontier.size()), active_limit));
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const int agent_id = candidate.agent_id;
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(simulated_states.size()) ||
            large_instance_has_active_requester_corridor(env, agent_id))
        {
            continue;
        }

        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(
                env, agent_id, simulated_states[agent_id]);
        if (!info.assigned || !info.final_leg || info.next_index <= 0 ||
            info.next_location < 0 || info.distance_to_next < min_distance)
        {
            continue;
        }

        const State& eta_state =
            large_instance_requester_eta_state(
                env, agent_id, simulated_states[agent_id]);
        const int min_eta_ticks =
            large_instance_exact_requester_eta_ticks(
                env, eta_state.location, info.next_location);
        if (min_eta_ticks > max_eta_ticks)
            continue;

        LargeInstanceProactiveRequesterCandidate owner_candidate;
        owner_candidate.agent_id = agent_id;
        owner_candidate.priority_score = info.priority_score;
        owner_candidate.min_eta_ticks = min_eta_ticks;
        owner_candidate.distance_to_next = info.distance_to_next;
        candidates.push_back(owner_candidate);
    }

    yield_stats.early_final_leg_owner_candidates +=
        static_cast<int>(candidates.size());
    if (candidates.empty())
        return;

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const LargeInstanceProactiveRequesterCandidate& lhs,
           const LargeInstanceProactiveRequesterCandidate& rhs) {
            if (lhs.priority_score != rhs.priority_score)
                return lhs.priority_score > rhs.priority_score;
            if (lhs.distance_to_next != rhs.distance_to_next)
                return lhs.distance_to_next > rhs.distance_to_next;
            if (lhs.min_eta_ticks != rhs.min_eta_ticks)
                return lhs.min_eta_ticks < rhs.min_eta_ticks;
            return lhs.agent_id < rhs.agent_id;
        });

    int created = 0;
    for (const LargeInstanceProactiveRequesterCandidate& candidate :
         candidates)
    {
        if (created >= create_limit || active_corridors >= active_limit)
            break;
        if (record_large_instance_requester_corridor(env, candidate.agent_id))
        {
            created += 1;
            active_corridors += 1;
        }
    }
    yield_stats.early_final_leg_owner_corridors += created;
    yield_stats.early_final_leg_owner_active_limit_skips +=
        std::max(0, static_cast<int>(candidates.size()) - created);

    if (iron_early_final_leg_corridor_owner_stdout_enabled())
    {
        std::cout << "[LORR_IRON_EARLY_FINAL_LEG_CORRIDOR_OWNER]"
                  << " timestep=" << observed
                  << " frontier=" << frontier.size()
                  << " candidates=" << candidates.size()
                  << " created=" << created
                  << " active_corridors=" << active_corridors
                  << " min_distance=" << min_distance
                  << " max_eta_ticks=" << max_eta_ticks
                  << std::endl;
    }
}

void seed_large_instance_proactive_requester_corridors(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const std::vector<PlannerFrontierCandidate>& frontier,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_proactive_requester_corridor_enabled())
        return;

    const int create_limit = huge_instance_proactive_requester_corridor_limit();
    const int active_limit =
        huge_instance_proactive_requester_corridor_active_limit();
    if (create_limit <= 0 || active_limit <= 0 || frontier.empty())
        return;

    int active_corridors = count_large_instance_active_requester_corridors(env);
    if (active_corridors >= active_limit)
    {
        yield_stats.proactive_requester_active_limit_skips +=
            static_cast<int>(frontier.size());
        return;
    }

    const int max_eta_ticks =
        huge_instance_proactive_requester_corridor_max_eta_ticks();
    std::vector<LargeInstanceProactiveRequesterCandidate> candidates;
    candidates.reserve(std::min(static_cast<int>(frontier.size()), active_limit));
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const int agent_id = candidate.agent_id;
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(simulated_states.size()))
        {
            continue;
        }
        if (large_instance_has_active_requester_corridor(env, agent_id))
            continue;

        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(
                env, agent_id, simulated_states[agent_id]);
        if (!info.assigned || !info.final_leg || info.next_index <= 0 ||
            info.next_location < 0)
        {
            continue;
        }

        const State& eta_state =
            large_instance_requester_eta_state(
                env, agent_id, simulated_states[agent_id]);
        const int min_eta_ticks =
            large_instance_exact_requester_eta_ticks(
                env, eta_state.location, info.next_location);
        if (min_eta_ticks > max_eta_ticks)
            continue;

        LargeInstanceProactiveRequesterCandidate proactive_candidate;
        proactive_candidate.agent_id = agent_id;
        proactive_candidate.priority_score = info.priority_score;
        proactive_candidate.min_eta_ticks = min_eta_ticks;
        proactive_candidate.distance_to_next = info.distance_to_next;
        candidates.push_back(proactive_candidate);
    }

    yield_stats.proactive_requester_candidates +=
        static_cast<int>(candidates.size());
    if (candidates.empty())
        return;

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const LargeInstanceProactiveRequesterCandidate& lhs,
           const LargeInstanceProactiveRequesterCandidate& rhs) {
            if (lhs.priority_score != rhs.priority_score)
                return lhs.priority_score > rhs.priority_score;
            if (lhs.min_eta_ticks != rhs.min_eta_ticks)
                return lhs.min_eta_ticks < rhs.min_eta_ticks;
            if (lhs.distance_to_next != rhs.distance_to_next)
                return lhs.distance_to_next < rhs.distance_to_next;
            return lhs.agent_id < rhs.agent_id;
        });

    int created = 0;
    for (const LargeInstanceProactiveRequesterCandidate& candidate :
         candidates)
    {
        if (created >= create_limit || active_corridors >= active_limit)
            break;
        if (record_large_instance_requester_corridor(env, candidate.agent_id))
        {
            created += 1;
            active_corridors += 1;
        }
    }
    yield_stats.proactive_requester_corridors += created;
    yield_stats.proactive_requester_active_limit_skips +=
        std::max(0, static_cast<int>(candidates.size()) - created);
}

void record_large_instance_yield_conversion_probe(
    const SharedEnvironment& env,
    int requester_id,
    bool record_requester_corridor = true)
{
    if (requester_id < 0 ||
        requester_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return;
    }

    const int task_id = env.curr_task_schedule[requester_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return;

    LargeInstanceYieldConversionProbe probe;
    probe.requester_id = requester_id;
    probe.task_id = task_id;
    probe.start_task_index = task_it->second.idx_next_loc;
    probe.start_timestep = large_instance_observed_timestep(env);
    probe.requester_delay_sample_timestep = probe.start_timestep;
    int planner_location = -1;
    if (requester_id >= 0 &&
        requester_id < static_cast<int>(env.curr_states.size()))
    {
        planner_location = env.curr_states[requester_id].location;
    }
    const int requester_location =
        large_instance_requester_eta_location(env, requester_id);
    const bool requester_curr_in_delay =
        requester_id >= 0 &&
        requester_id < static_cast<int>(env.curr_states.size()) &&
        env.curr_states[requester_id].delay.inDelay;
    const bool requester_system_in_delay =
        requester_id >= 0 &&
        requester_id < static_cast<int>(env.system_states.size()) &&
        env.system_states[requester_id].delay.inDelay;
    probe.requester_delay_sample_in_delay =
        requester_curr_in_delay || requester_system_in_delay;
    int target_location = -1;
    if (probe.start_task_index >= 0 &&
        probe.start_task_index < static_cast<int>(task_it->second.locations.size()))
    {
        target_location = task_it->second.locations[probe.start_task_index];
        probe.start_min_eta_ticks =
            large_instance_exact_requester_eta_ticks(
                env, requester_location, target_location);
    }
    for (const LargeInstanceYieldConversionProbe& existing :
         large_instance_yield_conversion_probes)
    {
        if (existing.requester_id == probe.requester_id &&
            existing.task_id == probe.task_id &&
            existing.start_task_index == probe.start_task_index)
        {
            if (record_requester_corridor)
                record_large_instance_requester_corridor(env, requester_id);
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_duplicate_skips += 1;
            external_planner_diagnostics_accumulator
                .huge_bounded_yield_success_pending =
                static_cast<std::int64_t>(
                    large_instance_yield_conversion_probes.size());
            return;
        }
    }
    large_instance_yield_conversion_probes.push_back(probe);
    if (record_requester_corridor)
        record_large_instance_requester_corridor(env, requester_id);
    if (huge_instance_yield_trace_enabled())
    {
        int distance_to_target = -1;
        int planner_distance_to_target = -1;
        int planner_min_eta_ticks = std::numeric_limits<int>::max() / 4;
        if (target_location >= 0)
        {
            distance_to_target = large_instance_manhattan_distance(
                env, requester_location, target_location);
            planner_distance_to_target = large_instance_manhattan_distance(
                env, planner_location, target_location);
            planner_min_eta_ticks =
                large_instance_exact_requester_eta_ticks(
                    env, planner_location, target_location);
        }
        std::cout << "[LORR_HUGE_YIELD_TRACE]"
                  << " timestep=" << probe.start_timestep
                  << " requester=" << requester_id
                  << " task_id=" << task_id
                  << " task_index=" << probe.start_task_index
                  << " requester_location=" << requester_location
                  << " planner_location=" << planner_location
                  << " target_location=" << target_location
                  << " distance_to_target=" << distance_to_target
                  << " planner_distance_to_target=" << planner_distance_to_target
                  << " min_eta_ticks=" << probe.start_min_eta_ticks
                  << " planner_min_eta_ticks=" << planner_min_eta_ticks
                  << std::endl;
    }
    external_planner_diagnostics_accumulator.huge_bounded_yield_success_probes += 1;
    external_planner_diagnostics_accumulator.huge_bounded_yield_success_pending =
        static_cast<std::int64_t>(large_instance_yield_conversion_probes.size());
}

void record_large_instance_requester_frontier_reservations(
    int requester_id,
    int first_target_location,
    int first_step,
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_local_reservation_enabled() ||
        requester_id < 0 ||
        requester_id >= static_cast<int>(simulated_states.size()) ||
        first_target_location < 0)
    {
        return;
    }

    LargeInstanceTaskFrontierInfo requester_info;
    const bool critical =
        large_instance_requester_is_task_critical(
            env, requester_id, simulated_states, &requester_info);
    if (huge_instance_task_frontier_gate_enabled() && !critical)
        return;

    State virtual_state = simulated_states[requester_id];
    int target_location = first_target_location;
    const int lookahead = huge_instance_requester_corridor_lookahead();
    for (int offset = 0; offset < lookahead; ++offset)
    {
        const int reservation_step = first_step + offset;
        if (reservation_step < 0 ||
            reservation_step >= static_cast<int>(local_reservation_targets.size()) ||
            target_location < 0)
        {
            break;
        }

        record_large_instance_local_reservation(
            requester_id,
            target_location,
            reservation_step,
            local_reservation_targets,
            yield_stats);

        Action action = Action::W;
        if (!try_resolve_action_for_next_location(
                virtual_state, target_location, env, action) ||
            action == Action::W)
        {
            break;
        }
        virtual_state = rollout_next_state_simple(virtual_state, action, env);
        if (virtual_state.location == requester_info.next_location)
            break;

        const LargeInstancePreferredStep next_step =
            choose_large_instance_greedy_step(
                virtual_state, requester_info.next_location, env);
        if (!next_step.has_target)
            break;
        target_location = next_step.target_location;
    }
}

void record_large_instance_persistent_requester_corridor_reservations(
    int step,
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_local_reservation_enabled() ||
        large_instance_requester_corridors.empty())
    {
        return;
    }

    const int lookahead = huge_instance_requester_corridor_lookahead();
    for (const auto& [agent_id, corridor] : large_instance_requester_corridors)
    {
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(simulated_states.size()) ||
            agent_id >= static_cast<int>(env.curr_task_schedule.size()) ||
            env.curr_task_schedule[agent_id] != corridor.task_id)
        {
            continue;
        }

        const auto task_it = env.task_pool.find(corridor.task_id);
        if (task_it == env.task_pool.end() ||
            task_it->second.idx_next_loc != corridor.task_index)
        {
            continue;
        }

        State virtual_state = simulated_states[agent_id];
        if (virtual_state.location == corridor.target_location)
            continue;

        const bool eta_ready =
            large_instance_requester_corridor_eta_due(env, agent_id) ||
            large_instance_requester_corridor_eta_near(env, agent_id, virtual_state);
        const int distance_to_target =
            large_instance_manhattan_distance(
                env, virtual_state.location, corridor.target_location);
        const bool deadend_ready =
            task_it->second.idx_next_loc + 1 >=
                static_cast<int>(task_it->second.locations.size()) &&
            distance_to_target <=
                huge_instance_task_frontier_deadend_guided_max_distance();
        if (huge_instance_requester_corridor_contract_enabled() &&
            !eta_ready &&
            !deadend_ready)
        {
            yield_stats.requester_corridor_contract_deferred += 1;
            continue;
        }

        int reservations = 0;
        for (int offset = 0; offset < lookahead; ++offset)
        {
            const int reservation_step = step + offset;
            if (reservation_step < 0 ||
                reservation_step >=
                    static_cast<int>(local_reservation_targets.size()))
            {
                break;
            }

            const LargeInstancePreferredStep next_step =
                choose_large_instance_greedy_step(
                    virtual_state, corridor.target_location, env);
            if (!next_step.has_target)
                break;

            record_large_instance_local_reservation(
                agent_id,
                next_step.target_location,
                reservation_step,
                local_reservation_targets,
                yield_stats);
            reservations += 1;

            Action action = Action::W;
            if (!try_resolve_action_for_next_location(
                    virtual_state, next_step.target_location, env, action) ||
                action == Action::W)
            {
                break;
            }
            virtual_state = rollout_next_state_simple(virtual_state, action, env);
            if (virtual_state.location == corridor.target_location)
                break;
        }

        if (reservations > 0)
        {
            yield_stats.requester_corridor_agents += 1;
            yield_stats.requester_corridor_reservations += reservations;
            if (huge_instance_requester_corridor_contract_enabled())
            {
                yield_stats.requester_corridor_contract_agents += 1;
                yield_stats.requester_corridor_contract_reservations += reservations;
                if (eta_ready)
                    yield_stats.requester_corridor_contract_eta_ready_agents += 1;
                if (deadend_ready)
                    yield_stats.requester_corridor_contract_deadend_agents += 1;
            }
        }
    }
}

int large_instance_local_reservation_priority(
    const SharedEnvironment& env,
    int agent_id,
    const std::vector<State>& simulated_states)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(simulated_states.size()))
    {
        return 0;
    }

    const LargeInstanceTaskFrontierInfo info =
        large_instance_task_frontier_info(env, agent_id, simulated_states[agent_id]);
    int score = info.priority_score;
    if (large_instance_has_active_requester_corridor(env, agent_id))
    {
        const bool eta_ready =
            large_instance_requester_corridor_eta_due(env, agent_id) ||
            large_instance_requester_corridor_eta_near(
                env, agent_id, simulated_states[agent_id]);
        const bool deadend_ready =
            info.assigned &&
            info.final_leg &&
            info.distance_to_next <=
                huge_instance_task_frontier_deadend_guided_max_distance();
        if (huge_instance_requester_corridor_contract_enabled() &&
            !eta_ready &&
            !deadend_ready)
        {
            return score;
        }
        score += 10000;
        if (large_instance_requester_corridor_eta_overdue(env, agent_id))
            score += 35000;
        else if (large_instance_requester_corridor_eta_due(env, agent_id))
            score += 20000;
        else if (eta_ready)
            score += 12000;
        if (deadend_ready)
            score += 8000;
    }
    return score;
}

bool try_large_instance_apply_local_reservation(
    int agent_id,
    int target_location,
    int step,
    int blocker_chain_depth,
    const SharedEnvironment& env,
    Plan& plan,
    const std::vector<State>& simulated_states,
    std::vector<State>& next_states,
    std::set<int>& reserved_locations,
    std::set<std::pair<int, int>>& accepted_edges,
    std::unordered_map<int, int>& occupant_by_location,
    const std::vector<char>& selected_active,
    std::vector<char>& action_assigned,
    bool allow_active_blocker_yield,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (!huge_instance_local_reservation_enabled() ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(simulated_states.size()) ||
        agent_id >= static_cast<int>(action_assigned.size()) ||
        target_location < 0 ||
        target_location >= static_cast<int>(env.map.size()) ||
        action_assigned[agent_id])
    {
        return false;
    }

    const State& prev_state = simulated_states[agent_id];
    Action action = Action::W;
    if (!try_resolve_action_for_next_location(
            prev_state, target_location, env, action) ||
        action == Action::W)
    {
        return false;
    }

    if (action != Action::FW)
    {
        if (reserved_locations.find(target_location) != reserved_locations.end())
            return false;
        plan.actions[agent_id][step] = action;
        next_states[agent_id] = rollout_next_state_simple(prev_state, action, env);
        action_assigned[agent_id] = 1;
        reserved_locations.insert(target_location);
        if (step + 1 < static_cast<int>(local_reservation_targets.size()))
            local_reservation_targets[step + 1][agent_id] = target_location;
        yield_stats.rotations += 1;
        yield_stats.local_reservations += 1;
        int goal_location = -1;
        if (large_instance_agent_goal(env, agent_id, goal_location))
            yield_stats.active_yields += 1;
        return true;
    }

    State candidate_next = rollout_next_state_simple(prev_state, action, env);
    if (candidate_next.location != target_location)
        return false;

    const auto reverse_edge =
        std::make_pair(candidate_next.location, prev_state.location);
    bool blocked =
        reserved_locations.find(candidate_next.location) !=
            reserved_locations.end() ||
        accepted_edges.find(reverse_edge) != accepted_edges.end();
    int blocker_id = -1;
    if (blocked &&
        accepted_edges.find(reverse_edge) == accepted_edges.end())
    {
        const auto blocker_it =
            occupant_by_location.find(candidate_next.location);
        blocker_id =
            blocker_it == occupant_by_location.end() ? -1 : blocker_it->second;
        std::vector<char> chain_visited(action_assigned.size(), 0);
        LargeInstanceYieldStats chain_stats;
        if (blocker_id >= 0 &&
            try_large_instance_displace_blocker_chain(
                blocker_id,
                prev_state.location,
                blocker_chain_depth,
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
                chain_stats))
        {
            accumulate_large_instance_yield_stats(yield_stats, chain_stats);
            yield_stats.chain_successes += 1;
            blocked =
                reserved_locations.find(candidate_next.location) !=
                    reserved_locations.end() ||
                accepted_edges.find(reverse_edge) != accepted_edges.end();
        }
        else if (blocker_id >= 0)
        {
            yield_stats.chain_failures += 1;
        }
    }

    if (blocked && blocker_id >= 0 &&
        accepted_edges.find(reverse_edge) == accepted_edges.end() &&
        large_instance_has_active_requester_corridor(env, agent_id) &&
        (large_instance_requester_corridor_eta_due(env, agent_id) ||
         large_instance_requester_corridor_eta_near(env, agent_id, prev_state)) &&
        try_large_instance_rotate_blocker_toward_escape(
            blocker_id,
            agent_id,
            prev_state.location,
            step,
            env,
            plan,
            simulated_states,
            next_states,
            reserved_locations,
            action_assigned,
            local_reservation_targets,
            yield_stats))
    {
        record_large_instance_requester_frontier_reservations(
            agent_id,
            target_location,
            step + 2,
            env,
            simulated_states,
            local_reservation_targets,
            yield_stats);
        return true;
    }

    if (blocked)
        return false;

    plan.actions[agent_id][step] = action;
    next_states[agent_id] = candidate_next;
    action_assigned[agent_id] = 1;
    reserved_locations.erase(prev_state.location);
    occupant_by_location.erase(prev_state.location);
    reserved_locations.insert(candidate_next.location);
    occupant_by_location[candidate_next.location] = agent_id;
    accepted_edges.emplace(prev_state.location, candidate_next.location);
    yield_stats.forced_moves += 1;
    int goal_location = -1;
    if (large_instance_agent_goal(env, agent_id, goal_location))
        yield_stats.active_yields += 1;
    return true;
}

bool try_large_instance_prepare_blocker_for_target(
    int requester_id,
    int target_location,
    int step,
    int blocker_chain_depth,
    const SharedEnvironment& env,
    Plan& plan,
    const std::vector<State>& simulated_states,
    std::vector<State>& next_states,
    std::set<int>& reserved_locations,
    std::set<std::pair<int, int>>& accepted_edges,
    std::unordered_map<int, int>& occupant_by_location,
    const std::vector<char>& selected_active,
    std::vector<char>& action_assigned,
    bool allow_active_blocker_yield,
    LargeInstanceLocalReservationTargets& local_reservation_targets,
    LargeInstanceYieldStats& yield_stats)
{
    if (requester_id < 0 ||
        requester_id >= static_cast<int>(simulated_states.size()) ||
        target_location < 0 ||
        target_location >= static_cast<int>(env.map.size()))
    {
        return false;
    }

    const auto blocker_it = occupant_by_location.find(target_location);
    const int blocker_id =
        blocker_it == occupant_by_location.end() ? -1 : blocker_it->second;
    if (blocker_id < 0 || blocker_id == requester_id)
        return false;

    LargeInstanceTaskFrontierInfo requester_info;
    const bool requester_critical =
        large_instance_requester_is_task_critical(
            env, requester_id, simulated_states, &requester_info);
    if (huge_instance_task_frontier_gate_enabled() && !requester_critical)
    {
        yield_stats.noncritical_yield_skips += 1;
        return false;
    }
    if (requester_critical)
        yield_stats.critical_requester_attempts += 1;

    yield_stats.pre_yield_attempts += 1;
    const State& requester_state = simulated_states[requester_id];
    std::vector<char> chain_visited(action_assigned.size(), 0);
    LargeInstanceYieldStats step_stats;
    const bool displaced =
        try_large_instance_displace_blocker_chain(
            blocker_id,
            requester_state.location,
            blocker_chain_depth,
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
            step_stats);

    if (displaced)
    {
        step_stats.chain_successes += 1;
        if (requester_critical)
            step_stats.critical_requester_successes += 1;
        const bool record_corridor_for_probe =
            !requester_info.opened_wait_priority ||
            large_instance_has_active_requester_corridor(env, requester_id);
        record_large_instance_yield_conversion_probe(
            env, requester_id, record_corridor_for_probe);
        reserved_locations.insert(target_location);
        record_large_instance_requester_frontier_reservations(
            requester_id,
            target_location,
            step + 1,
            env,
            simulated_states,
            local_reservation_targets,
            step_stats);
        step_stats.pre_yield_successes += 1;
        accumulate_large_instance_yield_stats(yield_stats, step_stats);
        return true;
    }

    step_stats.chain_failures += 1;
    if (try_large_instance_rotate_blocker_toward_escape(
            blocker_id,
            requester_id,
            requester_state.location,
            step,
            env,
            plan,
            simulated_states,
            next_states,
            reserved_locations,
            action_assigned,
            local_reservation_targets,
            step_stats))
    {
        if (step + 2 < static_cast<int>(local_reservation_targets.size()))
        {
            record_large_instance_requester_frontier_reservations(
                requester_id,
                target_location,
                step + 2,
                env,
                simulated_states,
                local_reservation_targets,
                step_stats);
        }
        if (requester_critical)
            step_stats.critical_requester_successes += 1;
        const bool record_corridor_for_probe =
            !requester_info.opened_wait_priority ||
            large_instance_has_active_requester_corridor(env, requester_id);
        record_large_instance_yield_conversion_probe(
            env, requester_id, record_corridor_for_probe);
        step_stats.pre_yield_successes += 1;
        accumulate_large_instance_yield_stats(yield_stats, step_stats);
        return true;
    }

    step_stats.pre_yield_failures += 1;
    accumulate_large_instance_yield_stats(yield_stats, step_stats);
    return false;
}
