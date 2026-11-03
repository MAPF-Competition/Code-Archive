#include "PredictiveGO.h"
#include <cassert>
#include <cmath>
#include <algorithm>

void PredictiveGO::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
    if (window_size < 1) window_size = 1;

    delay_count.assign(env->num_of_agents, 0);
    total_delay_ticks.assign(env->num_of_agents, 0);
    was_delayed_last.assign(env->num_of_agents, false);
    current_delay_start.assign(env->num_of_agents, -1);
    current_tick = 0;

    // Adaptive threshold based on delay config
    // Low delay rate (warehouse_large pDelay=0.001) → aggressive (lower threshold)
    // High delay rate (random pDelay=0.02) → conservative (higher threshold)
    // We don't have direct access to the delay config, but we can adapt online
    go_threshold = 0.5f;
}

std::vector<State> PredictiveGO::process_new_plan(SharedEnvironment* env, Plan& plan_struct,
                                                   std::vector<std::vector<Action>>& staged_actions)
{
    if (predicted_states.size() != (size_t)env->num_of_agents)
        predicted_states = env->system_states;

    auto curr_states = predicted_states;
    int moves[4] = {1, env->cols, -1, -env->cols};
    auto& plan = plan_struct.actions;

    if (plan.empty() || plan[0].empty()) return predicted_states;

    for (size_t timestep = 0; timestep < plan[0].size(); timestep++)
    {
        for (size_t i = 0; i < plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
                new_location += moves[curr_states[i].orientation];
            else if (plan[i][timestep] == Action::CR)
                new_orientation = (curr_states[i].orientation + 1) % 4;
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1) new_orientation = 3;
            }
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep += 1;
            curr_states[i] = predicted_states[i];
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
                staged_actions[i].push_back(plan[i][timestep]);
        }
    }
    return predicted_states;
}

float PredictiveGO::estimate_clear_probability(SharedEnvironment* env, int blocker, int agent_id)
{
    const int moves[4] = {1, env->cols, -1, -env->cols};

    // If blocker is currently in delay, estimate remaining delay
    if (env->system_states[blocker].delay.inDelay)
    {
        // Blocker is stuck — low probability of clearing soon
        // Estimate based on observed average delay duration
        float avg_delay = (delay_count[blocker] > 0)
            ? (float)total_delay_ticks[blocker] / delay_count[blocker]
            : 5.0f; // Default estimate
        int elapsed = current_tick - current_delay_start[blocker];
        if (elapsed < 0) elapsed = 0;

        // P(clear within max_counter ticks) ≈ 1 - (remaining/total)
        float remaining_ratio = std::max(0.0f, 1.0f - (float)elapsed / avg_delay);
        return 1.0f - remaining_ratio; // Higher if delay is nearly over
    }

    // If blocker has FW action and is moving AWAY from agent
    if (!env->staged_actions[blocker].empty() && env->staged_actions[blocker].front() == Action::FW)
    {
        int b_loc = env->system_states[blocker].location;
        int b_ori = env->system_states[blocker].orientation;
        int b_target = b_loc + moves[b_ori];
        int a_loc = env->system_states[agent_id].location;

        // Head-on: moving toward us
        if (b_target == a_loc) return 0.0f;

        // Moving away: high probability of clearing
        // Factor in delay probability — even if moving away, might get delayed
        float p_no_delay = 1.0f - base_p_delay;
        return p_no_delay; // ~0.98 for most maps
    }

    // Blocker is rotating — will clear after rotation completes + FW
    if (!env->staged_actions[blocker].empty() &&
        (env->staged_actions[blocker].front() == Action::CR ||
         env->staged_actions[blocker].front() == Action::CCR))
    {
        // Rotation takes max_counter ticks, then potentially FW
        // Check if blocker has FW after rotation
        if (env->staged_actions[blocker].size() >= 2 &&
            env->staged_actions[blocker][1] == Action::FW)
        {
            return 0.3f; // Will leave eventually but takes time
        }
        return 0.1f; // Just rotating, unclear if leaving
    }

    // No staged actions — waiting for plan
    return 0.0f;
}

void PredictiveGO::next_command(SharedEnvironment* env, int exec_time_limit,
                                 std::vector<ExecutionCommand>& agent_command)
{
    const int N = env->num_of_agents;
    current_tick++;

    // Update delay tracking
    for (int i = 0; i < N; i++)
    {
        bool in_delay = env->system_states[i].delay.inDelay;
        if (in_delay && !was_delayed_last[i])
        {
            // New delay started
            delay_count[i]++;
            current_delay_start[i] = current_tick;
        }
        if (!in_delay && was_delayed_last[i])
        {
            // Delay ended
            total_delay_ticks[i] += current_tick - current_delay_start[i];
        }
        if (in_delay)
        {
            // Still delayed
        }
        was_delayed_last[i] = in_delay;
    }

    // Adapt threshold based on observed delay rate
    if (current_tick > 0 && current_tick % 100 == 0)
    {
        int total_delays = 0;
        for (int i = 0; i < N; i++) total_delays += delay_count[i];
        float observed_p_delay = (float)total_delays / (N * current_tick);
        base_p_delay = std::max(0.001f, observed_p_delay);

        // Lower threshold when delays are rare → more aggressive
        // Higher threshold when delays are frequent → more conservative
        go_threshold = std::clamp(0.3f + observed_p_delay * 10.0f, 0.3f, 0.8f);
    }

    // Resolve all agents
    occ.rebuild(env);
    std::vector<ResolveState> rstate(N, UNRESOLVED);
    for (int i = 0; i < N; i++)
    {
        if (rstate[i] == UNRESOLVED)
            resolve_agent(env, i, rstate, agent_command, 0);
    }
}

bool PredictiveGO::resolve_agent(SharedEnvironment* env, int agent_id,
                                  std::vector<ResolveState>& rstate,
                                  std::vector<ExecutionCommand>& commands,
                                  int depth)
{
    if (rstate[agent_id] == GO_RESOLVED) return true;
    if (rstate[agent_id] == STOP_RESOLVED) return false;
    if (rstate[agent_id] == RESOLVING)
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }
    if (depth > 20)
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    rstate[agent_id] = RESOLVING;
    const int moves[4] = {1, env->cols, -1, -env->cols};

    if (env->staged_actions[agent_id].empty())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    Action next_action = env->staged_actions[agent_id].front();

    if (next_action == Action::CR || next_action == Action::CCR)
    {
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    int curr_loc = env->system_states[agent_id].location;
    int curr_ori = env->system_states[agent_id].orientation;
    int target = curr_loc + moves[curr_ori];

    if (target < 0 || target >= (int)env->map.size())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    // Find blocker at target (O(1) lookup)
    int blocker = occ.agent_at(target);
    if (blocker == agent_id) blocker = -1;

    if (blocker == -1)
    {
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    // Try chain-push first (deterministic resolution)
    if (!env->staged_actions[blocker].empty() && env->staged_actions[blocker].front() == Action::FW)
    {
        int b_target = env->system_states[blocker].location +
                       moves[env->system_states[blocker].orientation];
        if (b_target != curr_loc) // Not head-on
        {
            bool blocker_moves = resolve_agent(env, blocker, rstate, commands, depth + 1);
            if (blocker_moves)
            {
                commands[agent_id] = ExecutionCommand::GO;
                rstate[agent_id] = GO_RESOLVED;
                return true;
            }
        }
    }

    // NOVEL: Probabilistic speculative GO
    // If blocker can't be chain-pushed, estimate probability of clearing
    float p_clear = estimate_clear_probability(env, blocker, agent_id);

    if (p_clear > go_threshold)
    {
        // Speculative GO — ActionModel will force Wait if collision actually occurs
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    commands[agent_id] = ExecutionCommand::STOP;
    rstate[agent_id] = STOP_RESOLVED;
    return false;
}
