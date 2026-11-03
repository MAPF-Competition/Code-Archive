#include "BTPG.h"
#include <cassert>
#include <climits>

void BTPG::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    cell_occupant.assign(env->map.size(), -1);
    cell_incoming.assign(env->map.size(), -1);
    window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
    if (window_size < 1) window_size = 1;
}

std::vector<State> BTPG::process_new_plan(SharedEnvironment* env, Plan& plan_struct,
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

void BTPG::next_command(SharedEnvironment* env, int exec_time_limit,
                         std::vector<ExecutionCommand>& agent_command)
{
    const int N = env->num_of_agents;
    const int moves[4] = {1, env->cols, -1, -env->cols};

    // Build current occupancy map from actual positions
    cell_occupant.assign(env->map.size(), -1);
    cell_incoming.assign(env->map.size(), -1);

    for (int i = 0; i < N; i++)
        cell_occupant[env->system_states[i].location] = i;

    // Mark where each agent with a FW action wants to go
    for (int i = 0; i < N; i++)
    {
        if (!env->staged_actions[i].empty() && env->staged_actions[i].front() == Action::FW)
        {
            int target = env->system_states[i].location + moves[env->system_states[i].orientation];
            if (target >= 0 && target < (int)env->map.size())
                cell_incoming[target] = i;
        }
    }

    // Resolve all agents using recursive dependency resolution
    std::vector<ResolveState> state(N, UNRESOLVED);

    for (int i = 0; i < N; i++)
    {
        if (state[i] == UNRESOLVED)
            resolve_agent(env, i, state, agent_command, 0);
    }
}

bool BTPG::resolve_agent(SharedEnvironment* env, int agent_id,
                          std::vector<ResolveState>& state,
                          std::vector<ExecutionCommand>& commands,
                          int depth)
{
    if (state[agent_id] == RESOLVED)
        return commands[agent_id] == ExecutionCommand::GO;

    // Cycle detection: if we're already resolving this agent, STOP to break cycle
    if (state[agent_id] == RESOLVING)
    {
        commands[agent_id] = ExecutionCommand::STOP;
        state[agent_id] = RESOLVED;
        return false;
    }

    // Depth limit to stay within time budget
    if (depth > 15)
    {
        commands[agent_id] = ExecutionCommand::STOP;
        state[agent_id] = RESOLVED;
        return false;
    }

    state[agent_id] = RESOLVING;

    const int moves[4] = {1, env->cols, -1, -env->cols};

    // Case 1: No staged actions → STOP
    if (env->staged_actions[agent_id].empty())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        state[agent_id] = RESOLVED;
        return false;
    }

    Action next_action = env->staged_actions[agent_id].front();

    // Case 2: Rotation → always GO (stays in same cell)
    if (next_action == Action::CR || next_action == Action::CCR)
    {
        commands[agent_id] = ExecutionCommand::GO;
        state[agent_id] = RESOLVED;
        return true;
    }

    // Case 3: FW → check target cell
    assert(next_action == Action::FW);
    int curr_loc = env->system_states[agent_id].location;
    int curr_ori = env->system_states[agent_id].orientation;
    int target = curr_loc + moves[curr_ori];

    // Target out of bounds or obstacle → STOP (action model will handle)
    if (target < 0 || target >= (int)env->map.size())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        state[agent_id] = RESOLVED;
        return false;
    }

    int occupant = cell_occupant[target];

    // Target cell is empty → GO
    if (occupant == -1 || occupant == agent_id)
    {
        commands[agent_id] = ExecutionCommand::GO;
        state[agent_id] = RESOLVED;
        return true;
    }

    // Target cell is occupied by agent B
    // BIDIRECTIONAL RESOLUTION: check if B is leaving the cell
    if (!env->staged_actions[occupant].empty())
    {
        Action b_action = env->staged_actions[occupant].front();

        if (b_action == Action::FW)
        {
            // B wants to move forward — check if B's target is our cell (swap)
            int b_loc = env->system_states[occupant].location;
            int b_ori = env->system_states[occupant].orientation;
            int b_target = b_loc + moves[b_ori];

            if (b_target == curr_loc)
            {
                // Head-on swap: both can't GO. The one with lower ID gets priority
                // (arbitrary but deterministic tiebreaker)
                if (agent_id < occupant)
                {
                    // We get priority — but B must STOP, so we also STOP
                    // (can't enter B's cell while B is still there)
                    commands[agent_id] = ExecutionCommand::STOP;
                    state[agent_id] = RESOLVED;
                    return false;
                }
                else
                {
                    commands[agent_id] = ExecutionCommand::STOP;
                    state[agent_id] = RESOLVED;
                    return false;
                }
            }

            // B is moving to a different cell (not head-on swap)
            // Recursively resolve B — if B can GO, our cell will clear
            bool b_moves = resolve_agent(env, occupant, state, commands, depth + 1);
            if (b_moves)
            {
                // B is leaving → we can follow (GO)
                commands[agent_id] = ExecutionCommand::GO;
                state[agent_id] = RESOLVED;
                return true;
            }
            else
            {
                // B can't move → we must STOP
                commands[agent_id] = ExecutionCommand::STOP;
                state[agent_id] = RESOLVED;
                return false;
            }
        }
        else if (b_action == Action::CR || b_action == Action::CCR)
        {
            // B is rotating — stays in cell → we must STOP
            commands[agent_id] = ExecutionCommand::STOP;
            state[agent_id] = RESOLVED;
            return false;
        }
    }

    // B has no staged actions or is waiting → STOP
    commands[agent_id] = ExecutionCommand::STOP;
    state[agent_id] = RESOLVED;
    return false;
}
