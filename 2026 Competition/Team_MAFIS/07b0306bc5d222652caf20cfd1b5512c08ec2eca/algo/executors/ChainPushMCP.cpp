#include "ChainPushMCP.h"
#include <cassert>

void ChainPushMCP::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
    if (window_size < 1) window_size = 1;
}

std::vector<State> ChainPushMCP::process_new_plan(SharedEnvironment* env, Plan& plan_struct,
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

void ChainPushMCP::next_command(SharedEnvironment* env, int exec_time_limit,
                                 std::vector<ExecutionCommand>& agent_command)
{
    const int N = env->num_of_agents;
    occ.rebuild(env);
    std::vector<ResolveState> rstate(N, UNRESOLVED);

    for (int i = 0; i < N; i++)
    {
        if (rstate[i] == UNRESOLVED)
            resolve_agent(env, i, rstate, agent_command, 0);
    }
}

bool ChainPushMCP::resolve_agent(SharedEnvironment* env, int agent_id,
                                  std::vector<ResolveState>& rstate,
                                  std::vector<ExecutionCommand>& commands,
                                  int depth)
{
    // Already resolved
    if (rstate[agent_id] == GO_RESOLVED) return true;
    if (rstate[agent_id] == STOP_RESOLVED) return false;

    // Cycle detection
    if (rstate[agent_id] == RESOLVING)
    {
        // Cycle detected — check if it's a rotation cycle (all agents moving in a loop)
        // For now, STOP to break cycle safely
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    // Depth limit
    if (depth > 20)
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    rstate[agent_id] = RESOLVING;
    const int moves[4] = {1, env->cols, -1, -env->cols};

    // No staged actions → STOP
    if (env->staged_actions[agent_id].empty())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    Action next_action = env->staged_actions[agent_id].front();

    // Rotation → GO
    if (next_action == Action::CR || next_action == Action::CCR)
    {
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    // FW: compute target cell
    int curr_loc = env->system_states[agent_id].location;
    int curr_ori = env->system_states[agent_id].orientation;
    int target = curr_loc + moves[curr_ori];

    if (target < 0 || target >= (int)env->map.size())
    {
        commands[agent_id] = ExecutionCommand::STOP;
        rstate[agent_id] = STOP_RESOLVED;
        return false;
    }

    // Find who's at target cell (O(1) lookup)
    int blocker = occ.agent_at(target);
    if (blocker == agent_id) blocker = -1;

    if (blocker == -1)
    {
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    // Target occupied by blocker — try chain-push
    if (!env->staged_actions[blocker].empty())
    {
        Action blocker_action = env->staged_actions[blocker].front();

        if (blocker_action == Action::FW)
        {
            int blocker_loc = env->system_states[blocker].location;
            int blocker_ori = env->system_states[blocker].orientation;
            int blocker_target = blocker_loc + moves[blocker_ori];

            // Head-on collision: both moving toward each other → both STOP
            if (blocker_target == curr_loc)
            {
                commands[agent_id] = ExecutionCommand::STOP;
                rstate[agent_id] = STOP_RESOLVED;
                return false;
            }

            // Chain-push: recursively resolve blocker
            bool blocker_moves = resolve_agent(env, blocker, rstate, commands, depth + 1);
            if (blocker_moves)
            {
                // Blocker is leaving → we can follow
                commands[agent_id] = ExecutionCommand::GO;
                rstate[agent_id] = GO_RESOLVED;
                return true;
            }
        }

        // Blocker rotating or can't move → STOP
    }

    commands[agent_id] = ExecutionCommand::STOP;
    rstate[agent_id] = STOP_RESOLVED;
    return false;
}
