#include "GuidedChainPush.h"
#include <cassert>

void GuidedChainPush::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    // Guidance will be set by Entry after planner initialization
}

std::vector<State> GuidedChainPush::process_new_plan(SharedEnvironment* env, Plan& plan_struct,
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

bool GuidedChainPush::follows_guidance(SharedEnvironment* env, int agent_id)
{
    if (!guidance || !guidance->is_active()) return true; // No guidance = everyone follows

    if (env->staged_actions[agent_id].empty() ||
        env->staged_actions[agent_id].front() != Action::FW)
        return true; // Non-FW actions don't violate guidance

    int loc = env->system_states[agent_id].location;
    int ori = env->system_states[agent_id].orientation;
    auto& w = guidance->get_weights();
    if (loc < 0 || loc >= (int)w.size()) return true;

    // Agent is moving in direction `ori`. Check if that direction has a penalty.
    // Low penalty = follows guidance. High penalty = against guidance.
    return w[loc].d[ori] < 5; // Threshold: penalty < 5 means OK
}

void GuidedChainPush::next_command(SharedEnvironment* env, int exec_time_limit,
                                    std::vector<ExecutionCommand>& agent_command)
{
    const int N = env->num_of_agents;
    occ.rebuild(env);
    std::vector<ResolveState> rstate(N, UNRESOLVED);

    // Process agents that follow guidance first (they get priority)
    for (int i = 0; i < N; i++)
    {
        if (rstate[i] == UNRESOLVED && follows_guidance(env, i))
            resolve_agent(env, i, rstate, agent_command, 0);
    }

    // Then process remaining agents (against guidance)
    for (int i = 0; i < N; i++)
    {
        if (rstate[i] == UNRESOLVED)
            resolve_agent(env, i, rstate, agent_command, 0);
    }
}

bool GuidedChainPush::resolve_agent(SharedEnvironment* env, int agent_id,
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

    // Find blocker (O(1) lookup)
    int blocker = occ.agent_at(target);
    if (blocker == agent_id) blocker = -1;

    if (blocker == -1)
    {
        commands[agent_id] = ExecutionCommand::GO;
        rstate[agent_id] = GO_RESOLVED;
        return true;
    }

    // Chain-push with guidance priority
    if (!env->staged_actions[blocker].empty() && env->staged_actions[blocker].front() == Action::FW)
    {
        int b_target = env->system_states[blocker].location +
                       moves[env->system_states[blocker].orientation];

        // Head-on
        if (b_target == curr_loc)
        {
            // GUIDANCE TIEBREAK: agent following guidance wins
            bool i_follows = follows_guidance(env, agent_id);
            bool b_follows = follows_guidance(env, blocker);

            if (i_follows && !b_follows)
            {
                // We follow guidance, blocker doesn't → blocker should STOP
                commands[agent_id] = ExecutionCommand::STOP; // Still can't enter occupied cell
                rstate[agent_id] = STOP_RESOLVED;
                return false;
            }

            commands[agent_id] = ExecutionCommand::STOP;
            rstate[agent_id] = STOP_RESOLVED;
            return false;
        }

        // Chain-push: resolve blocker
        bool blocker_moves = resolve_agent(env, blocker, rstate, commands, depth + 1);
        if (blocker_moves)
        {
            commands[agent_id] = ExecutionCommand::GO;
            rstate[agent_id] = GO_RESOLVED;
            return true;
        }
    }

    commands[agent_id] = ExecutionCommand::STOP;
    rstate[agent_id] = STOP_RESOLVED;
    return false;
}
