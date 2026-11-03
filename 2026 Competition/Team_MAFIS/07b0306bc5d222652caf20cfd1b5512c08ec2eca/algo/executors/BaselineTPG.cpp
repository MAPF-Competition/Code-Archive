#include "BaselineTPG.h"
#include <climits>
#include <cassert>

void BaselineTPG::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
    window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
    if (window_size < 1)
        window_size = 1;
}

std::vector<State> BaselineTPG::process_new_plan(SharedEnvironment* env, Plan& plan_struct,
                                                  std::vector<std::vector<Action>>& staged_actions)
{
    if (predicted_states.size() != (size_t)env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    auto curr_states = predicted_states;

    if (env->system_timestep == 0)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back(i);
            previous_locations[i] = env->system_states[i].location;
        }
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    for (size_t timestep = 0; timestep < plan[0].size(); timestep++)
    {
        for (size_t i = 0; i < plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep += 1;
            curr_states[i] = predicted_states[i];
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }
    return predicted_states;
}

void BaselineTPG::next_command(SharedEnvironment* env, int exec_time_limit,
                                std::vector<ExecutionCommand>& agent_command)
{
    // Update TPG based on actual movement
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        assert(tpg[prev_location].front() == i);
        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }

    std::vector<bool> decided(env->num_of_agents, false);
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        if (!decided[i])
            mcp(env, i, decided, agent_command);
    }
}

bool BaselineTPG::mcp(SharedEnvironment* env, int agent_id, std::vector<bool>& curr_decision,
                       std::vector<ExecutionCommand>& agent_command)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            agent_command[agent_id] = ExecutionCommand::GO;
            curr_decision[agent_id] = true;
            return true;
        }
        else
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
    }
}
