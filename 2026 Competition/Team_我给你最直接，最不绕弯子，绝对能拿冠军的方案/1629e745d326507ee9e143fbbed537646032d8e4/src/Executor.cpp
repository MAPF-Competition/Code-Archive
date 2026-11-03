#include "Executor.h"

Executor::~Executor()
{
}

void Executor::initialize(int preprocess_time_limit)
{
    window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 2;
    previous_locations.resize(env->num_of_agents, -1);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    if (first_execution)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
            {
                tpg[env->curr_states[i].location].push_back(i);
            }
        }
        first_execution = false;
    }

    for (int i = 0; i < env->num_of_agents; i++)
    {
        previous_locations[i] = env->system_states[i].location;
    }

    auto curr_states = predicted_states;

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // Stage all actions up to window_size
    for (int timestep = 0; timestep < (int)plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < (int)plan.size(); i++)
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
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    // MCP simulation: validate staged actions assuming no delays
    vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++)
    {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (staged_actions[i].size() <= action_index[i])
            {
                curr_states[i].timestep++;
                continue;
            }

            Action curr_action = staged_actions[i][action_index[i]];
            int curr_location = curr_states[i].location;
            int curr_orientation = curr_states[i].orientation;
            int new_location = curr_location;
            int new_orientation = curr_orientation;

            assert(tpg[curr_location].front() == i);

            if (curr_action == Action::FW)
            {
                new_location = curr_location + moves[curr_orientation];
                assert(!tpg[new_location].empty());
                if (tpg[new_location].front() == i)
                {
                    action_index[i]++;
                }
                else
                {
                    // TPG blocked — try promotion in simulation
                    int front_ag = tpg[new_location].front();
                    int floc = curr_states[front_ag].location;
                    int d = abs(new_location / env->cols - floc / env->cols)
                          + abs(new_location % env->cols - floc % env->cols);
                    if (d >= 2)
                    {
                        auto& q = tpg[new_location];
                        for (auto it = q.begin(); it != q.end(); ++it)
                        {
                            if (*it == i) { q.erase(it); break; }
                        }
                        q.push_front(i);
                        action_index[i]++;
                    }
                    else
                    {
                        new_location = curr_location;
                    }
                }
            }
            else if (curr_action == Action::CR)
            {
                new_orientation = (curr_orientation + 1) % 4;
                action_index[i]++;
            }
            else if (curr_action == Action::CCR)
            {
                new_orientation = (curr_orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
                action_index[i]++;
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
        }
        // Clear dependency
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
            {
                temp_tpg[pre_states[i].location].push_back(i);
            }

            if (pre_states[i].location != curr_states[i].location)
            {
                assert(tpg[pre_states[i].location].front() == i);
                tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
            }
        }
    }
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (action_index[i] < (int)staged_actions[i].size())
        {
            staged_actions[i].resize(action_index[i]);
        }
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    // Update TPG based on physical movements from last tick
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
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        mcp(i, agent_command);
    }
}

bool Executor::mcp(int agent_id, std::vector<ExecutionCommand> & agent_command)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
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
            return true;
        }
        else
        {
            // TPG blocked — try temporary promotion at runtime
            int front_agent = tpg[next_location].front();
            int front_loc = env->system_states[front_agent].location;
            int dist = abs(next_location / env->cols - front_loc / env->cols)
                     + abs(next_location % env->cols - front_loc % env->cols);

            if (dist >= 2)
            {
                auto& q = tpg[next_location];
                for (auto it = q.begin(); it != q.end(); ++it)
                {
                    if (*it == agent_id) { q.erase(it); break; }
                }
                q.push_front(agent_id);
                agent_command[agent_id] = ExecutionCommand::GO;
                return true;
            }

            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }
}
