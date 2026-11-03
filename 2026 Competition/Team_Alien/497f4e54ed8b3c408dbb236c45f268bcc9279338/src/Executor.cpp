#include "Executor.h"
#include "default_executor.h"

void Executor::initialize(int preprocess_time_limit)
{
    // 2026 LoRR uses counter-based actions: each action takes max_counter ticks to
    // physically complete. The window must be in *actions*, not ticks — the prior
    // small-map branch divided by action_time only (giving 30 actions) which on
    // max_counter=10 stages 300 ticks of execution but only predicts 30, so
    // predicted_states diverged from reality under delays. Always use the
    // counter-aware formula.
    window_size = (int)env->min_planner_communication_time / (env->action_time * env->max_counter) + 1;
    previous_locations.resize(env->num_of_agents, -1);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if ((int)predicted_states.size() != env->num_of_agents)
        predicted_states = env->system_states;

    if (first_execution) {
        for (int i = 0; i < env->num_of_agents; i++) {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
                tpg[env->curr_states[i].location].push_back(i);
        }
        first_execution = false;
    }

    for (int i = 0; i < env->num_of_agents; i++)
        previous_locations[i] = env->system_states[i].location;

    auto curr_states = predicted_states;
    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // Append up to window_size actions from the new plan and register TPG entries
    for (int t = 0; t < (int)plan[0].size() && t < window_size; t++) {
        for (int i = 0; i < (int)plan.size(); i++) {
            int new_loc = curr_states[i].location;
            int new_ori = curr_states[i].orientation;
            if (plan[i][t] == Action::FW) {
                new_loc += moves[curr_states[i].orientation];
                tpg[new_loc].push_back(i);
            } else if (plan[i][t] == Action::CR) {
                new_ori = (curr_states[i].orientation + 1) % 4;
            } else if (plan[i][t] == Action::CCR) {
                new_ori = (curr_states[i].orientation - 1 + 4) % 4;
            }
            curr_states[i].location = new_loc;
            curr_states[i].orientation = new_ori;
            curr_states[i].timestep++;
            if (plan[i][t] != Action::NA && plan[i][t] != Action::W)
                staged_actions[i].push_back(plan[i][t]);
        }
    }

    // MCP simulation: trim staged_actions to only the executable prefix
    vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++) {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (action_index[i] >= (int)staged_actions[i].size()) {
                curr_states[i].timestep++;
                continue;
            }
            Action act = staged_actions[i][action_index[i]];
            int cur_loc = curr_states[i].location;
            int cur_ori = curr_states[i].orientation;
            int new_loc = cur_loc;
            int new_ori = cur_ori;

            assert(tpg[cur_loc].front() == i);

            if (act == Action::FW) {
                new_loc = cur_loc + moves[cur_ori];
                assert(!tpg[new_loc].empty());
                if (tpg[new_loc].front() == i)
                    action_index[i]++;
                else
                    new_loc = cur_loc;
            } else if (act == Action::CR) {
                new_ori = (cur_ori + 1) % 4;
                action_index[i]++;
            } else if (act == Action::CCR) {
                new_ori = (cur_ori - 1 + 4) % 4;
                action_index[i]++;
            }
            curr_states[i].location = new_loc;
            curr_states[i].orientation = new_ori;
        }
        for (int i = 0; i < env->num_of_agents; i++) {
            if (t == 0)
                temp_tpg[pre_states[i].location].push_back(i);
            if (pre_states[i].location != curr_states[i].location) {
                assert(tpg[pre_states[i].location].front() == i);
                tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
            }
        }
    }

    for (int i = 0; i < env->num_of_agents; i++) {
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    for (int i = 0; i < (int)env->system_states.size(); i++) {
        int prev_loc = previous_locations[i];
        int curr_loc = env->system_states[i].location;
        assert(tpg[prev_loc].front() == i);
        if (prev_loc != curr_loc && tpg[prev_loc].front() == i) {
            tpg[prev_loc].pop_front();
            previous_locations[i] = curr_loc;
        }
    }
    for (int i = 0; i < (int)env->system_states.size(); i++)
        mcp(i, agent_command);
}

bool Executor::mcp(int agent_id, std::vector<ExecutionCommand> & agent_command)
{
    if (env->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    if (env->staged_actions[agent_id].front() != Action::FW) {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }
    int moves[4] = {1, env->cols, -1, -env->cols};
    int cur_loc = env->system_states[agent_id].location;
    int cur_ori = env->system_states[agent_id].orientation;
    int next_loc = cur_loc + moves[cur_ori];
    if (tpg[next_loc].empty() || tpg[next_loc].front() == agent_id) {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }
    agent_command[agent_id] = ExecutionCommand::STOP;
    return false;
}
