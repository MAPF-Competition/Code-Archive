#include "Executor.h"
#include <algorithm>
#include <limits>

namespace
{
bool is_valid_location(const SharedEnvironment* env, int location)
{
    return env != nullptr && location >= 0 && location < static_cast<int>(env->map.size());
}

void rebuild_executor_tracking(Executor& executor)
{
    if (executor.env == nullptr)
    {
        return;
    }

    executor.tpg.assign(executor.env->map.size(), {});
    executor.previous_locations.assign(executor.env->num_of_agents, -1);
    executor.predicted_states = executor.env->system_states;

    if (static_cast<int>(executor.env->system_states.size()) != executor.env->num_of_agents)
    {
        return;
    }

    std::vector<State> replay_states = executor.env->system_states;
    for (int i = 0; i < executor.env->num_of_agents; i++)
    {
        const int location = replay_states[i].location;
        if (!is_valid_location(executor.env, location))
        {
            continue;
        }
        executor.tpg[location].push_back(i);
        executor.previous_locations[i] = location;
    }

    size_t max_horizon = 0;
    for (int i = 0; i < executor.env->num_of_agents; i++)
    {
        max_horizon = std::max(max_horizon, executor.env->staged_actions[i].size());
    }

    const int moves[4] = {1, executor.env->cols, -1, -executor.env->cols};
    for (size_t timestep = 0; timestep < max_horizon; timestep++)
    {
        for (int i = 0; i < executor.env->num_of_agents; i++)
        {
            if (timestep >= executor.env->staged_actions[i].size())
            {
                continue;
            }

            int new_location = replay_states[i].location;
            int new_orientation = replay_states[i].orientation;
            const Action action = executor.env->staged_actions[i][timestep];

            if (action == Action::FW)
            {
                if (replay_states[i].orientation < 0 || replay_states[i].orientation >= 4)
                {
                    continue;
                }
                int candidate = new_location + moves[replay_states[i].orientation];
                if (!is_valid_location(executor.env, candidate))
                {
                    continue;
                }
                new_location = candidate;
                executor.tpg[new_location].push_back(i);
            }
            else if (action == Action::CR)
            {
                new_orientation = (replay_states[i].orientation + 1) % 4;
            }
            else if (action == Action::CCR)
            {
                new_orientation = (replay_states[i].orientation + 3) % 4;
            }

            replay_states[i].location = new_location;
            replay_states[i].orientation = new_orientation;
            replay_states[i].timestep += 1;
        }
    }

    executor.predicted_states = replay_states;
}
}

void Executor::initialize(int preprocess_time_limit)
{
    tpg.assign(env->map.size(), {});
    previous_locations.assign(env->num_of_agents, -1);
    predicted_states.clear();
    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time*env->max_counter); //calculate the window size based on the communication time limit and action execution time
        if (window_size < 1)
            window_size = 1;
    }
    else if (process_plan_type == APPEND_ONE)
    {
        window_size = 1;
    }
    else
    {
        window_size = std::numeric_limits<int>::max();
    }

    // Initialize dynamic window adaptation parameters
    base_window_size = window_size;
    min_window_size = std::max(1, base_window_size / 4);
    if (base_window_size >= std::numeric_limits<int>::max() / 4)
        max_window_size = std::numeric_limits<int>::max();
    else
        max_window_size = base_window_size * 4;
    stats_window = std::max(10, base_window_size);
    stats_counter = 0;
    recent_pop_count = 0;
    recent_block_count = 0;
    recent_stop_count = 0;
    block_rate_threshold_high = 0.3f;
    block_rate_threshold_low = 0.1f;
    // cout<<"executor initialized with window size: "<<window_size<<endl;
}

void Executor::reset_stats()
{
    stats_counter = 0;
    recent_pop_count = 0;
    recent_block_count = 0;
    recent_stop_count = 0;
}

void Executor::update_window_size()
{
    int total_decisions = recent_pop_count + recent_block_count + recent_stop_count;
    if (total_decisions == 0) return;

    float block_rate = static_cast<float>(recent_block_count) / total_decisions;
    float move_rate = static_cast<float>(recent_pop_count) / total_decisions;

    // Shrink window if congestion is high
    if (block_rate > block_rate_threshold_high)
    {
        int shrink_factor = std::max(1, static_cast<int>(block_rate * 2));
        window_size = std::max(min_window_size, window_size - shrink_factor);
    }
    // Grow window if flow is smooth
    else if (block_rate < block_rate_threshold_low && move_rate > 0.5f)
    {
        int grow_factor = std::max(1, static_cast<int>((1.0f - block_rate) * 2));
        window_size = std::min(max_window_size, window_size + grow_factor);
    }
    // Moderate congestion: gradual adjustment toward base
    else
    {
        if (window_size < base_window_size)
            window_size = std::min(base_window_size, window_size + 1);
        else if (window_size > base_window_size)
            window_size = std::max(base_window_size, window_size - 1);
    }
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    // Default implementation: always append, update the predicted states based on moves
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    std::vector<std::vector<Action>> plan = plan_struct.actions;
    if (plan.empty() || static_cast<int>(plan.size()) != env->num_of_agents)
    {
        return predicted_states;
    }

    auto curr_states = predicted_states;

    if (env->system_timestep == 0)
    {
        //insert start locations to tpg
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back(i);
            previous_locations[i] = env->system_states[i].location;
        }
    }

    int moves[4] = {1, env->cols, -1, -env->cols};

    // Determine how many timesteps to actually insert based on current window_size
    size_t plan_horizon = std::numeric_limits<size_t>::max();
    for (const auto& agent_plan : plan)
    {
        plan_horizon = std::min(plan_horizon, agent_plan.size());
    }
    if (plan_horizon == std::numeric_limits<size_t>::max() || plan_horizon == 0)
    {
        return predicted_states;
    }

    int insert_limit = static_cast<int>(plan_horizon);

    if (process_plan_type == APPEND_WINDOW)
    {
        // Limit insertion to current adaptive window_size
        insert_limit = std::min(insert_limit, window_size);
    }

    //apppend actions to window size
    for (int timestep = 0; timestep < insert_limit; timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            bool valid_forward = true;
            if (plan[i][timestep] == Action::FW)
            {
                if (curr_states[i].orientation < 0 || curr_states[i].orientation >= 4)
                {
                    valid_forward = false;
                }
                else
                {
                    int candidate = new_location + moves[curr_states[i].orientation];
                    if (!is_valid_location(env, candidate))
                    {
                        valid_forward = false;
                    }
                    else
                    {
                        new_location = candidate;
                        tpg[new_location].push_back(i);
                    }
                }
                // cout<<"insert "<<i<<" to tpg at "<<new_location<<endl;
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
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(plan[i][timestep] == Action::FW ? "FW" : (plan[i][timestep] == Action::CR ? "CR" : (plan[i][timestep] == Action::CCR ? "CCR" : (plan[i][timestep] == Action::NA ? "NA" : "W"))))<<" new prediceted state location "<<new_location<<" orientation "<<new_orientation<<endl;
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep+=1;
            curr_states[i] = predicted_states[i];
            // cout<<"agent "<<i<<" predicted state location "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<" timestep "<<predicted_states[i].timestep<<endl;
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W && (plan[i][timestep] != Action::FW || valid_forward))
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
            //cout<<" t "<<timestep<<" agent "<<i<<" current location "<<curr_states[i].location<<" predict location "<<predicted_states[i].location<<endl;
        }
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    // cout<<"executor next_command with exec_time_limit: "<<exec_time_limit<<endl;
    // // //always go if there are staged actions
    // for (int i = 0; i < env->curr_states.size(); i++)
    // {
    //     if (!env->staged_actions[i].empty())
    //     {
    //         agent_command[i] = ExecutionCommand::GO;
    //     }
    //     else
    //     {
    //         agent_command[i] = ExecutionCommand::STOP;
    //     }
    // }
    // return;

    //update the tpg based on the current system states from last tick
    bool tracking_invalid = false;
    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        // cout<<"tpg for agent "<<i<<" prev loc "<< prev_location<<" tpg first "<<tpg[prev_location].front()<<endl;
        if (!is_valid_location(env, prev_location) ||
            !is_valid_location(env, curr_location) ||
            tpg[prev_location].empty() ||
            tpg[prev_location].front() != i)
        {
            tracking_invalid = true;
            break;
        }
        if (prev_location != curr_location)
        {
            //remove the agent from the previous location in tpg
            // cout<<"pop agent "<<i<<" from location "<< prev_location<<" current at "<<curr_location<<endl;
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
            recent_pop_count++;  // track successful movement
        }
    }

    if (tracking_invalid)
    {
        rebuild_executor_tracking(*this);
    }

    // Track agents with no staged actions before mcp decisions
    vector<int> had_no_actions(env->num_of_agents, 0);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (env->staged_actions[i].empty())
            had_no_actions[i] = 1;
    }

    vector<bool> decided(env->num_of_agents, false);
    //temp_tpg = tpg; //copy the tpg to temp_tpg for current timestep processing, we will update temp_tpg during mcp but keep tpg unchanged
    for (int i = 0; i < env->system_states.size(); i++)
    {
        // always try to go and clear orders because we don't know the current delay
        if (!decided[i])
            mcp(i, decided, agent_command);
    }

    // Count blocks: agents that wanted to move FW but got STOP due to TPG conflict
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (had_no_actions[i])
        {
            recent_stop_count++;
        }
        else if (agent_command[i] == ExecutionCommand::STOP && 
                 !env->staged_actions[i].empty() &&
                 env->staged_actions[i].front() == Action::FW)
        {
            recent_block_count++;
        }
    }

    // Update stats counter and adjust window periodically
    stats_counter++;
    if (stats_counter >= stats_window)
    {
        update_window_size();
        reset_stats();
    }
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    // cout<<"mcp for "<<agent_id<<endl;
    if (env->staged_actions[agent_id].empty())
    {
        //no action, just stop and wait for the next plan, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW) 
    {
        //try to go but still stay at current location because it's not move forward, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        if (!is_valid_location(env, curr_location) || curr_orientation < 0 || curr_orientation >= 4)
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
        int next_location = curr_location + moves[curr_orientation];
        if (!is_valid_location(env, next_location))
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            //try to go and can go, clear the tpg order
            agent_command[agent_id] = ExecutionCommand::GO;
            // if (!tpg[curr_location].empty())
            //     tpg[curr_location].pop_front();

            curr_decision[agent_id] = true;
            // cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            return true;
        }
        else
        {
            // //try to go by recursion
            // int blocking_agent_id = temp_tpg[next_location].front();

            // cout<<"agent "<<agent_id<<" next loc "<<next_location<<" tpg blocking agent "<<blocking_agent_id<<endl;

            // int next_id=-1;
            // auto it = temp_tpg[next_location].begin();
            // if (it != temp_tpg[next_location].end()) 
            // {
            //     auto it2 = std::next(it);
            //     if (it2 != temp_tpg[next_location].end()) 
            //     {
            //         // *it2 is the second element
            //         next_id = *it2;
            //     }
            // }

            // assert(next_id != -1); 
            
            // if (curr_decision[blocking_agent_id] || next_id != agent_id)
            // {                
            //     //the blocking agent has already made the decision or current agent is not on the second order, so we cannot go
            //     agent_command[agent_id] = ExecutionCommand::STOP;
            //     curr_decision[agent_id] = true;
            //     return false;       
            // }

            // //try to simulate to see if the agent can go by pushing blocking agent
            // curr_decision[agent_id] = true;
            // if (!temp_tpg[curr_location].empty())
            //     temp_tpg[curr_location].pop_front(); //temporarily pop the current agent from temp_tpg to simulate the move

            // if (mcp(blocking_agent_id, curr_decision, agent_command) && temp_tpg[next_location].front() == agent_id)
            // {

            //     //now agent can go and clear the tpg order
            //     agent_command[agent_id] = ExecutionCommand::GO;
            //     cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            //     // curr_decision[agent_id] = true;
            //     return true;
            // }
            // else
            // {
                //the blocking agent cannot go, so we cannot go
                agent_command[agent_id] = ExecutionCommand::STOP;
                curr_decision[agent_id] = true;
                return false;
            // }
        }
    }
    
}
