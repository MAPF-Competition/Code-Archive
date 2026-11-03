#include "Executor.h"
#include <algorithm>

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
    location_visit_count.resize(env->map.size(), 0);
    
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
        window_size = INT_MAX;
    }
    
    // Initialize hotspot parameters
    hotspot_threshold = std::max(3, env->num_of_agents / 10); // location is hotspot if >= threshold agents pass through
    hotspot_window_multiplier = 2; // hotspot agents get 1/2 window size
    hotspot_tpg_refresh_interval = std::max(1, window_size / 4);
    last_hotspot_tpg_refresh = 0;
    
    // cout<<"executor initialized with window size: "<<window_size<<endl;
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    // Default implementation: always append, update the predicted states based on moves
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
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
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // Identify hotspots based on plan
    identify_hotspots(plan, curr_states);

    // Calculate effective window for each agent based on hotspot passage
    std::vector<int> effective_windows(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        effective_windows[i] = get_effective_window(i, plan[i], curr_states[i]);
    }

    // Determine max timesteps to process (limited by smallest effective window among agents with actions)
    int max_timesteps = plan[0].size();
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (!plan[i].empty() && effective_windows[i] < max_timesteps)
        {
            max_timesteps = std::min(max_timesteps, effective_windows[i]);
        }
    }

    // Refresh hotspot TPG more frequently
    if (env->system_timestep - last_hotspot_tpg_refresh >= hotspot_tpg_refresh_interval)
    {
        refresh_hotspot_tpg();
        last_hotspot_tpg_refresh = env->system_timestep;
    }

    // Append actions with hotspot-aware limits
    for (int timestep = 0; timestep < max_timesteps; timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            // Skip if this agent has reached its effective window limit
            if (timestep >= effective_windows[i])
                continue;
                
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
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
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
            //cout<<" t "<<timestep<<" agent "<<i<<" current location "<<curr_states[i].location<<" predict location "<<predicted_states[i].location<<endl;
        }
    }
    return predicted_states;
}

void Executor::identify_hotspots(const std::vector<std::vector<Action>>& plan, const vector<State>& curr_states)
{
    // Reset visit counts
    std::fill(location_visit_count.begin(), location_visit_count.end(), 0);
    hotspot_locations.clear();
    
    int moves[4] = {1, env->cols, -1, -env->cols};
    
    // Count how many agents pass through each location
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int loc = curr_states[i].location;
        int orient = curr_states[i].orientation;
        
        location_visit_count[loc]++;
        
        for (size_t t = 0; t < plan[i].size(); t++)
        {
            if (plan[i][t] == Action::FW)
            {
                loc = loc + moves[orient];
                if (loc >= 0 && loc < (int)env->map.size())
                {
                    location_visit_count[loc]++;
                }
            }
            else if (plan[i][t] == Action::CR)
            {
                orient = (orient + 1) % 4;
            }
            else if (plan[i][t] == Action::CCR)
            {
                orient = (orient - 1);
                if (orient == -1) orient = 3;
            }
        }
    }
    
    // Identify hotspots
    for (size_t loc = 0; loc < location_visit_count.size(); loc++)
    {
        if (location_visit_count[loc] >= hotspot_threshold)
        {
            hotspot_locations.insert(static_cast<int>(loc));
        }
    }
}

bool Executor::agent_passes_hotspot(int agent_id, const std::vector<Action>& actions, const State& start_state)
{
    int moves[4] = {1, env->cols, -1, -env->cols};
    int loc = start_state.location;
    int orient = start_state.orientation;
    
    if (hotspot_locations.count(loc))
        return true;
    
    for (size_t t = 0; t < actions.size(); t++)
    {
        if (actions[t] == Action::FW)
        {
            loc = loc + moves[orient];
            if (hotspot_locations.count(loc))
                return true;
        }
        else if (actions[t] == Action::CR)
        {
            orient = (orient + 1) % 4;
        }
        else if (actions[t] == Action::CCR)
        {
            orient = (orient - 1);
            if (orient == -1) orient = 3;
        }
    }
    return false;
}

int Executor::get_effective_window(int agent_id, const std::vector<Action>& actions, const State& start_state)
{
    if (agent_passes_hotspot(agent_id, actions, start_state))
    {
        // Reduce window for agents passing through hotspots
        return std::max(1, window_size / hotspot_window_multiplier);
    }
    return window_size;
}

void Executor::refresh_hotspot_tpg()
{
    // Clear and rebuild TPG for hotspot locations to reduce stale dependencies
    for (int loc : hotspot_locations)
    {
        if (!tpg[loc].empty())
        {
            // Keep only agents that are still at or near this location
            auto it = tpg[loc].begin();
            while (it != tpg[loc].end())
            {
                int agent_id = *it;
                int agent_loc = env->system_states[agent_id].location;
                // Remove agents that have moved far from this hotspot
                if (agent_loc != loc && agent_loc != loc + 1 && agent_loc != loc - 1 &&
                    agent_loc != loc + env->cols && agent_loc != loc - env->cols)
                {
                    it = tpg[loc].erase(it);
                }
                else
                {
                    ++it;
                }
            }
        }
    }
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
    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        // cout<<"tpg for agent "<<i<<" prev loc "<< prev_location<<" tpg first "<<tpg[prev_location].front()<<endl;
        assert(tpg[prev_location].front() == i);
        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            //remove the agent from the previous location in tpg
            // cout<<"pop agent "<<i<<" from location "<< prev_location<<" current at "<<curr_location<<endl;
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }
    vector<bool> decided(env->num_of_agents, false);
    //temp_tpg = tpg; //copy the tpg to temp_tpg for current timestep processing, we will update temp_tpg during mcp but keep tpg unchanged
    for (int i = 0; i < env->system_states.size(); i++)
    {
        // always try to go and clear orders because we don't know the current delay
        if (!decided[i])
            mcp(i, decided, agent_command);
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
        int next_location = curr_location + moves[curr_orientation];

        // Hotspot priority: agents at hotspot locations get priority to clear congestion
        bool is_hotspot_next = hotspot_locations.count(next_location) > 0;
        bool is_agent_at_front = tpg[next_location].empty() || tpg[next_location].front() == agent_id;
        
        // For hotspots, check if agent is within first few positions (more permissive)
        bool is_near_front = false;
        if (is_hotspot_next && !is_agent_at_front)
        {
            int pos = 0;
            for (auto it = tpg[next_location].begin(); it != tpg[next_location].end() && pos < 3; ++it, ++pos)
            {
                if (*it == agent_id)
                {
                    is_near_front = true;
                    break;
                }
            }
        }

        if (is_agent_at_front || (is_hotspot_next && is_near_front))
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
