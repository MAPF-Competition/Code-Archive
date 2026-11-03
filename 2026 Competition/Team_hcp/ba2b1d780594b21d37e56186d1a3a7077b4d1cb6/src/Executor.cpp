#include "Executor.h"

void Executor::initialize(int preprocess_time_limit)
{
    previous_locations.resize(env->num_of_agents, -1);
    my_agents_by_loc.resize(env->map.size(), -1);
    my_predicted_agents_by_loc.resize(env->map.size(), -1);
    my_predicted_agents_by_loc2.resize(env->map.size(), -1);
    minPlanSteps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;


    // from default
    window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1; //calculate the window size based on the communication time limit and action execution time
    previous_locations.resize(env->num_of_agents, -1);

}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{

    // Default implementation: always append, update the predicted states based on moves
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
        previous_locations[i] = env->system_states[i].location; //for use of keep track of tpg in move function
    }

    auto curr_states = predicted_states;

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    //first apppend all actions and tpg location to window size
    for (int timestep = 0; timestep < plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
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
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(plan[i][timestep] == Action::FW ? "FW" : (plan[i][timestep] == Action::CR ? "CR" : (plan[i][timestep] == Action::CCR ? "CCR" : (plan[i][timestep] == Action::NA ? "NA" : "W"))))<<" new prediceted state location "<<new_location<<" orientation "<<new_orientation<<endl;
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;   
            curr_states[i].timestep+=1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    //now run a mcp simulation assuming no delays for a windowed size, and obtain the actions
    vector<int> action_index(env->num_of_agents,0); //keep track of the next action index for each agent in the staged actions 
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++)
    {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++)
        {

            if (staged_actions[i].size() <= action_index[i])//no action left to proceed
            {
                curr_states[i].timestep++;//treat as wait
                continue;
            }

            //simulate with mcp (no delay)
            Action curr_action = staged_actions[i][action_index[i]];
            int curr_location = curr_states[i].location;
            int curr_orientation = curr_states[i].orientation;
            int new_location = curr_location;
            int new_orientation = curr_orientation;
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(curr_action == Action::FW ? "FW" : (curr_action == Action::CR ? "CR" : (curr_action == Action::CCR ? "CCR" : (curr_action == Action::NA ? "NA" : "W"))))<<" current state location "<<curr_location<<" orientation "<<curr_orientation<<endl;

            assert(tpg[curr_location].front() == i);

            if (curr_action == Action::FW)
            {
                new_location = curr_location + moves[curr_orientation];
                assert(!tpg[new_location].empty());
                if (tpg[new_location].front() == i)
                {
                    //you can go
                    action_index[i]++;
                }
                else
                {
                    new_location = curr_location; //cannot move because of the dependency, stay at the current location
                }
            }
            else if (curr_action == Action::CR)
            {
                new_orientation = (curr_orientation + 1) % 4;
                //you can go because it's just rotation
                action_index[i]++;
            }
            else if (curr_action == Action::CCR)
            {
                new_orientation = (curr_orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
                //you can go because it's just rotation
                action_index[i]++;
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;   
        }
        //clear dependency
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
            {
                temp_tpg[pre_states[i].location].push_back(i);
                // cout<<"inserting "<<i<<" into tpg loc "<<pre_states[i].location<<endl;
            }

            if (pre_states[i].location != curr_states[i].location) //agent move
            {
                //insert location into temp tpg, and pop the current location from tpg
                assert(tpg[pre_states[i].location].front() == i);
                tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
                // cout<<"inserting "<<i<<" into tpg loc "<<curr_states[i].location<<endl;
            }
        }
    }
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (action_index[i] < staged_actions[i].size())
        {
            staged_actions[i].resize(action_index[i]);//remove the actions that are not executed in the windowed simulation
            // cout<<"resizing staged actions for agent "<<i<<" to "<<action_index[i]<<" window size "<<window_size<<endl;
        }
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;

































    // // cout<<"#### system_timestep "<<env->system_timestep<<endl;

    // std::vector<std::vector<Action>> plan = plan_struct.actions;

    // if (predicted_states.size() != env->num_of_agents) {  // we are at timestep 0
    //     predicted_states = env->system_states;
    // }

    // // cout<<"     stage starting " << " env->num_of_agents " << env->num_of_agents <<endl;

    // int moves[4] = {1, env->cols, -1, -env->cols};
    // std::fill(my_agents_by_loc.begin(), my_agents_by_loc.end(), -1);
    // std::fill(my_predicted_agents_by_loc.begin(), my_predicted_agents_by_loc.end(), -1);
    // std::fill(my_predicted_agents_by_loc2.begin(), my_predicted_agents_by_loc2.end(), -1);
    // // collect possible location reservations for the next 2 steps (n max 2 currently)
    // for (int i = 0; i < env->num_of_agents; i++) {
    //     my_agents_by_loc[env->system_states[i].location] = i;
    //     int new_location = env->system_states[i].location;
    //     int new_orientation = env->system_states[i].orientation;
    //     if (!staged_actions[i].empty()) { 
    //         auto action = staged_actions[i][0]; 
    //         if (action == Action::FW) { 
    //         new_location = new_location + moves[new_orientation];
    //         } 
    //         else if (action == Action::CR) {
    //             new_orientation = (new_orientation + 1) % 4;
    //         }
    //         else if (action == Action::CCR) {
    //             new_orientation = (new_orientation - 1) % 4;
    //             if (new_orientation == -1) new_orientation = 3;
    //         }
    //         my_predicted_agents_by_loc[new_location] = i;
    //     }
    //     if (staged_actions[i].size() > 1) { 
    //         auto action = staged_actions[i][1]; 
    //         if (action == Action::FW) { 
    //             new_location = new_location + moves[new_orientation];
    //         } 
    //         else if (action == Action::CR) {
    //             new_orientation = (new_orientation + 1) % 4;
    //         }
    //         else if (action == Action::CCR) {
    //             new_orientation = (new_orientation - 1) % 4;
    //             if (new_orientation == -1) new_orientation = 3;
    //         }
    //         my_predicted_agents_by_loc2[new_location] = i;
    //     }
    // }

    // int n = 2;  // 1 or 2 currently
    // // stage everything until the queue size is n*env->max_counter  ticks
    // for (int i = 0; i < env->num_of_agents; i++) {
    //     int tickCount = 0;
    //     int step = 0;
    //     int new_location = env->system_states[i].location;
    //     int new_orientation = env->system_states[i].orientation;
    //     // count the current ticks in the queue and follow the movements of the agent
    //     while (step < staged_actions[i].size()) {
    //         auto action = staged_actions[i][step]; 
    //         if (action == Action::W) {
    //             tickCount = tickCount + env->max_counter;
    //             int waitCount = 0;
    //             while (step < staged_actions[i].size() && waitCount < env->max_counter && staged_actions[i][step] == Action::W) {
    //                 waitCount++;
    //                 step++;
    //             } 
    //         }
    //         else if (action == Action::FW) { 
    //             new_location = new_location + moves[new_orientation];
    //             tickCount = tickCount + env->max_counter; 
    //             step++;
    //         } 
    //         else if (action == Action::CR) {
    //             new_orientation = (new_orientation + 1) % 4;
    //             tickCount = tickCount + env->max_counter; 
    //             step++;
    //         }
    //         else if (action == Action::CCR) {
    //             new_orientation = (new_orientation - 1) % 4;
    //             if (new_orientation == -1) new_orientation = 3;
    //             tickCount = tickCount + env->max_counter; 
    //             step++;
    //         }
    //     }
    //     for (int step = 0; step < plan[i].size(); step++) {
    //         if (tickCount >= n*env->max_counter) { break; }
    //         auto action = plan[i][step];
    //         if (action == Action::FW) {
    //             new_location = new_location + moves[new_orientation];
    //             if ((my_agents_by_loc[new_location] != -1 && my_agents_by_loc[new_location] != i) || 
    //                 (my_predicted_agents_by_loc[new_location] != -1 && my_predicted_agents_by_loc[new_location] != i) ||
    //                 (my_predicted_agents_by_loc2[new_location] != -1 && my_predicted_agents_by_loc2[new_location] != i)
    //             ) { break; }    // predictions might slip on each other
    //             staged_actions[i].push_back(action);
    //             tickCount = tickCount + env->max_counter;
    //         } 
    //         else if (action == Action::CR) {
    //             new_orientation = (new_orientation + 1) % 4;
    //             staged_actions[i].push_back(action);
    //             tickCount = tickCount + env->max_counter;
    //         }
    //         else if (action == Action::CCR) {
    //             new_orientation = (new_orientation - 1) % 4;
    //             if (new_orientation == -1) new_orientation = 3;
    //             staged_actions[i].push_back(action);
    //             tickCount = tickCount + env->max_counter;
    //         }
    //         else if (action == Action::W) {
    //             for (int w = 0; w < env->max_counter; w++) {
    //                 // if (tickCount >= n*env->max_counter) { break; }
    //                 staged_actions[i].push_back(Action::W);
    //                 tickCount++;
    //             }
    //         }
    //     }
    // }

    // // predicted_states will be used in the planner as the current state of the agents
    // // cout<<"     prediction starting "<<endl;
    // for (int i = 0; i < env->num_of_agents; i++) {
    //     int new_location = env->system_states[i].location;
    //     int new_orientation = env->system_states[i].orientation;
    //     int limit = staged_actions[i].size();
    //     for (int step = 0; step < limit; step++) {
    //         auto action = staged_actions[i][step];
    //         if (action == Action::FW) {
    //             new_location = new_location + moves[new_orientation];
    //         }
    //         else if (action == Action::CR) {
    //             new_orientation = (new_orientation + 1) % 4;
    //         }
    //         else if (action == Action::CCR) {
    //             new_orientation = (new_orientation - 1) % 4;
    //             if (new_orientation == -1) new_orientation = 3;
    //         }
    //     }
    //     predicted_states[i].location = new_location;
    //     predicted_states[i].orientation = new_orientation;
    //     predicted_states[i].timestep+=1;
    // } 
    // // cout<<"#### process_new_plan finished at system_timestep "<<env->system_timestep<<endl<<endl;
    // return predicted_states;

}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{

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
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }
    for (int i = 0; i < env->system_states.size(); i++)
    {

        mcp(i, agent_command);
    }

    return;























    // // cout<<"executor next_command with exec_time_limit: "<<exec_time_limit<<endl;

    // //always go if there are staged actions begin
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
    // //always go if there are staged actions end

    // // cout <<"---   system_timestep "<<env->system_timestep << " next step finished " << endl ; 
    // return;
}


bool Executor::mcp(int agent_id, std::vector<ExecutionCommand> & agent_command)
{
    // cout<<"mcp for "<<agent_id<<endl;
    if (env->staged_actions[agent_id].empty())
    {
        //no action, just stop and wait for the next plan, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW) 
    {
        //try to go but still stay at current location because it's not move forward, no tpg order clear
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
            //try to go and can go, clear the tpg order
            agent_command[agent_id] = ExecutionCommand::GO;

            // cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            return true;
        }
        else
        {
                //the blocking agent cannot go, so we cannot go
                agent_command[agent_id] = ExecutionCommand::STOP;
                return false;
        }
    }
    
}


