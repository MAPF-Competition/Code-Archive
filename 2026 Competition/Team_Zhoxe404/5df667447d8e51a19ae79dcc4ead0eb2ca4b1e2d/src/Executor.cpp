#include "Executor.h"

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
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

    // //check how many actions we need to insert to ensure agents have enough actions to execute within the communication time limit.
    // int current_left_action_size = INT_MAX;
    // for (int i = 0; i < env->num_of_agents; i++)
    // {
    //     current_left_action_size = min(current_left_action_size, (int)staged_actions[i].size());
    // }
    // int num_insert_timesteps = window_size - current_left_action_size;

    // cout<<"current_left_action_size: "<<current_left_action_size<<endl;
    // cout<<"num_insert_timesteps: "<<num_insert_timesteps<<endl;

    //apppend actions to window size
    for (int timestep = 0; timestep < plan[0].size(); timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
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

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    int moves[4] = {1, env->cols, -1, -env->cols};

    // Step 1: Update tpg based on real system_states
    // Use robust handling for cases where tpg state may temporarily diverge from reality
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;

        if (prev_location != curr_location)
        {
            // Agent has moved, need to remove from old location in tpg
            // Robust handling: only pop if tpg[prev] is non-empty and front matches
            if (!tpg[prev_location].empty() && tpg[prev_location].front() == i)
            {
                tpg[prev_location].pop_front();
            }
            // else: tpg state inconsistent with reality (e.g., execution delay or plan deviation)
            // Skip assert to avoid crash; just log if debug needed
            previous_locations[i] = curr_location;
        }
    }

    // Step 2: Initialize all agent commands to STOP
    agent_command.assign(env->num_of_agents, ExecutionCommand::STOP);

    // Step 3: Collect forward movement candidates
    struct MoveCandidate {
        int agent_id;
        int curr_location;
        int next_location;
        int orientation;
        double score;
    };
    std::vector<MoveCandidate> candidates;

    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (env->staged_actions[i].empty())
        {
            continue;
        }

        Action next_action = env->staged_actions[i].front();

        if (next_action != Action::FW)
        {
            agent_command[i] = ExecutionCommand::GO;
            continue;
        }

        // Next action is FW, construct candidate
        int curr_location = env->system_states[i].location;
        int curr_orientation = env->system_states[i].orientation;
        int next_location = curr_location + moves[curr_orientation];

        // Basic TPG gating: only allow if tpg[next] is empty or front is self
        if (!tpg[next_location].empty() && tpg[next_location].front() != i)
        {
            continue;
        }

        double score = compute_priority_score(i, curr_location, next_location);
        candidates.push_back({i, curr_location, next_location, curr_orientation, score});
    }

    // Step 4: Sort candidates by priority score (descending)
    std::sort(candidates.begin(), candidates.end(),
              [](const MoveCandidate& a, const MoveCandidate& b) {
                  return a.score > b.score;
              });

    // Step 5: Greedy selection of maximum safe concurrent subset
    std::vector<bool> selected(env->num_of_agents, false);
    std::vector<int> selected_next_loc(env->num_of_agents, -1);

    for (const auto& cand : candidates)
    {
        int a = cand.agent_id;
        int a_next = cand.next_location;
        int a_curr = cand.curr_location;

        bool can_select = true;

        // Check 1: Vertex conflict (same target location)
        for (int other_id = 0; other_id < env->num_of_agents; other_id++)
        {
            if (!selected[other_id]) continue;
            if (selected_next_loc[other_id] == a_next)
            {
                can_select = false;
                break;
            }
        }

        // Check 2: Swap conflict (a: curr->next, b: next->curr)
        if (can_select)
        {
            for (int other_id = 0; other_id < env->num_of_agents; other_id++)
            {
                if (!selected[other_id]) continue;
                int other_curr = env->system_states[other_id].location;
                if (selected_next_loc[other_id] == a_curr && a_next == other_curr)
                {
                    can_select = false;
                    break;
                }
            }
        }

        // Check 3: Target occupied by agent that won't move this tick
        if (can_select)
        {
            for (int other_id = 0; other_id < env->num_of_agents; other_id++)
            {
                if (other_id == a) continue;
                int other_curr = env->system_states[other_id].location;
                if (other_curr == a_next)
                {
                    // Check if other will move away this tick
                    bool other_will_move = false;
                    if (selected[other_id])
                    {
                        // other is also selected to move
                        if (selected_next_loc[other_id] != -1)
                        {
                            other_will_move = true;
                        }
                    }
                    else if (!env->staged_actions[other_id].empty())
                    {
                        // other has staged action - check if it's FW that can proceed
                        Action other_action = env->staged_actions[other_id].front();
                        if (other_action == Action::FW)
                        {
                            int other_ori = env->system_states[other_id].orientation;
                            int other_next = other_curr + moves[other_ori];
                            // other can only move if tpg allows
                            if (tpg[other_next].empty() || tpg[other_next].front() == other_id)
                            {
                                other_will_move = true;
                            }
                        }
                    }

                    if (!other_will_move)
                    {
                        can_select = false;
                        break;
                    }
                }
            }
        }

        if (can_select)
        {
            selected[a] = true;
            selected_next_loc[a] = a_next;
            agent_command[a] = ExecutionCommand::GO;
        }
    }
}

bool Executor::is_hotspot_cell(int loc) const
{
    // Map encoding assumption: 0 = traversable, 1 = obstacle
    // This is based on observation in ActionModel.cpp and utils.cpp
    if (env->map[loc] == 1) {
        return false;
    }

    int rows = env->rows;
    int cols = env->cols;
    int x = loc / cols;
    int y = loc % cols;

    int degree = 0;
    // Up
    if (x > 0 && env->map[loc - cols] != 1) degree++;
    // Down
    if (x < rows - 1 && env->map[loc + cols] != 1) degree++;
    // Left
    if (y > 0 && env->map[loc - 1] != 1) degree++;
    // Right
    if (y < cols - 1 && env->map[loc + 1] != 1) degree++;

    return degree >= 3;
}

double Executor::compute_priority_score(int agent_id, int curr_location, int next_location) const
{
    double score = 0.0;

    // 1. Front-of-tpg bonus: +30 if self is at front of tpg[next]
    if (!tpg[next_location].empty() && tpg[next_location].front() == agent_id) {
        score += 30.0;
    }

    // 2. Hotspot bonus: +20 if target is a hotspot cell
    if (is_hotspot_cell(next_location)) {
        score += 20.0;
    }

    // 3. Target congestion: +10 * tpg[next].size()
    score += 10.0 * tpg[next_location].size();

    // 4. Current location queue behind: +5 * (size - 1) if positive
    int behind_count = (int)tpg[curr_location].size() - 1;
    if (behind_count > 0) {
        score += 5.0 * behind_count;
    }

    // 5. Stable tie-breaker: subtract small agent_id
    score -= 0.1 * agent_id;

    return score;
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
