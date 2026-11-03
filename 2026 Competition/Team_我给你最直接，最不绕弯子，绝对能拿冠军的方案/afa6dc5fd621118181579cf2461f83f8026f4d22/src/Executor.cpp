#include "Executor.h"
#include <algorithm>
#include <limits>
#include <numeric>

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
        executor.tpg[location].push_back({i, replay_states[i].timestep});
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
                executor.tpg[new_location].push_back({i, replay_states[i].timestep + 1});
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

    // Initialize priority management (1.2)
    agent_priorities.assign(env->num_of_agents, 0.0f);
    agent_goals.assign(env->num_of_agents, -1);
    initial_plan_lengths.assign(env->num_of_agents, 0);
    consecutive_stops.assign(env->num_of_agents, 0);

    // Initialize per-agent window limits (1.1)
    agent_window_limits.assign(env->num_of_agents, window_size);
    // cout<<"executor initialized with window size: "<<window_size<<endl;
}

void Executor::reset_stats()
{
    stats_counter = 0;
    recent_pop_count = 0;
    recent_block_count = 0;
    recent_stop_count = 0;
}

// 1.1: Calculate congestion cost for agent's future path based on current TPG state
// Sums weighted queue lengths at future locations along the planned path
int Executor::calculate_path_congestion(int agent_id, const vector<State>& curr_states,
                                        const vector<vector<Action>>& plan, int max_lookahead) const
{
    if (agent_id < 0 || agent_id >= static_cast<int>(plan.size()) || plan[agent_id].empty())
        return 0;

    int congestion_score = 0;
    int location = curr_states[agent_id].location;
    int orientation = curr_states[agent_id].orientation;
    const int moves[4] = {1, env->cols, -1, -env->cols};

    int steps = std::min(max_lookahead, static_cast<int>(plan[agent_id].size()));

    for (int t = 0; t < steps; ++t)
    {
        Action action = plan[agent_id][t];
        int next_location = location;
        int next_orientation = orientation;

        // Simulate the action to get next state
        if (action == Action::FW)
        {
            if (orientation >= 0 && orientation < 4)
            {
                int candidate = location + moves[orientation];
                if (is_valid_location(env, candidate))
                    next_location = candidate;
            }
        }
        else if (action == Action::CR)
        {
            next_orientation = (orientation + 1) % 4;
        }
        else if (action == Action::CCR)
        {
            next_orientation = (orientation + 3) % 4;
        }
        // W and NA keep current location

        // Check TPG queue length at this future location (higher = more congested)
        if (is_valid_location(env, next_location))
        {
            // Weight closer locations more heavily (urgency factor)
            int distance_weight = steps - t;
            congestion_score += static_cast<int>(tpg[next_location].size()) * distance_weight;
        }

        location = next_location;
        orientation = next_orientation;
    }

    return congestion_score;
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
        //insert start locations to tpg with current timestep
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back({i, env->system_timestep});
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

    // 1.1: Dynamic per-agent window adjustment based on system load and congestion
    // Calculate load as ratio of agents with pending staged actions
    int active_agents = 0;
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (!env->staged_actions[i].empty()) {
            active_agents++;
        }
    }
    float load = static_cast<float>(active_agents) / env->num_of_agents;

    // Adjust per-agent window: high load -> smaller window, low load -> larger window
    // Scale factor: 1.0 at load 0, down to 0.3 at load 1.0
    float scale = 1.0f - 0.7f * load;
    for (int i = 0; i < env->num_of_agents; ++i) {
        int adjusted = static_cast<int>(window_size * scale);
        adjusted = std::max(min_window_size, std::min(max_window_size, adjusted));
        agent_window_limits[i] = adjusted;
    }

    // 1.1: Individual congestion-aware window adjustment
    // Further refine per-agent windows based on predicted conflicts in their future paths
    for (int i = 0; i < env->num_of_agents; ++i) {
        // Skip agents without valid plans
        if (i >= static_cast<int>(plan.size()) || plan[i].empty())
            continue;

        int congestion = calculate_path_congestion(i, curr_states, plan, agent_window_limits[i]);

        // Normalize congestion score (0 to 1)
        // Theoretical max: every step has queue of all agents ahead
        float max_possible = static_cast<float>(env->num_of_agents) * agent_window_limits[i];
        float congestion_ratio = (max_possible > 0.0f) ?
            std::min(1.0f, static_cast<float>(congestion) / max_possible) : 0.0f;

        // High congestion -> reduce window to avoid over-committing to congested areas
        float congestion_scale = 1.0f - congestion_weight * congestion_ratio;
        int adjusted = static_cast<int>(agent_window_limits[i] * congestion_scale);

        // Degradation: extreme congestion forces minimum window to unlock local deadlock
        if (congestion_ratio > 0.8f) {
            adjusted = min_window_size;
        }

        // Ensure bounds
        adjusted = std::max(min_window_size, std::min(max_window_size, adjusted));
        agent_window_limits[i] = adjusted;
    }

    if (process_plan_type == APPEND_WINDOW)
    {
        // Use max of per-agent windows as the global insert limit
        int max_agent_window = *std::max_element(agent_window_limits.begin(), agent_window_limits.end());
        insert_limit = std::min(insert_limit, max_agent_window);
    }

    // Local consistency repair (variant 1.1): single-step lookahead with strict truncation
    // FW: 0 repairs allowed (immediate truncate on conflict)
    // CR/CCR: 1 repair allowed (insert 1 W, truncate if still conflicting)
    vector<int> plan_idx(env->num_of_agents, 0);  // Track current position in plan for each agent
    vector<bool> repair_attempted(env->num_of_agents, false);  // Whether we already tried repair for current action
    vector<bool> agent_active(env->num_of_agents, true);

    // Append actions with single-step lookahead repair
    for (int timestep = 0; timestep < insert_limit; timestep++)
    {
        // Track moves made this timestep for conflict detection (edge conflicts)
        vector<int> prev_locations(env->num_of_agents, -1);
        vector<bool> moved_this_tick(env->num_of_agents, false);

        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (!agent_active[i])
                continue;

            if (plan_idx[i] >= static_cast<int>(plan[i].size()) || plan_idx[i] >= agent_window_limits[i])
            {
                agent_active[i] = false;
                continue;
            }

            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            bool valid_forward = true;
            Action action = plan[i][plan_idx[i]];
            bool repaired = false;

            if (action == Action::FW)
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
                        // Check for conflicts with agents already processed this timestep
                        bool conflict = false;

                        // 1. Vertex conflict: target location occupied by another agent moving/staying there
                        for (int j = 0; j < i; j++)
                        {
                            if (!agent_active[j]) continue;
                            if (curr_states[j].location == candidate)
                            {
                                conflict = true;
                                break;
                            }
                        }

                        // 2. Edge conflict (swap): another agent moved from candidate to our current location
                        if (!conflict)
                        {
                            for (int j = 0; j < i; j++)
                            {
                                if (!agent_active[j] || !moved_this_tick[j]) continue;
                                if (curr_states[j].location == curr_states[i].location && prev_locations[j] == candidate)
                                {
                                    conflict = true;
                                    break;
                                }
                            }
                        }

                        // 3. TPG conflict: check local consistency with existing commitments
                        // Clean expired entries first (1.2)
                        while (!tpg[candidate].empty() && tpg[candidate].front().timestep < env->system_timestep)
                            tpg[candidate].pop_front();
                        if (!conflict && !tpg[candidate].empty() && tpg[candidate].front().agent_id != i)
                        {
                            conflict = true;
                        }

                        // Variant 1.1: FW has 0 repairs allowed, truncate immediately on conflict
                        if (conflict)
                        {
                            agent_active[i] = false;
                            continue;
                        }
                        else
                        {
                            new_location = candidate;
                        }
                    }
                }

                if (valid_forward)
                {
                    tpg[new_location].push_back({i, predicted_states[i].timestep});
                }
            }
            else if (action == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
                // Variant 1.1: Rotations allow up to 1 repair (handled via repair_attempted flag if conflict detected)
                // Reset repair flag when action is successfully planned
                repair_attempted[i] = false;
            }
            else if (action == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation + 3) % 4;
                // Variant 1.1: Rotations allow up to 1 repair
                repair_attempted[i] = false;
            }
            else
            {
                // NA or W in original plan
                repair_attempted[i] = false;
            }

            if (!repaired)
            {
                // Record previous location for edge conflict detection
                prev_locations[i] = curr_states[i].location;
                if (new_location != curr_states[i].location)
                {
                    moved_this_tick[i] = true;
                }

                predicted_states[i].location = new_location;
                predicted_states[i].orientation = new_orientation;
                predicted_states[i].timestep += 1;
                curr_states[i] = predicted_states[i];

                // Add to staged_actions
                if (action != Action::NA && action != Action::W && (action != Action::FW || valid_forward))
                {
                    staged_actions[i].push_back(action);
                }
                
                // Advance plan index for this agent (variant 1.1: separate plan tracking)
                plan_idx[i]++;
            }
        }
    }
    // Update goals and initial plan lengths based on actually inserted actions (1.2)
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (plan_idx[i] > 0)
        {
            initial_plan_lengths[i] += plan_idx[i];
            // curr_states[i] holds the final state after inserted actions
            agent_goals[i] = curr_states[i].location;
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

    // Update priorities before making decisions (1.2)
    update_priorities();

    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;

        // Clean expired entries from previous location before checking (1.2)
        if (is_valid_location(env, prev_location)) {
            while (!tpg[prev_location].empty() && tpg[prev_location].front().timestep < env->system_timestep)
                tpg[prev_location].pop_front();
        }

        // cout<<"tpg for agent "<<i<<" prev loc "<< prev_location<<" tpg first "<<tpg[prev_location].front().agent_id<<endl;
        if (!is_valid_location(env, prev_location) ||
            !is_valid_location(env, curr_location) ||
            tpg[prev_location].empty() ||
            tpg[prev_location].front().agent_id != i)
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

    // Create ordered list of agents by priority (higher priority first) (1.2)
    vector<int> agent_order(env->num_of_agents);
    iota(agent_order.begin(), agent_order.end(), 0);
    sort(agent_order.begin(), agent_order.end(), [this](int a, int b) {
        return agent_priorities[a] > agent_priorities[b];
    });

    // Process agents in priority order (1.2)
    for (int idx : agent_order)
    {
        if (!decided[idx])
            mcp(idx, decided, agent_command);
    }

    // Count blocks: agents that wanted to move FW but got STOP due to TPG conflict
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (had_no_actions[i])
        {
            recent_stop_count++;
            consecutive_stops[i]++;
        }
        else if (agent_command[i] == ExecutionCommand::STOP && 
                 !env->staged_actions[i].empty() &&
                 env->staged_actions[i].front() == Action::FW)
        {
            recent_block_count++;
            consecutive_stops[i]++;
        }
        else if (agent_command[i] == ExecutionCommand::GO)
        {
            consecutive_stops[i] = 0;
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

        // Clean expired entries before checking (1.2)
        while (!tpg[next_location].empty() && tpg[next_location].front().timestep < env->system_timestep)
            tpg[next_location].pop_front();

        if (tpg[next_location].empty() || tpg[next_location].front().agent_id == agent_id)
        {
            //try to go and can go, clear the tpg order
            agent_command[agent_id] = ExecutionCommand::GO;
            // if (!tpg[curr_location].empty())
            //     tpg[curr_location].pop_front();

            curr_decision[agent_id] = true;
            consecutive_stops[agent_id] = 0; // Reset consecutive stops on success (1.2)
            // cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            return true;
        }
        else
        {
            int blocking_agent = tpg[next_location].front().agent_id;

            // Check if we have higher priority than the blocking agent (1.2)
            if (agent_priorities[agent_id] > agent_priorities[blocking_agent] + 0.05f) // threshold to avoid thrashing
            {
                // Preempt: remove blocking agent from tpg and give it STOP
                tpg[next_location].pop_front();

                // Mark blocking agent as decided with STOP
                agent_command[blocking_agent] = ExecutionCommand::STOP;
                curr_decision[blocking_agent] = true;
                consecutive_stops[blocking_agent]++;

                // Now we can go
                agent_command[agent_id] = ExecutionCommand::GO;
                curr_decision[agent_id] = true;
                consecutive_stops[agent_id] = 0;
                return true;
            }
            else
            {
                //the blocking agent has higher or equal priority, so we cannot go
                agent_command[agent_id] = ExecutionCommand::STOP;
                curr_decision[agent_id] = true;
                return false;
            }
        }
    }
    
}

float Executor::compute_priority(int agent_id)
{
    // Factors:
    // 1. Task completion progress: higher is better (closer to goal)
    // 2. Remaining actions: fewer is better (less work left)
    // 3. Manhattan distance to goal: shorter is better

    float progress = 0.0f;
    if (initial_plan_lengths[agent_id] > 0) {
        int remaining = env->staged_actions[agent_id].size();
        int completed = initial_plan_lengths[agent_id] - remaining;
        progress = static_cast<float>(completed) / initial_plan_lengths[agent_id];
    }

    float remaining_factor = 1.0f / (1.0f + env->staged_actions[agent_id].size());

    float distance_factor = 0.0f;
    if (agent_goals[agent_id] >= 0 && is_valid_location(env, agent_goals[agent_id])) {
        int curr_row = env->system_states[agent_id].location / env->cols;
        int curr_col = env->system_states[agent_id].location % env->cols;
        int goal_row = agent_goals[agent_id] / env->cols;
        int goal_col = agent_goals[agent_id] % env->cols;
        int manhattan = abs(curr_row - goal_row) + abs(curr_col - goal_col);
        distance_factor = 1.0f / (1.0f + manhattan);
    }

    // Combine factors with weights
    // Progress is most important, then distance, then remaining
    float priority = progress * 0.5f + distance_factor * 0.3f + remaining_factor * 0.2f;

    // Boost priority for agents that have been stopped consecutively to prevent starvation
    priority += consecutive_stops[agent_id] * 0.02f;

    return priority;
}

void Executor::update_priorities()
{
    agent_priorities.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        agent_priorities[i] = compute_priority(i);
    }
}
