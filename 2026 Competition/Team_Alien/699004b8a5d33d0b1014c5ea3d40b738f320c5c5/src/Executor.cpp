#include "Executor.h"
#include "heuristics.h"

Executor::~Executor()
{
#if EXECUTOR_USE_RL
    if (rl_model) {
        torch_model_free(rl_model);
        rl_model = nullptr;
    }
#endif
#if EXECUTOR_LOG_DATA
    if (log_file.is_open())
        log_file.close();
#endif
    delete env;
}

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time*env->max_counter);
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

#if EXECUTOR_USE_RL
    {
        std::string model_path = env->file_storage_path + "/bc_policy_scripted.pt";
        std::string config_path = env->file_storage_path + "/model_config.json";

        rl_model = torch_model_load(model_path.c_str());
        if (rl_model) {
            rl_model_loaded = true;
            // Always normalize by actual map dimensions so features stay in [0,1]
            rl_norm_cols = (float)std::max(env->cols - 1, 1);
            rl_norm_rows = (float)std::max(env->rows - 1, 1);
            std::cout << "[Executor] Loaded RL policy (map " << env->cols << "x"
                      << env->rows << ", norm " << rl_norm_cols << "x" << rl_norm_rows
                      << ")" << std::endl;
        } else {
            std::cerr << "[Executor] WARNING: Failed to load RL policy from " << model_path
                      << ". Falling back to baseline MCP." << std::endl;
            rl_model_loaded = false;
        }
    }
#endif

#if EXECUTOR_LOG_DATA
    log_file.open("rl_executor/data/executor_log.csv");
    log_file << "timestep,agent_id,"
             << "actual_x,actual_y,orientation,in_delay,"
             << "predicted_x,predicted_y,"
             << "staged_count,staged_front,"
             << "tpg_current,tpg_target,"
             << "dist_to_goal,has_goal,"
             << "action,expert_action"
             << std::endl;
#endif
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (predicted_states.size() != env->num_of_agents)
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
            predicted_states[i].timestep+=1;
            curr_states[i] = predicted_states[i];
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    //update the tpg based on the current system states from last tick
    for (int i = 0; i < env->system_states.size(); i++)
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
#if EXECUTOR_USE_RL
    if (rl_model_loaded)
    {
        rl_next_command(agent_command);
    }
    else
#endif
    {
        vector<bool> decided(env->num_of_agents, false);
        for (int i = 0; i < env->system_states.size(); i++)
        {
            if (!decided[i])
                mcp(i, decided, agent_command);
        }
    }

#if EXECUTOR_LOG_DATA
    log_tick_data(agent_command);
#endif
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    curr_decision[agent_id] = true;

    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }

    if (env->staged_actions[agent_id].front() != Action::FW)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    int curr_location = env->system_states[agent_id].location;
    int next_location = curr_location + moves[env->system_states[agent_id].orientation];

    if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    // Convoy following: if the blocker is already transitioning away in the same direction,
    // we can safely follow it (ActionModel verifies no physical collision)
    int blocker = tpg[next_location].front();
    if (env->system_states[blocker].location == next_location &&
        env->system_states[blocker].moveType == State::Transition &&
        env->system_states[blocker].orientation == env->system_states[agent_id].orientation)
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    agent_command[agent_id] = ExecutionCommand::STOP;
    return false;
}

// Delay-aware helpers

int Executor::compute_divergence(int agent_id)
{
    if ((int)predicted_states.size() <= agent_id)
        return 0;
    int pred_loc = predicted_states[agent_id].location;
    int actual_loc = env->system_states[agent_id].location;
    if (pred_loc == actual_loc)
        return 0;
    int pred_x = pred_loc % env->cols;
    int pred_y = pred_loc / env->cols;
    int actual_x = actual_loc % env->cols;
    int actual_y = actual_loc / env->cols;
    return abs(pred_x - actual_x) + abs(pred_y - actual_y);
}

void Executor::resync_diverged_agents()
{
    // Currently a no-op. Direct resync of predicted_states breaks TPG consistency.
    // Delay compensation is handled in the scheduler via system_states-based costs.
}

int Executor::get_tpg_queue_length(int location)
{
    if (location < 0 || location >= (int)tpg.size())
        return 0;
    return (int)tpg[location].size();
}

int Executor::get_target_location(int agent_id)
{
    int moves[4] = {1, env->cols, -1, -env->cols};
    int loc = env->system_states[agent_id].location;
    int ori = env->system_states[agent_id].orientation;
    return loc + moves[ori];
}

int Executor::get_heuristic_to_goal(int agent_id)
{
    if (env->goal_locations[agent_id].empty())
        return -1;
    int goal_loc = env->goal_locations[agent_id].front().first;
    int agent_loc = env->system_states[agent_id].location;
    return DefaultPlanner::get_h(env, agent_loc, goal_loc);
}

#if EXECUTOR_USE_RL

void Executor::rl_next_command(std::vector<ExecutionCommand> & agent_command)
{
    // Build feature array for all agents (batch inference)
    const int FEATURE_DIM = 21;
    int n = env->num_of_agents;
    float mc = rl_norm_cols;
    float mr = rl_norm_rows;

    std::vector<float> features(n * FEATURE_DIM, 0.0f);

    for (int i = 0; i < n; i++)
    {
        float* f = &features[i * FEATURE_DIM];

        int actual_loc = env->system_states[i].location;
        float actual_x = (float)(actual_loc % env->cols);
        float actual_y = (float)(actual_loc / env->cols);
        int ori = env->system_states[i].orientation;
        int in_delay = env->system_states[i].delay.inDelay ? 1 : 0;

        int pred_loc = (i < (int)predicted_states.size()) ? predicted_states[i].location : actual_loc;
        float pred_x = (float)(pred_loc % env->cols);
        float pred_y = (float)(pred_loc / env->cols);

        int staged_count = (int)env->staged_actions[i].size();
        int staged_front = -1;
        if (!env->staged_actions[i].empty())
        {
            Action a = env->staged_actions[i].front();
            if (a == Action::FW) staged_front = 0;
            else if (a == Action::CR) staged_front = 1;
            else if (a == Action::CCR) staged_front = 2;
            else if (a == Action::W) staged_front = 3;
        }

        int tpg_current = get_tpg_queue_length(actual_loc);
        int target_loc = get_target_location(i);
        int tpg_target = get_tpg_queue_length(target_loc);
        int dist_to_goal = get_heuristic_to_goal(i);
        int has_goal = env->goal_locations[i].empty() ? 0 : 1;

        // Encode features (same order as Python encode_features)
        f[0] = actual_x / mc;
        f[1] = actual_y / mr;
        if (ori >= 0 && ori < 4) f[2 + ori] = 1.0f;
        f[6] = (float)in_delay;
        f[7] = pred_x / mc;
        f[8] = pred_y / mr;
        f[9] = (pred_x - actual_x) / mc;
        f[10] = (pred_y - actual_y) / mr;
        f[11] = std::min((float)staged_count / 20.0f, 1.0f);
        if (staged_front == -1) f[12] = 1.0f;
        else if (staged_front >= 0 && staged_front <= 3) f[13 + staged_front] = 1.0f;
        f[17] = std::min((float)tpg_current / 10.0f, 1.0f);
        f[18] = std::min((float)tpg_target / 10.0f, 1.0f);
        f[19] = (dist_to_goal < 0) ? 1.0f : std::min((float)dist_to_goal / 100.0f, 1.0f);
        f[20] = (float)has_goal;
    }

    // Run inference through C wrapper
    std::vector<int> results(n, 0);
    int ret = torch_model_predict(rl_model, features.data(), n, FEATURE_DIM, results.data());
    if (ret != 0) {
        // Inference failed, fall back to MCP for this tick
        std::vector<bool> decided(n, false);
        for (int i = 0; i < n; i++)
            if (!decided[i]) mcp(i, decided, agent_command);
        return;
    }

    // Apply RL decisions with TPG safety check + convoy following
    int moves[4] = {1, env->cols, -1, -env->cols};
    for (int i = 0; i < n; i++)
    {
        if (env->staged_actions[i].empty())
        {
            agent_command[i] = ExecutionCommand::STOP;
            continue;
        }
        if (env->staged_actions[i].front() != Action::FW)
        {
            agent_command[i] = ExecutionCommand::GO;
            continue;
        }
        int curr_location = env->system_states[i].location;
        int curr_orientation = env->system_states[i].orientation;
        int next_location = curr_location + moves[curr_orientation];
        if (tpg[next_location].empty() || tpg[next_location].front() == i)
        {
            agent_command[i] = (results[i] == 1) ? ExecutionCommand::GO : ExecutionCommand::STOP;
            continue;
        }
        // TPG blocked — allow convoy following if blocker is already transitioning same direction
        int blocker = tpg[next_location].front();
        if (env->system_states[blocker].location == next_location &&
            env->system_states[blocker].moveType == State::Transition &&
            env->system_states[blocker].orientation == curr_orientation)
        {
            agent_command[i] = (results[i] == 1) ? ExecutionCommand::GO : ExecutionCommand::STOP;
        }
        else
        {
            agent_command[i] = ExecutionCommand::STOP;
        }
    }
}

#endif // EXECUTOR_USE_RL

#if EXECUTOR_LOG_DATA

void Executor::log_tick_data(const std::vector<ExecutionCommand>& agent_command)
{
    if (!log_file.is_open())
        return;

    int moves[4] = {1, env->cols, -1, -env->cols};

    for (int i = 0; i < env->num_of_agents; i++)
    {
        int actual_loc = env->system_states[i].location;
        int actual_x = actual_loc % env->cols;
        int actual_y = actual_loc / env->cols;
        int ori = env->system_states[i].orientation;
        int in_delay = env->system_states[i].delay.inDelay ? 1 : 0;

        int pred_loc = (i < (int)predicted_states.size()) ? predicted_states[i].location : actual_loc;
        int pred_x = pred_loc % env->cols;
        int pred_y = pred_loc / env->cols;

        int staged_count = (int)env->staged_actions[i].size();
        int staged_front = -1;
        if (!env->staged_actions[i].empty())
        {
            Action a = env->staged_actions[i].front();
            if (a == Action::FW) staged_front = 0;
            else if (a == Action::CR) staged_front = 1;
            else if (a == Action::CCR) staged_front = 2;
            else if (a == Action::W) staged_front = 3;
        }

        int tpg_current = get_tpg_queue_length(actual_loc);
        int target_loc = get_target_location(i);
        int tpg_target = get_tpg_queue_length(target_loc);

        int dist_to_goal = get_heuristic_to_goal(i);
        int has_goal = env->goal_locations[i].empty() ? 0 : 1;

        int action = (agent_command[i] == ExecutionCommand::GO) ? 1 : 0;

        // Compute what baseline MCP would have decided (expert label for DAgger)
        int expert_action = 0; // default STOP
        if (env->staged_actions[i].empty())
        {
            expert_action = 0; // STOP
        }
        else if (env->staged_actions[i].front() != Action::FW)
        {
            expert_action = 1; // GO (rotations are safe)
        }
        else
        {
            int next_loc = actual_loc + moves[ori];
            if (tpg[next_loc].empty() || tpg[next_loc].front() == i)
                expert_action = 1; // GO (TPG clear)
            else
                expert_action = 0; // STOP (TPG blocked)
        }

        log_file << env->system_timestep << "," << i << ","
                 << actual_x << "," << actual_y << "," << ori << "," << in_delay << ","
                 << pred_x << "," << pred_y << ","
                 << staged_count << "," << staged_front << ","
                 << tpg_current << "," << tpg_target << ","
                 << dist_to_goal << "," << has_goal << ","
                 << action << "," << expert_action
                 << std::endl;
    }
}

#endif // EXECUTOR_LOG_DATA
