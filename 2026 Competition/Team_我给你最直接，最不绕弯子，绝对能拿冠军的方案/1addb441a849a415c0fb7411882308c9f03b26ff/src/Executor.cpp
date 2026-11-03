#include "Executor.h"

void Executor::initialize(int preprocess_time_limit)
{
    window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1;
    previous_locations.resize(env->num_of_agents, -1);
    // 设置格点容量，默认为1（每个格点每个时间步最多允许1个agent进入）
    cell_capacity = 1;
    cell_time_slot_usage.clear();
}

void Executor::adjust_staged_actions_for_capacity(std::vector<std::vector<Action>>& staged_actions,
                                                  const std::vector<State>& start_states,
                                                  int num_agents, int rows, int cols)
{
    // 初始化cell_time_slot_usage
    cell_time_slot_usage.clear();
    
    // 计算移动向量
    int moves[4] = {1, cols, -1, -cols};
    
    // 模拟未来每个时间步，统计每个格点的使用情况
    // 先复制一份当前状态
    std::vector<State> current_states = start_states;
    
    // 用于记录每个agent在当前时间步应该执行的动作索引
    std::vector<int> agent_action_index(num_agents, 0);
    
    // 模拟整个时间窗口
    for (int t = 0; t < window_size; t++)
    {
        // 记录这个时间步每个格点被多少个agent计划进入
        std::unordered_map<int, int> cell_usage_this_step;
        
        for (int i = 0; i < num_agents; i++)
        {
            // 如果这个agent没有更多动作，或者当前动作是等待/无效，则跳过
            if (agent_action_index[i] >= (int)staged_actions[i].size())
                continue;
            
            Action current_action = staged_actions[i][agent_action_index[i]];
            
            // 计算目标位置
            int current_location = current_states[i].location;
            int current_orientation = current_states[i].orientation;
            int target_location = current_location;
            
            if (current_action == Action::FW)
            {
                target_location = current_location + moves[current_orientation];
            }
            
            // 统计目标位置的使用
            cell_usage_this_step[target_location]++;
            
            // 更新agent状态用于下一步模拟
            if (current_action == Action::FW)
            {
                current_states[i].location = target_location;
            }
            else if (current_action == Action::CR)
            {
                current_states[i].orientation = (current_orientation + 1) % 4;
            }
            else if (current_action == Action::CCR)
            {
                current_states[i].orientation = (current_orientation + 3) % 4; // 等价于-1 mod 4
            }
            
            // 如果是有效动作（不是等待），则增加动作索引
            if (current_action != Action::NA && current_action != Action::W)
            {
                agent_action_index[i]++;
            }
        }
        
        // 更新cell_time_slot_usage
        for (const auto& cell_usage : cell_usage_this_step)
        {
            int location = cell_usage.first;
            int usage = cell_usage.second;
            
            // 确保有这个位置的记录
            if (cell_time_slot_usage.find(location) == cell_time_slot_usage.end())
            {
                cell_time_slot_usage[location] = std::vector<int>(window_size, 0);
            }
            
            // 记录这个时间步的使用量
            cell_time_slot_usage[location][t] = usage;
        }
    }
    
    // 现在根据容量限制调整staged_actions
    // 重新模拟，这次当某个格点未来时间步内使用量超过容量时，让agent等待
    current_states = start_states;
    std::fill(agent_action_index.begin(), agent_action_index.end(), 0);
    
    for (int t = 0; t < window_size; t++)
    {
        for (int i = 0; i < num_agents; i++)
        {
            if (agent_action_index[i] >= (int)staged_actions[i].size())
                continue;
            
            Action current_action = staged_actions[i][agent_action_index[i]];
            
            // 只检查前进动作
            if (current_action == Action::FW)
            {
                int current_location = current_states[i].location;
                int current_orientation = current_states[i].orientation;
                int target_location = current_location + moves[current_orientation];
                
                // 检查目标位置在未来时间步内是否有容量
                auto it = cell_time_slot_usage.find(target_location);
                if (it != cell_time_slot_usage.end())
                {
                    bool has_capacity = false;
                    for (int dt = t; dt < window_size; dt++)
                    {
                        if (it->second[dt] <= cell_capacity)  // 使用<=因为当前时间步已经被计入
                        {
                            has_capacity = true;
                            break;
                        }
                    }
                    
                    if (!has_capacity)
                    {
                        // 没有容量，让agent等待
                        staged_actions[i][agent_action_index[i]] = Action::W;
                    }
                }
            }
            
            // 更新agent状态用于下一步模拟
            if (staged_actions[i][agent_action_index[i]] == Action::FW)
            {
                int current_orientation = current_states[i].orientation;
                current_states[i].location += moves[current_orientation];
            }
            else if (staged_actions[i][agent_action_index[i]] == Action::CR)
            {
                current_states[i].orientation = (current_states[i].orientation + 1) % 4;
            }
            else if (staged_actions[i][agent_action_index[i]] == Action::CCR)
            {
                current_states[i].orientation = (current_states[i].orientation + 3) % 4;
            }
            
            // 如果是有效动作，则增加动作索引
            if (staged_actions[i][agent_action_index[i]] != Action::NA && 
                staged_actions[i][agent_action_index[i]] != Action::W)
            {
                agent_action_index[i]++;
            }
        }
    }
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

    // 先按原计划填充staged_actions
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
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;   
            curr_states[i].timestep+=1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    // 应用容量限制调整staged_actions
    adjust_staged_actions_for_capacity(staged_actions, env->system_states, env->num_of_agents, env->rows, env->cols);

    vector<int> action_index(env->num_of_agents,0);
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
                    new_location = curr_location;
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
        if (action_index[i] < staged_actions[i].size())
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
    for (int i = 0; i < env->system_states.size(); i++)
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

        // 检查TPG
        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            // 还要检查容量限制
            auto it = cell_time_slot_usage.find(next_location);
            if (it != cell_time_slot_usage.end())
            {
                // 检查未来时间步内是否有容量
                bool has_capacity = false;
                for (int dt = 0; dt < window_size; dt++)
                {
                    if (it->second[dt] < cell_capacity)
                    {
                        has_capacity = true;
                        break;
                    }
                }
                if (!has_capacity)
                {
                    agent_command[agent_id] = ExecutionCommand::STOP;
                    return false;
                }
            }
            agent_command[agent_id] = ExecutionCommand::GO;
            return true;
        }
        else
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }
}
