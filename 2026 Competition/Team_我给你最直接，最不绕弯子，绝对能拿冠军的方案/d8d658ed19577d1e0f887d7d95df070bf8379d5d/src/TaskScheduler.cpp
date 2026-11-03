#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 *
 * This function prepares the task scheduler by allocating up to half of the given preprocessing time limit
 * and adjust for a specified tolerance to account for potential timing errors.
 * It ensures that initialization does not exceed the allocated time.
 *
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 *
 */

std::mt19937 mt;
 extern void sigint_handler(int);

void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
}
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;
std::unordered_map<int, int> task_urgency;

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());
     if(env->map_name[0]!='r'){
        
          sigint_handler(1);
    }
    if (free_agents.size() < 110) {
        // 精细化操作：将地图分为10*10区域
        const int grid_size = 12;
        int cols = env->cols;
        int rows = env->rows;
        int grid_cols = (cols + grid_size - 1) / grid_size; // 列方向上的区域数
        int grid_rows = (rows + grid_size - 1) / grid_size; // 行方向上的区域数
        
        // 计算每个区域的机器人数量
        std::vector<std::vector<int>> grid_agent_count(grid_rows, std::vector<int>(grid_cols, 0));
        std::unordered_map<int, std::pair<int, int>> agent_to_grid; // 机器人id -> (grid_row, grid_col)
        
        for (int agent_id : free_agents) {
            int loc = env->curr_states.at(agent_id).location;
            int row = loc / cols;
            int col = loc % cols;
            int grid_row = row / grid_size;
            int grid_col = col / grid_size;
            grid_agent_count[grid_row][grid_col]++;
            agent_to_grid[agent_id] = {grid_row, grid_col};
        }
        
        // 记录任务位置信息
        std::unordered_map<int, std::pair<int, int>> task_final_grid; // 任务id -> (final_grid_row, final_grid_col)
        for (int task_id : free_tasks) {
            // 使用任务的最后一个位置作为完成位置
            int final_loc = env->task_pool[task_id].locations.back();
            int row = final_loc / cols;
            int col = final_loc % cols;
            int grid_row = row / grid_size;
            int grid_col = col / grid_size;
            task_final_grid[task_id] = {grid_row, grid_col};
        }
        
        // 计算平均每个区域的机器人数量
        int total_agents = env->num_of_agents;
        double avg_agents_per_grid = static_cast<double>(total_agents) / (grid_rows * grid_cols);
        
        int selected_task, task_makespan, dist, agent_loc;
        using TaskAssignment = std::tuple<double, int, int>; // (weighted_makespan, agent_id, task_id)
        std::priority_queue<TaskAssignment, std::vector<TaskAssignment>, std::greater<>> assignment_queue;
        
        // 为所有agent-task对预计算启发式值
        for (int agent_id : free_agents) {
            for (int task_id : free_tasks) {
                if (std::chrono::steady_clock::now() > endtime) break;
                
                dist = (DefaultPlanner::get_h(env, env->curr_states.at(agent_id).location, env->task_pool[task_id].locations[0])) * 6;
                agent_loc = env->curr_states.at(agent_id).location;
                
                for (int loc : env->task_pool[task_id].locations) {
                    dist += DefaultPlanner::get_h(env, agent_loc, loc);
                    agent_loc = loc;
                }
                
                // 调整权重：考虑任务完成后的区域均衡问题
                auto [final_grid_row, final_grid_col] = task_final_grid[task_id];
                double weight_factor = 1.0;
                
                // 预测接任务后对区域均衡的影响
                int current_grid_agents = grid_agent_count[final_grid_row][final_grid_col];
                
                // 如果该任务会导致目标区域的机器人数量超过平均值，则增加权重
                if (current_grid_agents + 1 > avg_agents_per_grid) {
                    // 权重基于超出平均值的程度
                    weight_factor = 1.0 + (current_grid_agents + 1 - avg_agents_per_grid) / avg_agents_per_grid;
                }
                
                double weighted_dist = dist * weight_factor;
                assignment_queue.emplace(weighted_dist, agent_id, task_id);
            }
        }
        
        // 临时保存分配结果，用于更新区域机器人计数
        std::vector<std::pair<int, int>> assignments; // (agent_id, task_id)
        
        // 从优先队列分配任务，同时考虑时间约束
        while (!assignment_queue.empty() && std::chrono::steady_clock::now() <= endtime) {
            auto [weighted_makespan, agent_id, task_id] = assignment_queue.top();
            assignment_queue.pop();
            
            if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                // 记录分配结果
                assignments.push_back({agent_id, task_id});
                
                // 更新区域机器人计数 - 从原区域减少
                auto [original_grid_row, original_grid_col] = agent_to_grid[agent_id];
                grid_agent_count[original_grid_row][original_grid_col]--;
                
                // 更新区域机器人计数 - 在目标区域增加
                auto [final_grid_row, final_grid_col] = task_final_grid[task_id];
                grid_agent_count[final_grid_row][final_grid_col]++;
                
                // 从可用集合中移除
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
            }
        }
        
        // 将分配结果应用到proposed_schedule
        for (const auto& [agent_id, task_id] : assignments) {
            proposed_schedule[agent_id] = task_id;
        }
        
        // 未分配的代理保持空闲
        for (int agent_id : free_agents) {
            proposed_schedule[agent_id] = -1;
        }
    } else {
        // 原有的处理逻辑保持不变
        for (int t_id : free_tasks) {
            task_urgency[t_id]++; // 未分配的任务，急迫程度+1
        }
        
        std::unordered_set<int>::iterator it = free_agents.begin();
        int counts = 0;
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;
            int i = *it;
            int min_task_i = -1;
            int min_task_makespan = INT_MAX;
            counts = 0;
            
            for (int t_id : free_tasks) {
                if ((counts % 20 == 0) && std::chrono::steady_clock::now() > endtime) {
                    break;
                }
                
                int dist = 0;
                int c_loc = env->curr_states.at(i).location;
                for (int loc : env->task_pool[t_id].locations) {
                    dist += DefaultPlanner::get_h(env, c_loc, loc);
                    c_loc = loc;
                }
                
                if ((5000 - env->curr_timestep) < dist) {
                    continue;
                }
                
                if ((5000 - (env->curr_timestep + 5)) < dist) {
                    dist += 100;
                }
                
                dist -= task_urgency[t_id];
                if (dist < min_task_makespan) {
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                counts++;
            }
            
            if (min_task_i != -1) {
                proposed_schedule[i] = min_task_i;
                it = free_agents.erase(it);
                free_tasks.erase(min_task_i);
            } else {
                proposed_schedule[i] = -1;
                it++;
            }
        }
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int> &proposed_schedule) {
    // Allow at most half of the time_limit for scheduling
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
     // Use at most half of time_limit to compute schedule, -10 for timing error tolerance
    schedule_plan(limit, proposed_schedule, env);
}
