#include "TaskScheduler.h"
#include <chrono>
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
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

int TaskScheduler::computeAgentLoad(int agent_id) {
    int task_id = env->curr_task_schedule[agent_id];
    if (task_id == -1) return 0;

    int load = 0;
    int curr_loc = env->curr_states.at(agent_id).location;
    const auto& locations = env->task_pool[task_id].locations;

    int prev_loc = curr_loc;
    for (int loc : locations) {
        load += DefaultPlanner::get_h(env, prev_loc, loc);
        prev_loc = loc;
    }

    return load;
}

float TaskScheduler::computeWeightedLoad(int agent_id) {
    int base_load = computeAgentLoad(agent_id);
    if (base_load == 0) return 0.0f;

    // 预计完成时间 = 当前时间步 + 剩余路径长度
    int current_time = env->curr_timestep;
    int estimated_completion_time = current_time + base_load;

    // 加权负载 = 基础负载 + 时间加权因子 * 预计完成时间
    float weighted_load = base_load + TIME_WEIGHT_FACTOR * estimated_completion_time;

    return weighted_load;
}

int TaskScheduler::computeDynamicThreshold(int free_agent_count, int total_agent_count) {
    if (total_agent_count == 0) return BASE_WEIGHTED_LOAD_THRESHOLD;
    
    float free_ratio = static_cast<float>(free_agent_count) / total_agent_count;
    int target_threshold = current_dynamic_threshold;
    
    // 高负载情况：空闲智能体少，提高阈值优先保障核心任务（减少弹性协助触发）
    if (free_ratio < HIGH_LOAD_AGENT_RATIO) {
        target_threshold = std::min(current_dynamic_threshold + THRESHOLD_ADJUSTMENT_STEP, 
                                   MAX_WEIGHTED_LOAD_THRESHOLD);
    }
    // 低负载情况：空闲智能体多，降低阈值最大化任务吞吐量（增加弹性协助触发）
    else if (free_ratio > LOW_LOAD_AGENT_RATIO) {
        target_threshold = std::max(current_dynamic_threshold - THRESHOLD_ADJUSTMENT_STEP, 
                                   MIN_WEIGHTED_LOAD_THRESHOLD);
    }
    // 中等负载：向基础阈值恢复
    else {
        if (current_dynamic_threshold > BASE_WEIGHTED_LOAD_THRESHOLD) {
            target_threshold = std::max(current_dynamic_threshold - THRESHOLD_ADJUSTMENT_STEP/2, 
                                       BASE_WEIGHTED_LOAD_THRESHOLD);
        } else if (current_dynamic_threshold < BASE_WEIGHTED_LOAD_THRESHOLD) {
            target_threshold = std::min(current_dynamic_threshold + THRESHOLD_ADJUSTMENT_STEP/2, 
                                       BASE_WEIGHTED_LOAD_THRESHOLD);
        }
    }
    
    // 记录历史用于恢复判断
    prev_free_agent_count = free_agent_count;
    current_dynamic_threshold = target_threshold;
    return target_threshold;
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    free_agents.clear();
    free_tasks.clear();
    agent_loads.assign(env->num_of_agents, 0);
    prev_free_agent_count = 0;
    current_dynamic_threshold = BASE_WEIGHTED_LOAD_THRESHOLD;
    DefaultPlanner::schedule_initialize(limit, env);    
}

/**
 * Plans a task schedule within a specified time limit.
 * 
 * This function schedules tasks by calling shedule_plan function in default planner with half of the given time limit,
 * adjusted for timing error tolerance. The planned schedule is output to the provided schedule vector.
 * 
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule A reference to a vector that will be populated with the proposed schedule (next task id for each agent).
 */

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);
    // cout<<"schedule plan limit" << time_limit <<endl;

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // 计算动态阈值：基于当前全局空闲智能体数量
    int dynamic_threshold = computeDynamicThreshold(free_agents.size(), env->num_of_agents);
    
    // 弹性智能体池机制：按加权负载升序排序（低负载优先激活）
    std::vector<std::pair<float, int>> elastic_pool; // <weighted_load, agent_id>
    elastic_pool.reserve(free_agents.size());
    for (int agent : free_agents) {
        float weighted_load = computeWeightedLoad(agent);
        elastic_pool.push_back({weighted_load, agent});
    }
    std::sort(elastic_pool.begin(), elastic_pool.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });

    int min_task_i, min_task_makespan, dist, c_loc, count;
    clock_t start = clock();

    // iterate over the free agents in load order (elastic pool first)
    for (const auto& pair : elastic_pool) {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }
        int i = pair.second;
        
        // skip if already processed (not in free_agents anymore)
        if (free_agents.find(i) == free_agents.end()) {
            continue;
        }

        assert(env->curr_task_schedule[i] == -1);
        
        // 获取该智能体的加权负载用于后续判定
        float agent_weighted_load = pair.first;
            
        min_task_i = -1;
        min_task_makespan = INT_MAX;
        count = 0;

        // iterate over all the unassigned tasks to find the one with the minimum makespan for agent i
        for (int t_id : free_tasks)
        {
            //check for timeout every 10 task evaluations
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
            {
                break;
            }
            dist = 0;
            c_loc = env->curr_states.at(i).location;

            // iterate over the locations (errands) of the task to compute the makespan to finish the task
            // makespan: the time for the agent to complete all the errands of the task t_id in order
            for (int loc : env->task_pool[t_id].locations){
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }

            // 计算任务的预计完成时间用于加权
            int task_estimated_finish = env->curr_timestep + dist;

            // update the new minimum makespan with weighted adjustment
            int weighted_dist = dist;
            // 使用动态阈值替代固定阈值，实现基于全局负载的自适应调整
            if (agent_weighted_load > dynamic_threshold) {
                if (task_estimated_finish > HIGH_LOAD_THRESHOLD + env->curr_timestep) {
                    // 高负载时增加惩罚，低负载时减少惩罚，实现动态平衡
                    int penalty = task_estimated_finish - (HIGH_LOAD_THRESHOLD + env->curr_timestep);
                    // 根据空闲智能体比例调整惩罚力度（动态阈值间接反映）
                    if (free_agents.size() < env->num_of_agents * HIGH_LOAD_AGENT_RATIO) {
                        // 高系统负载时：大幅提高惩罚，优先保障核心短任务
                        weighted_dist += penalty * 2;
                    } else if (free_agents.size() > env->num_of_agents * LOW_LOAD_AGENT_RATIO) {
                        // 低系统负载时：轻微惩罚，允许接受长任务以最大化吞吐量
                        weighted_dist += penalty / 2;
                    } else {
                        weighted_dist += penalty;
                    }
                }
            }

            if (weighted_dist < min_task_makespan){
                min_task_i = t_id;
                min_task_makespan = weighted_dist;
            }
            count++;            
        }

        // assign the best free task to the agent i (assuming one exists)
        if (min_task_i != -1){
            proposed_schedule[i] = min_task_i;
            free_agents.erase(i);
            free_tasks.erase(min_task_i);
        }
        // nothing to assign
        else{
            proposed_schedule[i] = -1;
            // keep agent in free_agents for next iteration
        }
    }
    // #ifndef NDEBUG
    // cout << "Time Usage: " <<  ((float)(clock() - start))/CLOCKS_PER_SEC <<endl;
    // cout << "new free agents: " << env->new_freeagents.size() << " new tasks: "<< env->new_tasks.size() <<  endl;
    // cout << "free agents: " << free_agents.size() << " free tasks: " << free_tasks.size() << endl;
    // #endif
    return;
}
