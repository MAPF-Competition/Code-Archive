#include "scheduler.h"
#include <algorithm> // 添加 algorithm 用于 std::partial_sort
#include <vector>
#include <utility>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    // cout<<"schedule initialise limit" << preprocess_time_limit<<endl;
    DefaultPlanner::init_heuristics(env);
    mt.seed(0); 
    return;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    // cout<<"number of new free agents: "<<env->new_freeagents.size()<<" number of new tasks: "<<env->new_tasks.size()<<endl;
    
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    int dist, c_loc, count;
    clock_t start = clock();

    // pair 结构为: <makespan_dist, task_id>
    std::vector<std::pair<int, int>> evaluated_tasks;
    evaluated_tasks.reserve(free_tasks.size());

    // iterate over the free agents to decide which task to assign to each of them
    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end())
    {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }
        int i = *it;

        assert(env->curr_task_schedule[i] == -1);
            
        // 每次为新机器人分配时，清空候选任务列表，但不释放内存容量
        evaluated_tasks.clear(); 
        count = 0;

        // iterate over all the unassigned tasks to compute makespan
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
            for (int loc : env->task_pool[t_id].locations){
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }

            // 【核心修改】将计算出的任务消耗和 ID 存入备选数组
            evaluated_tasks.push_back({dist, t_id});
            count++;            
        }

        // 挑选并分配任务
        if (!evaluated_tasks.empty())
        {
            // 【核心修改】获取候选任务数量，最多取前 3 个
            int k = std::min(3, (int)evaluated_tasks.size());

            // 使用 partial_sort 进行局部排序，将 makespan 最小的前 k 个任务放到数组最前面
            // partial_sort 的时间复杂度是 O(N log k)，比 sort(O(N log N)) 跑得快得多！
            std::partial_sort(evaluated_tasks.begin(), evaluated_tasks.begin() + k, evaluated_tasks.end());

            // 在这前 k 个任务中，生成一个随机索引[0, k-1]
            std::uniform_int_distribution<int> dist_rand(0, k - 1);
            int rand_idx = dist_rand(mt);
            
            // 取出被随机选中的任务 ID
            int selected_task_id = evaluated_tasks[rand_idx].second;

            // 分配任务，并在集合中移除对应数据
            proposed_schedule[i] = selected_task_id;
            it = free_agents.erase(it);
            free_tasks.erase(selected_task_id);
        }
        // nothing to assign
        else{
            proposed_schedule[i] = -1;
            it++;
        }
    }
    
    return;
}
}