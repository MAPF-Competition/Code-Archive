// Default scheduler baseline implementation.
//
// Keeps persistent sets of free agents and free tasks across timesteps, then
// greedily matches each free agent to the task with minimum heuristic distance
// makespan. This version preserves the 07185b4 ordering policy and adds a
// small cache for the task-internal path length so the scheduler spends less
// time recomputing the same task suffix distances.

#include "scheduler.h"

#include <algorithm>
#include <unordered_map>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

static std::unordered_map<int, int> task_tail_distance_cache;
static int initial_turn_weight = 0;

static int turn_distance(int from_orientation, int to_orientation)
{
    int diff = std::abs(from_orientation - to_orientation);
    return std::min(diff, 4 - diff);
}

static int initial_turn_penalty(const SharedEnvironment* env, int agent, int target)
{
    if (initial_turn_weight == 0)
        return 0;

    const State & state = env->curr_states.at(agent);
    int source = state.location;
    if (source == target)
        return 0;

    int sr = source / env->cols;
    int sc = source % env->cols;
    int tr = target / env->cols;
    int tc = target % env->cols;

    int best = 2;
    if (tc > sc)
        best = std::min(best, turn_distance(state.orientation, 0));
    if (tr > sr)
        best = std::min(best, turn_distance(state.orientation, 1));
    if (tc < sc)
        best = std::min(best, turn_distance(state.orientation, 2));
    if (tr < sr)
        best = std::min(best, turn_distance(state.orientation, 3));
    return initial_turn_weight * best;
}

static int task_makespan_for_agent(SharedEnvironment* env, int agent, int task_id)
{
    const Task & task = env->task_pool[task_id];
    if (task.idx_next_loc >= (int)task.locations.size())
        return INT_MAX;

    int first_loc = task.locations.at(task.idx_next_loc);
    int dist = DefaultPlanner::get_h(env, env->curr_states.at(agent).location, first_loc);
    dist += initial_turn_penalty(env, agent, first_loc);

    auto cache_it = task_tail_distance_cache.find(task_id);
    if (cache_it != task_tail_distance_cache.end())
        return dist + cache_it->second;

    int tail = 0;
    int c_loc = first_loc;
    for (int idx = task.idx_next_loc + 1; idx < (int)task.locations.size(); idx++)
    {
        int loc = task.locations.at(idx);
        tail += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    task_tail_distance_cache[task_id] = tail;
    return dist + tail;
}

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    // cout<<"schedule initialise limit" << preprocess_time_limit<<endl;
    // DefaultPlanner::init_heuristics(env);
    mt.seed(0);
    free_agents.clear();
    free_tasks.clear();
    task_tail_distance_cache.clear();
    initial_turn_weight = 1;
    if (env->map_name.find("orz") != std::string::npos ||
        env->map_name.find("iron") != std::string::npos ||
        env->map_name.find("maze") != std::string::npos)
    {
        initial_turn_weight = 0;
    }
    return;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    // cout<<"schedule plan limit" << time_limit <<endl;

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    int min_task_i, min_task_makespan, dist, count;
    clock_t start = clock();

    bool sort_free_agents = true;
    if (env->map_name.find("random") != std::string::npos ||
        env->map_name.find("orz") != std::string::npos)
    {
        sort_free_agents = false;
    }

    if (!sort_free_agents)
    {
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

                dist = task_makespan_for_agent(env, i, t_id);

                // update the new minimum makespan
                if (dist < min_task_makespan){
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                count++;
            }

            // assign the best free task to the agent i (assuming one exists)
            if (min_task_i != -1){
                proposed_schedule[i] = min_task_i;
                it = free_agents.erase(it);
                free_tasks.erase(min_task_i);
                task_tail_distance_cache.erase(min_task_i);
            }
            // nothing to assign
            else{
                proposed_schedule[i] = -1;
                it++;
            }
        }
    }
    else
    {
        std::vector<int> agent_order(free_agents.begin(), free_agents.end());
        std::sort(agent_order.begin(), agent_order.end());

        for (int i : agent_order)
        {
            if (free_agents.find(i) == free_agents.end())
            {
                continue;
            }

            if (std::chrono::steady_clock::now() > endtime)
            {
                break;
            }

            assert(env->curr_task_schedule[i] == -1);

            min_task_i = -1;
            min_task_makespan = INT_MAX;
            count = 0;

            for (int t_id : free_tasks)
            {
                if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                {
                    break;
                }

                dist = task_makespan_for_agent(env, i, t_id);

                if (dist < min_task_makespan){
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                count++;
            }

            if (min_task_i != -1){
                proposed_schedule[i] = min_task_i;
                free_agents.erase(i);
                free_tasks.erase(min_task_i);
                task_tail_distance_cache.erase(min_task_i);
            }
            else{
                proposed_schedule[i] = -1;
            }
        }
    }
    // #ifndef NDEBUG
    // cout << "Time Usage: " <<  ((float)(clock() - start))/CLOCKS_PER_SEC <<endl;
    // cout << "new free agents: " << env->new_freeagents.size() << " new tasks: "<< env->new_tasks.size() <<  endl;
    // cout << "free agents: " << free_agents.size() << " free tasks: " << free_tasks.size() << endl;
    // #endif
    return;
}
}
