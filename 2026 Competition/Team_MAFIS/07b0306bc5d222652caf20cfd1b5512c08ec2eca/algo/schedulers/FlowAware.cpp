#include "FlowAware.h"
#include "heuristics.h"
#include <algorithm>

void FlowAware::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    DefaultPlanner::init_heuristics(env);
    agent_density.assign(env->map.size(), 0);
}

void FlowAware::update_density(SharedEnvironment* env)
{
    // Reset and recompute density: count agents at each cell and neighbors
    std::fill(agent_density.begin(), agent_density.end(), 0);

    int cols = env->cols;
    int map_size = env->map.size();
    int dx[5] = {0, 1, -1, cols, -cols};

    for (int i = 0; i < env->num_of_agents; i++)
    {
        int loc = env->curr_states[i].location;
        for (int d = 0; d < 5; d++)
        {
            int nl = loc + dx[d];
            if (nl >= 0 && nl < map_size)
                agent_density[nl]++;
        }
    }
}

int FlowAware::compute_cost(SharedEnvironment* env, int agent, int task)
{
    int dist = 0;
    int congestion = 0;
    int c_loc = env->curr_states[agent].location;

    for (int loc : env->task_pool[task].locations)
    {
        int h = DefaultPlanner::get_h(env, c_loc, loc);
        dist += h;
        // Add congestion at the target location
        if (loc >= 0 && loc < (int)agent_density.size())
            congestion += agent_density[loc];
        c_loc = loc;
    }

    return dist + (int)(alpha * congestion);
}

void FlowAware::plan(SharedEnvironment* env, int time_limit,
                      std::vector<int>& proposed_schedule)
{
    TimePoint endtime = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(time_limit / 2 - 10);

    // Clear proposed_schedule for newly free agents (their old task completed)
    for (int a : env->new_freeagents)
        proposed_schedule[a] = -1;

    // Same pattern as default scheduler: accumulate across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty()) return;

    // Update congestion map
    update_density(env);

    // Greedy assignment with congestion-weighted cost
    auto it = free_agents.begin();
    while (it != free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime) break;

        int agent = *it;
        int best_task = -1;
        int best_cost = INT_MAX;
        int count = 0;

        for (int t_id : free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;

            int cost = compute_cost(env, agent, t_id);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_task = t_id;
            }
            count++;
        }

        if (best_task != -1)
        {
            proposed_schedule[agent] = best_task;
            it = free_agents.erase(it);
            free_tasks.erase(best_task);
        }
        else
        {
            proposed_schedule[agent] = -1;
            ++it;
        }
    }

    // Safety: validate all assignments against current task_pool
    for (int i = 0; i < (int)proposed_schedule.size(); i++)
    {
        if (proposed_schedule[i] != -1 &&
            env->task_pool.find(proposed_schedule[i]) == env->task_pool.end())
        {
            proposed_schedule[i] = -1;
        }
    }
}
