#include "BatchPriority.h"
#include "heuristics.h"
#include <queue>
#include <algorithm>
#include <cmath>

void BatchPriority::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    DefaultPlanner::init_heuristics(env);
}

static int estimate_direction(int src, int dst, int cols)
{
    int src_r = src / cols, src_c = src % cols;
    int dst_r = dst / cols, dst_c = dst % cols;
    int dr = dst_r - src_r;
    int dc = dst_c - src_c;
    if (std::abs(dc) >= std::abs(dr))
        return dc >= 0 ? 0 : 2;
    else
        return dr >= 0 ? 1 : 3;
}

static int manhattan(int a, int b, int cols)
{
    return std::abs(a / cols - b / cols) + std::abs(a % cols - b % cols);
}

void BatchPriority::plan(SharedEnvironment* env, int time_limit,
                          std::vector<int>& proposed_schedule)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit / 2 - 10);

    for (int a : env->new_freeagents)
        proposed_schedule[a] = -1;

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty()) return;

    struct Assignment {
        int cost;
        int agent;
        int task;
        bool operator>(const Assignment& o) const { return cost > o.cost; }
    };

    std::priority_queue<Assignment, std::vector<Assignment>, std::greater<Assignment>> pq;

    const int cols = env->cols;

    // OPTIMIZATION: Pre-build a task location index for fast nearest-task lookup
    // Instead of scanning all tasks per agent, use Manhattan pre-filter
    struct TaskEntry {
        int task_id;
        int first_loc;  // Location of first errand
    };
    std::vector<TaskEntry> task_list;
    task_list.reserve(free_tasks.size());
    for (int t_id : free_tasks)
    {
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        if (it->second.locations.empty()) continue;
        task_list.push_back({t_id, it->second.locations[0]});
    }

    // How many candidates to evaluate with exact heuristic per agent
    // For large instances, use Manhattan pre-filter to pick top candidates
    const int EXACT_K = (env->num_of_agents > 2000) ? 15 :
                        (env->num_of_agents > 500) ? 25 : 50;

    for (int agent_id : free_agents)
    {
        if (std::chrono::steady_clock::now() > endtime) break;

        int agent_loc = env->curr_states[agent_id].location;
        int agent_ori = env->curr_states[agent_id].orientation;

        // Phase 1: Fast Manhattan pre-filter to find nearby tasks
        // O(T) but with cheap integer math, not BFS lookups
        std::vector<std::pair<int, int>> manhattan_costs; // (manhattan_dist, index_in_task_list)
        manhattan_costs.reserve(task_list.size());
        for (int i = 0; i < (int)task_list.size(); i++)
        {
            int md = manhattan(agent_loc, task_list[i].first_loc, cols);
            manhattan_costs.push_back({md, i});
        }

        // Keep top EXACT_K*2 by Manhattan (cheap partial sort)
        int candidates = std::min((int)manhattan_costs.size(), EXACT_K * 2);
        if (candidates > 0)
        {
            std::partial_sort(manhattan_costs.begin(),
                              manhattan_costs.begin() + candidates,
                              manhattan_costs.end());
            manhattan_costs.resize(candidates);
        }

        // Phase 2: Compute exact heuristic only for nearby candidates
        std::vector<std::pair<int, int>> exact_costs; // (cost, task_id)
        exact_costs.reserve(candidates);

        for (auto& [md, idx] : manhattan_costs)
        {
            if (std::chrono::steady_clock::now() > endtime) break;

            int t_id = task_list[idx].task_id;
            auto task_it = env->task_pool.find(t_id);
            if (task_it == env->task_pool.end()) continue;

            int dist = 0;
            int c_loc = agent_loc;
            for (int loc : task_it->second.locations)
            {
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }

            // Orientation bonus
            int ori_bonus = 0;
            int first_loc = task_list[idx].first_loc;
            if (first_loc != agent_loc)
            {
                int needed_dir = estimate_direction(agent_loc, first_loc, cols);
                ori_bonus = (needed_dir == agent_ori) ? -2 : 0;
            }

            exact_costs.push_back({dist + ori_bonus, t_id});
        }

        // Keep top EXACT_K
        int final_k = std::min((int)exact_costs.size(), EXACT_K);
        if (final_k > 0 && (int)exact_costs.size() > final_k)
        {
            std::partial_sort(exact_costs.begin(),
                              exact_costs.begin() + final_k,
                              exact_costs.end());
            exact_costs.resize(final_k);
        }

        for (auto& [cost, t_id] : exact_costs)
        {
            pq.push({cost, agent_id, t_id});
        }
    }

    // Greedily assign best pairs
    std::unordered_set<int> assigned_agents;
    std::unordered_set<int> assigned_tasks;

    while (!pq.empty())
    {
        if (std::chrono::steady_clock::now() > endtime) break;

        auto [cost, agent, task] = pq.top();
        pq.pop();

        if (assigned_agents.count(agent) || assigned_tasks.count(task))
            continue;

        proposed_schedule[agent] = task;
        assigned_agents.insert(agent);
        assigned_tasks.insert(task);
        free_agents.erase(agent);
        free_tasks.erase(task);
    }

    // Safety: validate all assignments
    for (int i = 0; i < (int)proposed_schedule.size(); i++)
    {
        if (proposed_schedule[i] != -1 &&
            env->task_pool.find(proposed_schedule[i]) == env->task_pool.end())
        {
            proposed_schedule[i] = -1;
        }
    }
}
