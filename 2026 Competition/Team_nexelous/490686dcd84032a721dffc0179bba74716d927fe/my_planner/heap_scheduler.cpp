#include "heap_scheduler.h"
#include "preprocess.h"

#include <algorithm>
#include <climits>
#include <queue>
#include <tuple>
#include <unordered_set>
#include <vector>

namespace HeapScheduler {

std::mt19937 rng;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    rng.seed(0);
    Preprocess::init_distance_table(preprocess_time_limit, env);
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env) {
    TimePoint endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Accumulate free agents and free tasks across timesteps (same as default scheduler)
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Build vectors for indexing
    std::vector<int> agent_list(free_agents.begin(), free_agents.end());
    std::vector<int> task_list(free_tasks.begin(), free_tasks.end());

    // Compute internal distance for each task. Prune stale tasks not in pool.
    std::unordered_map<int, int> task_metric;
    std::vector<int> valid_tasks;
    for (int t_id : task_list) {
        if (!env->task_pool.count(t_id)) {
            free_tasks.erase(t_id);
            continue;
        }
        valid_tasks.push_back(t_id);
        int d = 0;
        auto& locs = env->task_pool[t_id].locations;
        for (size_t i = 0; i + 1 < locs.size(); ++i) {
            d += Preprocess::get_distance(env, locs[i], locs[i + 1]);
        }
        task_metric[t_id] = d;
    }
    task_list = std::move(valid_tasks);

    if (free_agents.empty() || task_list.empty())
        return;

    // For each free agent, build sorted pool of (distance, task_id) pairs
    // dist = agent_to_task_first_loc * 5 + task_internal_distance
    // (weight 5 on agent-task distance per No Man's Sky formula)
    struct PoolEntry {
        int dist;
        int task_id;
    };
    std::vector<std::vector<PoolEntry>> dp(agent_list.size());

    for (size_t ai = 0; ai < agent_list.size(); ++ai) {
        int a = agent_list[ai];
        int start_loc = env->curr_states[a].location;
        auto& pool = dp[ai];
        pool.reserve(task_list.size());

        for (int t_id : task_list) {
            int first_loc = env->task_pool[t_id].locations[0];
            int dist = Preprocess::get_distance(env, start_loc, first_loc) * 5 +
                       task_metric[t_id];
            pool.push_back({dist, t_id});

            if (std::chrono::steady_clock::now() > endtime)
                goto finish_build;
        }
        std::sort(pool.begin(), pool.end(),
                  [](const PoolEntry& a, const PoolEntry& b) { return a.dist < b.dist; });
    }
finish_build:

    // Heap-based assignment per No Man's Sky lazy_solve algorithm
    using HeapElem = std::tuple<int, int, int>; // dist, agent_index, pool_index
    std::priority_queue<HeapElem, std::vector<HeapElem>, std::greater<HeapElem>> heap;

    for (size_t ai = 0; ai < agent_list.size(); ++ai) {
        if (!dp[ai].empty()) {
            heap.push({dp[ai][0].dist, (int)ai, 0});
        }
    }

    std::unordered_set<int> assigned_tasks;

    while (!heap.empty() && std::chrono::steady_clock::now() < endtime) {
        auto [dist, ai, idx] = heap.top();
        heap.pop();

        int t_id = dp[ai][idx].task_id;

        // Task still available?
        if (assigned_tasks.count(t_id) || !env->task_pool.count(t_id)) {
            ++idx;
            if (idx < (int)dp[ai].size())
                heap.push({dp[ai][idx].dist, ai, idx});
            continue;
        }

        // Assign and remove from free sets
        int a = agent_list[ai];
        proposed_schedule[a] = t_id;
        assigned_tasks.insert(t_id);
        free_agents.erase(a);
        free_tasks.erase(t_id);
    }

    // Fallback: any remaining free agent gets any available task (WPPL compatibility)
    auto it = task_list.begin();
    for (int a : free_agents) {
        while (it != task_list.end() && assigned_tasks.count(*it))
            ++it;
        if (it != task_list.end()) {
            proposed_schedule[a] = *it;
            assigned_tasks.insert(*it);
        }
    }
}

} // namespace HeapScheduler
