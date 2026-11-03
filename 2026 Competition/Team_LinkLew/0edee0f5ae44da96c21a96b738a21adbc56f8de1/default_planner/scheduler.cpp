// Scheduler with Hungarian optimal task assignment.
//
// Replaces greedy matching with Hungarian algorithm for global optimality.
// Builds a cost matrix (free agents × free tasks) where each entry is the
// heuristic makespan, then solves the assignment in O(n³).
//
// Reference:
//   Kuhn, H. W. (1955). The Hungarian method for the assignment problem.

#include "scheduler.h"
#include <vector>
#include <limits>
#include <algorithm>
#include <cstdlib>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
}

// ── Hungarian algorithm for min-cost assignment ──
// Returns assignment[agent_idx] = task_idx, or -1 if unassigned.
// Uses long long to avoid integer overflow with large heuristic distances.
static std::vector<int> hungarian_assign(const std::vector<std::vector<long long>>& cost)
{
    int n_agents = (int)cost.size();
    if (n_agents == 0) return {};

    int n_tasks = (int)cost[0].size();
    if (n_tasks == 0) return std::vector<int>(n_agents, -1);

    int n = std::max(n_agents, n_tasks);
    const long long INF = (long long)1e15;

    // Build square matrix padded with INF for dummy rows/cols
    std::vector<std::vector<long long>> a(n, std::vector<long long>(n, INF));
    for (int i = 0; i < n_agents; i++)
        for (int j = 0; j < n_tasks; j++)
            a[i][j] = cost[i][j];

    // Hungarian algorithm, O(n³)
    std::vector<long long> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0), way(n + 1, 0);

    for (int i = 1; i <= n; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<long long> minv(n + 1, INF);
        std::vector<char> used(n + 1, 0);
        do {
            used[j0] = 1;
            int i0 = p[j0];
            long long delta = INF;
            int j1 = 0;
            for (int j = 1; j <= n; j++) {
                if (!used[j]) {
                    long long cur = a[i0 - 1][j - 1] - u[i0] - v[j];
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for (int j = 0; j <= n; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    // Extract assignments for real agents
    std::vector<int> assignment(n_agents, -1);
    for (int j = 1; j <= n_tasks; j++) {
        int agent = p[j] - 1;
        if (agent >= 0 && agent < n_agents) {
            // Only assign if cost is not excessive
            if (cost[agent][j - 1] < (long long)1e12) {
                assignment[agent] = j - 1;
            }
        }
    }
    return assignment;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Remove finished tasks
    std::vector<int> finished;
    for (int t : free_tasks) {
        if (env->task_pool.find(t) != env->task_pool.end() && env->task_pool.at(t).is_finished())
            finished.push_back(t);
    }
    for (int t : finished) free_tasks.erase(t);

    // Remove already-assigned tasks from pool
    for (int i = 0; i < env->num_of_agents; i++) {
        if (proposed_schedule[i] != -1 && free_tasks.count(proposed_schedule[i]))
            free_tasks.erase(proposed_schedule[i]);
    }

    if (free_agents.empty() || free_tasks.empty())
        return;

    // Build indexed lists
    std::vector<int> agent_list(free_agents.begin(), free_agents.end());
    std::vector<int> task_list(free_tasks.begin(), free_tasks.end());
    int na = (int)agent_list.size();
    int nt = (int)task_list.size();

    // Cap matrix size for performance; fall back to greedy if too large
    const int MAX_MATRIX = 200;
    if (na > MAX_MATRIX || nt > MAX_MATRIX) {
        // Fallback: greedy for large sets
        for (int ai = 0; ai < na; ai++) {
            int agent_id = agent_list[ai];
            if (std::chrono::steady_clock::now() > endtime) break;

            int best_task = -1;
            long long best_cost = (long long)1e15;
            for (int tj = 0; tj < nt; tj++) {
                int task_id = task_list[tj];
                long long dist = 0;
                int c_loc = env->curr_states[agent_id].location;
                if (env->task_pool.find(task_id) != env->task_pool.end()) {
                    for (int loc : env->task_pool.at(task_id).locations) {
                        dist += DefaultPlanner::get_h(env, c_loc, loc);
                        c_loc = loc;
                    }
                }
                if (dist < best_cost) {
                    best_cost = dist;
                    best_task = task_id;
                }
            }
            if (best_task != -1) {
                proposed_schedule[agent_id] = best_task;
                free_agents.erase(agent_id);
                free_tasks.erase(best_task);
            }
        }
        return;
    }

    // Build cost matrix: cost[agent_idx][task_idx] = heuristic makespan
    std::vector<std::vector<long long>> cost(na, std::vector<long long>(nt, (long long)1e15));

    for (int ai = 0; ai < na; ai++) {
        int agent_id = agent_list[ai];
        for (int tj = 0; tj < nt; tj++) {
            int task_id = task_list[tj];
            long long dist = 0;
            int c_loc = env->curr_states[agent_id].location;

            if (env->task_pool.find(task_id) != env->task_pool.end()) {
                for (int loc : env->task_pool.at(task_id).locations) {
                    dist += DefaultPlanner::get_h(env, c_loc, loc);
                    c_loc = loc;
                }
            } else {
                dist = (long long)1e15;
            }
            cost[ai][tj] = dist;
        }
    }

    // Solve Hungarian
    std::vector<int> assignment = hungarian_assign(cost);

    // Apply assignments
    for (int ai = 0; ai < na; ai++) {
        int agent_id = agent_list[ai];
        int tj = assignment[ai];
        if (tj >= 0 && tj < nt) {
            int task_id = task_list[tj];
            proposed_schedule[agent_id] = task_id;
            free_agents.erase(agent_id);
            free_tasks.erase(task_id);
        }
    }
}

}
