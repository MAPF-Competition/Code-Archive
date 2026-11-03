#include "my_scheduler.h"
#include "preprocess.h"

#include <algorithm>
#include <climits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace MyScheduler {

std::mt19937 rng;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;
std::unordered_map<int, int> task_distances;
int prev_best_total_distance = INT_MAX;

namespace {

class Hungarian {
    int n, m;
    std::vector<std::vector<int>> a;
    std::vector<int> u, v, p, way;

public:
    std::vector<int> assignment;

    Hungarian(const std::vector<std::vector<int>>& cost) {
        n = static_cast<int>(cost.size());
        m = (n > 0) ? static_cast<int>(cost[0].size()) : 0;
        assignment.resize(n, -1);
        if (n == 0 || m == 0) return;

        int k = std::max(n, m);
        a.assign(k, std::vector<int>(k, 0));
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < m; ++j)
                a[i][j] = cost[i][j];

        u.assign(k + 1, 0);
        v.assign(k + 1, 0);
        p.assign(k + 1, 0);
        way.assign(k + 1, 0);

        for (int i = 0; i < k; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<int> minv(k + 1, INT_MAX / 2);
            std::vector<char> used(k + 1, 0);
            do {
                used[j0] = 1;
                int i0 = p[j0], delta = INT_MAX, j1 = 0;
                for (int j = 0; j < k; ++j) {
                    if (!used[j + 1]) {
                        int cur = a[i0][j] - u[i0] - v[j];
                        if (cur < minv[j + 1]) {
                            minv[j + 1] = cur;
                            way[j + 1] = j0;
                        }
                        if (minv[j + 1] < delta) {
                            delta = minv[j + 1];
                            j1 = j + 1;
                        }
                    }
                }
                for (int j = 0; j <= k; ++j) {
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
            } while (j0);
        }
        for (int j = 0; j < m; ++j) {
            int agent = p[j + 1];
            if (agent >= 0 && agent < n)
                assignment[agent] = j;
        }
    }
};

} // anonymous namespace

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    rng.seed(0);
    Preprocess::init_distance_table(preprocess_time_limit, env);
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env) {
    // Verstand: skip scheduling if no agents became free this timestep
    if (env->new_freeagents.empty())
        return;

    TimePoint endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Precompute task total distances (cached, computed once per task)
    int counter = 0;
    for (int free_task_id : free_tasks) {
        if (counter % 10 == 0 && std::chrono::steady_clock::now() > endtime)
            break;

        if (task_distances.find(free_task_id) == task_distances.end()) {
            int total_dist = 0;
            int curr_loc = env->task_pool[free_task_id].locations[0];
            for (int loc : env->task_pool[free_task_id].locations) {
                total_dist += Preprocess::get_distance(env, curr_loc, loc);
                curr_loc = loc;
            }
            task_distances[free_task_id] = total_dist;
            ++counter;
        }
    }

    // Snatch: free agents + agents with assigned-but-unstarted tasks
    std::vector<int> snatch_agents(free_agents.begin(), free_agents.end());
    std::vector<int> snatch_tasks(free_tasks.begin(), free_tasks.end());

    for (const auto& elem : env->task_pool) {
        if (elem.second.agent_assigned != -1 && elem.second.idx_next_loc == 0) {
            snatch_agents.push_back(elem.second.agent_assigned);
            snatch_tasks.push_back(elem.second.task_id);
        }
    }

    if (snatch_agents.empty() || snatch_tasks.empty())
        return;

    // Build cost matrix: cost = distance(agent, pickup) + task_total_distance
    std::vector<std::vector<int>> cost_matrix(snatch_agents.size(),
                                               std::vector<int>(snatch_tasks.size(), 0));
    for (size_t i = 0; i < snatch_agents.size(); ++i) {
        int agent_id = snatch_agents[i];
        int curr_loc = env->curr_states[agent_id].location;
        for (size_t j = 0; j < snatch_tasks.size(); ++j) {
            int task_id = snatch_tasks[j];
            cost_matrix[i][j] =
                Preprocess::get_distance(env, curr_loc,
                                         env->task_pool[task_id].locations[0]) +
                task_distances[task_id];
        }
    }

    Hungarian hung(cost_matrix);

    // Verstand guard: only accept if better than previous assignment
    int total_cost = 0;
    for (size_t i = 0; i < snatch_agents.size(); ++i) {
        if (hung.assignment[i] >= 0)
            total_cost += cost_matrix[i][hung.assignment[i]];
    }

    if (total_cost < prev_best_total_distance) {
        prev_best_total_distance = total_cost;

        // Reset free sets to include snatch candidates
        free_agents.clear();
        free_agents.insert(snatch_agents.begin(), snatch_agents.end());
        free_tasks.clear();
        free_tasks.insert(snatch_tasks.begin(), snatch_tasks.end());

        for (size_t i = 0; i < snatch_agents.size(); ++i) {
            int agent_id = snatch_agents[i];
            int ti = hung.assignment[i];

            if (ti >= 0) {
                int task_id = snatch_tasks[ti];
                proposed_schedule[agent_id] = task_id;
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
            }
        }
    }
}

} // namespace MyScheduler
