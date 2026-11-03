#include "my_scheduler.h"
#include <algorithm>
#include <numeric>
#include <climits>
#include <cassert>
#include <random>
#include <chrono>
#include <cmath>
#include <unordered_map>

namespace MyScheduler {

static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

// Spatial bucket parameters
static int bucket_rows = 0;
static int bucket_cols = 0;
static int band_h = 1;
static int band_w = 1;

// Compute the cost (makespan) for an agent to complete a task
static int compute_task_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    for (int loc : env->task_pool[task_id].locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

// Get spatial bucket index for a map location
static int get_bucket(int loc, int cols)
{
    int row = loc / cols;
    int col = loc % cols;
    return (row / band_h) * bucket_cols + (col / band_w);
}

// Get neighboring bucket indices (3x3 neighborhood, expanding to 5x5 if needed)
static void get_nearby_buckets(int bucket, std::vector<int>& result, int radius = 1)
{
    result.clear();
    int br = bucket / bucket_cols;
    int bc = bucket % bucket_cols;
    for (int dr = -radius; dr <= radius; dr++) {
        for (int dc = -radius; dc <= radius; dc++) {
            int nr = br + dr;
            int nc = bc + dc;
            if (nr >= 0 && nr < bucket_rows && nc >= 0 && nc < bucket_cols) {
                result.push_back(nr * bucket_cols + nc);
            }
        }
    }
}

// Hungarian algorithm (Jonker-Volgenant / Kuhn-Munkres)
static std::vector<int> hungarian(const std::vector<std::vector<int>>& cost, int n_agents, int n_tasks)
{
    int n = std::max(n_agents, n_tasks);
    const int INF = 1e9;

    std::vector<int> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0);
    std::vector<int> way(n + 1, 0);

    for (int i = 1; i <= n_agents; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<int> minv(n + 1, INF);
        std::vector<bool> used(n + 1, false);

        do {
            used[j0] = true;
            int i0 = p[j0], delta = INF, j1 = -1;

            for (int j = 1; j <= n; j++) {
                if (!used[j]) {
                    int cur;
                    if (i0 <= n_agents && j <= n_tasks) {
                        cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    } else {
                        cur = INF - u[i0] - v[j];
                    }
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
        } while (j0);
    }

    std::vector<int> assignment(n_agents, -1);
    for (int j = 1; j <= n; j++) {
        if (p[j] > 0 && p[j] <= n_agents && j <= n_tasks) {
            assignment[p[j] - 1] = j - 1;
        }
    }
    return assignment;
}

// Spatial-bucket sorted greedy: fast, good-quality assignment for large instances
static void spatial_greedy(
    std::vector<int>& proposed_schedule,
    SharedEnvironment* env,
    std::chrono::steady_clock::time_point endtime)
{
    // Build spatial hash of free tasks
    std::unordered_map<int, std::vector<int>> task_buckets;
    for (int t_id : free_tasks) {
        int loc = env->task_pool.at(t_id).locations[0]; // first waypoint
        int bucket = get_bucket(loc, env->cols);
        task_buckets[bucket].push_back(t_id);
    }

    // For each agent, find best task from nearby buckets
    struct Assignment {
        int agent_id;
        int task_id;
        int cost;
    };
    std::vector<Assignment> candidates;
    candidates.reserve(free_agents.size());

    std::vector<int> nearby;
    std::unordered_set<int> task_taken; // track tasks already assigned

    for (int agent_id : free_agents) {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int a_loc = env->curr_states[agent_id].location;
        int a_bucket = get_bucket(a_loc, env->cols);

        int best_task = -1;
        int best_cost = INT_MAX;

        // Search expanding radius until we find candidates
        for (int radius = 1; radius <= std::max(bucket_rows, bucket_cols); radius++) {
            get_nearby_buckets(a_bucket, nearby, radius);
            for (int nb : nearby) {
                auto it = task_buckets.find(nb);
                if (it == task_buckets.end()) continue;
                for (int t_id : it->second) {
                    int cost = compute_task_cost(env, agent_id, t_id);
                    if (cost < best_cost) {
                        best_cost = cost;
                        best_task = t_id;
                    }
                }
            }
            if (best_task != -1) break; // found at least one candidate
        }

        if (best_task != -1) {
            candidates.push_back({agent_id, best_task, best_cost});
        }
    }

    // Sort by cost: shortest agent-task distances first
    std::sort(candidates.begin(), candidates.end(),
        [](const Assignment& a, const Assignment& b) { return a.cost < b.cost; });

    // Assign greedily from cheapest
    for (const auto& c : candidates) {
        if (task_taken.count(c.task_id)) continue; // task already assigned
        if (proposed_schedule[c.agent_id] != -1) continue; // agent already assigned

        proposed_schedule[c.agent_id] = c.task_id;
        task_taken.insert(c.task_id);
        free_agents.erase(c.agent_id);
        free_tasks.erase(c.task_id);
    }

    // Second pass for agents whose preferred task was taken — find next best
    if (!free_agents.empty() && !free_tasks.empty()) {
        // Rebuild buckets with remaining tasks
        task_buckets.clear();
        for (int t_id : free_tasks) {
            int loc = env->task_pool.at(t_id).locations[0];
            int bucket = get_bucket(loc, env->cols);
            task_buckets[bucket].push_back(t_id);
        }

        auto it = free_agents.begin();
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;

            int agent_id = *it;
            int a_loc = env->curr_states[agent_id].location;
            int a_bucket = get_bucket(a_loc, env->cols);

            int best_task = -1;
            int best_cost = INT_MAX;

            for (int radius = 1; radius <= std::max(bucket_rows, bucket_cols); radius++) {
                get_nearby_buckets(a_bucket, nearby, radius);
                for (int nb : nearby) {
                    auto bit = task_buckets.find(nb);
                    if (bit == task_buckets.end()) continue;
                    for (int t_id : bit->second) {
                        int cost = compute_task_cost(env, agent_id, t_id);
                        if (cost < best_cost) {
                            best_cost = cost;
                            best_task = t_id;
                        }
                    }
                }
                if (best_task != -1) break;
            }

            if (best_task != -1) {
                proposed_schedule[agent_id] = best_task;
                // Remove from bucket
                auto& bvec = task_buckets[get_bucket(env->task_pool.at(best_task).locations[0], env->cols)];
                bvec.erase(std::remove(bvec.begin(), bvec.end(), best_task), bvec.end());
                it = free_agents.erase(it);
                free_tasks.erase(best_task);
            } else {
                ++it;
            }
        }
    }
}

void initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    DefaultPlanner::init_heuristics(env);

    // Setup spatial bucket parameters based on map size
    // Target: ~20x20 cells per bucket for good spatial locality
    band_h = std::max(1, env->rows / 15);
    band_w = std::max(1, env->cols / 15);
    bucket_rows = (env->rows + band_h - 1) / band_h;
    bucket_cols = (env->cols + band_w - 1) / band_w;
}

void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    typedef std::chrono::steady_clock::time_point TimePoint;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Track free agents and tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    int na = (int)free_agents.size();
    int nt = (int)free_tasks.size();

    // For small instances: use Hungarian (optimal assignment)
    if (na <= 400 && nt <= 400) {
        std::vector<int> agents_vec(free_agents.begin(), free_agents.end());
        std::vector<int> tasks_vec(free_tasks.begin(), free_tasks.end());

        std::vector<std::vector<int>> cost_matrix(na, std::vector<int>(nt, 0));

        bool timed_out = false;
        for (int i = 0; i < na && !timed_out; i++) {
            for (int j = 0; j < nt; j++) {
                if (j % 50 == 0 && std::chrono::steady_clock::now() > endtime) {
                    timed_out = true;
                    break;
                }
                cost_matrix[i][j] = compute_task_cost(env, agents_vec[i], tasks_vec[j]);
            }
        }

        if (!timed_out) {
            std::vector<int> assignment = hungarian(cost_matrix, na, nt);
            for (int i = 0; i < na; i++) {
                if (assignment[i] >= 0 && assignment[i] < nt) {
                    int agent_id = agents_vec[i];
                    int task_id = tasks_vec[assignment[i]];
                    proposed_schedule[agent_id] = task_id;
                    free_agents.erase(agent_id);
                    free_tasks.erase(task_id);
                }
            }
            return;
        }
        // Fall through to spatial greedy on timeout
    }

    // For large instances: spatial-bucket sorted greedy
    spatial_greedy(proposed_schedule, env, endtime);
}

} // namespace MyScheduler
