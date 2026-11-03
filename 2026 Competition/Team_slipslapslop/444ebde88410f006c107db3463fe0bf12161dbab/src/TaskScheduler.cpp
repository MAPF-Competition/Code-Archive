#include "TaskScheduler.h"

#include "scheduler.h"
#include "heuristics.h"
#include "const.h"

#include <algorithm>
#include <chrono>
#include <climits>
#include <unordered_set>
#include <vector>


namespace {

// Mirrors DefaultPlanner::{free_agents, free_tasks} -- kept local so the
// greedy fallback doesn't pollute the default scheduler's globals.
std::unordered_set<int> g_free_agents;
std::unordered_set<int> g_free_tasks;
bool g_initialised = false;

constexpr long kCostInf = 1L << 30;

// O(n^3) Hungarian on a rectangular cost matrix, square-padded with kCostInf.
// Jonker-Volgenant style: single-source shortest path with dual potentials.
// match_row[r] = assigned column, or -1 if the matched cell was padding.
static void hungarian(const std::vector<std::vector<long>>& cost,
                      std::vector<int>& match_row)
{
    const int n_rows = (int)cost.size();
    const int n_cols = n_rows ? (int)cost[0].size() : 0;
    const int n = std::max(n_rows, n_cols);
    match_row.assign(n_rows, -1);
    if (n == 0) return;

    std::vector<long> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0), way(n + 1, 0);

    auto C = [&](int i, int j) -> long {
        --i; --j;
        if (i >= n_rows || j >= n_cols) return kCostInf;
        return cost[i][j];
    };

    for (int i = 1; i <= n; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<long> minv(n + 1, kCostInf * 2);
        std::vector<char> used(n + 1, false);
        do {
            used[j0] = true;
            int i0 = p[j0], j1 = -1;
            long delta = kCostInf * 2;
            for (int j = 1; j <= n; j++) {
                if (!used[j]) {
                    long cur = C(i0, j) - u[i0] - v[j];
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
                if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                else minv[j] -= delta;
            }
            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }

    for (int j = 1; j <= n; j++) {
        if (p[j] != 0 && p[j] <= n_rows && j <= n_cols) {
            int r = p[j] - 1;
            int c = j - 1;
            if (cost[r][c] < kCostInf) {
                match_row[r] = c;
            }
        }
    }
}

// n^3 ops at ~5e8 ops/sec on the eval EPYC -> 500 ops/us.
static long estimate_hungarian_us(int n_rows, int n_cols)
{
    long n = std::max(n_rows, n_cols);
    return (n * n * n) / 500L;
}

static long task_makespan(SharedEnvironment* env, int start_loc, int t_id)
{
    long dist = 0;
    int c_loc = start_loc;
    for (int loc : env->task_pool[t_id].locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

static void greedy_assign(SharedEnvironment* env, int time_limit_ms,
                          std::vector<int>& proposed_schedule)
{
    auto endtime = std::chrono::steady_clock::now()
                   + std::chrono::milliseconds(time_limit_ms);
    for (auto it = g_free_agents.begin(); it != g_free_agents.end(); ) {
        if (std::chrono::steady_clock::now() > endtime) break;
        int i = *it;
        int min_t = -1;
        long min_d = LONG_MAX;
        int loc = env->curr_states[i].location;
        for (int t : g_free_tasks) {
            long d = task_makespan(env, loc, t);
            if (d < min_d) { min_d = d; min_t = t; }
        }
        if (min_t != -1) {
            proposed_schedule[i] = min_t;
            it = g_free_agents.erase(it);
            g_free_tasks.erase(min_t);
        } else {
            proposed_schedule[i] = -1;
            ++it;
        }
    }
}

}  // namespace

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
void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);    
    g_initialised = true;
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

    // On large fleets, Hungarian exceeds the time budget and parallel-state
    // maintenance with greedy_assign risks divergence from the default's
    // free_agents/free_tasks. Delegate cleanly to the default in that regime.
    if (env->num_of_agents > 300) {
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        return;
    }
    if (!g_initialised) {
        DefaultPlanner::schedule_initialize(time_limit / 4, env);
        g_initialised = true;
    }

    g_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    g_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (limit <= 0) return;

    int n_agents = (int)g_free_agents.size();
    int n_tasks = (int)g_free_tasks.size();
    if (n_agents == 0 || n_tasks == 0) {
        for (int i : g_free_agents) proposed_schedule[i] = -1;
        return;
    }

    long est_us = estimate_hungarian_us(n_agents, n_tasks);
    if (est_us > (long)limit * 1000L / 2) {
        greedy_assign(env, limit, proposed_schedule);
        return;
    }

    std::vector<int> agents(g_free_agents.begin(), g_free_agents.end());
    std::vector<int> tasks(g_free_tasks.begin(), g_free_tasks.end());
    std::vector<std::vector<long>> cost(n_agents, std::vector<long>(n_tasks, 0));
    auto endtime = std::chrono::steady_clock::now()
                   + std::chrono::milliseconds(limit / 2);
    bool aborted = false;
    for (int r = 0; r < n_agents; r++) {
        if (std::chrono::steady_clock::now() > endtime) { aborted = true; break; }
        int loc = env->curr_states[agents[r]].location;
        for (int c = 0; c < n_tasks; c++) {
            cost[r][c] = task_makespan(env, loc, tasks[c]);
        }
    }
    if (aborted) {
        greedy_assign(env, limit / 2, proposed_schedule);
        return;
    }

    std::vector<int> match;
    hungarian(cost, match);

    for (int r = 0; r < n_agents; r++) {
        int i = agents[r];
        int c = match[r];
        if (c >= 0) {
            int t_id = tasks[c];
            proposed_schedule[i] = t_id;
            g_free_agents.erase(i);
            g_free_tasks.erase(t_id);
        } else {
            proposed_schedule[i] = -1;
        }
    }
}
