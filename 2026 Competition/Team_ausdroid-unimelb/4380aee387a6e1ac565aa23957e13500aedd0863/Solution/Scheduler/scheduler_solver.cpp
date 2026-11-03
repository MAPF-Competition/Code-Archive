#include <unordered_set>
#include <Scheduler/scheduler_solver.hpp>

#include <algorithm>
#include <chrono>
#include <limits>
#include <queue>
#include <random>
#include <tuple>

// Simple Manhattan distance heuristic
static int manhattan_distance(int loc1, int loc2, int cols) {
    if (loc1 < 0 || loc2 < 0) return std::numeric_limits<int>::max() / 4;
    int r1 = loc1 / cols;
    int c1 = loc1 % cols;
    int r2 = loc2 / cols;
    int c2 = loc2 % cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

SchedulerSolver::SchedulerSolver(SharedEnvironment *env) : env(env)
{
    if (env) {
        desires.assign(env->num_of_agents, -1);
        dp.resize(env->num_of_agents);
        timestep_updated.assign(env->num_of_agents, -1);
    }
}

int SchedulerSolver::get_dist(int r, int t) const
{
    if (!env || t < 0 || !env->task_pool.count(t)) {
        return std::numeric_limits<int>::max() / 4;
    }

    const auto &task = env->task_pool.at(t);
    if (task.locations.empty()) {
        return std::numeric_limits<int>::max() / 4;
    }

    int distance = manhattan_distance(env->curr_states.at(r).location, task.locations.front(), env->cols);
    for (size_t i = 0; i + 1 < task.locations.size(); ++i) {
        distance += manhattan_distance(task.locations[i], task.locations[i + 1], env->cols);
    }
    return distance;
}

void SchedulerSolver::rebuild_dp(int r)
{
    dp[r].clear();
    for (int t : free_tasks) {
        dp[r].emplace_back(get_dist(r, t), t);
    }
    std::sort(dp[r].begin(), dp[r].end());
    timestep_updated[r] = env->curr_timestep;
}

void SchedulerSolver::update()
{
    if (!env) {
        return;
    }

    desires.assign(env->num_of_agents, -1);
    task_to_robot.clear();
    free_robots.clear();
    free_tasks.clear();

    dp.resize(env->num_of_agents);
    timestep_updated.resize(env->num_of_agents, -1);

    // Step 1: Build free_tasks - ONLY tasks without an assigned agent
    for (const auto &[task_id, task] : env->task_pool) {
        if (task.agent_assigned == -1) {
            free_tasks.push_back(task_id);
        }
    }

    // Step 2: Build free_robots and pin open tasks
    // This logic matches the archive scheduler's approach:
    // - If agent has a task and it's in progress (idx_next_loc > 0), pin it
    // - If agent has no task or task doesn't exist, they can be reassigned
    // - If agent has a task that hasn't started (idx_next_loc == 0), they stay pinned (don't reassign started tasks)
    for (int r = 0; r < env->num_of_agents; ++r) {
        const int scheduled_task = env->curr_task_schedule[r];
        
        // If agent has a scheduled task in the pool and it's in progress, pin it
        if (scheduled_task != -1 && env->task_pool.count(scheduled_task)) {
            const auto &task = env->task_pool.at(scheduled_task);
            if (task.idx_next_loc > 0) {
                // Task is open - MUST keep it
                desires[r] = scheduled_task;
                task_to_robot[scheduled_task] = r;
            }
            // If task hasn't started (idx_next_loc == 0), don't add to free_robots
            // (keep task pinned but leave agent out of matching)
        } else if (scheduled_task == -1 || !env->task_pool.count(scheduled_task)) {
            // Agent has no task or task was removed from pool, can be reassigned
            free_robots.push_back(r);
        }
    }
}

void SchedulerSolver::triv_solve(TimePoint end_time)
{
    if (!env) {
        return;
    }

    for (int r : free_robots) {
        if (std::chrono::steady_clock::now() >= end_time) {
            break;
        }
        rebuild_dp(r);
    }

    std::unordered_set<int> used_task;
    std::priority_queue<std::tuple<int, int, size_t>, std::vector<std::tuple<int, int, size_t>>, std::greater<>> heap;
    for (int r : free_robots) {
        if (!dp[r].empty()) {
            heap.emplace(dp[r][0].first, r, 0);
        }
    }

    while (!heap.empty() && std::chrono::steady_clock::now() < end_time) {
        const auto [dist, r, index] = heap.top();
        heap.pop();

        if (index >= dp[r].size()) {
            continue;
        }

        const int task_id = dp[r][index].second;
        if (dist != dp[r][index].first) {
            continue;
        }

        const auto it = env->task_pool.find(task_id);
        const bool task_available = it != env->task_pool.end() && it->second.agent_assigned == -1;
        if (used_task.count(task_id) || !task_available) {
            if (index + 1 < dp[r].size()) {
                heap.emplace(dp[r][index + 1].first, r, index + 1);
            }
            continue;
        }

        desires[r] = task_id;
        task_to_robot[task_id] = r;
        used_task.insert(task_id);
    }
}

void SchedulerSolver::solve(TimePoint /*end_time*/)
{
}

std::vector<int> SchedulerSolver::get_schedule(TimePoint /*end_time*/) const
{
    std::vector<int> result(env ? env->num_of_agents : 0, -1);
    if (!env) {
        return result;
    }

    result = env->curr_task_schedule;
    if ((int)result.size() != env->num_of_agents) {
        result.assign(env->num_of_agents, -1);
    }

    for (int r = 0; r < env->num_of_agents; ++r) {
        if (desires[r] != -1) {
            result[r] = desires[r];
        }
    }

    for (const auto &[task_id, task] : env->task_pool) {
        if (task.agent_assigned != -1 && task.idx_next_loc > 0) {
            result[task.agent_assigned] = task_id;
        }
    }

    return result;
}

double SchedulerSolver::get_score() const
{
    return cur_score;
}