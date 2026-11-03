#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <limits>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace
{
constexpr int MIN_CANDIDATES_PER_AGENT = 24;
constexpr int MAX_CANDIDATES_PER_AGENT = 64;
constexpr int MATCHING_BATCH_SIZE = 64;
constexpr int TASK_COVERAGE_EXTRA_PER_BATCH = 256;
constexpr long long INF_COST = 4000000000000000LL;
constexpr long long NO_ASSIGN_COST = 1000000000000LL;
constexpr long long TASK_AGE_REWARD_INTERVAL = 10;
constexpr long long TASK_AGE_REWARD_CAP = 200;

bool timed_out(const TimePoint& deadline)
{
    return std::chrono::steady_clock::now() >= deadline;
}

bool map_name_contains(SharedEnvironment* env, const std::string& token)
{
    std::string name = env->map_name;
    std::transform(name.begin(), name.end(), name.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return name.find(token) != std::string::npos;
}

int choose_candidate_limit(SharedEnvironment* env, int num_free_agents, int num_free_tasks)
{
    int active_size = std::min(num_free_agents, num_free_tasks);
    int limit = MIN_CANDIDATES_PER_AGENT;

    if (active_size <= 128)
        limit = 64;
    else if (active_size <= 512)
        limit = 48;
    else if (active_size <= 1500)
        limit = 32;

    if (map_name_contains(env, "maze") ||
        map_name_contains(env, "iron") ||
        map_name_contains(env, "room") ||
        map_name_contains(env, "orz"))
    {
        limit += 16;
    }

    limit = std::max(MIN_CANDIDATES_PER_AGENT, limit);
    limit = std::min(MAX_CANDIDATES_PER_AGENT, limit);
    limit = std::min(limit, num_free_tasks);
    return std::max(1, limit);
}

bool use_task_coverage(SharedEnvironment* env)
{
    return map_name_contains(env, "maze") ||
        map_name_contains(env, "iron") ||
        map_name_contains(env, "room") ||
        map_name_contains(env, "orz");
}

long long estimate_task_cost(SharedEnvironment* env, int agent, const Task& task)
{
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        return INF_COST;

    long long cost = 0;
    int curr = env->curr_states[agent].location;

    for (int i = task.idx_next_loc; i < static_cast<int>(task.locations.size()); i++)
    {
        int next = task.locations[i];
        int dist = DefaultPlanner::get_h(env, curr, next);
        if (dist >= MAX_TIMESTEP)
            return INF_COST;

        cost += dist;
        if (cost >= NO_ASSIGN_COST)
            return NO_ASSIGN_COST;

        curr = next;
    }

    int now = std::max(env->system_timestep, env->curr_timestep);
    int age = std::max(0, now - task.t_revealed);
    long long reward_cap = std::min(TASK_AGE_REWARD_CAP, cost / 3);
    long long age_reward = std::min(reward_cap, static_cast<long long>(age) / TASK_AGE_REWARD_INTERVAL);

    return std::max(0LL, cost - age_reward);
}

std::vector<int> hungarian_min_assignment(const std::vector<std::vector<long long>>& cost)
{
    int n = static_cast<int>(cost.size());
    int m = n == 0 ? 0 : static_cast<int>(cost[0].size());
    std::vector<long long> u(n + 1, 0), v(m + 1, 0);
    std::vector<int> p(m + 1, 0), way(m + 1, 0);

    for (int i = 1; i <= n; i++)
    {
        p[0] = i;
        int j0 = 0;
        std::vector<long long> minv(m + 1, INF_COST);
        std::vector<char> used(m + 1, false);

        do
        {
            used[j0] = true;
            int i0 = p[j0];
            int j1 = 0;
            long long delta = INF_COST;

            for (int j = 1; j <= m; j++)
            {
                if (used[j])
                    continue;

                long long cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                if (cur < minv[j])
                {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta)
                {
                    delta = minv[j];
                    j1 = j;
                }
            }

            for (int j = 0; j <= m; j++)
            {
                if (used[j])
                {
                    u[p[j]] += delta;
                    v[j] -= delta;
                }
                else
                {
                    minv[j] -= delta;
                }
            }

            j0 = j1;
        } while (p[j0] != 0);

        do
        {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    std::vector<int> assignment(n, -1);
    for (int j = 1; j <= m; j++)
    {
        if (p[j] != 0)
            assignment[p[j] - 1] = j - 1;
    }
    return assignment;
}
}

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
    int limit = std::max(1, time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    TimePoint deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    proposed_schedule.assign(env->num_of_agents, -1);
    if (static_cast<int>(env->curr_task_schedule.size()) == env->num_of_agents)
    {
        proposed_schedule = env->curr_task_schedule;
    }

    std::vector<int> free_agents;
    free_agents.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (proposed_schedule[agent] == -1)
            free_agents.push_back(agent);
    }

    std::vector<int> free_tasks;
    free_tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool)
    {
        const Task& task = kv.second;
        if (task.agent_assigned == -1 &&
            task.idx_next_loc == 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()))
        {
            free_tasks.push_back(kv.first);
        }
    }
    std::sort(free_tasks.begin(), free_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    int candidate_limit = choose_candidate_limit(env,
        static_cast<int>(free_agents.size()),
        static_cast<int>(free_tasks.size()));

    std::unordered_set<int> assigned_tasks;
    size_t batch_begin = 0;

    while (batch_begin < free_agents.size() && !timed_out(deadline))
    {
        size_t batch_end = std::min(batch_begin + MATCHING_BATCH_SIZE, free_agents.size());
        int batch_size = static_cast<int>(batch_end - batch_begin);

        std::vector<std::vector<std::pair<long long, int>>> row_candidates(batch_size);
        std::vector<int> column_tasks;
        std::unordered_map<int, int> task_to_col;
        std::unordered_map<int, std::pair<long long, int>> best_task_candidate;

        for (int row = 0; row < batch_size && !timed_out(deadline); row++)
        {
            int agent = free_agents[batch_begin + row];
            std::vector<std::pair<long long, int>> candidates;
            candidates.reserve(std::min(candidate_limit, static_cast<int>(free_tasks.size())));

            int checked = 0;
            for (int task_id : free_tasks)
            {
                if (assigned_tasks.find(task_id) != assigned_tasks.end())
                    continue;

                const Task& task = env->task_pool.at(task_id);
                long long cost = estimate_task_cost(env, agent, task);
                if (cost < NO_ASSIGN_COST)
                {
                    candidates.push_back({cost, task_id});
                    auto best_it = best_task_candidate.find(task_id);
                    if (best_it == best_task_candidate.end() || cost < best_it->second.first)
                        best_task_candidate[task_id] = {cost, row};
                }

                checked++;
                if (checked % 16 == 0 && timed_out(deadline))
                    break;
            }

            std::sort(candidates.begin(), candidates.end(),
                [](const std::pair<long long, int>& lhs, const std::pair<long long, int>& rhs)
                {
                    if (lhs.first != rhs.first)
                        return lhs.first < rhs.first;
                    return lhs.second < rhs.second;
                });

            if (static_cast<int>(candidates.size()) > candidate_limit)
                candidates.resize(candidate_limit);

            row_candidates[row] = candidates;
        }

        if (use_task_coverage(env) && !best_task_candidate.empty())
        {
            std::vector<std::tuple<long long, int, int>> coverage;
            coverage.reserve(best_task_candidate.size());
            for (const auto& kv : best_task_candidate)
                coverage.push_back({kv.second.first, kv.first, kv.second.second});

            std::sort(coverage.begin(), coverage.end(),
                [](const std::tuple<long long, int, int>& lhs, const std::tuple<long long, int, int>& rhs)
                {
                    if (std::get<0>(lhs) != std::get<0>(rhs))
                        return std::get<0>(lhs) < std::get<0>(rhs);
                    return std::get<1>(lhs) < std::get<1>(rhs);
                });

            int added = 0;
            for (const auto& item : coverage)
            {
                if (added >= TASK_COVERAGE_EXTRA_PER_BATCH)
                    break;

                long long cost = std::get<0>(item);
                int task_id = std::get<1>(item);
                int row = std::get<2>(item);
                auto& candidates = row_candidates[row];
                auto exists = std::find_if(candidates.begin(), candidates.end(),
                    [task_id](const std::pair<long long, int>& cand)
                    {
                        return cand.second == task_id;
                    });
                if (exists != candidates.end())
                    continue;

                candidates.push_back({cost, task_id});
                added++;
            }
        }

        for (const auto& candidates : row_candidates)
        {
            for (const auto& cand : candidates)
            {
                int task_id = cand.second;
                if (task_to_col.find(task_id) == task_to_col.end())
                {
                    int col = static_cast<int>(column_tasks.size());
                    task_to_col[task_id] = col;
                    column_tasks.push_back(task_id);
                }
            }
        }

        if (column_tasks.empty())
            break;

        int real_cols = static_cast<int>(column_tasks.size());
        int cols = real_cols + batch_size; // one dummy no-assignment column per agent
        std::vector<std::vector<long long>> cost(batch_size, std::vector<long long>(cols, INF_COST));

        for (int row = 0; row < batch_size; row++)
        {
            for (const auto& cand : row_candidates[row])
            {
                auto it = task_to_col.find(cand.second);
                if (it != task_to_col.end())
                    cost[row][it->second] = cand.first;
            }

            for (int col = real_cols; col < cols; col++)
                cost[row][col] = NO_ASSIGN_COST;
        }

        std::vector<int> matched_cols = hungarian_min_assignment(cost);
        for (int row = 0; row < batch_size; row++)
        {
            int col = matched_cols[row];
            if (col >= 0 && col < real_cols && cost[row][col] < NO_ASSIGN_COST)
            {
                int agent = free_agents[batch_begin + row];
                int task_id = column_tasks[col];
                proposed_schedule[agent] = task_id;
                assigned_tasks.insert(task_id);
            }
        }

        batch_begin = batch_end;
    }
}
