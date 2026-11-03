#include "TaskScheduler.h"
#include "scheduler.h"
#include "const.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_set>
#include <vector>

namespace
{
constexpr int kUnreachable = 1000000000;
constexpr int kExactDistanceMapLimit = 2048;
constexpr int kRegretAgentLimit = 96;
constexpr int kRegretTaskLimit = 256;
constexpr int kSpatialBucketSize = 8;
constexpr int kLargeTeamCandidateLimit = 64;

struct SchedulerMapCache
{
    int rows = 0;
    int cols = 0;
    std::vector<int> map;
    std::vector<int> degree;
    std::vector<std::vector<int>> distance;
    bool has_all_pairs_distance = false;
};

SchedulerMapCache scheduler_cache;

bool task_finished(const Task& task)
{
    return task.idx_next_loc >= static_cast<int>(task.locations.size());
}

int manhattan(const SharedEnvironment* env, int lhs, int rhs)
{
    int lhs_r = lhs / env->cols;
    int lhs_c = lhs % env->cols;
    int rhs_r = rhs / env->cols;
    int rhs_c = rhs % env->cols;
    return std::abs(lhs_r - rhs_r) + std::abs(lhs_c - rhs_c);
}

std::vector<int> build_neighbor_degrees(const SharedEnvironment* env)
{
    std::vector<int> degree(env->map.size(), 0);
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (env->map[loc] != 0)
        {
            continue;
        }

        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            const int next_row = next / env->cols;
            const int next_col = next % env->cols;
            if (next >= 0 && next < static_cast<int>(env->map.size()) &&
                std::abs(row - next_row) + std::abs(col - next_col) == 1 &&
                env->map[next] == 0)
            {
                degree[loc]++;
            }
        }
    }
    return degree;
}

bool cache_matches(const SharedEnvironment* env)
{
    return scheduler_cache.rows == env->rows &&
           scheduler_cache.cols == env->cols &&
           scheduler_cache.map == env->map;
}

void build_scheduler_cache(const SharedEnvironment* env)
{
    if (cache_matches(env))
    {
        return;
    }

    scheduler_cache.rows = env->rows;
    scheduler_cache.cols = env->cols;
    scheduler_cache.map = env->map;
    scheduler_cache.degree = build_neighbor_degrees(env);
    scheduler_cache.distance.clear();
    scheduler_cache.has_all_pairs_distance = false;

    const int map_size = static_cast<int>(env->map.size());
    // Exact all-pairs distances are valuable on the small maze, but become
    // expensive in both preprocessing time and memory on larger domains.
    if (map_size > kExactDistanceMapLimit)
    {
        return;
    }

    scheduler_cache.distance.assign(map_size, std::vector<int>());
    std::queue<int> open;
    for (int source = 0; source < map_size; ++source)
    {
        if (env->map[source] != 0)
        {
            continue;
        }

        std::vector<int>& dist = scheduler_cache.distance[source];
        dist.assign(map_size, kUnreachable);
        dist[source] = 0;
        open.push(source);

        while (!open.empty())
        {
            int loc = open.front();
            open.pop();
            const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
            const int row = loc / env->cols;
            const int col = loc % env->cols;
            for (int next : candidates)
            {
                if (next < 0 || next >= map_size || env->map[next] != 0)
                {
                    continue;
                }
                const int next_row = next / env->cols;
                const int next_col = next % env->cols;
                if (std::abs(row - next_row) + std::abs(col - next_col) != 1 ||
                    dist[next] != kUnreachable)
                {
                    continue;
                }
                dist[next] = dist[loc] + 1;
                open.push(next);
            }
        }
    }

    scheduler_cache.has_all_pairs_distance = true;
}

int shortest_path_distance(const SharedEnvironment* env, int lhs, int rhs)
{
    if (scheduler_cache.has_all_pairs_distance &&
        lhs >= 0 && lhs < static_cast<int>(scheduler_cache.distance.size()) &&
        rhs >= 0 && rhs < static_cast<int>(scheduler_cache.distance.size()) &&
        !scheduler_cache.distance[lhs].empty() &&
        scheduler_cache.distance[lhs][rhs] < kUnreachable)
    {
        return scheduler_cache.distance[lhs][rhs];
    }
    return manhattan(env, lhs, rhs);
}

int turn_cost(const SharedEnvironment* env, const State& state, int target)
{
    if (state.location == target)
    {
        return 0;
    }

    const int diff = target - state.location;
    int desired = state.orientation;
    if (diff == 1)
    {
        desired = 0;
    }
    else if (diff == env->cols)
    {
        desired = 1;
    }
    else if (diff == -1)
    {
        desired = 2;
    }
    else if (diff == -env->cols)
    {
        desired = 3;
    }
    else
    {
        return 0;
    }

    const int delta = std::abs(desired - state.orientation);
    return std::min(delta, 4 - delta);
}

int task_remaining_cost(const SharedEnvironment* env, const Task& task)
{
    int total = 0;
    for (int idx = task.idx_next_loc + 1; idx < static_cast<int>(task.locations.size()); ++idx)
    {
        total += shortest_path_distance(env, task.locations[idx - 1], task.locations[idx]);
    }
    return total;
}

int corridor_penalty(const std::vector<int>& degree, const Task& task)
{
    int penalty = 0;
    for (int idx = task.idx_next_loc; idx < static_cast<int>(task.locations.size()); ++idx)
    {
        int loc = task.locations[idx];
        if (loc >= 0 && loc < static_cast<int>(degree.size()))
        {
            if (degree[loc] <= 1)
            {
                penalty += 4;
            }
            else if (degree[loc] == 2)
            {
                penalty += 1;
            }
        }
    }
    return penalty;
}

int endpoint_load_penalty(const Task& task,
                          const std::vector<int>& pickup_pressure,
                          const std::vector<int>& dropoff_pressure)
{
    const int pickup = task.locations[task.idx_next_loc];
    const int dropoff = task.locations.back();
    if (pickup < 0 || pickup >= static_cast<int>(pickup_pressure.size()) ||
        dropoff < 0 || dropoff >= static_cast<int>(dropoff_pressure.size()))
    {
        return 0;
    }
    return pickup_pressure[pickup] + dropoff_pressure[dropoff];
}

void add_endpoint_pressure(const SharedEnvironment* env, int endpoint,
                           int base_pressure, std::vector<int>& pressure)
{
    if (endpoint < 0 || endpoint >= static_cast<int>(pressure.size()))
    {
        return;
    }

    const int endpoint_row = endpoint / env->cols;
    const int endpoint_col = endpoint % env->cols;
    for (int row_delta = -4; row_delta <= 4; ++row_delta)
    {
        for (int col_delta = -4; col_delta <= 4; ++col_delta)
        {
            const int distance = std::abs(row_delta) + std::abs(col_delta);
            if (distance > 4 || distance >= base_pressure)
            {
                continue;
            }

            const int row = endpoint_row + row_delta;
            const int col = endpoint_col + col_delta;
            if (row < 0 || row >= env->rows || col < 0 || col >= env->cols)
            {
                continue;
            }
            pressure[row * env->cols + col] += base_pressure - distance;
        }
    }
}

void add_task_endpoint_pressure(const SharedEnvironment* env, const Task& task,
                                std::vector<int>& pickup_pressure,
                                std::vector<int>& dropoff_pressure)
{
    const int pickup = task.locations[task.idx_next_loc];
    const int dropoff = task.locations.back();
    add_endpoint_pressure(env, pickup, 6, pickup_pressure);
    add_endpoint_pressure(env, pickup, 4, dropoff_pressure);
    add_endpoint_pressure(env, dropoff, 6, pickup_pressure);
    add_endpoint_pressure(env, dropoff, 4, dropoff_pressure);
}

int assignment_score(const SharedEnvironment* env, int agent, int task_id,
                     const std::vector<int>& degree,
                     const std::vector<int>& pickup_pressure,
                     const std::vector<int>& dropoff_pressure)
{
    const Task& task = env->task_pool.at(task_id);
    const int pickup = task.locations[task.idx_next_loc];
    const int distance_to_pickup = shortest_path_distance(env, env->curr_states[agent].location, pickup);
    const int route_cost = task_remaining_cost(env, task);

    int score = distance_to_pickup * 12 + route_cost * 4;
    score += turn_cost(env, env->curr_states[agent], pickup) * 2;
    score += corridor_penalty(degree, task) * 3;
    score += endpoint_load_penalty(task, pickup_pressure, dropoff_pressure) * 3;

    // Prefer older revealed tasks a little, enough to avoid starvation but not
    // enough to beat a clearly better nearby task.
    score -= std::min(40, std::max(0, env->curr_timestep - task.t_revealed) / 25);
    return score;
}
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(std::max(0, limit), env);
    build_scheduler_cache(env);
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    proposed_schedule = env->curr_task_schedule;
    if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents)
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }

    std::unordered_set<int> assigned_tasks;
    assigned_tasks.reserve(env->num_of_agents * 2);

    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        int task_id = proposed_schedule[agent];
        if (task_id == -1)
        {
            continue;
        }

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_finished(task_it->second) ||
            assigned_tasks.find(task_id) != assigned_tasks.end())
        {
            proposed_schedule[agent] = -1;
            continue;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc > 0 && task.agent_assigned != agent)
        {
            proposed_schedule[agent] = -1;
            continue;
        }

        assigned_tasks.insert(task_id);
    }

    std::vector<int> available_tasks;
    available_tasks.reserve(env->task_pool.size());
    for (const auto& entry : env->task_pool)
    {
        int task_id = entry.first;
        const Task& task = entry.second;
        if (!task_finished(task) && task.idx_next_loc == 0 &&
            assigned_tasks.find(task_id) == assigned_tasks.end())
        {
            available_tasks.push_back(task_id);
        }
    }

    if (available_tasks.empty())
    {
        return;
    }

    std::vector<int> free_agents;
    free_agents.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        if (proposed_schedule[agent] != -1)
        {
            continue;
        }
        free_agents.push_back(agent);
    }

    if (free_agents.empty())
    {
        return;
    }

    build_scheduler_cache(env);
    const std::vector<int>& degree = scheduler_cache.degree;
    std::vector<int> pickup_pressure(env->map.size(), 0);
    std::vector<int> dropoff_pressure(env->map.size(), 0);

    const bool use_regret_matching =
        static_cast<int>(free_agents.size()) <= kRegretAgentLimit &&
        static_cast<int>(available_tasks.size()) <= kRegretTaskLimit;

    if (!use_regret_matching)
    {
        const int bucket_rows =
            (env->rows + kSpatialBucketSize - 1) / kSpatialBucketSize;
        const int bucket_cols =
            (env->cols + kSpatialBucketSize - 1) / kSpatialBucketSize;
        std::vector<std::vector<int>> task_buckets(bucket_rows * bucket_cols);
        std::vector<bool> task_used(available_tasks.size(), false);

        for (int task_index = 0;
             task_index < static_cast<int>(available_tasks.size()); ++task_index)
        {
            const Task& task = env->task_pool.at(available_tasks[task_index]);
            const int pickup = task.locations[task.idx_next_loc];
            const int row = pickup / env->cols;
            const int col = pickup % env->cols;
            const int bucket = (row / kSpatialBucketSize) * bucket_cols +
                               col / kSpatialBucketSize;
            task_buckets[bucket].push_back(task_index);
        }

        int fallback_task_index = 0;
        for (int agent : free_agents)
        {
            if (fallback_task_index >= static_cast<int>(available_tasks.size()))
            {
                break;
            }

            int chosen_task_index = -1;
            int chosen_score = std::numeric_limits<int>::max();
            int candidates_considered = 0;
            const int agent_location = env->curr_states[agent].location;
            const int agent_bucket_row =
                (agent_location / env->cols) / kSpatialBucketSize;
            const int agent_bucket_col =
                (agent_location % env->cols) / kSpatialBucketSize;
            const int max_radius = std::max(bucket_rows, bucket_cols);

            for (int radius = 0; radius < max_radius; ++radius)
            {
                const int min_row = std::max(0, agent_bucket_row - radius);
                const int max_row = std::min(bucket_rows - 1,
                                             agent_bucket_row + radius);
                const int min_col = std::max(0, agent_bucket_col - radius);
                const int max_col = std::min(bucket_cols - 1,
                                             agent_bucket_col + radius);

                for (int bucket_row = min_row; bucket_row <= max_row; ++bucket_row)
                {
                    for (int bucket_col = min_col; bucket_col <= max_col; ++bucket_col)
                    {
                        if (radius > 0 &&
                            bucket_row != min_row && bucket_row != max_row &&
                            bucket_col != min_col && bucket_col != max_col)
                        {
                            continue;
                        }

                        const int bucket = bucket_row * bucket_cols + bucket_col;
                        for (int task_index : task_buckets[bucket])
                        {
                            if (task_used[task_index])
                            {
                                continue;
                            }
                            const int score = assignment_score(
                                env, agent, available_tasks[task_index], degree,
                                pickup_pressure, dropoff_pressure);
                            candidates_considered++;
                            if (score < chosen_score)
                            {
                                chosen_score = score;
                                chosen_task_index = task_index;
                            }
                        }
                    }
                }

                if (candidates_considered >= kLargeTeamCandidateLimit)
                {
                    break;
                }
            }

            if (chosen_task_index == -1)
            {
                while (fallback_task_index < static_cast<int>(task_used.size()) &&
                       task_used[fallback_task_index])
                {
                    fallback_task_index++;
                }
                if (fallback_task_index >= static_cast<int>(task_used.size()))
                {
                    break;
                }
                chosen_task_index = fallback_task_index;
            }

            const int task_id = available_tasks[chosen_task_index];
            proposed_schedule[agent] = task_id;
            const Task& task = env->task_pool.at(task_id);
            add_task_endpoint_pressure(env, task, pickup_pressure, dropoff_pressure);
            task_used[chosen_task_index] = true;
            while (fallback_task_index < static_cast<int>(task_used.size()) &&
                   task_used[fallback_task_index])
            {
                fallback_task_index++;
            }
        }
        return;
    }

    while (!free_agents.empty() && !available_tasks.empty())
    {
        int chosen_agent_index = -1;
        int chosen_task_index = -1;
        int chosen_score = std::numeric_limits<int>::max();
        int best_regret = std::numeric_limits<int>::min();

        for (int a_idx = 0; a_idx < static_cast<int>(free_agents.size()); ++a_idx)
        {
            const int agent = free_agents[a_idx];
            int best_index = -1;
            int best_score = std::numeric_limits<int>::max();
            int second_score = std::numeric_limits<int>::max();

            for (int t_idx = 0; t_idx < static_cast<int>(available_tasks.size()); ++t_idx)
            {
                const int score = assignment_score(env, agent, available_tasks[t_idx],
                                                   degree, pickup_pressure,
                                                   dropoff_pressure);
                if (score < best_score)
                {
                    second_score = best_score;
                    best_score = score;
                    best_index = t_idx;
                }
                else if (score < second_score)
                {
                    second_score = score;
                }
            }

            if (best_index == -1)
            {
                continue;
            }

            const int regret = second_score == std::numeric_limits<int>::max()
                                   ? std::numeric_limits<int>::max() / 4
                                   : second_score - best_score;
            if (regret > best_regret ||
                (regret == best_regret && best_score < chosen_score))
            {
                best_regret = regret;
                chosen_score = best_score;
                chosen_agent_index = a_idx;
                chosen_task_index = best_index;
            }
        }

        if (chosen_agent_index == -1 || chosen_task_index == -1)
        {
            break;
        }

        const int agent = free_agents[chosen_agent_index];
        const int task_id = available_tasks[chosen_task_index];
        proposed_schedule[agent] = task_id;

        const Task& task = env->task_pool.at(task_id);
        add_task_endpoint_pressure(env, task, pickup_pressure, dropoff_pressure);

        free_agents.erase(free_agents.begin() + chosen_agent_index);
        available_tasks.erase(available_tasks.begin() + chosen_task_index);
    }
}
