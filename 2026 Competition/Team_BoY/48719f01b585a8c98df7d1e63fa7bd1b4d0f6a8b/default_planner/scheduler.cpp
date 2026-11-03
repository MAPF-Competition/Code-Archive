#include "scheduler.h"

#include "utils.h"

#include <algorithm>
#include <chrono>
#include <deque>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

namespace {

struct PairCandidate
{
    int cost;
    int agent_id;
    int task_id;
};

struct TopCandidate
{
    int approx_cost;
    int task_id;
};

struct AgentChoice
{
    int regret;
    int best_cost;
    int agent_id;
};

struct LargeCostConfig
{
    int distance_weight;
    int internal_weight;
    int load_weight;
    int bottleneck_weight;
    int wait_weight;
    int turn_weight;
};

struct SchedulerStats
{
    long long calls = 0;
    long long assignments = 0;
    long long candidate_pairs = 0;
    long long large_initial_calls = 0;
    long long large_calls = 0;
    long long large_refill_calls = 0;
    long long baseline_calls = 0;
    long long large_initial_assignments = 0;
    long long large_assignments = 0;
    long long large_refill_assignments = 0;
    long long baseline_assignments = 0;
    long long bfs_cache_hits = 0;
    long long bfs_cache_misses = 0;
    long long bfs_runs = 0;
    long long bfs_fallbacks = 0;
};

struct SchedulerStatsSnapshot
{
    long long assignments;
    long long candidate_pairs;
    long long large_initial_calls;
    long long large_calls;
    long long large_refill_calls;
    long long baseline_calls;
    long long large_initial_assignments;
    long long large_assignments;
    long long large_refill_assignments;
    long long baseline_assignments;
    long long bfs_cache_hits;
    long long bfs_cache_misses;
    long long bfs_runs;
    long long bfs_fallbacks;
};

struct MaxTopCandidate
{
    bool operator()(const TopCandidate& a, const TopCandidate& b) const
    {
        if (a.approx_cost == b.approx_cost)
            return a.task_id < b.task_id;
        return a.approx_cost < b.approx_cost;
    }
};

std::vector<std::vector<int>> graph_neighbors;
std::unordered_map<int, std::vector<int>> dist_cache;
std::deque<int> dist_lru;
std::unordered_map<long long, int> task_internal_cache;
std::unordered_map<long long, int> task_internal_manhattan_cache;
std::vector<int> prev_schedule;
std::unordered_map<int, int> released_task_for_agent;
std::unordered_map<int, int> released_cost_for_agent;
std::pair<int, int> map_signature{-1, -1};
int reassign_tick = 0;
int bfs_budget_this_plan = 0;
SchedulerStats stats;
bool stats_header_written = false;

long long task_key(int task_id, int idx)
{
    return (static_cast<long long>(task_id) << 32) ^ static_cast<unsigned int>(idx);
}

void reset_scheduler_state()
{
    free_agents.clear();
    free_tasks.clear();
    graph_neighbors.clear();
    dist_cache.clear();
    dist_lru.clear();
    task_internal_cache.clear();
    task_internal_manhattan_cache.clear();
    prev_schedule.clear();
    released_task_for_agent.clear();
    released_cost_for_agent.clear();
    reassign_tick = 0;
    stats = SchedulerStats{};
    stats_header_written = false;
}

SchedulerStatsSnapshot snapshot_stats()
{
    return {
        stats.assignments,
        stats.candidate_pairs,
        stats.large_initial_calls,
        stats.large_calls,
        stats.large_refill_calls,
        stats.baseline_calls,
        stats.large_initial_assignments,
        stats.large_assignments,
        stats.large_refill_assignments,
        stats.baseline_assignments,
        stats.bfs_cache_hits,
        stats.bfs_cache_misses,
        stats.bfs_runs,
        stats.bfs_fallbacks,
    };
}

void append_scheduler_stats(const SchedulerStatsSnapshot& before,
                            int tick,
                            const std::string& mode,
                            int free_agents_start,
                            int free_tasks_start,
                            int free_agents_end,
                            int free_tasks_end,
                            long long scheduler_ms)
{
    const char* path = std::getenv("LORR_SCHEDULER_STATS_FILE");
    if (path == nullptr || path[0] == '\0')
        return;

    std::ofstream out(path, std::ios::app);
    if (!out)
        return;

    if (!stats_header_written)
    {
        out << "tick,mode,free_agents_start,free_tasks_start,free_agents_end,free_tasks_end,"
            << "assignments,candidate_pairs,scheduler_ms,bfs_cache_hits,bfs_cache_misses,"
            << "bfs_runs,bfs_fallbacks,large_initial_calls,large_calls,large_refill_calls,baseline_calls,"
            << "large_initial_assignments,large_assignments,large_refill_assignments,baseline_assignments\n";
        stats_header_written = true;
    }

    out << tick << ','
        << mode << ','
        << free_agents_start << ','
        << free_tasks_start << ','
        << free_agents_end << ','
        << free_tasks_end << ','
        << (stats.assignments - before.assignments) << ','
        << (stats.candidate_pairs - before.candidate_pairs) << ','
        << scheduler_ms << ','
        << (stats.bfs_cache_hits - before.bfs_cache_hits) << ','
        << (stats.bfs_cache_misses - before.bfs_cache_misses) << ','
        << (stats.bfs_runs - before.bfs_runs) << ','
        << (stats.bfs_fallbacks - before.bfs_fallbacks) << ','
        << (stats.large_initial_calls - before.large_initial_calls) << ','
        << (stats.large_calls - before.large_calls) << ','
        << (stats.large_refill_calls - before.large_refill_calls) << ','
        << (stats.baseline_calls - before.baseline_calls) << ','
        << (stats.large_initial_assignments - before.large_initial_assignments) << ','
        << (stats.large_assignments - before.large_assignments) << ','
        << (stats.large_refill_assignments - before.large_refill_assignments) << ','
        << (stats.baseline_assignments - before.baseline_assignments) << '\n';
}

int scheduler_env_int(const char* name, int default_value, int min_value, int max_value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return default_value;
    char* end = nullptr;
    long value = std::strtol(raw, &end, 10);
    if (end == raw)
        return default_value;
    value = std::max<long>(min_value, std::min<long>(max_value, value));
    return static_cast<int>(value);
}

void ensure_graph(SharedEnvironment* env)
{
    std::pair<int, int> sig{env->rows, env->cols};
    if (sig == map_signature && graph_neighbors.size() == env->map.size())
        return;

    map_signature = sig;
    reset_scheduler_state();
    graph_neighbors.assign(env->map.size(), {});

    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (env->map[loc] != 0)
            continue;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        if (row > 0 && env->map[loc - env->cols] == 0)
            graph_neighbors[loc].push_back(loc - env->cols);
        if (row + 1 < env->rows && env->map[loc + env->cols] == 0)
            graph_neighbors[loc].push_back(loc + env->cols);
        if (col > 0 && env->map[loc - 1] == 0)
            graph_neighbors[loc].push_back(loc - 1);
        if (col + 1 < env->cols && env->map[loc + 1] == 0)
            graph_neighbors[loc].push_back(loc + 1);
    }
}

int max_cached_targets(const SharedEnvironment* env)
{
    int map_size = static_cast<int>(env->map.size());
    if (map_size > 200000)
        return 32;
    if (map_size > 90000)
        return 64;
    return 192;
}

const std::vector<int>* cached_distances(int target)
{
    auto it = dist_cache.find(target);
    if (it == dist_cache.end())
        return nullptr;
    return &it->second;
}

void remember_distances(SharedEnvironment* env, int target, std::vector<int>&& dist)
{
    if (dist_cache.find(target) != dist_cache.end())
        return;

    dist_lru.push_back(target);
    dist_cache.emplace(target, std::move(dist));

    int keep = max_cached_targets(env);
    while (static_cast<int>(dist_lru.size()) > keep)
    {
        int old = dist_lru.front();
        dist_lru.pop_front();
        dist_cache.erase(old);
    }
}

int manhattan_task_internal(SharedEnvironment* env, int task_id)
{
    auto& task = env->task_pool[task_id];
    int idx = task.idx_next_loc;
    long long key = task_key(task_id, idx);
    auto it = task_internal_manhattan_cache.find(key);
    if (it != task_internal_manhattan_cache.end())
        return it->second;

    int cost = 0;
    for (int i = idx; i + 1 < static_cast<int>(task.locations.size()); ++i)
        cost += manhattanDistance(task.locations[i], task.locations[i + 1], env);
    task_internal_manhattan_cache[key] = cost;
    return cost;
}

int graph_distance(SharedEnvironment* env, int source, int target, TimePoint endtime)
{
    if (source == target)
        return 0;
    if (source < 0 || target < 0 || source >= static_cast<int>(env->map.size()) ||
        target >= static_cast<int>(env->map.size()))
        return MAX_TIMESTEP;

    if (const auto* cached = cached_distances(target))
    {
        ++stats.bfs_cache_hits;
        return (*cached)[source];
    }

    ++stats.bfs_cache_misses;

    if (bfs_budget_this_plan <= 0 || std::chrono::steady_clock::now() >= endtime)
    {
        ++stats.bfs_fallbacks;
        return manhattanDistance(source, target, env);
    }

    --bfs_budget_this_plan;
    ++stats.bfs_runs;
    std::vector<int> dist(env->map.size(), MAX_TIMESTEP);
    std::deque<int> q;
    dist[target] = 0;
    q.push_back(target);

    while (!q.empty())
    {
        if ((q.size() & 255) == 0 && std::chrono::steady_clock::now() >= endtime)
        {
            ++stats.bfs_fallbacks;
            return manhattanDistance(source, target, env);
        }
        int loc = q.front();
        q.pop_front();
        int next_cost = dist[loc] + 1;
        for (int nxt : graph_neighbors[loc])
        {
            if (dist[nxt] <= next_cost)
                continue;
            dist[nxt] = next_cost;
            q.push_back(nxt);
        }
    }

    int answer = dist[source];
    remember_distances(env, target, std::move(dist));
    return answer;
}

int graph_task_internal(SharedEnvironment* env, int task_id, TimePoint endtime)
{
    auto& task = env->task_pool[task_id];
    int idx = task.idx_next_loc;
    long long key = task_key(task_id, idx);
    auto it = task_internal_cache.find(key);
    if (it != task_internal_cache.end())
        return it->second;

    int cost = 0;
    for (int i = idx; i + 1 < static_cast<int>(task.locations.size()); ++i)
    {
        int d = graph_distance(env, task.locations[i], task.locations[i + 1], endtime);
        if (d >= MAX_TIMESTEP)
            d = manhattanDistance(task.locations[i], task.locations[i + 1], env);
        cost += d;
    }
    task_internal_cache[key] = cost;
    return cost;
}

int task_first_loc(SharedEnvironment* env, int task_id)
{
    auto& task = env->task_pool[task_id];
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        return -1;
    return task.locations[task.idx_next_loc];
}

int approx_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return MAX_TIMESTEP;
    int to_first = manhattanDistance(env->curr_states[agent_id].location, first, env);
    int internal = manhattan_task_internal(env, task_id);
    int wait = std::max(0, env->curr_timestep - env->task_pool[task_id].t_revealed);
    return to_first + internal - wait / 40;
}

int bottleneck_penalty(int loc)
{
    if (loc < 0 || loc >= static_cast<int>(graph_neighbors.size()))
        return 0;
    int degree = static_cast<int>(graph_neighbors[loc].size());
    if (degree <= 1)
        return 200;
    if (degree == 2)
        return 75;
    return 0;
}

int turn_penalty_to_target(SharedEnvironment* env, int agent_id, int target)
{
    int loc = env->curr_states[agent_id].location;
    int dr = target / env->cols - loc / env->cols;
    int dc = target % env->cols - loc % env->cols;
    if (dr == 0 && dc == 0)
        return 0;

    int desired;
    if (std::abs(dc) >= std::abs(dr))
        desired = dc >= 0 ? 0 : 2;
    else
        desired = dr >= 0 ? 1 : 3;

    int ori = env->curr_states[agent_id].orientation;
    if (ori < 0)
        return 0;
    int diff = std::abs(desired - ori);
    return std::min(diff, 4 - diff);
}

LargeCostConfig large_cost_config()
{
    return {
        scheduler_env_int("LORR_LARGE_DIST_W", 100, 0, 1000),
        scheduler_env_int("LORR_LARGE_INTERNAL_W", 20, 0, 1000),
        scheduler_env_int("LORR_LARGE_LOAD_W", 2, 0, 1000),
        scheduler_env_int("LORR_LARGE_BOTTLENECK_W", 0, 0, 1000),
        scheduler_env_int("LORR_LARGE_WAIT_W", 0, 0, 1000),
        scheduler_env_int("LORR_LARGE_TURN_W", 0, 0, 1000),
    };
}

int large_approx_cost(SharedEnvironment* env,
                      int agent_id,
                      int task_id,
                      const std::unordered_map<long long, int>& region_load,
                      int block,
                      const LargeCostConfig& cfg)
{
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return MAX_TIMESTEP;

    int loc = env->curr_states[agent_id].location;
    int row = first / env->cols;
    int col = first - row * env->cols;
    long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
    int load = 0;
    auto it = region_load.find(bucket);
    if (it != region_load.end())
        load = it->second;

    int wait = std::max(0, env->curr_timestep - env->task_pool[task_id].t_revealed);
    return cfg.distance_weight * manhattanDistance(loc, first, env)
        + cfg.internal_weight * manhattan_task_internal(env, task_id)
        + cfg.load_weight * load
        + cfg.bottleneck_weight * bottleneck_penalty(first)
        + cfg.turn_weight * turn_penalty_to_target(env, agent_id, first)
        - cfg.wait_weight * wait
        + (task_id & 31);
}

int exact_cost(SharedEnvironment* env, int agent_id, int task_id, TimePoint endtime)
{
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return MAX_TIMESTEP;
    int to_first = graph_distance(env, env->curr_states[agent_id].location, first, endtime);
    if (to_first >= MAX_TIMESTEP)
        to_first = manhattanDistance(env->curr_states[agent_id].location, first, env);
    int internal = graph_task_internal(env, task_id, endtime);
    int wait = std::max(0, env->curr_timestep - env->task_pool[task_id].t_revealed);
    return to_first + internal - wait / 40;
}

void discard_stale_sets(SharedEnvironment* env, const std::vector<int>& proposed_schedule)
{
    std::unordered_set<int> assigned_tasks;
    for (int task_id : proposed_schedule)
    {
        if (task_id != -1)
            assigned_tasks.insert(task_id);
    }

    for (auto it = free_agents.begin(); it != free_agents.end();)
    {
        int agent_id = *it;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
            it = free_agents.erase(it);
        else
            ++it;
    }

    for (auto it = free_tasks.begin(); it != free_tasks.end();)
    {
        int task_id = *it;
        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_it->second.is_finished() ||
            assigned_tasks.find(task_id) != assigned_tasks.end() || task_it->second.agent_assigned != -1)
            it = free_tasks.erase(it);
        else
            ++it;
    }
}

void release_unopened_tasks(SharedEnvironment* env, std::vector<int>& proposed_schedule, TimePoint endtime)
{
    released_task_for_agent.clear();
    released_cost_for_agent.clear();

    // The simulator applies schedules after a communication delay. A task that
    // is unopened when this function runs may become opened before the proposal
    // is validated, so reassigning busy agents can produce schedule errors.
    // Keep this hook disabled for the current interface and only assign tasks
    // whose agents are already free.
    return;

    int reassign_period = env->num_of_agents >= 1000 ? 10 : 5;
    int threshold = env->num_of_agents >= 1000 ? 12 : 8;
    ++reassign_tick;
    if (reassign_tick % reassign_period != 0)
        return;

    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id)
    {
        if ((agent_id & 31) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        int task_id = proposed_schedule[agent_id];
        if (task_id == -1)
            continue;
        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
            continue;
        Task& task = task_it->second;
        if (task.idx_next_loc != 0 || task.is_finished())
            continue;

        int first = task_first_loc(env, task_id);
        if (first == env->curr_states[agent_id].location)
            continue;

        released_task_for_agent[agent_id] = task_id;
        released_cost_for_agent[agent_id] = exact_cost(env, agent_id, task_id, endtime);
        proposed_schedule[agent_id] = -1;
        free_agents.insert(agent_id);
        free_tasks.insert(task_id);
        (void)threshold;
    }
}

std::vector<TopCandidate> top_tasks_for_agent(SharedEnvironment* env, int agent_id, int keep, TimePoint endtime)
{
    std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
    int checked = 0;
    for (int task_id : free_tasks)
    {
        if ((checked++ & 255) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        ++stats.candidate_pairs;
        int cost = approx_cost(env, agent_id, task_id);
        if (cost >= MAX_TIMESTEP)
            continue;
        if (static_cast<int>(heap.size()) < keep)
            heap.push({cost, task_id});
        else if (cost < heap.top().approx_cost ||
                 (cost == heap.top().approx_cost && task_id < heap.top().task_id))
        {
            heap.pop();
            heap.push({cost, task_id});
        }
    }

    std::vector<TopCandidate> top;
    while (!heap.empty())
    {
        top.push_back(heap.top());
        heap.pop();
    }
    std::sort(top.begin(), top.end(), [](const TopCandidate& a, const TopCandidate& b) {
        if (a.approx_cost == b.approx_cost)
            return a.task_id < b.task_id;
        return a.approx_cost < b.approx_cost;
    });
    return top;
}

void fast_fill_remaining(std::vector<int>& proposed_schedule)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
    std::sort(agents.begin(), agents.end());
    std::sort(tasks.begin(), tasks.end());

    size_t task_idx = 0;
    for (int agent_id : agents)
    {
        if (task_idx >= tasks.size())
            break;
        if (agent_id < 0 || agent_id >= static_cast<int>(proposed_schedule.size()) ||
            proposed_schedule[agent_id] != -1)
            continue;
        int task_id = tasks[task_idx++];
        proposed_schedule[agent_id] = task_id;
        ++stats.assignments;
        free_agents.erase(agent_id);
        free_tasks.erase(task_id);
    }
}

void baseline_greedy_plan(SharedEnvironment* env, std::vector<int>& proposed_schedule, TimePoint endtime)
{
    ++stats.baseline_calls;
    auto it = free_agents.begin();
    while (it != free_agents.end())
    {
        if (std::chrono::steady_clock::now() >= endtime)
            break;
        int agent_id = *it;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
        {
            it = free_agents.erase(it);
            continue;
        }

        int best_task = -1;
        int best_cost = MAX_TIMESTEP;
        int checked = 0;
        for (int task_id : free_tasks)
        {
            if ((checked++ % 10) == 0 && std::chrono::steady_clock::now() >= endtime)
                break;
            ++stats.candidate_pairs;
            int cost = approx_cost(env, agent_id, task_id);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_task = task_id;
            }
        }

        if (best_task != -1)
        {
            proposed_schedule[agent_id] = best_task;
            ++stats.assignments;
            ++stats.baseline_assignments;
            it = free_agents.erase(it);
            free_tasks.erase(best_task);
        }
        else
        {
            ++it;
        }
    }
}

void large_bucket_regret_plan(SharedEnvironment* env, std::vector<int>& proposed_schedule, TimePoint endtime)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    ++stats.large_calls;
    const int block = scheduler_env_int("LORR_LARGE_BLOCK", 32, 8, 128);
    const int keep = scheduler_env_int("LORR_LARGE_KEEP", 10, 1, 64);
    const int max_radius = scheduler_env_int("LORR_LARGE_RADIUS", 2, 0, 8);
    const int min_seen_mult = scheduler_env_int("LORR_LARGE_MIN_SEEN_MULT", 3, 1, 16);
    LargeCostConfig cost_cfg = large_cost_config();

    std::unordered_map<long long, std::vector<int>> task_buckets;
    task_buckets.reserve(free_tasks.size() * 2 + 1);
    for (int task_id : free_tasks)
    {
        int first = task_first_loc(env, task_id);
        if (first < 0)
            continue;
        int row = first / env->cols;
        int col = first - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        task_buckets[bucket].push_back(task_id);
    }

    std::unordered_map<long long, int> region_load;
    region_load.reserve(env->num_of_agents * 2 + 1);
    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()); ++agent_id)
    {
        int task_id = proposed_schedule[agent_id];
        int loc = -1;
        if (task_id != -1 && env->task_pool.find(task_id) != env->task_pool.end())
            loc = task_first_loc(env, task_id);
        else if (agent_id < static_cast<int>(env->curr_states.size()))
            loc = env->curr_states[agent_id].location;
        if (loc < 0)
            continue;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        region_load[bucket] += task_id == -1 ? 1 : 4;
    }

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());
    std::unordered_map<int, std::vector<TopCandidate>> choices;
    choices.reserve(agents.size() * 2 + 1);
    std::vector<AgentChoice> order;
    order.reserve(agents.size());

    for (int agent_id : agents)
    {
        if ((agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
            continue;

        int loc = env->curr_states[agent_id].location;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        int brow = row / block;
        int bcol = col / block;

        std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
        std::unordered_set<int> seen;
        seen.reserve(keep * 8);

        for (int radius = 0; radius <= max_radius; ++radius)
        {
            for (int dr = -radius; dr <= radius; ++dr)
            {
                for (int dc = -radius; dc <= radius; ++dc)
                {
                    if (std::max(std::abs(dr), std::abs(dc)) != radius)
                        continue;
                    long long bucket = (static_cast<long long>(brow + dr) << 32) ^ static_cast<unsigned int>(bcol + dc);
                    auto bit = task_buckets.find(bucket);
                    if (bit == task_buckets.end())
                        continue;
                    for (int task_id : bit->second)
                    {
                        if (seen.find(task_id) != seen.end() || free_tasks.find(task_id) == free_tasks.end())
                            continue;
                        seen.insert(task_id);
                        ++stats.candidate_pairs;
                        int cost = large_approx_cost(env, agent_id, task_id, region_load, block, cost_cfg);
                        if (cost >= MAX_TIMESTEP)
                            continue;
                        if (static_cast<int>(heap.size()) < keep)
                            heap.push({cost, task_id});
                        else if (cost < heap.top().approx_cost ||
                                 (cost == heap.top().approx_cost && task_id < heap.top().task_id))
                        {
                            heap.pop();
                            heap.push({cost, task_id});
                        }
                    }
                }
            }
            if (static_cast<int>(seen.size()) >= keep * min_seen_mult)
                break;
        }

        if (heap.empty())
            continue;

        std::vector<TopCandidate> top;
        while (!heap.empty())
        {
            top.push_back(heap.top());
            heap.pop();
        }
        std::sort(top.begin(), top.end(), [](const TopCandidate& a, const TopCandidate& b) {
            if (a.approx_cost == b.approx_cost)
                return a.task_id < b.task_id;
            return a.approx_cost < b.approx_cost;
        });

        int best = top[0].approx_cost;
        int second = top.size() > 1 ? top[1].approx_cost : best + 1000000;
        choices.emplace(agent_id, std::move(top));
        order.push_back({second - best, best, agent_id});
    }

    std::sort(order.begin(), order.end(), [](const AgentChoice& a, const AgentChoice& b) {
        if (a.regret != b.regret)
            return a.regret > b.regret;
        if (a.best_cost != b.best_cost)
            return a.best_cost < b.best_cost;
        return a.agent_id < b.agent_id;
    });

    for (const auto& choice : order)
    {
        if ((choice.agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        int agent_id = choice.agent_id;
        if (free_agents.find(agent_id) == free_agents.end() || proposed_schedule[agent_id] != -1)
            continue;
        auto cit = choices.find(agent_id);
        if (cit == choices.end())
            continue;
        int selected_task = -1;
        for (const auto& cand : cit->second)
        {
            if (free_tasks.find(cand.task_id) != free_tasks.end())
            {
                selected_task = cand.task_id;
                break;
            }
        }
        if (selected_task == -1)
            continue;

        proposed_schedule[agent_id] = selected_task;
        ++stats.assignments;
        ++stats.large_assignments;
        free_agents.erase(agent_id);
        free_tasks.erase(selected_task);

        int first = task_first_loc(env, selected_task);
        if (first >= 0)
        {
            int row = first / env->cols;
            int col = first - row * env->cols;
            long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
            region_load[bucket] += 4;
        }
    }
}

void large_spatial_refill_plan(SharedEnvironment* env, std::vector<int>& proposed_schedule, TimePoint endtime)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    ++stats.large_refill_calls;
    const int block = scheduler_env_int("LORR_REFILL_BLOCK", scheduler_env_int("LORR_LARGE_BLOCK", 32, 8, 128), 8, 128);
    const int keep = scheduler_env_int("LORR_REFILL_KEEP", 4, 1, 32);
    const int max_radius = scheduler_env_int("LORR_REFILL_RADIUS", 4, 0, 12);
    const int min_seen_mult = scheduler_env_int("LORR_REFILL_MIN_SEEN_MULT", 4, 1, 32);
    LargeCostConfig cost_cfg = large_cost_config();

    std::unordered_map<long long, std::vector<int>> task_buckets;
    task_buckets.reserve(free_tasks.size() * 2 + 1);
    for (int task_id : free_tasks)
    {
        int first = task_first_loc(env, task_id);
        if (first < 0)
            continue;
        int row = first / env->cols;
        int col = first - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        task_buckets[bucket].push_back(task_id);
    }

    std::unordered_map<long long, int> region_load;
    region_load.reserve(env->num_of_agents * 2 + 1);
    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()); ++agent_id)
    {
        int task_id = proposed_schedule[agent_id];
        int loc = -1;
        if (task_id != -1 && env->task_pool.find(task_id) != env->task_pool.end())
            loc = task_first_loc(env, task_id);
        else if (agent_id < static_cast<int>(env->curr_states.size()))
            loc = env->curr_states[agent_id].location;
        if (loc < 0)
            continue;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        region_load[bucket] += task_id == -1 ? 1 : 4;
    }

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());
    std::vector<PairCandidate> candidates;
    candidates.reserve(std::min<long long>(static_cast<long long>(agents.size()) * keep, 200000));

    for (int agent_id : agents)
    {
        if ((agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
            continue;

        int loc = env->curr_states[agent_id].location;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        int brow = row / block;
        int bcol = col / block;

        std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
        std::unordered_set<int> seen;
        seen.reserve(keep * min_seen_mult + 8);

        for (int radius = 0; radius <= max_radius; ++radius)
        {
            for (int dr = -radius; dr <= radius; ++dr)
            {
                for (int dc = -radius; dc <= radius; ++dc)
                {
                    if (std::max(std::abs(dr), std::abs(dc)) != radius)
                        continue;
                    long long bucket = (static_cast<long long>(brow + dr) << 32) ^ static_cast<unsigned int>(bcol + dc);
                    auto bit = task_buckets.find(bucket);
                    if (bit == task_buckets.end())
                        continue;
                    for (int task_id : bit->second)
                    {
                        if (seen.find(task_id) != seen.end() || free_tasks.find(task_id) == free_tasks.end())
                            continue;
                        seen.insert(task_id);
                        ++stats.candidate_pairs;
                        int cost = large_approx_cost(env, agent_id, task_id, region_load, block, cost_cfg);
                        if (cost >= MAX_TIMESTEP)
                            continue;
                        if (static_cast<int>(heap.size()) < keep)
                            heap.push({cost, task_id});
                        else if (cost < heap.top().approx_cost ||
                                 (cost == heap.top().approx_cost && task_id < heap.top().task_id))
                        {
                            heap.pop();
                            heap.push({cost, task_id});
                        }
                    }
                }
            }
            if (static_cast<int>(seen.size()) >= keep * min_seen_mult)
                break;
        }

        while (!heap.empty())
        {
            candidates.push_back({heap.top().approx_cost, agent_id, heap.top().task_id});
            heap.pop();
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const PairCandidate& a, const PairCandidate& b) {
        if (a.cost != b.cost)
            return a.cost < b.cost;
        if (a.task_id != b.task_id)
            return a.task_id < b.task_id;
        return a.agent_id < b.agent_id;
    });

    for (const auto& cand : candidates)
    {
        if ((cand.agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        if (free_agents.find(cand.agent_id) == free_agents.end() ||
            free_tasks.find(cand.task_id) == free_tasks.end() ||
            proposed_schedule[cand.agent_id] != -1)
            continue;

        proposed_schedule[cand.agent_id] = cand.task_id;
        ++stats.assignments;
        ++stats.large_refill_assignments;
        free_agents.erase(cand.agent_id);
        free_tasks.erase(cand.task_id);
    }
}

void large_initial_pair_sort_plan(SharedEnvironment* env, std::vector<int>& proposed_schedule, TimePoint endtime)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    ++stats.large_initial_calls;
    const int block = scheduler_env_int("LORR_INITIAL_BLOCK", 32, 8, 128);
    const int keep = scheduler_env_int("LORR_INITIAL_KEEP", 2, 1, 16);
    const int max_radius = scheduler_env_int("LORR_INITIAL_RADIUS", 2, 0, 8);
    const int min_seen_mult = scheduler_env_int("LORR_INITIAL_MIN_SEEN_MULT", 2, 1, 16);
    const int per_bucket_scan = scheduler_env_int("LORR_INITIAL_BUCKET_SCAN", 48, 4, 512);
    LargeCostConfig cost_cfg = large_cost_config();

    std::unordered_map<long long, std::vector<int>> task_buckets;
    task_buckets.reserve(free_tasks.size() * 2 + 1);
    for (int task_id : free_tasks)
    {
        int first = task_first_loc(env, task_id);
        if (first < 0)
            continue;
        int row = first / env->cols;
        int col = first - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        task_buckets[bucket].push_back(task_id);
    }

    std::unordered_map<long long, int> region_load;
    region_load.reserve(env->num_of_agents * 2 + 1);
    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()); ++agent_id)
    {
        int task_id = proposed_schedule[agent_id];
        int loc = -1;
        if (task_id != -1 && env->task_pool.find(task_id) != env->task_pool.end())
            loc = task_first_loc(env, task_id);
        else if (agent_id < static_cast<int>(env->curr_states.size()))
            loc = env->curr_states[agent_id].location;
        if (loc < 0)
            continue;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        long long bucket = (static_cast<long long>(row / block) << 32) ^ static_cast<unsigned int>(col / block);
        region_load[bucket] += task_id == -1 ? 1 : 4;
    }

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());
    std::vector<PairCandidate> candidates;
    candidates.reserve(static_cast<size_t>(agents.size()) * keep);

    for (int agent_id : agents)
    {
        if ((agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
            continue;

        int loc = env->curr_states[agent_id].location;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        int brow = row / block;
        int bcol = col / block;

        std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
        std::unordered_set<int> seen;
        seen.reserve(keep * min_seen_mult + 8);

        bool enough = false;
        for (int radius = 0; radius <= max_radius && !enough; ++radius)
        {
            for (int dr = -radius; dr <= radius && !enough; ++dr)
            {
                for (int dc = -radius; dc <= radius && !enough; ++dc)
                {
                    if (std::max(std::abs(dr), std::abs(dc)) != radius)
                        continue;
                    long long bucket = (static_cast<long long>(brow + dr) << 32) ^ static_cast<unsigned int>(bcol + dc);
                    auto bit = task_buckets.find(bucket);
                    if (bit == task_buckets.end())
                        continue;

                    int scanned = 0;
                    for (int task_id : bit->second)
                    {
                        if (scanned++ >= per_bucket_scan && static_cast<int>(seen.size()) >= keep)
                            break;
                        if (seen.find(task_id) != seen.end() || free_tasks.find(task_id) == free_tasks.end())
                            continue;
                        seen.insert(task_id);
                        ++stats.candidate_pairs;
                        int cost = large_approx_cost(env, agent_id, task_id, region_load, block, cost_cfg);
                        if (cost >= MAX_TIMESTEP)
                            continue;
                        if (static_cast<int>(heap.size()) < keep)
                            heap.push({cost, task_id});
                        else if (cost < heap.top().approx_cost ||
                                 (cost == heap.top().approx_cost && task_id < heap.top().task_id))
                        {
                            heap.pop();
                            heap.push({cost, task_id});
                        }
                        if (static_cast<int>(seen.size()) >= keep * min_seen_mult)
                        {
                            enough = true;
                            break;
                        }
                    }
                }
            }
        }

        while (!heap.empty())
        {
            candidates.push_back({heap.top().approx_cost, agent_id, heap.top().task_id});
            heap.pop();
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const PairCandidate& a, const PairCandidate& b) {
        if (a.cost != b.cost)
            return a.cost < b.cost;
        if (a.task_id != b.task_id)
            return a.task_id < b.task_id;
        return a.agent_id < b.agent_id;
    });

    for (const auto& cand : candidates)
    {
        if ((cand.agent_id & 63) == 0 && std::chrono::steady_clock::now() >= endtime)
            break;
        if (free_agents.find(cand.agent_id) == free_agents.end() ||
            free_tasks.find(cand.task_id) == free_tasks.end() ||
            proposed_schedule[cand.agent_id] != -1)
            continue;

        proposed_schedule[cand.agent_id] = cand.task_id;
        ++stats.assignments;
        ++stats.large_initial_assignments;
        free_agents.erase(cand.agent_id);
        free_tasks.erase(cand.task_id);
    }
}

} // namespace

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    ensure_graph(env);
    DefaultPlanner::init_heuristics(env);
    mt.seed(0);
    return;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    auto call_start = std::chrono::steady_clock::now();
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    ensure_graph(env);
    ++stats.calls;
    SchedulerStatsSnapshot before = snapshot_stats();

    // TaskManager may have corrected the previous proposal after validation or
    // task completion. Always start from the accepted assignment in SharedEnv.
    proposed_schedule = env->curr_task_schedule;

    int map_size = static_cast<int>(env->map.size());
    bfs_budget_this_plan = map_size > 200000 ? 2 : (map_size > 90000 ? 3 : 4);
    bfs_budget_this_plan = scheduler_env_int("LORR_BFS_BUDGET", bfs_budget_this_plan, 0, 64);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    for (int agent_id : env->new_freeagents)
    {
        if (agent_id >= 0 && agent_id < static_cast<int>(proposed_schedule.size()))
            proposed_schedule[agent_id] = -1;
    }

    discard_stale_sets(env, proposed_schedule);
    release_unopened_tasks(env, proposed_schedule, endtime);

    int free_agents_start = static_cast<int>(free_agents.size());
    int free_tasks_start = static_cast<int>(free_tasks.size());
    auto finish_stats = [&](const std::string& mode) {
        long long scheduler_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - call_start).count();
        append_scheduler_stats(before,
                               env->curr_timestep,
                               mode,
                               free_agents_start,
                               free_tasks_start,
                               static_cast<int>(free_agents.size()),
                               static_cast<int>(free_tasks.size()),
                               scheduler_ms);
    };

    if (free_agents.empty() || free_tasks.empty())
    {
        finish_stats("idle");
        return;
    }

    int large_trigger_agents = scheduler_env_int("LORR_LARGE_TRIGGER_AGENTS", 5000, 1, 1000000);
    if (env->num_of_agents >= large_trigger_agents)
    {
        bool used_initial = false;
        int initial_threshold = scheduler_env_int("LORR_INITIAL_THRESHOLD", 8000, 1, 1000000);
        if (static_cast<int>(free_agents.size()) >= initial_threshold &&
            static_cast<int>(free_tasks.size()) >= initial_threshold)
        {
            used_initial = true;
            large_initial_pair_sort_plan(env, proposed_schedule, endtime);
        }
        large_bucket_regret_plan(env, proposed_schedule, endtime);
        bool used_refill = false;
        if (!free_agents.empty())
        {
            used_refill = true;
            large_spatial_refill_plan(env, proposed_schedule, endtime);
        }
        bool used_baseline = false;
        if (!free_agents.empty())
        {
            used_baseline = true;
            baseline_greedy_plan(env, proposed_schedule, endtime);
        }
        prev_schedule = proposed_schedule;
        if (used_baseline)
            finish_stats(used_initial
                ? (used_refill ? "large_initial+bucket+refill+baseline" : "large_initial+bucket+baseline")
                : (used_refill ? "large_bucket+refill+baseline" : "large_bucket+baseline"));
        else
            finish_stats(used_initial
                ? (used_refill ? "large_initial+bucket+refill" : "large_initial+bucket")
                : (used_refill ? "large_bucket+refill" : "large_bucket"));
        return;
    }

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end());

    int keep = env->num_of_agents >= 2000 ? 4 : (env->num_of_agents >= 1000 ? 6 : (env->num_of_agents >= 500 ? 8 : 12));
    keep = scheduler_env_int("LORR_TOPK_KEEP", keep, 1, 64);
    std::vector<PairCandidate> candidates;
    candidates.reserve(agents.size() * keep);

    for (int agent_id : agents)
    {
        if (std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents || proposed_schedule[agent_id] != -1)
            continue;

        auto top = top_tasks_for_agent(env, agent_id, keep, endtime);
        for (const auto& item : top)
        {
            int task_id = item.task_id;
            if (free_tasks.find(task_id) == free_tasks.end())
                continue;
            ++stats.candidate_pairs;
            int cost = exact_cost(env, agent_id, task_id, endtime);

            auto released_it = released_task_for_agent.find(agent_id);
            if (released_it != released_task_for_agent.end() && released_it->second != task_id &&
                free_tasks.find(released_it->second) != free_tasks.end())
            {
                int old_cost = released_cost_for_agent[agent_id];
                int improvement = old_cost - cost;
                int threshold = env->num_of_agents >= 1000 ? 12 : 8;
                if (improvement >= 0 && improvement < threshold)
                    cost += threshold;
            }

            candidates.push_back({cost, agent_id, task_id});
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const PairCandidate& a, const PairCandidate& b) {
        if (a.cost != b.cost)
            return a.cost < b.cost;
        if (a.task_id != b.task_id)
            return a.task_id < b.task_id;
        return a.agent_id < b.agent_id;
    });

    for (const auto& cand : candidates)
    {
        if (std::chrono::steady_clock::now() >= endtime)
            break;
        if (free_agents.find(cand.agent_id) == free_agents.end() ||
            free_tasks.find(cand.task_id) == free_tasks.end() ||
            proposed_schedule[cand.agent_id] != -1)
            continue;

        proposed_schedule[cand.agent_id] = cand.task_id;
        ++stats.assignments;
        free_agents.erase(cand.agent_id);
        free_tasks.erase(cand.task_id);
    }

    prev_schedule = proposed_schedule;
    finish_stats("topk_pair_sort");
    return;
}
}
