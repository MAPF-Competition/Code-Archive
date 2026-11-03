#include "scheduler.h"

#include "utils.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <deque>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <queue>
#include <sstream>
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

struct DoorwayGroup
{
    int id = -1;
    int room_a = -1;
    int room_b = -1;
    std::vector<int> cells;
    int width = 1;
    int center_cell = -1;
    int capacity = 1;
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
std::unordered_map<long long, int> task_internal_vertical_cache;
std::vector<int> prev_schedule;
std::unordered_map<int, int> released_task_for_agent;
std::unordered_map<int, int> released_cost_for_agent;
std::pair<int, int> map_signature{-1, -1};
int reassign_tick = 0;
int bfs_budget_this_plan = 0;
bool early_finish_active_this_plan = false;
int early_finish_window_this_plan = 500;
int early_finish_base_bonus_this_plan = 40;
int early_finish_slope_bonus_this_plan = 120;
int early_finish_max_bonus_this_plan = 180;
bool fulfill_horizontal_bias_active_this_plan = false;
int fulfill_horizontal_vertical_weight_this_plan = 0;
int fulfill_horizontal_internal_weight_this_plan = 100;
bool fulfill_short_task_active_this_plan = false;
int fulfill_short_task_internal_weight_this_plan = 0;
int fulfill_short_task_over_limit_this_plan = 250;
int fulfill_short_task_over_weight_this_plan = 0;
int fulfill_short_task_hard_limit_this_plan = 0;
int fulfill_short_task_hard_penalty_this_plan = 1000000;
bool fulfill_aisle_congestion_active_this_plan = false;
bool fulfill_region_first_active_this_plan = false;
int fulfill_region_width_this_plan = 48;
int fulfill_aisle_load_free_this_plan = 5;
int fulfill_aisle_load_weight_this_plan = 8;
int fulfill_region_load_free_this_plan = 18;
int fulfill_region_load_weight_this_plan = 2;
int fulfill_portal_load_free_this_plan = 3;
int fulfill_portal_load_weight_this_plan = 12;
int fulfill_aisle_hard_cap_this_plan = 14;
int fulfill_portal_hard_cap_this_plan = 8;
int fulfill_hard_cap_skip_calls_this_plan = 4;
int fulfill_cross_region_free_gap_this_plan = 0;
int fulfill_cross_region_weight_this_plan = 18;
std::unordered_map<int, int> fulfill_heading_aisle_load;
std::unordered_map<int, int> fulfill_heading_region_load;
std::unordered_map<int, int> fulfill_heading_portal_load;
std::unordered_map<int, int> fulfill_new_aisle_load;
std::unordered_map<int, int> fulfill_new_portal_load;
bool room_doorway_active_this_plan = false;
int room_grid_rows_this_plan = 4;
int room_grid_cols_this_plan = 4;
int room_door_weight_this_plan = 6;
int room_hop_weight_this_plan = 3;
int room_same_bonus_this_plan = 5;
int room_wait_weight_this_plan = 0;
int room_risk_cap_this_plan = 80;
int room_risk_threshold10_this_plan = 0;
int room_recent_weight_this_plan = 0;
int room_recent_wait_decay10_this_plan = 8;
bool room_macro_graph_active_this_plan = true;
int room_hard_wait_threshold_this_plan = 0;
int room_hard_current_threshold_this_plan = 0;
int room_hard_penalty_this_plan = 1000000;
bool room_macro_avoid_blocked_this_plan = true;
std::pair<int, int> room_macro_signature{-1, -1};
std::vector<DoorwayGroup> room_doorways;
std::vector<std::vector<int>> room_doorways_by_loc;
std::vector<std::vector<std::pair<int, int>>> room_graph;
std::unordered_map<long long, int> room_edge_doorway;
std::vector<int> room_prev_agent_locations;
std::unordered_map<int, int> room_door_current_load;
std::unordered_map<int, int> room_door_waiting_load;
std::unordered_map<int, int> room_door_heading_load;
std::unordered_map<int, int> room_door_assigned_load;
std::unordered_map<int, int> room_recent_waiting10;
int room_same_assignments_this_call = 0;
int room_adjacent_assignments_this_call = 0;
int room_cross_assignments_this_call = 0;
int room_hop_sum_this_call = 0;
int room_path_len_sum_this_call = 0;
bool room_door_header_written = false;
bool room_door_detail_header_written = false;
std::vector<int> maze_corridor_id_by_loc;
std::vector<int> maze_corridor_size;
std::vector<int> maze_prev_agent_locations;
std::unordered_map<int, int> maze_assigned_corridor_load;
std::unordered_map<int, int> maze_path_corridor_load;
std::unordered_map<int, int> maze_current_corridor_load;
std::unordered_map<int, int> maze_heading_corridor_load;
std::unordered_map<int, int> maze_waiting_corridor_load;
std::pair<int, int> maze_corridor_signature{-1, -1};
bool maze_path_congestion_active_this_plan = false;
bool maze_generic_path_congestion_active_this_plan = false;
int maze_path_load_free_this_plan = 4;
int maze_path_load_weight_this_plan = 6;
int maze_path_penalty_cap_this_plan = 80;
int maze_c625_soft_weight_this_plan = 0;
int maze_c625_cap_this_plan = 0;
int maze_c625_big_penalty_this_plan = 1000;
bool maze_c625_group_active_this_plan = false;
int maze_c625_group_weight_this_plan = 0;
int maze_c625_group_half_width_this_plan = 8;
int maze_c625_group_recent_weight_this_plan = 0;
int maze_recent_wait_decay10_this_plan = 8;
std::vector<int> maze_c625_group_members;
std::unordered_map<int, int> maze_recent_waiting10;
bool maze_critical_group_active_this_plan = false;
int maze_critical_topk_this_plan = 5;
int maze_critical_path_weight_this_plan = 1;
int maze_critical_current_weight_this_plan = 1;
int maze_critical_heading_weight_this_plan = 2;
int maze_critical_waiting_weight_this_plan = 4;
int maze_critical_recent_weight_this_plan = 1;
int maze_critical_cost_weight_this_plan = 1;
int maze_critical_penalty_cap_this_plan = 100;
bool maze_critical_risk_gate_this_plan = false;
bool maze_critical_non_bottom_only_this_plan = false;
int maze_critical_free_capacity10_this_plan = 20;
int maze_critical_load_threshold10_this_plan = 40;
int maze_critical_recent_threshold10_this_plan = 20;
int maze_critical_risk_weight_this_plan = 4;
std::unordered_map<int, int> maze_critical_score;
std::vector<int> maze_critical_groups;
bool maze_corridor_header_written = false;
bool maze_assignment_header_written = false;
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
    task_internal_vertical_cache.clear();
    prev_schedule.clear();
    released_task_for_agent.clear();
    released_cost_for_agent.clear();
    reassign_tick = 0;
    early_finish_active_this_plan = false;
    fulfill_horizontal_bias_active_this_plan = false;
    fulfill_short_task_active_this_plan = false;
    fulfill_aisle_congestion_active_this_plan = false;
    fulfill_region_first_active_this_plan = false;
    fulfill_heading_aisle_load.clear();
    fulfill_heading_region_load.clear();
    fulfill_heading_portal_load.clear();
    fulfill_new_aisle_load.clear();
    fulfill_new_portal_load.clear();
    room_doorway_active_this_plan = false;
    room_prev_agent_locations.clear();
    room_door_current_load.clear();
    room_door_waiting_load.clear();
    room_door_heading_load.clear();
    room_door_assigned_load.clear();
    room_recent_waiting10.clear();
    room_macro_signature = {-1, -1};
    room_doorways.clear();
    room_doorways_by_loc.clear();
    room_graph.clear();
    room_edge_doorway.clear();
    room_same_assignments_this_call = 0;
    room_adjacent_assignments_this_call = 0;
    room_cross_assignments_this_call = 0;
    room_hop_sum_this_call = 0;
    room_path_len_sum_this_call = 0;
    room_door_header_written = false;
    room_door_detail_header_written = false;
    maze_corridor_id_by_loc.clear();
    maze_corridor_size.clear();
    maze_prev_agent_locations.clear();
    maze_assigned_corridor_load.clear();
    maze_path_corridor_load.clear();
    maze_current_corridor_load.clear();
    maze_heading_corridor_load.clear();
    maze_waiting_corridor_load.clear();
    maze_corridor_signature = {-1, -1};
    maze_path_congestion_active_this_plan = false;
    maze_generic_path_congestion_active_this_plan = false;
    maze_generic_path_congestion_active_this_plan = false;
    maze_c625_group_members.clear();
    maze_recent_waiting10.clear();
    maze_critical_score.clear();
    maze_critical_groups.clear();
    maze_corridor_header_written = false;
    maze_assignment_header_written = false;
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

bool map_name_contains(const SharedEnvironment* env, const std::string& token)
{
    std::string name = env->map_name;
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return name.find(token) != std::string::npos;
}

bool default_bucket_startup_family(const SharedEnvironment* env)
{
    return map_name_contains(env, "bos") || map_name_contains(env, "boston") ||
        map_name_contains(env, "orz");
}

bool default_early_startup_family(const SharedEnvironment* env)
{
    return map_name_contains(env, "maze") || map_name_contains(env, "room") ||
        map_name_contains(env, "random") || map_name_contains(env, "rand");
}

bool maze_family(const SharedEnvironment* env)
{
    return map_name_contains(env, "maze");
}

bool fulfill_family(const SharedEnvironment* env)
{
    return map_name_contains(env, "fulfill") || map_name_contains(env, "warehouse");
}

bool room_family(const SharedEnvironment* env)
{
    return map_name_contains(env, "room");
}

bool target_congestion_family(const SharedEnvironment* env)
{
    return fulfill_family(env) ||
        scheduler_env_int("LORR_TARGET_CONGESTION_ANY_MAP", 0, 0, 1) != 0;
}

int task_first_loc(SharedEnvironment* env, int task_id);
int load_value(const std::unordered_map<int, int>& load, int id);

bool maze_stats_enabled(const SharedEnvironment* env)
{
    if (!maze_family(env))
        return false;
    const char* corridor = std::getenv("LORR_MAZE_CORRIDOR_STATS_FILE");
    const char* assignment = std::getenv("LORR_MAZE_ASSIGNMENT_STATS_FILE");
    return (corridor != nullptr && corridor[0] != '\0') ||
        (assignment != nullptr && assignment[0] != '\0');
}

int maze_corridor_id(int loc)
{
    if (loc < 0 || loc >= static_cast<int>(maze_corridor_id_by_loc.size()))
        return -1;
    return maze_corridor_id_by_loc[loc];
}

int effective_tick(const SharedEnvironment* env)
{
    int tick = std::max(env->curr_timestep, env->system_timestep);
    if (!env->curr_states.empty())
        tick = std::max(tick, env->curr_states.front().timestep);
    return tick;
}

void maybe_write_maze_corridor_details(SharedEnvironment* env)
{
    const char* path = std::getenv("LORR_MAZE_CORRIDOR_DETAIL_FILE");
    if (!maze_family(env) || path == nullptr || path[0] == '\0')
        return;
    std::ofstream out(path);
    if (!out)
        return;

    int n = static_cast<int>(maze_corridor_size.size());
    std::vector<int> min_row(n, env->rows), max_row(n, -1);
    std::vector<int> min_col(n, env->cols), max_col(n, -1);
    std::vector<int> bottom(n, 0), degree1(n, 0), degree2(n, 0), degree3plus(n, 0);
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        int cid = maze_corridor_id(loc);
        if (cid < 0)
            continue;
        int row = loc / env->cols;
        int col = loc - row * env->cols;
        min_row[cid] = std::min(min_row[cid], row);
        max_row[cid] = std::max(max_row[cid], row);
        min_col[cid] = std::min(min_col[cid], col);
        max_col[cid] = std::max(max_col[cid], col);
        if (row >= env->rows - 2)
            bottom[cid] = 1;
        int degree = static_cast<int>(graph_neighbors[loc].size());
        if (degree <= 1)
            degree1[cid] = 1;
        else if (degree == 2)
            degree2[cid] = 1;
        else
            degree3plus[cid] = 1;
    }

    out << "corridor_id,size,min_row,max_row,min_col,max_col,is_bottom,"
        << "has_dead_end,has_corridor_cell,has_junction\n";
    for (int cid = 0; cid < n; ++cid)
    {
        out << cid << ','
            << maze_corridor_size[cid] << ','
            << min_row[cid] << ','
            << max_row[cid] << ','
            << min_col[cid] << ','
            << max_col[cid] << ','
            << bottom[cid] << ','
            << degree1[cid] << ','
            << degree2[cid] << ','
            << degree3plus[cid] << '\n';
    }
}

void ensure_maze_corridors(SharedEnvironment* env)
{
    if (!maze_family(env))
        return;
    std::pair<int, int> sig{env->rows, env->cols};
    if (maze_corridor_signature == sig &&
        maze_corridor_id_by_loc.size() == env->map.size())
        return;

    maze_corridor_signature = sig;
    maze_corridor_id_by_loc.assign(env->map.size(), -1);
    maze_corridor_size.clear();

    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (env->map[loc] != 0)
            continue;
        int degree = static_cast<int>(graph_neighbors[loc].size());
        if (degree != 2)
        {
            int id = static_cast<int>(maze_corridor_size.size());
            maze_corridor_id_by_loc[loc] = id;
            maze_corridor_size.push_back(1);
        }
    }

    std::deque<int> q;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (env->map[loc] != 0 || maze_corridor_id_by_loc[loc] != -1)
            continue;
        int id = static_cast<int>(maze_corridor_size.size());
        int count = 0;
        maze_corridor_id_by_loc[loc] = id;
        q.push_back(loc);
        while (!q.empty())
        {
            int cur = q.front();
            q.pop_front();
            ++count;
            for (int nxt : graph_neighbors[cur])
            {
                if (env->map[nxt] != 0 ||
                    maze_corridor_id_by_loc[nxt] != -1 ||
                    graph_neighbors[nxt].size() != 2)
                    continue;
                maze_corridor_id_by_loc[nxt] = id;
                q.push_back(nxt);
            }
        }
        maze_corridor_size.push_back(count);
    }
    maybe_write_maze_corridor_details(env);
}

std::vector<int> maze_shortest_path(SharedEnvironment* env, int source, int target)
{
    std::vector<int> path;
    if (source < 0 || target < 0 ||
        source >= static_cast<int>(env->map.size()) ||
        target >= static_cast<int>(env->map.size()))
        return path;
    std::vector<int> parent(env->map.size(), -1);
    std::deque<int> q;
    parent[source] = source;
    q.push_back(source);
    while (!q.empty() && parent[target] == -1)
    {
        int cur = q.front();
        q.pop_front();
        for (int nxt : graph_neighbors[cur])
        {
            if (parent[nxt] != -1)
                continue;
            parent[nxt] = cur;
            q.push_back(nxt);
            if (nxt == target)
                break;
        }
    }
    if (parent[target] == -1)
        return path;
    for (int cur = target; cur != source; cur = parent[cur])
        path.push_back(cur);
    path.push_back(source);
    std::reverse(path.begin(), path.end());
    return path;
}

std::string maze_path_corridor_sequence(SharedEnvironment* env, int source, int target)
{
    ensure_maze_corridors(env);
    std::vector<int> path = maze_shortest_path(env, source, target);
    std::ostringstream out;
    int prev = -2;
    bool first = true;
    for (int loc : path)
    {
        int cid = maze_corridor_id(loc);
        if (cid < 0 || cid == prev)
            continue;
        if (!first)
            out << '|';
        out << cid;
        first = false;
        prev = cid;
    }
    return out.str();
}

std::vector<int> maze_path_corridors(SharedEnvironment* env, int source, int target)
{
    ensure_maze_corridors(env);
    std::vector<int> path = maze_shortest_path(env, source, target);
    std::vector<int> result;
    int prev = -2;
    for (int loc : path)
    {
        int cid = maze_corridor_id(loc);
        if (cid < 0 || cid == prev)
            continue;
        result.push_back(cid);
        prev = cid;
    }
    return result;
}

void ensure_maze_c625_group(SharedEnvironment* env)
{
    if (!maze_family(env) || !maze_c625_group_members.empty())
        return;
    ensure_maze_corridors(env);
    if (625 >= static_cast<int>(maze_corridor_size.size()))
        return;

    int min_col_625 = env->cols;
    int max_col_625 = -1;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (maze_corridor_id(loc) != 625)
            continue;
        int col = loc % env->cols;
        min_col_625 = std::min(min_col_625, col);
        max_col_625 = std::max(max_col_625, col);
    }
    if (max_col_625 < 0)
        return;

    int low = std::max(0, min_col_625 - maze_c625_group_half_width_this_plan);
    int high = std::min(env->cols - 1, max_col_625 + maze_c625_group_half_width_this_plan);
    std::vector<int> seen(maze_corridor_size.size(), 0);
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        int cid = maze_corridor_id(loc);
        if (cid < 0 || seen[cid])
            continue;
        int row = loc / env->cols;
        int col = loc % env->cols;
        if (row >= env->rows - 2 && col >= low && col <= high)
        {
            seen[cid] = 1;
            maze_c625_group_members.push_back(cid);
        }
    }
}

bool maze_corridor_is_bottom(SharedEnvironment* env, int corridor_id)
{
    if (corridor_id < 0)
        return false;
    ensure_maze_corridors(env);
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (maze_corridor_id(loc) != corridor_id)
            continue;
        int row = loc / env->cols;
        if (row >= env->rows - 2)
            return true;
    }
    return false;
}

std::string top_corridor_summary(const std::unordered_map<int, int>& values,
                                 const std::vector<int>& is_bottom,
                                 bool non_bottom_only,
                                 int limit)
{
    std::vector<std::pair<int, int>> ranked;
    ranked.reserve(values.size());
    for (const auto& item : values)
    {
        int cid = item.first;
        int value = item.second;
        if (value <= 0)
            continue;
        if (cid < 0 || cid >= static_cast<int>(is_bottom.size()))
            continue;
        if (non_bottom_only && is_bottom[cid])
            continue;
        ranked.push_back(item);
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) {
                  if (a.second != b.second)
                      return a.second > b.second;
                  return a.first < b.first;
              });
    std::ostringstream out;
    int count = 0;
    for (const auto& item : ranked)
    {
        if (count++ >= limit)
            break;
        if (count > 1)
            out << '|';
        out << item.first << ':' << item.second;
    }
    return out.str();
}

void update_maze_critical_groups(SharedEnvironment* env)
{
    maze_critical_score.clear();
    maze_critical_groups.clear();
    if (!maze_critical_group_active_this_plan)
        return;

    std::unordered_set<int> ids;
    for (const auto& item : maze_path_corridor_load)
        ids.insert(item.first);
    for (const auto& item : maze_current_corridor_load)
        ids.insert(item.first);
    for (const auto& item : maze_heading_corridor_load)
        ids.insert(item.first);
    for (const auto& item : maze_waiting_corridor_load)
        ids.insert(item.first);
    for (const auto& item : maze_recent_waiting10)
        ids.insert(item.first);

    std::vector<std::pair<int, int>> ranked;
    ranked.reserve(ids.size());
    for (int cid : ids)
    {
        if (maze_critical_non_bottom_only_this_plan && maze_corridor_is_bottom(env, cid))
            continue;
        int current = load_value(maze_current_corridor_load, cid);
        int heading = load_value(maze_heading_corridor_load, cid);
        int waiting = load_value(maze_waiting_corridor_load, cid);
        int recent10 = load_value(maze_recent_waiting10, cid);
        int score = 0;
        if (maze_critical_risk_gate_this_plan)
        {
            int load10 = 10 * current + 15 * heading + 20 * waiting + recent10 / 2;
            bool active_congested =
                waiting > 0 ||
                recent10 >= maze_critical_recent_threshold10_this_plan ||
                load10 >= maze_critical_load_threshold10_this_plan;
            if (!active_congested)
                continue;
            int risk10 = std::max(0, load10 - maze_critical_free_capacity10_this_plan);
            score = risk10;
        }
        else
        {
            score =
                maze_critical_path_weight_this_plan * load_value(maze_path_corridor_load, cid) +
                maze_critical_current_weight_this_plan * current +
                maze_critical_heading_weight_this_plan * heading +
                maze_critical_waiting_weight_this_plan * waiting +
                maze_critical_recent_weight_this_plan * recent10 / 10;
        }
        if (score <= 0)
            continue;
        ranked.push_back({cid, score});
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) {
                  if (a.second != b.second)
                      return a.second > b.second;
                  return a.first < b.first;
              });

    int keep = std::min(maze_critical_topk_this_plan, static_cast<int>(ranked.size()));
    for (int i = 0; i < keep; ++i)
    {
        maze_critical_groups.push_back(ranked[i].first);
        maze_critical_score[ranked[i].first] = ranked[i].second;
    }
}

void configure_maze_path_congestion(SharedEnvironment* env)
{
    maze_path_congestion_active_this_plan = false;
    maze_path_corridor_load.clear();
    maze_current_corridor_load.clear();
    maze_heading_corridor_load.clear();
    maze_waiting_corridor_load.clear();
    maze_c625_soft_weight_this_plan = 0;
    maze_c625_cap_this_plan = 0;
    maze_c625_big_penalty_this_plan = 1000;
    maze_c625_group_active_this_plan = false;
    maze_c625_group_weight_this_plan = 0;
    maze_c625_group_half_width_this_plan = 8;
    maze_c625_group_recent_weight_this_plan = 0;
    maze_recent_wait_decay10_this_plan = 8;
    maze_c625_group_members.clear();
    maze_critical_group_active_this_plan = false;
    maze_critical_score.clear();
    maze_critical_groups.clear();
    if (!maze_family(env))
        return;
    ensure_maze_corridors(env);
    maze_c625_soft_weight_this_plan =
        scheduler_env_int("LORR_MAZE_C625_SOFT_W", 0, 0, 1000000);
    maze_c625_cap_this_plan =
        scheduler_env_int("LORR_MAZE_C625_CAP", 0, 0, 1000000);
    maze_c625_big_penalty_this_plan =
        scheduler_env_int("LORR_MAZE_C625_BIG_PENALTY", 1000, 0, 1000000);
    maze_c625_group_weight_this_plan =
        scheduler_env_int("LORR_MAZE_C625_GROUP_W",
                          scheduler_env_int("LORR_MAZE_GROUP625_WEIGHT", 2, 0, 1000000),
                          0,
                          1000000);
    maze_c625_group_half_width_this_plan =
        scheduler_env_int("LORR_MAZE_C625_GROUP_HALF_WIDTH", 8, 0, 1000000);
    maze_c625_group_recent_weight_this_plan =
        scheduler_env_int("LORR_MAZE_C625_GROUP_RECENT_W", 0, 0, 1000000);
    maze_recent_wait_decay10_this_plan =
        scheduler_env_int("LORR_MAZE_RECENT_WAIT_DECAY10", 8, 0, 10);
    int maze_group625_enabled = scheduler_env_int("LORR_MAZE_GROUP625", 1, 0, 1);
    if (maze_group625_enabled == 0)
        maze_c625_group_weight_this_plan = 0;
    maze_c625_group_active_this_plan =
        maze_c625_group_weight_this_plan > 0 || maze_c625_group_recent_weight_this_plan > 0;
    if (maze_c625_group_active_this_plan)
        ensure_maze_c625_group(env);

    maze_critical_group_active_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_GROUPS", 0, 0, 1) != 0;
    maze_critical_topk_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_TOPK", 5, 1, 1000);
    maze_critical_path_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_PATH_W", 1, 0, 1000000);
    maze_critical_current_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_CURRENT_W", 1, 0, 1000000);
    maze_critical_heading_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_HEADING_W", 2, 0, 1000000);
    maze_critical_waiting_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_WAITING_W", 4, 0, 1000000);
    maze_critical_recent_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_RECENT_W", 1, 0, 1000000);
    maze_critical_cost_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_COST_W", 1, 0, 1000000);
    maze_critical_penalty_cap_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_PENALTY_CAP", 100, 0, 1000000);
    maze_critical_risk_gate_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_RISK_GATE", 0, 0, 1) != 0;
    maze_critical_non_bottom_only_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_NON_BOTTOM_ONLY", 0, 0, 1) != 0;
    maze_critical_free_capacity10_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_FREE_CAPACITY10", 20, 0, 1000000);
    maze_critical_load_threshold10_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_LOAD_THRESHOLD10", 40, 0, 1000000);
    maze_critical_recent_threshold10_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_RECENT_THRESHOLD10", 20, 0, 1000000);
    maze_critical_risk_weight_this_plan =
        scheduler_env_int("LORR_MAZE_CRITICAL_RISK_W", 4, 0, 1000000);

    maze_generic_path_congestion_active_this_plan =
        scheduler_env_int("LORR_MAZE_PATH_CONGESTION", 0, 0, 1) != 0;
    if (!maze_generic_path_congestion_active_this_plan &&
        maze_c625_soft_weight_this_plan == 0 &&
        maze_c625_cap_this_plan == 0 &&
        !maze_c625_group_active_this_plan &&
        !maze_critical_group_active_this_plan)
        return;
    maze_path_load_free_this_plan =
        scheduler_env_int("LORR_MAZE_PATH_LOAD_FREE", 4, 0, 1000000);
    maze_path_load_weight_this_plan =
        scheduler_env_int("LORR_MAZE_PATH_LOAD_W", 6, 0, 1000000);
    maze_path_penalty_cap_this_plan =
        scheduler_env_int("LORR_MAZE_PATH_PENALTY_CAP", 80, 0, 1000000);
    maze_path_congestion_active_this_plan = true;
}

void build_maze_path_loads(SharedEnvironment* env, const std::vector<int>& proposed_schedule)
{
    maze_path_corridor_load.clear();
    maze_current_corridor_load.clear();
    maze_heading_corridor_load.clear();
    maze_waiting_corridor_load.clear();
    if (!maze_path_congestion_active_this_plan)
        return;
    ensure_maze_corridors(env);
    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
    {
        int loc = env->curr_states[agent_id].location;
        int cid = maze_corridor_id(loc);
        if (cid >= 0)
            ++maze_current_corridor_load[cid];
        if (agent_id < static_cast<int>(maze_prev_agent_locations.size()) &&
            maze_prev_agent_locations[agent_id] == loc &&
            cid >= 0)
            ++maze_waiting_corridor_load[cid];
    }
    for (auto& item : maze_recent_waiting10)
        item.second = item.second * maze_recent_wait_decay10_this_plan / 10;
    for (const auto& item : maze_waiting_corridor_load)
        maze_recent_waiting10[item.first] += 10 * item.second;

    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()) &&
         agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
    {
        int task_id = proposed_schedule[agent_id];
        if (task_id < 0)
            continue;
        int first = task_first_loc(env, task_id);
        if (first < 0)
            continue;
        int target_cid = maze_corridor_id(first);
        if (target_cid >= 0)
            ++maze_heading_corridor_load[target_cid];
        std::vector<int> corridors = maze_path_corridors(env, env->curr_states[agent_id].location, first);
        for (int cid : corridors)
            ++maze_path_corridor_load[cid];
    }
    update_maze_critical_groups(env);
}

int maze_path_congestion_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    if (!maze_path_congestion_active_this_plan ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
        return 0;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return 0;
    std::vector<int> corridors = maze_path_corridors(env, env->curr_states[agent_id].location, first);
    int penalty = 0;
    if (maze_generic_path_congestion_active_this_plan)
    {
        for (int cid : corridors)
        {
            int load = load_value(maze_path_corridor_load, cid);
            if (load <= maze_path_load_free_this_plan)
                continue;
            int over = load - maze_path_load_free_this_plan;
            penalty += over * maze_path_load_weight_this_plan;
            if (penalty >= maze_path_penalty_cap_this_plan)
                break;
        }
        penalty = std::min(penalty, maze_path_penalty_cap_this_plan);
    }

    bool has625 = std::find(corridors.begin(), corridors.end(), 625) != corridors.end();
    if (has625 && maze_c625_soft_weight_this_plan > 0)
        penalty += maze_c625_soft_weight_this_plan;
    if (has625 && maze_c625_cap_this_plan > 0)
    {
        int load625 = load_value(maze_current_corridor_load, 625) +
            load_value(maze_heading_corridor_load, 625) +
            2 * load_value(maze_waiting_corridor_load, 625);
        if (load625 >= maze_c625_cap_this_plan)
            penalty += maze_c625_big_penalty_this_plan;
    }
    if (maze_c625_group_active_this_plan && !maze_c625_group_members.empty())
    {
        bool intersects = false;
        for (int cid : corridors)
        {
            if (std::find(maze_c625_group_members.begin(), maze_c625_group_members.end(), cid) !=
                maze_c625_group_members.end())
            {
                intersects = true;
                break;
            }
        }
        if (intersects)
        {
            int group_load10 = 0;
            int group_recent10 = 0;
            for (int cid : maze_c625_group_members)
            {
                group_load10 += 10 * load_value(maze_current_corridor_load, cid);
                group_load10 += 15 * load_value(maze_heading_corridor_load, cid);
                group_load10 += 20 * load_value(maze_waiting_corridor_load, cid);
                group_recent10 += load_value(maze_recent_waiting10, cid);
            }
            penalty += maze_c625_group_weight_this_plan * group_load10 / 10;
            penalty += maze_c625_group_recent_weight_this_plan * group_recent10 / 10;
        }
    }
    if (maze_critical_group_active_this_plan && !maze_critical_score.empty())
    {
        int max_score = 0;
        for (int cid : corridors)
            max_score = std::max(max_score, load_value(maze_critical_score, cid));
        if (max_score > 0)
        {
            int critical_penalty = maze_critical_risk_gate_this_plan
                ? maze_critical_risk_weight_this_plan * max_score / 10
                : maze_critical_cost_weight_this_plan * max_score;
            penalty += std::min(critical_penalty, maze_critical_penalty_cap_this_plan);
        }
    }
    return std::min(penalty, maze_path_penalty_cap_this_plan + maze_c625_big_penalty_this_plan);
}

void add_maze_path_load_for_assignment(SharedEnvironment* env, int agent_id, int task_id)
{
    if (!maze_path_congestion_active_this_plan ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
        return;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return;
    int target_cid = maze_corridor_id(first);
    if (target_cid >= 0)
        ++maze_heading_corridor_load[target_cid];
    std::vector<int> corridors = maze_path_corridors(env, env->curr_states[agent_id].location, first);
    for (int cid : corridors)
        ++maze_path_corridor_load[cid];
}

void maze_record_assignment(SharedEnvironment* env, int agent_id, int task_id, int final_cost)
{
    const char* path = std::getenv("LORR_MAZE_ASSIGNMENT_STATS_FILE");
    if (!maze_stats_enabled(env) || path == nullptr || path[0] == '\0')
        return;
    ensure_maze_corridors(env);
    int first = task_first_loc(env, task_id);
    int source = (agent_id >= 0 && agent_id < static_cast<int>(env->curr_states.size()))
        ? env->curr_states[agent_id].location
        : -1;
    int target_corridor = maze_corridor_id(first);
    if (target_corridor >= 0)
        ++maze_assigned_corridor_load[target_corridor];
    std::ofstream out(path, std::ios::app);
    if (!out)
        return;
    if (!maze_assignment_header_written)
    {
        out << "tick,call,agent_id,task_id,source,target,target_corridor_id,"
            << "estimated_distance,path_length,final_cost,path_corridor_sequence\n";
        maze_assignment_header_written = true;
    }
    int estimated_distance = (source >= 0 && first >= 0)
        ? manhattanDistance(source, first, env)
        : MAX_TIMESTEP;
    std::vector<int> path_cells = (source >= 0 && first >= 0)
        ? maze_shortest_path(env, source, first)
        : std::vector<int>{};
    int path_length = path_cells.empty() ? -1 : static_cast<int>(path_cells.size()) - 1;
    out << effective_tick(env) << ','
        << stats.calls << ','
        << agent_id << ','
        << task_id << ','
        << source << ','
        << first << ','
        << target_corridor << ','
        << estimated_distance << ','
        << path_length << ','
        << final_cost << ','
        << maze_path_corridor_sequence(env, source, first) << '\n';
}

void maze_emit_corridor_stats(SharedEnvironment* env,
                              const std::vector<int>& proposed_schedule,
                              int tick,
                              const std::string& mode)
{
    const char* path = std::getenv("LORR_MAZE_CORRIDOR_STATS_FILE");
    if (!maze_stats_enabled(env) || path == nullptr || path[0] == '\0')
        return;
    ensure_maze_corridors(env);
    ensure_maze_c625_group(env);
    int n = static_cast<int>(maze_corridor_size.size());
    std::vector<int> current(n, 0), heading(n, 0), waiting(n, 0);
    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
    {
        int loc = env->curr_states[agent_id].location;
        int cid = maze_corridor_id(loc);
        if (cid >= 0)
            ++current[cid];
        if (agent_id < static_cast<int>(maze_prev_agent_locations.size()) &&
            maze_prev_agent_locations[agent_id] == loc &&
            cid >= 0)
        {
            ++waiting[cid];
        }
    }
    for (int task_id : proposed_schedule)
    {
        if (task_id < 0)
            continue;
        int first = task_first_loc(env, task_id);
        int cid = maze_corridor_id(first);
        if (cid >= 0)
            ++heading[cid];
    }

    int bottom_current = 0;
    int bottom_heading = 0;
    int bottom_waiting = 0;
    int bottom_assigned = 0;
    int max_current = 0;
    int max_heading = 0;
    int max_waiting = 0;
    int max_assigned = 0;
    int max_current_id = -1;
    int max_heading_id = -1;
    int max_waiting_id = -1;
    int max_assigned_id = -1;
    int sum_all_waiting = 0;
    int group625_current = 0;
    int group625_heading = 0;
    int group625_waiting = 0;
    int group625_recent_waiting10 = 0;
    int c625_current = 0;
    int c625_heading = 0;
    int c625_waiting = 0;
    std::vector<int> is_bottom(n, 0);
    std::vector<int> is_group625(n, 0);
    for (int cid : maze_c625_group_members)
    {
        if (cid >= 0 && cid < n)
            is_group625[cid] = 1;
    }
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        int cid = maze_corridor_id(loc);
        if (cid < 0)
            continue;
        int row = loc / env->cols;
        if (row >= env->rows - 2)
            is_bottom[cid] = 1;
    }
    for (int cid = 0; cid < n; ++cid)
    {
        int assigned = load_value(maze_assigned_corridor_load, cid);
        sum_all_waiting += waiting[cid];
        if (is_bottom[cid])
        {
            bottom_current += current[cid];
            bottom_heading += heading[cid];
            bottom_waiting += waiting[cid];
            bottom_assigned += assigned;
        }
        if (is_group625[cid])
        {
            group625_current += current[cid];
            group625_heading += heading[cid];
            group625_waiting += waiting[cid];
            group625_recent_waiting10 += load_value(maze_recent_waiting10, cid);
        }
        if (cid == 625)
        {
            c625_current = current[cid];
            c625_heading = heading[cid];
            c625_waiting = waiting[cid];
        }
        if (current[cid] > max_current)
        {
            max_current = current[cid];
            max_current_id = cid;
        }
        if (heading[cid] > max_heading)
        {
            max_heading = heading[cid];
            max_heading_id = cid;
        }
        if (waiting[cid] > max_waiting)
        {
            max_waiting = waiting[cid];
            max_waiting_id = cid;
        }
        if (assigned > max_assigned)
        {
            max_assigned = assigned;
            max_assigned_id = cid;
        }
    }
    std::unordered_map<int, int> current_map;
    std::unordered_map<int, int> heading_map;
    std::unordered_map<int, int> waiting_map;
    for (int cid = 0; cid < n; ++cid)
    {
        if (current[cid] > 0)
            current_map[cid] = current[cid];
        if (heading[cid] > 0)
            heading_map[cid] = heading[cid];
        if (waiting[cid] > 0)
            waiting_map[cid] = waiting[cid];
    }
    std::string top_non_bottom_waiting =
        top_corridor_summary(waiting_map, is_bottom, true, 8);
    std::string top_non_bottom_current =
        top_corridor_summary(current_map, is_bottom, true, 8);
    std::string top_non_bottom_heading =
        top_corridor_summary(heading_map, is_bottom, true, 8);
    std::string top_non_bottom_path =
        top_corridor_summary(maze_path_corridor_load, is_bottom, true, 8);
    std::string top_critical_groups =
        top_corridor_summary(maze_critical_score, is_bottom, false, 10);

    std::ofstream out(path, std::ios::app);
    if (!out)
        return;
    if (!maze_corridor_header_written)
    {
        out << "tick,call,mode,num_corridors,bottom_current,bottom_heading,"
            << "bottom_waiting,bottom_assigned,max_current_corridor,max_current,"
            << "max_heading_corridor,max_heading,max_waiting_corridor,max_waiting,"
            << "max_assigned_corridor,max_assigned,sum_all_waiting,sum_bottom_waiting,"
            << "sum_non_bottom_waiting,c625_current,c625_heading,c625_waiting,"
            << "group625_current,group625_heading,group625_waiting,"
            << "group625_recent_waiting10,top_non_bottom_waiting_groups,"
            << "top_non_bottom_current_groups,top_non_bottom_heading_groups,"
            << "top_non_bottom_path_groups,top_critical_groups\n";
        maze_corridor_header_written = true;
    }
    out << tick << ','
        << stats.calls << ','
        << mode << ','
        << n << ','
        << bottom_current << ','
        << bottom_heading << ','
        << bottom_waiting << ','
        << bottom_assigned << ','
        << max_current_id << ','
        << max_current << ','
        << max_heading_id << ','
        << max_heading << ','
        << max_waiting_id << ','
        << max_waiting << ','
        << max_assigned_id << ','
        << max_assigned << ','
        << sum_all_waiting << ','
        << bottom_waiting << ','
        << (sum_all_waiting - bottom_waiting) << ','
        << c625_current << ','
        << c625_heading << ','
        << c625_waiting << ','
        << group625_current << ','
        << group625_heading << ','
        << group625_waiting << ','
        << group625_recent_waiting10 << ','
        << top_non_bottom_waiting << ','
        << top_non_bottom_current << ','
        << top_non_bottom_heading << ','
        << top_non_bottom_path << ','
        << top_critical_groups << '\n';

    maze_prev_agent_locations.resize(env->curr_states.size(), -1);
    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
        maze_prev_agent_locations[agent_id] = env->curr_states[agent_id].location;
}

void configure_fulfill_horizontal_bias(SharedEnvironment* env)
{
    fulfill_horizontal_bias_active_this_plan = false;
    fulfill_horizontal_vertical_weight_this_plan = 0;
    fulfill_horizontal_internal_weight_this_plan = 100;

    if (scheduler_env_int("LORR_FULFILL_HORIZONTAL_BIAS", 0, 0, 1) == 0)
        return;
    if (!fulfill_family(env))
        return;

    fulfill_horizontal_vertical_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_VERTICAL_W", 20, 0, 1000000);
    fulfill_horizontal_internal_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_INTERNAL_VERTICAL_W", 100, 0, 1000000);
    fulfill_horizontal_bias_active_this_plan = fulfill_horizontal_vertical_weight_this_plan > 0;
}

int fulfill_target_aisle_id(SharedEnvironment* env, int loc)
{
    if (loc < 0)
        return -1;
    return loc / env->cols;
}

int fulfill_target_region_id(SharedEnvironment* env, int loc)
{
    if (loc < 0)
        return -1;
    int width = std::max(1, fulfill_region_width_this_plan);
    return (loc % env->cols) / width;
}

int fulfill_target_portal_id(SharedEnvironment* env, int loc)
{
    int aisle = fulfill_target_aisle_id(env, loc);
    int region = fulfill_target_region_id(env, loc);
    if (aisle < 0 || region < 0)
        return -1;
    return aisle * 10000 + region;
}

void configure_fulfill_short_task_priority(SharedEnvironment* env)
{
    fulfill_short_task_active_this_plan = false;
    fulfill_short_task_internal_weight_this_plan = 0;
    fulfill_short_task_over_weight_this_plan = 0;
    fulfill_short_task_hard_limit_this_plan = 0;
    if (!fulfill_family(env))
        return;
    if (scheduler_env_int("LORR_FULFILL_SHORT_TASK_PRIORITY", 1, 0, 1) == 0)
        return;

    int startup_calls = scheduler_env_int("LORR_FULFILL_SHORT_STARTUP_CALLS", 4, 0, 1000000);
    int startup_tick_limit = scheduler_env_int("LORR_FULFILL_SHORT_STARTUP_TICK_LIMIT", 0, 0, 1000000);
    bool startup_active = (startup_calls > 0 && stats.calls <= startup_calls) ||
        (startup_tick_limit > 0 && env->curr_timestep < startup_tick_limit);
    int startup_only = scheduler_env_int("LORR_FULFILL_SHORT_STARTUP_ONLY", 1, 0, 1);
    if (startup_only != 0 && !startup_active)
        return;

    fulfill_short_task_internal_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_SHORT_INTERNAL_W", 100, 0, 10000);
    fulfill_short_task_over_limit_this_plan =
        scheduler_env_int("LORR_FULFILL_SHORT_OVER_LIMIT", 250, 0, 1000000);
    fulfill_short_task_over_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_SHORT_OVER_W", 4, 0, 10000);
    fulfill_short_task_hard_limit_this_plan =
        scheduler_env_int("LORR_FULFILL_SHORT_HARD_LIMIT", 300, 0, 1000000);
    fulfill_short_task_hard_penalty_this_plan =
        scheduler_env_int("LORR_FULFILL_SHORT_HARD_PENALTY", 1000000, 0, MAX_TIMESTEP);
    fulfill_short_task_active_this_plan = true;
}

void configure_fulfill_aisle_congestion(SharedEnvironment* env)
{
    fulfill_aisle_congestion_active_this_plan = false;
    fulfill_heading_aisle_load.clear();
    fulfill_heading_region_load.clear();
    fulfill_heading_portal_load.clear();
    fulfill_new_aisle_load.clear();
    fulfill_new_portal_load.clear();
    if (!target_congestion_family(env))
        return;
    if (scheduler_env_int("LORR_FULFILL_AISLE_CONGESTION", 1, 0, 1) == 0)
        return;
    int skip_calls = scheduler_env_int("LORR_FULFILL_AISLE_SKIP_CALLS", 1, 0, 1000000);
    if (stats.calls <= skip_calls)
        return;

    fulfill_region_width_this_plan =
        scheduler_env_int("LORR_FULFILL_AISLE_REGION_WIDTH", 48, 8, 512);
    fulfill_aisle_load_free_this_plan =
        scheduler_env_int("LORR_FULFILL_AISLE_LOAD_FREE", 5, 0, 1000000);
    fulfill_aisle_load_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_AISLE_LOAD_W", 8, 0, 1000000);
    fulfill_region_load_free_this_plan =
        scheduler_env_int("LORR_FULFILL_REGION_LOAD_FREE", 18, 0, 1000000);
    fulfill_region_load_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_REGION_LOAD_W", 2, 0, 1000000);
    fulfill_portal_load_free_this_plan =
        scheduler_env_int("LORR_FULFILL_PORTAL_LOAD_FREE", 3, 0, 1000000);
    fulfill_portal_load_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_PORTAL_LOAD_W", 12, 0, 1000000);
    fulfill_aisle_hard_cap_this_plan =
        scheduler_env_int("LORR_FULFILL_AISLE_HARD_CAP", 14, 0, 1000000);
    fulfill_portal_hard_cap_this_plan =
        scheduler_env_int("LORR_FULFILL_PORTAL_HARD_CAP", 8, 0, 1000000);
    fulfill_hard_cap_skip_calls_this_plan =
        scheduler_env_int("LORR_FULFILL_HARD_CAP_SKIP_CALLS", 4, 0, 1000000);
    fulfill_aisle_congestion_active_this_plan = true;
}

void configure_fulfill_region_first(SharedEnvironment* env)
{
    fulfill_region_first_active_this_plan = false;
    if (!fulfill_family(env))
        return;
    fulfill_region_first_active_this_plan =
        scheduler_env_int("LORR_FULFILL_REGION_FIRST", 0, 0, 1) != 0;
    if (!fulfill_region_first_active_this_plan)
        return;
    int skip_calls = scheduler_env_int("LORR_FULFILL_REGION_SKIP_CALLS", 1, 0, 1000000);
    if (stats.calls <= skip_calls)
    {
        fulfill_region_first_active_this_plan = false;
        return;
    }
    fulfill_region_width_this_plan =
        scheduler_env_int("LORR_FULFILL_AISLE_REGION_WIDTH", 48, 8, 512);
    fulfill_cross_region_free_gap_this_plan =
        scheduler_env_int("LORR_FULFILL_CROSS_REGION_FREE_GAP", 0, 0, 1000000);
    fulfill_cross_region_weight_this_plan =
        scheduler_env_int("LORR_FULFILL_CROSS_REGION_W", 18, 0, 1000000);
}

int task_internal_vertical_delta(SharedEnvironment* env, int task_id)
{
    if (!fulfill_horizontal_bias_active_this_plan)
        return 0;

    auto& task = env->task_pool[task_id];
    int idx = task.idx_next_loc;
    long long key = task_key(task_id, idx);
    auto it = task_internal_vertical_cache.find(key);
    if (it != task_internal_vertical_cache.end())
        return it->second;

    int vertical = 0;
    for (int i = idx; i + 1 < static_cast<int>(task.locations.size()); ++i)
    {
        int r1 = task.locations[i] / env->cols;
        int r2 = task.locations[i + 1] / env->cols;
        vertical += std::abs(r1 - r2);
    }
    task_internal_vertical_cache[key] = vertical;
    return vertical;
}

int fulfill_horizontal_bias_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    if (!fulfill_horizontal_bias_active_this_plan)
        return 0;

    int first = task_first_loc(env, task_id);
    if (first < 0)
        return 0;

    int agent_row = env->curr_states[agent_id].location / env->cols;
    int first_row = first / env->cols;
    int vertical = std::abs(agent_row - first_row);
    vertical += task_internal_vertical_delta(env, task_id)
        * fulfill_horizontal_internal_weight_this_plan / 100;
    return fulfill_horizontal_vertical_weight_this_plan * vertical;
}

void configure_startup_early_finish(SharedEnvironment* env)
{
    early_finish_active_this_plan = false;
    bool bucket_family = default_bucket_startup_family(env);
    bool early_family = default_early_startup_family(env);
    int default_enable = (bucket_family || early_family) ? 1 : 0;
    if (scheduler_env_int("LORR_STARTUP_EARLY_FINISH", default_enable, 0, 1) == 0)
        return;

    int default_base = bucket_family ? 40 : 60;
    int default_slope = bucket_family ? 120 : 180;
    int default_max = bucket_family ? 180 : 260;
    int call_limit = scheduler_env_int("LORR_STARTUP_EARLY_CALLS", 3, 0, 1000000);
    int tick_limit = scheduler_env_int("LORR_STARTUP_EARLY_TICK_LIMIT", 0, 0, 1000000);
    early_finish_active_this_plan = (call_limit > 0 && stats.calls <= call_limit) ||
        (tick_limit > 0 && env->curr_timestep < tick_limit);
    if (!early_finish_active_this_plan)
        return;

    early_finish_window_this_plan = scheduler_env_int("LORR_STARTUP_EARLY_WINDOW", 500, 1, 1000000);
    early_finish_base_bonus_this_plan = scheduler_env_int("LORR_STARTUP_EARLY_BASE_BONUS", default_base, 0, 1000000);
    early_finish_slope_bonus_this_plan = scheduler_env_int("LORR_STARTUP_EARLY_SLOPE_BONUS", default_slope, 0, 1000000);
    early_finish_max_bonus_this_plan = scheduler_env_int("LORR_STARTUP_EARLY_MAX_BONUS", default_max, 0, 1000000);
}

int startup_early_finish_bonus(SharedEnvironment* env, int eta)
{
    if (!early_finish_active_this_plan || eta <= 0 || eta >= MAX_TIMESTEP)
        return 0;

    int remaining = std::max(1, early_finish_window_this_plan - env->curr_timestep);
    if (eta >= remaining)
        return 0;

    int slack = remaining - eta;
    int bonus = early_finish_base_bonus_this_plan
        + early_finish_slope_bonus_this_plan * slack / remaining;
    return std::min(bonus, early_finish_max_bonus_this_plan);
}

int fulfill_short_task_priority_cost(int internal)
{
    if (!fulfill_short_task_active_this_plan || internal < 0 || internal >= MAX_TIMESTEP)
        return 0;
    int cost = internal * fulfill_short_task_internal_weight_this_plan / 100;
    if (fulfill_short_task_over_weight_this_plan > 0 &&
        internal > fulfill_short_task_over_limit_this_plan)
    {
        cost += (internal - fulfill_short_task_over_limit_this_plan) *
            fulfill_short_task_over_weight_this_plan;
    }
    if (fulfill_short_task_hard_limit_this_plan > 0 &&
        internal > fulfill_short_task_hard_limit_this_plan)
    {
        cost += fulfill_short_task_hard_penalty_this_plan;
    }
    return cost;
}

int load_value(const std::unordered_map<int, int>& load, int id)
{
    auto it = load.find(id);
    return it == load.end() ? 0 : it->second;
}

int load_over_penalty(int load, int free_count, int weight)
{
    if (weight <= 0 || load <= free_count)
        return 0;
    int over = load - free_count;
    return over * over * weight;
}

std::vector<int> shortest_path_cells(SharedEnvironment* env, int source, int target)
{
    std::vector<int> path;
    if (source < 0 || target < 0 ||
        source >= static_cast<int>(env->map.size()) ||
        target >= static_cast<int>(env->map.size()))
        return path;
    std::vector<int> parent(env->map.size(), -1);
    std::deque<int> q;
    parent[source] = source;
    q.push_back(source);
    while (!q.empty() && parent[target] == -1)
    {
        int cur = q.front();
        q.pop_front();
        for (int nxt : graph_neighbors[cur])
        {
            if (parent[nxt] != -1)
                continue;
            parent[nxt] = cur;
            q.push_back(nxt);
            if (nxt == target)
                break;
        }
    }
    if (parent[target] == -1)
        return path;
    for (int cur = target; cur != source; cur = parent[cur])
        path.push_back(cur);
    path.push_back(source);
    std::reverse(path.begin(), path.end());
    return path;
}

int room_id_for_loc(SharedEnvironment* env, int loc)
{
    if (loc < 0 || loc >= static_cast<int>(env->map.size()))
        return -1;
    int row = loc / env->cols;
    int col = loc % env->cols;
    int rr = std::min(room_grid_rows_this_plan - 1,
                      std::max(0, row * room_grid_rows_this_plan / std::max(1, env->rows)));
    int cc = std::min(room_grid_cols_this_plan - 1,
                      std::max(0, col * room_grid_cols_this_plan / std::max(1, env->cols)));
    return rr * room_grid_cols_this_plan + cc;
}

int room_door_key(int a, int b)
{
    if (a < 0 || b < 0 || a == b)
        return -1;
    if (a > b)
        std::swap(a, b);
    return a * 1000 + b;
}

long long room_edge_key(int a, int b)
{
    if (a > b)
        std::swap(a, b);
    return (static_cast<long long>(a) << 32) ^ static_cast<unsigned int>(b);
}

bool room_edges_touch(int a1, int a2, int b1, int b2, int cols)
{
    auto near = [cols](int x, int y) {
        int xr = x / cols;
        int xc = x - xr * cols;
        int yr = y / cols;
        int yc = y - yr * cols;
        return std::abs(xr - yr) + std::abs(xc - yc) <= 1;
    };
    return near(a1, b1) || near(a1, b2) || near(a2, b1) || near(a2, b2);
}

void ensure_room_macro_graph(SharedEnvironment* env)
{
    if (!room_family(env) || !room_macro_graph_active_this_plan)
        return;
    std::pair<int, int> sig{env->rows * 1000 + room_grid_rows_this_plan,
                            env->cols * 1000 + room_grid_cols_this_plan};
    if (room_macro_signature == sig &&
        room_doorways_by_loc.size() == env->map.size())
        return;

    room_macro_signature = sig;
    room_doorways.clear();
    room_doorways_by_loc.assign(env->map.size(), {});
    room_edge_doorway.clear();
    int room_count = room_grid_rows_this_plan * room_grid_cols_this_plan;
    room_graph.assign(room_count, {});

    struct BoundaryEdge
    {
        int a;
        int b;
        int room_a;
        int room_b;
        int pair_key;
    };
    std::vector<BoundaryEdge> edges;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc)
    {
        if (env->map[loc] != 0)
            continue;
        int room = room_id_for_loc(env, loc);
        for (int nxt : graph_neighbors[loc])
        {
            if (loc > nxt || env->map[nxt] != 0)
                continue;
            int nr = room_id_for_loc(env, nxt);
            int key = room_door_key(room, nr);
            if (key < 0)
                continue;
            int a = std::min(room, nr);
            int b = std::max(room, nr);
            edges.push_back({loc, nxt, a, b, key});
        }
    }

    std::vector<int> group_of_edge(edges.size(), -1);
    std::unordered_map<int, int> parallel_count;
    for (int i = 0; i < static_cast<int>(edges.size()); ++i)
    {
        if (group_of_edge[i] != -1)
            continue;
        int gid = static_cast<int>(room_doorways.size());
        DoorwayGroup group;
        group.id = gid;
        group.room_a = edges[i].room_a;
        group.room_b = edges[i].room_b;

        std::deque<int> q;
        q.push_back(i);
        group_of_edge[i] = gid;
        std::unordered_set<int> cells;
        while (!q.empty())
        {
            int cur = q.front();
            q.pop_front();
            cells.insert(edges[cur].a);
            cells.insert(edges[cur].b);
            room_edge_doorway[room_edge_key(edges[cur].a, edges[cur].b)] = gid;
            for (int j = 0; j < static_cast<int>(edges.size()); ++j)
            {
                if (group_of_edge[j] != -1 ||
                    edges[j].pair_key != edges[cur].pair_key)
                    continue;
                if (!room_edges_touch(edges[cur].a, edges[cur].b,
                                      edges[j].a, edges[j].b, env->cols))
                    continue;
                group_of_edge[j] = gid;
                q.push_back(j);
            }
        }

        group.cells.assign(cells.begin(), cells.end());
        std::sort(group.cells.begin(), group.cells.end());
        group.width = std::max(1, static_cast<int>(group.cells.size()) / 2);
        if (!group.cells.empty())
        {
            long long row_sum = 0;
            long long col_sum = 0;
            for (int cell : group.cells)
            {
                row_sum += cell / env->cols;
                col_sum += cell % env->cols;
            }
            int row = static_cast<int>(row_sum / group.cells.size());
            int col = static_cast<int>(col_sum / group.cells.size());
            group.center_cell = row * env->cols + col;
        }
        room_doorways.push_back(group);
        ++parallel_count[edges[i].pair_key];
    }

    for (DoorwayGroup& group : room_doorways)
    {
        int key = room_door_key(group.room_a, group.room_b);
        int alternatives = std::max(1, load_value(parallel_count, key));
        group.capacity = std::max(1, group.width) * alternatives;
        if (group.room_a >= 0 && group.room_a < room_count &&
            group.room_b >= 0 && group.room_b < room_count)
        {
            room_graph[group.room_a].push_back({group.room_b, group.id});
            room_graph[group.room_b].push_back({group.room_a, group.id});
        }
        for (int cell : group.cells)
        {
            if (cell >= 0 && cell < static_cast<int>(room_doorways_by_loc.size()))
                room_doorways_by_loc[cell].push_back(group.id);
        }
    }
}

std::vector<int> room_macro_door_path(SharedEnvironment* env, int source_room, int target_room)
{
    std::vector<int> empty;
    if (!room_macro_graph_active_this_plan || source_room < 0 || target_room < 0 ||
        source_room == target_room)
        return empty;
    ensure_room_macro_graph(env);
    if (source_room >= static_cast<int>(room_graph.size()) ||
        target_room >= static_cast<int>(room_graph.size()))
        return empty;

    auto door_capacity = [](int door) {
        if (door >= 0 && door < static_cast<int>(room_doorways.size()))
            return std::max(1, room_doorways[door].capacity);
        return 1;
    };
    auto door_hard_blocked = [&](int door) {
        if (room_hard_wait_threshold_this_plan > 0 &&
            load_value(room_door_waiting_load, door) >= room_hard_wait_threshold_this_plan)
            return true;
        if (room_hard_current_threshold_this_plan > 0 &&
            load_value(room_door_current_load, door) >= room_hard_current_threshold_this_plan)
            return true;
        return false;
    };
    auto edge_cost = [&](int door) {
        int risk10 =
            10 * load_value(room_door_current_load, door) +
            15 * load_value(room_door_heading_load, door) +
            20 * load_value(room_door_waiting_load, door) +
            20 * load_value(room_door_assigned_load, door);
        int pressure10 = risk10 / door_capacity(door);
        int cost = 10 * std::max(1, room_hop_weight_this_plan) +
            std::min(10 * room_risk_cap_this_plan,
                     room_door_weight_this_plan * pressure10);
        if (room_macro_avoid_blocked_this_plan && door_hard_blocked(door))
            cost += 10 * room_hard_penalty_this_plan;
        return cost;
    };

    std::vector<int> dist(room_graph.size(), MAX_TIMESTEP);
    std::vector<int> parent_room(room_graph.size(), -1);
    std::vector<int> parent_door(room_graph.size(), -1);
    using QueueItem = std::pair<int, int>;
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> pq;
    parent_room[source_room] = source_room;
    dist[source_room] = 0;
    pq.push({0, source_room});
    while (!pq.empty())
    {
        auto [cur_dist, cur] = pq.top();
        pq.pop();
        if (cur_dist != dist[cur])
            continue;
        if (cur == target_room)
            break;
        for (const auto& edge : room_graph[cur])
        {
            int next_room = edge.first;
            int door = edge.second;
            int next_dist = cur_dist + edge_cost(door);
            if (next_dist >= dist[next_room])
                continue;
            dist[next_room] = next_dist;
            parent_room[next_room] = cur;
            parent_door[next_room] = door;
            pq.push({next_dist, next_room});
        }
    }
    if (parent_room[target_room] == -1)
        return empty;
    std::vector<int> doors;
    for (int cur = target_room; cur != source_room; cur = parent_room[cur])
        doors.push_back(parent_door[cur]);
    std::reverse(doors.begin(), doors.end());
    return doors;
}

std::vector<int> room_door_path(SharedEnvironment* env, int source, int target)
{
    std::vector<int> cells = shortest_path_cells(env, source, target);
    std::vector<int> doors;
    int prev_key = -2;
    for (size_t i = 1; i < cells.size(); ++i)
    {
        int key = -1;
        if (room_macro_graph_active_this_plan)
        {
            ensure_room_macro_graph(env);
            auto it = room_edge_doorway.find(room_edge_key(cells[i - 1], cells[i]));
            if (it != room_edge_doorway.end())
                key = it->second;
        }
        else
        {
            int a = room_id_for_loc(env, cells[i - 1]);
            int b = room_id_for_loc(env, cells[i]);
            key = room_door_key(a, b);
        }
        if (key >= 0 && key != prev_key)
        {
            doors.push_back(key);
            prev_key = key;
        }
    }
    return doors;
}

std::vector<int> room_doors_near_loc(SharedEnvironment* env, int loc)
{
    std::vector<int> doors;
    if (loc < 0 || loc >= static_cast<int>(env->map.size()))
        return doors;
    if (room_macro_graph_active_this_plan)
    {
        ensure_room_macro_graph(env);
        if (loc < static_cast<int>(room_doorways_by_loc.size()))
            doors = room_doorways_by_loc[loc];
        std::sort(doors.begin(), doors.end());
        doors.erase(std::unique(doors.begin(), doors.end()), doors.end());
        return doors;
    }
    int room = room_id_for_loc(env, loc);
    for (int nxt : graph_neighbors[loc])
    {
        int key = room_door_key(room, room_id_for_loc(env, nxt));
        if (key >= 0)
            doors.push_back(key);
    }
    std::sort(doors.begin(), doors.end());
    doors.erase(std::unique(doors.begin(), doors.end()), doors.end());
    return doors;
}

void configure_room_doorway(SharedEnvironment* env)
{
    room_doorway_active_this_plan = false;
    room_door_current_load.clear();
    room_door_waiting_load.clear();
    room_door_heading_load.clear();
    room_door_assigned_load.clear();
    if (!room_family(env))
        return;
    if (scheduler_env_int("LORR_ROOM_DOORWAY_AWARE", 1, 0, 1) == 0)
        return;
    room_grid_rows_this_plan = scheduler_env_int("LORR_ROOM_GRID_ROWS", 4, 1, 64);
    room_grid_cols_this_plan = scheduler_env_int("LORR_ROOM_GRID_COLS", 4, 1, 64);
    room_door_weight_this_plan = scheduler_env_int("LORR_ROOM_DOOR_W", 8, 0, 1000000);
    room_hop_weight_this_plan = scheduler_env_int("LORR_ROOM_HOP_W", 4, 0, 1000000);
    room_same_bonus_this_plan = scheduler_env_int("LORR_ROOM_SAME_BONUS", 6, 0, 1000000);
    room_wait_weight_this_plan = scheduler_env_int("LORR_ROOM_WAIT_W", 0, 0, 1000000);
    room_risk_cap_this_plan = scheduler_env_int("LORR_ROOM_RISK_CAP", 100, 0, 1000000);
    room_risk_threshold10_this_plan =
        scheduler_env_int("LORR_ROOM_RISK_THRESHOLD10", 0, 0, 1000000);
    room_recent_weight_this_plan = scheduler_env_int("LORR_ROOM_RECENT_W", 0, 0, 1000000);
    room_recent_wait_decay10_this_plan =
        scheduler_env_int("LORR_ROOM_RECENT_DECAY10", 8, 0, 10);
    room_macro_graph_active_this_plan =
        scheduler_env_int("LORR_ROOM_MACRO_GRAPH", 1, 0, 1) != 0;
    room_hard_wait_threshold_this_plan =
        scheduler_env_int("LORR_ROOM_HARD_WAIT_THRESHOLD", 6, 0, 1000000);
    room_hard_current_threshold_this_plan =
        scheduler_env_int("LORR_ROOM_HARD_CURRENT_THRESHOLD", 8, 0, 1000000);
    room_hard_penalty_this_plan =
        scheduler_env_int("LORR_ROOM_HARD_PENALTY", 1000000, 0, MAX_TIMESTEP);
    room_macro_avoid_blocked_this_plan =
        scheduler_env_int("LORR_ROOM_MACRO_AVOID_BLOCKED", 1, 0, 1) != 0;
    if (room_macro_graph_active_this_plan)
        ensure_room_macro_graph(env);
    room_doorway_active_this_plan = true;
}

void build_room_doorway_loads(SharedEnvironment* env, const std::vector<int>& proposed_schedule)
{
    if (!room_doorway_active_this_plan)
        return;
    room_door_current_load.clear();
    room_door_waiting_load.clear();
    room_door_heading_load.clear();
    room_door_assigned_load.clear();
    room_same_assignments_this_call = 0;
    room_adjacent_assignments_this_call = 0;
    room_cross_assignments_this_call = 0;
    room_hop_sum_this_call = 0;
    room_path_len_sum_this_call = 0;
    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
    {
        int loc = env->curr_states[agent_id].location;
        for (int door : room_doors_near_loc(env, loc))
        {
            ++room_door_current_load[door];
            if (agent_id < static_cast<int>(room_prev_agent_locations.size()) &&
                room_prev_agent_locations[agent_id] == loc &&
                agent_id < static_cast<int>(proposed_schedule.size()) &&
                proposed_schedule[agent_id] >= 0)
            {
                ++room_door_waiting_load[door];
            }
        }
    }
    if (room_recent_weight_this_plan > 0)
    {
        for (auto& item : room_recent_waiting10)
            item.second = item.second * room_recent_wait_decay10_this_plan / 10;
        for (const auto& item : room_door_waiting_load)
            room_recent_waiting10[item.first] += 10 * item.second;
    }
    for (int agent_id = 0;
         agent_id < static_cast<int>(proposed_schedule.size()) &&
         agent_id < static_cast<int>(env->curr_states.size());
         ++agent_id)
    {
        int task_id = proposed_schedule[agent_id];
        if (task_id < 0)
            continue;
        int first = task_first_loc(env, task_id);
        if (first < 0)
            continue;
        for (int door : room_door_path(env, env->curr_states[agent_id].location, first))
            ++room_door_heading_load[door];
    }
}

int room_doorway_cost(SharedEnvironment* env, int agent_id, int task_id, bool exact_path)
{
    if (!room_doorway_active_this_plan ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
        return 0;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return 0;
    int source = env->curr_states[agent_id].location;
    int agent_room = room_id_for_loc(env, source);
    int task_room = room_id_for_loc(env, first);
    int wait = std::max(0, env->curr_timestep - env->task_pool[task_id].t_revealed);
    if (agent_room == task_room)
        return -room_same_bonus_this_plan - room_wait_weight_this_plan * wait / 20;

    std::vector<int> doors;
    if (exact_path)
    {
        doors = room_door_path(env, source, first);
        if (doors.empty() && agent_room != task_room)
            doors = room_macro_door_path(env, agent_room, task_room);
    }
    else
    {
        doors = room_macro_door_path(env, agent_room, task_room);
        if (doors.empty())
        {
            int ar = agent_room / room_grid_cols_this_plan;
            int ac = agent_room % room_grid_cols_this_plan;
            int tr = task_room / room_grid_cols_this_plan;
            int tc = task_room % room_grid_cols_this_plan;
            int hops = std::abs(ar - tr) + std::abs(ac - tc);
            return room_hop_weight_this_plan * hops - room_wait_weight_this_plan * wait / 20;
        }
    }
    int max_pressure10 = 0;
    int max_recent10 = 0;
    bool hard_blocked = false;
    for (int door : doors)
    {
        int risk10 =
            10 * load_value(room_door_current_load, door) +
            15 * load_value(room_door_heading_load, door) +
            20 * load_value(room_door_waiting_load, door) +
            20 * load_value(room_door_assigned_load, door);
        int capacity = 1;
        if (door >= 0 && door < static_cast<int>(room_doorways.size()))
            capacity = std::max(1, room_doorways[door].capacity);
        max_pressure10 = std::max(max_pressure10, risk10 / capacity);
        max_recent10 = std::max(max_recent10, load_value(room_recent_waiting10, door));
        if (room_hard_wait_threshold_this_plan > 0 &&
            load_value(room_door_waiting_load, door) >= room_hard_wait_threshold_this_plan)
            hard_blocked = true;
        if (room_hard_current_threshold_this_plan > 0 &&
            load_value(room_door_current_load, door) >= room_hard_current_threshold_this_plan)
            hard_blocked = true;
    }
    int penalty = room_hop_weight_this_plan * static_cast<int>(doors.size()) -
        room_wait_weight_this_plan * wait / 20;
    if (hard_blocked)
        penalty += room_hard_penalty_this_plan;
    int active_risk10 = max_pressure10;
    if (room_risk_threshold10_this_plan > 0)
    {
        if (max_pressure10 < room_risk_threshold10_this_plan)
            active_risk10 = 0;
        else
            active_risk10 = max_pressure10 - room_risk_threshold10_this_plan + 10;
    }
    penalty += std::min(room_risk_cap_this_plan,
                        room_door_weight_this_plan * active_risk10 / 10);
    penalty += room_recent_weight_this_plan * max_recent10 / 10;
    return penalty;
}

std::string top_room_door_summary(const std::unordered_map<int, int>& values, int limit)
{
    std::vector<std::pair<int, int>> ranked;
    ranked.reserve(values.size());
    for (const auto& item : values)
    {
        if (item.second > 0)
            ranked.push_back(item);
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const auto& a, const auto& b) {
                  if (a.second != b.second)
                      return a.second > b.second;
                  return a.first < b.first;
              });
    std::ostringstream out;
    int count = 0;
    for (const auto& item : ranked)
    {
        if (count++ >= limit)
            break;
        if (count > 1)
            out << '|';
        out << item.first << ':' << item.second;
    }
    return out.str();
}

void room_emit_doorway_stats(SharedEnvironment* env, int tick, const std::string& mode)
{
    const char* path = std::getenv("LORR_ROOM_DOORWAY_STATS_FILE");
    const char* detail_path = std::getenv("LORR_ROOM_DOORWAY_DETAIL_FILE");
    if (!room_doorway_active_this_plan ||
        ((path == nullptr || path[0] == '\0') &&
         (detail_path == nullptr || detail_path[0] == '\0')))
        return;
    int sum_current = 0;
    int sum_heading = 0;
    int sum_waiting = 0;
    int sum_assigned = 0;
    for (const auto& item : room_door_current_load)
        sum_current += item.second;
    for (const auto& item : room_door_heading_load)
        sum_heading += item.second;
    for (const auto& item : room_door_waiting_load)
        sum_waiting += item.second;
    for (const auto& item : room_door_assigned_load)
        sum_assigned += item.second;

    if (path != nullptr && path[0] != '\0')
    {
        std::ofstream out(path, std::ios::app);
        if (out)
        {
            if (!room_door_header_written)
            {
                out << "tick,call,mode,sum_current,sum_heading,sum_waiting,sum_assigned,"
                    << "same_room_assignments,adjacent_room_assignments,cross_room_assignments,"
                    << "room_hop_sum,room_path_len_sum,top_current_doors,top_heading_doors,"
                    << "top_waiting_doors,top_assigned_doors\n";
                room_door_header_written = true;
            }
            out << tick << ','
                << stats.calls << ','
                << mode << ','
                << sum_current << ','
                << sum_heading << ','
                << sum_waiting << ','
                << sum_assigned << ','
                << room_same_assignments_this_call << ','
                << room_adjacent_assignments_this_call << ','
                << room_cross_assignments_this_call << ','
                << room_hop_sum_this_call << ','
                << room_path_len_sum_this_call << ','
                << top_room_door_summary(room_door_current_load, 8) << ','
                << top_room_door_summary(room_door_heading_load, 8) << ','
                << top_room_door_summary(room_door_waiting_load, 8) << ','
                << top_room_door_summary(room_door_assigned_load, 8) << '\n';
        }
    }
    if (detail_path != nullptr && detail_path[0] != '\0')
    {
        std::ofstream out(detail_path, std::ios::app);
        if (!out)
            return;
        if (!room_door_detail_header_written)
        {
            out << "tick,call,door,current,heading,waiting,assigned\n";
            room_door_detail_header_written = true;
        }
        std::unordered_set<int> ids;
        for (const auto& item : room_door_current_load) ids.insert(item.first);
        for (const auto& item : room_door_heading_load) ids.insert(item.first);
        for (const auto& item : room_door_waiting_load) ids.insert(item.first);
        for (const auto& item : room_door_assigned_load) ids.insert(item.first);
        std::vector<int> sorted(ids.begin(), ids.end());
        std::sort(sorted.begin(), sorted.end());
        for (int door : sorted)
        {
            out << tick << ','
                << stats.calls << ','
                << door << ','
                << load_value(room_door_current_load, door) << ','
                << load_value(room_door_heading_load, door) << ','
                << load_value(room_door_waiting_load, door) << ','
                << load_value(room_door_assigned_load, door) << '\n';
        }
    }
}

void add_room_doorway_assignment_load(SharedEnvironment* env, int agent_id, int task_id)
{
    if (!room_doorway_active_this_plan ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
        return;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return;
    int source = env->curr_states[agent_id].location;
    int agent_room = room_id_for_loc(env, source);
    int task_room = room_id_for_loc(env, first);
    int ar = agent_room / room_grid_cols_this_plan;
    int ac = agent_room % room_grid_cols_this_plan;
    int tr = task_room / room_grid_cols_this_plan;
    int tc = task_room % room_grid_cols_this_plan;
    int hops = (agent_room >= 0 && task_room >= 0)
        ? std::abs(ar - tr) + std::abs(ac - tc)
        : 0;
    if (hops == 0)
        ++room_same_assignments_this_call;
    else if (hops == 1)
        ++room_adjacent_assignments_this_call;
    else
        ++room_cross_assignments_this_call;
    room_hop_sum_this_call += hops;
    std::vector<int> path = shortest_path_cells(env, source, first);
    if (!path.empty())
        room_path_len_sum_this_call += static_cast<int>(path.size()) - 1;
    for (int door : room_door_path(env, source, first))
    {
        ++room_door_assigned_load[door];
        ++room_door_heading_load[door];
    }
}

void add_fulfill_heading_load_for_task(SharedEnvironment* env, int task_id, int delta)
{
    if (!fulfill_aisle_congestion_active_this_plan || task_id < 0)
        return;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.is_finished())
        return;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return;
    int aisle = fulfill_target_aisle_id(env, first);
    int region = fulfill_target_region_id(env, first);
    int portal = fulfill_target_portal_id(env, first);
    if (aisle >= 0)
        fulfill_heading_aisle_load[aisle] += delta;
    if (region >= 0)
        fulfill_heading_region_load[region] += delta;
    if (portal >= 0)
        fulfill_heading_portal_load[portal] += delta;
}

void add_fulfill_new_load_for_task(SharedEnvironment* env, int task_id, int delta)
{
    if (!fulfill_aisle_congestion_active_this_plan || task_id < 0)
        return;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return;
    int aisle = fulfill_target_aisle_id(env, first);
    int portal = fulfill_target_portal_id(env, first);
    if (aisle >= 0)
        fulfill_new_aisle_load[aisle] += delta;
    if (portal >= 0)
        fulfill_new_portal_load[portal] += delta;
}

void build_fulfill_heading_loads(SharedEnvironment* env, const std::vector<int>& proposed_schedule)
{
    if (!fulfill_aisle_congestion_active_this_plan)
        return;
    fulfill_heading_aisle_load.clear();
    fulfill_heading_region_load.clear();
    fulfill_heading_portal_load.clear();
    fulfill_new_aisle_load.clear();
    fulfill_new_portal_load.clear();
    for (int task_id : proposed_schedule)
        add_fulfill_heading_load_for_task(env, task_id, 1);
}

int fulfill_aisle_congestion_cost(SharedEnvironment* env, int task_id)
{
    if (!fulfill_aisle_congestion_active_this_plan)
        return 0;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return 0;
    int aisle = fulfill_target_aisle_id(env, first);
    int region = fulfill_target_region_id(env, first);
    int portal = fulfill_target_portal_id(env, first);
    return load_over_penalty(load_value(fulfill_heading_aisle_load, aisle),
                             fulfill_aisle_load_free_this_plan,
                             fulfill_aisle_load_weight_this_plan)
        + load_over_penalty(load_value(fulfill_heading_region_load, region),
                            fulfill_region_load_free_this_plan,
                            fulfill_region_load_weight_this_plan)
        + load_over_penalty(load_value(fulfill_heading_portal_load, portal),
                            fulfill_portal_load_free_this_plan,
                            fulfill_portal_load_weight_this_plan);
}

int fulfill_cross_region_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    if (!fulfill_region_first_active_this_plan ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
        return 0;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return 0;
    int agent_region = fulfill_target_region_id(env, env->curr_states[agent_id].location);
    int task_region = fulfill_target_region_id(env, first);
    int gap = std::abs(agent_region - task_region);
    if (gap <= fulfill_cross_region_free_gap_this_plan)
        return 0;
    return (gap - fulfill_cross_region_free_gap_this_plan) *
        fulfill_cross_region_weight_this_plan;
}

bool fulfill_candidate_over_hard_cap(SharedEnvironment* env, int task_id)
{
    if (!fulfill_aisle_congestion_active_this_plan)
        return false;
    if (stats.calls <= fulfill_hard_cap_skip_calls_this_plan)
        return false;
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return false;
    if (fulfill_aisle_hard_cap_this_plan > 0)
    {
        int aisle = fulfill_target_aisle_id(env, first);
        if (load_value(fulfill_new_aisle_load, aisle) >=
            fulfill_aisle_hard_cap_this_plan)
            return true;
    }
    if (fulfill_portal_hard_cap_this_plan > 0)
    {
        int portal = fulfill_target_portal_id(env, first);
        if (load_value(fulfill_new_portal_load, portal) >=
            fulfill_portal_hard_cap_this_plan)
            return true;
    }
    return false;
}

int approx_cost(SharedEnvironment* env, int agent_id, int task_id)
{
    int first = task_first_loc(env, task_id);
    if (first < 0)
        return MAX_TIMESTEP;
    int to_first = manhattanDistance(env->curr_states[agent_id].location, first, env);
    int internal = manhattan_task_internal(env, task_id);
    int wait = std::max(0, env->curr_timestep - env->task_pool[task_id].t_revealed);
    int eta = to_first + internal;
    return eta - wait / 40 - startup_early_finish_bonus(env, eta)
        + fulfill_short_task_priority_cost(internal)
        + room_doorway_cost(env, agent_id, task_id, false)
        + fulfill_cross_region_cost(env, agent_id, task_id)
        + fulfill_horizontal_bias_cost(env, agent_id, task_id);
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
    int eta = to_first + internal;
    return eta - wait / 40 - startup_early_finish_bonus(env, eta)
        + fulfill_short_task_priority_cost(internal)
        + fulfill_aisle_congestion_cost(env, task_id)
        + fulfill_cross_region_cost(env, agent_id, task_id)
        + fulfill_horizontal_bias_cost(env, agent_id, task_id)
        + room_doorway_cost(env, agent_id, task_id, true)
        + maze_path_congestion_cost(env, agent_id, task_id);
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
            add_room_doorway_assignment_load(env, agent_id, best_task);
            add_maze_path_load_for_assignment(env, agent_id, best_task);
            maze_record_assignment(env, agent_id, best_task, best_cost);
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
        add_room_doorway_assignment_load(env, agent_id, selected_task);
        add_maze_path_load_for_assignment(env, agent_id, selected_task);
        maze_record_assignment(env, agent_id, selected_task, choice.best_cost);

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
        add_room_doorway_assignment_load(env, cand.agent_id, cand.task_id);
        add_maze_path_load_for_assignment(env, cand.agent_id, cand.task_id);
        maze_record_assignment(env, cand.agent_id, cand.task_id, cand.cost);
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
        add_room_doorway_assignment_load(env, cand.agent_id, cand.task_id);
        add_maze_path_load_for_assignment(env, cand.agent_id, cand.task_id);
        maze_record_assignment(env, cand.agent_id, cand.task_id, cand.cost);
    }
}

int bucket_id_for_loc(const SharedEnvironment* env, int loc, int bucket_size, int bucket_cols)
{
    if (loc < 0 || loc >= static_cast<int>(env->map.size()))
        return -1;
    int row = loc / env->cols;
    int col = loc - row * env->cols;
    return (row / bucket_size) * bucket_cols + (col / bucket_size);
}

bool startup_bucket_enabled(SharedEnvironment* env)
{
    int default_call_limit = default_bucket_startup_family(env) ? 3 : 0;
    int call_limit = scheduler_env_int("LORR_STARTUP_BUCKET_CALLS", default_call_limit, 0, 1000000);
    int tick_limit = scheduler_env_int("LORR_STARTUP_BUCKET_TICK_LIMIT", 0, 0, 1000000);
    return (call_limit > 0 && stats.calls <= call_limit) ||
           (tick_limit > 0 && env->curr_timestep < tick_limit);
}

void startup_bucket_direct_claim_plan(SharedEnvironment* env,
                                      std::vector<int>& proposed_schedule,
                                      TimePoint endtime)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    int bucket_size = scheduler_env_int("LORR_STARTUP_BUCKET_SIZE", 16, 4, 128);
    int search_radius = scheduler_env_int("LORR_STARTUP_BUCKET_RADIUS", 1, 0, 8);
    int expand_radius = scheduler_env_int("LORR_STARTUP_BUCKET_EXPAND_RADIUS", 2, 0, 12);
    int top_m = scheduler_env_int("LORR_STARTUP_BUCKET_TOPM", 4, 1, 32);
    int max_tasks_per_agent = scheduler_env_int("LORR_STARTUP_BUCKET_MAX_TASKS", 64, 1, 4096);
    int min_bucket_tasks = scheduler_env_int("LORR_STARTUP_BUCKET_MIN_TASKS", top_m, 1, 4096);

    int bucket_cols = (env->cols + bucket_size - 1) / bucket_size;
    int bucket_rows = (env->rows + bucket_size - 1) / bucket_size;
    int bucket_count = std::max(1, bucket_rows * bucket_cols);
    std::vector<std::vector<int>> bucket_tasks(bucket_count);

    for (int task_id : free_tasks)
    {
        int first = task_first_loc(env, task_id);
        int bucket = bucket_id_for_loc(env, first, bucket_size, bucket_cols);
        if (bucket >= 0 && bucket < bucket_count)
            bucket_tasks[bucket].push_back(task_id);
    }

    for (auto& tasks : bucket_tasks)
        std::sort(tasks.begin(), tasks.end());

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end(), [&](int a, int b) {
        int ba = (a >= 0 && a < static_cast<int>(env->curr_states.size()))
            ? bucket_id_for_loc(env, env->curr_states[a].location, bucket_size, bucket_cols) : -1;
        int bb = (b >= 0 && b < static_cast<int>(env->curr_states.size()))
            ? bucket_id_for_loc(env, env->curr_states[b].location, bucket_size, bucket_cols) : -1;
        if (ba != bb)
            return ba < bb;
        return a < b;
    });

    auto collect_from_radius = [&](int center_bucket,
                                   int radius,
                                   std::vector<int>& collected,
                                   std::unordered_set<int>& seen) {
        if (center_bucket < 0)
            return;
        int center_r = center_bucket / bucket_cols;
        int center_c = center_bucket - center_r * bucket_cols;
        for (int dr = -radius; dr <= radius; ++dr)
        {
            int rr = center_r + dr;
            if (rr < 0 || rr >= bucket_rows)
                continue;
            for (int dc = -radius; dc <= radius; ++dc)
            {
                int cc = center_c + dc;
                if (cc < 0 || cc >= bucket_cols)
                    continue;
                int bucket = rr * bucket_cols + cc;
                for (int task_id : bucket_tasks[bucket])
                {
                    if (static_cast<int>(collected.size()) >= max_tasks_per_agent)
                        return;
                    if (free_tasks.find(task_id) == free_tasks.end())
                        continue;
                    if (seen.insert(task_id).second)
                        collected.push_back(task_id);
                }
            }
        }
    };

    for (int agent_id : agents)
    {
        if (std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents ||
            agent_id >= static_cast<int>(proposed_schedule.size()) ||
            agent_id >= static_cast<int>(env->curr_states.size()) ||
            proposed_schedule[agent_id] != -1 ||
            free_agents.find(agent_id) == free_agents.end())
            continue;

        int agent_loc = env->curr_states[agent_id].location;
        int center_bucket = bucket_id_for_loc(env, agent_loc, bucket_size, bucket_cols);
        std::vector<int> local_tasks;
        local_tasks.reserve(max_tasks_per_agent);
        std::unordered_set<int> seen;
        seen.reserve(max_tasks_per_agent * 2 + 1);

        collect_from_radius(center_bucket, search_radius, local_tasks, seen);
        if (static_cast<int>(local_tasks.size()) < min_bucket_tasks && expand_radius > search_radius)
            collect_from_radius(center_bucket, expand_radius, local_tasks, seen);
        if (local_tasks.empty())
            continue;

        std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
        for (int task_id : local_tasks)
        {
            if (std::chrono::steady_clock::now() >= endtime)
                break;
            if (free_tasks.find(task_id) == free_tasks.end())
                continue;
            ++stats.candidate_pairs;
            int cost = approx_cost(env, agent_id, task_id);
            if (cost >= MAX_TIMESTEP)
                continue;
            if (static_cast<int>(heap.size()) < top_m)
                heap.push({cost, task_id});
            else if (cost < heap.top().approx_cost ||
                     (cost == heap.top().approx_cost && task_id < heap.top().task_id))
            {
                heap.pop();
                heap.push({cost, task_id});
            }
        }

        int best_task = -1;
        int best_cost = MAX_TIMESTEP;
        while (!heap.empty())
        {
            int task_id = heap.top().task_id;
            heap.pop();
            if (free_tasks.find(task_id) == free_tasks.end())
                continue;
            int cost = exact_cost(env, agent_id, task_id, endtime);
            if (cost < best_cost || (cost == best_cost && (best_task == -1 || task_id < best_task)))
            {
                best_cost = cost;
                best_task = task_id;
            }
        }

        if (best_task == -1)
            continue;

        proposed_schedule[agent_id] = best_task;
        ++stats.assignments;
        free_agents.erase(agent_id);
        free_tasks.erase(best_task);
    }
}

void startup_bucket_global_sort_plan(SharedEnvironment* env,
                                     std::vector<int>& proposed_schedule,
                                     TimePoint endtime)
{
    if (free_agents.empty() || free_tasks.empty())
        return;

    int bucket_size = scheduler_env_int("LORR_STARTUP_BUCKET_SIZE", 16, 4, 128);
    int search_radius = scheduler_env_int("LORR_STARTUP_BUCKET_RADIUS", 1, 0, 8);
    int expand_radius = scheduler_env_int("LORR_STARTUP_BUCKET_EXPAND_RADIUS", 2, 0, 12);
    int top_m = scheduler_env_int("LORR_STARTUP_BUCKET_TOPM", 4, 1, 32);
    int max_tasks_per_agent = scheduler_env_int("LORR_STARTUP_BUCKET_MAX_TASKS", 64, 1, 4096);
    int min_bucket_tasks = scheduler_env_int("LORR_STARTUP_BUCKET_MIN_TASKS", top_m, 1, 4096);

    int bucket_cols = (env->cols + bucket_size - 1) / bucket_size;
    int bucket_rows = (env->rows + bucket_size - 1) / bucket_size;
    int bucket_count = std::max(1, bucket_rows * bucket_cols);
    std::vector<std::vector<int>> bucket_tasks(bucket_count);

    for (int task_id : free_tasks)
    {
        int first = task_first_loc(env, task_id);
        int bucket = bucket_id_for_loc(env, first, bucket_size, bucket_cols);
        if (bucket >= 0 && bucket < bucket_count)
            bucket_tasks[bucket].push_back(task_id);
    }

    for (auto& tasks : bucket_tasks)
        std::sort(tasks.begin(), tasks.end());

    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::sort(agents.begin(), agents.end(), [&](int a, int b) {
        int ba = (a >= 0 && a < static_cast<int>(env->curr_states.size()))
            ? bucket_id_for_loc(env, env->curr_states[a].location, bucket_size, bucket_cols) : -1;
        int bb = (b >= 0 && b < static_cast<int>(env->curr_states.size()))
            ? bucket_id_for_loc(env, env->curr_states[b].location, bucket_size, bucket_cols) : -1;
        if (ba != bb)
            return ba < bb;
        return a < b;
    });

    auto collect_from_radius = [&](int center_bucket,
                                   int radius,
                                   std::vector<int>& collected,
                                   std::unordered_set<int>& seen) {
        if (center_bucket < 0)
            return;
        int center_r = center_bucket / bucket_cols;
        int center_c = center_bucket - center_r * bucket_cols;
        for (int dr = -radius; dr <= radius; ++dr)
        {
            int rr = center_r + dr;
            if (rr < 0 || rr >= bucket_rows)
                continue;
            for (int dc = -radius; dc <= radius; ++dc)
            {
                int cc = center_c + dc;
                if (cc < 0 || cc >= bucket_cols)
                    continue;
                int bucket = rr * bucket_cols + cc;
                for (int task_id : bucket_tasks[bucket])
                {
                    if (static_cast<int>(collected.size()) >= max_tasks_per_agent)
                        return;
                    if (free_tasks.find(task_id) == free_tasks.end())
                        continue;
                    if (seen.insert(task_id).second)
                        collected.push_back(task_id);
                }
            }
        }
    };

    std::vector<PairCandidate> candidates;
    candidates.reserve(agents.size() * top_m);

    for (int agent_id : agents)
    {
        if (std::chrono::steady_clock::now() >= endtime)
            break;
        if (agent_id < 0 || agent_id >= env->num_of_agents ||
            agent_id >= static_cast<int>(proposed_schedule.size()) ||
            agent_id >= static_cast<int>(env->curr_states.size()) ||
            proposed_schedule[agent_id] != -1 ||
            free_agents.find(agent_id) == free_agents.end())
            continue;

        int agent_loc = env->curr_states[agent_id].location;
        int center_bucket = bucket_id_for_loc(env, agent_loc, bucket_size, bucket_cols);
        std::vector<int> local_tasks;
        local_tasks.reserve(max_tasks_per_agent);
        std::unordered_set<int> seen;
        seen.reserve(max_tasks_per_agent * 2 + 1);

        collect_from_radius(center_bucket, search_radius, local_tasks, seen);
        if (static_cast<int>(local_tasks.size()) < min_bucket_tasks && expand_radius > search_radius)
            collect_from_radius(center_bucket, expand_radius, local_tasks, seen);
        if (local_tasks.empty())
            continue;

        std::priority_queue<TopCandidate, std::vector<TopCandidate>, MaxTopCandidate> heap;
        for (int task_id : local_tasks)
        {
            if (std::chrono::steady_clock::now() >= endtime)
                break;
            if (free_tasks.find(task_id) == free_tasks.end())
                continue;
            ++stats.candidate_pairs;
            int cost = approx_cost(env, agent_id, task_id);
            if (cost >= MAX_TIMESTEP)
                continue;
            if (static_cast<int>(heap.size()) < top_m)
                heap.push({cost, task_id});
            else if (cost < heap.top().approx_cost ||
                     (cost == heap.top().approx_cost && task_id < heap.top().task_id))
            {
                heap.pop();
                heap.push({cost, task_id});
            }
        }

        while (!heap.empty())
        {
            int task_id = heap.top().task_id;
            heap.pop();
            if (free_tasks.find(task_id) == free_tasks.end())
                continue;
            int cost = exact_cost(env, agent_id, task_id, endtime);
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
        if (fulfill_candidate_over_hard_cap(env, cand.task_id))
            continue;

        proposed_schedule[cand.agent_id] = cand.task_id;
        ++stats.assignments;
        free_agents.erase(cand.agent_id);
        free_tasks.erase(cand.task_id);
        add_fulfill_heading_load_for_task(env, cand.task_id, 1);
        add_fulfill_new_load_for_task(env, cand.task_id, 1);
        add_room_doorway_assignment_load(env, cand.agent_id, cand.task_id);
        add_maze_path_load_for_assignment(env, cand.agent_id, cand.task_id);
        maze_record_assignment(env, cand.agent_id, cand.task_id, cand.cost);
    }

    if (scheduler_env_int("LORR_STARTUP_BUCKET_REFILL_DIRECT", 0, 0, 1) != 0 &&
        !free_agents.empty() && !free_tasks.empty() &&
        std::chrono::steady_clock::now() < endtime)
    {
        startup_bucket_direct_claim_plan(env, proposed_schedule, endtime);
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
    configure_startup_early_finish(env);
    configure_fulfill_short_task_priority(env);
    configure_fulfill_horizontal_bias(env);
    configure_fulfill_aisle_congestion(env);
    configure_fulfill_region_first(env);
    configure_room_doorway(env);
    configure_maze_path_congestion(env);
    if (maze_stats_enabled(env))
    {
        ensure_maze_corridors(env);
        maze_assigned_corridor_load.clear();
    }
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
    build_fulfill_heading_loads(env, proposed_schedule);
    build_room_doorway_loads(env, proposed_schedule);
    build_maze_path_loads(env, proposed_schedule);

    int free_agents_start = static_cast<int>(free_agents.size());
    int free_tasks_start = static_cast<int>(free_tasks.size());
    auto finish_stats = [&](const std::string& mode) {
        long long scheduler_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - call_start).count();
        int tick = effective_tick(env);
        maze_emit_corridor_stats(env, proposed_schedule, tick, mode);
        room_emit_doorway_stats(env, tick, mode);
        if (room_family(env))
        {
            room_prev_agent_locations.resize(env->curr_states.size(), -1);
            for (int agent_id = 0; agent_id < static_cast<int>(env->curr_states.size()); ++agent_id)
                room_prev_agent_locations[agent_id] = env->curr_states[agent_id].location;
        }
        append_scheduler_stats(before,
                               tick,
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

    if (startup_bucket_enabled(env))
    {
        int bucket_global = scheduler_env_int("LORR_STARTUP_BUCKET_GLOBAL",
                                              default_bucket_startup_family(env) ? 1 : 0,
                                              0,
                                              1);
        if (bucket_global != 0)
            startup_bucket_global_sort_plan(env, proposed_schedule, endtime);
        else
            startup_bucket_direct_claim_plan(env, proposed_schedule, endtime);
        prev_schedule = proposed_schedule;
        finish_stats(bucket_global != 0 ? "startup_bucket_global_sort" : "startup_bucket_direct");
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
        if (fulfill_candidate_over_hard_cap(env, cand.task_id))
            continue;

        proposed_schedule[cand.agent_id] = cand.task_id;
        ++stats.assignments;
        free_agents.erase(cand.agent_id);
        free_tasks.erase(cand.task_id);
        add_fulfill_heading_load_for_task(env, cand.task_id, 1);
        add_fulfill_new_load_for_task(env, cand.task_id, 1);
        add_room_doorway_assignment_load(env, cand.agent_id, cand.task_id);
        add_maze_path_load_for_assignment(env, cand.agent_id, cand.task_id);
        maze_record_assignment(env, cand.agent_id, cand.task_id, cand.cost);
    }

    prev_schedule = proposed_schedule;
    finish_stats("topk_pair_sort");
    return;
}
}
