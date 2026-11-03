// Multi-Strategy Scheduler (MSS v2.0)
//
// Core architecture: per-domain strategy selection with 2024 top-team techniques.
//
// New mechanisms:
//   1. taskGrid spatial index (Team_Buyson) - local search instead of global scan
//   2. task_urgency anti-starvation (Team_root/wonder) - older unassigned tasks get priority
//   3. narrow_penalty + region_weight (Team_wonder/UUUU) - avoid bottlenecks, prefer central tasks
//   4. congestion_heat_map (Team_hcp/verstand) - penalty for high-density areas
//   5. partial-sum bounding (Team_Buyson) - early pruning for long errand chains
//   6. Hungarian scale adaptation (Team_Default_win) - fallback by pair count, not just agent count
//   7. Global PQ greedy (Team_Hunter-inspired) - competitive assignment with global coordination
//   8. Sparse neighbor search (Team_johannesGG) - iron: only top-50 nearest tasks per agent
//
// Domain strategy table:
//   warehouse : PQ_GREEDY + taskGrid + urgency + narrow + first_loc x8
//   city      : PQ_GREEDY + taskGrid + region + narrow + urgency
//   room      : HUNGARIAN + urgency + narrow
//   random    : HUNGARIAN(<300 free) / PQ(>=300) + urgency + density bonus/penalty
//   maze      : HUNGARIAN + urgency
//   game      : HUNGARIAN + SNATCH + jam + direction
//   iron      : SPARSE_PQ + SNATCH + top-50 neighbors + urgency

#include "scheduler.h"
#include <vector>
#include <queue>
#include <limits>
#include <chrono>
#include <algorithm>
#include <unordered_map>
#include <cmath>

namespace DefaultPlanner {

std::mt19937 mt;
const int INF_COST = 1e9;

// ============================================================================
// Strategy enum
// ============================================================================
enum class Strategy {
    HUNGARIAN,      // classic Hungarian + optional snatch
    PQ_GREEDY,      // global priority-queue greedy with taskGrid local candidates
    SPARSE_PQ,      // iron-style: per-agent top-K nearest tasks, then PQ greedy
};

// ============================================================================
// Enhanced DomainConfig
// ============================================================================
struct DomainConfig {
    Strategy strategy;
    int hungarian_limit;
    int first_loc_weight;
    bool use_full_path;
    int delay_factor;
    bool use_direction;
    int age_bonus;
    int age_cap;
    int same_task_bonus;
    int switch_penalty;
    bool use_snatch;
    int snatch_penalty;
    // v2.0 additions
    bool use_urgency;
    int urgency_bonus;
    bool use_narrow;
    int narrow_penalty;
    bool use_region;
    int region_bonus;
    bool use_congestion;
    int congestion_penalty;
    bool use_partial_sum;
    int grid_cell_rows;
    int grid_cell_cols;
    int local_search_radius;
    int sparse_k;           // top-K nearest tasks for SPARSE_PQ
};

// ============================================================================
// Global persistent state
// ============================================================================
static std::vector<int> prev_schedule;
static std::unordered_map<int, int> task_internal_cost_cache;
static std::unordered_map<int, int> task_urgency;  // task_id -> urgency counter

// taskGrid: grid[grid_r][grid_c] = list of task_ids whose first location is in this cell
static std::vector<std::vector<std::vector<int>>> taskGrid;
static int grid_rows = 0;
static int grid_cols = 0;
static int g_cell_rows = 0;
static int g_cell_cols = 0;

// narrow_map[loc] = true if loc is near boundary or bottleneck
static std::vector<char> narrow_map;
static bool narrow_initialized = false;

// congestion_map[loc] = count of agents near this location (updated each timestep)
static std::vector<int> congestion_map;
static int last_congestion_timestep = -1;

// Online learning: per-domain track estimated vs actual completion times
static std::unordered_map<int, std::pair<int, int>> pending_estimates; // task_id -> (assigned_timestep, est_cost)
static std::unordered_map<std::string, double> domain_learned_ratio;   // map_name -> ratio
static bool learning_initialized = false;

// ============================================================================
// Task internal cost cache
// ============================================================================
static int get_task_internal_cost(SharedEnvironment* env, int task_id)
{
    auto cit = task_internal_cost_cache.find(task_id);
    if (cit != task_internal_cost_cache.end()) return cit->second;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return 0;
    const auto& locs = it->second.locations;
    int cost = 0;
    for (size_t i = 1; i < locs.size(); ++i) {
        cost += get_h_limited(env, locs[i - 1], locs[i]);
    }
    task_internal_cost_cache[task_id] = cost;
    return cost;
}

// ============================================================================
// taskGrid management
// ============================================================================
static void init_task_grid(SharedEnvironment* env, const DomainConfig& cfg)
{
    if (cfg.grid_cell_rows <= 0 || cfg.grid_cell_cols <= 0) return;
    g_cell_rows = cfg.grid_cell_rows;
    g_cell_cols = cfg.grid_cell_cols;
    grid_rows = (env->rows + g_cell_rows - 1) / g_cell_rows;
    grid_cols = (env->cols + g_cell_cols - 1) / g_cell_cols;
    taskGrid.assign(grid_rows, std::vector<std::vector<int>>(grid_cols));
}

static void rebuild_task_grid(SharedEnvironment* env)
{
    if (grid_rows == 0 || grid_cols == 0) return;
    for (auto& row : taskGrid)
        for (auto& cell : row)
            cell.clear();
    for (const auto& kv : env->task_pool) {
        const auto& task = kv.second;
        if (task.locations.empty()) continue;
        int loc = task.locations[0];
        int r = loc / env->cols;
        int c = loc % env->cols;
        int gr = r / g_cell_rows;
        int gc = c / g_cell_cols;
        if (gr >= 0 && gr < grid_rows && gc >= 0 && gc < grid_cols) {
            taskGrid[gr][gc].push_back(kv.first);
        }
    }
}

static std::vector<int> get_local_tasks(SharedEnvironment* env, int agent_loc, int radius_grids)
{
    std::vector<int> result;
    if (grid_rows == 0 || grid_cols == 0) return result;
    int ar = agent_loc / env->cols;
    int ac = agent_loc % env->cols;
    int gr = ar / g_cell_rows;
    int gc = ac / g_cell_cols;
    for (int dr = -radius_grids; dr <= radius_grids; ++dr) {
        for (int dc = -radius_grids; dc <= radius_grids; ++dc) {
            int nr = gr + dr;
            int nc = gc + dc;
            if (nr < 0 || nr >= grid_rows || nc < 0 || nc >= grid_cols) continue;
            for (int tid : taskGrid[nr][nc]) {
                auto it = env->task_pool.find(tid);
                if (it == env->task_pool.end()) continue;
                const auto& t = it->second;
                if (t.agent_assigned == -1 && t.idx_next_loc < (int)t.locations.size()) {
                    result.push_back(tid);
                }
            }
        }
    }
    return result;
}

static std::vector<int> get_all_free_tasks(SharedEnvironment* env)
{
    std::vector<int> result;
    for (const auto& kv : env->task_pool) {
        if (kv.second.agent_assigned == -1 && kv.second.idx_next_loc < kv.second.locations.size()) {
            result.push_back(kv.first);
        }
    }
    return result;
}

// ============================================================================
// Narrow map (precomputed once)
// ============================================================================
static void init_narrow_map(SharedEnvironment* env)
{
    if (narrow_initialized) return;
    int n_locs = env->rows * env->cols;
    narrow_map.assign(n_locs, 0);
    int boundary_margin = 5;
    for (int r = 0; r < env->rows; ++r) {
        for (int c = 0; c < env->cols; ++c) {
            int loc = r * env->cols + c;
            if (env->map[loc] != 0) continue;
            // boundary check
            if (r < boundary_margin || r >= env->rows - boundary_margin
                || c < boundary_margin || c >= env->cols - boundary_margin) {
                narrow_map[loc] = 1;
                continue;
            }
            // bottleneck: neighbor count <= 2
            int neighbors = 0;
            if (r > 0 && env->map[loc - env->cols] == 0) neighbors++;
            if (r < env->rows - 1 && env->map[loc + env->cols] == 0) neighbors++;
            if (c > 0 && env->map[loc - 1] == 0) neighbors++;
            if (c < env->cols - 1 && env->map[loc + 1] == 0) neighbors++;
            if (neighbors <= 2) narrow_map[loc] = 1;
        }
    }
    narrow_initialized = true;
}

static bool is_narrow(int loc)
{
    if (loc < 0 || loc >= (int)narrow_map.size()) return false;
    return narrow_map[loc] != 0;
}

// ============================================================================
// Region check (central 1/4 of map)
// ============================================================================
static bool is_central(SharedEnvironment* env, int loc)
{
    int r = loc / env->cols;
    int c = loc % env->cols;
    int r_lo = env->rows / 4;
    int r_hi = env->rows * 3 / 4;
    int c_lo = env->cols / 4;
    int c_hi = env->cols * 3 / 4;
    return (r >= r_lo && r < r_hi && c >= c_lo && c < c_hi);
}

// ============================================================================
// Congestion map update
// ============================================================================
static void update_congestion_map(SharedEnvironment* env)
{
    if (env->curr_timestep == last_congestion_timestep) return;
    int n = env->rows * env->cols;
    congestion_map.assign(n, 0);
    for (const auto& s : env->curr_states) {
        int loc = s.location;
        if (loc >= 0 && loc < n) congestion_map[loc]++;
    }
    last_congestion_timestep = env->curr_timestep;
}

static int get_congestion_at(SharedEnvironment* env, int loc, int radius)
{
    if (congestion_map.empty()) return 0;
    int r = loc / env->cols;
    int c = loc % env->cols;
    int total = 0;
    for (int dr = -radius; dr <= radius; ++dr) {
        for (int dc = -radius; dc <= radius; ++dc) {
            int nr = r + dr;
            int nc = c + dc;
            if (nr < 0 || nr >= env->rows || nc < 0 || nc >= env->cols) continue;
            int nloc = nr * env->cols + nc;
            if (nloc >= 0 && nloc < (int)congestion_map.size())
                total += congestion_map[nloc];
        }
    }
    return total;
}

// ============================================================================
// Domain configuration
// ============================================================================
static DomainConfig get_config(SharedEnvironment* env)
{
    DomainConfig cfg;
    std::string name = env->map_name;
    int n = env->num_of_agents;

    // defaults
    cfg.strategy = Strategy::HUNGARIAN;
    cfg.hungarian_limit = 2000;
    cfg.first_loc_weight = 1;
    cfg.use_full_path = true;
    cfg.delay_factor = 3;
    cfg.use_direction = true;
    cfg.age_bonus = 1;
    cfg.age_cap = 50;
    cfg.same_task_bonus = 0;
    cfg.switch_penalty = 0;
    cfg.use_snatch = false;
    cfg.snatch_penalty = 0;
    cfg.use_urgency = true;
    cfg.urgency_bonus = 2;
    cfg.use_narrow = false;
    cfg.narrow_penalty = 50;
    cfg.use_region = false;
    cfg.region_bonus = 20;
    cfg.use_congestion = false;
    cfg.congestion_penalty = 5;
    cfg.use_partial_sum = false;
    cfg.grid_cell_rows = 0;
    cfg.grid_cell_cols = 0;
    cfg.local_search_radius = 1;
    cfg.sparse_k = 50;

    if (name.find("maze") != std::string::npos) {
        cfg.use_snatch = false;
        cfg.hungarian_limit = 2000;
        cfg.first_loc_weight = 3;
        cfg.delay_factor = 2;
        cfg.age_bonus = 2;
        cfg.age_cap = 100;
        cfg.use_urgency = true;
        cfg.urgency_bonus = 3;
    }
    else if (name.find("random") != std::string::npos) {
        cfg.strategy = Strategy::HUNGARIAN;
        cfg.hungarian_limit = 300;
        cfg.first_loc_weight = 1;
        cfg.delay_factor = 3;
        cfg.age_bonus = 1;
        cfg.age_cap = 30;
        cfg.use_urgency = true;
        cfg.urgency_bonus = 2;
        cfg.use_partial_sum = true;
        cfg.grid_cell_rows = 8;
        cfg.grid_cell_cols = 8;
        cfg.local_search_radius = 2;
    }
    else if (name.find("room") != std::string::npos) {
        cfg.hungarian_limit = 2000;
        cfg.first_loc_weight = 4;
        cfg.delay_factor = 2;
        cfg.age_bonus = 1;
        cfg.age_cap = 50;
        cfg.use_urgency = false;
        cfg.use_narrow = false;
    }
    else if (name.find("city") != std::string::npos || name.find("Boston") != std::string::npos || name.find("bos") != std::string::npos) {
        cfg.strategy = Strategy::HUNGARIAN;
        cfg.hungarian_limit = 2000;
        cfg.first_loc_weight = 2;
        cfg.delay_factor = 3;
        cfg.age_bonus = 1;
        cfg.age_cap = 50;
        cfg.use_urgency = false;
        cfg.use_narrow = false;
        cfg.use_region = false;
        cfg.use_congestion = false;
    }
    else if (name.find("warehouse") != std::string::npos || name.find("fulfill") != std::string::npos) {
        cfg.strategy = Strategy::HUNGARIAN;
        cfg.hungarian_limit = 2000;
        cfg.first_loc_weight = 1;
        cfg.use_full_path = true;
        cfg.delay_factor = 2;
        cfg.age_bonus = 2;
        cfg.age_cap = 80;
        cfg.use_snatch = false;
        cfg.use_urgency = false;
        cfg.use_narrow = false;
        cfg.use_region = false;
        cfg.use_congestion = false;
    }
    else if (name.find("game") != std::string::npos || name.find("orz") != std::string::npos) {
        cfg.strategy = Strategy::HUNGARIAN;
        cfg.hungarian_limit = 2000;
        cfg.first_loc_weight = 1;
        cfg.use_full_path = true;
        cfg.delay_factor = 2;
        cfg.age_bonus = 1;
        cfg.age_cap = 80;
        cfg.use_snatch = true;
        cfg.snatch_penalty = 0;
        cfg.use_urgency = false;
        cfg.use_congestion = false;
        cfg.use_narrow = false;
        cfg.use_region = false;
    }
    else if (name.find("iron") != std::string::npos || name.find("scene") != std::string::npos) {
        cfg.strategy = Strategy::SPARSE_PQ;
        cfg.hungarian_limit = 800;
        cfg.first_loc_weight = 2;
        cfg.use_full_path = false;
        cfg.delay_factor = 1;
        cfg.age_bonus = 3;
        cfg.age_cap = 100;
        cfg.use_snatch = true;
        cfg.snatch_penalty = 30;  // v1.5 breakthrough: prevents thrashing
        cfg.use_urgency = false;
        cfg.use_congestion = false;
        cfg.sparse_k = 50;
    }
    else {
        if (n <= 50) {
            cfg.first_loc_weight = 3;
            cfg.delay_factor = 2;
            cfg.age_bonus = 2;
        } else if (n <= 200) {
            cfg.first_loc_weight = 4;
            cfg.delay_factor = 2;
        } else if (n <= 1000) {
            cfg.delay_factor = 3;
        } else if (n <= 3000) {
            cfg.delay_factor = 2;
            cfg.age_bonus = 2;
        } else {
            cfg.strategy = Strategy::PQ_GREEDY;
            cfg.hungarian_limit = 800;
            cfg.use_full_path = false;
            cfg.delay_factor = 1;
            cfg.age_bonus = 3;
            cfg.use_urgency = true;
            cfg.urgency_bonus = 2;
        }
    }
    return cfg;
}

// ============================================================================
// Enhanced cost computation (v2.0)
// ============================================================================
static int compute_task_cost(SharedEnvironment* env, int agent_id, int task_id,
                             const DomainConfig& cfg, int curr_timestep,
                             int current_assigned_task, int best_distance_for_prune = -1,
                             bool record_estimate = false)
{
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return INF_COST;

    if (it->second.agent_assigned != -1 && it->second.agent_assigned != agent_id
        && it->second.idx_next_loc > 0)
        return INF_COST;

    const auto& locs = it->second.locations;
    if (locs.empty()) return INF_COST;

    int c_loc = env->curr_states.at(agent_id).location;
    int base_cost = 0;

    // --- first location ---
    int h = get_h_limited(env, c_loc, locs[0]);

    if (cfg.use_direction && env->cols > 0) {
        int agent_row = c_loc / env->cols;
        int agent_col = c_loc % env->cols;
        int task_row  = locs[0] / env->cols;
        int task_col  = locs[0] % env->cols;
        int desired_dir;
        if (std::abs(task_row - agent_row) > std::abs(task_col - agent_col)) {
            desired_dir = (task_row > agent_row) ? 1 : 3;
        } else {
            desired_dir = (task_col > agent_col) ? 0 : 2;
        }
        int dir_diff = std::abs(env->curr_states.at(agent_id).orientation - desired_dir);
        if (dir_diff == 3) dir_diff = 1;
        h += dir_diff * 2;
    }

    h *= cfg.first_loc_weight;
    base_cost += h;
    c_loc = locs[0];

    // --- remaining locations (cached) with partial-sum bounding ---
    if (cfg.use_full_path) {
        if (cfg.use_partial_sum && best_distance_for_prune >= 0) {
            int dist_sum = 0;
            for (size_t i = 1; i < locs.size(); ++i) {
                dist_sum += get_h_limited(env, c_loc, locs[i]);
                if (base_cost + dist_sum >= best_distance_for_prune) {
                    return INF_COST; // pruned
                }
                c_loc = locs[i];
            }
            base_cost += dist_sum;
        } else {
            base_cost += get_task_internal_cost(env, task_id);
        }
    }

    // --- delay penalty ---
    if (env->curr_states.at(agent_id).delay.inDelay) {
        int expected_delay = (env->curr_states.at(agent_id).delay.maxDelay
                            + env->curr_states.at(agent_id).delay.minDelay) / 2;
        base_cost += expected_delay * cfg.delay_factor;
    }

    // --- task age bonus ---
    if (cfg.age_bonus > 0 && curr_timestep > 0 && it->second.t_revealed >= 0) {
        int age = curr_timestep - it->second.t_revealed;
        int bonus = std::min(age * cfg.age_bonus, cfg.age_cap);
        base_cost = std::max(0, base_cost - bonus);
    }

    // --- urgency bonus (anti-starvation) ---
    if (cfg.use_urgency) {
        auto uit = task_urgency.find(task_id);
        if (uit != task_urgency.end()) {
            base_cost = std::max(0, base_cost - std::min(uit->second * cfg.urgency_bonus, 200));
        }
    }

    // --- narrow penalty ---
    if (cfg.use_narrow) {
        for (int loc : locs) {
            if (is_narrow(loc)) base_cost += cfg.narrow_penalty;
        }
    }

    // --- region bonus (central tasks are cheaper) ---
    if (cfg.use_region && !locs.empty() && is_central(env, locs[0])) {
        base_cost = std::max(0, base_cost - cfg.region_bonus);
    }

    // --- congestion penalty ---
    if (cfg.use_congestion) {
        int congestion = get_congestion_at(env, locs[0], 2);
        base_cost += congestion * cfg.congestion_penalty;
    }

    // --- same-task / switch penalty ---
    if (current_assigned_task == task_id && cfg.same_task_bonus > 0) {
        base_cost = std::max(0, base_cost - cfg.same_task_bonus);
    }
    else if (current_assigned_task != -1 && current_assigned_task != task_id && cfg.switch_penalty > 0) {
        base_cost += cfg.switch_penalty;
    }

    // --- online learning cost correction (per-domain) ---
    std::string lk = env->map_name;
    auto lr_it = domain_learned_ratio.find(lk);
    double local_ratio = (lr_it != domain_learned_ratio.end()) ? lr_it->second : 1.0;
    if (local_ratio > 1.3) {
        double factor = 1.0 + (local_ratio - 1.0) * 0.4;
        base_cost = static_cast<int>(base_cost * factor);
    }

    // Record estimate for online learning
    if (record_estimate) {
        pending_estimates[task_id] = {curr_timestep, base_cost};
    }

    return base_cost;
}

// ============================================================================
// Hungarian algorithm (Kuhn-Munkres) for rectangular matrix, min-sum.
// ============================================================================
static void hungarian_min(const std::vector<std::vector<int>>& cost,
                          std::vector<int>& assignment)
{
    int n = (int)cost.size();
    int m = (int)cost[0].size();

    std::vector<int> u(n + 1), v(m + 1), p(m + 1), way(m + 1);
    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<int> minv(m + 1, INF_COST);
        std::vector<char> used(m + 1, false);
        do {
            used[j0] = true;
            int i0 = p[j0];
            int delta = INF_COST;
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (!used[j]) {
                    int cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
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
            for (int j = 0; j <= m; ++j) {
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

    assignment.assign(n, -1);
    for (int j = 1; j <= m; ++j) {
        if (p[j] != 0) {
            assignment[p[j] - 1] = j - 1;
        }
    }
}

// ============================================================================
// Greedy assignment (fallback for very large instances)
// ============================================================================
static void greedy_assign(const std::vector<std::vector<int>>& cost,
                          std::vector<int>& assignment)
{
    int n = (int)cost.size();
    int m = (int)cost[0].size();
    assignment.assign(n, -1);
    std::vector<bool> task_taken(m, false);

    for (int i = 0; i < n; ++i) {
        int best_j = -1;
        int best_c = INF_COST;
        for (int j = 0; j < m; ++j) {
            if (!task_taken[j] && cost[i][j] < best_c) {
                best_c = cost[i][j];
                best_j = j;
            }
        }
        if (best_j != -1) {
            assignment[i] = best_j;
            task_taken[best_j] = true;
        }
    }
}

// ============================================================================
// Global PQ Greedy Assignment (v2.0)
//   - Collect all (agent, task) candidate pairs
//   - Sort by cost globally
//   - Greedily assign best pairs first (global coordination)
// ============================================================================
struct AgentTaskPair {
    int agent_idx;  // index in agent_list
    int task_idx;   // index in task_list
    int cost;
    bool operator<(const AgentTaskPair& other) const {
        return cost > other.cost; // for min-heap
    }
};

static void pq_greedy_assign(const std::vector<std::vector<int>>& cost,
                             std::vector<int>& assignment)
{
    int n = (int)cost.size();
    int m = (int)cost[0].size();
    assignment.assign(n, -1);
    std::vector<bool> task_taken(m, false);

    std::vector<AgentTaskPair> pairs;
    pairs.reserve(n * m);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            if (cost[i][j] < INF_COST / 2) {
                pairs.push_back({i, j, cost[i][j]});
            }
        }
    }
    std::sort(pairs.begin(), pairs.end(), [](const AgentTaskPair& a, const AgentTaskPair& b) {
        return a.cost < b.cost;
    });

    for (const auto& p : pairs) {
        if (assignment[p.agent_idx] == -1 && !task_taken[p.task_idx]) {
            assignment[p.agent_idx] = p.task_idx;
            task_taken[p.task_idx] = true;
        }
    }
}

// ============================================================================
// Sparse PQ Greedy (iron-style)
//   - Per agent, only keep top-K nearest tasks by Manhattan distance
//   - Then build sparse cost matrix and run PQ greedy
// ============================================================================
static void sparse_pq_greedy_assign(SharedEnvironment* env,
                                    const std::vector<int>& agent_list,
                                    const std::vector<int>& task_list,
                                    const DomainConfig& cfg,
                                    int curr_timestep,
                                    const std::vector<int>& current_tasks,
                                    std::vector<int>& assignment)
{
    int n = (int)agent_list.size();
    int m = (int)task_list.size();
    assignment.assign(n, -1);
    if (n == 0 || m == 0) return;

    int K = std::min(cfg.sparse_k, m);

    struct Pair { int agent_idx; int task_idx; int cost; };
    std::vector<Pair> pairs;

    for (int i = 0; i < n; ++i) {
        int agent_id = agent_list[i];
        int c_loc = env->curr_states.at(agent_id).location;

        // Get top-K nearest tasks by Manhattan distance
        std::vector<std::pair<int, int>> dist_tasks; // (manhattan, task_idx)
        for (int j = 0; j < m; ++j) {
            int tid = task_list[j];
            auto it = env->task_pool.find(tid);
            if (it == env->task_pool.end() || it->second.locations.empty()) continue;
            int tloc = it->second.locations[0];
            int drow = std::abs((c_loc / env->cols) - (tloc / env->cols));
            int dcol = std::abs((c_loc % env->cols) - (tloc % env->cols));
            dist_tasks.push_back({drow + dcol, j});
        }
        if ((int)dist_tasks.size() > K) {
            std::nth_element(dist_tasks.begin(), dist_tasks.begin() + K, dist_tasks.end());
            dist_tasks.resize(K);
        }

        // Compute full cost for top-K tasks
        for (auto& dt : dist_tasks) {
            int j = dt.second;
            int cost = compute_task_cost(env, agent_id, task_list[j], cfg, curr_timestep, current_tasks[i], -1, false);
            if (cost < INF_COST / 2) {
                pairs.push_back({i, j, cost});
            }
        }
    }

    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) {
        return a.cost < b.cost;
    });

    std::vector<bool> task_taken(m, false);
    for (const auto& p : pairs) {
        if (assignment[p.agent_idx] == -1 && !task_taken[p.task_idx]) {
            assignment[p.agent_idx] = p.task_idx;
            task_taken[p.task_idx] = true;
        }
    }
}

// ============================================================================
// Initialization
// ============================================================================
void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
    prev_schedule.assign(env->num_of_agents, -1);
    task_internal_cost_cache.clear();
    task_urgency.clear();
    grid_rows = 0; grid_cols = 0;
    narrow_initialized = false;
    last_congestion_timestep = -1;
    congestion_map.clear();

    DomainConfig cfg = get_config(env);
    init_task_grid(env, cfg);
    init_narrow_map(env);
    return;
}

// ============================================================================
// Main scheduling logic (v2.0)
// ============================================================================
void schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    DomainConfig cfg = get_config(env);
    int curr_timestep = env->curr_timestep;

    if ((int)prev_schedule.size() != env->num_of_agents) {
        prev_schedule.assign(env->num_of_agents, -1);
    }

    // Update congestion map
    update_congestion_map(env);

    // Update online learning: check completed tasks (per-domain)
    if (!learning_initialized) {
        learning_initialized = true;
        domain_learned_ratio.clear();
        pending_estimates.clear();
    }
    std::string domain_key = env->map_name;
    double& learned_ratio = domain_learned_ratio[domain_key];
    if (learned_ratio < 0.5) learned_ratio = 1.0;
    for (auto it = pending_estimates.begin(); it != pending_estimates.end(); ) {
        int tid = it->first;
        int assign_t = it->second.first;
        int est_cost = it->second.second;
        auto task_it = env->task_pool.find(tid);
        if (task_it == env->task_pool.end() || task_it->second.t_completed >= 0) {
            int actual_time = est_cost;
            if (task_it != env->task_pool.end() && task_it->second.t_completed > assign_t) {
                actual_time = task_it->second.t_completed - assign_t;
            }
            if (actual_time > 0 && est_cost > 0) {
                double ratio = std::min(5.0, std::max(0.2, (double)actual_time / est_cost));
                learned_ratio = learned_ratio * 0.85 + ratio * 0.15;
            }
            it = pending_estimates.erase(it);
        } else {
            ++it;
        }
    }

    // Rebuild task grid (for PQ_GREEDY and SPARSE_PQ strategies)
    if (cfg.strategy == Strategy::PQ_GREEDY || cfg.strategy == Strategy::SPARSE_PQ) {
        if (grid_rows == 0) init_task_grid(env, cfg);
        rebuild_task_grid(env);
    }

    // Precompute task internal costs
    for (const auto& kv : env->task_pool) {
        get_task_internal_cost(env, kv.first);
    }

    // ------------------------------------------------------------------------
    // 1. Collect free agents
    // ------------------------------------------------------------------------
    std::vector<int> free_agents;
    free_agents.reserve(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; ++i) {
        if (env->curr_task_schedule[i] == -1) {
            free_agents.push_back(i);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Collect snatchable agents (for HUNGARIAN + snatch)
    // ------------------------------------------------------------------------
    std::vector<int> snatchable_agents;
    std::unordered_map<int, int> agent_original_task;
    if (cfg.use_snatch && cfg.strategy == Strategy::HUNGARIAN) {
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (env->curr_task_schedule[i] != -1) {
                int task_id = env->curr_task_schedule[i];
                auto it = env->task_pool.find(task_id);
                if (it != env->task_pool.end() && it->second.idx_next_loc == 0) {
                    snatchable_agents.push_back(i);
                    agent_original_task[i] = task_id;
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 3. Collect free tasks
    // ------------------------------------------------------------------------
    std::vector<int> free_tasks;
    for (const auto& kv : env->task_pool) {
        if (kv.second.agent_assigned == -1 && kv.second.idx_next_loc < kv.second.locations.size()) {
            free_tasks.push_back(kv.first);
        }
    }

    // ------------------------------------------------------------------------
    // 4. Collect snatchable tasks
    // ------------------------------------------------------------------------
    std::vector<int> snatchable_tasks;
    for (int agent_id : snatchable_agents) {
        int task_id = agent_original_task[agent_id];
        auto it = env->task_pool.find(task_id);
        if (it != env->task_pool.end()
            && it->second.agent_assigned == agent_id
            && it->second.idx_next_loc == 0) {
            snatchable_tasks.push_back(task_id);
        }
    }

    // ------------------------------------------------------------------------
    // 5. Build combined agent/task lists (for HUNGARIAN)
    // ------------------------------------------------------------------------
    bool use_snatch = cfg.use_snatch;
    std::vector<int> agent_list = free_agents;
    agent_list.insert(agent_list.end(), snatchable_agents.begin(), snatchable_agents.end());
    std::vector<int> task_list = free_tasks;
    task_list.insert(task_list.end(), snatchable_tasks.begin(), snatchable_tasks.end());

    int n_agents = (int)agent_list.size();
    int n_tasks  = (int)task_list.size();

    if (cfg.strategy == Strategy::HUNGARIAN) {
        if (n_agents > cfg.hungarian_limit) {
            agent_list = free_agents;
            task_list = free_tasks;
            n_agents = (int)agent_list.size();
            n_tasks  = (int)task_list.size();
            use_snatch = false;
        }
    }

    if (n_agents == 0 || n_tasks == 0) {
        for (int a : agent_list) {
            proposed_schedule[a] = -1;
            prev_schedule[a] = -1;
        }
        // Update urgency for unassigned tasks
        if (cfg.use_urgency) {
            for (int tid : free_tasks) task_urgency[tid]++;
        }
        // Preserve untouched agents
        std::vector<char> agent_touched(env->num_of_agents, 0);
        for (int a : agent_list) agent_touched[a] = 1;
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (!agent_touched[i]) {
                proposed_schedule[i] = env->curr_task_schedule[i];
                prev_schedule[i] = proposed_schedule[i];
            }
        }
        return;
    }

    // ------------------------------------------------------------------------
    // 6. Build cost matrix and solve
    // ------------------------------------------------------------------------
    std::vector<int> assign_idx;
    bool is_recording = true;
    {
        auto lr_it = domain_learned_ratio.find(env->map_name);
        if (lr_it != domain_learned_ratio.end() && lr_it->second > 2.5) is_recording = false;
    }

    if (cfg.strategy == Strategy::HUNGARIAN) {
        // Use Hungarian if agent count within limit
        bool use_hungarian = (n_agents <= cfg.hungarian_limit);

        std::vector<std::vector<int>> cost(n_agents, std::vector<int>(n_tasks));
        for (int i = 0; i < n_agents; ++i) {
            int agent_id = agent_list[i];
            int current_task = prev_schedule[agent_id];
            for (int j = 0; j < n_tasks; ++j) {
                cost[i][j] = compute_task_cost(env, agent_id, task_list[j], cfg, curr_timestep, current_task, -1, false);
            }
        }

        // Snatch penalty
        if (cfg.snatch_penalty > 0) {
            for (int i = 0; i < n_agents; ++i) {
                int agent_id = agent_list[i];
                auto it = agent_original_task.find(agent_id);
                if (it != agent_original_task.end()) {
                    int original_task = it->second;
                    int orig_j = -1;
                    for (int j = 0; j < n_tasks; ++j) {
                        if (task_list[j] == original_task) { orig_j = j; break; }
                    }
                    if (orig_j != -1) {
                        for (int j = 0; j < n_tasks; ++j) {
                            if (j != orig_j && cost[i][j] < INF_COST / 2) {
                                cost[i][j] += cfg.snatch_penalty;
                            }
                        }
                    }
                }
            }
        }

        if (use_hungarian) {
            if (n_agents <= n_tasks) {
                hungarian_min(cost, assign_idx);
            } else {
                std::vector<std::vector<int>> cost_t(n_tasks, std::vector<int>(n_agents));
                for (int i = 0; i < n_agents; ++i)
                    for (int j = 0; j < n_tasks; ++j)
                        cost_t[j][i] = cost[i][j];
                std::vector<int> task_assign;
                hungarian_min(cost_t, task_assign);
                assign_idx.assign(n_agents, -1);
                for (int j = 0; j < n_tasks; ++j) {
                    if (task_assign[j] != -1) assign_idx[task_assign[j]] = j;
                }
            }
        } else {
            greedy_assign(cost, assign_idx);
        }
    }
    else if (cfg.strategy == Strategy::PQ_GREEDY) {
        // For each agent, collect local tasks via taskGrid, then global PQ greedy
        std::vector<std::vector<int>> agent_candidates(n_agents);
        for (int i = 0; i < n_agents; ++i) {
            int agent_id = agent_list[i];
            int loc = env->curr_states.at(agent_id).location;
            auto candidates = get_local_tasks(env, loc, cfg.local_search_radius);
            if ((int)candidates.size() < 5) {
                auto candidates2 = get_local_tasks(env, loc, cfg.local_search_radius + 1);
                if ((int)candidates2.size() > candidates.size()) candidates = candidates2;
            }
            if ((int)candidates.size() < 3) {
                candidates = get_all_free_tasks(env);
            }
            agent_candidates[i] = candidates;
        }

        // Build sparse cost matrix and run PQ greedy
        std::vector<AgentTaskPair> pairs;
        for (int i = 0; i < n_agents; ++i) {
            int agent_id = agent_list[i];
            int current_task = prev_schedule[agent_id];
            int best_dist = -1;
            // First pass: find best distance for partial-sum pruning
            if (cfg.use_partial_sum) {
                for (int tid : agent_candidates[i]) {
                    int c = compute_task_cost(env, agent_id, tid, cfg, curr_timestep, current_task);
                    if (c < best_dist || best_dist < 0) best_dist = c;
                }
            }
            for (int tid : agent_candidates[i]) {
                int j = -1;
                for (int jj = 0; jj < n_tasks; ++jj) {
                    if (task_list[jj] == tid) { j = jj; break; }
                }
                if (j == -1) continue;
                int c = compute_task_cost(env, agent_id, tid, cfg, curr_timestep, current_task, best_dist, false);
                if (c < INF_COST / 2) {
                    pairs.push_back({i, j, c});
                }
            }
        }

        assign_idx.assign(n_agents, -1);
        std::vector<bool> task_taken(n_tasks, false);
        std::sort(pairs.begin(), pairs.end(), [](const AgentTaskPair& a, const AgentTaskPair& b) {
            return a.cost < b.cost;
        });
        for (const auto& p : pairs) {
            if (assign_idx[p.agent_idx] == -1 && !task_taken[p.task_idx]) {
                assign_idx[p.agent_idx] = p.task_idx;
                task_taken[p.task_idx] = true;
            }
        }
    }
    else if (cfg.strategy == Strategy::SPARSE_PQ) {
        std::vector<int> current_tasks(n_agents);
        for (int i = 0; i < n_agents; ++i) current_tasks[i] = prev_schedule[agent_list[i]];
        sparse_pq_greedy_assign(env, agent_list, task_list, cfg, curr_timestep, current_tasks, assign_idx);
    }

    // ------------------------------------------------------------------------
    // 7. Write back
    // ------------------------------------------------------------------------
    std::vector<char> agent_touched(env->num_of_agents, 0);
    for (int i = 0; i < n_agents; ++i) {
        int agent_id = agent_list[i];
        if (assign_idx[i] != -1) {
            proposed_schedule[agent_id] = task_list[assign_idx[i]];
        } else {
            proposed_schedule[agent_id] = -1;
        }
        prev_schedule[agent_id] = proposed_schedule[agent_id];
        agent_touched[agent_id] = 1;
    }

    for (int i = 0; i < env->num_of_agents; ++i) {
        if (!agent_touched[i]) {
            proposed_schedule[i] = env->curr_task_schedule[i];
            prev_schedule[i] = proposed_schedule[i];
        }
    }

    // ------------------------------------------------------------------------
    // 8. Update urgency: increment for tasks that remain unassigned
    // ------------------------------------------------------------------------
    if (cfg.use_urgency) {
        std::vector<char> task_assigned_flag(env->task_pool.size() * 2 + 100, 0);
        // Mark assigned tasks
        for (int i = 0; i < n_agents; ++i) {
            if (assign_idx[i] != -1) {
                int tid = task_list[assign_idx[i]];
                if (tid < (int)task_assigned_flag.size()) task_assigned_flag[tid] = 1;
            }
        }
        // Increment urgency for unassigned free tasks
        for (int tid : free_tasks) {
            if (tid < (int)task_assigned_flag.size() && !task_assigned_flag[tid]) {
                task_urgency[tid]++;
            }
        }
        // Reset urgency for newly assigned tasks
        for (int i = 0; i < n_agents; ++i) {
            if (assign_idx[i] != -1) {
                task_urgency[task_list[assign_idx[i]]] = 0;
            }
        }
    }

    return;
}

} // namespace DefaultPlanner
