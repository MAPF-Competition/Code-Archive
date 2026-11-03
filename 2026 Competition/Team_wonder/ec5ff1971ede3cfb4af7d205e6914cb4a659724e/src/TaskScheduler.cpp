#include "TaskScheduler.h"
#include "PrecomputedHeuristicTable.h"
#include "scheduler.h"
#include "const.h"
#include "heuristics.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <limits>
#include <queue>
#include <set>
#include <vector>

std::mt19937 mt;
extern void sigint_handler(int) __attribute__((weak));
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;
bool is_start = true;
std::set<int> assigned_agents;
int maximum_number_of_planned_agents = 1500;

int TaskScheduler::computeDynamicRadius(int num_free_agents, int num_free_tasks) {
    if (num_free_agents == 0) return BASE_RADIUS;

    double density_ratio = static_cast<double>(num_free_tasks) / static_cast<double>(num_free_agents);

    int dynamic_radius;

    if (density_ratio < DENSITY_LOW_THRESHOLD) {
        // 低密度场景：扩大子图范围以寻求更优全局匹配
        double scale = 1.0 + log(1.0 / std::max(density_ratio, 0.1));
        dynamic_radius = static_cast<int>(BASE_RADIUS * scale);
    } else if (density_ratio > DENSITY_HIGH_THRESHOLD) {
        // 高密度场景：缩小范围以加速计算并减少冲突
        double scale = 1.0 / (1.0 + log(1.0 + density_ratio));
        dynamic_radius = static_cast<int>(BASE_RADIUS * scale);
    } else {
        // 中等密度：使用基础半径
        dynamic_radius = BASE_RADIUS;
    }

    // 限制在[MIN_RADIUS, MAX_RADIUS]范围内
    return std::max(MIN_RADIUS, std::min(MAX_RADIUS, dynamic_radius));
}

int TaskScheduler::computeMakespanHelper(int agent_id, int task_id) {
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    const auto& task = env->task_pool[task_id];
    for (int loc : task.locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

int TaskScheduler::hungarianMinMatch(const std::vector<std::vector<int>>& cost,
    std::vector<int>& assignment) {
    int n = cost.size();
    int m = cost[0].size();
    assignment.assign(n, -1);

    if (n == 0 || m == 0) return 0;
    if (n > m) return 0;

    std::vector<int> u(n+1), v(m+1), p(m+1), way(m+1);

    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<int> minv(m+1, std::numeric_limits<int>::max());
        std::vector<bool> used(m+1, false);

        do {
            used[j0] = true;
            int i0 = p[j0];
            int delta = std::numeric_limits<int>::max();
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (!used[j]) {
                    int cur = cost[i0-1][j-1] - u[i0] - v[j];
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

    for (int j = 1; j <= m; ++j) {
        if (p[j] > 0 && p[j] <= n) {
            assignment[p[j]-1] = j-1;
        }
    }

    return -v[0];
}

std::unordered_map<int, int> task_assignments;
std::unordered_map<int, int> location_congestion; // 文件1：非r图拥堵追踪

namespace {

constexpr int kReclaimSafetyMarginTicks = 1;
constexpr int kGameReclaimSafetyMarginTicks = 4;
constexpr int K_BEST_TASKS = 5;

[[noreturn]] void terminate_via_sigint_handler()
{
    if (sigint_handler) {
        sigint_handler(SIGINT);
    }

    // Some targets (for example python_interface_test) do not link driver.cpp,
    // so there is no strong sigint_handler definition available. Fall back to
    // raising SIGINT directly to preserve the "terminate on signal" behavior.
    std::raise(SIGINT);
    std::_Exit(128 + SIGINT);
}

int scheduler_distance(SharedEnvironment* env, int source, int target)
{
    if (PrecomputedHeuristicTable::available()) {
        return PrecomputedHeuristicTable::get_distance(source, target);
    }
    return DefaultPlanner::get_h(env, source, target);
}

int task_path_cost(SharedEnvironment* env, int agent_loc, const Task& task)
{
    if (task.locations.empty()) {
        return 0;
    }

    int total_dist = scheduler_distance(env, agent_loc, task.locations[0]);
    int current_loc = task.locations[0];
    for (size_t i = 1; i < task.locations.size(); ++i) {
        total_dist += scheduler_distance(env, current_loc, task.locations[i]);
        current_loc = task.locations[i];
    }
    return total_dist;
}

int optimistic_ticks_to_first_loc(SharedEnvironment* env, int agent_id, const Task& task)
{
    if (task.locations.empty() || agent_id < 0 || agent_id >= static_cast<int>(env->system_states.size())) {
        return std::numeric_limits<int>::max();
    }

    const State& state = env->system_states.at(agent_id);
    int optimistic_loc = state.location;
    int remaining_ticks = 0;

    if (state.counter.count > 0 && state.current_action != Action::NA) {
        remaining_ticks = std::max(0, state.counter.maxCount - state.counter.count);
        if (state.current_action == Action::FW) {
            const int moves[4] = {1, env->cols, -1, -env->cols};
            optimistic_loc += moves[state.orientation];
        }
    }

    const int dist = scheduler_distance(env, optimistic_loc, task.locations[0]);
    return remaining_ticks + dist * env->max_counter;
}

bool can_reclaim_task(SharedEnvironment* env, int agent_id, const Task& task)
{
    if (task.idx_next_loc != 0 || task.locations.empty() || task.agent_assigned != agent_id) {
        return false;
    }

    if (agent_id < 0 || agent_id >= static_cast<int>(env->curr_task_schedule.size()) ||
        env->curr_task_schedule[agent_id] != task.task_id) {
        return false;
    }

    const int action_time = std::max(1, env->action_time);
    int horizon_ticks = (env->min_planner_communication_time + action_time - 1) / action_time;
    horizon_ticks += kReclaimSafetyMarginTicks;

    return optimistic_ticks_to_first_loc(env, agent_id, task) > horizon_ticks;
}

bool can_reclaim_game_task(SharedEnvironment* env, int agent_id, const Task& task)
{
    if (task.idx_next_loc != 0 || task.locations.empty() || task.agent_assigned != agent_id) {
        return false;
    }

    if (agent_id < 0 || agent_id >= static_cast<int>(env->curr_task_schedule.size()) ||
        env->curr_task_schedule[agent_id] != task.task_id) {
        return false;
    }

    const int action_time = std::max(1, env->action_time);
    const int communication_ticks =
        (env->min_planner_communication_time + action_time - 1) / action_time;
    const int timeout_buffer_ticks = std::max(communication_ticks, 2 * env->max_counter);
    const int horizon_ticks =
        communication_ticks + timeout_buffer_ticks + kGameReclaimSafetyMarginTicks;

    return optimistic_ticks_to_first_loc(env, agent_id, task) > horizon_ticks;
}

void reset_proposed_schedule_to_current(SharedEnvironment* env, std::vector<int>& proposed_schedule)
{
    proposed_schedule = env->curr_task_schedule;
}

void rebuild_scheduler_state(SharedEnvironment* env, std::vector<int>& proposed_schedule)
{
    free_agents.clear();
    free_tasks.clear();
    task_assignments.clear();

    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_task_schedule.size()); ++agent_id) {
        if (env->curr_task_schedule[agent_id] == -1) {
            free_agents.insert(agent_id);
            proposed_schedule[agent_id] = -1;
        }
    }

    for (const auto& [task_id, task] : env->task_pool) {
        if (task.agent_assigned == -1) {
            free_tasks.insert(task_id);
        } else {
            task_assignments[task_id] = task.agent_assigned;
        }
    }
}

void reclaim_safe_tasks(SharedEnvironment* env, std::vector<int>& proposed_schedule)
{
    for (auto it = task_assignments.begin(); it != task_assignments.end(); ) {
        const int task_id = it->first;
        const int agent_id = it->second;
        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) {
            it = task_assignments.erase(it);
            continue;
        }

        if (can_reclaim_task(env, agent_id, task_it->second)) {
            free_tasks.insert(task_id);
            free_agents.insert(agent_id);
            proposed_schedule[agent_id] = -1;
            it = task_assignments.erase(it);
        } else {
            ++it;
        }
    }
}

void reclaim_game_safe_tasks(SharedEnvironment* env, std::vector<int>& proposed_schedule)
{
    for (auto it = task_assignments.begin(); it != task_assignments.end(); ) {
        const int task_id = it->first;
        const int agent_id = it->second;
        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) {
            it = task_assignments.erase(it);
            continue;
        }

        if (can_reclaim_game_task(env, agent_id, task_it->second)) {
            free_tasks.insert(task_id);
            free_agents.insert(agent_id);
            proposed_schedule[agent_id] = -1;
            it = task_assignments.erase(it);
        } else {
            ++it;
        }
    }
}

}  // namespace

// ─── 匈牙利算法 ──────────────────────────────────────────────────────────────
class HungarianAlgorithm {
public:
    double Solve(std::vector<std::vector<double>>& cost_matrix, std::vector<int>& assignment) {
        int n = cost_matrix.size();
        if (n == 0) return 0.0;
        int m = cost_matrix[0].size();
        if (m == 0) return 0.0;

        bool transpose = n > m;
        if (transpose) {
            std::swap(n, m);
            std::vector<std::vector<double>> temp(m, std::vector<double>(n));
            for (int i = 0; i < m; ++i)
                for (int j = 0; j < n; ++j)
                    temp[i][j] = cost_matrix[j][i];
            cost_matrix.swap(temp);
        }

        std::vector<double> u(n+1, 0), v(m+1, 0);
        std::vector<int> p(m+1, 0), way(m+1, 0);

        for (int i = 1; i <= n; ++i) {
            p[0] = i;
            int j0 = 0;
            std::vector<double> minv(m+1, std::numeric_limits<double>::max());
            std::vector<bool> used(m+1, false);
            do {
                used[j0] = true;
                int i0 = p[j0];
                double delta = std::numeric_limits<double>::max();
                int j1 = 0;
                for (int j = 1; j <= m; ++j) {
                    if (!used[j]) {
                        double cur = cost_matrix[i0-1][j-1] - u[i0] - v[j];
                        if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
                        if (minv[j] < delta) { delta = minv[j]; j1 = j; }
                    }
                }
                for (int j = 0; j <= m; ++j) {
                    if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                    else          { minv[j] -= delta; }
                }
                j0 = j1;
            } while (p[j0] != 0);
            do {
                int j1 = way[j0];
                p[j0] = p[j1];
                j0 = j1;
            } while (j0 != 0);
        }

        assignment.assign(n, -1);
        for (int j = 1; j <= m; ++j)
            if (p[j] != 0) assignment[p[j]-1] = j-1;

        if (transpose) {
            std::vector<int> tmp(m, -1);
            for (int i = 0; i < n; ++i)
                if (assignment[i] != -1) tmp[assignment[i]] = i;
            assignment.swap(tmp);
        }
        return -v[0];
    }
};

// ─── initialize ──────────────────────────────────────────────────────────────
void TaskScheduler::initialize(int preprocess_time_limit)
{
    if (env->map_name[0] == 's') {
        int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        free_agents.clear();
        free_tasks.clear();
        DefaultPlanner::schedule_initialize(limit, env);
        return;
    }

    if (!env->map_name.empty() && env->map_name[0] == 'r') {
        int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        free_agents.clear();
        free_tasks.clear();
        clusters.clear();
        task_to_cluster.clear();
        last_clustered_free_tasks_count = 0;
        rng.seed(42);
        DefaultPlanner::schedule_initialize(limit, env);
        return;
    }

    if ( env->map_name[0] == 'w') {
        int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        free_agents.clear();
        free_tasks.clear();
        initQuadTree();
        DefaultPlanner::schedule_initialize(limit, env);
        return;
    }

    // Game map ('o') initialization with spatial hash grid
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    free_agents.clear();
    free_tasks.clear();
    DefaultPlanner::schedule_initialize(limit, env);
    DefaultPlanner::init_heuristics(env);
    
    is_start = true;
    assigned_agents.clear();
    
    // Initialize spatial hash grid based on map size
    if (env->rows > 0 && env->cols > 0) {
        spatial_grid_size = std::max(8, std::min(32, static_cast<int>(std::sqrt(env->rows * env->cols) / 20)));
        spatial_rows = (env->rows + spatial_grid_size - 1) / spatial_grid_size;
        spatial_cols = (env->cols + spatial_grid_size - 1) / spatial_grid_size;
    } else {
        spatial_grid_size = 16;
        spatial_rows = 1;
        spatial_cols = 1;
    }
    
    cache_hits = 0;
    cache_misses = 0;
}

// Get spatial hash cell index for a given location
int TaskScheduler::get_spatial_hash_cell(int location) const {
    int row = location / env->cols;
    int col = location % env->cols;
    int grid_row = row / spatial_grid_size;
    int grid_col = col / spatial_grid_size;
    return grid_row * spatial_cols + grid_col;
}

// Build spatial hash for all free tasks
void TaskScheduler::build_spatial_hash() {
    clear_spatial_hash();
    
    for (int t_id : free_tasks) {
        auto it = env->task_pool.find(t_id);
        if (it == env->task_pool.end()) continue;
        
        const auto& task = it->second;
        if (task.locations.empty()) continue;
        
        // Insert first errand location into spatial hash
        int loc = task.locations.front();
        int cell = get_spatial_hash_cell(loc);
        spatial_grid[cell].push_back(t_id);
        
        // Also insert the last location for better coverage
        if (task.locations.size() > 1) {
            int last_loc = task.locations.back();
            int last_cell = get_spatial_hash_cell(last_loc);
            if (last_cell != cell) {
                spatial_grid[last_cell].push_back(t_id);
            }
        }
    }
}

// Clear spatial hash
void TaskScheduler::clear_spatial_hash() {
    spatial_grid.clear();
    task_to_cells.clear();
}

// Get cached heuristic value or compute and cache it
int TaskScheduler::get_heuristic_cached(int source, int target) {
    auto src_it = heuristic_cache.find(source);
    if (src_it != heuristic_cache.end()) {
        auto tgt_it = src_it->second.find(target);
        if (tgt_it != src_it->second.end()) {
            cache_hits++;
            return tgt_it->second;
        }
    }
    
    cache_misses++;
    int h = DefaultPlanner::get_h(env, source, target);
    
    // Add to cache with size limit
    if (heuristic_cache.size() < static_cast<size_t>(HEURISTIC_CACHE_SIZE / 10)) {
        heuristic_cache[source][target] = h;
    }
    
    return h;
}

// Get candidate tasks from nearby spatial hash cells
std::vector<int> TaskScheduler::get_nearby_task_candidates(int agent_loc, int search_radius) {
    std::vector<int> candidates;
    std::unordered_set<int> seen;
    
    int agent_cell = get_spatial_hash_cell(agent_loc);
    int agent_row = agent_cell / spatial_cols;
    int agent_col = agent_cell % spatial_cols;
    
    // Search in expanding rings around the agent
    for (int r = -search_radius; r <= search_radius; r++) {
        for (int c = -search_radius; c <= search_radius; c++) {
            int grid_row = agent_row + r;
            int grid_col = agent_col + c;
            
            if (grid_row < 0 || grid_row >= spatial_rows || 
                grid_col < 0 || grid_col >= spatial_cols) {
                continue;
            }
            
            int cell = grid_row * spatial_cols + grid_col;
            auto cell_it = spatial_grid.find(cell);
            if (cell_it != spatial_grid.end()) {
                for (int t_id : cell_it->second) {
                    if (seen.insert(t_id).second) {
                        candidates.push_back(t_id);
                    }
                }
            }
        }
    }
    
    return candidates;
}

// ─── schedule_plan ───────────────────────────────────────────────────────────
void TaskScheduler::schedule_game_with_reclaim(int time_limit, std::vector<int>& proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Build spatial hash for fast task lookup
    build_spatial_hash();
    
    // Collect free agents and agents with initial tasks
    std::vector<int> free_agents_vec;
    std::set<int> agents_with_initial_task;
    
    if (is_start) {
        for (int i = 0; i < env->num_of_agents; ++i) {
            if (env->curr_task_schedule[i] == -1) {
                if (free_agents.find(i) != free_agents.end()) {
                    free_agents_vec.push_back(i);
                }
            } else if (env->task_pool.count(env->curr_task_schedule[i]) && 
                       env->task_pool[env->curr_task_schedule[i]].idx_next_loc == 0) {
                agents_with_initial_task.insert(i);
            }
        }
    } else {
        for (int i : assigned_agents) {
            if (env->curr_task_schedule[i] == -1) {
                if (free_agents.find(i) != free_agents.end()) {
                    free_agents_vec.push_back(i);
                }
            } else if (env->task_pool.count(env->curr_task_schedule[i]) && 
                       env->task_pool[env->curr_task_schedule[i]].idx_next_loc == 0) {
                agents_with_initial_task.insert(i);
            }
        }
    }
    
    // Collect free tasks
    std::vector<int> free_tasks_vec;
    for (const auto& task : env->task_pool) {
        if (task.second.agent_assigned == -1 && free_tasks.find(task.first) != free_tasks.end()) {
            free_tasks_vec.push_back(task.first);
        }
    }
    
    // Compute location assignment statistics
    std::unordered_map<int, int> location_assignment_count;
    std::unordered_map<int, int> location_available_count;
    int max_location_reps = 0;
    
    for (auto& task : env->task_pool) {
        int location = task.second.get_next_loc();
        if (task.second.idx_next_loc == 0) {
            location_available_count[location]++;
            max_location_reps = std::max(max_location_reps, location_available_count[location]);
        }
        if (task.second.agent_assigned != -1) {
            location_assignment_count[location]++;
        }
    }
    
    // Organize free tasks by location
    std::unordered_map<int, std::vector<std::pair<int, int>>> location_to_tasks;
    int min_task_cost = INT_MAX;
    
    for (int task_id : free_tasks_vec) {
        const Task& task = env->task_pool[task_id];
        int location = task.locations[0];
        int cost = 0;
        for (size_t i = 0; i + 1 < task.locations.size(); ++i) {
            cost += DefaultPlanner::get_h(env, task.locations[i], task.locations[i+1]);
        }
        location_to_tasks[location].push_back({cost, task_id});
        min_task_cost = std::min(min_task_cost, cost);
    }
    
    for (auto& entry : location_to_tasks) {
        std::sort(entry.second.begin(), entry.second.end());
    }
    
    // Build candidate task location list with repetition limits
    std::vector<std::pair<int, int>> task_candidates; // (location, adjusted_cost)
    const int LIMIT = 7;
    int cost_divisor = (free_agents_vec.size() < 40) ? 5 : 20;
    
    for (auto& entry : location_to_tasks) {
        int location = entry.first;
        int allowed = LIMIT - location_assignment_count[location];
        for (int i = 0; i < std::min((int)entry.second.size(), std::max(0, allowed)); ++i) {
            int adjusted_cost = (entry.second[i].first - min_task_cost) / cost_divisor;
            task_candidates.push_back({location, adjusted_cost});
        }
    }
    
    // If not enough candidates, set all costs to 0
    if (task_candidates.size() < 1.2 * std::min(maximum_number_of_planned_agents, (int)free_agents_vec.size())) {
        for (auto& tc : task_candidates) {
            tc.second = 0;
        }
    }
    
    // Collect agent locations
    std::vector<int> agent_locations;
    for (int agent : free_agents_vec) {
        agent_locations.push_back(env->curr_states.at(agent).location);
    }
    
    // Greedy assignment
    std::vector<bool> task_used(task_candidates.size(), false);
    
    for (size_t i = 0; i < free_agents_vec.size(); ++i) {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime) {
            break;
        }
        
        int agent = free_agents_vec[i];
        int agent_loc = agent_locations[i];
        int best_task_idx = -1;
        int best_cost = INT_MAX;
        
        for (size_t j = 0; j < task_candidates.size(); ++j) {
            if (task_used[j]) continue;
            
            int task_loc = task_candidates[j].first;
            int dist = get_heuristic_cached(agent_loc, task_loc);
            int total_cost = dist + task_candidates[j].second;
            
            if (total_cost < best_cost) {
                best_cost = total_cost;
                best_task_idx = j;
            }
        }
        
        if (best_task_idx != -1) {
            task_used[best_task_idx] = true;
            int location = task_candidates[best_task_idx].first;
            
            // Find actual task at this location
            auto& tasks_at_loc = location_to_tasks[location];
            int assigned_task = -1;
            for (auto& [cost, task_id] : tasks_at_loc) {
                if (free_tasks.find(task_id) != free_tasks.end()) {
                    assigned_task = task_id;
                    break;
                }
            }
            
            if (assigned_task != -1) {
                if (is_start) {
                    if ((int)assigned_agents.size() < maximum_number_of_planned_agents) {
                        assigned_agents.insert(agent);
                        proposed_schedule[agent] = assigned_task;
                        free_tasks.erase(assigned_task);
                        free_agents.erase(agent);
                    } else {
                        proposed_schedule[agent] = -1;
                    }
                } else {
                    proposed_schedule[agent] = assigned_task;
                    free_tasks.erase(assigned_task);
                    free_agents.erase(agent);
                }
            } else {
                proposed_schedule[agent] = -1;
            }
        } else {
            proposed_schedule[agent] = -1;
        }
    }
    
    // Unassigned agents
    for (int agent : free_agents_vec) {
        if (free_agents.find(agent) != free_agents.end()) {
            proposed_schedule[agent] = -1;
        }
    }
    
    if ((int)assigned_agents.size() == maximum_number_of_planned_agents) {
        is_start = false;
    }
    
    // Periodically clear cache to prevent unbounded growth
    if (cache_misses > 10000) {
        heuristic_cache.clear();
        cache_hits = 0;
        cache_misses = 0;
    }
    
    return;
}

void TaskScheduler::schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    rebuild_scheduler_state(env, proposed_schedule);

    // ════════════════════════════════════════════════════════════════════════
    // 分支 1：r 图  ——  来自文件2（r 图满分）
    // ════════════════════════════════════════════════════════════════════════
    if (env->map_name[0] == 'm') {
        const int CELL_SIZE_R = 2;

        if (free_agents.size() < 300 ) {
            // 仅回收在下一次 schedule 生效前不可能 open 首个 errand 的任务
            reclaim_safe_tasks(env, proposed_schedule);

            std::vector<int> agents(free_agents.begin(), free_agents.end());
            std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
            int num_agents = agents.size(), num_tasks = tasks.size();

            if (num_agents == 0 || num_tasks == 0) {
                for (int aid : free_agents) proposed_schedule[aid] = -1;
                return;
            }

            std::vector<std::vector<double>> cost_matrix(num_agents, std::vector<double>(num_tasks, 0.0));

            for (int i = 0; i < num_agents; ++i) {
                if (std::chrono::steady_clock::now() > endtime) break;
                int agent_id = agents[i];
                for (int j = 0; j < num_tasks; ++j) {
                    if (std::chrono::steady_clock::now() > endtime) break;
                    int task_id = tasks[j];
                    if (!env->task_pool.count(task_id)) continue;

                    const Task& task = env->task_pool.at(task_id);
                    int agent_loc = env->curr_states.at(agent_id).location;

                    // 文件2：起点距离权重 ×6，双端密度惩罚
                    double total_dist = scheduler_distance(env, agent_loc, task.locations[0]) * 6;
                    int current_loc = agent_loc;
                    int path_dist = 0;
                    for (const auto& step : task.locations) {
                        path_dist += scheduler_distance(env, current_loc, step);
                        current_loc = step;
                    }
                    total_dist += path_dist;

                    int start_loc = task.locations[0];
                    int end_loc   = task.locations[task.locations.size() - 1];
                    int grid_x  = (start_loc / env->cols) / CELL_SIZE_R;
                    int grid_y  = (start_loc % env->cols) / CELL_SIZE_R;
                    int egrid_x = (end_loc   / env->cols) / CELL_SIZE_R;
                    int egrid_y = (end_loc   % env->cols) / CELL_SIZE_R;

                    int density_penalty = 0, density_penaltyend = 0;
                    for (const auto& other : env->task_pool) {
                        if (other.first == task_id) continue;
                        int os = other.second.locations[0];
                        int ox = (os / env->cols) / CELL_SIZE_R;
                        int oy = (os % env->cols) / CELL_SIZE_R;
                        if (abs(ox - grid_x)  <= 1 && abs(oy - grid_y)  <= 1) density_penalty++;
                        if (abs(ox - egrid_x) <= 1 && abs(oy - egrid_y) <= 1) density_penaltyend++;
                    }

                    double score = -(0.9 * total_dist - 0.1 * density_penalty + 0.2 * density_penaltyend);
                    cost_matrix[i][j] = -score;
                }
            }

            HungarianAlgorithm hungarian;
            std::vector<int> assignment;
            hungarian.Solve(cost_matrix, assignment);

            for (int i = 0; i < num_agents; ++i) {
                if (assignment[i] != -1 && assignment[i] < num_tasks) {
                    int agent_id = agents[i], task_id = tasks[assignment[i]];
                    if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                        task_assignments[task_id] = agent_id;
                        proposed_schedule[agent_id] = task_id;
                        free_agents.erase(agent_id);
                        free_tasks.erase(task_id);
                    }
                }
            }
            for (int aid : free_agents) proposed_schedule[aid] = -1;

        } else {
            // r 图大规模：优先队列，权重 ×6
            using TaskAssignment = std::tuple<int, int, int>;
            std::priority_queue<TaskAssignment, std::vector<TaskAssignment>, std::greater<>> assignment_queue;

            for (int agent_id : free_agents) {
                for (int task_id : free_tasks) {
                    if (std::chrono::steady_clock::now() > endtime) break;
                    int dist = task_path_cost(env, env->curr_states.at(agent_id).location,
                                              env->task_pool[task_id]) + 5 * scheduler_distance(
                                                  env,
                                                  env->curr_states.at(agent_id).location,
                                                  env->task_pool[task_id].locations[0]);
                    assignment_queue.emplace(dist, agent_id, task_id);
                }
            }
            while (!assignment_queue.empty() && std::chrono::steady_clock::now() <= endtime) {
                auto [makespan, agent_id, task_id] = assignment_queue.top();
                assignment_queue.pop();
                if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                    task_assignments[task_id] = agent_id;
                    proposed_schedule[agent_id] = task_id;
                    free_agents.erase(agent_id);
                    free_tasks.erase(task_id);
                }
            }
            for (int aid : free_agents) proposed_schedule[aid] = -1;
        }
        return;
    }

    // ════════════════════════════════════════════════════════════════════════
    // 分支 2：大图
    // ════════════════════════════════════════════════════════════════════════
    if (free_agents.size() < 110) {
        // sigmoid 动态权重
        const double congestion_penalty = 0.1;
        const size_t num_free_agents = free_agents.size();
        const size_t num_free_tasks  = free_tasks.size();
        const double ratio     = num_free_tasks > 0 ? (double)num_free_agents / num_free_tasks : 1.0;
        const double midpoint  = 1.0, steepness = 5.0;
        const double alpha     = 1.0 / (1.0 + exp(-steepness * (ratio - midpoint)));
        const double weight_dist    = 0.5 * (1.0 - alpha);
        const double weight_cluster = 0.2 * alpha;

        using TaskAssignment = std::tuple<double, int, int>;
        std::priority_queue<TaskAssignment> assignment_queue;
        int count = 0;

        for (int agent_id : free_agents) {
            if (std::chrono::steady_clock::now() > endtime) break;
            for (int task_id : free_tasks) {
                if (count % 20 == 0 && std::chrono::steady_clock::now() > endtime) break;
                if (!env->task_pool.count(task_id)) continue;

                const Task& task = env->task_pool.at(task_id);
                int agent_loc = env->curr_states.at(agent_id).location;

                // 起点距离权重 ×10（文件1）
                double total_dist = scheduler_distance(env, agent_loc, task.locations[0]) * 10;
                agent_loc = task.locations[0];
                for (size_t i = 1; i < task.locations.size(); i++) {
                    total_dist += scheduler_distance(env, agent_loc, task.locations[i]);
                    agent_loc = task.locations[i];
                }

                int current_loc = env->curr_states.at(agent_id).location;
                total_dist += congestion_penalty * location_congestion[current_loc];
                for (const auto& loc : task.locations)
                    total_dist += congestion_penalty * location_congestion[loc];

                double cluster_factor = 0;
                int cluster_count = 0;
                for (const auto& other : env->task_pool) {
                    if (other.first == task_id) continue;
                    double min_dist = std::numeric_limits<double>::max();
                    for (const auto& loc1 : task.locations) {
                        double d = scheduler_distance(env, loc1, other.second.locations[0]);
                        if (d < min_dist) min_dist = d;
                    }
                    cluster_factor += min_dist;
                    cluster_count++;
                }
                cluster_factor = cluster_count > 0 ? cluster_factor / cluster_count : 0;

                double score = -(weight_dist * total_dist - weight_cluster * cluster_factor);
                assignment_queue.emplace(score, agent_id, task_id);
                count++;
            }
        }

        while (!assignment_queue.empty()) {
            auto [score, agent_id, task_id] = assignment_queue.top();
            assignment_queue.pop();
            if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                task_assignments[task_id] = agent_id;
                proposed_schedule[agent_id] = task_id;
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
                int current_loc = env->curr_states[agent_id].location;
                location_congestion[current_loc]++;
                for (const auto& loc : env->task_pool[task_id].locations)
                    location_congestion[loc]++;
            }
        }
        for (int aid : free_agents) proposed_schedule[aid] = -1;

    } else if (free_agents.size() < 1000) {
        // 中等规模：优先队列，权重 ×8（文件1）
        using TaskAssignment = std::tuple<int, int, int>;
        std::priority_queue<TaskAssignment, std::vector<TaskAssignment>, std::greater<>> assignment_queue;

        for (int agent_id : free_agents) {
            for (int task_id : free_tasks) {
                if (std::chrono::steady_clock::now() > endtime) break;
                int dist = task_path_cost(env, env->curr_states.at(agent_id).location,
                                          env->task_pool[task_id]) + 7 * scheduler_distance(
                                              env,
                                              env->curr_states.at(agent_id).location,
                                              env->task_pool[task_id].locations[0]);
                assignment_queue.emplace(dist, agent_id, task_id);
            }
        }
        while (!assignment_queue.empty() && std::chrono::steady_clock::now() <= endtime) {
            auto [makespan, agent_id, task_id] = assignment_queue.top();
            assignment_queue.pop();
            if (free_agents.count(agent_id) && free_tasks.count(task_id)) {
                task_assignments[task_id] = agent_id;
                proposed_schedule[agent_id] = task_id;
                free_agents.erase(agent_id);
                free_tasks.erase(task_id);
            }
        }
        for (int aid : free_agents) proposed_schedule[aid] = -1;

    } else {
        // 超大规模：逐代理贪心（文件1）
        auto it = free_agents.begin();
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;
            int i = *it;

            int min_task_i = -1, min_task_makespan = INT_MAX, count = 0;
            for (int t_id : free_tasks) {
                if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) break;
                int dist = task_path_cost(env, env->curr_states.at(i).location, env->task_pool[t_id]) +
                           7 * scheduler_distance(env, env->curr_states.at(i).location,
                                                  env->task_pool[t_id].locations[0]);
                if (dist < min_task_makespan) { min_task_i = t_id; min_task_makespan = dist; }
                count++;
            }
            if (min_task_i != -1) {
                task_assignments[min_task_i] = i;
                proposed_schedule[i] = min_task_i;
                it = free_agents.erase(it);
                free_tasks.erase(min_task_i);
            } else { proposed_schedule[i] = -1; ++it; }
        }
    }
}

// ─── plan ─────────────────────────────────────────────────────────────────────
void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    // if (env->map_name[0] != 'o') {
    //       terminate_via_sigint_handler();
    // }
    if (env->map_name[0] == 'o') {
        schedule_game_with_reclaim(time_limit, proposed_schedule);
        return;
    }
    if (env->map_name[0] == 's') {
        int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

        free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
        free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

        int dynamic_radius = computeDynamicRadius(free_agents.size(), free_tasks.size());
        int extended_radius = dynamic_radius * 2;

        while (!free_agents.empty()) {
            if (std::chrono::steady_clock::now() > endtime) {
                break;
            }

            int seed_agent = *free_agents.begin();
            int seed_loc = env->curr_states[seed_agent].location;

            std::vector<int> cluster_agents;
            std::vector<int> cluster_tasks;

            cluster_agents.push_back(seed_agent);

            std::vector<std::pair<int, int>> task_distances;
            task_distances.reserve(free_tasks.size());
            for (int t_id : free_tasks) {
                int d = DefaultPlanner::get_h(env, seed_loc, env->task_pool[t_id].locations.front());
                task_distances.push_back({d, t_id});
            }
            std::sort(task_distances.begin(), task_distances.end());

            std::unordered_set<int> candidate_task_set;
            int max_candidate_tasks = std::min(static_cast<int>(task_distances.size()), MAX_CLUSTER_TASKS + 5);
            for (int i = 0; i < max_candidate_tasks; ++i) {
                candidate_task_set.insert(task_distances[i].second);
            }

            for (int other_agent : free_agents) {
                if (cluster_agents.size() >= static_cast<size_t>(MAX_CLUSTER_AGENTS)) break;
                if (other_agent == seed_agent) continue;

                int other_loc = env->curr_states[other_agent].location;
                bool is_near = false;

                for (int t_id : candidate_task_set) {
                    int d = DefaultPlanner::get_h(env, other_loc, env->task_pool[t_id].locations.front());
                    if (d < dynamic_radius) {
                        is_near = true;
                        break;
                    }
                    if (t_id % 10 == 0 && std::chrono::steady_clock::now() > endtime) {
                        is_near = false;
                        break;
                    }
                }

                if (is_near) {
                    cluster_agents.push_back(other_agent);
                }
            }

            for (int t_id : free_tasks) {
                if (cluster_tasks.size() >= static_cast<size_t>(MAX_CLUSTER_TASKS)) break;

                int min_dist_to_cluster = std::numeric_limits<int>::max();
                for (int a_id : cluster_agents) {
                    int d = DefaultPlanner::get_h(env, env->curr_states[a_id].location,
                        env->task_pool[t_id].locations.front());
                    min_dist_to_cluster = std::min(min_dist_to_cluster, d);
                    if (min_dist_to_cluster < dynamic_radius) break;
                }

                if (min_dist_to_cluster < extended_radius) {
                    cluster_tasks.push_back(t_id);
                }
            }

            if (cluster_agents.size() <= 1 || cluster_tasks.size() <= 1) {
                int best_task = -1;
                int min_makespan = std::numeric_limits<int>::max();
                int count = 0;

                for (int t_id : free_tasks) {
                    if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) break;

                    int makespan = computeMakespanHelper(seed_agent, t_id);
                    if (makespan < min_makespan) {
                        min_makespan = makespan;
                        best_task = t_id;
                    }
                    count++;
                }

                if (best_task != -1) {
                    proposed_schedule[seed_agent] = best_task;
                    free_agents.erase(seed_agent);
                    free_tasks.erase(best_task);
                } else {
                    proposed_schedule[seed_agent] = -1;
                    free_agents.erase(seed_agent);
                }
            } else {
                size_t n_agents = cluster_agents.size();
                size_t n_tasks = cluster_tasks.size();
                std::vector<std::vector<int>> cost_matrix(n_agents, std::vector<int>(n_tasks));

                for (size_t i = 0; i < n_agents; ++i) {
                    for (size_t j = 0; j < n_tasks; ++j) {
                        cost_matrix[i][j] = computeMakespanHelper(cluster_agents[i], cluster_tasks[j]);
                    }
                }

                std::vector<int> assignment;
                hungarianMinMatch(cost_matrix, assignment);

                for (size_t i = 0; i < n_agents; ++i) {
                    int agent_id = cluster_agents[i];
                    if (i < assignment.size() && assignment[i] >= 0 && static_cast<size_t>(assignment[i]) < n_tasks) {
                        int task_id = cluster_tasks[assignment[i]];
                        proposed_schedule[agent_id] = task_id;
                        free_tasks.erase(task_id);
                    } else {
                        proposed_schedule[agent_id] = -1;
                    }
                    free_agents.erase(agent_id);
                }
            }
        }

        for (int agent_id : free_agents) {
            proposed_schedule[agent_id] = -1;
        }
        free_agents.clear();
        return;
    }

    if (env->num_of_agents > 300 && env->map_name[0] == 'r') {
        planLargeR(time_limit, proposed_schedule);
        return;
    }

    if (env->map_name[0] == 'w') {
        planNewW(time_limit, proposed_schedule);
        return;
    }

    if (env->num_of_agents < 300 && env->map_name[0] == 'r') {
        int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

        int saved_maximum_number_of_planned_agents = maximum_number_of_planned_agents;
        maximum_number_of_planned_agents = maximum_number_of_planned_agents / 2;

        free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
        free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

        for (auto it = free_agents.begin(); it != free_agents.end(); ) {
            const int agent_id = *it;
            if (agent_id < 0 || agent_id >= static_cast<int>(env->curr_task_schedule.size()) ||
                env->curr_task_schedule[agent_id] != -1) {
                it = free_agents.erase(it);
                continue;
            }
            proposed_schedule[agent_id] = -1;
            ++it;
        }

        for (auto it = free_tasks.begin(); it != free_tasks.end(); ) {
            auto task_it = env->task_pool.find(*it);
            if (task_it == env->task_pool.end() || task_it->second.agent_assigned != -1 ||
                task_it->second.locations.empty()) {
                it = free_tasks.erase(it);
            } else {
                ++it;
            }
        }

        if (free_agents.empty() || free_tasks.empty()) {
            return;
        }

        struct AgentBid {
            int agent_id;
            std::vector<std::pair<int, int>> top_k;
            int curr_idx;

            explicit AgentBid(int aid) : agent_id(aid), curr_idx(0) {
                top_k.reserve(K_BEST_TASKS);
            }

            int get_best_available(const std::unordered_set<int>& occupied) {
                while (curr_idx < static_cast<int>(top_k.size())) {
                    if (occupied.find(top_k[curr_idx].first) == occupied.end()) {
                        return top_k[curr_idx].first;
                    }
                    curr_idx++;
                }
                return -1;
            }

            int get_best_cost(const std::unordered_set<int>& occupied) {
                int task = get_best_available(occupied);
                if (task == -1) return INT_MAX;
                return top_k[curr_idx].second;
            }

            int yield_cost(const std::unordered_set<int>& occupied) {
                int saved_idx = curr_idx;
                int old_cost = get_best_cost(occupied);
                curr_idx++;
                int new_cost = get_best_cost(occupied);
                curr_idx = saved_idx;
                if (new_cost == INT_MAX) return INT_MAX;
                return new_cost - old_cost;
            }
        };

        std::vector<AgentBid> bids;
        bids.reserve(free_agents.size());

        int eval_count = 0;
        for (int agent_id : free_agents) {
            if (eval_count % 10 == 0 && std::chrono::steady_clock::now() > endtime) {
                break;
            }

            AgentBid bid(agent_id);
            int start_loc = env->curr_states.at(agent_id).location;

                for (int task_id : free_tasks) {
                    if (eval_count % 10 == 0 && std::chrono::steady_clock::now() > endtime) {
                        break;
                    }

                    auto task_it = env->task_pool.find(task_id);
                    if (task_it == env->task_pool.end() || task_it->second.locations.empty()) {
                        continue;
                    }

                    int dist = 0;
                    int curr_loc = start_loc;
                    for (int loc : task_it->second.locations) {
                        dist += DefaultPlanner::get_h(env, curr_loc, loc);
                        curr_loc = loc;
                    }

                if (bid.top_k.size() < K_BEST_TASKS) {
                    auto it = bid.top_k.begin();
                    while (it != bid.top_k.end() && it->second < dist) ++it;
                    bid.top_k.insert(it, {task_id, dist});
                } else if (dist < bid.top_k.back().second) {
                    auto it = bid.top_k.begin();
                    while (it != bid.top_k.end() && it->second < dist) ++it;
                    bid.top_k.insert(it, {task_id, dist});
                    bid.top_k.pop_back();
                }
                eval_count++;
            }

            if (!bid.top_k.empty()) {
                bids.push_back(bid);
            }
        }

        if (bids.empty()) {
            return;
        }

        std::vector<int> agent_assignment(bids.size(), -1);
        std::unordered_map<int, std::vector<int>> task_claimants;

        std::unordered_set<int> occupied;
        for (int i = 0; i < static_cast<int>(bids.size()); ++i) {
            int task = bids[i].get_best_available(occupied);
            if (task != -1) {
                agent_assignment[i] = task;
                task_claimants[task].push_back(i);
                occupied.insert(task);
            }
        }

        const int MAX_ITER = static_cast<int>(bids.size()) * 3;
        int iteration = 0;

        while (iteration < MAX_ITER && std::chrono::steady_clock::now() < endtime) {
            std::vector<int> conflicted;
            for (auto& entry : task_claimants) {
                if (entry.second.size() > 1) {
                    conflicted.push_back(entry.first);
                }
            }

            if (conflicted.empty()) {
                break;
            }

            iteration++;

            for (int task_id : conflicted) {
                auto& claimants = task_claimants[task_id];
                if (claimants.size() <= 1) continue;

                int min_yield = INT_MAX;
                int yield_idx = -1;

                for (int idx : claimants) {
                    std::unordered_set<int> current_occupied;
                    for (int assigned_task : agent_assignment) {
                        if (assigned_task != -1) {
                            current_occupied.insert(assigned_task);
                        }
                    }
                    int ycost = bids[idx].yield_cost(current_occupied);
                    if (ycost < min_yield) {
                        min_yield = ycost;
                        yield_idx = idx;
                    }
                }

                if (yield_idx == -1) continue;

                auto& old_claimants = task_claimants[task_id];
                for (auto it = old_claimants.begin(); it != old_claimants.end(); ++it) {
                    if (*it == yield_idx) {
                        old_claimants.erase(it);
                        break;
                    }
                }
                if (old_claimants.empty()) {
                    task_claimants.erase(task_id);
                }

                std::unordered_set<int> remaining_occupied;
                for (auto& entry : task_claimants) {
                    for (int idx : entry.second) {
                        remaining_occupied.insert(entry.first);
                    }
                }

                int new_task = bids[yield_idx].get_best_available(remaining_occupied);
                if (new_task != -1) {
                    agent_assignment[yield_idx] = new_task;
                    task_claimants[new_task].push_back(yield_idx);
                } else {
                    agent_assignment[yield_idx] = -1;
                }
            }
        }

        for (int i = 0; i < static_cast<int>(bids.size()); ++i) {
            int assigned_task = agent_assignment[i];
            if (assigned_task != -1 && env->task_pool.find(assigned_task) != env->task_pool.end()) {
                proposed_schedule[bids[i].agent_id] = assigned_task;
                free_agents.erase(bids[i].agent_id);
                free_tasks.erase(assigned_task);
            } else {
                proposed_schedule[bids[i].agent_id] = -1;
                free_agents.erase(bids[i].agent_id);
            }
        }
        maximum_number_of_planned_agents = saved_maximum_number_of_planned_agents;
        return;
    }

    TaskScheduler::schedule_plan(time_limit, proposed_schedule, env);
}
