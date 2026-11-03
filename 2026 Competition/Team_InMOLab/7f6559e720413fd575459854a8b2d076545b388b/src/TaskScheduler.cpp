#include "TaskScheduler.h"

#include "heuristics.h"   // DefaultPlanner::get_h (lazy-init internally)
#include "scheduler.h"    // DefaultPlanner::schedule_initialize
#include "const.h"        // DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cctype>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

// ============================================================================
// Global-assignment teacher scheduler.
//
// The scheduler starts from the accepted schedule, treats opened tasks as locked,
// and globally reassigns only free agents plus safely-unopened incumbents. Small
// instances use exact Hungarian/LSAP. Large instances build sparse top-K
// candidate lists, greedily match the candidate graph, then run pairwise
// improvement passes. The result is repaired before returning so the simulator
// never sees double assignments or opened-task steals.
// ============================================================================

namespace {

constexpr long ASSIGNED_TASK_PENALTY = 4;
constexpr int REASSIGN_SAFETY_TICKS = 5;
constexpr int SCORE_SCALE = 100;

constexpr long INF_COST = LLONG_MAX / 4;
constexpr int TIME_CHECK_PERIOD = 64;

constexpr long CONGESTION_BASE_COEF = 35;
constexpr int CONGESTION_ZONE_SIDE = 16;
constexpr int CONGESTION_BUILD_CHECK_PERIOD = 256;
constexpr long CONGESTION_PRESSURE_CAP = 24;

constexpr int HUNGARIAN_MAX_ROWS = 650;
constexpr long HUNGARIAN_MAX_CELLS = 1600000;
constexpr int TASK_BACKFILL_AGENT_COUNT = 3;
constexpr int LOCAL_IMPROVEMENT_PASSES = 4;

static_assert(CONGESTION_BASE_COEF > 0,
              "The teacher branch intentionally enables congestion cost");
static_assert(TaskScheduler::GLOBAL_ASSIGNMENT_CONTINUITY_BONUS >= 0,
              "Continuity hysteresis must be non-negative");
static_assert(TaskScheduler::GLOBAL_ASSIGNMENT_STEAL_MARGIN >= 0,
              "Steal hysteresis must be non-negative");
static_assert(TaskScheduler::GLOBAL_ASSIGNMENT_STEAL_MARGIN_DIVISOR > 0,
              "Steal hysteresis divisor must be positive");
static_assert(TaskScheduler::GAME_CONGESTION_COEF >= 0,
              "Game congestion coefficient must be non-negative");

struct CostEstimate {
    long full = INF_COST;
    long score = INF_COST;
};

struct TaskInfo {
    int task_id = -1;
    int owner = -1;
    int pickup = -1;
    long tail_score = 0;
    long congestion_penalty = 0;
};

struct SparseTaskEdge {
    int task_idx = -1;
    long cost = INF_COST;
};

struct SparseAgentEdge {
    int agent_idx = -1;
    long cost = INF_COST;
};

struct SparseEdge {
    int agent_idx = -1;
    int task_idx = -1;
    long cost = INF_COST;
};

struct BackfillChoice {
    long cheap = INF_COST;
    int agent_idx = -1;
};

std::string lower_copy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

bool contains(const std::string& value, const std::string& needle)
{
    return value.find(needle) != std::string::npos;
}

bool is_game_map(const SharedEnvironment* env)
{
    std::string map_name = lower_copy(env->map_name);
    return contains(map_name, "orz") || contains(map_name, "game");
}

long clamp_cost(long value)
{
    if (value > INF_COST) {
        return INF_COST;
    }
    if (value < -INF_COST) {
        return -INF_COST;
    }
    return value;
}

long add_cost(long lhs, long rhs)
{
    if (rhs > 0 && lhs > INF_COST - rhs) {
        return INF_COST;
    }
    if (rhs < 0 && lhs < -INF_COST - rhs) {
        return -INF_COST;
    }
    return lhs + rhs;
}

long scaled_segment(long segment, int weight)
{
    if (segment >= INF_COST / std::max(1, weight)) {
        return INF_COST;
    }
    return segment * weight;
}

int current_task_for_agent(const SharedEnvironment* env, int agent_id)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents ||
        agent_id >= static_cast<int>(env->curr_task_schedule.size())) {
        return -1;
    }
    return env->curr_task_schedule[agent_id];
}

long abs_int_delta(int lhs, int rhs)
{
    return lhs >= rhs ? static_cast<long>(lhs - rhs) : static_cast<long>(rhs - lhs);
}

bool valid_location(const SharedEnvironment* env, int loc)
{
    return env->rows > 0 && env->cols > 0 && loc >= 0 && loc < env->rows * env->cols;
}

long manhattan_distance(const SharedEnvironment* env, int from, int to)
{
    if (!valid_location(env, from) || !valid_location(env, to)) {
        return 1000000;
    }

    int from_x = from % env->cols;
    int from_y = from / env->cols;
    int to_x = to % env->cols;
    int to_y = to / env->cols;
    return abs_int_delta(from_x, to_x) + abs_int_delta(from_y, to_y);
}

int tail_weight_percent(const SharedEnvironment* env)
{
    std::string map_name = lower_copy(env->map_name);
    if (contains(map_name, "warehouse") || contains(map_name, "fulfill") ||
        contains(map_name, "iron") || contains(map_name, "scene_mp")) {
        return 35;
    }
    if (contains(map_name, "room") || contains(map_name, "random") ||
        contains(map_name, "rand")) {
        return 50;
    }
    if (contains(map_name, "boston") || contains(map_name, "bos")) {
        return 65;
    }
    if (contains(map_name, "maze") || contains(map_name, "orz")) {
        return 50;
    }
    return SCORE_SCALE;
}

long steal_margin(long incumbent_cost)
{
    if (incumbent_cost >= INF_COST / 8) {
        return TaskScheduler::GLOBAL_ASSIGNMENT_STEAL_MARGIN;
    }
    return std::max<long>(
        TaskScheduler::GLOBAL_ASSIGNMENT_STEAL_MARGIN,
        incumbent_cost / TaskScheduler::GLOBAL_ASSIGNMENT_STEAL_MARGIN_DIVISOR);
}

long effective_congestion_coef(const SharedEnvironment* env)
{
    std::string map_name = lower_copy(env->map_name);
    if (contains(map_name, "warehouse") || contains(map_name, "fulfill") ||
        contains(map_name, "iron") || contains(map_name, "scene_mp")) {
        return CONGESTION_BASE_COEF + 10;
    }
    if (contains(map_name, "maze") || contains(map_name, "orz")) {
        return 20;
    }
    if (contains(map_name, "room") || contains(map_name, "random") ||
        contains(map_name, "rand")) {
        return 30;
    }
    return CONGESTION_BASE_COEF;
}

CostEstimate task_cost(SharedEnvironment* env, int agent_id, int task_id,
                       long cutoff_score, int tail_weight)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.locations.empty() ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size())) {
        return {};
    }

    long full_cost = 0;
    long score_cost = 0;
    int cursor = env->curr_states.at(agent_id).location;
    bool first_segment = true;

    for (int errand_loc : task_it->second.locations) {
        long segment_cost = DefaultPlanner::get_h(env, cursor, errand_loc);
        full_cost = add_cost(full_cost, segment_cost);
        if (first_segment) {
            score_cost = add_cost(score_cost, scaled_segment(segment_cost, SCORE_SCALE));
            first_segment = false;
        } else {
            score_cost = add_cost(score_cost, scaled_segment(segment_cost, tail_weight));
        }
        if (score_cost >= cutoff_score) {
            return {full_cost, score_cost};
        }
        cursor = errand_loc;
    }

    return {full_cost, score_cost};
}

long task_tail_score(const SharedEnvironment* env, const Task& task, int tail_weight)
{
    long score = 0;
    for (int idx = 1; idx < static_cast<int>(task.locations.size()); ++idx) {
        long segment = manhattan_distance(env, task.locations[idx - 1], task.locations[idx]);
        score = add_cost(score, scaled_segment(segment, tail_weight));
    }
    return score;
}

struct ZoneCongestionContext {
    SharedEnvironment* env = nullptr;
    int rows = 0;
    int cols = 0;
    int zone_cols = 0;
    int zone_rows = 0;
    int baseline_load = 1;

    std::vector<int> zone_load;
    std::unordered_map<int, int> task_pickup_zone;

    bool build(SharedEnvironment* environment,
               const std::chrono::steady_clock::time_point& endtime)
    {
        env = environment;
        rows = env->rows;
        cols = env->cols;

        if (rows <= 0 || cols <= 0) {
            return true;
        }

        zone_cols = (cols + CONGESTION_ZONE_SIDE - 1) / CONGESTION_ZONE_SIDE;
        zone_rows = (rows + CONGESTION_ZONE_SIDE - 1) / CONGESTION_ZONE_SIDE;
        int zone_count = std::max(1, zone_cols * zone_rows);
        baseline_load = std::max(1, (env->num_of_agents + zone_count - 1) / zone_count);

        zone_load.assign(zone_count, 0);
        task_pickup_zone.reserve(env->task_pool.size());

        int checks = 0;
        for (const auto& task_pair : env->task_pool) {
            if ((checks % CONGESTION_BUILD_CHECK_PERIOD) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                return false;
            }

            const Task& task = task_pair.second;
            int pickup = task.locations.empty() ? -1 : task.locations.front();
            task_pickup_zone[task_pair.first] = zone_index(pickup);
            ++checks;
        }

        for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id) {
            if ((agent_id % CONGESTION_BUILD_CHECK_PERIOD) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                return false;
            }

            int zone = zone_index(target_location(agent_id));
            if (zone >= 0) {
                ++zone_load[zone];
            }
        }

        return true;
    }

    long pressure_for_task(int task_id) const
    {
        auto zone_it = task_pickup_zone.find(task_id);
        if (zone_it == task_pickup_zone.end()) {
            return 0;
        }

        int zone = zone_it->second;
        if (zone < 0 || zone >= static_cast<int>(zone_load.size())) {
            return 0;
        }

        long overflow = static_cast<long>(zone_load[zone]) - baseline_load;
        if (overflow <= 0) {
            return 0;
        }

        return (overflow * CONGESTION_PRESSURE_CAP) /
               (overflow + baseline_load);
    }

    void reserve_task_zone(int task_id)
    {
        auto zone_it = task_pickup_zone.find(task_id);
        if (zone_it == task_pickup_zone.end()) {
            return;
        }

        int zone = zone_it->second;
        if (zone >= 0 && zone < static_cast<int>(zone_load.size())) {
            ++zone_load[zone];
        }
    }

private:
    bool valid_zone_location(int loc) const
    {
        return cols > 0 && rows > 0 && loc >= 0 && loc < rows * cols;
    }

    int zone_index(int loc) const
    {
        if (!valid_zone_location(loc)) {
            return -1;
        }

        int x = loc % cols;
        int y = loc / cols;
        int zone_x = x / CONGESTION_ZONE_SIDE;
        int zone_y = y / CONGESTION_ZONE_SIDE;
        return zone_y * zone_cols + zone_x;
    }

    int target_location(int agent_id) const
    {
        int current_loc = env->curr_states.at(agent_id).location;
        int task_id = current_task_for_agent(env, agent_id);
        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) {
            return current_loc;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return current_loc;
        }

        return task.locations[task.idx_next_loc];
    }
};

struct ZoneCongestionPlanState {
    ZoneCongestionContext context;
    long coefficient = 0;
    bool ready = false;

    void build(SharedEnvironment* env,
               const std::chrono::steady_clock::time_point& endtime,
               long effective_coef)
    {
        coefficient = std::max<long>(0, effective_coef);
        if (coefficient > 0 && std::chrono::steady_clock::now() <= endtime) {
            ready = context.build(env, endtime);
        }
    }

    long penalty(int task_id) const
    {
        if (!ready) {
            return 0;
        }
        return coefficient * context.pressure_for_task(task_id);
    }

    void reserve(int task_id)
    {
        if (ready) {
            context.reserve_task_zone(task_id);
        }
    }
};

int communication_horizon_ticks(const SharedEnvironment* env)
{
    if (env->action_time <= 0) {
        return REASSIGN_SAFETY_TICKS;
    }

    int ticks = (env->min_planner_communication_time + env->action_time - 1) /
                env->action_time;
    return std::max(1, ticks) + REASSIGN_SAFETY_TICKS;
}

bool can_reassign_unopened_task(SharedEnvironment* env, int agent_id, int task_id,
                                int horizon_ticks)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.idx_next_loc != 0 ||
        task_it->second.locations.empty() ||
        agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size())) {
        return false;
    }

    int next_loc = task_it->second.locations.front();
    int dist_to_open = DefaultPlanner::get_h(env, env->curr_states.at(agent_id).location,
                                             next_loc);

    // Scheduling is computed asynchronously and applied after the communication
    // horizon. If the incumbent can plausibly reach the first errand before
    // then, the task may be opened by application time and must stay locked.
    return dist_to_open > horizon_ticks;
}

bool is_unopened_task(const SharedEnvironment* env, int task_id)
{
    auto task_it = env->task_pool.find(task_id);
    return task_it != env->task_pool.end() && task_it->second.idx_next_loc == 0;
}

int task_owner_for_current_schedule(
    const SharedEnvironment* env,
    int task_id,
    const Task& task,
    const std::unordered_map<int, int>& schedule_owner)
{
    auto schedule_it = schedule_owner.find(task_id);
    if (schedule_it != schedule_owner.end()) {
        return schedule_it->second;
    }

    if (task.agent_assigned >= 0 && task.agent_assigned < env->num_of_agents) {
        return task.agent_assigned;
    }
    return -1;
}

long assignment_cost(SharedEnvironment* env, int agent_id, const TaskInfo& task,
                     int tail_weight)
{
    CostEstimate estimate = task_cost(env, agent_id, task.task_id, INF_COST, tail_weight);
    if (estimate.score >= INF_COST / 8) {
        return INF_COST;
    }

    long score = estimate.score;
    int current_task = current_task_for_agent(env, agent_id);
    if (task.task_id == current_task || task.owner == agent_id) {
        score = add_cost(
            score,
            -TaskScheduler::GLOBAL_ASSIGNMENT_CONTINUITY_BONUS * SCORE_SCALE);
    } else if (task.owner != -1) {
        score = add_cost(score, ASSIGNED_TASK_PENALTY * SCORE_SCALE);
    }
    score = add_cost(score, task.congestion_penalty);
    return clamp_cost(score);
}

long cheap_assignment_cost(const SharedEnvironment* env, int agent_id,
                           const TaskInfo& task)
{
    if (agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size())) {
        return INF_COST;
    }

    long score = scaled_segment(
        manhattan_distance(env, env->curr_states.at(agent_id).location, task.pickup),
        SCORE_SCALE);
    score = add_cost(score, task.tail_score);

    int current_task = current_task_for_agent(env, agent_id);
    if (task.task_id == current_task || task.owner == agent_id) {
        score = add_cost(
            score,
            -TaskScheduler::GLOBAL_ASSIGNMENT_CONTINUITY_BONUS * SCORE_SCALE);
    } else if (task.owner != -1) {
        score = add_cost(score, ASSIGNED_TASK_PENALTY * SCORE_SCALE);
    }
    score = add_cost(score, task.congestion_penalty);
    return clamp_cost(score);
}

std::vector<int> hungarian_minimize(const std::vector<std::vector<long>>& cost)
{
    int n = static_cast<int>(cost.size());
    int m = n == 0 ? 0 : static_cast<int>(cost.front().size());
    std::vector<int> assignment(n, -1);
    if (n == 0 || m == 0) {
        return assignment;
    }

    std::vector<long> u(n + 1, 0);
    std::vector<long> v(m + 1, 0);
    std::vector<int> p(m + 1, 0);
    std::vector<int> way(m + 1, 0);

    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<long> minv(m + 1, INF_COST);
        std::vector<char> used(m + 1, false);

        do {
            used[j0] = true;
            int i0 = p[j0];
            long delta = INF_COST;
            int j1 = 0;
            for (int j = 1; j <= m; ++j) {
                if (used[j]) {
                    continue;
                }
                long cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1 = j;
                }
            }

            for (int j = 0; j <= m; ++j) {
                if (used[j]) {
                    u[p[j]] = add_cost(u[p[j]], delta);
                    v[j] = add_cost(v[j], -delta);
                } else {
                    minv[j] = add_cost(minv[j], -delta);
                }
            }
            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    for (int j = 1; j <= m; ++j) {
        if (p[j] != 0) {
            assignment[p[j] - 1] = j - 1;
        }
    }
    return assignment;
}

bool should_use_hungarian(int agent_count, int task_count)
{
    int rows = std::min(agent_count, task_count);
    int cols = std::max(agent_count, task_count);
    return rows > 0 && rows <= HUNGARIAN_MAX_ROWS &&
           static_cast<long>(rows) * cols <= HUNGARIAN_MAX_CELLS;
}

bool should_use_global_hungarian_path(const SharedEnvironment* env,
                                      int agent_count,
                                      int task_count)
{
    return !is_game_map(env) && should_use_hungarian(agent_count, task_count);
}

std::vector<int> solve_exact_assignment(SharedEnvironment* env,
                                        const std::vector<int>& candidate_agents,
                                        const std::vector<TaskInfo>& tasks,
                                        int tail_weight)
{
    int agent_count = static_cast<int>(candidate_agents.size());
    int task_count = static_cast<int>(tasks.size());
    std::vector<int> task_by_agent(agent_count, -1);
    if (agent_count == 0 || task_count == 0) {
        return task_by_agent;
    }

    if (agent_count <= task_count) {
        std::vector<std::vector<long>> matrix(
            agent_count, std::vector<long>(task_count, INF_COST));
        for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
            int agent_id = candidate_agents[agent_idx];
            for (int task_idx = 0; task_idx < task_count; ++task_idx) {
                matrix[agent_idx][task_idx] =
                    assignment_cost(env, agent_id, tasks[task_idx], tail_weight);
            }
        }

        std::vector<int> assignment = hungarian_minimize(matrix);
        for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
            task_by_agent[agent_idx] = assignment[agent_idx];
        }
        return task_by_agent;
    }

    std::vector<std::vector<long>> matrix(
        task_count, std::vector<long>(agent_count, INF_COST));
    for (int task_idx = 0; task_idx < task_count; ++task_idx) {
        for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
            int agent_id = candidate_agents[agent_idx];
            matrix[task_idx][agent_idx] =
                assignment_cost(env, agent_id, tasks[task_idx], tail_weight);
        }
    }

    std::vector<int> assignment = hungarian_minimize(matrix);
    for (int task_idx = 0; task_idx < task_count; ++task_idx) {
        int agent_idx = assignment[task_idx];
        if (agent_idx >= 0 && agent_idx < agent_count) {
            task_by_agent[agent_idx] = task_idx;
        }
    }
    return task_by_agent;
}

int sparse_candidate_budget(int agent_count, int task_count)
{
    int largest = std::max(agent_count, task_count);
    if (largest <= 2500) {
        return 96;
    }
    if (largest <= 7000) {
        return 64;
    }
    return 48;
}

void add_candidate_task(std::vector<int>& candidate_tasks, int task_idx)
{
    if (task_idx < 0) {
        return;
    }
    if (std::find(candidate_tasks.begin(), candidate_tasks.end(), task_idx) ==
        candidate_tasks.end()) {
        candidate_tasks.push_back(task_idx);
    }
}

void consider_backfill(
    std::array<BackfillChoice, TASK_BACKFILL_AGENT_COUNT>& choices,
    long cheap,
    int agent_idx)
{
    for (BackfillChoice& choice : choices) {
        if (choice.agent_idx == agent_idx) {
            if (cheap < choice.cheap) {
                choice.cheap = cheap;
            }
            return;
        }
    }

    if (cheap >= choices.back().cheap) {
        return;
    }

    int insert_pos = TASK_BACKFILL_AGENT_COUNT - 1;
    while (insert_pos > 0 && cheap < choices[insert_pos - 1].cheap) {
        choices[insert_pos] = choices[insert_pos - 1];
        --insert_pos;
    }
    choices[insert_pos] = {cheap, agent_idx};
}

long find_edge_cost(const std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
                    int agent_idx,
                    int task_idx)
{
    if (agent_idx < 0 || agent_idx >= static_cast<int>(per_agent_edges.size())) {
        return INF_COST;
    }
    for (const SparseTaskEdge& edge : per_agent_edges[agent_idx]) {
        if (edge.task_idx == task_idx) {
            return edge.cost;
        }
    }
    return INF_COST;
}

long remember_sparse_edge(std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
                          std::vector<std::vector<SparseAgentEdge>>& per_task_edges,
                          int agent_idx,
                          int task_idx,
                          long cost)
{
    long existing = find_edge_cost(per_agent_edges, agent_idx, task_idx);
    if (existing < INF_COST / 8) {
        return existing;
    }
    per_agent_edges[agent_idx].push_back({task_idx, cost});
    per_task_edges[task_idx].push_back({agent_idx, cost});
    return cost;
}

long ensure_sparse_edge(SharedEnvironment* env,
                        const std::vector<int>& candidate_agents,
                        const std::vector<TaskInfo>& tasks,
                        int tail_weight,
                        std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
                        std::vector<std::vector<SparseAgentEdge>>& per_task_edges,
                        int agent_idx,
                        int task_idx)
{
    long existing = find_edge_cost(per_agent_edges, agent_idx, task_idx);
    if (existing < INF_COST / 8) {
        return existing;
    }

    long cost = assignment_cost(env, candidate_agents[agent_idx],
                                tasks[task_idx], tail_weight);
    if (cost < INF_COST / 8) {
        remember_sparse_edge(per_agent_edges, per_task_edges, agent_idx, task_idx, cost);
    }
    return cost;
}

void build_sparse_edges(SharedEnvironment* env,
                        const std::vector<int>& candidate_agents,
                        const std::vector<TaskInfo>& tasks,
                        const std::unordered_map<int, int>& task_index_by_id,
                        int tail_weight,
                        const std::chrono::steady_clock::time_point& endtime,
                        std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
                        std::vector<std::vector<SparseAgentEdge>>& per_task_edges,
                        std::vector<SparseEdge>& all_edges)
{
    int agent_count = static_cast<int>(candidate_agents.size());
    int task_count = static_cast<int>(tasks.size());
    int budget = std::min(task_count, sparse_candidate_budget(agent_count, task_count));

    std::vector<std::vector<int>> candidate_task_indices(agent_count);
    std::vector<std::array<BackfillChoice, TASK_BACKFILL_AGENT_COUNT>> backfill(task_count);

    for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
        if ((agent_idx % TIME_CHECK_PERIOD) == 0 &&
            std::chrono::steady_clock::now() > endtime) {
            break;
        }

        int agent_id = candidate_agents[agent_idx];
        std::priority_queue<std::pair<long, int>> top_tasks;
        for (int task_idx = 0; task_idx < task_count; ++task_idx) {
            long cheap = cheap_assignment_cost(env, agent_id, tasks[task_idx]);
            consider_backfill(backfill[task_idx], cheap, agent_idx);

            if (static_cast<int>(top_tasks.size()) < budget) {
                top_tasks.push({cheap, task_idx});
            } else if (cheap < top_tasks.top().first ||
                       (cheap == top_tasks.top().first &&
                        task_idx < top_tasks.top().second)) {
                top_tasks.pop();
                top_tasks.push({cheap, task_idx});
            }
        }

        while (!top_tasks.empty()) {
            add_candidate_task(candidate_task_indices[agent_idx], top_tasks.top().second);
            top_tasks.pop();
        }
    }

    for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
        int current_task = current_task_for_agent(env, candidate_agents[agent_idx]);
        auto task_it = task_index_by_id.find(current_task);
        if (task_it != task_index_by_id.end()) {
            add_candidate_task(candidate_task_indices[agent_idx], task_it->second);
        }
    }

    for (int task_idx = 0; task_idx < task_count; ++task_idx) {
        for (const BackfillChoice& choice : backfill[task_idx]) {
            if (choice.agent_idx >= 0) {
                add_candidate_task(candidate_task_indices[choice.agent_idx], task_idx);
            }
        }
    }

    per_agent_edges.assign(agent_count, {});
    per_task_edges.assign(task_count, {});
    all_edges.clear();
    all_edges.reserve(static_cast<size_t>(agent_count) * std::max(1, budget));

    for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
        if ((agent_idx % TIME_CHECK_PERIOD) == 0 &&
            std::chrono::steady_clock::now() > endtime && !all_edges.empty()) {
            break;
        }

        std::vector<int>& indices = candidate_task_indices[agent_idx];
        std::sort(indices.begin(), indices.end());
        indices.erase(std::unique(indices.begin(), indices.end()), indices.end());

        int agent_id = candidate_agents[agent_idx];
        for (int task_idx : indices) {
            long cost = assignment_cost(env, agent_id, tasks[task_idx], tail_weight);
            if (cost >= INF_COST / 8) {
                continue;
            }
            remember_sparse_edge(per_agent_edges, per_task_edges, agent_idx, task_idx, cost);
            all_edges.push_back({agent_idx, task_idx, cost});
        }
    }
}

void assign_sparse_pair(std::vector<int>& task_by_agent,
                        std::vector<int>& agent_by_task,
                        std::vector<long>& cost_by_agent,
                        int agent_idx,
                        int task_idx,
                        long cost)
{
    task_by_agent[agent_idx] = task_idx;
    agent_by_task[task_idx] = agent_idx;
    cost_by_agent[agent_idx] = cost;
}

void greedy_fill_sparse(SharedEnvironment* env,
                        const std::vector<int>& candidate_agents,
                        const std::vector<TaskInfo>& tasks,
                        int tail_weight,
                        const std::chrono::steady_clock::time_point& endtime,
                        std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
                        std::vector<std::vector<SparseAgentEdge>>& per_task_edges,
                        std::vector<int>& task_by_agent,
                        std::vector<int>& agent_by_task,
                        std::vector<long>& cost_by_agent,
                        int& matched)
{
    int agent_count = static_cast<int>(candidate_agents.size());
    int task_count = static_cast<int>(tasks.size());
    int target = std::min(agent_count, task_count);

    if (agent_count <= task_count) {
        for (int agent_idx = 0; agent_idx < agent_count && matched < target; ++agent_idx) {
            if (task_by_agent[agent_idx] != -1) {
                continue;
            }

            int best_task = -1;
            long best_cost = INF_COST;
            for (const SparseTaskEdge& edge : per_agent_edges[agent_idx]) {
                if (agent_by_task[edge.task_idx] == -1 && edge.cost < best_cost) {
                    best_task = edge.task_idx;
                    best_cost = edge.cost;
                }
            }

            if (best_task == -1 && std::chrono::steady_clock::now() <= endtime) {
                for (int task_idx = 0; task_idx < task_count; ++task_idx) {
                    if ((task_idx % 256) == 0 &&
                        std::chrono::steady_clock::now() > endtime) {
                        break;
                    }
                    if (agent_by_task[task_idx] != -1) {
                        continue;
                    }
                    long cost = ensure_sparse_edge(env, candidate_agents, tasks, tail_weight,
                                                   per_agent_edges, per_task_edges,
                                                   agent_idx, task_idx);
                    if (cost < best_cost) {
                        best_task = task_idx;
                        best_cost = cost;
                    }
                }
            }

            if (best_task != -1) {
                assign_sparse_pair(task_by_agent, agent_by_task, cost_by_agent,
                                   agent_idx, best_task, best_cost);
                ++matched;
            }
        }
        return;
    }

    for (int task_idx = 0; task_idx < task_count && matched < target; ++task_idx) {
        if (agent_by_task[task_idx] != -1) {
            continue;
        }

        int best_agent = -1;
        long best_cost = INF_COST;
        for (const SparseAgentEdge& edge : per_task_edges[task_idx]) {
            if (task_by_agent[edge.agent_idx] == -1 && edge.cost < best_cost) {
                best_agent = edge.agent_idx;
                best_cost = edge.cost;
            }
        }

        if (best_agent == -1 && std::chrono::steady_clock::now() <= endtime) {
            for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
                if ((agent_idx % 256) == 0 &&
                    std::chrono::steady_clock::now() > endtime) {
                    break;
                }
                if (task_by_agent[agent_idx] != -1) {
                    continue;
                }
                long cost = ensure_sparse_edge(env, candidate_agents, tasks, tail_weight,
                                               per_agent_edges, per_task_edges,
                                               agent_idx, task_idx);
                if (cost < best_cost) {
                    best_agent = agent_idx;
                    best_cost = cost;
                }
            }
        }

        if (best_agent != -1) {
            assign_sparse_pair(task_by_agent, agent_by_task, cost_by_agent,
                               best_agent, task_idx, best_cost);
            ++matched;
        }
    }
}

void improve_sparse_matching(
    const std::chrono::steady_clock::time_point& endtime,
    const std::vector<std::vector<SparseTaskEdge>>& per_agent_edges,
    std::vector<int>& task_by_agent,
    std::vector<int>& agent_by_task,
    std::vector<long>& cost_by_agent)
{
    int agent_count = static_cast<int>(task_by_agent.size());
    int task_count = static_cast<int>(agent_by_task.size());
    bool allow_unassigned_task_moves = agent_count <= task_count;

    for (int pass = 0; pass < LOCAL_IMPROVEMENT_PASSES; ++pass) {
        bool changed = false;
        for (int agent_idx = 0; agent_idx < agent_count; ++agent_idx) {
            if ((agent_idx % TIME_CHECK_PERIOD) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                return;
            }

            int current_task = task_by_agent[agent_idx];
            if (current_task == -1) {
                continue;
            }

            long current_cost = cost_by_agent[agent_idx];
            for (const SparseTaskEdge& edge : per_agent_edges[agent_idx]) {
                int other_task = edge.task_idx;
                if (other_task == current_task) {
                    continue;
                }

                int other_agent = agent_by_task[other_task];
                if (other_agent == -1) {
                    if (allow_unassigned_task_moves && edge.cost < current_cost) {
                        agent_by_task[current_task] = -1;
                        agent_by_task[other_task] = agent_idx;
                        task_by_agent[agent_idx] = other_task;
                        cost_by_agent[agent_idx] = edge.cost;
                        changed = true;
                    }
                    continue;
                }
                if (other_agent == agent_idx) {
                    continue;
                }

                long reverse_cost = find_edge_cost(per_agent_edges, other_agent, current_task);
                if (reverse_cost >= INF_COST / 8) {
                    continue;
                }

                long old_pair = add_cost(current_cost, cost_by_agent[other_agent]);
                long new_pair = add_cost(edge.cost, reverse_cost);
                if (new_pair < old_pair) {
                    task_by_agent[agent_idx] = other_task;
                    cost_by_agent[agent_idx] = edge.cost;
                    task_by_agent[other_agent] = current_task;
                    cost_by_agent[other_agent] = reverse_cost;
                    agent_by_task[other_task] = agent_idx;
                    agent_by_task[current_task] = other_agent;
                    changed = true;
                    break;
                }
            }
        }
        if (!changed) {
            return;
        }
    }
}

std::vector<int> solve_sparse_assignment(
    SharedEnvironment* env,
    const std::vector<int>& candidate_agents,
    const std::vector<TaskInfo>& tasks,
    const std::unordered_map<int, int>& task_index_by_id,
    int tail_weight,
    const std::chrono::steady_clock::time_point& endtime)
{
    int agent_count = static_cast<int>(candidate_agents.size());
    int task_count = static_cast<int>(tasks.size());
    std::vector<int> task_by_agent(agent_count, -1);
    if (agent_count == 0 || task_count == 0) {
        return task_by_agent;
    }

    std::vector<std::vector<SparseTaskEdge>> per_agent_edges;
    std::vector<std::vector<SparseAgentEdge>> per_task_edges;
    std::vector<SparseEdge> all_edges;
    build_sparse_edges(env, candidate_agents, tasks, task_index_by_id, tail_weight,
                       endtime, per_agent_edges, per_task_edges, all_edges);

    std::vector<int> agent_by_task(task_count, -1);
    std::vector<long> cost_by_agent(agent_count, INF_COST);
    std::sort(all_edges.begin(), all_edges.end(),
              [](const SparseEdge& lhs, const SparseEdge& rhs) {
                  if (lhs.cost != rhs.cost) {
                      return lhs.cost < rhs.cost;
                  }
                  if (lhs.task_idx != rhs.task_idx) {
                      return lhs.task_idx < rhs.task_idx;
                  }
                  return lhs.agent_idx < rhs.agent_idx;
              });

    int matched = 0;
    int target = std::min(agent_count, task_count);
    for (const SparseEdge& edge : all_edges) {
        if (matched >= target) {
            break;
        }
        if (task_by_agent[edge.agent_idx] == -1 &&
            agent_by_task[edge.task_idx] == -1) {
            assign_sparse_pair(task_by_agent, agent_by_task, cost_by_agent,
                               edge.agent_idx, edge.task_idx, edge.cost);
            ++matched;
        }
    }

    if (matched < target) {
        greedy_fill_sparse(env, candidate_agents, tasks, tail_weight, endtime,
                           per_agent_edges, per_task_edges, task_by_agent,
                           agent_by_task, cost_by_agent, matched);
    }

    improve_sparse_matching(endtime, per_agent_edges, task_by_agent,
                            agent_by_task, cost_by_agent);
    return task_by_agent;
}

bool steal_beats_incumbent(SharedEnvironment* env,
                           int new_agent,
                           const TaskInfo& task,
                           int tail_weight)
{
    if (task.owner < 0 || task.owner == new_agent) {
        return true;
    }

    CostEstimate challenger = task_cost(env, new_agent, task.task_id,
                                        INF_COST, tail_weight);
    if (challenger.full >= INF_COST / 8) {
        return false;
    }

    CostEstimate incumbent = task_cost(env, task.owner, task.task_id,
                                       INF_COST, tail_weight);
    if (incumbent.full >= INF_COST / 8) {
        return true;
    }

    return add_cost(challenger.full, steal_margin(incumbent.full)) <
           incumbent.full;
}

void rebuild_agent_by_task(const std::vector<int>& task_by_agent,
                           int task_count,
                           std::vector<int>& agent_by_task)
{
    agent_by_task.assign(task_count, -1);
    for (int agent_idx = 0; agent_idx < static_cast<int>(task_by_agent.size());
         ++agent_idx) {
        int task_idx = task_by_agent[agent_idx];
        if (task_idx >= 0 && task_idx < task_count &&
            agent_by_task[task_idx] == -1) {
            agent_by_task[task_idx] = agent_idx;
        }
    }
}

bool clear_assignment(std::vector<int>& task_by_agent,
                      std::vector<int>& agent_by_task,
                      int agent_idx)
{
    if (agent_idx < 0 || agent_idx >= static_cast<int>(task_by_agent.size())) {
        return false;
    }

    int task_idx = task_by_agent[agent_idx];
    if (task_idx < 0) {
        return false;
    }

    if (task_idx < static_cast<int>(agent_by_task.size()) &&
        agent_by_task[task_idx] == agent_idx) {
        agent_by_task[task_idx] = -1;
    }
    task_by_agent[agent_idx] = -1;
    return true;
}

bool assign_hysteresis_pair(std::vector<int>& task_by_agent,
                            std::vector<int>& agent_by_task,
                            int agent_idx,
                            int task_idx)
{
    if (agent_idx < 0 || agent_idx >= static_cast<int>(task_by_agent.size()) ||
        task_idx < 0 || task_idx >= static_cast<int>(agent_by_task.size())) {
        return false;
    }

    if (task_by_agent[agent_idx] == task_idx &&
        agent_by_task[task_idx] == agent_idx) {
        return false;
    }

    clear_assignment(task_by_agent, agent_by_task, agent_idx);

    int previous_agent = agent_by_task[task_idx];
    if (previous_agent >= 0 &&
        previous_agent < static_cast<int>(task_by_agent.size())) {
        task_by_agent[previous_agent] = -1;
    }

    task_by_agent[agent_idx] = task_idx;
    agent_by_task[task_idx] = agent_idx;
    return true;
}

bool keep_incumbents_without_clear_steal(
    SharedEnvironment* env,
    const std::vector<int>& candidate_agents,
    const std::vector<TaskInfo>& tasks,
    const std::unordered_map<int, int>& agent_index_by_id,
    int tail_weight,
    std::vector<int>& task_by_agent,
    std::vector<int>& agent_by_task)
{
    bool changed = false;
    for (int task_idx = 0; task_idx < static_cast<int>(tasks.size()); ++task_idx) {
        const TaskInfo& task = tasks[task_idx];
        if (task.owner < 0 || task.owner >= env->num_of_agents) {
            continue;
        }

        int assigned_agent_idx = agent_by_task[task_idx];
        int assigned_agent = assigned_agent_idx == -1
            ? -1
            : candidate_agents[assigned_agent_idx];
        if (assigned_agent == task.owner) {
            continue;
        }

        bool accepted_steal = assigned_agent_idx != -1 &&
            steal_beats_incumbent(env, assigned_agent, task, tail_weight);
        if (accepted_steal) {
            continue;
        }

        if (assigned_agent_idx != -1) {
            changed |= clear_assignment(task_by_agent, agent_by_task,
                                        assigned_agent_idx);
        }

        auto owner_it = agent_index_by_id.find(task.owner);
        if (owner_it != agent_index_by_id.end()) {
            changed |= assign_hysteresis_pair(task_by_agent, agent_by_task,
                                              owner_it->second, task_idx);
        }
    }
    return changed;
}

void fill_hysteresis_holes(SharedEnvironment* env,
                           const std::vector<int>& candidate_agents,
                           const std::vector<TaskInfo>& tasks,
                           int tail_weight,
                           std::vector<int>& task_by_agent,
                           std::vector<int>& agent_by_task)
{
    for (int agent_idx = 0; agent_idx < static_cast<int>(task_by_agent.size());
         ++agent_idx) {
        if (task_by_agent[agent_idx] != -1) {
            continue;
        }

        int agent_id = candidate_agents[agent_idx];
        int current_task = current_task_for_agent(env, agent_id);
        int best_task = -1;
        long best_cost = INF_COST;

        for (int task_idx = 0; task_idx < static_cast<int>(tasks.size()); ++task_idx) {
            if (agent_by_task[task_idx] != -1) {
                continue;
            }

            const TaskInfo& task = tasks[task_idx];
            if (task.owner >= 0 && task.owner != agent_id &&
                !steal_beats_incumbent(env, agent_id, task, tail_weight)) {
                continue;
            }

            long cost = assignment_cost(env, agent_id, task, tail_weight);
            if (cost < best_cost ||
                (cost == best_cost && task.task_id == current_task)) {
                best_cost = cost;
                best_task = task_idx;
            }
        }

        if (best_task != -1) {
            assign_hysteresis_pair(task_by_agent, agent_by_task,
                                   agent_idx, best_task);
        }
    }
}

void enforce_assignment_hysteresis(SharedEnvironment* env,
                                   const std::vector<int>& candidate_agents,
                                   const std::vector<TaskInfo>& tasks,
                                   int tail_weight,
                                   std::vector<int>& task_by_agent)
{
    if (candidate_agents.empty() || tasks.empty()) {
        return;
    }

    std::unordered_map<int, int> agent_index_by_id;
    agent_index_by_id.reserve(candidate_agents.size());
    for (int agent_idx = 0; agent_idx < static_cast<int>(candidate_agents.size());
         ++agent_idx) {
        agent_index_by_id[candidate_agents[agent_idx]] = agent_idx;
    }

    std::vector<int> agent_by_task;
    rebuild_agent_by_task(task_by_agent, static_cast<int>(tasks.size()),
                          agent_by_task);

    int max_passes = std::max<int>(1, candidate_agents.size() + 1);
    for (int pass = 0; pass < max_passes; ++pass) {
        if (!keep_incumbents_without_clear_steal(
                env, candidate_agents, tasks, agent_index_by_id, tail_weight,
                task_by_agent, agent_by_task)) {
            break;
        }
    }

    fill_hysteresis_holes(env, candidate_agents, tasks, tail_weight,
                          task_by_agent, agent_by_task);

    for (int pass = 0; pass < max_passes; ++pass) {
        if (!keep_incumbents_without_clear_steal(
                env, candidate_agents, tasks, agent_index_by_id, tail_weight,
                task_by_agent, agent_by_task)) {
            break;
        }
    }
}

void add_mutable_agent(std::vector<int>& mutable_agents,
                       std::vector<char>& is_mutable_agent,
                       int agent_id)
{
    if (agent_id < 0 || agent_id >= static_cast<int>(is_mutable_agent.size()) ||
        is_mutable_agent[agent_id]) {
        return;
    }

    is_mutable_agent[agent_id] = true;
    mutable_agents.push_back(agent_id);
}

void apply_greedy_free_agent_assignment(
    SharedEnvironment* env,
    const std::vector<int>& candidate_agents,
    const std::vector<TaskInfo>& tasks,
    int tail_weight,
    const std::chrono::steady_clock::time_point& endtime,
    ZoneCongestionPlanState& congestion_state,
    std::vector<int>& working_schedule,
    std::vector<int>& mutable_agents)
{
    mutable_agents.clear();
    std::vector<char> is_mutable_agent(std::max(0, env->num_of_agents), false);
    mutable_agents.reserve(candidate_agents.size());
    for (int agent_id : candidate_agents) {
        add_mutable_agent(mutable_agents, is_mutable_agent, agent_id);
    }

    std::set<int> available_task_indices;
    for (int task_idx = 0; task_idx < static_cast<int>(tasks.size()); ++task_idx) {
        available_task_indices.insert(task_idx);
    }

    std::vector<long> incumbent_cost_cache(tasks.size(), INF_COST);
    std::vector<char> incumbent_cost_ready(tasks.size(), false);
    auto incumbent_cost = [&](int task_idx) -> long {
        if (task_idx < 0 || task_idx >= static_cast<int>(tasks.size())) {
            return INF_COST;
        }
        if (incumbent_cost_ready[task_idx]) {
            return incumbent_cost_cache[task_idx];
        }

        incumbent_cost_ready[task_idx] = true;
        int owner = tasks[task_idx].owner;
        if (owner < 0 || owner >= env->num_of_agents) {
            return incumbent_cost_cache[task_idx];
        }

        CostEstimate cost = task_cost(env, owner, tasks[task_idx].task_id,
                                      INF_COST, tail_weight);
        incumbent_cost_cache[task_idx] = cost.full;
        return cost.full;
    };

    for (int agent_id : candidate_agents) {
        if (available_task_indices.empty() ||
            std::chrono::steady_clock::now() > endtime) {
            break;
        }

        int current_task = current_task_for_agent(env, agent_id);
        bool free_agent = current_task == -1;
        int best_task_idx = -1;
        long best_score = INF_COST;
        int evals = 0;

        for (int task_idx : available_task_indices) {
            if ((evals % TIME_CHECK_PERIOD) == 0 &&
                std::chrono::steady_clock::now() > endtime) {
                break;
            }

            const TaskInfo& task = tasks[task_idx];
            long cutoff = best_score >= INF_COST / 8
                ? INF_COST
                : add_cost(best_score,
                           TaskScheduler::GLOBAL_ASSIGNMENT_CONTINUITY_BONUS *
                               SCORE_SCALE);
            CostEstimate estimate = task_cost(env, agent_id, task.task_id,
                                              cutoff, tail_weight);
            if (estimate.full >= INF_COST / 8) {
                ++evals;
                continue;
            }

            int owner = task.owner;
            if (owner != -1 && owner != agent_id) {
                long old_cost = incumbent_cost(task_idx);
                if (add_cost(estimate.full, steal_margin(old_cost)) >= old_cost) {
                    ++evals;
                    continue;
                }
            }

            long score = estimate.score;
            if (task.task_id == current_task || owner == agent_id) {
                score = add_cost(
                    score,
                    -TaskScheduler::GLOBAL_ASSIGNMENT_CONTINUITY_BONUS *
                        SCORE_SCALE);
            } else if (owner != -1) {
                score = add_cost(score, ASSIGNED_TASK_PENALTY * SCORE_SCALE);
            }
            if (free_agent) {
                score = add_cost(score, congestion_state.penalty(task.task_id));
            }
            score = clamp_cost(score);

            if (score < best_score ||
                (score == best_score && task.task_id == current_task)) {
                best_score = score;
                best_task_idx = task_idx;
            }
            ++evals;
        }

        if (best_task_idx != -1) {
            const TaskInfo& task = tasks[best_task_idx];
            if (task.owner >= 0 && task.owner < env->num_of_agents &&
                task.owner != agent_id) {
                working_schedule[task.owner] = -1;
                add_mutable_agent(mutable_agents, is_mutable_agent, task.owner);
            }

            working_schedule[agent_id] = task.task_id;
            available_task_indices.erase(best_task_idx);
            if (free_agent) {
                congestion_state.reserve(task.task_id);
            }
        } else if (free_agent || is_unopened_task(env, current_task)) {
            working_schedule[agent_id] = -1;
        }
    }
}

int assignment_priority(const SharedEnvironment* env, int agent_id, int task_id)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end()) {
        return 0;
    }

    const Task& task = task_it->second;
    int current_task = current_task_for_agent(env, agent_id);
    if (task.idx_next_loc > 0 && current_task == task_id) {
        return 3;
    }
    if (task.agent_assigned == agent_id) {
        return 2;
    }
    if (current_task == task_id) {
        return 1;
    }
    return 0;
}

void repair_schedule(SharedEnvironment* env, std::vector<int>& schedule,
                     const std::vector<int>* live_schedule = nullptr)
{
    if (schedule.size() != static_cast<size_t>(env->num_of_agents)) {
        schedule.assign(env->num_of_agents, -1);
    }

    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id) {
        int current_task = current_task_for_agent(env, agent_id);
        auto task_it = env->task_pool.find(current_task);
        if (task_it != env->task_pool.end() && task_it->second.idx_next_loc > 0) {
            if (live_schedule != nullptr &&
                agent_id < static_cast<int>(live_schedule->size()) &&
                (*live_schedule)[agent_id] != current_task) {
                continue;
            }
            schedule[agent_id] = current_task;
        }
    }

    std::unordered_map<int, int> holder;
    holder.reserve(schedule.size());

    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id) {
        int task_id = schedule[agent_id];
        if (task_id == -1) {
            continue;
        }

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_it->second.locations.empty() ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size())) {
            schedule[agent_id] = -1;
            continue;
        }

        const Task& task = task_it->second;
        int current_task = current_task_for_agent(env, agent_id);
        if (task.idx_next_loc > 0 && task.agent_assigned != agent_id &&
            current_task != task_id) {
            schedule[agent_id] = -1;
            continue;
        }

        auto inserted = holder.emplace(task_id, agent_id);
        if (inserted.second) {
            continue;
        }

        int kept_agent = inserted.first->second;
        int kept_priority = assignment_priority(env, kept_agent, task_id);
        int new_priority = assignment_priority(env, agent_id, task_id);
        if (new_priority > kept_priority) {
            schedule[kept_agent] = -1;
            inserted.first->second = agent_id;
        } else {
            schedule[agent_id] = -1;
        }
    }
}

void publish_schedule(SharedEnvironment* env,
                      const std::vector<int>& snapshot_schedule,
                      const std::vector<int>& desired_schedule,
                      const std::vector<int>& mutable_agents,
                      std::vector<int>& proposed_schedule,
                      const std::unordered_map<int, int>* task_owner_by_id = nullptr)
{
    bool replace_whole_schedule =
        proposed_schedule.size() != static_cast<size_t>(env->num_of_agents);
    std::vector<int> live_schedule = proposed_schedule;
    if (replace_whole_schedule) {
        live_schedule = snapshot_schedule;
    }
    if (live_schedule.size() != static_cast<size_t>(env->num_of_agents)) {
        live_schedule.assign(env->num_of_agents, -1);
    }

    std::vector<int> final_schedule = live_schedule;
    if (desired_schedule.size() == static_cast<size_t>(env->num_of_agents)) {
        std::unordered_map<int, int> live_owner;
        live_owner.reserve(live_schedule.size());
        for (int agent_id = 0; agent_id < static_cast<int>(live_schedule.size()); ++agent_id) {
            int task_id = live_schedule[agent_id];
            if (task_id != -1 && live_owner.find(task_id) == live_owner.end()) {
                live_owner.emplace(task_id, agent_id);
            }
        }

        for (int agent_id : mutable_agents) {
            if (agent_id < 0 || agent_id >= env->num_of_agents) {
                continue;
            }

            int task_id = desired_schedule[agent_id];
            if (task_id != -1 && task_owner_by_id != nullptr) {
                auto owner_it = task_owner_by_id->find(task_id);
                if (owner_it == task_owner_by_id->end()) {
                    if (agent_id >= static_cast<int>(live_schedule.size()) ||
                        live_schedule[agent_id] != task_id) {
                        continue;
                    }
                } else {
                    int snapshot_owner = owner_it->second;
                    auto live_owner_it = live_owner.find(task_id);
                    if (snapshot_owner >= 0) {
                        if (snapshot_owner >= static_cast<int>(live_schedule.size()) ||
                            live_schedule[snapshot_owner] != task_id) {
                            continue;
                        }
                    } else if (live_owner_it != live_owner.end() &&
                               live_owner_it->second != agent_id) {
                        continue;
                    }
                }
            }

            final_schedule[agent_id] = task_id;
        }
    }

    repair_schedule(env, final_schedule, &live_schedule);

    if (replace_whole_schedule) {
        proposed_schedule = final_schedule;
        return;
    }

    for (int agent_id : mutable_agents) {
        if (agent_id >= 0 && agent_id < env->num_of_agents) {
            proposed_schedule[agent_id] = final_schedule[agent_id];
        }
    }
}

void apply_assignment(SharedEnvironment* env,
                      const std::vector<int>& candidate_agents,
                      const std::vector<TaskInfo>& tasks,
                      const std::vector<int>& task_by_agent,
                      std::vector<int>& proposed_schedule)
{
    std::unordered_map<int, int> matched_agent_by_task;
    matched_agent_by_task.reserve(task_by_agent.size());

    for (int agent_idx = 0; agent_idx < static_cast<int>(task_by_agent.size()); ++agent_idx) {
        int task_idx = task_by_agent[agent_idx];
        if (task_idx < 0 || task_idx >= static_cast<int>(tasks.size())) {
            continue;
        }
        matched_agent_by_task[tasks[task_idx].task_id] = candidate_agents[agent_idx];
    }

    for (int agent_idx = 0; agent_idx < static_cast<int>(task_by_agent.size()); ++agent_idx) {
        int task_idx = task_by_agent[agent_idx];
        if (task_idx < 0 || task_idx >= static_cast<int>(tasks.size())) {
            continue;
        }

        const TaskInfo& task = tasks[task_idx];
        int new_agent = candidate_agents[agent_idx];
        if (task.owner >= 0 && task.owner < env->num_of_agents &&
            task.owner != new_agent) {
            proposed_schedule[task.owner] = -1;
        }
    }

    for (int agent_idx = 0; agent_idx < static_cast<int>(task_by_agent.size()); ++agent_idx) {
        int task_idx = task_by_agent[agent_idx];
        if (task_idx < 0 || task_idx >= static_cast<int>(tasks.size())) {
            continue;
        }
        proposed_schedule[candidate_agents[agent_idx]] = tasks[task_idx].task_id;
    }

    for (int agent_idx = 0; agent_idx < static_cast<int>(candidate_agents.size()); ++agent_idx) {
        if (agent_idx < static_cast<int>(task_by_agent.size()) &&
            task_by_agent[agent_idx] >= 0 &&
            task_by_agent[agent_idx] < static_cast<int>(tasks.size())) {
            continue;
        }

        int agent_id = candidate_agents[agent_idx];
        int current_task = current_task_for_agent(env, agent_id);
        auto matched_it = matched_agent_by_task.find(current_task);
        if (matched_it != matched_agent_by_task.end() && matched_it->second != agent_id) {
            proposed_schedule[agent_id] = -1;
        }
    }

    repair_schedule(env, proposed_schedule);
}

} // namespace

void TaskScheduler::initialize(int preprocess_time_limit)
{
    // Half of the entry preprocessing budget for scheduler-specific init,
    // -SCHEDULER_TIMELIMIT_TOLERANCE for clock skew tolerance.
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;

    // Delegate init to the default. Currently this only seeds an RNG with 0,
    // but keeping the call avoids depending on that internal detail. We do
    // NOT modify default_planner; calling its public functions is permitted.
    DefaultPlanner::schedule_initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    // Teacher quality is the priority on this branch, so use the full scheduler
    // call budget (minus the default tolerance) instead of the old half-budget.
    int limit = std::max(1, time_limit - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    auto endtime = std::chrono::steady_clock::now()
                 + std::chrono::milliseconds(limit);

    std::vector<int> snapshot_schedule;
    if (env->curr_task_schedule.size() == static_cast<size_t>(env->num_of_agents)) {
        snapshot_schedule = env->curr_task_schedule;
    } else {
        snapshot_schedule.assign(env->num_of_agents, -1);
    }
    std::vector<int> working_schedule = snapshot_schedule;

    if constexpr (!TaskScheduler::TEACHER_ENABLED) {
        publish_schedule(env, snapshot_schedule, working_schedule, {},
                         proposed_schedule);
        return;
    }

    std::unordered_map<int, int> schedule_owner;
    schedule_owner.reserve(env->num_of_agents);
    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id) {
        int task_id = current_task_for_agent(env, agent_id);
        if (task_id != -1 && schedule_owner.find(task_id) == schedule_owner.end()) {
            schedule_owner.emplace(task_id, agent_id);
        }
    }

    int horizon_ticks = communication_horizon_ticks(env);
    std::vector<int> assigned_unopened_agents;
    std::vector<int> free_agents;
    assigned_unopened_agents.reserve(env->num_of_agents);
    free_agents.reserve(env->num_of_agents);

    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id) {
        int current_task = current_task_for_agent(env, agent_id);
        if (current_task == -1) {
            free_agents.push_back(agent_id);
        } else if (can_reassign_unopened_task(env, agent_id, current_task,
                                              horizon_ticks)) {
            assigned_unopened_agents.push_back(agent_id);
        }
    }

    std::vector<int> candidate_agents;
    candidate_agents.reserve(assigned_unopened_agents.size() + free_agents.size());
    candidate_agents.insert(candidate_agents.end(),
                            assigned_unopened_agents.begin(),
                            assigned_unopened_agents.end());
    candidate_agents.insert(candidate_agents.end(), free_agents.begin(), free_agents.end());

    if (candidate_agents.empty()) {
        publish_schedule(env, snapshot_schedule, working_schedule, {},
                         proposed_schedule);
        return;
    }

    int tail_weight = tail_weight_percent(env);
    std::vector<int> available_task_ids;
    available_task_ids.reserve(env->task_pool.size());

    for (const auto& task_pair : env->task_pool) {
        int task_id = task_pair.first;
        const Task& task = task_pair.second;
        if (task.idx_next_loc != 0 || task.locations.empty()) {
            continue;
        }

        int owner = task_owner_for_current_schedule(env, task_id, task, schedule_owner);
        bool task_is_available = owner == -1 ||
            (owner >= 0 && owner < env->num_of_agents &&
             can_reassign_unopened_task(env, owner, task_id, horizon_ticks));

        if (task_is_available) {
            available_task_ids.push_back(task_id);
        }
    }

    if (available_task_ids.empty()) {
        publish_schedule(env, snapshot_schedule, working_schedule, {},
                         proposed_schedule);
        return;
    }

    std::sort(available_task_ids.begin(), available_task_ids.end());
    bool use_global_hungarian = should_use_global_hungarian_path(
        env, static_cast<int>(candidate_agents.size()),
        static_cast<int>(available_task_ids.size()));

    ZoneCongestionPlanState congestion_state;
    if (use_global_hungarian) {
        congestion_state.build(env, endtime, effective_congestion_coef(env));
    }

    std::vector<TaskInfo> tasks;
    tasks.reserve(available_task_ids.size());

    for (int task_id : available_task_ids) {
        const Task& task = env->task_pool.at(task_id);
        int owner = task_owner_for_current_schedule(env, task_id, task, schedule_owner);
        TaskInfo info;
        info.task_id = task_id;
        info.owner = owner;
        info.pickup = task.locations.front();
        info.tail_score = task_tail_score(env, task, tail_weight);
        info.congestion_penalty = use_global_hungarian
            ? congestion_state.penalty(task_id)
            : 0;
        tasks.push_back(info);
    }

    std::unordered_map<int, int> task_owner_by_id;
    task_owner_by_id.reserve(tasks.size());
    for (const TaskInfo& task : tasks) {
        task_owner_by_id[task.task_id] = task.owner;
    }

    if (use_global_hungarian) {
        std::vector<int> task_by_agent =
            solve_exact_assignment(env, candidate_agents, tasks, tail_weight);
        enforce_assignment_hysteresis(env, candidate_agents, tasks, tail_weight,
                                      task_by_agent);
        apply_assignment(env, candidate_agents, tasks, task_by_agent, working_schedule);
        publish_schedule(env, snapshot_schedule, working_schedule, candidate_agents,
                         proposed_schedule, &task_owner_by_id);
        return;
    }

    ZoneCongestionPlanState game_congestion_state;
    game_congestion_state.build(env, endtime, TaskScheduler::GAME_CONGESTION_COEF);
    std::vector<int> mutable_agents;
    apply_greedy_free_agent_assignment(env, candidate_agents, tasks, tail_weight,
                                       endtime, game_congestion_state,
                                       working_schedule, mutable_agents);
    publish_schedule(env, snapshot_schedule, working_schedule, mutable_agents,
                     proposed_schedule, &task_owner_by_id);
}
