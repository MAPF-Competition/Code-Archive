#include "lite_map_runtime.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "clearance_guidance.h"
#include "const.h"
#include "evaluation_map_switches.h"
#include "flow.h"
#include "heuristics.h"
#include "iron_solution2_lite.h"
#include "map_strategy.h"
#include "orz_bottleneck.h"
#include "pibt.h"
#include "traffic_flow_price.h"
#include "utils.h"

namespace LiteMapRuntime {
namespace {

using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
using TimePoint = std::chrono::steady_clock::time_point;

struct SchedulerState
{
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    std::unordered_map<int, int> task_assignment_start;
    std::unordered_map<int, int> task_assignment_agent;
    std::mt19937 rng{0};
    bool city_connectivity_initialized = false;
    std::string city_map_name;
    int city_rows = 0;
    int city_cols = 0;
    std::vector<int> city_component_id;
};

struct PlannerState
{
    std::string map_name;
    int rows = 0;
    int cols = 0;
    int agents = 0;
    std::unique_ptr<DefaultPlanner::TrajLNS> traj;
    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<int> ids;
    std::vector<int> dummy_goals;
    std::vector<int> clearance_penalty;
    std::vector<int> stationary_penalty;
    std::vector<int> location_pressure;
    std::vector<double> priority;
    std::vector<double> base_priority;
    std::vector<int> guide_deviation;
    std::vector<int> goal_endpoint;
    std::vector<std::vector<int>> local_solution_prefix;
    std::vector<bool> orz_solution2_active_mask;
    std::vector<int> orz_solution2_seed_rank;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<DefaultPlanner::DCR> decided;
    std::vector<bool> occupied;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::mt19937 rng{0};
    int warehouse_refresh_cursor = 0;
    int local_solution_window = 0;
};

SchedulerState scheduler_state;
PlannerState planner_state;

struct LitePIBTCandidate
{
    int location = -1;
    int heuristic = std::numeric_limits<int>::max();
    int soft_penalty = 0;
    unsigned int tie_breaker = 0;
};

struct SearchRecord
{
    int location = -1;
    int g = std::numeric_limits<int>::max();
    int h = std::numeric_limits<int>::max();
    int flow_cost = std::numeric_limits<int>::max();
    int parent = -1;
};

struct SearchOpen
{
    int location = -1;
    int g = 0;
    int h = 0;
    int flow_cost = 0;
    int priority = 0;
    int tie_breaker = 0;
};

struct SearchOpenCompare
{
    bool operator()(const SearchOpen& lhs, const SearchOpen& rhs) const
    {
        if (lhs.priority != rhs.priority)
            return lhs.priority > rhs.priority;
        if (lhs.flow_cost != rhs.flow_cost)
            return lhs.flow_cost > rhs.flow_cost;
        if (lhs.g != rhs.g)
            return lhs.g > rhs.g;
        return lhs.tie_breaker > rhs.tie_breaker;
    }
};

bool same_planner_signature(const SharedEnvironment* env)
{
    return env != nullptr &&
           planner_state.traj != nullptr &&
           planner_state.map_name == env->map_name &&
           planner_state.rows == env->rows &&
           planner_state.cols == env->cols &&
           planner_state.agents == env->num_of_agents;
}

bool agent_has_goal(const SharedEnvironment* env, int agent)
{
    return env != nullptr &&
           agent >= 0 &&
           agent < static_cast<int>(env->goal_locations.size()) &&
           !env->goal_locations[agent].empty();
}

int runtime_time(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(env->system_timestep, env->curr_timestep);
}

int location_degree(const SharedEnvironment* env, int location)
{
    if (env == nullptr || location < 0 ||
        location >= static_cast<int>(env->map.size()) ||
        env->map[location] != 0)
    {
        return 0;
    }

    int degree = 0;
    const int candidates[4] = {
        location + 1,
        location + env->cols,
        location - 1,
        location - env->cols
    };
    for (int next : candidates)
    {
        if (next >= 0 &&
            next < static_cast<int>(env->map.size()) &&
            DefaultPlanner::validateMove(location, next, env))
        {
            degree++;
        }
    }
    return degree;
}

bool is_boundary_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return true;
    const int row = location / env->cols;
    const int col = location % env->cols;
    return row == 0 || col == 0 || row + 1 == env->rows || col + 1 == env->cols;
}

State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env->cols;
    else if (state.orientation == 2)
        delta = -1;
    else
        delta = -env->cols;

    const int next_loc = state.location + delta;
    if (next_loc >= 0 &&
        next_loc < static_cast<int>(env->map.size()) &&
        DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

std::vector<int> compute_local_reachable_distances(
    const SharedEnvironment* env,
    int start,
    int max_radius)
{
    std::vector<int> distances;
    if (env == nullptr ||
        start < 0 ||
        start >= static_cast<int>(env->map.size()) ||
        env->map[start] != 0 ||
        max_radius < 0)
    {
        return distances;
    }

    distances.assign(env->map.size(), -1);
    std::deque<int> open;
    distances[start] = 0;
    open.push_back(start);

    while (!open.empty())
    {
        const int current = open.front();
        open.pop_front();
        const int current_dist = distances[current];
        if (current_dist >= max_radius)
            continue;

        const int neighbors[4] = {
            current + 1,
            current + env->cols,
            current - 1,
            current - env->cols
        };
        for (int next : neighbors)
        {
            if (next < 0 ||
                next >= static_cast<int>(env->map.size()) ||
                distances[next] != -1 ||
                !DefaultPlanner::validateMove(current, next, env))
            {
                continue;
            }

            distances[next] = current_dist + 1;
            open.push_back(next);
        }
    }

    return distances;
}

void initialize_city_connectivity(SharedEnvironment* env)
{
    if (env == nullptr || !DefaultPlanner::is_city_map(env))
        return;

    if (scheduler_state.city_connectivity_initialized &&
        scheduler_state.city_map_name == env->map_name &&
        scheduler_state.city_rows == env->rows &&
        scheduler_state.city_cols == env->cols)
    {
        return;
    }

    scheduler_state.city_connectivity_initialized = true;
    scheduler_state.city_map_name = env->map_name;
    scheduler_state.city_rows = env->rows;
    scheduler_state.city_cols = env->cols;
    scheduler_state.city_component_id.assign(env->map.size(), -1);

    std::deque<int> open;
    int next_component = 0;
    for (int start = 0; start < static_cast<int>(env->map.size()); start++)
    {
        if (env->map[start] != 0 ||
            scheduler_state.city_component_id[start] != -1)
        {
            continue;
        }

        scheduler_state.city_component_id[start] = next_component;
        open.push_back(start);
        while (!open.empty())
        {
            const int current = open.front();
            open.pop_front();

            const int candidates[4] = {
                current + 1,
                current + env->cols,
                current - 1,
                current - env->cols
            };
            for (int next : candidates)
            {
                if (next < 0 ||
                    next >= static_cast<int>(env->map.size()) ||
                    !DefaultPlanner::validateMove(current, next, env) ||
                    scheduler_state.city_component_id[next] != -1)
                {
                    continue;
                }
                scheduler_state.city_component_id[next] = next_component;
                open.push_back(next);
            }
        }

        next_component++;
    }
}

int city_component_for_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr ||
        !scheduler_state.city_connectivity_initialized ||
        location < 0 ||
        location >= static_cast<int>(scheduler_state.city_component_id.size()))
    {
        return -1;
    }
    return scheduler_state.city_component_id[location];
}

void refresh_assignment_tracking(SharedEnvironment* env)
{
    const int now = runtime_time(env);
    std::unordered_set<int> active_tasks;
    for (int agent = 0;
         agent < env->num_of_agents &&
         agent < static_cast<int>(env->curr_task_schedule.size());
         agent++)
    {
        const int task_id = env->curr_task_schedule[agent];
        if (task_id < 0)
            continue;

        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_it->second.t_completed >= 0)
            continue;

        active_tasks.insert(task_id);
        if (!scheduler_state.task_assignment_start.count(task_id) ||
            scheduler_state.task_assignment_agent[task_id] != agent)
        {
            scheduler_state.task_assignment_start[task_id] = now;
            scheduler_state.task_assignment_agent[task_id] = agent;
        }
    }

    for (auto it = scheduler_state.task_assignment_start.begin();
         it != scheduler_state.task_assignment_start.end();)
    {
        if (!active_tasks.count(it->first))
        {
            scheduler_state.task_assignment_agent.erase(it->first);
            it = scheduler_state.task_assignment_start.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

void sanitize_free_sets(SharedEnvironment* env)
{
    for (auto it = scheduler_state.free_tasks.begin();
         it != scheduler_state.free_tasks.end();)
    {
        const auto task_it = env->task_pool.find(*it);
        if (task_it == env->task_pool.end() ||
            task_it->second.t_completed >= 0 ||
            task_it->second.idx_next_loc >= static_cast<int>(task_it->second.locations.size()) ||
            task_it->second.agent_assigned != -1)
        {
            it = scheduler_state.free_tasks.erase(it);
        }
        else
        {
            ++it;
        }
    }

    for (auto it = scheduler_state.free_agents.begin();
         it != scheduler_state.free_agents.end();)
    {
        const int agent = *it;
        if (agent < 0 || agent >= env->num_of_agents ||
            agent >= static_cast<int>(env->curr_task_schedule.size()) ||
            env->curr_task_schedule[agent] != -1)
        {
            it = scheduler_state.free_agents.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

int city_block_size(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 16;
    return env->rows >= 200 || env->cols >= 200 ? 16 : 8;
}

int city_block_cols(const SharedEnvironment* env)
{
    const int block_size = city_block_size(env);
    return std::max(1, (env->cols + block_size - 1) / block_size);
}

int city_block_rows(const SharedEnvironment* env)
{
    const int block_size = city_block_size(env);
    return std::max(1, (env->rows + block_size - 1) / block_size);
}

int city_block_id_for_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return 0;
    const int block_size = city_block_size(env);
    const int rows = city_block_rows(env);
    const int cols = city_block_cols(env);
    const int row = std::max(0, std::min(env->rows - 1, location / env->cols));
    const int col = std::max(0, std::min(env->cols - 1, location % env->cols));
    const int block_row = std::max(0, std::min(rows - 1, row / block_size));
    const int block_col = std::max(0, std::min(cols - 1, col / block_size));
    return block_row * cols + block_col;
}

int warehouse_block_size(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 20;
    return env->cols >= 400 ? 20 : 16;
}

int warehouse_block_cols(const SharedEnvironment* env)
{
    const int block_size = warehouse_block_size(env);
    return std::max(1, (env->cols + block_size - 1) / block_size);
}

int warehouse_block_rows(const SharedEnvironment* env)
{
    const int block_size = warehouse_block_size(env);
    return std::max(1, (env->rows + block_size - 1) / block_size);
}

int warehouse_block_id_for_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return 0;
    const int block_size = warehouse_block_size(env);
    const int rows = warehouse_block_rows(env);
    const int cols = warehouse_block_cols(env);
    const int row = std::max(0, std::min(env->rows - 1, location / env->cols));
    const int col = std::max(0, std::min(env->cols - 1, location % env->cols));
    const int block_row = std::max(0, std::min(rows - 1, row / block_size));
    const int block_col = std::max(0, std::min(cols - 1, col / block_size));
    return block_row * cols + block_col;
}

int task_location_at_offset(const SharedEnvironment* env, int task_id, int offset)
{
    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
        return -1;
    const Task& task = task_it->second;
    const int index = task.idx_next_loc + offset;
    if (index < 0 || index >= static_cast<int>(task.locations.size()))
        return -1;
    return task.locations[index];
}

int city_task_score(const SharedEnvironment* env,
                    int agent,
                    int task_id,
                    const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
                    const std::vector<int>& assigned_goal_load,
                    const std::vector<int>& pending_task_load)
{
    if (env == nullptr || agent < 0 || agent >= static_cast<int>(env->curr_states.size()))
        return INT_MAX;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return INT_MAX;

    int score = 0;
    int current = env->curr_states[agent].location;
    int current_component = city_component_for_location(env, current);
    if (current_component < 0)
        return INT_MAX;

    const int first_component = city_component_for_location(env, first);
    if (first_component != current_component)
        return INT_MAX;

    score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, first) * 8;
    score += DefaultPlanner::traffic_flow_route_price(traffic_context, current, first) * 2;

    current = first;
    for (int offset = 1;; offset++)
    {
        const int next = task_location_at_offset(env, task_id, offset);
        if (next < 0)
            break;
        if (city_component_for_location(env, next) != current_component)
            return INT_MAX;
        score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, next) * 3;
        score += DefaultPlanner::traffic_flow_route_price(traffic_context, current, next);
        current = next;
        current_component = city_component_for_location(env, next);
    }

    const int block = city_block_id_for_location(env, first);
    if (block >= 0 && block < static_cast<int>(assigned_goal_load.size()))
    {
        score += assigned_goal_load[block] * 4;
        score += pending_task_load[block];
    }

    score += DefaultPlanner::traffic_flow_task_price(env, traffic_context, task_id);

    const auto task_it = env->task_pool.find(task_id);
    if (task_it != env->task_pool.end() && task_it->second.t_revealed >= 0)
    {
        const int age = std::max(0, runtime_time(env) - task_it->second.t_revealed);
        score -= std::min(32, age / 20);
    }

    return score;
}

int warehouse_task_score(const SharedEnvironment* env,
                         int agent,
                         int task_id,
                         const std::vector<int>& assigned_goal_load)
{
    if (env == nullptr || agent < 0 || agent >= static_cast<int>(env->curr_states.size()))
        return INT_MAX;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return INT_MAX;

    int score = 0;
    int current = env->curr_states[agent].location;
    score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, first) * 8;

    current = first;
    for (int offset = 1;; offset++)
    {
        const int next = task_location_at_offset(env, task_id, offset);
        if (next < 0)
            break;
        score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, next) * 3;
        current = next;
    }

    const int block = warehouse_block_id_for_location(env, first);
    if (block >= 0 && block < static_cast<int>(assigned_goal_load.size()))
        score += assigned_goal_load[block] * 4;

    const auto task_it = env->task_pool.find(task_id);
    if (task_it != env->task_pool.end() && task_it->second.t_revealed >= 0)
    {
        const int age = std::max(0, runtime_time(env) - task_it->second.t_revealed);
        score -= std::min(24, age / 20);
    }

    return score;
}

int orz_task_score(const SharedEnvironment* env, int agent, int task_id)
{
    if (env == nullptr || agent < 0 || agent >= static_cast<int>(env->curr_states.size()))
        return INT_MAX;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return INT_MAX;

    int score = 0;
    int current = env->curr_states[agent].location;
    score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, first) * 8;

    current = first;
    for (int offset = 1;; offset++)
    {
        const int next = task_location_at_offset(env, task_id, offset);
        if (next < 0)
            break;
        score += DefaultPlanner::get_h(const_cast<SharedEnvironment*>(env), current, next) * 3;
        current = next;
    }

    const auto task_it = env->task_pool.find(task_id);
    if (task_it != env->task_pool.end() && task_it->second.t_revealed >= 0)
    {
        const int age = std::max(0, runtime_time(env) - task_it->second.t_revealed);
        score -= std::min(36, age / 15);
    }
    return score;
}

void collect_city_task_candidates(const SharedEnvironment* env,
                                  int agent_location,
                                  const std::vector<std::vector<int>>& task_buckets,
                                  std::vector<int>& candidates)
{
    candidates.clear();
    if (env == nullptr || task_buckets.empty())
        return;

    const int rows = city_block_rows(env);
    const int cols = city_block_cols(env);
    const int block = city_block_id_for_location(env, agent_location);
    const int origin_row = block / cols;
    const int origin_col = block % cols;
    constexpr int kMaxCandidates = 128;

    for (int radius = 0;
         radius < std::max(rows, cols) &&
         static_cast<int>(candidates.size()) < kMaxCandidates;
         radius++)
    {
        for (int br = origin_row - radius;
             br <= origin_row + radius &&
             static_cast<int>(candidates.size()) < kMaxCandidates;
             br++)
        {
            if (br < 0 || br >= rows)
                continue;
            for (int bc = origin_col - radius;
                 bc <= origin_col + radius &&
                 static_cast<int>(candidates.size()) < kMaxCandidates;
                 bc++)
            {
                if (bc < 0 || bc >= cols)
                    continue;
                if (radius > 0 &&
                    std::abs(br - origin_row) != radius &&
                    std::abs(bc - origin_col) != radius)
                {
                    continue;
                }
                const int bucket = br * cols + bc;
                for (int task_id : task_buckets[bucket])
                {
                    if (!scheduler_state.free_tasks.count(task_id))
                        continue;
                    candidates.push_back(task_id);
                    if (static_cast<int>(candidates.size()) >= kMaxCandidates)
                        break;
                }
            }
        }
    }
}

void collect_warehouse_task_candidates(const SharedEnvironment* env,
                                       int agent_location,
                                       const std::vector<std::vector<int>>& task_buckets,
                                       std::vector<int>& candidates)
{
    candidates.clear();
    if (env == nullptr || task_buckets.empty())
        return;

    const int rows = warehouse_block_rows(env);
    const int cols = warehouse_block_cols(env);
    const int block = warehouse_block_id_for_location(env, agent_location);
    const int origin_row = block / cols;
    const int origin_col = block % cols;
    constexpr int kMaxCandidates = 128;

    for (int radius = 0;
         radius < std::max(rows, cols) &&
         static_cast<int>(candidates.size()) < kMaxCandidates;
         radius++)
    {
        for (int br = origin_row - radius;
             br <= origin_row + radius &&
             static_cast<int>(candidates.size()) < kMaxCandidates;
             br++)
        {
            if (br < 0 || br >= rows)
                continue;
            for (int bc = origin_col - radius;
                 bc <= origin_col + radius &&
                 static_cast<int>(candidates.size()) < kMaxCandidates;
                 bc++)
            {
                if (bc < 0 || bc >= cols)
                    continue;
                if (radius > 0 &&
                    std::abs(br - origin_row) != radius &&
                    std::abs(bc - origin_col) != radius)
                {
                    continue;
                }
                const int bucket = br * cols + bc;
                for (int task_id : task_buckets[bucket])
                {
                    if (!scheduler_state.free_tasks.count(task_id))
                        continue;
                    candidates.push_back(task_id);
                    if (static_cast<int>(candidates.size()) >= kMaxCandidates)
                        break;
                }
            }
        }
    }
}

void collect_orz_task_candidates(const SharedEnvironment* env,
                                 const DefaultPlanner::OrzRoadGraphContext& context,
                                 int agent_location,
                                 const std::vector<std::vector<int>>& task_buckets,
                                 std::vector<int>& candidates)
{
    candidates.clear();
    if (env == nullptr || task_buckets.empty())
        return;

    const int rows = std::max(1, context.zone_rows);
    const int cols = std::max(1, context.zone_cols);
    const int block = std::max(0, DefaultPlanner::orz_zone_for_location(context, agent_location));
    const int origin_row = block / cols;
    const int origin_col = block % cols;
    constexpr int kMaxCandidates = 96;

    for (int radius = 0;
         radius < std::max(rows, cols) &&
         static_cast<int>(candidates.size()) < kMaxCandidates;
         radius++)
    {
        for (int br = origin_row - radius;
             br <= origin_row + radius &&
             static_cast<int>(candidates.size()) < kMaxCandidates;
             br++)
        {
            if (br < 0 || br >= rows)
                continue;
            for (int bc = origin_col - radius;
                 bc <= origin_col + radius &&
                 static_cast<int>(candidates.size()) < kMaxCandidates;
                 bc++)
            {
                if (bc < 0 || bc >= cols)
                    continue;
                if (radius > 0 &&
                    std::abs(br - origin_row) != radius &&
                    std::abs(bc - origin_col) != radius)
                {
                    continue;
                }

                const int bucket = br * cols + bc;
                for (int task_id : task_buckets[bucket])
                {
                    if (!scheduler_state.free_tasks.count(task_id))
                        continue;
                    candidates.push_back(task_id);
                    if (static_cast<int>(candidates.size()) >= kMaxCandidates)
                        break;
                }
            }
        }
    }
}

void assign_city_tasks(SharedEnvironment* env,
                       const TimePoint& endtime,
                       std::vector<int>& proposed_schedule)
{
    if (env == nullptr || scheduler_state.free_agents.empty() || scheduler_state.free_tasks.empty())
        return;

    initialize_city_connectivity(env);
    const int rows = city_block_rows(env);
    const int cols = city_block_cols(env);
    const int block_count = rows * cols;
    const DefaultPlanner::TrafficFlowPriceContext traffic_context =
        DefaultPlanner::build_traffic_flow_price_context(env, env->curr_states);
    std::vector<std::vector<int>> task_buckets(block_count);
    std::vector<int> sorted_tasks(
        scheduler_state.free_tasks.begin(), scheduler_state.free_tasks.end());
    std::sort(sorted_tasks.begin(), sorted_tasks.end());
    std::vector<int> pending_task_load(block_count, 0);

    for (int task_id : sorted_tasks)
    {
        const int first = task_location_at_offset(env, task_id, 0);
        if (first < 0)
            continue;
        const int block = city_block_id_for_location(env, first);
        if (block >= 0 && block < block_count)
        {
            task_buckets[block].push_back(task_id);
            pending_task_load[block]++;
        }
    }

    std::vector<int> free_block_load(block_count, 0);
    for (int agent : scheduler_state.free_agents)
    {
        if (agent < 0 || agent >= static_cast<int>(env->curr_states.size()))
            continue;
        const int block = city_block_id_for_location(env, env->curr_states[agent].location);
        if (block >= 0 && block < block_count)
            free_block_load[block]++;
    }

    std::vector<int> agents(
        scheduler_state.free_agents.begin(), scheduler_state.free_agents.end());
    std::sort(agents.begin(), agents.end(), [&](int lhs, int rhs) {
        const int lb = city_block_id_for_location(env, env->curr_states[lhs].location);
        const int rb = city_block_id_for_location(env, env->curr_states[rhs].location);
        const int ll = lb >= 0 && lb < block_count ? free_block_load[lb] : 0;
        const int rl = rb >= 0 && rb < block_count ? free_block_load[rb] : 0;
        if (ll != rl)
            return ll > rl;
        return lhs < rhs;
    });

    std::vector<int> assigned_goal_load(block_count, 0);
    std::vector<int> candidates;
    for (int agent : agents)
    {
        if (Clock::now() > endtime || scheduler_state.free_tasks.empty())
            break;
        if (!scheduler_state.free_agents.count(agent) || env->curr_task_schedule[agent] != -1)
            continue;

        collect_city_task_candidates(
            env, env->curr_states[agent].location, task_buckets, candidates);
        if (candidates.empty())
        {
            const int fallback_count = std::min(128, static_cast<int>(sorted_tasks.size()));
            for (int index = 0; index < fallback_count; index++)
            {
                const int task_id = sorted_tasks[index];
                if (scheduler_state.free_tasks.count(task_id))
                    candidates.push_back(task_id);
            }
        }

        int best_task = -1;
        int best_score = INT_MAX;
        int checked = 0;
        for (int task_id : candidates)
        {
            if ((checked++ % 32) == 0 && Clock::now() > endtime)
                break;
            if (!scheduler_state.free_tasks.count(task_id))
                continue;

            const int score = city_task_score(
                env, agent, task_id, traffic_context, assigned_goal_load, pending_task_load);
            if (score < best_score || (score == best_score && task_id < best_task))
            {
                best_score = score;
                best_task = task_id;
            }
        }

        if (best_task < 0)
            continue;

        proposed_schedule[agent] = best_task;
        scheduler_state.free_agents.erase(agent);
        scheduler_state.free_tasks.erase(best_task);
        scheduler_state.task_assignment_start[best_task] = runtime_time(env);
        scheduler_state.task_assignment_agent[best_task] = agent;

        const int first = task_location_at_offset(env, best_task, 0);
        const int block = city_block_id_for_location(env, first);
        if (block >= 0 && block < block_count)
        {
            assigned_goal_load[block]++;
            pending_task_load[block] = std::max(0, pending_task_load[block] - 1);
        }
    }
}

void assign_warehouse_tasks(SharedEnvironment* env,
                            const TimePoint& endtime,
                            std::vector<int>& proposed_schedule)
{
    if (env == nullptr || scheduler_state.free_agents.empty() || scheduler_state.free_tasks.empty())
        return;

    const int rows = warehouse_block_rows(env);
    const int cols = warehouse_block_cols(env);
    const int block_count = rows * cols;
    std::vector<std::vector<int>> task_buckets(block_count);
    std::vector<int> sorted_tasks(
        scheduler_state.free_tasks.begin(), scheduler_state.free_tasks.end());
    std::sort(sorted_tasks.begin(), sorted_tasks.end());

    for (int task_id : sorted_tasks)
    {
        const int first = task_location_at_offset(env, task_id, 0);
        if (first < 0)
            continue;
        const int block = warehouse_block_id_for_location(env, first);
        if (block >= 0 && block < block_count)
            task_buckets[block].push_back(task_id);
    }

    std::vector<int> free_block_load(block_count, 0);
    for (int agent : scheduler_state.free_agents)
    {
        if (agent < 0 || agent >= static_cast<int>(env->curr_states.size()))
            continue;
        const int block =
            warehouse_block_id_for_location(env, env->curr_states[agent].location);
        if (block >= 0 && block < block_count)
            free_block_load[block]++;
    }

    std::vector<int> agents(
        scheduler_state.free_agents.begin(), scheduler_state.free_agents.end());
    std::sort(agents.begin(), agents.end(), [&](int lhs, int rhs) {
        const int lb = warehouse_block_id_for_location(
            env, env->curr_states[lhs].location);
        const int rb = warehouse_block_id_for_location(
            env, env->curr_states[rhs].location);
        const int ll = lb >= 0 && lb < block_count ? free_block_load[lb] : 0;
        const int rl = rb >= 0 && rb < block_count ? free_block_load[rb] : 0;
        if (ll != rl)
            return ll > rl;
        return lhs < rhs;
    });

    std::vector<int> assigned_goal_load(block_count, 0);
    std::vector<int> candidates;
    for (int agent : agents)
    {
        if (Clock::now() > endtime || scheduler_state.free_tasks.empty())
            break;
        if (!scheduler_state.free_agents.count(agent) || env->curr_task_schedule[agent] != -1)
            continue;

        collect_warehouse_task_candidates(
            env, env->curr_states[agent].location, task_buckets, candidates);
        if (candidates.empty())
        {
            const int fallback_count =
                std::min(128, static_cast<int>(sorted_tasks.size()));
            for (int index = 0; index < fallback_count; index++)
            {
                const int task_id = sorted_tasks[index];
                if (scheduler_state.free_tasks.count(task_id))
                    candidates.push_back(task_id);
            }
        }

        int best_task = -1;
        int best_score = INT_MAX;
        int checked = 0;
        for (int task_id : candidates)
        {
            if ((checked++ % 32) == 0 && Clock::now() > endtime)
                break;
            if (!scheduler_state.free_tasks.count(task_id))
                continue;

            const int score =
                warehouse_task_score(env, agent, task_id, assigned_goal_load);
            if (score < best_score || (score == best_score && task_id < best_task))
            {
                best_score = score;
                best_task = task_id;
            }
        }

        if (best_task < 0)
            continue;

        proposed_schedule[agent] = best_task;
        scheduler_state.free_agents.erase(agent);
        scheduler_state.free_tasks.erase(best_task);
        scheduler_state.task_assignment_start[best_task] = runtime_time(env);
        scheduler_state.task_assignment_agent[best_task] = agent;

        const int first = task_location_at_offset(env, best_task, 0);
        const int block = warehouse_block_id_for_location(env, first);
        if (block >= 0 && block < block_count)
            assigned_goal_load[block]++;
    }
}

void assign_orz_tasks(SharedEnvironment* env,
                      const TimePoint& endtime,
                      std::vector<int>& proposed_schedule)
{
    if (env == nullptr || scheduler_state.free_agents.empty() || scheduler_state.free_tasks.empty())
        return;

    DefaultPlanner::initialize_orz_road_graph(env);
    const DefaultPlanner::OrzRoadGraphContext& context =
        DefaultPlanner::get_runtime_orz_road_graph_context();
    const int rows = std::max(1, context.zone_rows);
    const int cols = std::max(1, context.zone_cols);
    const int block_count = rows * cols;
    std::vector<std::vector<int>> task_buckets(block_count);
    std::vector<int> sorted_tasks(
        scheduler_state.free_tasks.begin(), scheduler_state.free_tasks.end());
    std::sort(sorted_tasks.begin(), sorted_tasks.end());

    for (int task_id : sorted_tasks)
    {
        const int first = task_location_at_offset(env, task_id, 0);
        if (first < 0)
            continue;
        const int block = DefaultPlanner::orz_zone_for_location(context, first);
        if (block >= 0 && block < block_count)
            task_buckets[block].push_back(task_id);
    }

    std::vector<int> agents(
        scheduler_state.free_agents.begin(), scheduler_state.free_agents.end());
    std::sort(agents.begin(), agents.end(), [&](int lhs, int rhs) {
        const int lblock = DefaultPlanner::orz_zone_for_location(
            context, env->curr_states[lhs].location);
        const int rblock = DefaultPlanner::orz_zone_for_location(
            context, env->curr_states[rhs].location);
        const int lload =
            lblock >= 0 && lblock < block_count ?
                static_cast<int>(task_buckets[lblock].size()) : 0;
        const int rload =
            rblock >= 0 && rblock < block_count ?
                static_cast<int>(task_buckets[rblock].size()) : 0;
        if (lload != rload)
            return lload < rload;
        return lhs < rhs;
    });

    std::vector<int> candidates;
    for (int agent : agents)
    {
        if (Clock::now() > endtime || scheduler_state.free_tasks.empty())
            break;
        if (!scheduler_state.free_agents.count(agent) || env->curr_task_schedule[agent] != -1)
            continue;

        collect_orz_task_candidates(
            env,
            context,
            env->curr_states[agent].location,
            task_buckets,
            candidates);
        if (candidates.empty())
        {
            const int fallback_count = std::min(96, static_cast<int>(sorted_tasks.size()));
            for (int index = 0; index < fallback_count; index++)
            {
                const int task_id = sorted_tasks[index];
                if (scheduler_state.free_tasks.count(task_id))
                    candidates.push_back(task_id);
            }
        }

        int best_task = -1;
        int best_score = INT_MAX;
        int checked = 0;
        for (int task_id : candidates)
        {
            if ((checked++ % 16) == 0 && Clock::now() > endtime)
                break;
            if (!scheduler_state.free_tasks.count(task_id))
                continue;
            const int score = orz_task_score(env, agent, task_id);
            if (score < best_score || (score == best_score && task_id < best_task))
            {
                best_score = score;
                best_task = task_id;
            }
        }

        if (best_task < 0)
            continue;

        proposed_schedule[agent] = best_task;
        scheduler_state.free_agents.erase(agent);
        scheduler_state.free_tasks.erase(best_task);
        scheduler_state.task_assignment_start[best_task] = runtime_time(env);
        scheduler_state.task_assignment_agent[best_task] = agent;
    }
}

int city_idle_target(const SharedEnvironment* env,
                     const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
                     const std::vector<unsigned char>& blocked_locations,
                     int agent)
{
    const int current = env->curr_states[agent].location;
    constexpr int kSearchRadius = 10;
    const std::vector<int> local_distances =
        compute_local_reachable_distances(env, current, kSearchRadius);
    if (local_distances.empty())
        return current;

    int best = current;
    int best_score = INT_MAX;
    int best_dist = 0;

    for (int dr = -kSearchRadius; dr <= kSearchRadius; dr++)
    {
        const int row = current / env->cols + dr;
        if (row < 0 || row >= env->rows)
            continue;
        const int remaining = kSearchRadius - std::abs(dr);
        for (int dc = -remaining; dc <= remaining; dc++)
        {
            const int col = current % env->cols + dc;
            if (col < 0 || col >= env->cols)
                continue;

            const int candidate = row * env->cols + col;
            if (candidate < 0 ||
                candidate >= static_cast<int>(env->map.size()) ||
                env->map[candidate] != 0 ||
                local_distances[candidate] < 0 ||
                (blocked_locations[candidate] && candidate != current))
            {
                continue;
            }

            const int degree = location_degree(env, candidate);
            if (degree <= 1)
                continue;

            const int dist = local_distances[candidate];
            const int location_price =
                DefaultPlanner::traffic_flow_location_price(traffic_context, candidate);
            int score = location_price * 8 + dist * 3;
            if (degree >= 3)
                score += 16;
            else
                score -= 4;
            if (is_boundary_location(env, candidate))
                score += 10;

            if (score < best_score || (score == best_score && dist < best_dist))
            {
                best = candidate;
                best_score = score;
                best_dist = dist;
            }
        }
    }

    return best;
}

int warehouse_idle_target(const SharedEnvironment* env,
                          const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
                          const std::vector<unsigned char>& blocked_locations,
                          int agent)
{
    const int current = env->curr_states[agent].location;
    constexpr int kSearchRadius = 10;
    const std::vector<int> local_distances =
        compute_local_reachable_distances(env, current, kSearchRadius);
    if (local_distances.empty())
        return current;

    int best = current;
    int best_score = INT_MAX;
    int best_dist = 0;

    for (int dr = -kSearchRadius; dr <= kSearchRadius; dr++)
    {
        const int row = current / env->cols + dr;
        if (row < 0 || row >= env->rows)
            continue;
        const int remaining = kSearchRadius - std::abs(dr);
        for (int dc = -remaining; dc <= remaining; dc++)
        {
            const int col = current % env->cols + dc;
            if (col < 0 || col >= env->cols)
                continue;

            const int candidate = row * env->cols + col;
            if (candidate < 0 ||
                candidate >= static_cast<int>(env->map.size()) ||
                env->map[candidate] != 0 ||
                local_distances[candidate] < 0 ||
                (blocked_locations[candidate] && candidate != current))
            {
                continue;
            }

            const int degree = location_degree(env, candidate);
            if (degree <= 1)
                continue;

            const int dist = local_distances[candidate];
            const int location_price =
                DefaultPlanner::traffic_flow_location_price(traffic_context, candidate);
            int score = location_price * 8 + dist * 3;
            if (degree >= 3)
                score += 18;
            else
                score -= 4;
            if (is_boundary_location(env, candidate))
                score += 8;

            if (score < best_score || (score == best_score && dist < best_dist))
            {
                best = candidate;
                best_score = score;
                best_dist = dist;
            }
        }
    }

    return best;
}

int orz_idle_target(const SharedEnvironment* env,
                    const DefaultPlanner::OrzRoadGraphContext& road_context,
                    const DefaultPlanner::TrafficFlowPriceContext& traffic_context,
                    const std::vector<unsigned char>& blocked_locations,
                    int agent)
{
    const int current = env->curr_states[agent].location;
    int best = current;
    int best_score = INT_MAX;
    int best_dist = 0;
    constexpr int kSearchRadius = 14;

    for (int dr = -kSearchRadius; dr <= kSearchRadius; dr++)
    {
        const int row = current / env->cols + dr;
        if (row < 0 || row >= env->rows)
            continue;
        const int remaining = kSearchRadius - std::abs(dr);
        for (int dc = -remaining; dc <= remaining; dc++)
        {
            const int col = current % env->cols + dc;
            if (col < 0 || col >= env->cols)
                continue;

            const int candidate = row * env->cols + col;
            if (candidate < 0 ||
                candidate >= static_cast<int>(env->map.size()) ||
                env->map[candidate] != 0 ||
                (blocked_locations[candidate] && candidate != current))
            {
                continue;
            }

            const int degree = location_degree(env, candidate);
            if (degree <= 1)
                continue;

            const int dist = std::abs(dr) + std::abs(dc);
            const int location_price =
                DefaultPlanner::traffic_flow_location_price(traffic_context, candidate);
            int score =
                location_price * 6 +
                DefaultPlanner::orz_location_static_price(road_context, candidate) * 3 +
                dist * 2;
            if (DefaultPlanner::orz_is_buffer_like(road_context, candidate))
                score -= 18;
            if (DefaultPlanner::orz_is_gate_like(road_context, candidate))
                score += 20;
            if (degree >= 3)
                score -= 4;
            if (is_boundary_location(env, candidate))
                score += 8;

            if (score < best_score || (score == best_score && dist < best_dist))
            {
                best = candidate;
                best_score = score;
                best_dist = dist;
            }
        }
    }

    return best;
}

void refresh_city_idle_goals(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.dummy_goals.resize(env->num_of_agents);
    std::vector<unsigned char> blocked_locations(env->map.size(), 0);
    for (const State& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(blocked_locations.size()))
        {
            blocked_locations[state.location] = 1;
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        planner_state.dummy_goals[agent] = env->curr_states[agent].location;
        if (agent_has_goal(env, agent))
            continue;

        const int current = env->curr_states[agent].location;
        if (current >= 0 && current < static_cast<int>(blocked_locations.size()))
            blocked_locations[current] = 0;

        const int target = city_idle_target(
            env, traffic_context, blocked_locations, agent);
        planner_state.dummy_goals[agent] = target;
        if (target >= 0 && target < static_cast<int>(blocked_locations.size()))
            blocked_locations[target] = 1;
    }
}

void refresh_warehouse_idle_goals(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.dummy_goals.resize(env->num_of_agents);
    std::vector<unsigned char> blocked_locations(env->map.size(), 0);
    for (const State& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(blocked_locations.size()))
        {
            blocked_locations[state.location] = 1;
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        planner_state.dummy_goals[agent] = env->curr_states[agent].location;
        if (agent_has_goal(env, agent))
            continue;

        const int current = env->curr_states[agent].location;
        if (current >= 0 && current < static_cast<int>(blocked_locations.size()))
            blocked_locations[current] = 0;

        const int target = warehouse_idle_target(
            env, traffic_context, blocked_locations, agent);
        planner_state.dummy_goals[agent] = target;
        if (target >= 0 && target < static_cast<int>(blocked_locations.size()))
            blocked_locations[target] = 1;
    }
}

void refresh_orz_idle_goals(
    SharedEnvironment* env,
    const DefaultPlanner::OrzRoadGraphContext& road_context,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.dummy_goals.resize(env->num_of_agents);
    std::vector<unsigned char> blocked_locations(env->map.size(), 0);
    for (const State& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(blocked_locations.size()))
        {
            blocked_locations[state.location] = 1;
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        planner_state.dummy_goals[agent] = env->curr_states[agent].location;
        if (agent_has_goal(env, agent))
            continue;

        const int current = env->curr_states[agent].location;
        if (current >= 0 && current < static_cast<int>(blocked_locations.size()))
            blocked_locations[current] = 0;

        const int target = orz_idle_target(
            env, road_context, traffic_context, blocked_locations, agent);
        planner_state.dummy_goals[agent] = target;
        if (target >= 0 && target < static_cast<int>(blocked_locations.size()))
            blocked_locations[target] = 1;
    }
}

void refresh_city_guidance_penalties(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.clearance_penalty.assign(env->map.size(), 0);
    planner_state.stationary_penalty.assign(env->map.size(), 0);
    planner_state.location_pressure.assign(env->map.size(), 0);

    for (int location = 0; location < static_cast<int>(env->map.size()); location++)
    {
        if (env->map[location] != 0)
            continue;
        const int price = DefaultPlanner::traffic_flow_location_price(
            traffic_context, location);
        const int degree = location_degree(env, location);
        int clearance = std::min(6, price / 10);
        int stationary = std::min(4, price / 18);
        if (degree >= 3)
        {
            clearance = std::max(clearance, 3);
            stationary = std::max(stationary, 4);
        }
        planner_state.clearance_penalty[location] = clearance;
        planner_state.stationary_penalty[location] = stationary;
        planner_state.location_pressure[location] = std::min(16, price / 6);
    }
}

void refresh_warehouse_guidance_penalties(
    SharedEnvironment* env,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.clearance_penalty.assign(env->map.size(), 0);
    planner_state.stationary_penalty.assign(env->map.size(), 0);
    planner_state.location_pressure.assign(env->map.size(), 0);

    for (int location = 0; location < static_cast<int>(env->map.size()); location++)
    {
        if (env->map[location] != 0)
            continue;
        const int price = DefaultPlanner::traffic_flow_location_price(
            traffic_context, location);
        const int degree = location_degree(env, location);
        int clearance = std::min(5, price / 10);
        int stationary = std::min(4, price / 16);
        if (degree >= 3)
        {
            clearance = std::max(clearance, 2);
            stationary = std::max(stationary, 4);
        }
        planner_state.clearance_penalty[location] = clearance;
        planner_state.stationary_penalty[location] = stationary;
        planner_state.location_pressure[location] = std::min(16, price / 6);
    }
}

int orz_phase_relation(const DefaultPlanner::OrzRoadGraphContext& road_context,
                       int from,
                       int to)
{
    const int corridor =
        std::max(
            from >= 0 && from < static_cast<int>(road_context.corridor_id.size()) ?
                road_context.corridor_id[from] : -1,
            to >= 0 && to < static_cast<int>(road_context.corridor_id.size()) ?
                road_context.corridor_id[to] : -1);
    if (corridor < 0)
        return -1;

    const int from_da =
        from >= 0 && from < static_cast<int>(road_context.corridor_dist_a.size()) ?
            road_context.corridor_dist_a[from] : -1;
    const int to_da =
        to >= 0 && to < static_cast<int>(road_context.corridor_dist_a.size()) ?
            road_context.corridor_dist_a[to] : -1;
    const int from_db =
        from >= 0 && from < static_cast<int>(road_context.corridor_dist_b.size()) ?
            road_context.corridor_dist_b[from] : -1;
    const int to_db =
        to >= 0 && to < static_cast<int>(road_context.corridor_dist_b.size()) ?
            road_context.corridor_dist_b[to] : -1;

    if (to >= 0 &&
        to < static_cast<int>(road_context.corridor_id.size()) &&
        road_context.corridor_id[to] >= 0 &&
        (from < 0 || from >= static_cast<int>(road_context.corridor_id.size()) ||
         road_context.corridor_id[from] < 0))
    {
        if (to_da > 0 && to_db > 0)
            return to_da < to_db ? 0 : 1;
        if (to_da > 0)
            return 0;
        if (to_db > 0)
            return 1;
    }

    if (from >= 0 &&
        from < static_cast<int>(road_context.corridor_id.size()) &&
        road_context.corridor_id[from] >= 0 &&
        (to < 0 || to >= static_cast<int>(road_context.corridor_id.size()) ||
         road_context.corridor_id[to] < 0))
    {
        if (from_da >= 0 && from_db >= 0)
            return from_da > from_db ? 0 : 1;
    }

    if (from_da >= 0 && to_da >= 0 && from_db >= 0 && to_db >= 0)
    {
        if (to_da > from_da && to_db < from_db)
            return 0;
        if (to_db > from_db && to_da < from_da)
            return 1;
    }

    return -1;
}

void refresh_orz_guidance_penalties(
    SharedEnvironment* env,
    const DefaultPlanner::OrzRoadGraphContext& road_context,
    const DefaultPlanner::TrafficFlowPriceContext& traffic_context)
{
    planner_state.clearance_penalty.assign(env->map.size(), 0);
    planner_state.stationary_penalty.assign(env->map.size(), 0);
    planner_state.location_pressure.assign(env->map.size(), 0);

    for (int location = 0; location < static_cast<int>(env->map.size()); location++)
    {
        if (env->map[location] != 0)
            continue;

        const int flow_price =
            DefaultPlanner::traffic_flow_location_price(traffic_context, location);
        const int static_price =
            DefaultPlanner::orz_location_static_price(road_context, location);
        int clearance = std::min(8, flow_price / 10 + std::max(0, static_price) / 8);
        int stationary = std::min(6, flow_price / 20);

        if (DefaultPlanner::orz_is_gate_like(road_context, location))
        {
            clearance = std::max(clearance, 4);
            stationary = std::max(stationary, 5);
        }
        else if (DefaultPlanner::orz_is_buffer_like(road_context, location))
        {
            stationary = std::max(0, stationary - 2);
        }

        planner_state.clearance_penalty[location] = clearance;
        planner_state.stationary_penalty[location] = stationary;
        planner_state.location_pressure[location] =
            std::min(18, flow_price / 6 + std::max(0, static_price) / 10);
    }
}

void initialize_dummy_goals_if_needed(SharedEnvironment* env)
{
    if (env->curr_timestep != 0)
        return;
    planner_state.dummy_goals.resize(env->num_of_agents);
    for (int i = 0; i < env->num_of_agents; i++)
        planner_state.dummy_goals[i] = env->start_states[i].location;
}

void ensure_planner_initialized(SharedEnvironment* env)
{
    if (same_planner_signature(env))
        return;

    planner_state = PlannerState();
    planner_state.map_name = env->map_name;
    planner_state.rows = env->rows;
    planner_state.cols = env->cols;
    planner_state.agents = env->num_of_agents;

    planner_state.priority.resize(env->num_of_agents);
    planner_state.base_priority.resize(env->num_of_agents);
    planner_state.decision.assign(env->map.size(), -1);
    planner_state.prev_decision.assign(env->map.size(), -1);
    planner_state.prev_states.resize(env->num_of_agents);
    planner_state.next_states.resize(env->num_of_agents);
    planner_state.decided.assign(
        env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    planner_state.occupied.assign(env->map.size(), false);
    planner_state.checked.assign(env->num_of_agents, false);
    planner_state.ids.resize(env->num_of_agents);
    planner_state.require_guide_path.assign(env->num_of_agents, false);
    planner_state.dummy_goals.assign(env->num_of_agents, -1);
    planner_state.clearance_penalty.assign(env->map.size(), 0);
    planner_state.stationary_penalty.assign(env->map.size(), 0);
    planner_state.location_pressure.assign(env->map.size(), 0);
    planner_state.guide_deviation.assign(env->num_of_agents, 0);
    planner_state.goal_endpoint.assign(env->num_of_agents, 0);
    planner_state.local_solution_prefix.resize(env->num_of_agents);
    planner_state.orz_solution2_active_mask.assign(env->num_of_agents, false);
    planner_state.orz_solution2_seed_rank.assign(
        env->num_of_agents, std::numeric_limits<int>::max());
    std::iota(planner_state.ids.begin(), planner_state.ids.end(), 0);

    DefaultPlanner::init_heuristics(env);
    planner_state.traj = std::make_unique<DefaultPlanner::TrajLNS>(
        env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    planner_state.traj->init_mem();

    std::shuffle(planner_state.ids.begin(), planner_state.ids.end(), planner_state.rng);
    for (int i = 0; i < static_cast<int>(planner_state.ids.size()); i++)
    {
        planner_state.priority[planner_state.ids[i]] =
            static_cast<double>(planner_state.ids.size() - i) /
            static_cast<double>(planner_state.ids.size() + 1);
    }
    planner_state.base_priority = planner_state.priority;

    if (DefaultPlanner::is_orz_map(env))
        DefaultPlanner::initialize_orz_road_graph(env);
}

int lite_gp_h(DefaultPlanner::TrajLNS& traj, int agent, int location)
{
    if (agent < 0 ||
        agent >= static_cast<int>(traj.tasks.size()) ||
        location < 0)
    {
        return std::numeric_limits<int>::max() / 4;
    }

    if (agent < static_cast<int>(traj.traj_dists.size()) &&
        !traj.traj_dists[agent].empty())
    {
        return DefaultPlanner::get_dist_2_path(
            traj.traj_dists[agent], traj.env, location, &(traj.neighbors));
    }

    if (!DefaultPlanner::is_large_map(traj.env) &&
        !traj.heuristics[traj.tasks[agent]].empty())
    {
        return DefaultPlanner::get_heuristic(
            traj.heuristics[traj.tasks[agent]], traj.env, location, &(traj.neighbors));
    }

    return DefaultPlanner::manhattanDistance(location, traj.tasks[agent], traj.env);
}

bool has_valid_guide_path(int agent)
{
    return planner_state.traj != nullptr &&
           agent >= 0 &&
           agent < static_cast<int>(planner_state.traj->trajs.size()) &&
           agent < static_cast<int>(planner_state.traj->tasks.size()) &&
           !planner_state.traj->trajs[agent].empty() &&
           planner_state.traj->trajs[agent].back() == planner_state.traj->tasks[agent];
}

int current_guide_deviation(int agent, int location)
{
    if (!has_valid_guide_path(agent) || location < 0)
        return 0;
    if (agent < static_cast<int>(planner_state.traj->traj_dists.size()) &&
        !planner_state.traj->traj_dists[agent].empty())
    {
        return DefaultPlanner::get_dist_2_path(
            planner_state.traj->traj_dists[agent],
            planner_state.traj->env,
            location,
            &(planner_state.traj->neighbors));
    }
    return 0;
}

bool orz_solution2_agent_is_active(int agent);
int orz_solution2_seed_rank(int agent);
std::vector<int> baseline_prefix_for_agent(SharedEnvironment* env, int agent, int window);
bool build_orz_reserved_prefix(
    SharedEnvironment* env,
    int agent,
    int window,
    const std::vector<std::unordered_set<int>>& reserved_vertices,
    const std::vector<std::unordered_set<long long>>& reserved_edges,
    std::vector<int>& prefix);
void reserve_orz_prefix(
    const std::vector<int>& prefix,
    std::vector<std::unordered_set<int>>& reserved_vertices,
    std::vector<std::unordered_set<long long>>& reserved_edges);

void refresh_solution2_lite_metrics(SharedEnvironment* env)
{
    planner_state.guide_deviation.assign(env->num_of_agents, 0);
    planner_state.goal_endpoint.assign(env->num_of_agents, 0);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        const int current = env->start_states[agent].location;
        planner_state.guide_deviation[agent] =
            current_guide_deviation(agent, current);

        if (env->goal_locations[agent].empty())
            continue;

        const int goal = env->goal_locations[agent].front().first;
        const int distance = DefaultPlanner::get_h(env, current, goal);
        if (distance <= 2)
            continue;

        const int degree = location_degree(env, current);
        if (degree <= 1 || is_boundary_location(env, current))
            planner_state.goal_endpoint[agent] = 1;
    }
}

void rebuild_solution2_lite_prefixes(SharedEnvironment* env,
                                     const std::vector<double>& local_priority)
{
    planner_state.local_solution_window = 0;
    for (auto& prefix : planner_state.local_solution_prefix)
        prefix.clear();

    if (!(DefaultPlanner::is_orz_map(env) &&
          DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER))
    {
        return;
    }

    const int prefix_window = std::max(2, IronSolution2Lite::seed_window_cap(4));
    std::vector<int> ranked_agents;
    ranked_agents.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (!orz_solution2_agent_is_active(agent) || !has_valid_guide_path(agent))
            continue;
        if (planner_state.traj->trajs[agent].size() < 2)
            continue;
        ranked_agents.push_back(agent);
    }

    std::stable_sort(
        ranked_agents.begin(),
        ranked_agents.end(),
        [&](int lhs, int rhs) {
            const int lhs_rank = orz_solution2_seed_rank(lhs);
            const int rhs_rank = orz_solution2_seed_rank(rhs);
            if (lhs_rank != rhs_rank)
                return lhs_rank < rhs_rank;
            return local_priority[lhs] > local_priority[rhs];
        });

    const int prefix_cap =
        std::max(IronSolution2Lite::local_repair_cap(8),
                 IronSolution2Lite::seed_agent_cap(8));
    const int limit = std::min(prefix_cap, static_cast<int>(ranked_agents.size()));
    planner_state.local_solution_window = prefix_window;

    std::vector<bool> selected_mask(env->num_of_agents, false);
    for (int idx = 0; idx < limit; idx++)
        selected_mask[ranked_agents[idx]] = true;

    std::vector<std::unordered_set<int>> reserved_vertices(prefix_window + 1);
    std::vector<std::unordered_set<long long>> reserved_edges(prefix_window);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (selected_mask[agent])
            continue;
        const std::vector<int> baseline = baseline_prefix_for_agent(env, agent, prefix_window);
        reserve_orz_prefix(baseline, reserved_vertices, reserved_edges);
    }

    for (int idx = 0; idx < limit; idx++)
    {
        const int agent = ranked_agents[idx];
        if (!build_orz_reserved_prefix(
                env,
                agent,
                prefix_window,
                reserved_vertices,
                reserved_edges,
                planner_state.local_solution_prefix[agent]))
        {
            planner_state.local_solution_prefix[agent] =
                baseline_prefix_for_agent(env, agent, prefix_window);
        }
        reserve_orz_prefix(
            planner_state.local_solution_prefix[agent],
            reserved_vertices,
            reserved_edges);
    }
}

bool orz_solution2_agent_is_active(int agent)
{
    if (!(planner_state.traj != nullptr &&
          DefaultPlanner::is_orz_map(planner_state.traj->env) &&
          DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER))
    {
        return true;
    }
    return agent >= 0 &&
           agent < static_cast<int>(planner_state.orz_solution2_active_mask.size()) &&
           planner_state.orz_solution2_active_mask[agent];
}

int orz_solution2_seed_rank(int agent)
{
    if (!(planner_state.traj != nullptr &&
          DefaultPlanner::is_orz_map(planner_state.traj->env) &&
          DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER))
    {
        return std::numeric_limits<int>::max();
    }
    return agent >= 0 &&
                   agent < static_cast<int>(planner_state.orz_solution2_seed_rank.size()) ?
               planner_state.orz_solution2_seed_rank[agent] :
               std::numeric_limits<int>::max();
}

void rebuild_orz_solution2_subset(SharedEnvironment* env,
                                  const std::vector<double>& local_priority)
{
    planner_state.orz_solution2_active_mask.assign(env->num_of_agents, false);
    planner_state.orz_solution2_seed_rank.assign(
        env->num_of_agents, std::numeric_limits<int>::max());

    if (!(DefaultPlanner::is_orz_map(env) &&
          DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER))
    {
        return;
    }

    const DefaultPlanner::OrzRoadGraphContext& road_context =
        DefaultPlanner::get_runtime_orz_road_graph_context();
    const DefaultPlanner::OrzDynamicBottleneckContext& dynamic_context =
        DefaultPlanner::get_runtime_orz_dynamic_bottlenecks();

    std::vector<std::pair<long long, int>> ranked;
    ranked.reserve(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;

        const int current = env->start_states[agent].location;
        const int goal = env->goal_locations[agent].front().first;
        const int distance = DefaultPlanner::get_h(env, current, goal);
        const int deviation =
            agent < static_cast<int>(planner_state.guide_deviation.size()) ?
                planner_state.guide_deviation[agent] : 0;
        const int endpoint =
            agent < static_cast<int>(planner_state.goal_endpoint.size()) ?
                planner_state.goal_endpoint[agent] : 0;
        const int pressure =
            current >= 0 && current < static_cast<int>(planner_state.location_pressure.size()) ?
                planner_state.location_pressure[current] : 0;
        const int current_corridor =
            current >= 0 && current < static_cast<int>(road_context.corridor_id.size()) ?
                road_context.corridor_id[current] : -1;
        const int goal_corridor =
            goal >= 0 && goal < static_cast<int>(road_context.corridor_id.size()) ?
                road_context.corridor_id[goal] : -1;
        const int corridor_pressure =
            current_corridor >= 0 &&
                    current_corridor < static_cast<int>(dynamic_context.corridor_pressure.size()) ?
                dynamic_context.corridor_pressure[current_corridor] :
            (goal_corridor >= 0 &&
                     goal_corridor < static_cast<int>(dynamic_context.corridor_pressure.size()) ?
                 dynamic_context.corridor_pressure[goal_corridor] :
                 0);
        const int critical =
            current >= 0 && current < static_cast<int>(road_context.critical_score.size()) ?
                road_context.critical_score[current] : 0;
        const int gate_bonus =
            (DefaultPlanner::orz_is_gate_like(road_context, current) ? 64 : 0) +
            (DefaultPlanner::orz_is_gate_like(road_context, goal) ? 32 : 0);
        const int buffer_bonus =
            (DefaultPlanner::orz_is_buffer_like(road_context, current) ? 36 : 0) +
            (DefaultPlanner::orz_is_buffer_like(road_context, goal) ? 18 : 0);
        const int corridor_bonus =
            (current_corridor >= 0 ? 28 : 0) + (goal_corridor >= 0 ? 20 : 0);
        const int wait_lane_bonus =
            (pressure >= 4 || corridor_pressure >= 6) ?
                40 + pressure * 6 + corridor_pressure * 4 :
                0;

        const long long score =
            static_cast<long long>(gate_bonus + buffer_bonus + corridor_bonus) * 32 +
            static_cast<long long>(critical) * 12 +
            static_cast<long long>(corridor_pressure) * 64 +
            static_cast<long long>(deviation) * 48 +
            static_cast<long long>(endpoint) * 40 +
            static_cast<long long>(wait_lane_bonus) +
            static_cast<long long>(std::max(0, 512 - std::min(distance, 512))) * 4 +
            static_cast<long long>(local_priority[agent] * 16.0);
        ranked.emplace_back(-score, agent);
    }

    std::sort(ranked.begin(), ranked.end());
    const int active_cap = std::min(
        static_cast<int>(ranked.size()),
        std::max(96, std::min(240, env->num_of_agents / 20)));
    for (int idx = 0; idx < active_cap; idx++)
        planner_state.orz_solution2_active_mask[ranked[idx].second] = true;

    const int seed_cap = std::min(active_cap, std::max(12, std::min(40, active_cap / 5)));
    for (int idx = 0; idx < seed_cap; idx++)
        planner_state.orz_solution2_seed_rank[ranked[idx].second] = idx;
}

struct OrzPrefixNode
{
    State state;
    int time_index = 0;
    int g = 0;
    int f = 0;
    int parent = -1;
};

struct OrzPrefixOpen
{
    int f = 0;
    int node_index = -1;
};

struct OrzPrefixOpenCompare
{
    bool operator()(const OrzPrefixOpen& lhs, const OrzPrefixOpen& rhs) const
    {
        return lhs.f > rhs.f;
    }
};

long long orz_prefix_state_key(int location, int orientation, int time_index)
{
    return (static_cast<long long>(location) << 24) ^
           (static_cast<long long>(orientation + 4) << 16) ^
           static_cast<unsigned int>(time_index);
}

bool orz_prefix_reservation_conflict(
    int time_index,
    int from,
    int to,
    const std::vector<std::unordered_set<int>>& reserved_vertices,
    const std::vector<std::unordered_set<long long>>& reserved_edges)
{
    const int next_time = time_index + 1;
    if (next_time < static_cast<int>(reserved_vertices.size()) &&
        reserved_vertices[next_time].count(to))
    {
        return true;
    }

    if (time_index < static_cast<int>(reserved_edges.size()))
    {
        const long long forward =
            (static_cast<long long>(from) << 32) ^ static_cast<unsigned int>(to);
        const long long reverse =
            (static_cast<long long>(to) << 32) ^ static_cast<unsigned int>(from);
        if (reserved_edges[time_index].count(forward) ||
            reserved_edges[time_index].count(reverse))
        {
            return true;
        }
    }

    return false;
}

int orz_prefix_goal_heuristic(SharedEnvironment* env, int location, int goal)
{
    return DefaultPlanner::get_h(env, location, goal);
}

int orz_prefix_step_cost(SharedEnvironment* env,
                         int goal,
                         const State& current,
                         const State& next,
                         Action action)
{
    int cost = 1;
    if (action == Action::W && current.location != goal)
        cost += 8;
    if (next.location >= 0 &&
        next.location < static_cast<int>(planner_state.clearance_penalty.size()))
    {
        cost += planner_state.clearance_penalty[next.location];
    }
    if (next.location >= 0 &&
        next.location < static_cast<int>(planner_state.location_pressure.size()))
    {
        cost += planner_state.location_pressure[next.location];
    }
    if (DefaultPlanner::is_orz_map(env))
    {
        const DefaultPlanner::OrzRoadGraphContext& road_context =
            DefaultPlanner::get_runtime_orz_road_graph_context();
        cost += std::max(0, DefaultPlanner::orz_location_static_price(
                                road_context, next.location)) / 12;
        if (DefaultPlanner::orz_is_gate_like(road_context, next.location))
            cost += 4;
    }
    return cost;
}

std::vector<int> baseline_prefix_for_agent(SharedEnvironment* env, int agent, int window)
{
    std::vector<int> prefix;
    prefix.reserve(window + 1);

    const int current = env->start_states[agent].location;
    prefix.push_back(current);
    if (!has_valid_guide_path(agent))
    {
        while (static_cast<int>(prefix.size()) < window + 1)
            prefix.push_back(prefix.back());
        return prefix;
    }

    const std::vector<int>& path = planner_state.traj->trajs[agent];
    int start_index = 0;
    while (start_index + 1 < static_cast<int>(path.size()) &&
           path[start_index] != current)
    {
        start_index += 1;
    }
    if (path[start_index] != current)
    {
        while (static_cast<int>(prefix.size()) < window + 1)
            prefix.push_back(prefix.back());
        return prefix;
    }

    for (int step = 1; step <= window; step++)
    {
        const int path_index =
            std::min(start_index + step, static_cast<int>(path.size()) - 1);
        prefix.push_back(path[path_index]);
    }
    return prefix;
}

bool build_orz_reserved_prefix(
    SharedEnvironment* env,
    int agent,
    int window,
    const std::vector<std::unordered_set<int>>& reserved_vertices,
    const std::vector<std::unordered_set<long long>>& reserved_edges,
    std::vector<int>& prefix)
{
    prefix.clear();
    if (window <= 0 || env->goal_locations[agent].empty())
        return false;

    const int goal = env->goal_locations[agent].front().first;
    const State start = env->start_states[agent];

    std::vector<OrzPrefixNode> nodes;
    nodes.reserve(256);
    std::priority_queue<OrzPrefixOpen, std::vector<OrzPrefixOpen>, OrzPrefixOpenCompare> open;
    std::unordered_map<long long, int> best_g;
    best_g.reserve(512);

    nodes.push_back({start, 0, 0, orz_prefix_goal_heuristic(env, start.location, goal), -1});
    open.push({nodes[0].f, 0});
    best_g.insert_or_assign(
        orz_prefix_state_key(start.location, start.orientation, 0), 0);

    int best_terminal = -1;
    int best_terminal_score = std::numeric_limits<int>::max();
    const std::array<Action, 4> actions = {Action::W, Action::CR, Action::CCR, Action::FW};

    while (!open.empty())
    {
        const OrzPrefixOpen top = open.top();
        open.pop();
        const OrzPrefixNode curr = nodes[top.node_index];
        const long long curr_key =
            orz_prefix_state_key(curr.state.location, curr.state.orientation, curr.time_index);
        auto best_it = best_g.find(curr_key);
        if (best_it == best_g.end() || best_it->second != curr.g)
            continue;

        if (curr.time_index == window)
        {
            const int terminal_score =
                curr.g + orz_prefix_goal_heuristic(env, curr.state.location, goal);
            if (terminal_score < best_terminal_score)
            {
                best_terminal = top.node_index;
                best_terminal_score = terminal_score;
            }
            continue;
        }

        for (Action action : actions)
        {
            State next = rollout_next_state(curr.state, action, env);
            if (action == Action::FW && next.location == curr.state.location)
                continue;
            if (orz_prefix_reservation_conflict(
                    curr.time_index,
                    curr.state.location,
                    next.location,
                    reserved_vertices,
                    reserved_edges))
            {
                continue;
            }

            const int next_g =
                curr.g + orz_prefix_step_cost(env, goal, curr.state, next, action);
            const int next_time = curr.time_index + 1;
            const long long key =
                orz_prefix_state_key(next.location, next.orientation, next_time);
            auto next_best = best_g.find(key);
            if (next_best != best_g.end() && next_best->second <= next_g)
                continue;

            best_g.insert_or_assign(key, next_g);
            const int next_f = next_g + orz_prefix_goal_heuristic(env, next.location, goal);
            nodes.push_back({next, next_time, next_g, next_f, top.node_index});
            open.push({next_f, static_cast<int>(nodes.size()) - 1});
        }
    }

    if (best_terminal < 0)
        return false;

    std::vector<int> reversed;
    reversed.reserve(window + 1);
    int node_index = best_terminal;
    while (node_index >= 0)
    {
        reversed.push_back(nodes[node_index].state.location);
        node_index = nodes[node_index].parent;
    }
    std::reverse(reversed.begin(), reversed.end());
    if (static_cast<int>(reversed.size()) != window + 1)
        return false;
    prefix = std::move(reversed);
    return true;
}

void reserve_orz_prefix(
    const std::vector<int>& prefix,
    std::vector<std::unordered_set<int>>& reserved_vertices,
    std::vector<std::unordered_set<long long>>& reserved_edges)
{
    for (int t = 0; t < static_cast<int>(prefix.size()); t++)
    {
        if (t < static_cast<int>(reserved_vertices.size()))
            reserved_vertices[t].insert(prefix[t]);
        if (t + 1 < static_cast<int>(prefix.size()) &&
            t < static_cast<int>(reserved_edges.size()))
        {
            const long long edge =
                (static_cast<long long>(prefix[t]) << 32) ^
                static_cast<unsigned int>(prefix[t + 1]);
            reserved_edges[t].insert(edge);
        }
    }
}

int movement_direction(const SharedEnvironment* env, int from, int to)
{
    if (env == nullptr || from == to)
        return -1;
    const int diff = to - from;
    if (diff == 1)
        return 0;
    if (diff == env->cols)
        return 1;
    if (diff == -1)
        return 2;
    if (diff == -env->cols)
        return 3;
    return -1;
}

int turn_distance(int from_orientation, int to_orientation)
{
    if (from_orientation < 0 || to_orientation < 0)
        return 0;
    const int delta = (to_orientation - from_orientation + 4) % 4;
    if (delta == 0)
        return 0;
    if (delta == 2)
        return 2;
    return 1;
}

int lite_step_penalty(DefaultPlanner::TrajLNS& traj, int agent, int from, int to)
{
    if (traj.env == nullptr ||
        agent < 0 ||
        agent >= static_cast<int>(traj.tasks.size()) ||
        from < 0 ||
        to < 0 ||
        from >= static_cast<int>(traj.env->map.size()) ||
        to >= static_cast<int>(traj.env->map.size()))
    {
        return 0;
    }

    const int goal = traj.tasks[agent];
    int penalty = 0;
    if (to == from)
    {
        penalty += goal == from ? 0 : 16;
        if (from < static_cast<int>(planner_state.stationary_penalty.size()))
            penalty += planner_state.stationary_penalty[from] * 2;
        if (from < static_cast<int>(planner_state.location_pressure.size()))
            penalty += planner_state.location_pressure[from];
        return penalty;
    }

    if (to < static_cast<int>(planner_state.clearance_penalty.size()))
        penalty += planner_state.clearance_penalty[to] * 2;
    if (to < static_cast<int>(planner_state.stationary_penalty.size()))
        penalty += planner_state.stationary_penalty[to];
    if (to < static_cast<int>(planner_state.location_pressure.size()))
        penalty += planner_state.location_pressure[to];

    const int orientation =
        agent < static_cast<int>(traj.env->start_states.size()) ?
            traj.env->start_states[agent].orientation : -1;
    penalty += turn_distance(orientation, movement_direction(traj.env, from, to)) * 2;

    if (DefaultPlanner::is_orz_map(traj.env))
    {
        if (DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER &&
            agent >= 0 &&
            agent < static_cast<int>(planner_state.local_solution_prefix.size()))
        {
            const std::vector<int>& prefix = planner_state.local_solution_prefix[agent];
            if (prefix.size() >= 2 && prefix[0] == from)
            {
                if (to == prefix[1])
                    penalty = std::max(0, penalty - 18);
                else if (to != from)
                    penalty += 12;
                else
                    penalty += 6;
            }
        }

        const DefaultPlanner::OrzRoadGraphContext& road_context =
            DefaultPlanner::get_runtime_orz_road_graph_context();
        const DefaultPlanner::OrzDynamicBottleneckContext& dynamic_context =
            DefaultPlanner::get_runtime_orz_dynamic_bottlenecks();
        penalty += std::max(0, DefaultPlanner::orz_location_static_price(road_context, to)) / 8;
        if (DefaultPlanner::orz_is_gate_like(road_context, to))
            penalty += 8;

        const int corridor =
            to >= 0 && to < static_cast<int>(road_context.corridor_id.size()) ?
                road_context.corridor_id[to] : -1;
        if (corridor >= 0 &&
            corridor < static_cast<int>(dynamic_context.corridor_phase.size()))
        {
            const int relation = orz_phase_relation(road_context, from, to);
            const int phase = dynamic_context.corridor_phase[corridor];
            const int pressure =
                corridor < static_cast<int>(dynamic_context.corridor_pressure.size()) ?
                    dynamic_context.corridor_pressure[corridor] : 0;
            if (relation >= 0 && phase >= 0 && relation != phase)
                penalty += 12 + std::max(0, pressure - 4);
        }
    }

    return penalty;
}

bool lite_causal_pibt(int current_agent,
                      int higher_agent,
                      std::vector<State>& prev_states,
                      std::vector<State>& next_states,
                      std::vector<int>& prev_decision,
                      std::vector<int>& decision,
                      std::vector<bool>& occupied,
                      DefaultPlanner::TrajLNS& traj)
{
    const int previous_location = prev_states[current_agent].location;
    if (higher_agent == -1)
        occupied[previous_location] = true;

    std::vector<int> neighbor_locations;
    DefaultPlanner::getNeighborLocs(
        &(traj.neighbors), neighbor_locations, previous_location);

    std::vector<LitePIBTCandidate> candidates;
    candidates.reserve(neighbor_locations.size() + 1);
    for (int neighbor : neighbor_locations)
    {
        candidates.push_back(
            {neighbor,
             lite_gp_h(traj, current_agent, neighbor),
             lite_step_penalty(traj, current_agent, previous_location, neighbor),
             static_cast<unsigned int>(planner_state.rng())});
    }
    candidates.push_back(
        {previous_location,
         lite_gp_h(traj, current_agent, previous_location),
         lite_step_penalty(traj, current_agent, previous_location, previous_location),
         static_cast<unsigned int>(planner_state.rng())});

    std::sort(candidates.begin(), candidates.end(),
              [&](const LitePIBTCandidate& lhs, const LitePIBTCandidate& rhs) {
                  const int lhs_score = lhs.heuristic + lhs.soft_penalty / 6;
                  const int rhs_score = rhs.heuristic + rhs.soft_penalty / 6;
                  if (lhs_score != rhs_score)
                      return lhs_score < rhs_score;
                  if (lhs.soft_penalty != rhs.soft_penalty)
                      return lhs.soft_penalty < rhs.soft_penalty;
                  return lhs.tie_breaker < rhs.tie_breaker;
              });

    for (const LitePIBTCandidate& candidate : candidates)
    {
        const int next_location = candidate.location;
        if (next_location < 0)
            continue;
        if (occupied[next_location] &&
            !(higher_agent == -1 && previous_location == next_location))
        {
            continue;
        }
        if (decision[next_location] != -1)
            continue;
        if (higher_agent != -1 &&
            prev_decision[next_location] == higher_agent)
        {
            continue;
        }

        next_states[current_agent] = State(next_location, -1, -1);
        decision[next_location] = current_agent;

        if (prev_decision[next_location] != -1 &&
            next_states[prev_decision[next_location]].location == -1)
        {
            const int lower_agent = prev_decision[next_location];
            if (!lite_causal_pibt(
                    lower_agent,
                    current_agent,
                    prev_states,
                    next_states,
                    prev_decision,
                    decision,
                    occupied,
                    traj))
            {
                continue;
            }
        }

        return true;
    }

    next_states[current_agent] = State(previous_location, -1, -1);
    decision[previous_location] = current_agent;
    return false;
}

int edge_flow_penalty(DefaultPlanner::TrajLNS& traj, int from, int to)
{
    if (from == to)
        return 0;
    const int direction = DefaultPlanner::get_d(to - from, traj.env);
    int opposite = 0;
    if (to >= 0 && to < static_cast<int>(traj.flow.size()))
        opposite = traj.flow[to].d[(direction + 2) % 4];
    return opposite;
}

bool search_path_with_penalties(DefaultPlanner::TrajLNS& traj,
                                int agent,
                                const TimePoint* deadline)
{
    const int start = traj.env->curr_states[agent].location;
    const int goal = traj.tasks[agent];
    if (start < 0 || goal < 0)
        return false;

    if (start == goal)
    {
        traj.trajs[agent].assign(1, start);
        DefaultPlanner::add_traj(traj, agent);
        DefaultPlanner::init_dist_2_path(traj.traj_dists[agent], traj.env, traj.trajs[agent]);
        return true;
    }

    if (!DefaultPlanner::is_large_map(traj.env) &&
        traj.heuristics.find(goal) == traj.heuristics.end())
    {
        DefaultPlanner::init_heuristic(traj.heuristics[goal], traj.env, goal);
    }

    std::priority_queue<SearchOpen, std::vector<SearchOpen>, SearchOpenCompare> open;
    std::unordered_map<int, SearchRecord> records;
    records.reserve(4096);

    const int start_h =
        DefaultPlanner::is_large_map(traj.env) ||
                traj.heuristics[goal].empty()
            ? DefaultPlanner::manhattanDistance(start, goal, traj.env)
            : DefaultPlanner::get_heuristic(
                  traj.heuristics[goal], traj.env, start, &(traj.neighbors));
    records[start] = {start, 0, start_h, 0, -1};
    open.push({start, 0, start_h, 0, start_h, static_cast<int>(planner_state.rng())});

    while (!open.empty())
    {
        if (deadline != nullptr && Clock::now() >= *deadline)
            return false;

        const SearchOpen curr = open.top();
        open.pop();

        const auto record_it = records.find(curr.location);
        if (record_it == records.end())
            continue;
        const SearchRecord& record = record_it->second;
        if (record.g != curr.g || record.flow_cost != curr.flow_cost)
            continue;

        if (curr.location == goal)
        {
            std::vector<int> path;
            int node = goal;
            while (node != -1)
            {
                path.push_back(node);
                node = records[node].parent;
            }
            std::reverse(path.begin(), path.end());
            traj.trajs[agent] = std::move(path);
            DefaultPlanner::add_traj(traj, agent);
            DefaultPlanner::init_dist_2_path(
                traj.traj_dists[agent], traj.env, traj.trajs[agent]);
            return true;
        }

        std::vector<int> neighbors;
        DefaultPlanner::getNeighborLocs(&(traj.neighbors), neighbors, curr.location);
        for (int next : neighbors)
        {
            if (next < 0)
                continue;

            const int step_penalty =
                (next < static_cast<int>(planner_state.clearance_penalty.size()) ?
                     planner_state.clearance_penalty[next] : 0) +
                (next < static_cast<int>(planner_state.stationary_penalty.size()) ?
                     planner_state.stationary_penalty[next] : 0);
            const int next_g = curr.g + 1 + step_penalty;
            const int next_flow = curr.flow_cost + edge_flow_penalty(traj, curr.location, next);
            const int next_h =
                DefaultPlanner::is_large_map(traj.env) ||
                        traj.heuristics[goal].empty()
                    ? DefaultPlanner::manhattanDistance(next, goal, traj.env)
                    : DefaultPlanner::get_heuristic(
                          traj.heuristics[goal], traj.env, next, &(traj.neighbors));
            const int next_priority = next_g + next_h + next_flow * 2;

            const auto existing = records.find(next);
            if (existing != records.end())
            {
                const SearchRecord& old = existing->second;
                const int old_priority = old.g + old.h + old.flow_cost * 2;
                if (next_priority > old_priority ||
                    (next_priority == old_priority && next_flow >= old.flow_cost))
                {
                    continue;
                }
            }

            records[next] = {next, next_g, next_h, next_flow, curr.location};
            open.push(
                {next,
                 next_g,
                 next_h,
                 next_flow,
                 next_priority,
                 static_cast<int>(planner_state.rng())});
        }
    }

    return false;
}

bool update_traj_with_penalties(DefaultPlanner::TrajLNS& traj,
                                int agent,
                                const TimePoint* deadline)
{
    if (search_path_with_penalties(traj, agent, deadline))
        return true;
    return false;
}

int warehouse_refresh_quota(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(64, std::min(160, env->num_of_agents / 20));
}

void collect_warehouse_refresh_agents(const SharedEnvironment* env,
                                      std::vector<int>& refresh_agents)
{
    refresh_agents.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    const int quota = warehouse_refresh_quota(env);
    const int count = env->num_of_agents;
    const int start = planner_state.warehouse_refresh_cursor % count;

    auto scan = [&](bool active_only) {
        for (int offset = 0;
             offset < count &&
             static_cast<int>(refresh_agents.size()) < quota;
             offset++)
        {
            const int agent = (start + offset) % count;
            if (!planner_state.require_guide_path[agent])
                continue;
            if (agent_has_goal(env, agent) != active_only)
                continue;
            refresh_agents.push_back(agent);
        }
    };

    scan(true);
    scan(false);

    if (!refresh_agents.empty())
        planner_state.warehouse_refresh_cursor = (refresh_agents.back() + 1) % count;
}

void setup_episode_state(SharedEnvironment* env,
                         const TimePoint& flow_end_time,
                         std::vector<double>& local_priority)
{
    planner_state.prev_decision.assign(env->map.size(), -1);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (!DefaultPlanner::is_orz_map(env) && Clock::now() < flow_end_time)
        {
            for (int goal_index = 0;
                 goal_index < static_cast<int>(env->goal_locations[agent].size());
                 goal_index++)
            {
                const int goal_loc = env->goal_locations[agent][goal_index].first;
                if (planner_state.traj->heuristics.find(goal_loc) ==
                        planner_state.traj->heuristics.end() ||
                    planner_state.traj->heuristics[goal_loc].empty())
                {
                    DefaultPlanner::init_heuristic(
                        planner_state.traj->heuristics[goal_loc], env, goal_loc);
                }
            }
        }

        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals.at(agent);
            local_priority[agent] = planner_state.base_priority[agent];
        }
        else
        {
            planner_state.traj->tasks[agent] = env->goal_locations[agent].front().first;
        }

        planner_state.require_guide_path[agent] = false;
        if (planner_state.traj->trajs[agent].empty() ||
            planner_state.traj->trajs[agent].back() != planner_state.traj->tasks[agent])
        {
            planner_state.require_guide_path[agent] = true;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;
        if (planner_state.decided[agent].loc == -1)
            planner_state.decided[agent].loc = env->start_states[agent].location;
        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DefaultPlanner::DONE::DONE;
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }

        if (planner_state.require_guide_path[agent])
            local_priority[agent] = planner_state.base_priority[agent];
        else if (!env->goal_locations[agent].empty())
            local_priority[agent] += 1.0;

        if (!env->goal_locations[agent].empty() &&
            planner_state.traj->neighbors[env->start_states[agent].location].size() == 1)
        {
            local_priority[agent] += 10.0;
        }
    }
}

void update_guide_paths_once(SharedEnvironment* env,
                             const TimePoint& flow_end_time,
                             const std::vector<double>& local_priority)
{
    if (DefaultPlanner::is_orz_map(env) &&
        DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
    {
        refresh_solution2_lite_metrics(env);
        rebuild_orz_solution2_subset(env, local_priority);

        std::vector<int> build_agents;
        build_agents.reserve(env->num_of_agents);
        for (int agent = 0; agent < env->num_of_agents; agent++)
        {
            if (!planner_state.require_guide_path[agent] ||
                !orz_solution2_agent_is_active(agent))
            {
                continue;
            }
            build_agents.push_back(agent);
        }

        std::stable_sort(
            build_agents.begin(),
            build_agents.end(),
            [&](int lhs, int rhs) {
                const int lhs_rank = orz_solution2_seed_rank(lhs);
                const int rhs_rank = orz_solution2_seed_rank(rhs);
                if (lhs_rank != rhs_rank)
                    return lhs_rank < rhs_rank;
                const int lhs_goal = planner_state.traj->tasks[lhs];
                const int rhs_goal = planner_state.traj->tasks[rhs];
                const int lhs_dist =
                    DefaultPlanner::get_h(env, env->start_states[lhs].location, lhs_goal);
                const int rhs_dist =
                    DefaultPlanner::get_h(env, env->start_states[rhs].location, rhs_goal);
                return lhs_dist < rhs_dist;
            });

        const int build_cap = IronSolution2Lite::guide_build_cap(24);
        const int build_limit = std::min(build_cap, static_cast<int>(build_agents.size()));
        for (int idx = 0; idx < build_limit; idx++)
        {
            const int agent = build_agents[idx];
            if (Clock::now() > flow_end_time)
                break;
            update_traj_with_penalties(*planner_state.traj, agent, &flow_end_time);
        }

        refresh_solution2_lite_metrics(env);
        rebuild_orz_solution2_subset(env, local_priority);

        std::vector<int> repair_agents;
        repair_agents.reserve(env->num_of_agents);
        for (int agent = 0; agent < env->num_of_agents; agent++)
        {
            if (!orz_solution2_agent_is_active(agent) ||
                !has_valid_guide_path(agent))
            {
                continue;
            }
            if (planner_state.guide_deviation[agent] <= 1)
                continue;
            repair_agents.push_back(agent);
        }

        std::stable_sort(
            repair_agents.begin(),
            repair_agents.end(),
            [&](int lhs, int rhs) {
                const int lhs_rank = orz_solution2_seed_rank(lhs);
                const int rhs_rank = orz_solution2_seed_rank(rhs);
                if (lhs_rank != rhs_rank)
                    return lhs_rank < rhs_rank;
                return planner_state.guide_deviation[lhs] >
                       planner_state.guide_deviation[rhs];
            });

        const int repair_cap = IronSolution2Lite::guide_repair_cap(8);
        const int repair_limit = std::min(repair_cap, static_cast<int>(repair_agents.size()));
        for (int idx = 0; idx < repair_limit; idx++)
        {
            const int agent = repair_agents[idx];
            if (Clock::now() > flow_end_time)
                break;
            update_traj_with_penalties(*planner_state.traj, agent, &flow_end_time);
        }

        refresh_solution2_lite_metrics(env);
        rebuild_orz_solution2_subset(env, local_priority);
        return;
    }

    std::vector<int> refresh_agents;
    if (DefaultPlanner::is_warehouse_map(env))
    {
        collect_warehouse_refresh_agents(env, refresh_agents);
    }
    else
    {
        for (int agent = 0; agent < env->num_of_agents; agent++)
        {
            if (planner_state.require_guide_path[agent])
                refresh_agents.push_back(agent);
        }
    }

    for (int agent : refresh_agents)
    {
        if (Clock::now() > flow_end_time)
            break;
        std::vector<int> old_traj = planner_state.traj->trajs[agent];
        const DefaultPlanner::Dist2Path old_dist =
            agent < static_cast<int>(planner_state.traj->traj_dists.size()) ?
                planner_state.traj->traj_dists[agent] : DefaultPlanner::Dist2Path();
        if (!planner_state.traj->trajs[agent].empty())
            DefaultPlanner::remove_traj(*planner_state.traj, agent);
        if (!update_traj_with_penalties(*planner_state.traj, agent, &flow_end_time))
        {
            planner_state.traj->trajs[agent] = old_traj;
            if (agent < static_cast<int>(planner_state.traj->traj_dists.size()))
                planner_state.traj->traj_dists[agent] = old_dist;
            if (!old_traj.empty())
                DefaultPlanner::add_traj(*planner_state.traj, agent);
            break;
        }
    }
}

void refresh_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
{
    planner_state.prev_decision.assign(env->map.size(), -1);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
        {
            planner_state.traj->tasks[agent] = planner_state.dummy_goals.at(agent);
            local_priority[agent] = planner_state.base_priority[agent];
        }
        else
        {
            planner_state.traj->tasks[agent] = env->goal_locations[agent].front().first;
            local_priority[agent] += 1.0;
        }

        planner_state.prev_states[agent] = env->start_states[agent];
        planner_state.next_states[agent] = State();
        planner_state.prev_decision[env->start_states[agent].location] = agent;

        if (planner_state.prev_states[agent].location == planner_state.decided[agent].loc)
            planner_state.decided[agent].state = DefaultPlanner::DONE::DONE;
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
        {
            planner_state.decision[planner_state.decided[agent].loc] = agent;
            planner_state.next_states[agent] =
                State(planner_state.decided[agent].loc, -1, -1);
        }

        if (!env->goal_locations[agent].empty() &&
            planner_state.traj->neighbors[env->start_states[agent].location].size() == 1)
        {
            local_priority[agent] += 10.0;
        }
    }
}

void run_pibt_step(SharedEnvironment* env,
                   std::vector<double>& local_priority,
                   std::vector<Action>& one_step_actions)
{
    std::sort(planner_state.ids.begin(), planner_state.ids.end(), [&](int a, int b) {
        if (DefaultPlanner::is_orz_map(env) &&
            DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
        {
            const bool a_active = orz_solution2_agent_is_active(a);
            const bool b_active = orz_solution2_agent_is_active(b);
            if (a_active != b_active)
                return a_active;
            const int a_rank = orz_solution2_seed_rank(a);
            const int b_rank = orz_solution2_seed_rank(b);
            if (a_rank != b_rank)
                return a_rank < b_rank;
        }
        return local_priority[a] > local_priority[b];
    });

    std::fill(planner_state.occupied.begin(), planner_state.occupied.end(), false);

    for (int agent : planner_state.ids)
    {
        if (planner_state.decided[agent].state == DefaultPlanner::DONE::NOT_DONE)
            continue;
        if (planner_state.next_states[agent].location == -1)
        {
            lite_causal_pibt(
                agent,
                -1,
                planner_state.prev_states,
                planner_state.next_states,
                planner_state.prev_decision,
                planner_state.decision,
                planner_state.occupied,
                *planner_state.traj);
        }
    }

    one_step_actions.resize(env->num_of_agents);
    for (int agent : planner_state.ids)
    {
        if (planner_state.next_states[agent].location != -1)
            planner_state.decision[planner_state.next_states[agent].location] = -1;
        if (planner_state.next_states[agent].location >= 0)
        {
            planner_state.decided[agent] = DefaultPlanner::DCR(
                {planner_state.next_states[agent].location, DefaultPlanner::DONE::NOT_DONE});
        }
        one_step_actions[agent] = DefaultPlanner::getAction(
            planner_state.prev_states[agent], planner_state.decided[agent].loc, env);
        planner_state.checked[agent] = false;
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (!planner_state.checked[agent] && one_step_actions[agent] == Action::FW)
        {
            DefaultPlanner::moveCheck(
                agent,
                planner_state.checked,
                planner_state.decided,
                one_step_actions,
                planner_state.prev_decision);
        }
    }

    planner_state.prev_states = planner_state.next_states;
}

void append_actions_and_rollout_states(
    SharedEnvironment* env,
    std::vector<std::vector<Action>>& actions,
    const std::vector<Action>& one_step_actions)
{
    for (int agent = 0; agent < env->num_of_agents; agent++)
        actions[agent].push_back(one_step_actions[agent]);

    std::vector<State> rolled_states(env->num_of_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        rolled_states[agent] =
            rollout_next_state(env->start_states[agent], one_step_actions[agent], env);
    }
    env->start_states = rolled_states;
    env->curr_timestep += 1;
}

void reset_scheduler_state()
{
    scheduler_state.free_agents.clear();
    scheduler_state.free_tasks.clear();
    scheduler_state.task_assignment_start.clear();
    scheduler_state.task_assignment_agent.clear();
}

} // namespace

void initialize_scheduler(int, SharedEnvironment* env)
{
    reset_scheduler_state();
    if (DefaultPlanner::is_city_map(env))
        initialize_city_connectivity(env);
    if (DefaultPlanner::is_orz_map(env))
        DefaultPlanner::initialize_orz_road_graph(env);
}

void plan_schedule(int time_limit,
                   std::vector<int>& proposed_schedule,
                   SharedEnvironment* env)
{
    proposed_schedule = env->curr_task_schedule;
    proposed_schedule.resize(env->num_of_agents, -1);

    scheduler_state.free_agents.insert(
        env->new_freeagents.begin(), env->new_freeagents.end());
    scheduler_state.free_tasks.insert(
        env->new_tasks.begin(), env->new_tasks.end());
    refresh_assignment_tracking(env);
    sanitize_free_sets(env);

    const TimePoint endtime = Clock::now() + Milliseconds(std::max(0, time_limit));
    if (DefaultPlanner::is_city_map(env))
    {
        assign_city_tasks(env, endtime, proposed_schedule);
        return;
    }
    if (DefaultPlanner::is_warehouse_map(env))
    {
        assign_warehouse_tasks(env, endtime, proposed_schedule);
        return;
    }
    if (DefaultPlanner::is_orz_map(env))
        assign_orz_tasks(env, endtime, proposed_schedule);
}

void initialize_planner(int, SharedEnvironment* env)
{
    ensure_planner_initialized(env);
    if (DefaultPlanner::is_orz_map(env) &&
        DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
    {
        IronSolution2Lite::initialize(0, env);
    }
}

void plan_actions(int time_limit,
                  std::vector<std::vector<Action>>& actions,
                  SharedEnvironment* env,
                  int num_steps)
{
    actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
        return;

    ensure_planner_initialized(env);
    actions.resize(env->num_of_agents);
    if (num_steps <= 0)
        return;

    int effective_num_steps = num_steps;
    if (DefaultPlanner::is_orz_map(env) &&
        DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
    {
        effective_num_steps = IronSolution2Lite::execution_window_cap(num_steps);
    }
    if (effective_num_steps <= 0)
        return;

    if (env->start_states.size() != static_cast<size_t>(env->num_of_agents))
        env->start_states = env->curr_states;

    const auto episode_start = Clock::now();
    const TimePoint episode_deadline =
        episode_start + Milliseconds(std::max(0, time_limit));
    int pibt_time =
        DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
    if (pibt_time <= 0)
        pibt_time = 1;
    const int flow_budget_ms =
        std::max(0, time_limit -
                        std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * num_steps) -
                        DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
    const TimePoint flow_end_time =
        episode_start + Milliseconds(flow_budget_ms);

    const std::vector<State> original_states = env->start_states;
    const int original_timestep = env->curr_timestep;
    const std::vector<DefaultPlanner::DCR> original_decided = planner_state.decided;
    const DefaultPlanner::TrafficFlowPriceContext original_flow_context =
        DefaultPlanner::get_runtime_traffic_flow_price_context();

    planner_state.decided.assign(
        env->num_of_agents, DefaultPlanner::DCR({-1, DefaultPlanner::DONE::DONE}));
    initialize_dummy_goals_if_needed(env);

    DefaultPlanner::TrafficFlowPriceContext flow_context =
        DefaultPlanner::build_traffic_flow_price_context(env, env->curr_states);
    DefaultPlanner::get_runtime_traffic_flow_price_context() = flow_context;

    if (DefaultPlanner::is_city_map(env))
    {
        refresh_city_idle_goals(env, flow_context);
        refresh_city_guidance_penalties(env, flow_context);
    }
    else if (DefaultPlanner::is_warehouse_map(env))
    {
        refresh_warehouse_idle_goals(env, flow_context);
        refresh_warehouse_guidance_penalties(env, flow_context);
    }
    else if (DefaultPlanner::is_orz_map(env))
    {
        DefaultPlanner::initialize_orz_road_graph(env);
        DefaultPlanner::initialize_orz_dynamic_bottlenecks(env);
        DefaultPlanner::refresh_orz_dynamic_bottlenecks(env, env->curr_states);
        const DefaultPlanner::OrzRoadGraphContext& road_context =
            DefaultPlanner::get_runtime_orz_road_graph_context();
        refresh_orz_idle_goals(env, road_context, flow_context);
        refresh_orz_guidance_penalties(env, road_context, flow_context);
    }

    std::vector<double> local_priority = planner_state.priority;
    setup_episode_state(env, flow_end_time, local_priority);
    if (DefaultPlanner::is_orz_map(env) &&
        DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
    {
        IronSolution2Lite::begin_episode(
            env,
            planner_state.base_priority,
            local_priority,
            planner_state.clearance_penalty);
    }
    update_guide_paths_once(env, flow_end_time, local_priority);
    if (DefaultPlanner::is_orz_map(env) &&
        DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
    {
        rebuild_orz_solution2_subset(env, local_priority);
        rebuild_solution2_lite_prefixes(env, local_priority);
    }
    planner_state.priority = local_priority;

    for (int step = 0; step < effective_num_steps; step++)
    {
        if (Clock::now() >= episode_deadline)
            break;

        std::vector<Action> one_step_actions;
        if (step > 0)
        {
            refresh_step_state(env, local_priority);
            if (DefaultPlanner::is_orz_map(env) &&
                DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
            {
                IronSolution2Lite::refresh_step(
                    env,
                    step,
                    planner_state.guide_deviation,
                    planner_state.goal_endpoint,
                    planner_state.location_pressure,
                    planner_state.base_priority,
                    local_priority,
                    planner_state.clearance_penalty);
            }
        }
        run_pibt_step(env, local_priority, one_step_actions);
        append_actions_and_rollout_states(env, actions, one_step_actions);
        if (DefaultPlanner::is_orz_map(env) &&
            DefaultPlanner::USE_ORZ_SOLUTION2_LITE_PLANNER)
        {
            refresh_solution2_lite_metrics(env);
            rebuild_orz_solution2_subset(env, local_priority);
            rebuild_solution2_lite_prefixes(env, local_priority);
        }
    }

    env->start_states = original_states;
    env->curr_timestep = original_timestep;
    DefaultPlanner::get_runtime_traffic_flow_price_context() = original_flow_context;
    planner_state.decided = original_decided;
}

} // namespace LiteMapRuntime
