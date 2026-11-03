#include "iron_solution2_lite.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "heuristics.h"

namespace IronSolution2Lite {

namespace {

struct PlannerState
{
    bool initialized = false;
    std::string map_name;
    int rows = 0;
    int cols = 0;
    int agents = 0;
    int execution_window = 3;
    int guide_build_cap = 24;
    int guide_repair_cap = 8;
    int local_repair_cap = 8;
    int local_repair_window = 3;
    int seed_agent_cap = 12;
    int seed_window = 5;
    std::vector<int> base_clearance_penalty;
    std::vector<int> topology_penalty;
    std::vector<int> hot_sector_bonus;
    std::vector<int> last_location;
    std::vector<int> stuck_streak;
    std::vector<bool> active_mask;
    std::vector<int> seed_rank;
};

PlannerState planner_state;

constexpr int kSectorRows = 3;
constexpr int kSectorCols = 3;
constexpr int kActiveFloor = 96;
constexpr int kActiveDivisor = 24;

bool same_signature(const SharedEnvironment* env)
{
    return env != nullptr &&
           planner_state.initialized &&
           env->map_name == planner_state.map_name &&
           env->rows == planner_state.rows &&
           env->cols == planner_state.cols &&
           env->num_of_agents == planner_state.agents;
}

int cell_degree(const SharedEnvironment* env, int location)
{
    if (env == nullptr ||
        location < 0 ||
        location >= static_cast<int>(env->map.size()) ||
        env->map[location] != 0)
    {
        return 0;
    }

    const int row = location / env->cols;
    const int col = location % env->cols;
    int degree = 0;
    const std::array<std::pair<int, int>, 4> dirs = {
        std::make_pair(0, 1),
        std::make_pair(1, 0),
        std::make_pair(0, -1),
        std::make_pair(-1, 0),
    };
    for (const auto& [dr, dc] : dirs)
    {
        const int nr = row + dr;
        const int nc = col + dc;
        if (nr < 0 || nr >= env->rows || nc < 0 || nc >= env->cols)
            continue;
        const int next = nr * env->cols + nc;
        if (env->map[next] == 0)
            degree += 1;
    }
    return degree;
}

bool is_turn_cell(const SharedEnvironment* env, int location)
{
    if (env == nullptr ||
        location < 0 ||
        location >= static_cast<int>(env->map.size()) ||
        env->map[location] != 0)
    {
        return false;
    }

    const int row = location / env->cols;
    const int col = location % env->cols;
    bool east = false;
    bool west = false;
    bool north = false;
    bool south = false;

    if (col + 1 < env->cols && env->map[location + 1] == 0)
        east = true;
    if (col - 1 >= 0 && env->map[location - 1] == 0)
        west = true;
    if (row + 1 < env->rows && env->map[location + env->cols] == 0)
        south = true;
    if (row - 1 >= 0 && env->map[location - env->cols] == 0)
        north = true;

    return (east || west) && (north || south) &&
           !(east && west) &&
           !(north && south);
}

int sector_id(const SharedEnvironment* env, int location)
{
    if (env == nullptr || location < 0)
        return 0;
    const int row = location / env->cols;
    const int col = location % env->cols;
    const int sector_row =
        std::max(0, std::min(kSectorRows - 1, row * kSectorRows / env->rows));
    const int sector_col =
        std::max(0, std::min(kSectorCols - 1, col * kSectorCols / env->cols));
    return sector_row * kSectorCols + sector_col;
}

void ensure_initialized(const SharedEnvironment* env)
{
    if (same_signature(env))
        return;

    planner_state = PlannerState();
    planner_state.initialized = true;
    planner_state.map_name = env->map_name;
    planner_state.rows = env->rows;
    planner_state.cols = env->cols;
    planner_state.agents = env->num_of_agents;
    planner_state.base_clearance_penalty.assign(env->map.size(), 0);
    planner_state.topology_penalty.assign(env->map.size(), 0);
    planner_state.hot_sector_bonus.assign(kSectorRows * kSectorCols, 0);
    planner_state.last_location.assign(env->num_of_agents, -1);
    planner_state.stuck_streak.assign(env->num_of_agents, 0);
    planner_state.active_mask.assign(env->num_of_agents, false);
    planner_state.seed_rank.assign(env->num_of_agents, std::numeric_limits<int>::max());

    for (int location = 0; location < static_cast<int>(env->map.size()); location++)
    {
        if (env->map[location] != 0)
            continue;

        const int degree = cell_degree(env, location);
        int penalty = 0;
        if (degree <= 1)
            penalty += 3;
        else if (degree == 2 && is_turn_cell(env, location))
            penalty += 1;

        const int row = location / env->cols;
        const int col = location % env->cols;
        int local_open = 0;
        for (int dr = -1; dr <= 1; dr++)
        {
            for (int dc = -1; dc <= 1; dc++)
            {
                const int nr = row + dr;
                const int nc = col + dc;
                if (nr < 0 || nr >= env->rows || nc < 0 || nc >= env->cols)
                    continue;
                const int next = nr * env->cols + nc;
                if (env->map[next] == 0)
                    local_open += 1;
            }
        }
        if (local_open <= 4)
            penalty += 1;

        planner_state.topology_penalty[location] = penalty;
    }
}

void rebuild_active_set(const SharedEnvironment* env,
                        const std::vector<int>* guide_deviation,
                        const std::vector<int>* goal_endpoint,
                        const std::vector<int>* location_pressure,
                        const std::vector<double>& base_priority,
                        std::vector<double>& local_priority,
                        std::vector<int>& clearance_penalty)
{
    ensure_initialized(env);
    if (planner_state.base_clearance_penalty.size() != clearance_penalty.size())
        planner_state.base_clearance_penalty = clearance_penalty;

    std::fill(planner_state.active_mask.begin(), planner_state.active_mask.end(), false);
    std::fill(planner_state.hot_sector_bonus.begin(), planner_state.hot_sector_bonus.end(), 0);
    std::fill(
        planner_state.seed_rank.begin(),
        planner_state.seed_rank.end(),
        std::numeric_limits<int>::max());

    std::vector<int> sector_demand(kSectorRows * kSectorCols, 0);
    int goal_agents = 0;
    long long pressure_sum = 0;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;
        const int goal = env->goal_locations[agent].front().first;
        sector_demand[sector_id(env, goal)] += 1;
        goal_agents += 1;
        if (location_pressure != nullptr)
        {
            const int current = env->start_states[agent].location;
            if (current >= 0 && current < static_cast<int>(location_pressure->size()))
                pressure_sum += (*location_pressure)[current];
        }
    }

    std::vector<std::pair<long long, int>> ranked;
    ranked.reserve(goal_agents);
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;

        const int current = env->start_states[agent].location;
        const int goal = env->goal_locations[agent].front().first;
        const int demand = sector_demand[sector_id(env, goal)];
        const int distance = DefaultPlanner::get_h(
            const_cast<SharedEnvironment*>(env), current, goal);
        const int deviation =
            guide_deviation != nullptr &&
                    agent < static_cast<int>(guide_deviation->size()) ?
                (*guide_deviation)[agent] :
                0;
        const int endpoint =
            goal_endpoint != nullptr &&
                    agent < static_cast<int>(goal_endpoint->size()) ?
                (*goal_endpoint)[agent] :
                0;
        const int pressure =
            location_pressure != nullptr &&
                    current >= 0 &&
                    current < static_cast<int>(location_pressure->size()) ?
                (*location_pressure)[current] :
                0;

        if (planner_state.last_location[agent] == current)
            planner_state.stuck_streak[agent] += 1;
        else
            planner_state.stuck_streak[agent] = 0;
        planner_state.last_location[agent] = current;

        const long long score =
            static_cast<long long>(demand) * 256 +
            static_cast<long long>(std::min(distance, 512)) +
            static_cast<long long>(deviation) * 24 +
            static_cast<long long>(pressure) * 16 +
            static_cast<long long>(endpoint) * 20 +
            static_cast<long long>(planner_state.stuck_streak[agent]) * 12;
        ranked.emplace_back(-score, agent);
    }

    std::sort(ranked.begin(), ranked.end());
    const int active_target =
        std::min(goal_agents, std::max(kActiveFloor, env->num_of_agents / kActiveDivisor));
    const int active_limit = std::min(active_target, static_cast<int>(ranked.size()));
    for (int idx = 0; idx < active_limit; idx++)
    {
        const int agent = ranked[idx].second;
        planner_state.active_mask[agent] = true;
        if (!env->goal_locations[agent].empty())
        {
            planner_state.hot_sector_bonus[sector_id(
                env, env->goal_locations[agent].front().first)] += 1;
        }
    }

    planner_state.guide_build_cap =
        std::min(36, std::max(12, active_limit / 12));
    planner_state.guide_repair_cap =
        std::min(12, std::max(4, active_limit / 32));
    planner_state.local_repair_cap =
        std::min(12, std::max(4, active_limit / 24));
    const double avg_pressure =
        goal_agents > 0 ? static_cast<double>(pressure_sum) / static_cast<double>(goal_agents) : 0.0;
    planner_state.execution_window = avg_pressure >= 6.0 ? 1 : (active_limit >= 192 ? 2 : 3);
    planner_state.local_repair_window =
        std::max(2, std::min(4, planner_state.execution_window + 1));
    planner_state.seed_agent_cap =
        std::min(24, std::max(8, active_limit / 10));
    planner_state.seed_window =
        std::max(4, std::min(6, planner_state.execution_window + 3));

    int next_seed_rank = 0;
    for (const auto& [neg_score, agent] : ranked)
    {
        if (next_seed_rank >= planner_state.seed_agent_cap)
            break;
        if (!planner_state.active_mask[agent])
            continue;
        planner_state.seed_rank[agent] = next_seed_rank;
        next_seed_rank += 1;
    }

    local_priority = base_priority;
    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (env->goal_locations[agent].empty())
            continue;
        if (planner_state.active_mask[agent])
        {
            local_priority[agent] +=
                24.0 + std::min(12, planner_state.stuck_streak[agent]) * 0.75;
        }
        else
        {
            local_priority[agent] += 2.0;
        }
    }

    clearance_penalty = planner_state.base_clearance_penalty;
    for (int location = 0; location < static_cast<int>(clearance_penalty.size()); location++)
    {
        if (location >= static_cast<int>(planner_state.topology_penalty.size()))
            break;
        clearance_penalty[location] += planner_state.topology_penalty[location];
        const int sector_bonus = planner_state.hot_sector_bonus[sector_id(env, location)];
        if (sector_bonus >= 6 && clearance_penalty[location] > 0)
            clearance_penalty[location] -= 1;
    }
}

} // namespace

void initialize(int, SharedEnvironment* env)
{
    if (env != nullptr)
        ensure_initialized(env);
}

int execution_window_cap(int requested_steps)
{
    if (requested_steps <= 0)
        return 0;
    return std::min(requested_steps, planner_state.execution_window);
}

void begin_episode(SharedEnvironment* env,
                   const std::vector<double>& base_priority,
                   std::vector<double>& local_priority,
                   std::vector<int>& clearance_penalty)
{
    if (env == nullptr)
        return;
    rebuild_active_set(
        env,
        nullptr,
        nullptr,
        nullptr,
        base_priority,
        local_priority,
        clearance_penalty);
}

void refresh_step(SharedEnvironment* env,
                  int,
                  const std::vector<int>& guide_deviation,
                  const std::vector<int>& goal_endpoint,
                  const std::vector<int>& location_pressure,
                  const std::vector<double>& base_priority,
                  std::vector<double>& local_priority,
                  std::vector<int>& clearance_penalty)
{
    if (env == nullptr)
        return;
    rebuild_active_set(
        env,
        &guide_deviation,
        &goal_endpoint,
        &location_pressure,
        base_priority,
        local_priority,
        clearance_penalty);
}

bool agent_is_active(int agent)
{
    return agent >= 0 &&
           agent < static_cast<int>(planner_state.active_mask.size()) &&
           planner_state.active_mask[agent];
}

int guide_build_cap(int fallback_cap)
{
    return planner_state.initialized ? planner_state.guide_build_cap : fallback_cap;
}

int guide_repair_cap(int fallback_cap)
{
    return planner_state.initialized ? planner_state.guide_repair_cap : fallback_cap;
}

int local_repair_cap(int fallback_cap)
{
    return planner_state.initialized ? planner_state.local_repair_cap : fallback_cap;
}

int local_repair_window_cap(int fallback_window)
{
    return planner_state.initialized ? planner_state.local_repair_window : fallback_window;
}

int seed_agent_cap(int fallback_cap)
{
    return planner_state.initialized ? planner_state.seed_agent_cap : fallback_cap;
}

int seed_window_cap(int fallback_window)
{
    return planner_state.initialized ? planner_state.seed_window : fallback_window;
}

int seed_rank(int agent)
{
    return planner_state.initialized &&
                   agent >= 0 &&
                   agent < static_cast<int>(planner_state.seed_rank.size()) ?
               planner_state.seed_rank[agent] :
               std::numeric_limits<int>::max();
}

} // namespace IronSolution2Lite
