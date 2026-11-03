#include "TaskScheduler.h"

#include "const.h"
#include "heuristics.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numeric>
#include <unordered_set>
#include <vector>

using SchedulerUtils::AssignmentSolution;
using SchedulerUtils::CandidateEdge;
using SchedulerUtils::GridInfo;
using SchedulerUtils::INF_COST;
using SchedulerUtils::SpatialTaskIndex;
using SchedulerUtils::TaskDescriptor;

namespace
{

constexpr int SMALL_EXHAUSTIVE_EDGE_THRESHOLD = 220000;
constexpr int EXACT_ASSIGNMENT_EDGE_THRESHOLD = 120000;
constexpr long long EXACT_ASSIGNMENT_WORK_THRESHOLD = 25000000LL;
constexpr int COMPACT_EXACT_ASSIGNMENT_EDGE_THRESHOLD = 280000;
constexpr long long COMPACT_EXACT_ASSIGNMENT_WORK_THRESHOLD = 50000000LL;
constexpr int DUMMY_ASSIGNMENT_COST = INF_COST / 4;
constexpr int NONEXACT_SWAP_AGENT_LIMIT = 96;
constexpr int SWAP_IMPROVEMENT_MARGIN = 2;

enum class ScheduleMode
{
    CompactRandom,
    Standard,
    StructuredLarge,
    MegaFleet,
};

inline int clamp_non_negative(int value)
{
    return std::max(0, value);
}

bool is_compact_random_like(const SharedEnvironment* env, double obstacle_density)
{
    if (env == nullptr)
    {
        return false;
    }

    if (env->map_name.find("random") != std::string::npos)
    {
        return true;
    }

    const int area = env->rows * env->cols;
    return area <= 1400
        && env->num_of_agents <= 160
        && obstacle_density >= 0.12
        && obstacle_density <= 0.32;
}

double degree_two_ratio(const GridInfo& grid)
{
    if (grid.traversable_cells.empty())
    {
        return 0.0;
    }
    int degree_two_count = 0;
    for (int loc : grid.traversable_cells)
    {
        if (grid.cell_degree(loc) == 2)
        {
            ++degree_two_count;
        }
    }
    return static_cast<double>(degree_two_count) / static_cast<double>(grid.traversable_cells.size());
}

double special_cell_ratio(const GridInfo& grid)
{
    if (grid.traversable_cells.empty())
    {
        return 0.0;
    }
    int special_count = 0;
    for (int loc : grid.traversable_cells)
    {
        if (grid.cell_special_type(loc) != 0)
        {
            ++special_count;
        }
    }
    return static_cast<double>(special_count) / static_cast<double>(grid.traversable_cells.size());
}

bool is_structured_large(const SharedEnvironment* env, const GridInfo& grid, double obstacle_density)
{
    if (env == nullptr)
    {
        return false;
    }

    const std::string& map_name = env->map_name;
    if (map_name.find("warehouse") != std::string::npos || map_name.find("sortation") != std::string::npos)
    {
        return true;
    }

    const int area = env->rows * env->cols;
    const double corridor_ratio = degree_two_ratio(grid);
    const double se_ratio = special_cell_ratio(grid);

    return env->num_of_agents >= 400
        && area >= 12000
        && (corridor_ratio >= 0.50 || se_ratio >= 0.02 || obstacle_density >= 0.30);
}

bool is_corridor_dense(const GridInfo& grid)
{
    return degree_two_ratio(grid) >= 0.56;
}

int choose_region_tile_size(const SharedEnvironment* env,
                            bool structured_large_mode,
                            bool mega_fleet_mode)
{
    const int area = env->rows * env->cols;
    if (mega_fleet_mode)
    {
        return (area >= 60000) ? 14 : 12;
    }
    if (structured_large_mode)
    {
        return (area >= 60000) ? 16 : 12;
    }
    if (area >= 100000)
    {
        return 18;
    }
    if (area >= 30000)
    {
        return 16;
    }
    return 12;
}

int compute_bin_size(const SharedEnvironment* env,
                     int num_tasks,
                     bool structured_large_mode,
                     bool mega_fleet_mode)
{
    if (num_tasks <= 0)
    {
        return 4;
    }

    const double area = static_cast<double>(env->rows) * static_cast<double>(env->cols);
    const double avg_area_per_task = area / static_cast<double>(num_tasks);
    int side = static_cast<int>(std::round(std::sqrt(std::max(1.0, avg_area_per_task))));
    if (mega_fleet_mode)
    {
        return std::clamp(side, 6, 10);
    }
    if (structured_large_mode)
    {
        return std::clamp(side, 8, 14);
    }
    return std::clamp(side, 4, 16);
}

ScheduleMode determine_mode(bool compact_random_like_mode,
                            bool structured_large_mode,
                            bool mega_fleet_mode)
{
    if (compact_random_like_mode)
    {
        return ScheduleMode::CompactRandom;
    }
    if (mega_fleet_mode)
    {
        return ScheduleMode::MegaFleet;
    }
    if (structured_large_mode)
    {
        return ScheduleMode::StructuredLarge;
    }
    return ScheduleMode::Standard;
}

int local_candidates_per_agent(ScheduleMode mode)
{
    switch (mode)
    {
        case ScheduleMode::CompactRandom:
            return 14;
        case ScheduleMode::Standard:
            return 12;
        case ScheduleMode::StructuredLarge:
            return 12;
        case ScheduleMode::MegaFleet:
            return 8;
    }
    return 12;
}

int fallback_candidates_per_agent(ScheduleMode mode)
{
    switch (mode)
    {
        case ScheduleMode::CompactRandom:
            return 28;
        case ScheduleMode::Standard:
            return 30;
        case ScheduleMode::StructuredLarge:
            return 30;
        case ScheduleMode::MegaFleet:
            return 18;
    }
    return 30;
}

int score_candidate_compact(const GridInfo& grid,
                            const State& state,
                            const TaskDescriptor& task)
{
    const int first_leg = grid.approx_distance(state.location, task.next_loc);
    const int turns = grid.turn_lower_bound(state, task.next_loc);
    const int deadend_penalty = (grid.cell_degree(task.next_loc) <= 1) ? 1 : 0;
    const int age_bonus = std::min(8, task.age_actions / 2);
    const int active_next_penalty = 8 * std::min(6, task.active_next_load);
    const int active_terminal_penalty = 3 * std::min(6, task.active_terminal_load);
    const int free_source_penalty = 2 * std::min(6, std::max(0, task.free_source_frequency - 1));
    const int free_terminal_penalty = std::min(4, std::max(0, task.free_terminal_frequency - 1));

    return 4 * first_leg
         + 2 * task.approx_tail_cost
         + 2 * turns
         + 2 * deadend_penalty
         + active_next_penalty
         + active_terminal_penalty
         + free_source_penalty
         + free_terminal_penalty
         - age_bonus;
}

int score_candidate_standard(const GridInfo& grid,
                             const State& state,
                             const TaskDescriptor& task,
                             bool corridor_dense_mode)
{
    const int first_leg = grid.approx_distance(state.location, task.next_loc);
    const int turns = grid.turn_lower_bound(state, task.next_loc);
    const int deadend_penalty = (grid.cell_degree(task.next_loc) <= 1) ? 1 : 0;
    const int next_bottleneck = std::max(0, 7 - task.next_open_area) + task.next_junction_distance / 3;
    const int terminal_bottleneck = std::max(0, 7 - task.terminal_open_area) + task.terminal_junction_distance / 4;
    const int source_queue_penalty = 3 * std::min(6, task.active_next_load)
                                   + std::min(6, std::max(0, task.free_source_frequency - 1));
    const int terminal_queue_penalty = std::min(4, task.active_terminal_load)
                                     + std::min(4, std::max(0, task.free_terminal_frequency - 1));
    const int region_penalty = 2 * std::min(8, task.active_next_region_load)
                             + std::min(6, std::max(0, task.free_source_region_frequency - 1))
                             + std::min(4, task.active_terminal_region_load);
    const int age_bonus = std::min(40, task.age_actions);
    const int popularity_reward = std::min(8, task.source_popularity / 4)
                                + std::min(6, task.source_region_popularity / 6);
    const int future_reward = std::min(8, task.terminal_region_value)
                            + std::min(6, task.source_region_pressure)
                            + std::min(4, task.terminal_special_value);
    const int bottleneck_penalty = next_bottleneck + (corridor_dense_mode ? terminal_bottleneck / 2 : 0);

    return 3 * first_leg
         + 2 * task.approx_tail_cost
         + task.future_source_cost
         + turns
         + deadend_penalty
         + source_queue_penalty
         + terminal_queue_penalty
         + region_penalty
         + bottleneck_penalty
         - age_bonus
         - popularity_reward
         - future_reward;
}

int score_candidate_structured(const GridInfo& grid,
                               const State& state,
                               const TaskDescriptor& task,
                               bool mega_fleet_mode,
                               bool corridor_dense_mode)
{
    const int first_leg = grid.approx_distance(state.location, task.next_loc);
    const int turns = grid.turn_lower_bound(state, task.next_loc);
    const int deadend_penalty = (grid.cell_degree(task.next_loc) <= 1) ? 1 : 0;
    const int next_bottleneck = std::max(0, 8 - task.next_open_area) + task.next_junction_distance / 2;
    const int terminal_bottleneck = std::max(0, 8 - task.terminal_open_area) + task.terminal_junction_distance / 3;
    const int source_queue_penalty = 10 * std::min(6, task.active_next_load)
                                   + 2 * std::min(12, std::max(0, task.free_source_frequency - 1));
    const int terminal_queue_penalty = 3 * std::min(6, task.active_terminal_load)
                                     + std::min(6, std::max(0, task.free_terminal_frequency - 1));
    const int region_penalty = 3 * std::min(10, task.active_next_region_load)
                             + 2 * std::min(10, std::max(0, task.free_source_region_frequency - 1))
                             + 2 * std::min(8, task.active_terminal_region_load);
    const int age_bonus = std::min(18, task.age_actions / 2);
    const int popularity_reward = std::min(6, task.source_popularity / 6)
                                + std::min(6, task.source_region_popularity / 8);
    const int terminal_reward = 2 * std::min(8, task.terminal_region_value)
                              + std::min(6, task.terminal_special_value);
    const int source_reward = std::min(6, task.source_region_pressure)
                            + std::min(4, task.source_special_pressure);
    const int bottleneck_penalty = 2 * next_bottleneck + terminal_bottleneck + (corridor_dense_mode ? next_bottleneck / 2 : 0);

    if (!mega_fleet_mode)
    {
        return 4 * first_leg
             + task.approx_tail_cost
             + task.future_source_cost / 2
             + 2 * turns
             + 2 * deadend_penalty
             + source_queue_penalty
             + terminal_queue_penalty / 2
             + region_penalty
             + bottleneck_penalty
             - age_bonus
             - popularity_reward
             - terminal_reward
             - source_reward;
    }

    const int mega_queue_penalty = 12 * std::min(8, task.active_next_load)
                                 + 3 * std::min(14, std::max(0, task.free_source_frequency - 1))
                                 + 2 * std::min(10, task.active_next_region_load)
                                 + 2 * std::min(10, std::max(0, task.free_source_region_frequency - 1));
    const int mega_bottleneck_penalty = 3 * next_bottleneck + terminal_bottleneck / 2;
    const int mega_reward = std::min(8, task.terminal_region_value)
                          + std::min(4, task.terminal_special_value)
                          + std::min(4, task.source_region_pressure);

    return 6 * first_leg
         + task.approx_tail_cost
         + 2 * turns
         + 2 * deadend_penalty
         + mega_queue_penalty
         + mega_bottleneck_penalty
         - std::min(10, age_bonus / 2)
         - mega_reward;
}

int score_candidate(const GridInfo& grid,
                    const State& state,
                    const TaskDescriptor& task,
                    ScheduleMode mode,
                    bool corridor_dense_mode)
{
    switch (mode)
    {
        case ScheduleMode::CompactRandom:
            return score_candidate_compact(grid, state, task);
        case ScheduleMode::Standard:
            return score_candidate_standard(grid, state, task, corridor_dense_mode);
        case ScheduleMode::StructuredLarge:
            return score_candidate_structured(grid, state, task, false, corridor_dense_mode);
        case ScheduleMode::MegaFleet:
            return score_candidate_structured(grid, state, task, true, corridor_dense_mode);
    }
    return score_candidate_standard(grid, state, task, corridor_dense_mode);
}

CandidateEdge make_edge(const GridInfo& grid,
                        const State& state,
                        const TaskDescriptor& task,
                        int agent_id,
                        int task_index,
                        ScheduleMode mode,
                        bool corridor_dense_mode)
{
    CandidateEdge edge;
    edge.agent_id = agent_id;
    edge.task_index = task_index;
    edge.score = score_candidate(grid, state, task, mode, corridor_dense_mode);
    edge.travel_cost = grid.approx_distance(state.location, task.next_loc);
    edge.task_id = task.task_id;
    edge.age_actions = task.age_actions;
    return edge;
}

bool better_edge(const CandidateEdge& lhs, const CandidateEdge& rhs)
{
    if (lhs.score != rhs.score) return lhs.score < rhs.score;
    if (lhs.travel_cost != rhs.travel_cost) return lhs.travel_cost < rhs.travel_cost;
    if (lhs.age_actions != rhs.age_actions) return lhs.age_actions > rhs.age_actions;
    if (lhs.task_id != rhs.task_id) return lhs.task_id < rhs.task_id;
    return lhs.agent_id < rhs.agent_id;
}

} // namespace

int TaskScheduler::region_id(int location) const
{
    if (location < 0 || location >= static_cast<int>(grid_info.row_of.size()))
    {
        return -1;
    }
    int rr = grid_info.row_of[location] / std::max(1, region_tile_size);
    int cc = grid_info.col_of[location] / std::max(1, region_tile_size);
    rr = std::clamp(rr, 0, std::max(0, region_rows - 1));
    cc = std::clamp(cc, 0, std::max(0, region_cols - 1));
    return rr * region_cols + cc;
}

void TaskScheduler::account_task_if_new(int task_id, const Task& task)
{
    if (!accounted_task_ids.insert(task_id).second)
    {
        return;
    }

    if (task.idx_next_loc < static_cast<int>(task.locations.size()))
    {
        const int source_loc = task.locations[task.idx_next_loc];
        if (source_loc >= 0 && source_loc < static_cast<int>(historical_source_counts.size()))
        {
            historical_source_counts[source_loc] += 1;
            const int rid = region_id(source_loc);
            if (rid >= 0 && rid < static_cast<int>(historical_source_region_counts.size()))
            {
                historical_source_region_counts[rid] += 1;
            }
        }
    }

    if (!task.locations.empty())
    {
        const int terminal_loc = task.locations.back();
        if (terminal_loc >= 0 && terminal_loc < static_cast<int>(historical_terminal_counts.size()))
        {
            historical_terminal_counts[terminal_loc] += 1;
            const int rid = region_id(terminal_loc);
            if (rid >= 0 && rid < static_cast<int>(historical_terminal_region_counts.size()))
            {
                historical_terminal_region_counts[rid] += 1;
            }
        }
    }
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    (void) preprocess_time_limit;

    if (!metadata_ready)
    {
        grid_info.initialize(env);
        historical_source_counts.assign(env->map.size(), 0);
        historical_terminal_counts.assign(env->map.size(), 0);
        const int obstacle_cells = static_cast<int>(std::count_if(env->map.begin(), env->map.end(), [](int cell) { return cell != 0; }));
        obstacle_density = env->map.empty() ? 0.0 : static_cast<double>(obstacle_cells) / static_cast<double>(env->map.size());
        compact_random_like_mode = is_compact_random_like(env, obstacle_density);
        structured_large_mode = is_structured_large(env, grid_info, obstacle_density) && !compact_random_like_mode;
        mega_fleet_mode = structured_large_mode && env->num_of_agents >= 3000;
        corridor_dense_mode = is_corridor_dense(grid_info);
        region_tile_size = choose_region_tile_size(env, structured_large_mode, mega_fleet_mode);
        region_rows = std::max(1, (env->rows + region_tile_size - 1) / region_tile_size);
        region_cols = std::max(1, (env->cols + region_tile_size - 1) / region_tile_size);
        region_count = std::max(1, region_rows * region_cols);
        historical_source_region_counts.assign(region_count, 0);
        historical_terminal_region_counts.assign(region_count, 0);
        metadata_ready = true;
    }

    DefaultPlanner::init_heuristics(env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    if (!metadata_ready)
    {
        initialize(time_limit);
    }

    const int scheduler_budget_ms = clamp_non_negative(time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    const TimePoint deadline = env->plan_start_time + std::chrono::milliseconds(scheduler_budget_ms);
    const ScheduleMode mode = determine_mode(compact_random_like_mode, structured_large_mode, mega_fleet_mode);
    const bool strict_region_quota_mode = mega_fleet_mode
        || env->map_name.find("warehouse") != std::string::npos;

    const int num_agents = env->num_of_agents;
    proposed_schedule.assign(num_agents, -1);

    const std::vector<State>* dispatch_states = &env->curr_states;
    std::vector<State> dispatch_state_snapshot;
    if (env->system_states.size() == static_cast<size_t>(num_agents))
    {
        dispatch_state_snapshot = env->system_states;
        dispatch_states = &dispatch_state_snapshot;
    }

    const int now_timestep = std::max(env->curr_timestep, env->system_timestep);

    if (!cache_ready || cached_schedule.size() != static_cast<size_t>(num_agents))
    {
        cached_schedule.assign(num_agents, -1);
        assignment_set_timestep.assign(num_agents, -1);
        if (env->curr_task_schedule.size() == static_cast<size_t>(num_agents))
        {
            cached_schedule = env->curr_task_schedule;
            std::fill(assignment_set_timestep.begin(), assignment_set_timestep.end(), now_timestep);
        }
        cache_ready = true;
    }

    for (int task_id : env->new_tasks)
    {
        const auto it = env->task_pool.find(task_id);
        if (it != env->task_pool.end())
        {
            account_task_if_new(task_id, it->second);
        }
    }

    std::unordered_set<int> newly_free(env->new_freeagents.begin(), env->new_freeagents.end());
    if (env->curr_task_schedule.size() == static_cast<size_t>(num_agents))
    {
        for (int agent = 0; agent < num_agents; ++agent)
        {
            const int env_task = env->curr_task_schedule[agent];
            if (cached_schedule[agent] < 0 && env_task >= 0)
            {
                cached_schedule[agent] = env_task;
                if (assignment_set_timestep[agent] < 0)
                {
                    assignment_set_timestep[agent] = now_timestep;
                }
            }
        }
    }

    std::vector<int> free_agents;
    free_agents.reserve(num_agents);
    std::unordered_set<int> currently_assigned_tasks;
    currently_assigned_tasks.reserve(num_agents * 2 + 1);

    for (int agent = 0; agent < num_agents; ++agent)
    {
        if (newly_free.find(agent) != newly_free.end())
        {
            cached_schedule[agent] = -1;
            assignment_set_timestep[agent] = -1;
        }

        int task_id = cached_schedule[agent];
        if (task_id >= 0)
        {
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end() || task_it->second.is_finished())
            {
                cached_schedule[agent] = -1;
                assignment_set_timestep[agent] = -1;
                task_id = -1;
            }
        }

        if (task_id < 0)
        {
            free_agents.push_back(agent);
            continue;
        }

        if (!currently_assigned_tasks.insert(task_id).second)
        {
            cached_schedule[agent] = -1;
            assignment_set_timestep[agent] = -1;
            free_agents.push_back(agent);
            continue;
        }

        proposed_schedule[agent] = task_id;
    }

    const int map_size = static_cast<int>(env->map.size());
    std::vector<int> active_next_loc_load(map_size, 0);
    std::vector<int> active_terminal_loc_load(map_size, 0);
    std::vector<int> active_next_region_load(region_count, 0);
    std::vector<int> active_terminal_region_load(region_count, 0);
    std::array<int, 3> active_next_special = {0, 0, 0};
    std::array<int, 3> active_terminal_special = {0, 0, 0};

    for (int task_id : currently_assigned_tasks)
    {
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
        {
            continue;
        }
        const Task& task = task_it->second;
        if (task.idx_next_loc < static_cast<int>(task.locations.size()))
        {
            const int next_loc = task.locations[task.idx_next_loc];
            if (next_loc >= 0 && next_loc < map_size)
            {
                active_next_loc_load[next_loc] += 1;
                const int rid = region_id(next_loc);
                if (rid >= 0) active_next_region_load[rid] += 1;
                const int stype = grid_info.cell_special_type(next_loc);
                if (stype >= 0 && stype < static_cast<int>(active_next_special.size()))
                {
                    active_next_special[stype] += 1;
                }
            }
        }
        if (!task.locations.empty())
        {
            const int terminal_loc = task.locations.back();
            if (terminal_loc >= 0 && terminal_loc < map_size)
            {
                active_terminal_loc_load[terminal_loc] += 1;
                const int rid = region_id(terminal_loc);
                if (rid >= 0) active_terminal_region_load[rid] += 1;
                const int stype = grid_info.cell_special_type(terminal_loc);
                if (stype >= 0 && stype < static_cast<int>(active_terminal_special.size()))
                {
                    active_terminal_special[stype] += 1;
                }
            }
        }
    }

    if (free_agents.empty() || std::chrono::steady_clock::now() >= deadline)
    {
        return;
    }

    std::vector<int> free_agent_region_counts(region_count, 0);
    std::array<int, 3> free_agent_special = {0, 0, 0};
    for (int agent : free_agents)
    {
        const State& state = dispatch_states->at(agent);
        const int rid = region_id(state.location);
        if (rid >= 0)
        {
            free_agent_region_counts[rid] += 1;
        }
        const int stype = (state.location >= 0 && state.location < map_size) ? grid_info.cell_special_type(state.location) : 0;
        if (stype >= 0 && stype < static_cast<int>(free_agent_special.size()))
        {
            free_agent_special[stype] += 1;
        }
    }

    std::vector<TaskDescriptor> free_tasks;
    free_tasks.reserve(env->task_pool.size());

    for (const auto& entry : env->task_pool)
    {
        const int task_id = entry.first;
        const Task& task = entry.second;
        if (currently_assigned_tasks.find(task_id) != currently_assigned_tasks.end())
        {
            continue;
        }
        if (task.idx_next_loc > 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        TaskDescriptor descriptor;
        descriptor.task_id = task_id;
        descriptor.next_loc = task.locations[task.idx_next_loc];
        descriptor.terminal_loc = task.locations.back();
        descriptor.approx_tail_cost = SchedulerUtils::estimate_remaining_tail_cost(grid_info, task);
        descriptor.age_actions = (now_timestep > task.t_revealed && env->max_counter > 0)
            ? (now_timestep - task.t_revealed) / env->max_counter
            : 0;
        descriptor.source_popularity = historical_source_counts[descriptor.next_loc]
                                     + historical_terminal_counts[descriptor.terminal_loc] / 2;
        descriptor.source_region = region_id(descriptor.next_loc);
        descriptor.terminal_region = region_id(descriptor.terminal_loc);
        if (descriptor.source_region >= 0)
        {
            descriptor.source_region_popularity = historical_source_region_counts[descriptor.source_region];
        }
        if (descriptor.terminal_region >= 0)
        {
            descriptor.terminal_region_popularity = historical_terminal_region_counts[descriptor.terminal_region];
        }
        descriptor.next_junction_distance = grid_info.cell_junction_distance(descriptor.next_loc);
        descriptor.terminal_junction_distance = grid_info.cell_junction_distance(descriptor.terminal_loc);
        descriptor.next_open_area = grid_info.cell_open_area(descriptor.next_loc);
        descriptor.terminal_open_area = grid_info.cell_open_area(descriptor.terminal_loc);
        descriptor.next_special_type = grid_info.cell_special_type(descriptor.next_loc);
        descriptor.terminal_special_type = grid_info.cell_special_type(descriptor.terminal_loc);
        free_tasks.push_back(descriptor);
    }

    if (free_tasks.empty() || std::chrono::steady_clock::now() >= deadline)
    {
        return;
    }

    std::vector<int> free_source_counts(map_size, 0);
    std::vector<int> free_terminal_counts(map_size, 0);
    std::vector<int> free_source_region_counts(region_count, 0);
    std::vector<int> free_terminal_region_counts(region_count, 0);
    std::array<int, 3> free_source_special = {0, 0, 0};

    for (const TaskDescriptor& descriptor : free_tasks)
    {
        free_source_counts[descriptor.next_loc] += 1;
        free_terminal_counts[descriptor.terminal_loc] += 1;
        if (descriptor.source_region >= 0)
        {
            free_source_region_counts[descriptor.source_region] += 1;
        }
        if (descriptor.terminal_region >= 0)
        {
            free_terminal_region_counts[descriptor.terminal_region] += 1;
        }
        if (descriptor.next_special_type >= 0 && descriptor.next_special_type < static_cast<int>(free_source_special.size()))
        {
            free_source_special[descriptor.next_special_type] += 1;
        }
    }

    for (TaskDescriptor& descriptor : free_tasks)
    {
        descriptor.active_next_load = active_next_loc_load[descriptor.next_loc];
        descriptor.active_terminal_load = active_terminal_loc_load[descriptor.terminal_loc];
        descriptor.free_source_frequency = free_source_counts[descriptor.next_loc];
        descriptor.free_terminal_frequency = free_terminal_counts[descriptor.terminal_loc];
        if (descriptor.source_region >= 0)
        {
            descriptor.active_next_region_load = active_next_region_load[descriptor.source_region];
            descriptor.free_source_region_frequency = free_source_region_counts[descriptor.source_region];
            descriptor.source_region_pressure = std::max(
                0,
                free_source_region_counts[descriptor.source_region]
                    - free_agent_region_counts[descriptor.source_region]
                    - active_next_region_load[descriptor.source_region]);
        }
        if (descriptor.terminal_region >= 0)
        {
            descriptor.active_terminal_region_load = active_terminal_region_load[descriptor.terminal_region];
            descriptor.free_terminal_region_frequency = free_terminal_region_counts[descriptor.terminal_region];
            descriptor.terminal_region_value = std::max(
                0,
                free_source_region_counts[descriptor.terminal_region]
                    - free_agent_region_counts[descriptor.terminal_region]
                    - active_terminal_region_load[descriptor.terminal_region]);
        }
        if (descriptor.next_special_type >= 0 && descriptor.next_special_type < static_cast<int>(free_source_special.size()))
        {
            descriptor.source_special_pressure = std::max(
                0,
                free_source_special[descriptor.next_special_type]
                    - free_agent_special[descriptor.next_special_type]
                    - active_next_special[descriptor.next_special_type]);
        }
        if (descriptor.terminal_special_type >= 0 && descriptor.terminal_special_type < static_cast<int>(free_source_special.size()))
        {
            descriptor.terminal_special_value = std::max(
                0,
                free_source_special[descriptor.terminal_special_type]
                    - free_agent_special[descriptor.terminal_special_type]
                    - active_terminal_special[descriptor.terminal_special_type]);
        }
    }

    auto source_new_assignment_capacity = [&](int location) -> int {
        int cap = 1;
        const int open_area = grid_info.cell_open_area(location);
        if (open_area >= 8) ++cap;
        if (open_area >= 13) ++cap;
        if (grid_info.cell_junction_distance(location) >= 4)
        {
            cap = std::min(cap, 1);
        }
        if (grid_info.cell_special_type(location) != 0)
        {
            cap = std::min(cap, 2);
        }
        return std::max(1, cap);
    };

    std::vector<int> region_new_assignment_quota(region_count, std::numeric_limits<int>::max());
    std::vector<int> region_flow_bonus(region_count, 0);
    if (strict_region_quota_mode)
    {
        std::vector<int> region_source_capacity(region_count, 0);
        std::vector<int> region_unique_source_counts(region_count, 0);
        std::vector<uint8_t> seen_source_cell(map_size, 0);

        for (const TaskDescriptor& descriptor : free_tasks)
        {
            const int source_region = descriptor.source_region;
            if (source_region < 0)
            {
                continue;
            }
            if (!seen_source_cell[descriptor.next_loc])
            {
                seen_source_cell[descriptor.next_loc] = 1;
                const int allow_new = std::max(0, source_new_assignment_capacity(descriptor.next_loc) - active_next_loc_load[descriptor.next_loc]);
                region_source_capacity[source_region] += allow_new;
                region_unique_source_counts[source_region] += 1;
            }
        }

        for (int rid = 0; rid < region_count; ++rid)
        {
            const int shortage = std::max(
                0,
                free_source_region_counts[rid]
                    - free_agent_region_counts[rid]
                    - active_next_region_load[rid]);

            int quota = region_source_capacity[rid];
            if (region_unique_source_counts[rid] > 0)
            {
                const int spread_cap = mega_fleet_mode
                    ? std::max(1, region_unique_source_counts[rid] / 2 + 1)
                    : std::max(1, (2 * region_unique_source_counts[rid]) / 3 + 1);
                quota = std::min(quota, spread_cap);
                if (shortage > 0)
                {
                    quota = std::min(free_source_region_counts[rid], quota + 1);
                }
            }
            if (active_next_region_load[rid] > 0)
            {
                quota = std::max(0, quota - active_next_region_load[rid] / (mega_fleet_mode ? 2 : 3));
            }
            quota = std::min(quota, free_source_region_counts[rid]);
            region_new_assignment_quota[rid] = quota;
            region_flow_bonus[rid] = std::min(12, 2 * shortage) + std::min(6, quota);
        }
    }

    const int desired_bin_size = compute_bin_size(env, static_cast<int>(free_tasks.size()), structured_large_mode, mega_fleet_mode);
    SpatialTaskIndex task_index;
    task_index.build(grid_info, desired_bin_size, free_tasks);

    for (int idx = 0; idx < static_cast<int>(free_tasks.size()); ++idx)
    {
        free_tasks[idx].future_source_cost = task_index.nearest_task_distance(
            free_tasks[idx].terminal_loc,
            free_tasks,
            nullptr,
            idx);
    }

    std::vector<int> assigned_task_index(num_agents, -1);
    const int num_free_agents = static_cast<int>(free_agents.size());
    const int num_free_tasks = static_cast<int>(free_tasks.size());
    const long long exhaustive_edges = static_cast<long long>(num_free_agents) * static_cast<long long>(num_free_tasks);
    const int exact_edge_threshold = compact_random_like_mode
        ? COMPACT_EXACT_ASSIGNMENT_EDGE_THRESHOLD
        : EXACT_ASSIGNMENT_EDGE_THRESHOLD;
    const long long exact_work_threshold = compact_random_like_mode
        ? COMPACT_EXACT_ASSIGNMENT_WORK_THRESHOLD
        : EXACT_ASSIGNMENT_WORK_THRESHOLD;
    const bool exact_mode = exhaustive_edges <= exact_edge_threshold
                         && static_cast<long long>(num_free_agents) * static_cast<long long>(num_free_agents)
                            * static_cast<long long>(std::max(num_free_agents, num_free_tasks))
                            <= exact_work_threshold;

    auto effective_score = [&](const State& state, const TaskDescriptor& task) -> int
    {
        int score = score_candidate(grid_info, state, task, mode, corridor_dense_mode);
        if (strict_region_quota_mode && task.source_region >= 0 && task.source_region < region_count)
        {
            score -= region_flow_bonus[task.source_region];
            if (region_new_assignment_quota[task.source_region] == 0)
            {
                score += mega_fleet_mode ? 10 : 6;
            }
        }
        return score;
    };

    auto make_effective_edge = [&](const State& state,
                                   const TaskDescriptor& task,
                                   int agent_id,
                                   int task_index) -> CandidateEdge
    {
        CandidateEdge edge = make_edge(
            grid_info,
            state,
            task,
            agent_id,
            task_index,
            mode,
            corridor_dense_mode);
        edge.score = effective_score(state, task);
        return edge;
    };

    auto rank_candidates_for_agent = [&](int agent,
                                         int desired_count,
                                         const std::vector<uint8_t>* active_mask) -> std::vector<int>
    {
        const State& state = dispatch_states->at(agent);
        const int query_count = desired_count + (strict_region_quota_mode ? (mega_fleet_mode ? 8 : 4) : 0);
        std::vector<int> candidates = task_index.query_candidate_tasks(state.location, query_count, active_mask, -1);
        std::sort(candidates.begin(), candidates.end(), [&](int lhs, int rhs) {
            const int lhs_score = effective_score(state, free_tasks[lhs]);
            const int rhs_score = effective_score(state, free_tasks[rhs]);
            if (lhs_score != rhs_score) return lhs_score < rhs_score;
            const int lhs_dist = grid_info.approx_distance(state.location, free_tasks[lhs].next_loc);
            const int rhs_dist = grid_info.approx_distance(state.location, free_tasks[rhs].next_loc);
            if (lhs_dist != rhs_dist) return lhs_dist < rhs_dist;
            return free_tasks[lhs].task_id < free_tasks[rhs].task_id;
        });
        candidates.erase(std::unique(candidates.begin(), candidates.end()), candidates.end());
        if (static_cast<int>(candidates.size()) > desired_count)
        {
            candidates.resize(desired_count);
        }
        return candidates;
    };

    std::vector<std::vector<int>> candidate_lists(num_agents);

    if (exact_mode)
    {
        const int padded_cols = std::max(num_free_agents, num_free_tasks);
        std::vector<std::vector<int>> cost_matrix(num_free_agents, std::vector<int>(padded_cols, DUMMY_ASSIGNMENT_COST));
        for (int row = 0; row < num_free_agents; ++row)
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                break;
            }
            const State& state = dispatch_states->at(free_agents[row]);
            for (int task_idx = 0; task_idx < num_free_tasks; ++task_idx)
            {
                cost_matrix[row][task_idx] = effective_score(state, free_tasks[task_idx]);
            }
        }
        AssignmentSolution solution = SchedulerUtils::solve_rectangular_assignment(cost_matrix);
        if (solution.solved)
        {
            for (int row = 0; row < num_free_agents; ++row)
            {
                const int col = solution.column_for_row[row];
                if (col >= 0 && col < num_free_tasks)
                {
                    assigned_task_index[free_agents[row]] = col;
                }
            }
        }
    }
    else
    {
        std::vector<CandidateEdge> edges;
        const bool exhaustive_mode = exhaustive_edges <= SMALL_EXHAUSTIVE_EDGE_THRESHOLD;
        std::vector<uint8_t> task_assigned(num_free_tasks, 0);
        std::vector<int> region_assigned_count(region_count, 0);

        if (exhaustive_mode)
        {
            edges.reserve(static_cast<size_t>(exhaustive_edges));
            for (int agent : free_agents)
            {
                const State& state = dispatch_states->at(agent);
                for (int task_index_id = 0; task_index_id < num_free_tasks; ++task_index_id)
                {
                    edges.push_back(make_effective_edge(
                        state,
                        free_tasks[task_index_id],
                        agent,
                        task_index_id));
                }
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    break;
                }
            }
        }
        else
        {
            const int local_k = local_candidates_per_agent(mode);
            edges.reserve(static_cast<size_t>(num_free_agents) * local_k);
            for (int agent : free_agents)
            {
                std::vector<int> candidates = rank_candidates_for_agent(agent, local_k, nullptr);
                candidate_lists[agent] = candidates;
                const State& state = dispatch_states->at(agent);
                for (int task_index_id : candidates)
                {
                    edges.push_back(make_effective_edge(
                        state,
                        free_tasks[task_index_id],
                        agent,
                        task_index_id));
                }
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    break;
                }
            }
        }

        std::sort(edges.begin(), edges.end(), better_edge);

        std::vector<uint8_t> agent_assigned(num_agents, 0);
        for (const CandidateEdge& edge : edges)
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                break;
            }
            if (agent_assigned[edge.agent_id] || task_assigned[edge.task_index])
            {
                continue;
            }

            const int source_region = free_tasks[edge.task_index].source_region;
            if (strict_region_quota_mode
                && source_region >= 0
                && region_assigned_count[source_region] >= region_new_assignment_quota[source_region])
            {
                continue;
            }

            assigned_task_index[edge.agent_id] = edge.task_index;
            agent_assigned[edge.agent_id] = 1;
            task_assigned[edge.task_index] = 1;
            if (source_region >= 0)
            {
                region_assigned_count[source_region] += 1;
            }
        }

        std::vector<uint8_t> task_available(task_assigned.size(), 0);
        for (size_t idx = 0; idx < task_assigned.size(); ++idx)
        {
            task_available[idx] = static_cast<uint8_t>(!task_assigned[idx]);
        }

        const int fallback_k = fallback_candidates_per_agent(mode);
        std::vector<int> new_source_assignment_count(map_size, 0);

        for (int agent : free_agents)
        {
            if (assigned_task_index[agent] >= 0 || std::chrono::steady_clock::now() >= deadline)
            {
                continue;
            }

            std::vector<int> candidates = rank_candidates_for_agent(agent, fallback_k, &task_available);
            if (candidates.empty() && !candidate_lists[agent].empty())
            {
                candidates = candidate_lists[agent];
            }
            if (static_cast<int>(candidates.size()) < fallback_k)
            {
                std::vector<int> merged = candidate_lists[agent];
                merged.insert(merged.end(), candidates.begin(), candidates.end());
                std::sort(merged.begin(), merged.end(), [&](int lhs, int rhs) {
                    const State& state = dispatch_states->at(agent);
                    const int lhs_score = effective_score(state, free_tasks[lhs]);
                    const int rhs_score = effective_score(state, free_tasks[rhs]);
                    if (lhs_score != rhs_score) return lhs_score < rhs_score;
                    return free_tasks[lhs].task_id < free_tasks[rhs].task_id;
                });
                merged.erase(std::unique(merged.begin(), merged.end()), merged.end());
                if (static_cast<int>(merged.size()) > fallback_k)
                {
                    merged.resize(fallback_k);
                }
                candidates.swap(merged);
            }
            candidate_lists[agent] = candidates;

            int best_task_index = -1;
            CandidateEdge best_edge;
            bool found_under_region_quota = false;
            const State& state = dispatch_states->at(agent);
            for (int task_index_id : candidates)
            {
                if (task_assigned[task_index_id])
                {
                    continue;
                }

                const int source_region = free_tasks[task_index_id].source_region;
                const bool region_has_room = !strict_region_quota_mode
                    || source_region < 0
                    || region_assigned_count[source_region] < region_new_assignment_quota[source_region];
                if (!region_has_room && found_under_region_quota)
                {
                    continue;
                }

                CandidateEdge edge = make_effective_edge(
                    state,
                    free_tasks[task_index_id],
                    agent,
                    task_index_id);
                if (best_task_index < 0 || better_edge(edge, best_edge) || (!found_under_region_quota && region_has_room))
                {
                    best_task_index = task_index_id;
                    best_edge = edge;
                    found_under_region_quota = region_has_room;
                }
            }

            if (best_task_index >= 0)
            {
                assigned_task_index[agent] = best_task_index;
                task_assigned[best_task_index] = 1;
                task_available[best_task_index] = 0;
                const int source_region = free_tasks[best_task_index].source_region;
                if (source_region >= 0)
                {
                    region_assigned_count[source_region] += 1;
                }
            }
        }

        if (strict_region_quota_mode && std::chrono::steady_clock::now() < deadline)
        {
            auto source_new_assignment_capacity = [&](int location) -> int {
                int cap = 1;
                const int open_area = grid_info.cell_open_area(location);
                if (open_area >= 8) ++cap;
                if (open_area >= 13) ++cap;
                if (grid_info.cell_junction_distance(location) >= 4)
                {
                    cap = std::min(cap, 1);
                }
                if (grid_info.cell_special_type(location) != 0)
                {
                    cap = std::min(cap, 2);
                }
                return std::max(1, cap);
            };

            std::vector<std::vector<int>> agents_by_source(map_size);
            for (int agent : free_agents)
            {
                const int task_index_id = assigned_task_index[agent];
                if (task_index_id < 0)
                {
                    continue;
                }
                const int source_loc = free_tasks[task_index_id].next_loc;
                new_source_assignment_count[source_loc] += 1;
                agents_by_source[source_loc].push_back(agent);
            }

            std::vector<int> agents_to_reassign;
            for (int location = 0; location < map_size && std::chrono::steady_clock::now() < deadline; ++location)
            {
                if (agents_by_source[location].empty())
                {
                    continue;
                }
                const int allow_new = std::max(0, source_new_assignment_capacity(location) - active_next_loc_load[location]);
                if (static_cast<int>(agents_by_source[location].size()) <= allow_new)
                {
                    continue;
                }
                std::sort(agents_by_source[location].begin(), agents_by_source[location].end(), [&](int lhs, int rhs) {
                    const int lhs_task = assigned_task_index[lhs];
                    const int rhs_task = assigned_task_index[rhs];
                    const int lhs_score = effective_score(dispatch_states->at(lhs), free_tasks[lhs_task]);
                    const int rhs_score = effective_score(dispatch_states->at(rhs), free_tasks[rhs_task]);
                    if (lhs_score != rhs_score) return lhs_score > rhs_score; // worse first
                    const int lhs_dist = grid_info.approx_distance(dispatch_states->at(lhs).location, free_tasks[lhs_task].next_loc);
                    const int rhs_dist = grid_info.approx_distance(dispatch_states->at(rhs).location, free_tasks[rhs_task].next_loc);
                    return lhs_dist > rhs_dist;
                });

                for (size_t idx = static_cast<size_t>(allow_new); idx < agents_by_source[location].size(); ++idx)
                {
                    const int agent = agents_by_source[location][idx];
                    const int old_task = assigned_task_index[agent];
                    if (old_task < 0)
                    {
                        continue;
                    }
                    assigned_task_index[agent] = -1;
                    task_assigned[old_task] = 0;
                    task_available[old_task] = 1;
                    new_source_assignment_count[location] -= 1;
                    const int old_region = free_tasks[old_task].source_region;
                    if (old_region >= 0)
                    {
                        region_assigned_count[old_region] -= 1;
                    }
                    agents_to_reassign.push_back(agent);
                }
            }

            for (int agent : agents_to_reassign)
            {
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    break;
                }

                std::vector<int> candidates = candidate_lists[agent];
                if (candidates.empty())
                {
                    candidates = rank_candidates_for_agent(agent, fallback_k, &task_available);
                }
                candidate_lists[agent] = candidates;

                int best_task_index = -1;
                CandidateEdge best_edge;
                bool found_feasible = false;
                const State& state = dispatch_states->at(agent);
                for (int task_index_id : candidates)
                {
                    if (task_assigned[task_index_id])
                    {
                        continue;
                    }

                    const int source_loc = free_tasks[task_index_id].next_loc;
                    const int allow_new = std::max(0, source_new_assignment_capacity(source_loc) - active_next_loc_load[source_loc]);
                    const bool source_has_room = new_source_assignment_count[source_loc] < allow_new;
                    const int source_region = free_tasks[task_index_id].source_region;
                    const bool region_has_room = !strict_region_quota_mode
                        || source_region < 0
                        || region_assigned_count[source_region] < region_new_assignment_quota[source_region];
                    const bool fully_feasible = source_has_room && region_has_room;
                    if (!fully_feasible && found_feasible)
                    {
                        continue;
                    }

                    CandidateEdge edge = make_effective_edge(
                        state,
                        free_tasks[task_index_id],
                        agent,
                        task_index_id);

                    if (best_task_index < 0 || better_edge(edge, best_edge) || (!found_feasible && fully_feasible))
                    {
                        best_task_index = task_index_id;
                        best_edge = edge;
                        found_feasible = fully_feasible;
                    }
                }

                if (best_task_index >= 0)
                {
                    assigned_task_index[agent] = best_task_index;
                    task_assigned[best_task_index] = 1;
                    task_available[best_task_index] = 0;
                    new_source_assignment_count[free_tasks[best_task_index].next_loc] += 1;
                    const int source_region = free_tasks[best_task_index].source_region;
                    if (source_region >= 0)
                    {
                        region_assigned_count[source_region] += 1;
                    }
                }
            }
        }

        if (strict_region_quota_mode && std::chrono::steady_clock::now() < deadline)
        {
            std::vector<std::vector<int>> agents_by_region(region_count);
            for (int agent : free_agents)
            {
                const int task_index_id = assigned_task_index[agent];
                if (task_index_id < 0)
                {
                    continue;
                }
                const int source_region = free_tasks[task_index_id].source_region;
                if (source_region >= 0)
                {
                    agents_by_region[source_region].push_back(agent);
                }
            }

            std::vector<int> region_reassign_agents;
            for (int rid = 0; rid < region_count && std::chrono::steady_clock::now() < deadline; ++rid)
            {
                const int allow_region = std::max(0, region_new_assignment_quota[rid]);
                if (static_cast<int>(agents_by_region[rid].size()) <= allow_region)
                {
                    continue;
                }

                std::sort(agents_by_region[rid].begin(), agents_by_region[rid].end(), [&](int lhs, int rhs) {
                    const int lhs_task = assigned_task_index[lhs];
                    const int rhs_task = assigned_task_index[rhs];
                    const int lhs_score = effective_score(dispatch_states->at(lhs), free_tasks[lhs_task]);
                    const int rhs_score = effective_score(dispatch_states->at(rhs), free_tasks[rhs_task]);
                    if (lhs_score != rhs_score) return lhs_score > rhs_score;
                    return grid_info.approx_distance(dispatch_states->at(lhs).location, free_tasks[lhs_task].next_loc)
                         > grid_info.approx_distance(dispatch_states->at(rhs).location, free_tasks[rhs_task].next_loc);
                });

                for (size_t idx = static_cast<size_t>(allow_region); idx < agents_by_region[rid].size(); ++idx)
                {
                    const int agent = agents_by_region[rid][idx];
                    const int old_task = assigned_task_index[agent];
                    if (old_task < 0)
                    {
                        continue;
                    }
                    assigned_task_index[agent] = -1;
                    task_assigned[old_task] = 0;
                    task_available[old_task] = 1;
                    new_source_assignment_count[free_tasks[old_task].next_loc] -= 1;
                    region_assigned_count[rid] -= 1;
                    region_reassign_agents.push_back(agent);
                }
            }

            for (int agent : region_reassign_agents)
            {
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    break;
                }

                std::vector<int> candidates = candidate_lists[agent];
                if (candidates.empty())
                {
                    candidates = rank_candidates_for_agent(agent, fallback_k, &task_available);
                }

                int best_task_index = -1;
                CandidateEdge best_edge;
                bool found_under_region_quota = false;
                const State& state = dispatch_states->at(agent);
                for (int task_index_id : candidates)
                {
                    if (task_assigned[task_index_id])
                    {
                        continue;
                    }

                    const int source_loc = free_tasks[task_index_id].next_loc;
                    const int allow_new = std::max(0, source_new_assignment_capacity(source_loc) - active_next_loc_load[source_loc]);
                    const bool source_has_room = new_source_assignment_count[source_loc] < allow_new;
                    const int source_region = free_tasks[task_index_id].source_region;
                    const bool region_has_room = source_region < 0
                        || region_assigned_count[source_region] < region_new_assignment_quota[source_region];
                    const bool fully_feasible = source_has_room && region_has_room;
                    if (!fully_feasible && found_under_region_quota)
                    {
                        continue;
                    }

                    CandidateEdge edge = make_effective_edge(
                        state,
                        free_tasks[task_index_id],
                        agent,
                        task_index_id);
                    if (best_task_index < 0 || better_edge(edge, best_edge) || (!found_under_region_quota && fully_feasible))
                    {
                        best_task_index = task_index_id;
                        best_edge = edge;
                        found_under_region_quota = fully_feasible;
                    }
                }

                if (best_task_index >= 0)
                {
                    assigned_task_index[agent] = best_task_index;
                    task_assigned[best_task_index] = 1;
                    task_available[best_task_index] = 0;
                    new_source_assignment_count[free_tasks[best_task_index].next_loc] += 1;
                    const int source_region = free_tasks[best_task_index].source_region;
                    if (source_region >= 0)
                    {
                        region_assigned_count[source_region] += 1;
                    }
                }
            }
        }

        std::vector<int> matched_agents;
        matched_agents.reserve(free_agents.size());
        for (int agent : free_agents)
        {
            if (assigned_task_index[agent] >= 0)
            {
                matched_agents.push_back(agent);
            }
        }

        if (matched_agents.size() <= NONEXACT_SWAP_AGENT_LIMIT)
        {
            bool improved = true;
            int rounds = 0;
            while (improved && rounds < 2 && std::chrono::steady_clock::now() < deadline)
            {
                improved = false;
                ++rounds;
                for (size_t i = 0; i < matched_agents.size() && std::chrono::steady_clock::now() < deadline; ++i)
                {
                    const int agent_i = matched_agents[i];
                    const int task_i = assigned_task_index[agent_i];
                    const State& state_i = dispatch_states->at(agent_i);
                    for (size_t j = i + 1; j < matched_agents.size(); ++j)
                    {
                        const int agent_j = matched_agents[j];
                        const int task_j = assigned_task_index[agent_j];
                        const State& state_j = dispatch_states->at(agent_j);

                        const int current_cost = effective_score(state_i, free_tasks[task_i])
                                               + effective_score(state_j, free_tasks[task_j]);
                        const int swapped_cost = effective_score(state_i, free_tasks[task_j])
                                               + effective_score(state_j, free_tasks[task_i]);
                        if (swapped_cost + SWAP_IMPROVEMENT_MARGIN < current_cost)
                        {
                            std::swap(assigned_task_index[agent_i], assigned_task_index[agent_j]);
                            improved = true;
                        }
                    }
                }
            }
        }
    }

    for (int agent : free_agents)
    {
        const int task_index_id = assigned_task_index[agent];
        const int new_task_id = (task_index_id >= 0) ? free_tasks[task_index_id].task_id : -1;
        proposed_schedule[agent] = new_task_id;
        if (new_task_id != cached_schedule[agent])
        {
            cached_schedule[agent] = new_task_id;
            assignment_set_timestep[agent] = (new_task_id >= 0) ? now_timestep : -1;
        }
    }
}
