#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
#include <cstdlib>
#include <fstream>
#endif
#include <limits>
#include <unordered_set>
#include <vector>

namespace
{

std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

struct RegionStats
{
    int traversable_count = 0;
    int obstacle_count = 0;
    int bottleneck_count = 0;
    int free_neighbor_degree_sum = 0;
    double obstacle_density = 0.0;
    double average_free_degree = 0.0;
    int center_row = 0;
    int center_col = 0;
    std::vector<int> adjacent_regions;
};

struct PreprocessedMap
{
    int rows = 0;
    int cols = 0;
    int region_side = 0;
    int region_rows = 0;
    int region_cols = 0;
    int traversable_count = 0;
    int obstacle_count = 0;
    double traversable_ratio = 0.0;
    bool complete = false;
    std::vector<int> cell_to_region;
    std::vector<RegionStats> regions;
};

struct ShadowTrafficState
{
    bool enabled = false;
    std::vector<int> target_load;
    std::vector<std::vector<int>> flow_count;
};

struct RegionHeatState
{
    std::vector<double> delay_heat;
    std::vector<double> wait_heat;
    std::vector<int> previous_location;
    std::vector<int> previous_orientation;
    int observed_delayed_agents = 0;
    double total_heat = 0.0;
};

struct RuntimeScanProfile
{
    bool enabled = false;
    bool tight_budget = false;
    bool dense_start_dispatch = false;
    int per_agent_check_limit = std::numeric_limits<int>::max();
    int local_limit = std::numeric_limits<int>::max();
    int adjacent_limit = std::numeric_limits<int>::max();
    int global_limit = std::numeric_limits<int>::max();
    int global_region_radius = -1;
};

struct DenseStartBucketSignal
{
    int sampled_agents = 0;
    double avg_local_bucket_size = 0.0;
    double avg_adjacent_bucket_size = 0.0;
};

#ifdef FOURTH_STRATEGY_DIAGNOSTICS
struct FourthStrategyDiagnostics
{
    int timestep = 0;
    int elapsed_ms = 0;
    int time_limit = 0;
    int free_agents = 0;
    int available_tasks = 0;
    int assignments_made = 0;
    int local_assignments = 0;
    int adjacent_assignments = 0;
    int global_radius_assignments = 0;
    int global_relaxed_assignments = 0;
    int unassigned_free_agents = 0;
    long long assigned_distance_sum = 0;
    int max_assigned_distance = 0;
    long long local_bucket_size_sum = 0;
    int max_local_bucket_size = 0;
    long long adjacent_bucket_size_sum = 0;
    int max_adjacent_bucket_size = 0;
    bool scan_profile_enabled = false;
    bool dense_start_dispatch = false;
    bool use_heat_penalty = false;
    bool shadow_traffic_enabled = false;
    int shadow_sampled_agents = 0;
    int shadow_same_as_greedy = 0;
    int shadow_unique_tasks = 0;
    long long shadow_distance_delta_sum = 0;
    int shadow_max_target_region_load = 0;
    int shadow_elapsed_ms = 0;
};
#endif

PreprocessedMap preprocessed_map;
RegionHeatState region_heat;

constexpr double MAX_SHADOW_TRAFFIC_PENALTY = 32.0;
constexpr double MAX_REGION_HEAT = 40.0;
constexpr double MAX_HEAT_PENALTY = 16.0;
constexpr double REGION_HEAT_DECAY = 0.90;

bool task_finished(const Task& task)
{
    return task.idx_next_loc >= static_cast<int>(task.locations.size());
}

int ceil_div(int value, int divisor)
{
    return divisor > 0 ? (value + divisor - 1) / divisor : 0;
}

bool preprocessing_expired(const TimePoint& deadline)
{
    return std::chrono::steady_clock::now() > deadline;
}

bool is_traversable(SharedEnvironment* env, int loc)
{
    return loc >= 0 &&
        loc < static_cast<int>(env->map.size()) &&
        env->map[loc] == 0;
}

int region_for_cell(int row, int col)
{
    if (preprocessed_map.region_side <= 0 || preprocessed_map.region_cols <= 0)
    {
        return -1;
    }

    const int region_row = std::min(row / preprocessed_map.region_side, preprocessed_map.region_rows - 1);
    const int region_col = std::min(col / preprocessed_map.region_side, preprocessed_map.region_cols - 1);
    return region_row * preprocessed_map.region_cols + region_col;
}

bool valid_region(int region_id)
{
    return region_id >= 0 && region_id < static_cast<int>(preprocessed_map.regions.size());
}

int region_for_location(int loc)
{
    if (!preprocessed_map.complete ||
        loc < 0 ||
        loc >= static_cast<int>(preprocessed_map.cell_to_region.size()))
    {
        return -1;
    }

    const int region_id = preprocessed_map.cell_to_region[loc];
    return valid_region(region_id) ? region_id : -1;
}

int free_neighbor_degree(SharedEnvironment* env, int loc)
{
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    int degree = 0;

    if (row > 0 && is_traversable(env, loc - env->cols))
    {
        degree++;
    }
    if (row + 1 < env->rows && is_traversable(env, loc + env->cols))
    {
        degree++;
    }
    if (col > 0 && is_traversable(env, loc - 1))
    {
        degree++;
    }
    if (col + 1 < env->cols && is_traversable(env, loc + 1))
    {
        degree++;
    }

    return degree;
}

void build_region_preprocessing(SharedEnvironment* env, const TimePoint& deadline)
{
    preprocessed_map = PreprocessedMap();
    preprocessed_map.rows = env->rows;
    preprocessed_map.cols = env->cols;

    const int area = env->rows * env->cols;
    if (env->rows <= 0 ||
        env->cols <= 0 ||
        area <= 0 ||
        static_cast<int>(env->map.size()) < area)
    {
        return;
    }

    const int estimated_side = static_cast<int>(std::sqrt(static_cast<double>(area) / 64.0));
    preprocessed_map.region_side = std::clamp(estimated_side, 8, 64);
    preprocessed_map.region_rows = ceil_div(env->rows, preprocessed_map.region_side);
    preprocessed_map.region_cols = ceil_div(env->cols, preprocessed_map.region_side);
    const int region_count = preprocessed_map.region_rows * preprocessed_map.region_cols;

    preprocessed_map.cell_to_region.assign(area, -1);
    preprocessed_map.regions.assign(region_count, RegionStats());

    for (int region_row = 0; region_row < preprocessed_map.region_rows; region_row++)
    {
        for (int region_col = 0; region_col < preprocessed_map.region_cols; region_col++)
        {
            const int region_id = region_row * preprocessed_map.region_cols + region_col;
            const int first_row = region_row * preprocessed_map.region_side;
            const int first_col = region_col * preprocessed_map.region_side;
            const int last_row = std::min(env->rows - 1, first_row + preprocessed_map.region_side - 1);
            const int last_col = std::min(env->cols - 1, first_col + preprocessed_map.region_side - 1);
            preprocessed_map.regions[region_id].center_row = (first_row + last_row) / 2;
            preprocessed_map.regions[region_id].center_col = (first_col + last_col) / 2;
        }
    }

    for (int loc = 0; loc < area; loc++)
    {
        if (loc % 1024 == 0 && preprocessing_expired(deadline))
        {
            return;
        }

        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int region_id = region_for_cell(row, col);
        preprocessed_map.cell_to_region[loc] = region_id;

        if (is_traversable(env, loc))
        {
            preprocessed_map.traversable_count++;
            preprocessed_map.regions[region_id].traversable_count++;
        }
        else
        {
            preprocessed_map.obstacle_count++;
            preprocessed_map.regions[region_id].obstacle_count++;
        }
    }

    std::vector<std::unordered_set<int>> region_adjacency(region_count);
    for (int loc = 0; loc < area; loc++)
    {
        if (loc % 1024 == 0 && preprocessing_expired(deadline))
        {
            return;
        }
        if (!is_traversable(env, loc))
        {
            continue;
        }

        const int region_id = preprocessed_map.cell_to_region[loc];
        const int degree = free_neighbor_degree(env, loc);
        preprocessed_map.regions[region_id].free_neighbor_degree_sum += degree;
        if (degree <= 2)
        {
            preprocessed_map.regions[region_id].bottleneck_count++;
        }

        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int neighbors[2] = {
            col + 1 < env->cols ? loc + 1 : -1,
            row + 1 < env->rows ? loc + env->cols : -1
        };
        for (int neighbor : neighbors)
        {
            if (!is_traversable(env, neighbor))
            {
                continue;
            }
            const int neighbor_region = preprocessed_map.cell_to_region[neighbor];
            if (neighbor_region != region_id)
            {
                region_adjacency[region_id].insert(neighbor_region);
                region_adjacency[neighbor_region].insert(region_id);
            }
        }
    }

    for (int region_id = 0; region_id < region_count; region_id++)
    {
        RegionStats& region = preprocessed_map.regions[region_id];
        const int region_cells = region.traversable_count + region.obstacle_count;
        if (region_cells > 0)
        {
            region.obstacle_density =
                static_cast<double>(region.obstacle_count) / static_cast<double>(region_cells);
        }
        if (region.traversable_count > 0)
        {
            region.average_free_degree =
                static_cast<double>(region.free_neighbor_degree_sum) /
                static_cast<double>(region.traversable_count);
        }

        region.adjacent_regions.assign(region_adjacency[region_id].begin(), region_adjacency[region_id].end());
        std::sort(region.adjacent_regions.begin(), region.adjacent_regions.end());
    }

    preprocessed_map.traversable_ratio =
        static_cast<double>(preprocessed_map.traversable_count) / static_cast<double>(area);
    preprocessed_map.complete = true;
}

void sanitize_proposed_schedule(SharedEnvironment* env, std::vector<int>& proposed_schedule)
{
    std::unordered_set<int> kept_tasks;
    kept_tasks.reserve(proposed_schedule.size());

    for (int agent_id = 0; agent_id < env->num_of_agents; agent_id++)
    {
        const int current_task =
            agent_id < static_cast<int>(env->curr_task_schedule.size())
                ? env->curr_task_schedule[agent_id]
                : -1;

        if (current_task != -1)
        {
            const auto current_it = env->task_pool.find(current_task);
            if (current_it != env->task_pool.end() &&
                !task_finished(current_it->second) &&
                current_it->second.idx_next_loc > 0)
            {
                proposed_schedule[agent_id] = current_task;
            }
        }

        const int task_id = proposed_schedule[agent_id];
        if (task_id == -1)
        {
            continue;
        }

        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || task_finished(task_it->second))
        {
            proposed_schedule[agent_id] = -1;
            continue;
        }

        const Task& task = task_it->second;
        if ((task.idx_next_loc > 0 && task.agent_assigned != agent_id) ||
            (task.agent_assigned != -1 && task.agent_assigned != agent_id) ||
            kept_tasks.find(task_id) != kept_tasks.end())
        {
            proposed_schedule[agent_id] = -1;
            continue;
        }

        kept_tasks.insert(task_id);
    }
}

int estimate_task_distance(SharedEnvironment* env, int agent_id, int task_id)
{
    int dist = 0;
    int current = env->curr_states.at(agent_id).location;
    const Task& task = env->task_pool.at(task_id);

    for (int idx = task.idx_next_loc; idx < static_cast<int>(task.locations.size()); idx++)
    {
        const int next = task.locations[idx];
        dist += DefaultPlanner::get_h(env, current, next);
        current = next;
    }

    return dist;
}

int task_next_region(const Task& task)
{
    if (task.idx_next_loc < 0 || task_finished(task))
    {
        return -1;
    }
    return region_for_location(task.locations[task.idx_next_loc]);
}

int region_grid_distance(int from_region, int to_region)
{
    if (!valid_region(from_region) ||
        !valid_region(to_region) ||
        preprocessed_map.region_cols <= 0)
    {
        return 0;
    }

    const int from_row = from_region / preprocessed_map.region_cols;
    const int from_col = from_region % preprocessed_map.region_cols;
    const int to_row = to_region / preprocessed_map.region_cols;
    const int to_col = to_region % preprocessed_map.region_cols;
    return std::abs(from_row - to_row) + std::abs(from_col - to_col);
}

double region_bottleneck_ratio(int region_id)
{
    if (!valid_region(region_id))
    {
        return 0.0;
    }

    const RegionStats& region = preprocessed_map.regions[region_id];
    if (region.traversable_count <= 0)
    {
        return 0.0;
    }

    return static_cast<double>(region.bottleneck_count) /
        static_cast<double>(region.traversable_count);
}

void add_shadow_regions(int agent_region, int target_region, ShadowTrafficState& traffic)
{
    if (!traffic.enabled || !valid_region(target_region))
    {
        return;
    }

    traffic.target_load[target_region]++;
    if (valid_region(agent_region) && agent_region != target_region)
    {
        traffic.flow_count[agent_region][target_region]++;
    }
}

void add_shadow_assignment(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    ShadowTrafficState& traffic)
{
    if (!traffic.enabled ||
        agent_id < 0 ||
        agent_id >= env->num_of_agents)
    {
        return;
    }

    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_finished(task_it->second))
    {
        return;
    }

    const int agent_region = region_for_location(env->curr_states.at(agent_id).location);
    const int target_region = task_next_region(task_it->second);
    add_shadow_regions(agent_region, target_region, traffic);
}

void seed_shadow_assignment(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    std::unordered_set<int>& counted_tasks,
    ShadowTrafficState& traffic)
{
    if (task_id == -1 ||
        agent_id < 0 ||
        agent_id >= env->num_of_agents)
    {
        return;
    }

    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_finished(task_it->second))
    {
        return;
    }
    if (!counted_tasks.insert(task_id).second)
    {
        return;
    }

    const int agent_region = region_for_location(env->curr_states.at(agent_id).location);
    const int target_region = task_next_region(task_it->second);
    add_shadow_regions(agent_region, target_region, traffic);
}

ShadowTrafficState build_shadow_traffic_state(
    SharedEnvironment* env,
    const std::vector<int>& proposed_schedule)
{
    ShadowTrafficState traffic;
    traffic.enabled = true;
    const int region_count = static_cast<int>(preprocessed_map.regions.size());
    traffic.target_load.assign(region_count, 0);
    traffic.flow_count.assign(region_count, std::vector<int>(region_count, 0));

    std::unordered_set<int> counted_tasks;
    counted_tasks.reserve(proposed_schedule.size() + env->curr_task_schedule.size());

    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()); agent_id++)
    {
        seed_shadow_assignment(
            env,
            agent_id,
            proposed_schedule[agent_id],
            counted_tasks,
            traffic);
    }
    for (int agent_id = 0; agent_id < static_cast<int>(env->curr_task_schedule.size()); agent_id++)
    {
        seed_shadow_assignment(
            env,
            agent_id,
            env->curr_task_schedule[agent_id],
            counted_tasks,
            traffic);
    }

    return traffic;
}

double shadow_traffic_penalty(
    const ShadowTrafficState& traffic,
    int agent_region,
    int target_region,
    bool global_fallback)
{
    if (!traffic.enabled || !valid_region(target_region))
    {
        return 0.0;
    }

    const int target_load = traffic.target_load[target_region];
    double penalty = std::min(12.0, static_cast<double>(target_load) * 1.25);

    const double bottleneck_ratio = region_bottleneck_ratio(target_region);
    penalty += std::min(8.0, static_cast<double>(target_load) * bottleneck_ratio * 5.0);

    if (valid_region(agent_region) && agent_region != target_region)
    {
        const int reverse_flow = traffic.flow_count[target_region][agent_region];
        penalty += std::min(10.0, static_cast<double>(reverse_flow) * 1.5);

        if (global_fallback)
        {
            const int grid_distance = region_grid_distance(agent_region, target_region);
            if (grid_distance > 1)
            {
                penalty += std::min(6.0, static_cast<double>(grid_distance - 1) * 1.5);
            }
        }
    }

    return std::min(MAX_SHADOW_TRAFFIC_PENALTY, penalty);
}

void reset_region_heat_state(SharedEnvironment* env)
{
    const int region_count = static_cast<int>(preprocessed_map.regions.size());
    const int agent_count = env != nullptr ? env->num_of_agents : 0;
    region_heat.delay_heat.assign(region_count, 0.0);
    region_heat.wait_heat.assign(region_count, 0.0);
    region_heat.previous_location.assign(agent_count, -1);
    region_heat.previous_orientation.assign(agent_count, -1);
    region_heat.observed_delayed_agents = 0;
    region_heat.total_heat = 0.0;
}

bool region_heat_state_ready(SharedEnvironment* env)
{
    return env != nullptr &&
        region_heat.delay_heat.size() == preprocessed_map.regions.size() &&
        region_heat.wait_heat.size() == preprocessed_map.regions.size() &&
        region_heat.previous_location.size() == static_cast<size_t>(env->num_of_agents) &&
        region_heat.previous_orientation.size() == static_cast<size_t>(env->num_of_agents);
}

const State* actual_state_for_agent(SharedEnvironment* env, int agent_id)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return nullptr;
    }
    if (agent_id < static_cast<int>(env->system_states.size()))
    {
        return &env->system_states[agent_id];
    }
    if (agent_id < static_cast<int>(env->curr_states.size()))
    {
        return &env->curr_states[agent_id];
    }
    return nullptr;
}

bool agent_has_assignment(
    SharedEnvironment* env,
    const std::vector<int>& proposed_schedule,
    int agent_id)
{
    return (agent_id < static_cast<int>(env->curr_task_schedule.size()) &&
            env->curr_task_schedule[agent_id] != -1) ||
        (agent_id < static_cast<int>(proposed_schedule.size()) &&
         proposed_schedule[agent_id] != -1);
}

bool agent_has_staged_action(SharedEnvironment* env, int agent_id)
{
    return agent_id >= 0 &&
        agent_id < static_cast<int>(env->staged_actions.size()) &&
        !env->staged_actions[agent_id].empty();
}

void update_region_heat_state(
    SharedEnvironment* env,
    const std::vector<int>& proposed_schedule)
{
    if (!preprocessed_map.complete || preprocessed_map.regions.empty())
    {
        return;
    }
    if (!region_heat_state_ready(env))
    {
        reset_region_heat_state(env);
    }

    region_heat.observed_delayed_agents = 0;
    region_heat.total_heat = 0.0;

    for (double& heat : region_heat.delay_heat)
    {
        heat *= REGION_HEAT_DECAY;
        if (heat < 0.0001)
        {
            heat = 0.0;
        }
    }
    for (double& heat : region_heat.wait_heat)
    {
        heat *= REGION_HEAT_DECAY;
        if (heat < 0.0001)
        {
            heat = 0.0;
        }
    }

    for (int agent_id = 0; agent_id < env->num_of_agents; agent_id++)
    {
        const State* actual_state = actual_state_for_agent(env, agent_id);
        if (actual_state == nullptr)
        {
            continue;
        }

        const int region_id = region_for_location(actual_state->location);
        if (actual_state->delay.inDelay)
        {
            region_heat.observed_delayed_agents++;
            if (valid_region(region_id))
            {
                region_heat.delay_heat[region_id] =
                    std::min(MAX_REGION_HEAT, region_heat.delay_heat[region_id] + 1.0);
            }
        }
        else if (valid_region(region_id) &&
                 agent_has_assignment(env, proposed_schedule, agent_id) &&
                 agent_has_staged_action(env, agent_id) &&
                 region_heat.previous_location[agent_id] == actual_state->location &&
                 region_heat.previous_orientation[agent_id] == actual_state->orientation)
        {
            region_heat.wait_heat[region_id] =
                std::min(MAX_REGION_HEAT, region_heat.wait_heat[region_id] + 0.25);
        }

        region_heat.previous_location[agent_id] = actual_state->location;
        region_heat.previous_orientation[agent_id] = actual_state->orientation;
    }

    for (size_t region_id = 0; region_id < region_heat.delay_heat.size(); region_id++)
    {
        region_heat.total_heat += region_heat.delay_heat[region_id] + region_heat.wait_heat[region_id];
    }
}

double delay_wait_heat_penalty(
    const RegionHeatState& heat,
    int target_region,
    bool enabled)
{
    if (!enabled ||
        !valid_region(target_region) ||
        target_region >= static_cast<int>(heat.delay_heat.size()) ||
        target_region >= static_cast<int>(heat.wait_heat.size()))
    {
        return 0.0;
    }

    double penalty =
        heat.delay_heat[target_region] * 0.15 +
        heat.wait_heat[target_region] * 0.10;
    if (region_bottleneck_ratio(target_region) >= 0.20)
    {
        penalty *= 1.25;
    }

    return std::min(MAX_HEAT_PENALTY, penalty);
}

bool dense_start_dispatch_static_precheck(
    SharedEnvironment* env,
    bool use_region_buckets,
    int time_limit,
    int available_task_count,
    int free_agent_count)
{
    return use_region_buckets &&
        time_limit >= 500 &&
        env->num_of_agents >= 1000 &&
        env->num_of_agents < 5000 &&
        free_agent_count >= 1000 &&
        available_task_count >= free_agent_count;
}

DenseStartBucketSignal compute_dense_start_bucket_signal(
    SharedEnvironment* env,
    const std::vector<int>& free_agent_ids,
    const std::vector<std::vector<int>>& tasks_by_region,
    bool use_region_buckets)
{
    DenseStartBucketSignal signal;
    if (!use_region_buckets)
    {
        return signal;
    }

    constexpr int sample_limit = 256;
    long long local_bucket_sum = 0;
    long long adjacent_bucket_sum = 0;
    for (int agent_id : free_agent_ids)
    {
        if (signal.sampled_agents >= sample_limit)
        {
            break;
        }
        if (agent_id < 0 || agent_id >= env->num_of_agents)
        {
            continue;
        }

        const int agent_region = region_for_location(env->curr_states.at(agent_id).location);
        if (!valid_region(agent_region))
        {
            continue;
        }

        local_bucket_sum += static_cast<int>(tasks_by_region[agent_region].size());

        int adjacent_bucket_size = 0;
        for (int adjacent_region : preprocessed_map.regions[agent_region].adjacent_regions)
        {
            if (valid_region(adjacent_region))
            {
                adjacent_bucket_size += static_cast<int>(tasks_by_region[adjacent_region].size());
            }
        }
        adjacent_bucket_sum += adjacent_bucket_size;
        signal.sampled_agents++;
    }

    if (signal.sampled_agents > 0)
    {
        signal.avg_local_bucket_size =
            static_cast<double>(local_bucket_sum) /
            static_cast<double>(signal.sampled_agents);
        signal.avg_adjacent_bucket_size =
            static_cast<double>(adjacent_bucket_sum) /
            static_cast<double>(signal.sampled_agents);
    }
    return signal;
}

RuntimeScanProfile build_runtime_scan_profile(
    SharedEnvironment* env,
    bool use_region_buckets,
    int time_limit,
    int available_task_count,
    int free_agent_count,
    const DenseStartBucketSignal& dense_start_signal)
{
    RuntimeScanProfile profile;
    if (!use_region_buckets)
    {
        return profile;
    }

    const bool dense_start_dispatch =
        dense_start_dispatch_static_precheck(
            env,
            use_region_buckets,
            time_limit,
            available_task_count,
            free_agent_count) &&
        dense_start_signal.avg_local_bucket_size >= 6.0 &&
        dense_start_signal.avg_adjacent_bucket_size >= 24.0;
    if (dense_start_dispatch)
    {
        profile.enabled = true;
        profile.tight_budget = true;
        profile.dense_start_dispatch = true;
        profile.per_agent_check_limit = 24;
        profile.local_limit = 8;
        profile.adjacent_limit = 8;
        profile.global_limit = 8;
        profile.global_region_radius = 2;
        return profile;
    }

    profile.enabled =
        env->num_of_agents >= 1000 ||
        available_task_count >= 1000 ||
        preprocessed_map.traversable_count >= 100000;
    if (!profile.enabled)
    {
        return profile;
    }

    profile.tight_budget = time_limit <= 750;
    profile.per_agent_check_limit = profile.tight_budget ? 256 : 512;
    profile.local_limit = profile.tight_budget ? 96 : 192;
    profile.adjacent_limit = profile.tight_budget ? 128 : 256;
    profile.global_limit = profile.tight_budget ? 160 : 320;
    profile.global_region_radius = profile.tight_budget ? 2 : 3;
    return profile;
}

#ifdef FOURTH_STRATEGY_DIAGNOSTICS
bool fourth_strategy_diagnostics_enabled()
{
    const char* file_name = std::getenv("FOURTH_STRATEGY_DIAG_FILE");
    return file_name != nullptr && file_name[0] != '\0';
}

void write_fourth_strategy_diagnostics(const FourthStrategyDiagnostics& diagnostics)
{
    const char* file_name = std::getenv("FOURTH_STRATEGY_DIAG_FILE");
    if (file_name == nullptr || file_name[0] == '\0')
    {
        return;
    }

    std::ifstream existing(file_name);
    const bool write_header = !existing.good() || existing.peek() == std::ifstream::traits_type::eof();
    existing.close();

    std::ofstream out(file_name, std::ios::app);
    if (!out.is_open())
    {
        return;
    }

    if (write_header)
    {
        out << "timestep,elapsed_ms,time_limit,free_agents,available_tasks,assignments_made,"
            << "local_assignments,adjacent_assignments,global_radius_assignments,"
            << "global_relaxed_assignments,unassigned_free_agents,avg_assigned_distance,"
            << "max_assigned_distance,avg_local_bucket_size,max_local_bucket_size,"
            << "avg_adjacent_bucket_size,max_adjacent_bucket_size,scan_profile_enabled,"
            << "dense_start_dispatch,use_heat_penalty,shadow_traffic_enabled,shadow_sampled_agents,"
            << "shadow_same_as_greedy,shadow_avg_distance_delta,shadow_unique_tasks,"
            << "shadow_target_region_concentration,shadow_elapsed_ms\n";
    }

    const double avg_assigned_distance =
        diagnostics.assignments_made > 0
            ? static_cast<double>(diagnostics.assigned_distance_sum) /
                static_cast<double>(diagnostics.assignments_made)
            : 0.0;
    const double avg_local_bucket_size =
        diagnostics.free_agents > 0
            ? static_cast<double>(diagnostics.local_bucket_size_sum) /
                static_cast<double>(diagnostics.free_agents)
            : 0.0;
    const double avg_adjacent_bucket_size =
        diagnostics.free_agents > 0
            ? static_cast<double>(diagnostics.adjacent_bucket_size_sum) /
                static_cast<double>(diagnostics.free_agents)
            : 0.0;
    const double shadow_avg_distance_delta =
        diagnostics.shadow_sampled_agents > 0
            ? static_cast<double>(diagnostics.shadow_distance_delta_sum) /
                static_cast<double>(diagnostics.shadow_sampled_agents)
            : 0.0;
    const double shadow_target_region_concentration =
        diagnostics.shadow_sampled_agents > 0
            ? static_cast<double>(diagnostics.shadow_max_target_region_load) /
                static_cast<double>(diagnostics.shadow_sampled_agents)
            : 0.0;

    out << diagnostics.timestep << ","
        << diagnostics.elapsed_ms << ","
        << diagnostics.time_limit << ","
        << diagnostics.free_agents << ","
        << diagnostics.available_tasks << ","
        << diagnostics.assignments_made << ","
        << diagnostics.local_assignments << ","
        << diagnostics.adjacent_assignments << ","
        << diagnostics.global_radius_assignments << ","
        << diagnostics.global_relaxed_assignments << ","
        << diagnostics.unassigned_free_agents << ","
        << avg_assigned_distance << ","
        << diagnostics.max_assigned_distance << ","
        << avg_local_bucket_size << ","
        << diagnostics.max_local_bucket_size << ","
        << avg_adjacent_bucket_size << ","
        << diagnostics.max_adjacent_bucket_size << ","
        << (diagnostics.scan_profile_enabled ? 1 : 0) << ","
        << (diagnostics.dense_start_dispatch ? 1 : 0) << ","
        << (diagnostics.use_heat_penalty ? 1 : 0) << ","
        << (diagnostics.shadow_traffic_enabled ? 1 : 0) << ","
        << diagnostics.shadow_sampled_agents << ","
        << diagnostics.shadow_same_as_greedy << ","
        << shadow_avg_distance_delta << ","
        << diagnostics.shadow_unique_tasks << ","
        << shadow_target_region_concentration << ","
        << diagnostics.shadow_elapsed_ms << "\n";
}

void update_bucket_size_diagnostics(
    SharedEnvironment* env,
    const std::vector<int>& free_agent_ids,
    const std::vector<std::vector<int>>& tasks_by_region,
    bool use_region_buckets,
    FourthStrategyDiagnostics& diagnostics)
{
    if (!use_region_buckets)
    {
        return;
    }

    for (int agent_id : free_agent_ids)
    {
        const int agent_region = region_for_location(env->curr_states.at(agent_id).location);
        if (!valid_region(agent_region))
        {
            continue;
        }

        const int local_bucket_size = static_cast<int>(tasks_by_region[agent_region].size());
        diagnostics.local_bucket_size_sum += local_bucket_size;
        diagnostics.max_local_bucket_size =
            std::max(diagnostics.max_local_bucket_size, local_bucket_size);

        int adjacent_bucket_size = 0;
        for (int adjacent_region : preprocessed_map.regions[agent_region].adjacent_regions)
        {
            if (valid_region(adjacent_region))
            {
                adjacent_bucket_size += static_cast<int>(tasks_by_region[adjacent_region].size());
            }
        }
        diagnostics.adjacent_bucket_size_sum += adjacent_bucket_size;
        diagnostics.max_adjacent_bucket_size =
            std::max(diagnostics.max_adjacent_bucket_size, adjacent_bucket_size);
    }
}

int diagnostic_route_distance(SharedEnvironment* env, int agent_id, int task_id)
{
    const auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env->curr_states.size()) ||
        env->cols <= 0)
    {
        return std::numeric_limits<int>::max();
    }

    int distance = 0;
    int current = env->curr_states.at(agent_id).location;
    const Task& task = task_it->second;
    for (int idx = task.idx_next_loc; idx < static_cast<int>(task.locations.size()); idx++)
    {
        const int next = task.locations[idx];
        distance +=
            std::abs(current / env->cols - next / env->cols) +
            std::abs(current % env->cols - next % env->cols);
        current = next;
    }
    return distance;
}

void update_shadow_auction_diagnostics(
    SharedEnvironment* env,
    const std::vector<int>& free_agent_ids,
    const std::vector<std::vector<int>>& tasks_by_region,
    const std::unordered_set<int>& reserved_tasks,
    bool use_region_buckets,
    FourthStrategyDiagnostics& diagnostics)
{
    if (!use_region_buckets)
    {
        return;
    }

    const TimePoint start = std::chrono::steady_clock::now();
    std::unordered_set<int> shadow_tasks;
    shadow_tasks.reserve(64);
    std::vector<int> target_region_load(preprocessed_map.regions.size(), 0);

    for (int agent_id : free_agent_ids)
    {
        if (diagnostics.shadow_sampled_agents >= 64)
        {
            break;
        }

        const int agent_region = region_for_location(env->curr_states.at(agent_id).location);
        if (!valid_region(agent_region))
        {
            continue;
        }

        int greedy_task = -1;
        int greedy_dist = std::numeric_limits<int>::max();
        auto consider_task = [&](int task_id)
        {
            if (reserved_tasks.find(task_id) != reserved_tasks.end())
            {
                return;
            }
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end())
            {
                return;
            }
            const Task& task = task_it->second;
            if (task_finished(task) || task.idx_next_loc > 0 || task.agent_assigned != -1)
            {
                return;
            }
            const int dist = diagnostic_route_distance(env, agent_id, task_id);
            if (dist < greedy_dist ||
                (dist == greedy_dist && (greedy_task == -1 || task_id < greedy_task)))
            {
                greedy_task = task_id;
                greedy_dist = dist;
            }
        };

        for (int task_id : tasks_by_region[agent_region])
        {
            consider_task(task_id);
        }
        if (greedy_task == -1)
        {
            for (int adjacent_region : preprocessed_map.regions[agent_region].adjacent_regions)
            {
                if (!valid_region(adjacent_region))
                {
                    continue;
                }
                for (int task_id : tasks_by_region[adjacent_region])
                {
                    consider_task(task_id);
                }
            }
        }

        int shadow_task = -1;
        int shadow_dist = std::numeric_limits<int>::max();
        auto consider_shadow_task = [&](int task_id)
        {
            if (reserved_tasks.find(task_id) != reserved_tasks.end() ||
                shadow_tasks.find(task_id) != shadow_tasks.end())
            {
                return;
            }
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end())
            {
                return;
            }
            const Task& task = task_it->second;
            if (task_finished(task) || task.idx_next_loc > 0 || task.agent_assigned != -1)
            {
                return;
            }
            const int dist = diagnostic_route_distance(env, agent_id, task_id);
            if (dist < shadow_dist ||
                (dist == shadow_dist && (shadow_task == -1 || task_id < shadow_task)))
            {
                shadow_task = task_id;
                shadow_dist = dist;
            }
        };

        int current_checked = 0;
        for (int task_id : tasks_by_region[agent_region])
        {
            if (current_checked >= 8)
            {
                break;
            }
            consider_shadow_task(task_id);
            current_checked++;
        }

        int adjacent_checked = 0;
        for (int adjacent_region : preprocessed_map.regions[agent_region].adjacent_regions)
        {
            if (adjacent_checked >= 4)
            {
                break;
            }
            if (!valid_region(adjacent_region))
            {
                continue;
            }
            for (int task_id : tasks_by_region[adjacent_region])
            {
                if (adjacent_checked >= 4)
                {
                    break;
                }
                consider_shadow_task(task_id);
                adjacent_checked++;
            }
        }

        if (shadow_task == -1)
        {
            continue;
        }

        diagnostics.shadow_sampled_agents++;
        if (shadow_task == greedy_task)
        {
            diagnostics.shadow_same_as_greedy++;
        }
        if (greedy_task != -1 && greedy_dist != std::numeric_limits<int>::max())
        {
            diagnostics.shadow_distance_delta_sum += shadow_dist - greedy_dist;
        }
        shadow_tasks.insert(shadow_task);

        const auto task_it = env->task_pool.find(shadow_task);
        if (task_it != env->task_pool.end())
        {
            const int target_region = task_next_region(task_it->second);
            if (valid_region(target_region))
            {
                target_region_load[target_region]++;
            }
        }
    }

    diagnostics.shadow_unique_tasks = static_cast<int>(shadow_tasks.size());
    for (int load : target_region_load)
    {
        diagnostics.shadow_max_target_region_load =
            std::max(diagnostics.shadow_max_target_region_load, load);
    }
    diagnostics.shadow_elapsed_ms = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count());
}
#endif

void update_best_task_from_candidates(
    SharedEnvironment* env,
    int agent_id,
    const std::vector<int>& candidate_tasks,
    const std::unordered_set<int>& reserved_tasks,
    std::unordered_set<int>& seen_tasks,
    const ShadowTrafficState& traffic,
    const RegionHeatState& heat,
    int agent_region,
    const TimePoint& endtime,
    bool mark_seen,
    bool global_fallback,
    bool use_heat_penalty,
    int max_candidates,
    int max_total_checked,
    int start_offset,
    int max_region_distance,
    int& best_task,
    double& best_score,
    int& best_dist,
    int& checked)
{
    if (candidate_tasks.empty() ||
        max_candidates <= 0 ||
        checked >= max_total_checked)
    {
        return;
    }

    const int candidate_count = static_cast<int>(candidate_tasks.size());
    int checked_in_call = 0;
    int normalized_offset = 0;
    if (candidate_count > 0)
    {
        normalized_offset = start_offset % candidate_count;
        if (normalized_offset < 0)
        {
            normalized_offset += candidate_count;
        }
    }

    for (int step = 0; step < candidate_count; step++)
    {
        if (checked_in_call >= max_candidates ||
            checked >= max_total_checked)
        {
            break;
        }

        const int task_id = candidate_tasks[(normalized_offset + step) % candidate_count];
        if (mark_seen)
        {
            if (!seen_tasks.insert(task_id).second)
            {
                continue;
            }
        }
        else if (seen_tasks.find(task_id) != seen_tasks.end())
        {
            continue;
        }
        if (reserved_tasks.find(task_id) != reserved_tasks.end())
        {
            continue;
        }

        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
        {
            continue;
        }
        const Task& task = task_it->second;
        if (task_finished(task) || task.idx_next_loc > 0 || task.agent_assigned != -1)
        {
            continue;
        }

        const int target_region =
            (traffic.enabled || use_heat_penalty || max_region_distance >= 0) ? task_next_region(task) : -1;
        if (max_region_distance >= 0 &&
            (!valid_region(agent_region) ||
             !valid_region(target_region) ||
             region_grid_distance(agent_region, target_region) > max_region_distance))
        {
            continue;
        }

        if (checked % 10 == 0 && std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        const int dist = estimate_task_distance(env, agent_id, task_id);
        const double score = static_cast<double>(dist) +
            shadow_traffic_penalty(traffic, agent_region, target_region, global_fallback) +
            delay_wait_heat_penalty(heat, target_region, use_heat_penalty);
        if (score < best_score ||
            (score == best_score && dist < best_dist))
        {
            best_score = score;
            best_dist = dist;
            best_task = task_id;
        }
        checked++;
        checked_in_call++;
    }
}

} // namespace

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
    int limit = std::max(0, preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    const TimePoint start = std::chrono::steady_clock::now();
    const TimePoint endtime = start + std::chrono::milliseconds(limit);

    free_agents.clear();
    free_tasks.clear();

    build_region_preprocessing(env, endtime);
    reset_region_heat_state(env);

    const int elapsed = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start).count());
    DefaultPlanner::schedule_initialize(std::max(0, limit - elapsed), env);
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
    // Give at most half of the entry budget to scheduling and leave the rest
    // for the default planner. This mirrors the start-kit wrapper policy.
    const int limit = std::max(0, time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
    const TimePoint start_time = std::chrono::steady_clock::now();
    const TimePoint endtime = start_time + std::chrono::milliseconds(limit);
    const bool diagnostics_enabled = fourth_strategy_diagnostics_enabled();
    FourthStrategyDiagnostics diagnostics;
    diagnostics.timestep = std::max(env->system_timestep, env->curr_timestep);
    diagnostics.time_limit = time_limit;
#else
    const TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);
#endif

    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }
    sanitize_proposed_schedule(env, proposed_schedule);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    std::unordered_set<int> reserved_tasks;
    reserved_tasks.reserve(proposed_schedule.size() + env->curr_task_schedule.size());
    for (int task_id : proposed_schedule)
    {
        if (task_id != -1)
        {
            reserved_tasks.insert(task_id);
        }
    }
    for (int task_id : env->curr_task_schedule)
    {
        if (task_id != -1)
        {
            reserved_tasks.insert(task_id);
        }
    }

    std::vector<int> free_agents;
    free_agents.reserve(::free_agents.size());
    for (auto it = ::free_agents.begin(); it != ::free_agents.end();)
    {
        const int agent_id = *it;
        if (agent_id < 0 || agent_id >= env->num_of_agents ||
            env->curr_task_schedule[agent_id] != -1 || proposed_schedule[agent_id] != -1)
        {
            it = ::free_agents.erase(it);
            continue;
        }
        free_agents.push_back(agent_id);
        ++it;
    }

    std::vector<int> available_tasks;
    available_tasks.reserve(::free_tasks.size());
    for (auto it = ::free_tasks.begin(); it != ::free_tasks.end();)
    {
        const int task_id = *it;
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
        {
            it = ::free_tasks.erase(it);
            continue;
        }
        const Task& task = task_it->second;
        if (task_finished(task) || task.idx_next_loc > 0 ||
            task.agent_assigned != -1 || reserved_tasks.find(task_id) != reserved_tasks.end())
        {
            it = ::free_tasks.erase(it);
            continue;
        }
        available_tasks.push_back(task_id);
        ++it;
    }
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
    if (diagnostics_enabled)
    {
        diagnostics.free_agents = static_cast<int>(free_agents.size());
        diagnostics.available_tasks = static_cast<int>(available_tasks.size());
    }
#endif

    const bool use_region_buckets =
        time_limit >= 500 &&
        preprocessed_map.complete &&
        !preprocessed_map.regions.empty();
    std::vector<std::vector<int>> tasks_by_region;
    if (use_region_buckets)
    {
        tasks_by_region.resize(preprocessed_map.regions.size());
        for (int task_id : available_tasks)
        {
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end())
            {
                continue;
            }

            const int region_id = task_next_region(task_it->second);
            if (valid_region(region_id))
            {
                tasks_by_region[region_id].push_back(task_id);
            }
        }
    }

    const bool track_region_heat =
        use_region_buckets &&
        env->num_of_agents >= 100 &&
        preprocessed_map.regions.size() >= 4;
    if (track_region_heat)
    {
        update_region_heat_state(env, proposed_schedule);
    }

    const bool use_shadow_traffic =
        use_region_buckets &&
        env->num_of_agents >= 100 &&
        available_tasks.size() >= 100 &&
        preprocessed_map.regions.size() >= 4;
    ShadowTrafficState shadow_traffic;
    if (use_shadow_traffic)
    {
        shadow_traffic = build_shadow_traffic_state(env, proposed_schedule);
    }
    const bool use_heat_penalty =
        track_region_heat &&
        (region_heat.observed_delayed_agents > 0 || region_heat.total_heat > 0.5);
    DenseStartBucketSignal dense_start_signal;
    if (dense_start_dispatch_static_precheck(
            env,
            use_region_buckets,
            time_limit,
            static_cast<int>(available_tasks.size()),
            static_cast<int>(free_agents.size())))
    {
        dense_start_signal =
            compute_dense_start_bucket_signal(env, free_agents, tasks_by_region, use_region_buckets);
    }
    const RuntimeScanProfile scan_profile =
        build_runtime_scan_profile(
            env,
            use_region_buckets,
            time_limit,
            static_cast<int>(available_tasks.size()),
            static_cast<int>(free_agents.size()),
            dense_start_signal);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
    if (diagnostics_enabled)
    {
        diagnostics.scan_profile_enabled = scan_profile.enabled;
        diagnostics.dense_start_dispatch = scan_profile.dense_start_dispatch;
        diagnostics.use_heat_penalty = use_heat_penalty;
        diagnostics.shadow_traffic_enabled = shadow_traffic.enabled;
        update_bucket_size_diagnostics(
            env,
            free_agents,
            tasks_by_region,
            use_region_buckets,
            diagnostics);
    }
    const std::unordered_set<int> diagnostics_initial_reserved_tasks = reserved_tasks;
#endif

    for (int agent_id : free_agents)
    {
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        int best_task = -1;
        double best_score = std::numeric_limits<double>::infinity();
        int best_dist = std::numeric_limits<int>::max();
        int checked = 0;
        std::unordered_set<int> seen_tasks;
        seen_tasks.reserve(128);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
        int assignment_source = 0;
#endif

        const int agent_region =
            use_region_buckets ? region_for_location(env->curr_states.at(agent_id).location) : -1;
        const int start_offset = scan_profile.enabled ? agent_id : 0;
        const int max_total_checked = scan_profile.enabled
            ? scan_profile.per_agent_check_limit
            : std::numeric_limits<int>::max();
        if (valid_region(agent_region))
        {
            update_best_task_from_candidates(
                env,
                agent_id,
                tasks_by_region[agent_region],
                reserved_tasks,
                seen_tasks,
                shadow_traffic,
                region_heat,
                agent_region,
                endtime,
                true,
                false,
                use_heat_penalty,
                scan_profile.enabled ? scan_profile.local_limit : std::numeric_limits<int>::max(),
                max_total_checked,
                start_offset,
                -1,
                best_task,
                best_score,
                best_dist,
                checked);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
            if (best_task != -1)
            {
                assignment_source = 1;
            }
#endif

            if (best_task == -1 && std::chrono::steady_clock::now() <= endtime)
            {
                const int adjacent_start_checked = checked;
                for (int adjacent_region : preprocessed_map.regions[agent_region].adjacent_regions)
                {
                    if (!valid_region(adjacent_region))
                    {
                        continue;
                    }
                    const int adjacent_remaining = scan_profile.enabled
                        ? scan_profile.adjacent_limit - (checked - adjacent_start_checked)
                        : std::numeric_limits<int>::max();
                    if (adjacent_remaining <= 0)
                    {
                        break;
                    }
                    update_best_task_from_candidates(
                        env,
                        agent_id,
                        tasks_by_region[adjacent_region],
                        reserved_tasks,
                        seen_tasks,
                        shadow_traffic,
                        region_heat,
                        agent_region,
                        endtime,
                        true,
                        false,
                        use_heat_penalty,
                        adjacent_remaining,
                        max_total_checked,
                        start_offset,
                        -1,
                        best_task,
                        best_score,
                        best_dist,
                        checked);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
                    if (best_task != -1)
                    {
                        assignment_source = 2;
                    }
#endif
                    if (std::chrono::steady_clock::now() > endtime)
                    {
                        break;
                    }
                }
            }
        }

        if (best_task == -1 && std::chrono::steady_clock::now() <= endtime)
        {
            const int global_limit = scan_profile.enabled
                ? scan_profile.global_limit
                : std::numeric_limits<int>::max();
            update_best_task_from_candidates(
                env,
                agent_id,
                available_tasks,
                reserved_tasks,
                seen_tasks,
                shadow_traffic,
                region_heat,
                agent_region,
                endtime,
                false,
                true,
                use_heat_penalty,
                global_limit,
                max_total_checked,
                start_offset,
                scan_profile.enabled ? scan_profile.global_region_radius : -1,
                best_task,
                best_score,
                best_dist,
                checked);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
            if (best_task != -1)
            {
                assignment_source = 3;
            }
#endif
            if (scan_profile.enabled &&
                best_task == -1 &&
                checked < max_total_checked &&
                std::chrono::steady_clock::now() <= endtime)
            {
                update_best_task_from_candidates(
                    env,
                    agent_id,
                    available_tasks,
                    reserved_tasks,
                    seen_tasks,
                    shadow_traffic,
                    region_heat,
                    agent_region,
                    endtime,
                    false,
                    true,
                    use_heat_penalty,
                    global_limit,
                    max_total_checked,
                    start_offset,
                    -1,
                    best_task,
                    best_score,
                    best_dist,
                    checked);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
                if (best_task != -1)
                {
                    assignment_source = 4;
                }
#endif
            }
        }

        if (best_task == -1)
        {
            continue;
        }

        proposed_schedule[agent_id] = best_task;
        reserved_tasks.insert(best_task);
        add_shadow_assignment(env, agent_id, best_task, shadow_traffic);
        ::free_tasks.erase(best_task);
        ::free_agents.erase(agent_id);
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
        if (diagnostics_enabled)
        {
            diagnostics.assignments_made++;
            diagnostics.assigned_distance_sum += best_dist;
            diagnostics.max_assigned_distance =
                std::max(diagnostics.max_assigned_distance, best_dist);
            if (assignment_source == 1)
            {
                diagnostics.local_assignments++;
            }
            else if (assignment_source == 2)
            {
                diagnostics.adjacent_assignments++;
            }
            else if (assignment_source == 3)
            {
                diagnostics.global_radius_assignments++;
            }
            else if (assignment_source == 4)
            {
                diagnostics.global_relaxed_assignments++;
            }
        }
#endif
    }
#ifdef FOURTH_STRATEGY_DIAGNOSTICS
    if (diagnostics_enabled)
    {
        update_shadow_auction_diagnostics(
            env,
            free_agents,
            tasks_by_region,
            diagnostics_initial_reserved_tasks,
            use_region_buckets,
            diagnostics);
        diagnostics.unassigned_free_agents =
            std::max(0, diagnostics.free_agents - diagnostics.assignments_made);
        diagnostics.elapsed_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start_time).count());
        write_fourth_strategy_diagnostics(diagnostics);
    }
#endif
}
