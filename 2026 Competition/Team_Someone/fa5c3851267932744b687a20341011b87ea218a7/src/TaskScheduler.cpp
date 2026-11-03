#include "TaskScheduler.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_set>

namespace DefaultPlanner {
int get_h(SharedEnvironment* env, int source, int target);
}

namespace {

struct HeapEntry
{
    double cost = std::numeric_limits<double>::infinity();
    int agent_index = -1;
    int task_id = -1;
    int version = 0;

    bool operator<(const HeapEntry& other) const
    {
        if (cost != other.cost)
        {
            return cost > other.cost;
        }
        if (agent_index != other.agent_index)
        {
            return agent_index > other.agent_index;
        }
        return task_id > other.task_id;
    }
};

inline double clamp_double(double x, double lo, double hi)
{
    return std::max(lo, std::min(x, hi));
}

} // namespace


bool TaskScheduler::use_static_mode() const
{
    switch (analysis.map_kind)
    {
    case SchedulerUtils::MapKind::Warehouse:
    case SchedulerUtils::MapKind::Room:
    /* City/Boston uses conservative dynamic retargeting; other static maps stay v2-like. */
    case SchedulerUtils::MapKind::Generic:
        return true;
    default:
        return false;
    }
}


void TaskScheduler::configure_runtime()
{
    config = SchedulerUtils::SchedulerRuntimeConfig();

    if (use_static_mode())
    {
        const double free_cells = std::max(1, analysis.free_cells);
        const double density = static_cast<double>(env->num_of_agents) / free_cells;
        const double density_signal = clamp_double(density / 0.08, 0.0, 1.5);
        const double corridor_signal = clamp_double(analysis.corridor_ratio, 0.0, 1.0);

        config.candidate_location_limit = analysis.is_large_map ? 9 : 12;
        config.candidate_task_limit = analysis.is_large_map ? 12 : 16;
        if (env->num_of_agents >= 3000)
        {
            config.candidate_location_limit = std::max(7, config.candidate_location_limit - 1);
            config.candidate_task_limit = std::max(10, config.candidate_task_limit - 1);
        }
        if (analysis.has_exact_distances)
        {
            config.candidate_location_limit += 2;
            config.candidate_task_limit += 2;
            config.exact_refine_top_k = 0;
            config.exact_refine_agent_cap = 0;
        }
        else if (!analysis.is_large_map)
        {
            config.exact_refine_top_k = 2;
            config.exact_refine_agent_cap = 600;
        }
        else
        {
            config.exact_refine_top_k = 0;
            config.exact_refine_agent_cap = 0;
        }

        config.representative_tasks_per_location = 3;
        config.task_length_weight = 0.45 + 0.12 * (1.0 - std::min(1.0, density_signal));
        config.next_leg_weight = 0.0;
        config.turn_weight = 0.55 + 0.45 * corridor_signal;
        config.pressure_weight = 0.70 + 0.95 * std::sqrt(std::max(0.0, density_signal)) + 1.65 * corridor_signal;
        config.same_location_weight = 0.30 + 0.40 * density_signal + 1.00 * corridor_signal;
        config.corridor_goal_weight = 0.08 + 0.40 * corridor_signal;
        config.corridor_delay_weight = 0.06 + 0.35 * density_signal + 0.55 * corridor_signal;
        config.task_supply_relief = 0.22 + 0.28 * (1.0 - corridor_signal);
        config.goal_load_scale = 0.55 + 0.30 * std::min(1.0, density_signal);
        config.age_bonus_weight = 0.10 + 0.04 * std::min(1.0, density_signal);
        return;
    }

    const double free_cells = std::max(1, analysis.free_cells);
    const double density = static_cast<double>(env->num_of_agents) / free_cells;
    const double density_signal = clamp_double(density / 0.08, 0.0, 1.6);
    const double corridor_signal = clamp_double(analysis.corridor_ratio, 0.0, 1.0);

    config.candidate_location_limit = analysis.is_large_map ? 9 : 12;
    config.candidate_task_limit = 4;
    if (env->num_of_agents >= 3000)
    {
        config.candidate_location_limit = std::max(7, config.candidate_location_limit - 1);
        config.candidate_task_limit = 3;
    }
    if (analysis.has_exact_distances)
    {
        config.candidate_location_limit += 2;
        config.exact_refine_top_k = 0;
        config.exact_refine_agent_cap = 0;
    }
    else if (!analysis.is_large_map)
    {
        config.exact_refine_top_k = 2;
        config.exact_refine_agent_cap = 800;
    }
    else
    {
        config.exact_refine_top_k = 0;
        config.exact_refine_agent_cap = 0;
    }

    config.representative_tasks_per_location = 3;
    config.task_length_weight = 0.42 + 0.14 * (1.0 - std::min(1.0, density_signal));
    config.next_leg_weight = 0.24 + 0.08 * (1.0 - 0.5 * corridor_signal);
    config.turn_weight = 0.52 + 0.42 * corridor_signal;
    config.pressure_weight = 0.68 + 0.92 * std::sqrt(std::max(0.0, density_signal)) + 1.55 * corridor_signal;
    config.same_location_weight = 0.28 + 0.36 * density_signal + 0.92 * corridor_signal;
    config.corridor_goal_weight = 0.08 + 0.34 * corridor_signal;
    config.corridor_delay_weight = 0.06 + 0.30 * density_signal + 0.55 * corridor_signal;
    config.task_supply_relief = 0.22 + 0.26 * (1.0 - corridor_signal);
    config.goal_load_scale = 0.55 + 0.30 * std::min(1.0, density_signal);
    config.age_bonus_weight = 0.11 + 0.05 * std::min(1.0, density_signal);

    config.switch_penalty_base = 0.55 + 0.25 * density_signal + 0.25 * corridor_signal;
    config.switch_penalty_commitment_weight = 0.36 + 0.12 * corridor_signal;
    config.switch_penalty_gap_weight = 0.14 + 0.10 * corridor_signal;
    config.switch_penalty_delay = 0.55 + 0.30 * density_signal;
    config.keep_task_bonus = 0.85 + 0.18 * corridor_signal;
    config.same_first_switch_scale = 0.22;
    config.same_tile_switch_scale = 0.58;

    switch (analysis.map_kind)
    {
    case SchedulerUtils::MapKind::Warehouse:
        break;
    case SchedulerUtils::MapKind::Maze:
        config.candidate_location_limit = std::max(7, config.candidate_location_limit - 2);
        config.candidate_task_limit = 3;
        config.representative_tasks_per_location = 2;
        config.pressure_weight += 0.95;
        config.same_location_weight += 0.95;
        config.corridor_goal_weight += 0.25;
        config.corridor_delay_weight += 0.75;
        config.switch_penalty_base += 0.20;
        config.switch_penalty_commitment_weight += 0.10;
        config.keep_task_bonus += 0.10;
        break;
    case SchedulerUtils::MapKind::Room:
        break;
    case SchedulerUtils::MapKind::City:
        config.candidate_location_limit = analysis.is_large_map ? 9 : 11;
        config.candidate_task_limit = 4;
        config.exact_refine_top_k = 0;
        config.exact_refine_agent_cap = 0;
        config.pressure_weight *= 0.88;
        config.same_location_weight *= 0.82;
        config.corridor_delay_weight *= 0.75;
        config.switch_penalty_base += 0.26;
        config.switch_penalty_commitment_weight += 0.18;
        config.switch_penalty_gap_weight += 0.12;
        config.switch_penalty_delay += 0.30;
        config.keep_task_bonus += 0.18;
        break;
    case SchedulerUtils::MapKind::Random:
        config.candidate_location_limit += 1;
        config.candidate_task_limit = 4;
        break;
    case SchedulerUtils::MapKind::Game:
    case SchedulerUtils::MapKind::Iron:
        config.candidate_location_limit = analysis.is_large_map ? 8 : config.candidate_location_limit;
        config.candidate_task_limit = 3;
        config.switch_penalty_base += 0.18;
        config.switch_penalty_commitment_weight += 0.08;
        config.keep_task_bonus += 0.06;
        break;
    case SchedulerUtils::MapKind::Generic:
    default:
        break;
    }
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    (void)preprocess_time_limit;
    analysis.initialize(env);
    configure_runtime();
    task_info_cache.reserve(std::max(1024, env->num_of_agents * 2));
    initialized = true;
}

const SchedulerUtils::TaskPatternInfo& TaskScheduler::get_task_info(const Task& task)
{
    const uint64_t pattern_key = SchedulerUtils::hash_task_locations(task.locations);
    auto it = task_info_cache.find(pattern_key);
    if (it != task_info_cache.end())
    {
        return it->second;
    }

    SchedulerUtils::TaskPatternInfo info;
    if (!task.locations.empty())
    {
        info.first_loc = task.locations.front();
        info.first_tile = analysis.tile_id_from_loc(info.first_loc);
        if (info.first_loc >= 0 && info.first_loc < static_cast<int>(analysis.component_id.size()))
        {
            info.first_component = analysis.component_id[info.first_loc];
            info.first_corridor_depth = analysis.corridor_depth[info.first_loc];
        }
        info.end_tile = analysis.tile_id_from_loc(task.locations.back());

        if (task.locations.size() >= 2)
        {
            info.second_loc = task.locations[1];
            info.second_tile = analysis.tile_id_from_loc(info.second_loc);
            int next_leg = analysis.approx_distance(info.first_loc, info.second_loc);
            if (next_leg >= SchedulerUtils::INF_COST)
            {
                next_leg = analysis.manhattan(info.first_loc, info.second_loc);
            }
            info.next_leg_cost = next_leg;
        }

        int prev = task.locations.front();
        for (size_t idx = 1; idx < task.locations.size(); ++idx)
        {
            const int loc = task.locations[idx];
            int step = analysis.approx_distance(prev, loc);
            if (step >= SchedulerUtils::INF_COST)
            {
                step = analysis.manhattan(prev, loc);
            }
            info.intrinsic_cost += step;
            prev = loc;
        }
    }

    auto inserted = task_info_cache.emplace(pattern_key, info);
    return inserted.first->second;
}

void TaskScheduler::build_online_context(
    SchedulerUtils::OnlineTaskContext& context,
    std::vector<SchedulerUtils::AgentAssignmentState>& flexible_agents)
{
    const int num_tiles = static_cast<int>(analysis.tiles.size());
    context.location_buckets.clear();
    context.active_goal_by_location.clear();
    context.tile_locations.assign(num_tiles, {});
    context.tile_agent_count.assign(num_tiles, 0);
    context.tile_goal_count.assign(num_tiles, 0);
    context.tile_free_task_count.assign(num_tiles, 0);
    context.tile_agent_smoothed.clear();
    context.tile_goal_smoothed.clear();
    context.tile_task_smoothed.clear();
    context.num_free_tasks = 0;
    context.num_free_agents = 0;
    context.unique_first_locations = 0;
    context.repeat_ratio = 1.0;
    flexible_agents.clear();
    flexible_agents.reserve(env->num_of_agents);

    std::vector<char> agent_reassignable(env->num_of_agents, 1);

    for (int aid = 0; aid < env->num_of_agents; ++aid)
    {
        const int loc = env->curr_states[aid].location;
        const int tile = analysis.tile_id_from_loc(loc);
        if (tile >= 0)
        {
            ++context.tile_agent_count[tile];
        }
    }


    for (int aid = 0; aid < env->num_of_agents; ++aid)
    {
        SchedulerUtils::AgentAssignmentState agent_ctx;
        agent_ctx.agent_id = aid;
        agent_ctx.predicted_loc = env->curr_states[aid].location;
        agent_ctx.predicted_orientation = env->curr_states[aid].orientation;
        agent_ctx.predicted_tile = analysis.tile_id_from_loc(agent_ctx.predicted_loc);
        agent_ctx.actual_loc = (aid < static_cast<int>(env->system_states.size()))
                                   ? env->system_states[aid].location
                                   : agent_ctx.predicted_loc;
        agent_ctx.actual_orientation = (aid < static_cast<int>(env->system_states.size()))
                                           ? env->system_states[aid].orientation
                                           : agent_ctx.predicted_orientation;
        agent_ctx.actual_tile = analysis.tile_id_from_loc(agent_ctx.actual_loc);
        agent_ctx.current_component =
            (agent_ctx.predicted_loc >= 0 &&
             agent_ctx.predicted_loc < static_cast<int>(analysis.component_id.size()))
                ? analysis.component_id[agent_ctx.predicted_loc]
                : -1;
        agent_ctx.actual_corridor_depth =
            (agent_ctx.actual_loc >= 0 &&
             agent_ctx.actual_loc < static_cast<int>(analysis.corridor_depth.size()))
                ? analysis.corridor_depth[agent_ctx.actual_loc]
                : 0;
        if (aid < static_cast<int>(env->staged_actions.size()))
        {
            agent_ctx.committed_actions = static_cast<int>(env->staged_actions[aid].size());
        }
        if (aid < static_cast<int>(env->system_states.size()))
        {
            if (env->system_states[aid].counter.count > 0)
            {
                ++agent_ctx.committed_actions;
            }
            agent_ctx.in_delay = env->system_states[aid].delay.inDelay;
        }
        if (agent_ctx.actual_loc >= 0 &&
            agent_ctx.predicted_loc >= 0 &&
            agent_ctx.actual_loc < static_cast<int>(analysis.component_id.size()) &&
            agent_ctx.current_component >= 0 &&
            analysis.component_id[agent_ctx.actual_loc] == agent_ctx.current_component)
        {
            const int gap = analysis.approx_distance(agent_ctx.actual_loc, agent_ctx.predicted_loc);
            if (gap < SchedulerUtils::INF_COST)
            {
                agent_ctx.predicted_gap = std::min(gap, 64);
            }
        }

        const int curr_task = (aid < static_cast<int>(env->curr_task_schedule.size()))
                                  ? env->curr_task_schedule[aid]
                                  : -1;
        const auto task_it = env->task_pool.find(curr_task);
        if (curr_task == -1 || task_it == env->task_pool.end())
        {
            flexible_agents.push_back(agent_ctx);
            continue;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            flexible_agents.push_back(agent_ctx);
            continue;
        }

        if (task.idx_next_loc > 0)
        {
            agent_reassignable[aid] = 0;
            const int next_loc = task.locations[task.idx_next_loc];
            ++context.active_goal_by_location[next_loc];
            const int tile = analysis.tile_id_from_loc(next_loc);
            if (tile >= 0)
            {
                ++context.tile_goal_count[tile];
            }
            continue;
        }

        if (task.locations.empty())
        {
            flexible_agents.push_back(agent_ctx);
            continue;
        }

        agent_ctx.current_task_id = task.task_id;
        agent_ctx.current_first_loc = task.locations.front();
        agent_ctx.current_first_tile = analysis.tile_id_from_loc(agent_ctx.current_first_loc);
        agent_ctx.has_unopened_task = true;
        agent_ctx.is_unassigned = false;

        int dist_to_first = SchedulerUtils::INF_COST;
        if (agent_ctx.predicted_loc >= 0 && agent_ctx.current_first_loc >= 0 &&
            agent_ctx.predicted_loc < static_cast<int>(analysis.component_id.size()) &&
            analysis.component_id[agent_ctx.predicted_loc] == analysis.component_id[agent_ctx.current_first_loc])
        {
            dist_to_first = std::min(dist_to_first, analysis.approx_distance(agent_ctx.predicted_loc, agent_ctx.current_first_loc));
        }
        if (agent_ctx.actual_loc >= 0 && agent_ctx.current_first_loc >= 0 &&
            agent_ctx.actual_loc < static_cast<int>(analysis.component_id.size()) &&
            analysis.component_id[agent_ctx.actual_loc] == analysis.component_id[agent_ctx.current_first_loc])
        {
            dist_to_first = std::min(dist_to_first, analysis.approx_distance(agent_ctx.actual_loc, agent_ctx.current_first_loc));
        }
        int stable_threshold = 4;
        switch (analysis.map_kind)
        {
        case SchedulerUtils::MapKind::Maze:
        case SchedulerUtils::MapKind::Room:
            stable_threshold = 3;
            break;
        case SchedulerUtils::MapKind::City:
        case SchedulerUtils::MapKind::Random:
            stable_threshold = 5;
            break;
        case SchedulerUtils::MapKind::Game:
        case SchedulerUtils::MapKind::Iron:
            stable_threshold = 5;
            break;
        default:
            stable_threshold = 4;
            break;
        }

        bool preserve_unopened = false;
        if (dist_to_first <= stable_threshold)
        {
            preserve_unopened = true;
        }
        if (agent_ctx.committed_actions > 0 && dist_to_first <= stable_threshold + 2)
        {
            preserve_unopened = true;
        }
        if (agent_ctx.current_first_loc == agent_ctx.actual_loc || agent_ctx.current_first_loc == agent_ctx.predicted_loc)
        {
            preserve_unopened = true;
        }

        if (analysis.map_kind == SchedulerUtils::MapKind::City)
        {
            const bool first_same_actual_tile =
                agent_ctx.current_first_tile >= 0 && agent_ctx.current_first_tile == agent_ctx.actual_tile;
            const bool executor_has_commitment =
                agent_ctx.committed_actions > 0 || agent_ctx.predicted_gap > 0 || agent_ctx.in_delay;
            if (agent_ctx.in_delay && agent_ctx.committed_actions > 0 &&
                dist_to_first <= stable_threshold + 8)
            {
                preserve_unopened = true;
            }
            if (agent_ctx.predicted_gap >= 3 && agent_ctx.committed_actions > 0 &&
                dist_to_first <= stable_threshold + 10)
            {
                preserve_unopened = true;
            }
            if (agent_ctx.committed_actions >= 3 && dist_to_first <= stable_threshold + 9)
            {
                preserve_unopened = true;
            }
            if (first_same_actual_tile && executor_has_commitment &&
                dist_to_first <= stable_threshold + 7)
            {
                preserve_unopened = true;
            }
        }

        if (preserve_unopened)
        {
            agent_reassignable[aid] = 0;
            ++context.active_goal_by_location[agent_ctx.current_first_loc];
            if (agent_ctx.current_first_tile >= 0)
            {
                ++context.tile_goal_count[agent_ctx.current_first_tile];
            }
            continue;
        }

        flexible_agents.push_back(agent_ctx);
    }
    context.num_free_agents = static_cast<int>(flexible_agents.size());

    for (auto& [task_id, task] : env->task_pool)
    {
        (void)task_id;
        if (task.idx_next_loc != 0 || task.locations.empty())
        {
            continue;
        }
        if (task.agent_assigned >= 0)
        {
            if (task.agent_assigned >= env->num_of_agents || !agent_reassignable[task.agent_assigned])
            {
                continue;
            }
        }

        const auto& info = get_task_info(task);
        if (info.first_loc < 0 || info.first_component < 0)
        {
            continue;
        }
        auto [bucket_it, inserted] =
            context.location_buckets.emplace(info.first_loc, SchedulerUtils::LocationBucket());
        SchedulerUtils::LocationBucket& bucket = bucket_it->second;
        if (inserted)
        {
            bucket.first_loc = info.first_loc;
            bucket.goal_tile = info.first_tile;
        }
        const int ordering_cost =
            info.intrinsic_cost + static_cast<int>(std::round(0.75 * info.next_leg_cost));
        bucket.add_task(task.task_id, ordering_cost);
        if (info.first_tile >= 0)
        {
            ++context.tile_free_task_count[info.first_tile];
        }
        ++context.num_free_tasks;
    }

    context.unique_first_locations = static_cast<int>(context.location_buckets.size());
    context.repeat_ratio = context.unique_first_locations > 0
                               ? static_cast<double>(context.num_free_tasks) /
                                     context.unique_first_locations
                               : 1.0;

    for (auto& [first_loc, bucket] : context.location_buckets)
    {
        bucket.finalize();
        if (bucket.goal_tile >= 0)
        {
            context.tile_locations[bucket.goal_tile].push_back(first_loc);
        }
    }

    for (auto& locations : context.tile_locations)
    {
        std::sort(locations.begin(), locations.end(), [&](int lhs, int rhs) {
            const auto& lb = context.location_buckets.at(lhs);
            const auto& rb = context.location_buckets.at(rhs);
            const int lcost =
                !lb.task_costs.empty() ? lb.task_costs.front() : SchedulerUtils::INF_COST;
            const int rcost =
                !rb.task_costs.empty() ? rb.task_costs.front() : SchedulerUtils::INF_COST;
            if (lcost != rcost)
            {
                return lcost < rcost;
            }
            if (lb.free_task_count != rb.free_task_count)
            {
                return lb.free_task_count > rb.free_task_count;
            }
            return lhs < rhs;
        });
    }

    SchedulerUtils::smooth_counts(analysis, context.tile_agent_count, context.tile_agent_smoothed);
    SchedulerUtils::smooth_counts(analysis, context.tile_goal_count, context.tile_goal_smoothed);
    SchedulerUtils::smooth_counts(analysis, context.tile_free_task_count, context.tile_task_smoothed);
}


void TaskScheduler::build_online_context_static(SchedulerUtils::OnlineTaskContext& context,
                                                std::vector<int>& free_agents)
{
    const int num_tiles = static_cast<int>(analysis.tiles.size());
    context.location_buckets.clear();
    context.active_goal_by_location.clear();
    context.tile_locations.assign(num_tiles, {});
    context.tile_agent_count.assign(num_tiles, 0);
    context.tile_goal_count.assign(num_tiles, 0);
    context.tile_free_task_count.assign(num_tiles, 0);
    context.tile_agent_smoothed.clear();
    context.tile_goal_smoothed.clear();
    context.tile_task_smoothed.clear();
    context.num_free_tasks = 0;
    context.num_free_agents = 0;
    context.unique_first_locations = 0;
    context.repeat_ratio = 1.0;
    free_agents.clear();
    free_agents.reserve(env->num_of_agents);

    for (int aid = 0; aid < env->num_of_agents; ++aid)
    {
        const int loc = env->curr_states[aid].location;
        const int tile = analysis.tile_id_from_loc(loc);
        if (tile >= 0)
        {
            ++context.tile_agent_count[tile];
        }
    }

    for (int aid = 0; aid < env->num_of_agents; ++aid)
    {
        const int curr_task =
            (aid < static_cast<int>(env->curr_task_schedule.size())) ? env->curr_task_schedule[aid] : -1;
        if (curr_task == -1)
        {
            free_agents.push_back(aid);
            continue;
        }

        const auto task_it = env->task_pool.find(curr_task);
        if (task_it == env->task_pool.end())
        {
            free_agents.push_back(aid);
            continue;
        }
        const Task& task = task_it->second;
        if (task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            free_agents.push_back(aid);
            continue;
        }
        const int next_loc = task.locations[task.idx_next_loc];
        ++context.active_goal_by_location[next_loc];
        const int tile = analysis.tile_id_from_loc(next_loc);
        if (tile >= 0)
        {
            ++context.tile_goal_count[tile];
        }
    }
    context.num_free_agents = static_cast<int>(free_agents.size());

    for (auto& [task_id, task] : env->task_pool)
    {
        (void)task_id;
        if (task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
            task.idx_next_loc != 0 ||
            task.agent_assigned != -1 ||
            task.locations.empty())
        {
            continue;
        }

        const auto& info = get_task_info(task);
        if (info.first_loc < 0 || info.first_component < 0)
        {
            continue;
        }
        auto [bucket_it, inserted] =
            context.location_buckets.emplace(info.first_loc, SchedulerUtils::LocationBucket());
        SchedulerUtils::LocationBucket& bucket = bucket_it->second;
        if (inserted)
        {
            bucket.first_loc = info.first_loc;
            bucket.goal_tile = info.first_tile;
        }
        bucket.add_task(task.task_id, info.intrinsic_cost);
        if (info.first_tile >= 0)
        {
            ++context.tile_free_task_count[info.first_tile];
        }
        ++context.num_free_tasks;
    }

    context.unique_first_locations = static_cast<int>(context.location_buckets.size());
    context.repeat_ratio = context.unique_first_locations > 0
                               ? static_cast<double>(context.num_free_tasks) /
                                     context.unique_first_locations
                               : 1.0;

    for (auto& [first_loc, bucket] : context.location_buckets)
    {
        bucket.finalize();
        if (bucket.goal_tile >= 0)
        {
            context.tile_locations[bucket.goal_tile].push_back(first_loc);
        }
    }

    for (auto& locations : context.tile_locations)
    {
        std::sort(locations.begin(), locations.end(), [&](int lhs, int rhs) {
            const auto& lb = context.location_buckets.at(lhs);
            const auto& rb = context.location_buckets.at(rhs);
            const int lcost =
                !lb.task_costs.empty() ? lb.task_costs.front() : SchedulerUtils::INF_COST;
            const int rcost =
                !rb.task_costs.empty() ? rb.task_costs.front() : SchedulerUtils::INF_COST;
            if (lcost != rcost)
            {
                return lcost < rcost;
            }
            if (lb.free_task_count != rb.free_task_count)
            {
                return lb.free_task_count > rb.free_task_count;
            }
            return lhs < rhs;
        });
    }

    SchedulerUtils::smooth_counts(analysis, context.tile_agent_count, context.tile_agent_smoothed);
    SchedulerUtils::smooth_counts(analysis, context.tile_goal_count, context.tile_goal_smoothed);
    SchedulerUtils::smooth_counts(analysis, context.tile_free_task_count, context.tile_task_smoothed);
}

double TaskScheduler::estimate_task_age_bonus(const Task& task) const
{
    const int age_ticks = std::max(0, env->system_timestep - task.t_revealed);
    const double age_actions = static_cast<double>(age_ticks) / std::max(1, env->max_counter);
    return config.age_bonus_weight * std::min(8.0, std::sqrt(1.0 + age_actions));
}

void TaskScheduler::build_candidates_for_agent(
    const SchedulerUtils::AgentAssignmentState& agent_ctx,
    const SchedulerUtils::OnlineTaskContext& context,
    std::vector<SchedulerUtils::CandidateTask>& candidates,
    const TimePoint& deadline,
    bool allow_exact_refine) const
{
    candidates.clear();
    if (agent_ctx.agent_id < 0 || agent_ctx.predicted_loc < 0)
    {
        return;
    }
    if (context.location_buckets.empty())
    {
        return;
    }

    const int source = agent_ctx.predicted_loc;
    const int source_tile = agent_ctx.predicted_tile;
    if (source_tile < 0)
    {
        return;
    }
    const int source_component = agent_ctx.current_component;

    int location_limit = config.candidate_location_limit;
    if (context.repeat_ratio > 8.0)
    {
        location_limit = std::max(6, location_limit - 1);
    }
    if (agent_ctx.has_unopened_task)
    {
        ++location_limit;
    }

    std::unordered_set<int> visited_locations;
    visited_locations.reserve(std::min<int>(context.unique_first_locations * 2, 1024));

    int examined_locations = 0;
    const std::vector<int>* tile_order = nullptr;
    static const std::vector<int> empty_tiles;
    if (source_tile >= 0 && source_tile < static_cast<int>(analysis.nearby_tiles.size()))
    {
        tile_order = &analysis.nearby_tiles[source_tile];
    }
    if (tile_order == nullptr || tile_order->empty())
    {
        tile_order = &empty_tiles;
    }

    const double max_age_bonus = config.age_bonus_weight * 8.0;

    for (int tid : *tile_order)
    {
        if (examined_locations >= location_limit || std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        if (tid < 0 || tid >= static_cast<int>(context.tile_locations.size()))
        {
            continue;
        }
        const auto& first_locations = context.tile_locations[tid];
        if (first_locations.empty())
        {
            continue;
        }

        for (int first_loc : first_locations)
        {
            if (examined_locations >= location_limit)
            {
                break;
            }
            if (!visited_locations.insert(first_loc).second)
            {
                continue;
            }
            if (first_loc < 0 || first_loc >= static_cast<int>(analysis.component_id.size()) ||
                analysis.component_id[first_loc] != source_component)
            {
                continue;
            }
            const int approx = analysis.approx_distance(source, first_loc);
            if (approx >= SchedulerUtils::INF_COST)
            {
                continue;
            }
            const auto bucket_it = context.location_buckets.find(first_loc);
            if (bucket_it == context.location_buckets.end() || bucket_it->second.task_costs.empty())
            {
                continue;
            }
            const SchedulerUtils::LocationBucket& bucket = bucket_it->second;

            SchedulerUtils::CandidateTask candidate;
            candidate.first_loc = first_loc;
            candidate.goal_tile = bucket.goal_tile;
            candidate.approx_to_first = approx;
            candidate.turn_cost = SchedulerUtils::orientation_turns_heuristic(
                env, source, agent_ctx.predicted_orientation, first_loc);
            candidate.min_intrinsic_cost = bucket.task_costs.front();
            candidate.lower_bound_cost = static_cast<double>(candidate.approx_to_first) +
                                         config.turn_weight * candidate.turn_cost +
                                         0.70 * config.task_length_weight * candidate.min_intrinsic_cost +
                                         config.corridor_goal_weight * analysis.corridor_depth[first_loc] -
                                         max_age_bonus;
            candidates.push_back(candidate);
            ++examined_locations;
        }
    }

    if (agent_ctx.has_unopened_task && agent_ctx.current_first_loc >= 0 &&
        visited_locations.find(agent_ctx.current_first_loc) == visited_locations.end())
    {
        const int first_loc = agent_ctx.current_first_loc;
        if (first_loc < static_cast<int>(analysis.component_id.size()) &&
            analysis.component_id[first_loc] == source_component)
        {
            const auto bucket_it = context.location_buckets.find(first_loc);
            if (bucket_it != context.location_buckets.end() && !bucket_it->second.task_costs.empty())
            {
                const int approx = analysis.approx_distance(source, first_loc);
                if (approx < SchedulerUtils::INF_COST)
                {
                    const auto& bucket = bucket_it->second;
                    SchedulerUtils::CandidateTask candidate;
                    candidate.first_loc = first_loc;
                    candidate.goal_tile = bucket.goal_tile;
                    candidate.approx_to_first = approx;
                    candidate.turn_cost = SchedulerUtils::orientation_turns_heuristic(
                        env, source, agent_ctx.predicted_orientation, first_loc);
                    candidate.min_intrinsic_cost = bucket.task_costs.front();
                    candidate.lower_bound_cost = static_cast<double>(candidate.approx_to_first) +
                                                 config.turn_weight * candidate.turn_cost +
                                                 0.70 * config.task_length_weight *
                                                     candidate.min_intrinsic_cost +
                                                 config.corridor_goal_weight *
                                                     analysis.corridor_depth[first_loc] -
                                                 max_age_bonus;
                    candidates.push_back(candidate);
                }
            }
        }
    }

    if (candidates.empty())
    {
        return;
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
        if (lhs.lower_bound_cost != rhs.lower_bound_cost)
        {
            return lhs.lower_bound_cost < rhs.lower_bound_cost;
        }
        if (lhs.approx_to_first != rhs.approx_to_first)
        {
            return lhs.approx_to_first < rhs.approx_to_first;
        }
        return lhs.first_loc < rhs.first_loc;
    });

    if (allow_exact_refine && config.exact_refine_top_k > 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        const int refine = std::min<int>(config.exact_refine_top_k, candidates.size());
        for (int idx = 0; idx < refine; ++idx)
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                break;
            }
            const int exact = DefaultPlanner::get_h(env, source, candidates[idx].first_loc);
            if (exact < SchedulerUtils::INF_COST)
            {
                candidates[idx].lower_bound_cost +=
                    static_cast<double>(exact - candidates[idx].approx_to_first);
                candidates[idx].approx_to_first = exact;
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
            if (lhs.lower_bound_cost != rhs.lower_bound_cost)
            {
                return lhs.lower_bound_cost < rhs.lower_bound_cost;
            }
            if (lhs.approx_to_first != rhs.approx_to_first)
            {
                return lhs.approx_to_first < rhs.approx_to_first;
            }
            return lhs.first_loc < rhs.first_loc;
        });
    }
}


void TaskScheduler::build_candidates_for_agent_static(
    int agent_id,
    const SchedulerUtils::OnlineTaskContext& context,
    std::vector<SchedulerUtils::CandidateTask>& candidates,
    const TimePoint& deadline,
    bool allow_exact_refine) const
{
    candidates.clear();
    if (agent_id < 0 || agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return;
    }
    if (context.location_buckets.empty())
    {
        return;
    }

    const State& state = env->curr_states[agent_id];
    const int source = state.location;
    const int source_tile = analysis.tile_id_from_loc(source);
    if (source_tile < 0)
    {
        return;
    }
    const int source_component = analysis.component_id[source];

    int location_limit = config.candidate_location_limit;
    if (context.repeat_ratio > 8.0)
    {
        location_limit = std::max(6, location_limit - 1);
    }

    std::unordered_set<int> visited_locations;
    visited_locations.reserve(std::min<int>(context.unique_first_locations * 2, 1024));

    int examined_locations = 0;

    const std::vector<int>* tile_order = nullptr;
    static const std::vector<int> empty_tiles;
    if (source_tile >= 0 && source_tile < static_cast<int>(analysis.nearby_tiles.size()))
    {
        tile_order = &analysis.nearby_tiles[source_tile];
    }
    if (tile_order == nullptr || tile_order->empty())
    {
        tile_order = &empty_tiles;
    }

    const double max_age_bonus = config.age_bonus_weight * 8.0;

    for (int tid : *tile_order)
    {
        if (examined_locations >= location_limit)
        {
            break;
        }
        if (std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        if (tid < 0 || tid >= static_cast<int>(context.tile_locations.size()))
        {
            continue;
        }
        const auto& first_locations = context.tile_locations[tid];
        if (first_locations.empty())
        {
            continue;
        }

        for (int first_loc : first_locations)
        {
            if (examined_locations >= location_limit)
            {
                break;
            }
            if (!visited_locations.insert(first_loc).second)
            {
                continue;
            }
            if (analysis.component_id[first_loc] != source_component)
            {
                continue;
            }
            const int approx = analysis.approx_distance(source, first_loc);
            if (approx >= SchedulerUtils::INF_COST)
            {
                continue;
            }
            const auto bucket_it = context.location_buckets.find(first_loc);
            if (bucket_it == context.location_buckets.end() || bucket_it->second.task_costs.empty())
            {
                continue;
            }
            const SchedulerUtils::LocationBucket& bucket = bucket_it->second;

            SchedulerUtils::CandidateTask candidate;
            candidate.first_loc = first_loc;
            candidate.goal_tile = bucket.goal_tile;
            candidate.approx_to_first = approx;
            candidate.turn_cost = SchedulerUtils::orientation_turns_heuristic(
                env, source, state.orientation, first_loc);
            candidate.min_intrinsic_cost = bucket.task_costs.front();
            candidate.lower_bound_cost = static_cast<double>(candidate.approx_to_first) +
                                         config.turn_weight * candidate.turn_cost +
                                         config.task_length_weight * candidate.min_intrinsic_cost +
                                         config.corridor_goal_weight * analysis.corridor_depth[first_loc] -
                                         max_age_bonus;
            candidates.push_back(candidate);
            ++examined_locations;
        }
    }

    if (candidates.empty())
    {
        return;
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
        if (lhs.lower_bound_cost != rhs.lower_bound_cost)
            return lhs.lower_bound_cost < rhs.lower_bound_cost;
        if (lhs.approx_to_first != rhs.approx_to_first)
            return lhs.approx_to_first < rhs.approx_to_first;
        return lhs.first_loc < rhs.first_loc;
    });

    if (allow_exact_refine && config.exact_refine_top_k > 0 &&
        std::chrono::steady_clock::now() < deadline)
    {
        const int refine = std::min<int>(config.exact_refine_top_k, candidates.size());
        for (int idx = 0; idx < refine; ++idx)
        {
            if (std::chrono::steady_clock::now() >= deadline)
            {
                break;
            }
            const int exact = DefaultPlanner::get_h(env, source, candidates[idx].first_loc);
            if (exact < SchedulerUtils::INF_COST)
            {
                candidates[idx].lower_bound_cost +=
                    static_cast<double>(exact - candidates[idx].approx_to_first);
                candidates[idx].approx_to_first = exact;
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
            if (lhs.lower_bound_cost != rhs.lower_bound_cost)
                return lhs.lower_bound_cost < rhs.lower_bound_cost;
            if (lhs.approx_to_first != rhs.approx_to_first)
                return lhs.approx_to_first < rhs.approx_to_first;
            return lhs.first_loc < rhs.first_loc;
        });
    }
}

double TaskScheduler::dynamic_penalty(
    const SchedulerUtils::CandidateTask& candidate,
    const SchedulerUtils::OnlineTaskContext& context,
    const std::vector<int>& projected_tile_assignments,
    const std::unordered_map<int, int>& projected_location_assignments) const
{
    if (candidate.goal_tile < 0 || candidate.goal_tile >= static_cast<int>(analysis.tiles.size()))
    {
        return 0.0;
    }

    const auto bucket_it = context.location_buckets.find(candidate.first_loc);
    if (bucket_it == context.location_buckets.end())
    {
        return 0.0;
    }
    const auto& bucket = bucket_it->second;
    const auto& tile = analysis.tiles[candidate.goal_tile];
    const double capacity = std::max(1.0, tile.effective_capacity);

    const double agent_load = context.tile_agent_smoothed[candidate.goal_tile];
    const double goal_load = context.tile_goal_smoothed[candidate.goal_tile] +
                             config.goal_load_scale * (1.0 + projected_tile_assignments[candidate.goal_tile]);
    const double supply = context.tile_task_smoothed[candidate.goal_tile];

    int active_same_loc = 0;
    const auto active_it = context.active_goal_by_location.find(candidate.first_loc);
    if (active_it != context.active_goal_by_location.end())
    {
        active_same_loc = active_it->second;
    }
    int projected_same_loc = 0;
    const auto proj_it = projected_location_assignments.find(candidate.first_loc);
    if (proj_it != projected_location_assignments.end())
    {
        projected_same_loc = proj_it->second;
    }

    const double pressure = (agent_load + goal_load) / capacity;
    const double relief = config.task_supply_relief * std::sqrt(std::max(0.0, supply)) /
                          std::max(1.0, std::sqrt(capacity));
    double imbalance = pressure - relief;
    if (imbalance < 0.0)
    {
        imbalance = 0.0;
    }

    const double soft_same_cap = 1.0 + 0.45 * std::log1p(static_cast<double>(bucket.free_task_count)) +
                                 0.12 * std::sqrt(capacity);
    const double demand_after = static_cast<double>(active_same_loc + projected_same_loc) + 1.0;
    const double queue_excess = std::max(0.0, demand_after - soft_same_cap);
    const double same_loc_penalty =
        config.same_location_weight * queue_excess *
        (1.0 + 0.08 * analysis.corridor_depth[candidate.first_loc]);

    const double corridor_penalty =
        config.corridor_delay_weight * analysis.corridor_depth[candidate.first_loc] *
        (1.0 + 0.35 * queue_excess + 0.15 * pressure) /
        std::max(1.0, std::sqrt(capacity));

    return config.pressure_weight * imbalance + same_loc_penalty + corridor_penalty;
}

int TaskScheduler::bucket_assignment_cap(
    const SchedulerUtils::LocationBucket& bucket,
    const SchedulerUtils::OnlineTaskContext& context) const
{
    if (bucket.free_task_count <= 0)
    {
        return 0;
    }

    int cap = std::max(1, config.representative_tasks_per_location);
    if (context.repeat_ratio <= 2.5)
    {
        return std::min(cap, bucket.free_task_count);
    }

    const double capacity = (bucket.goal_tile >= 0 &&
                             bucket.goal_tile < static_cast<int>(analysis.tiles.size()))
                                ? std::max(1.0, analysis.tiles[bucket.goal_tile].effective_capacity)
                                : 1.0;
    if (bucket.free_task_count >= 6)
    {
        ++cap;
    }
    if (bucket.free_task_count >= 14 && context.repeat_ratio >= 4.5)
    {
        ++cap;
    }
    if (bucket.free_task_count >= 28 && context.repeat_ratio >= 7.0 &&
        analysis.corridor_depth[bucket.first_loc] <= 2)
    {
        ++cap;
    }
    if (capacity >= 4.0 && bucket.free_task_count >= 10)
    {
        ++cap;
    }

    const int soft_cap = static_cast<int>(std::ceil(
        1.0 + 0.45 * std::log1p(static_cast<double>(bucket.free_task_count)) +
        0.12 * std::sqrt(capacity)));
    cap = std::max(cap, soft_cap);
    int hard_max = 6;
    if (analysis.map_kind == SchedulerUtils::MapKind::City)
    {
        hard_max = 5;
    }
    cap = std::min(cap, hard_max);
    return std::min(cap, bucket.free_task_count);
}

int TaskScheduler::compute_scheduler_budget_ms(
    int total_time_limit,
    int num_free_agents,
    int num_free_tasks) const
{
    if (total_time_limit <= 20)
    {
        return std::max(1, total_time_limit - 2);
    }

    if (use_static_mode())
    {
        const double agent_term = 4.0 + 0.70 * std::sqrt(static_cast<double>(std::max(0, num_free_agents)));
        const double task_term = 1.4 * std::log1p(static_cast<double>(std::max(0, num_free_tasks)));
        int target = static_cast<int>(std::round(agent_term + task_term));
        if (analysis.has_exact_distances)
        {
            target += 3;
        }

        int cap = std::max(4, total_time_limit / 10);
        cap = std::min(cap, analysis.is_large_map ? 70 : 90);
        if (num_free_agents <= 200)
        {
            cap = std::min(std::max(cap, 20), 120);
        }
        if (num_free_agents >= 4000)
        {
            cap = std::min(cap, 55);
        }
        else if (num_free_agents >= 1000)
        {
            cap = std::min(cap, 70);
        }
        cap = std::min(cap, std::max(4, total_time_limit - 15));
        return std::max(4, std::min(target, cap));
    }

    const double agent_term = 3.5 + 0.60 * std::sqrt(static_cast<double>(std::max(0, num_free_agents)));
    const double task_term = 1.2 * std::log1p(static_cast<double>(std::max(0, num_free_tasks)));
    int target = static_cast<int>(std::round(agent_term + task_term));
    if (analysis.has_exact_distances)
    {
        target += 3;
    }

    int cap = std::max(4, total_time_limit / 10);
    cap = std::min(cap, analysis.is_large_map ? 45 : 60);
    if (analysis.map_kind == SchedulerUtils::MapKind::Warehouse && num_free_agents <= 1500)
    {
        cap = std::min(std::max(cap, 22), 70);
    }
    if (num_free_agents <= 200)
    {
        cap = std::min(std::max(cap, 20), 90);
    }
    if (num_free_agents >= 4000)
    {
        cap = std::min(cap, 35);
    }
    else if (num_free_agents >= 1000)
    {
        cap = std::min(cap, 45);
    }
    cap = std::min(cap, std::max(4, total_time_limit - 15));
    return std::max(4, std::min(target, cap));
}

double TaskScheduler::switching_penalty(
    const SchedulerUtils::AgentAssignmentState& agent_ctx,
    int task_id,
    const SchedulerUtils::TaskPatternInfo& info) const
{
    if (!agent_ctx.has_unopened_task || agent_ctx.current_task_id < 0)
    {
        return 0.0;
    }
    if (agent_ctx.current_task_id == task_id)
    {
        return -config.keep_task_bonus;
    }

    double penalty = config.switch_penalty_base +
                     config.switch_penalty_commitment_weight * agent_ctx.committed_actions +
                     config.switch_penalty_gap_weight * agent_ctx.predicted_gap +
                     config.switch_penalty_delay * (agent_ctx.in_delay ? 1.0 : 0.0);

    if (analysis.map_kind == SchedulerUtils::MapKind::City)
    {
        if (agent_ctx.committed_actions >= 2)
        {
            penalty += 0.35 * std::min(8, agent_ctx.committed_actions);
        }
        if (agent_ctx.predicted_gap >= 4)
        {
            penalty += 0.22 * std::min(12, agent_ctx.predicted_gap);
        }
        if (agent_ctx.in_delay)
        {
            penalty += 0.80;
        }
    }

    if (agent_ctx.current_first_loc >= 0 && agent_ctx.current_first_loc == info.first_loc)
    {
        penalty *= config.same_first_switch_scale;
    }
    else if (agent_ctx.current_first_tile >= 0 && agent_ctx.current_first_tile == info.first_tile)
    {
        penalty *= config.same_tile_switch_scale;
    }
    return penalty;
}

double TaskScheduler::static_cost_for_task(
    const SchedulerUtils::AgentAssignmentState& agent_ctx,
    const SchedulerUtils::CandidateTask& candidate,
    const Task& task,
    const SchedulerUtils::TaskPatternInfo& info) const
{
    return static_cast<double>(candidate.approx_to_first) +
           config.turn_weight * candidate.turn_cost +
           config.task_length_weight * info.intrinsic_cost +
           config.next_leg_weight * info.next_leg_cost +
           config.corridor_goal_weight * info.first_corridor_depth -
           estimate_task_age_bonus(task) +
           switching_penalty(agent_ctx, task.task_id, info);
}


void TaskScheduler::plan_static(int time_limit, std::vector<int>& proposed_schedule)
{
    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }
    if (env->curr_task_schedule.size() == static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule = env->curr_task_schedule;
    }
    else
    {
        std::fill(proposed_schedule.begin(), proposed_schedule.end(), -1);
    }

    SchedulerUtils::OnlineTaskContext context;
    std::vector<int> free_agents;
    build_online_context_static(context, free_agents);
    if (free_agents.empty() || context.location_buckets.empty())
    {
        return;
    }

    const int budget_ms =
        compute_scheduler_budget_ms(time_limit, context.num_free_agents, context.num_free_tasks);
    const TimePoint deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms);

    std::sort(free_agents.begin(), free_agents.end(), [&](int lhs, int rhs) {
        const int lloc = env->curr_states[lhs].location;
        const int rloc = env->curr_states[rhs].location;
        const int ltile = analysis.tile_id_from_loc(lloc);
        const int rtile = analysis.tile_id_from_loc(rloc);
        const double lsupply = ltile >= 0 ? context.tile_task_smoothed[ltile] : 0.0;
        const double rsupply = rtile >= 0 ? context.tile_task_smoothed[rtile] : 0.0;
        const double lload = ltile >= 0
                                 ? (1.0 + context.tile_agent_smoothed[ltile] +
                                    context.tile_goal_smoothed[ltile])
                                 : 1.0;
        const double rload = rtile >= 0
                                 ? (1.0 + context.tile_agent_smoothed[rtile] +
                                    context.tile_goal_smoothed[rtile])
                                 : 1.0;
        const double lscarcity = lsupply / lload;
        const double rscarcity = rsupply / rload;
        if (lscarcity != rscarcity)
        {
            return lscarcity < rscarcity;
        }
        const int lcorr = lloc >= 0 ? analysis.corridor_depth[lloc] : 0;
        const int rcorr = rloc >= 0 ? analysis.corridor_depth[rloc] : 0;
        if (lcorr != rcorr)
        {
            return lcorr > rcorr;
        }
        return lhs < rhs;
    });

    const bool allow_exact_refine = !analysis.has_exact_distances && !analysis.is_large_map &&
                                    config.exact_refine_top_k > 0 &&
                                    context.num_free_agents <= config.exact_refine_agent_cap;

    std::vector<std::vector<SchedulerUtils::CandidateTask>> candidate_lists(free_agents.size());
    std::vector<int> agent_versions(free_agents.size(), 0);
    std::vector<char> agent_assigned(free_agents.size(), 0);

    for (size_t idx = 0; idx < free_agents.size(); ++idx)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        build_candidates_for_agent_static(
            free_agents[idx], context, candidate_lists[idx], deadline, allow_exact_refine);
    }

    std::vector<int> projected_tile_assignments(analysis.tiles.size(), 0);
    std::unordered_map<int, int> projected_location_assignments;
    projected_location_assignments.reserve(context.unique_first_locations * 2);

    auto select_best = [&](size_t agent_idx,
                           double& best_cost,
                           SchedulerUtils::CandidateTask& best_candidate,
                           int& best_task_id) -> bool {
        best_cost = std::numeric_limits<double>::infinity();
        best_task_id = -1;
        bool found = false;
        const auto& candidates = candidate_lists[agent_idx];
        for (const auto& candidate : candidates)
        {
            const auto bucket_it = context.location_buckets.find(candidate.first_loc);
            if (bucket_it == context.location_buckets.end())
            {
                continue;
            }
            const SchedulerUtils::LocationBucket& bucket = bucket_it->second;
            const auto used_it = projected_location_assignments.find(candidate.first_loc);
            const int used = (used_it == projected_location_assignments.end()) ? 0 : used_it->second;
            if (used >= bucket_assignment_cap(bucket, context) || used >= bucket.size())
            {
                continue;
            }

            const int task_id = bucket.task_ids[used];
            const auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end())
            {
                continue;
            }
            const Task& task = task_it->second;
            if (task.locations.empty() || task.idx_next_loc != 0)
            {
                continue;
            }
            const auto& info = get_task_info(task);
            const double static_cost = static_cast<double>(candidate.approx_to_first) +
                                       config.turn_weight * candidate.turn_cost +
                                       config.task_length_weight * info.intrinsic_cost +
                                       config.corridor_goal_weight * info.first_corridor_depth -
                                       estimate_task_age_bonus(task);
            const double cost =
                static_cost + dynamic_penalty(candidate,
                                              context,
                                              projected_tile_assignments,
                                              projected_location_assignments);
            if (cost < best_cost)
            {
                best_cost = cost;
                best_candidate = candidate;
                best_task_id = task_id;
                found = true;
            }
            else if (candidate.lower_bound_cost > best_cost)
            {
                break;
            }
        }
        return found;
    };

    std::priority_queue<HeapEntry> heap;
    for (size_t idx = 0; idx < candidate_lists.size(); ++idx)
    {
        if (candidate_lists[idx].empty())
        {
            continue;
        }
        double best_cost;
        int best_task_id;
        SchedulerUtils::CandidateTask best_candidate;
        if (select_best(idx, best_cost, best_candidate, best_task_id))
        {
            heap.push(HeapEntry{best_cost,
                                static_cast<int>(idx),
                                best_task_id,
                                agent_versions[idx]});
        }
    }

    int assigned_count = 0;
    while (!heap.empty() && assigned_count < context.num_free_tasks)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        const HeapEntry top = heap.top();
        heap.pop();
        const size_t agent_idx = static_cast<size_t>(top.agent_index);
        if (agent_idx >= free_agents.size() || agent_assigned[agent_idx])
        {
            continue;
        }
        if (top.version != agent_versions[agent_idx])
        {
            continue;
        }

        double best_cost;
        int best_task_id;
        SchedulerUtils::CandidateTask best_candidate;
        if (!select_best(agent_idx, best_cost, best_candidate, best_task_id))
        {
            continue;
        }

        if (best_task_id != top.task_id || std::abs(best_cost - top.cost) > 1e-9)
        {
            ++agent_versions[agent_idx];
            heap.push(HeapEntry{best_cost,
                                static_cast<int>(agent_idx),
                                best_task_id,
                                agent_versions[agent_idx]});
            continue;
        }

        const int agent_id = free_agents[agent_idx];
        proposed_schedule[agent_id] = best_task_id;
        agent_assigned[agent_idx] = 1;
        if (best_candidate.goal_tile >= 0)
        {
            ++projected_tile_assignments[best_candidate.goal_tile];
        }
        ++projected_location_assignments[best_candidate.first_loc];
        ++assigned_count;
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int>& proposed_schedule)
{
    if (!initialized)
    {
        initialize(0);
    }

    if (use_static_mode())
    {
        plan_static(time_limit, proposed_schedule);
        return;
    }

    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }
    std::fill(proposed_schedule.begin(), proposed_schedule.end(), -1);

    if (env->curr_task_schedule.size() == static_cast<size_t>(env->num_of_agents))
    {
        for (int aid = 0; aid < env->num_of_agents; ++aid)
        {
            const int curr_task = env->curr_task_schedule[aid];
            if (curr_task < 0)
            {
                continue;
            }
            const auto task_it = env->task_pool.find(curr_task);
            if (task_it == env->task_pool.end())
            {
                continue;
            }
            const Task& task = task_it->second;
            if (task.idx_next_loc > 0 && task.idx_next_loc < static_cast<int>(task.locations.size()))
            {
                proposed_schedule[aid] = curr_task;
            }
        }
    }

    SchedulerUtils::OnlineTaskContext context;
    std::vector<SchedulerUtils::AgentAssignmentState> flexible_agents;
    build_online_context(context, flexible_agents);

    std::vector<char> is_flexible(env->num_of_agents, 0);
    for (const auto& agent_ctx : flexible_agents)
    {
        if (agent_ctx.agent_id >= 0 && agent_ctx.agent_id < env->num_of_agents)
        {
            is_flexible[agent_ctx.agent_id] = 1;
        }
    }

    if (env->curr_task_schedule.size() == static_cast<size_t>(env->num_of_agents))
    {
        for (int aid = 0; aid < env->num_of_agents; ++aid)
        {
            if (is_flexible[aid])
            {
                continue;
            }
            const int curr_task = env->curr_task_schedule[aid];
            if (curr_task < 0)
            {
                continue;
            }
            const auto task_it = env->task_pool.find(curr_task);
            if (task_it == env->task_pool.end())
            {
                continue;
            }
            const Task& task = task_it->second;
            if (task.idx_next_loc == 0 && !task.locations.empty())
            {
                proposed_schedule[aid] = curr_task;
            }
        }
    }

    if (flexible_agents.empty() || context.location_buckets.empty())
    {
        return;
    }

    const int budget_ms =
        compute_scheduler_budget_ms(time_limit, context.num_free_agents, context.num_free_tasks);
    const TimePoint deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms);

    std::sort(flexible_agents.begin(), flexible_agents.end(), [&](const auto& lhs, const auto& rhs) {
        const double lsupply = lhs.predicted_tile >= 0 ? context.tile_task_smoothed[lhs.predicted_tile] : 0.0;
        const double rsupply = rhs.predicted_tile >= 0 ? context.tile_task_smoothed[rhs.predicted_tile] : 0.0;
        const double lload = lhs.predicted_tile >= 0 ? (1.0 + context.tile_agent_smoothed[lhs.predicted_tile] + context.tile_goal_smoothed[lhs.predicted_tile]) : 1.0;
        const double rload = rhs.predicted_tile >= 0 ? (1.0 + context.tile_agent_smoothed[rhs.predicted_tile] + context.tile_goal_smoothed[rhs.predicted_tile]) : 1.0;
        const double lscarcity = lsupply / lload;
        const double rscarcity = rsupply / rload;
        if (lscarcity != rscarcity)
        {
            return lscarcity < rscarcity;
        }
        if (lhs.actual_corridor_depth != rhs.actual_corridor_depth)
        {
            return lhs.actual_corridor_depth > rhs.actual_corridor_depth;
        }
        if (lhs.in_delay != rhs.in_delay)
        {
            return lhs.in_delay;
        }
        return lhs.agent_id < rhs.agent_id;
    });

    const bool allow_exact_refine = !analysis.has_exact_distances && !analysis.is_large_map &&
                                    config.exact_refine_top_k > 0 &&
                                    context.num_free_agents <= config.exact_refine_agent_cap;

    std::vector<std::vector<SchedulerUtils::CandidateTask>> candidate_lists(flexible_agents.size());
    std::vector<int> agent_versions(flexible_agents.size(), 0);
    std::vector<char> agent_assigned(flexible_agents.size(), 0);

    for (size_t idx = 0; idx < flexible_agents.size(); ++idx)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        build_candidates_for_agent(
            flexible_agents[idx],
            context,
            candidate_lists[idx],
            deadline,
            allow_exact_refine);
    }

    std::vector<int> projected_tile_assignments(analysis.tiles.size(), 0);
    std::unordered_map<int, int> projected_location_assignments;
    projected_location_assignments.reserve(context.unique_first_locations * 2);
    std::unordered_set<int> assigned_task_ids;
    assigned_task_ids.reserve(context.num_free_tasks * 2 + 1);

    auto select_best = [&](size_t agent_idx,
                           double& best_cost,
                           SchedulerUtils::CandidateTask& best_candidate,
                           int& best_task_id) -> bool
    {
        best_cost = std::numeric_limits<double>::infinity();
        best_task_id = -1;
        bool found = false;
        const auto& candidates = candidate_lists[agent_idx];
        const auto& agent_ctx = flexible_agents[agent_idx];

        for (const auto& candidate : candidates)
        {
            const auto bucket_it = context.location_buckets.find(candidate.first_loc);
            if (bucket_it == context.location_buckets.end())
            {
                continue;
            }
            const SchedulerUtils::LocationBucket& bucket = bucket_it->second;
            const auto used_it = projected_location_assignments.find(candidate.first_loc);
            const int used = (used_it == projected_location_assignments.end()) ? 0 : used_it->second;
            if (used >= bucket_assignment_cap(bucket, context))
            {
                continue;
            }

            int scanned = 0;
            const int scan_limit = std::min(bucket.size(), std::max(config.candidate_task_limit, used + 1));
            for (int idx = 0; idx < bucket.size() && scanned < scan_limit; ++idx)
            {
                const int task_id = bucket.task_ids[idx];
                if (assigned_task_ids.find(task_id) != assigned_task_ids.end())
                {
                    continue;
                }
                const auto task_it = env->task_pool.find(task_id);
                if (task_it == env->task_pool.end())
                {
                    continue;
                }
                const Task& task = task_it->second;
                if (task.locations.empty() || task.idx_next_loc != 0)
                {
                    continue;
                }
                const auto& info = get_task_info(task);
                const double cost = static_cost_for_task(agent_ctx, candidate, task, info) +
                                    dynamic_penalty(candidate,
                                                    context,
                                                    projected_tile_assignments,
                                                    projected_location_assignments);
                if (cost < best_cost)
                {
                    best_cost = cost;
                    best_candidate = candidate;
                    best_task_id = task_id;
                    found = true;
                }
                ++scanned;
            }
            if (found && candidate.lower_bound_cost > best_cost)
            {
                break;
            }
        }
        return found;
    };

    std::priority_queue<HeapEntry> heap;
    for (size_t idx = 0; idx < candidate_lists.size(); ++idx)
    {
        if (candidate_lists[idx].empty())
        {
            continue;
        }
        double best_cost;
        int best_task_id;
        SchedulerUtils::CandidateTask best_candidate;
        if (select_best(idx, best_cost, best_candidate, best_task_id))
        {
            heap.push(HeapEntry{best_cost, static_cast<int>(idx), best_task_id, agent_versions[idx]});
        }
    }

    int assigned_count = 0;
    while (!heap.empty() && assigned_count < context.num_free_tasks)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            break;
        }
        const HeapEntry top = heap.top();
        heap.pop();
        const size_t agent_idx = static_cast<size_t>(top.agent_index);
        if (agent_idx >= flexible_agents.size() || agent_assigned[agent_idx])
        {
            continue;
        }
        if (top.version != agent_versions[agent_idx])
        {
            continue;
        }

        double best_cost;
        int best_task_id;
        SchedulerUtils::CandidateTask best_candidate;
        if (!select_best(agent_idx, best_cost, best_candidate, best_task_id))
        {
            continue;
        }

        if (best_task_id != top.task_id || std::abs(best_cost - top.cost) > 1e-9)
        {
            ++agent_versions[agent_idx];
            heap.push(HeapEntry{best_cost,
                                static_cast<int>(agent_idx),
                                best_task_id,
                                agent_versions[agent_idx]});
            continue;
        }

        const int agent_id = flexible_agents[agent_idx].agent_id;
        proposed_schedule[agent_id] = best_task_id;
        agent_assigned[agent_idx] = 1;
        assigned_task_ids.insert(best_task_id);
        if (best_candidate.goal_tile >= 0)
        {
            ++projected_tile_assignments[best_candidate.goal_tile];
        }
        ++projected_location_assignments[best_candidate.first_loc];
        ++assigned_count;
    }

    for (size_t idx = 0; idx < flexible_agents.size(); ++idx)
    {
        if (agent_assigned[idx])
        {
            continue;
        }
        const auto& agent_ctx = flexible_agents[idx];
        if (!agent_ctx.has_unopened_task || agent_ctx.current_task_id < 0)
        {
            continue;
        }
        if (assigned_task_ids.find(agent_ctx.current_task_id) != assigned_task_ids.end())
        {
            continue;
        }
        const auto task_it = env->task_pool.find(agent_ctx.current_task_id);
        if (task_it == env->task_pool.end())
        {
            continue;
        }
        const Task& task = task_it->second;
        if (task.idx_next_loc != 0 || task.locations.empty())
        {
            continue;
        }
        proposed_schedule[agent_ctx.agent_id] = agent_ctx.current_task_id;
        assigned_task_ids.insert(agent_ctx.current_task_id);
    }
}
