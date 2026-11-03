#include "orz_bottleneck.h"

#include "map_strategy.h"
#include "utils.h"

#include <algorithm>
#include <queue>
#include <unordered_set>

namespace DefaultPlanner {
namespace {

OrzRoadGraphContext runtime_context;
OrzDynamicBottleneckContext runtime_dynamic_context;

bool is_free_location(const SharedEnvironment* env, int location)
{
    return env != nullptr &&
           location >= 0 &&
           location < static_cast<int>(env->map.size()) &&
           env->map[location] == 0;
}

std::vector<int> neighbor_locations(const SharedEnvironment* env, int location)
{
    std::vector<int> neighbors;
    if (!is_free_location(env, location))
        return neighbors;

    const int candidates[4] = {
        location + 1,
        location + env->cols,
        location - 1,
        location - env->cols
    };
    for (int next : candidates)
    {
        if (validateMove(location, next, env))
            neighbors.push_back(next);
    }
    return neighbors;
}

int location_degree(const SharedEnvironment* env, int location)
{
    return static_cast<int>(neighbor_locations(env, location).size());
}

bool is_boundary_location(const SharedEnvironment* env, int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return true;
    const int row = location / env->cols;
    const int col = location % env->cols;
    return row == 0 || col == 0 || row + 1 == env->rows || col + 1 == env->cols;
}

bool is_corridor_core(const OrzRoadGraphContext& context, int location)
{
    return location >= 0 &&
           location < static_cast<int>(context.degree.size()) &&
           context.degree[location] == 2;
}

void assign_zone_ids(const SharedEnvironment* env, OrzRoadGraphContext& context)
{
    const int size = env->rows * env->cols;
    context.zone_id.assign(size, -1);
    context.zone_rows = std::max(
        1, (env->rows + context.zone_block_size - 1) / context.zone_block_size);
    context.zone_cols = std::max(
        1, (env->cols + context.zone_block_size - 1) / context.zone_block_size);

    for (int location = 0; location < size; location++)
    {
        if (env->map[location] != 0)
            continue;
        const int row = location / env->cols;
        const int col = location % env->cols;
        const int block_row = std::min(
            context.zone_rows - 1, row / context.zone_block_size);
        const int block_col = std::min(
            context.zone_cols - 1, col / context.zone_block_size);
        context.zone_id[location] = block_row * context.zone_cols + block_col;
    }
}

void build_base_location_types(const SharedEnvironment* env,
                               OrzRoadGraphContext& context)
{
    const int size = env->rows * env->cols;
    context.degree.assign(size, 0);
    context.location_type.assign(size, OrzLocationType::Obstacle);
    context.corridor_id.assign(size, -1);
    context.gate_id.assign(size, -1);
    context.critical_score.assign(size, 0);
    context.corridor_dist_a.assign(size, -1);
    context.corridor_dist_b.assign(size, -1);

    for (int location = 0; location < size; location++)
    {
        if (env->map[location] != 0)
            continue;
        const int degree = location_degree(env, location);
        context.degree[location] = degree;
        context.location_type[location] =
            degree >= 3 ? OrzLocationType::Junction : OrzLocationType::Normal;
    }
}

void flood_corridor_distances(const SharedEnvironment* env,
                              OrzRoadGraphContext& context,
                              const std::vector<int>& component,
                              int corridor,
                              int endpoint_a,
                              int endpoint_b)
{
    std::unordered_set<int> component_set(component.begin(), component.end());

    auto bfs = [&](int endpoint, std::vector<int>& output) {
        std::queue<int> open;
        std::unordered_set<int> seen;

        for (int next : neighbor_locations(env, endpoint))
        {
            if (!component_set.count(next))
                continue;
            open.push(next);
            seen.insert(next);
            output[next] = 1;
        }

        while (!open.empty())
        {
            const int current = open.front();
            open.pop();
            for (int next : neighbor_locations(env, current))
            {
                if (!component_set.count(next) || seen.count(next))
                    continue;
                seen.insert(next);
                open.push(next);
                output[next] = output[current] + 1;
            }
        }
    };

    bfs(endpoint_a, context.corridor_dist_a);
    bfs(endpoint_b, context.corridor_dist_b);

    for (int location : component)
    {
        context.corridor_id[location] = corridor;
        context.location_type[location] = OrzLocationType::Corridor;
    }
}

void build_corridor_segments(const SharedEnvironment* env,
                             OrzRoadGraphContext& context)
{
    const int size = env->rows * env->cols;
    std::vector<unsigned char> visited(size, 0);

    for (int start = 0; start < size; start++)
    {
        if (!is_corridor_core(context, start) || visited[start])
            continue;

        std::queue<int> open;
        std::vector<int> component;
        std::unordered_set<int> endpoints;
        open.push(start);
        visited[start] = 1;

        while (!open.empty())
        {
            const int current = open.front();
            open.pop();
            component.push_back(current);

            for (int next : neighbor_locations(env, current))
            {
                if (is_corridor_core(context, next))
                {
                    if (!visited[next])
                    {
                        visited[next] = 1;
                        open.push(next);
                    }
                }
                else if (is_free_location(env, next))
                {
                    endpoints.insert(next);
                }
            }
        }

        if (component.size() < 2 && endpoints.size() < 2)
            continue;

        const int corridor = static_cast<int>(context.corridor_size.size());
        context.corridor_size.push_back(static_cast<int>(component.size()));
        context.corridor_end_a.push_back(-1);
        context.corridor_end_b.push_back(-1);
        const int endpoint_pressure =
            endpoints.size() <= 2 ? 12 : endpoints.size() == 3 ? 6 : 2;
        const int score = std::min(
            48, static_cast<int>(component.size()) * 2 + endpoint_pressure);

        if (endpoints.size() == 2)
        {
            auto it = endpoints.begin();
            context.corridor_end_a[corridor] = *it;
            ++it;
            context.corridor_end_b[corridor] = *it;
            flood_corridor_distances(
                env,
                context,
                component,
                corridor,
                context.corridor_end_a[corridor],
                context.corridor_end_b[corridor]);
        }
        else
        {
            for (int location : component)
            {
                context.corridor_id[location] = corridor;
                context.location_type[location] = OrzLocationType::Corridor;
            }
        }

        for (int location : component)
        {
            context.critical_score[location] =
                std::max(context.critical_score[location], score);
        }
    }
}

void build_gate_cells(const SharedEnvironment* env, OrzRoadGraphContext& context)
{
    const int size = env->rows * env->cols;
    int next_gate_id = 0;

    for (int location = 0; location < size; location++)
    {
        if (!is_free_location(env, location) ||
            context.location_type[location] == OrzLocationType::Corridor)
        {
            continue;
        }

        int max_corridor_score = 0;
        int adjacent_corridors = 0;
        std::unordered_set<int> corridor_ids;
        for (int next : neighbor_locations(env, location))
        {
            const int corridor = context.corridor_id[next];
            if (corridor < 0 || corridor_ids.count(corridor))
                continue;
            corridor_ids.insert(corridor);
            adjacent_corridors++;
            max_corridor_score = std::max(
                max_corridor_score, context.critical_score[next]);
        }

        if (adjacent_corridors == 0)
            continue;

        context.location_type[location] = OrzLocationType::Gate;
        context.gate_id[location] = next_gate_id++;
        context.critical_score[location] = std::max(
            context.critical_score[location],
            max_corridor_score + adjacent_corridors * 4);
    }
}

void build_buffer_cells(const SharedEnvironment* env, OrzRoadGraphContext& context)
{
    const int size = env->rows * env->cols;
    std::vector<unsigned char> chosen(size, 0);

    for (int gate = 0; gate < size; gate++)
    {
        if (context.location_type[gate] != OrzLocationType::Gate)
            continue;

        std::vector<std::pair<int, int>> scored_candidates;
        const int gate_row = gate / env->cols;
        const int gate_col = gate % env->cols;

        for (int radius = 1; radius <= 2; radius++)
        {
            for (int dr = -radius; dr <= radius; dr++)
            {
                const int row = gate_row + dr;
                if (row < 0 || row >= env->rows)
                    continue;
                const int remaining = radius - std::abs(dr);
                for (int dc = -remaining; dc <= remaining; dc++)
                {
                    const int col = gate_col + dc;
                    if (col < 0 || col >= env->cols)
                        continue;
                    const int candidate = row * env->cols + col;
                    if (!is_free_location(env, candidate) ||
                        candidate == gate ||
                        context.location_type[candidate] == OrzLocationType::Corridor ||
                        context.location_type[candidate] == OrzLocationType::Gate)
                    {
                        continue;
                    }

                    const int degree = context.degree[candidate];
                    if (degree <= 1)
                        continue;

                    int score = radius * 8;
                    if (degree >= 3)
                        score -= 6;
                    if (is_boundary_location(env, candidate))
                        score += 5;
                    scored_candidates.emplace_back(score, candidate);
                }
            }
        }

        std::sort(scored_candidates.begin(), scored_candidates.end());
        int picked = 0;
        for (const auto& entry : scored_candidates)
        {
            const int candidate = entry.second;
            if (chosen[candidate])
                continue;
            if (context.location_type[candidate] == OrzLocationType::Buffer)
                continue;
            chosen[candidate] = 1;
            context.location_type[candidate] = OrzLocationType::Buffer;
            context.critical_score[candidate] = std::max(
                context.critical_score[candidate],
                std::max(0, context.critical_score[gate] - 10));
            if (++picked >= 2)
                break;
        }
    }
}

OrzRoadGraphContext build_orz_road_graph_context(const SharedEnvironment* env)
{
    OrzRoadGraphContext context;
    if (env == nullptr || !is_orz_map(env))
        return context;

    context.initialized = true;
    context.map_name = env->map_name;
    context.rows = env->rows;
    context.cols = env->cols;
    context.zone_block_size = env->rows * env->cols >= 800000 ? 32 : 24;

    build_base_location_types(env, context);
    assign_zone_ids(env, context);
    build_corridor_segments(env, context);
    build_gate_cells(env, context);
    build_buffer_cells(env, context);
    return context;
}

void initialize_dynamic_storage(SharedEnvironment* env)
{
    if (env == nullptr || !is_orz_map(env))
        return;

    initialize_orz_road_graph(env);
    const OrzRoadGraphContext& road = get_runtime_orz_road_graph_context();
    const int corridor_count = static_cast<int>(road.corridor_size.size());

    runtime_dynamic_context = OrzDynamicBottleneckContext();
    runtime_dynamic_context.initialized = true;
    runtime_dynamic_context.corridor_phase.assign(corridor_count, -1);
    runtime_dynamic_context.corridor_phase_until.assign(corridor_count, -1);
    runtime_dynamic_context.corridor_pressure.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_queue_a.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_queue_b.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_inside_a_to_b.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_inside_b_to_a.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_starvation_a.assign(corridor_count, 0);
    runtime_dynamic_context.corridor_starvation_b.assign(corridor_count, 0);
    runtime_dynamic_context.agent_wait_streak.assign(env->num_of_agents, 0);
    runtime_dynamic_context.agent_blocker.assign(env->num_of_agents, -1);
    runtime_dynamic_context.agent_blocker_streak.assign(env->num_of_agents, 0);
    runtime_dynamic_context.agent_blocking_pressure.assign(env->num_of_agents, 0);
}

int corridor_direction_for_step(const OrzRoadGraphContext& road, int from, int to)
{
    if (from < 0 || to < 0 ||
        from >= static_cast<int>(road.corridor_id.size()) ||
        to >= static_cast<int>(road.corridor_id.size()))
    {
        return -1;
    }

    const int from_corridor = road.corridor_id[from];
    const int to_corridor = road.corridor_id[to];
    const int corridor = to_corridor >= 0 ? to_corridor : from_corridor;
    if (corridor < 0)
        return -1;
    if (corridor >= static_cast<int>(road.corridor_end_a.size()) ||
        road.corridor_end_a[corridor] < 0 ||
        road.corridor_end_b[corridor] < 0)
    {
        return -1;
    }

    const int dist_a_from =
        from < static_cast<int>(road.corridor_dist_a.size()) ? road.corridor_dist_a[from] : -1;
    const int dist_a_to =
        to < static_cast<int>(road.corridor_dist_a.size()) ? road.corridor_dist_a[to] : -1;
    const int dist_b_from =
        from < static_cast<int>(road.corridor_dist_b.size()) ? road.corridor_dist_b[from] : -1;
    const int dist_b_to =
        to < static_cast<int>(road.corridor_dist_b.size()) ? road.corridor_dist_b[to] : -1;

    if (to_corridor >= 0 && from_corridor < 0)
    {
        if (dist_a_to > 0 && dist_b_to > 0)
            return dist_a_to < dist_b_to ? 0 : 1;
        if (dist_a_to > 0)
            return 0;
        if (dist_b_to > 0)
            return 1;
    }

    if (from_corridor >= 0 && to_corridor < 0)
    {
        if (dist_a_from > 0 && dist_b_from > 0)
            return dist_a_from > dist_b_from ? 0 : 1;
        return -1;
    }

    if (from_corridor == corridor && to_corridor == corridor)
    {
        if (dist_a_from >= 0 && dist_a_to >= 0 &&
            dist_b_from >= 0 && dist_b_to >= 0)
        {
            if (dist_a_to > dist_a_from && dist_b_to < dist_b_from)
                return 0;
            if (dist_b_to > dist_b_from && dist_a_to < dist_a_from)
                return 1;
        }
    }

    return -1;
}

int first_goal_location(const SharedEnvironment* env, int agent)
{
    if (env == nullptr || agent < 0)
        return -1;
    if (agent < static_cast<int>(env->goal_locations.size()) &&
        !env->goal_locations[agent].empty())
    {
        return env->goal_locations[agent].front().first;
    }
    if (agent < static_cast<int>(env->curr_task_schedule.size()) &&
        env->curr_task_schedule[agent] >= 0)
    {
        auto task_it = env->task_pool.find(env->curr_task_schedule[agent]);
        if (task_it != env->task_pool.end() &&
            task_it->second.idx_next_loc >= 0 &&
            task_it->second.idx_next_loc < static_cast<int>(task_it->second.locations.size()))
        {
            return task_it->second.locations[task_it->second.idx_next_loc];
        }
    }
    return -1;
}

int preferred_corridor_exit(const SharedEnvironment* env,
                            const OrzRoadGraphContext& road,
                            int location,
                            int goal)
{
    if (goal < 0 ||
        location < 0 ||
        location >= static_cast<int>(road.corridor_id.size()))
    {
        return -1;
    }

    const int corridor = road.corridor_id[location];
    if (corridor < 0 ||
        corridor >= static_cast<int>(road.corridor_end_a.size()) ||
        road.corridor_end_a[corridor] < 0 ||
        road.corridor_end_b[corridor] < 0)
    {
        return -1;
    }

    const int dist_a = road.corridor_dist_a[location];
    const int dist_b = road.corridor_dist_b[location];
    if (dist_a < 0 || dist_b < 0)
        return -1;

    const int via_a =
        dist_a + manhattanDistance(road.corridor_end_a[corridor], goal, env);
    const int via_b =
        dist_b + manhattanDistance(road.corridor_end_b[corridor], goal, env);
    return via_b < via_a ? 0 : 1;
}

void update_corridor_phase(SharedEnvironment* env,
                           const std::vector<State>& states)
{
    const OrzRoadGraphContext& road = get_runtime_orz_road_graph_context();
    const int corridor_count = static_cast<int>(road.corridor_size.size());
    auto& dyn = runtime_dynamic_context;

    std::fill(dyn.corridor_queue_a.begin(), dyn.corridor_queue_a.end(), 0);
    std::fill(dyn.corridor_queue_b.begin(), dyn.corridor_queue_b.end(), 0);
    std::fill(dyn.corridor_inside_a_to_b.begin(), dyn.corridor_inside_a_to_b.end(), 0);
    std::fill(dyn.corridor_inside_b_to_a.begin(), dyn.corridor_inside_b_to_a.end(), 0);
    std::fill(dyn.corridor_pressure.begin(), dyn.corridor_pressure.end(), 0);
    std::fill(dyn.agent_blocking_pressure.begin(), dyn.agent_blocking_pressure.end(), 0);

    for (int agent = 0;
         agent < std::min(env->num_of_agents, static_cast<int>(states.size()));
         agent++)
    {
        const int goal = first_goal_location(env, agent);
        const int location = states[agent].location;
        if (location < 0 ||
            location >= static_cast<int>(road.location_type.size()))
        {
            continue;
        }

        const auto type = road.location_type[location];
        if (type == OrzLocationType::Corridor)
        {
            const int exit_dir = preferred_corridor_exit(env, road, location, goal);
            const int corridor = road.corridor_id[location];
            if (corridor >= 0 && corridor < corridor_count)
            {
                if (exit_dir == 0)
                    dyn.corridor_inside_a_to_b[corridor]++;
                else if (exit_dir == 1)
                    dyn.corridor_inside_b_to_a[corridor]++;
            }
        }
        else if (type == OrzLocationType::Gate)
        {
            for (int next : neighbor_locations(env, location))
            {
                const int corridor = road.corridor_id[next];
                if (corridor < 0 || corridor >= corridor_count)
                    continue;
                const int direction = corridor_direction_for_step(road, location, next);
                if (direction == 0)
                    dyn.corridor_queue_a[corridor]++;
                else if (direction == 1)
                    dyn.corridor_queue_b[corridor]++;
            }
        }
    }

    const int now = std::max(env->curr_timestep, env->system_timestep);
    constexpr int kMinHoldTicks = 12;
    constexpr int kStarvationThreshold = 3;

    for (int corridor = 0; corridor < corridor_count; corridor++)
    {
        const int qa = dyn.corridor_queue_a[corridor];
        const int qb = dyn.corridor_queue_b[corridor];
        const int ia = dyn.corridor_inside_a_to_b[corridor];
        const int ib = dyn.corridor_inside_b_to_a[corridor];
        dyn.corridor_pressure[corridor] = qa + qb + ia + ib;

        int desired_phase = dyn.corridor_phase[corridor];
        if (ia > 0 && ib == 0)
            desired_phase = 0;
        else if (ib > 0 && ia == 0)
            desired_phase = 1;
        else if (qa + dyn.corridor_starvation_a[corridor] >
                 qb + dyn.corridor_starvation_b[corridor])
            desired_phase = 0;
        else if (qb + dyn.corridor_starvation_b[corridor] >
                 qa + dyn.corridor_starvation_a[corridor])
            desired_phase = 1;

        if (dyn.corridor_phase[corridor] < 0)
        {
            dyn.corridor_phase[corridor] = desired_phase;
            dyn.corridor_phase_until[corridor] = now + kMinHoldTicks;
        }
        else if (desired_phase != dyn.corridor_phase[corridor] &&
                 now >= dyn.corridor_phase_until[corridor] &&
                 ((dyn.corridor_phase[corridor] == 0 && ia == 0) ||
                  (dyn.corridor_phase[corridor] == 1 && ib == 0) ||
                  (desired_phase == 0 && dyn.corridor_starvation_a[corridor] >= kStarvationThreshold) ||
                  (desired_phase == 1 && dyn.corridor_starvation_b[corridor] >= kStarvationThreshold)))
        {
            dyn.corridor_phase[corridor] = desired_phase;
            dyn.corridor_phase_until[corridor] = now + kMinHoldTicks;
        }

        if (dyn.corridor_phase[corridor] == 0)
        {
            dyn.corridor_starvation_a[corridor] = 0;
            dyn.corridor_starvation_b[corridor] = qb > 0 ? dyn.corridor_starvation_b[corridor] + 1 : 0;
        }
        else if (dyn.corridor_phase[corridor] == 1)
        {
            dyn.corridor_starvation_b[corridor] = 0;
            dyn.corridor_starvation_a[corridor] = qa > 0 ? dyn.corridor_starvation_a[corridor] + 1 : 0;
        }
    }
}

} // namespace

void initialize_orz_road_graph(SharedEnvironment* env)
{
    if (env == nullptr || !is_orz_map(env))
        return;

    if (runtime_context.initialized &&
        runtime_context.rows == env->rows &&
        runtime_context.cols == env->cols &&
        runtime_context.map_name == env->map_name)
    {
        return;
    }

    runtime_context = build_orz_road_graph_context(env);
}

const OrzRoadGraphContext& get_runtime_orz_road_graph_context()
{
    return runtime_context;
}

void initialize_orz_dynamic_bottlenecks(SharedEnvironment* env)
{
    if (env == nullptr || !is_orz_map(env))
        return;

    if (runtime_dynamic_context.initialized &&
        static_cast<int>(runtime_dynamic_context.agent_wait_streak.size()) == env->num_of_agents &&
        static_cast<int>(runtime_dynamic_context.corridor_phase.size()) ==
            static_cast<int>(runtime_context.corridor_size.size()))
    {
        return;
    }

    initialize_dynamic_storage(env);
}

void refresh_orz_dynamic_bottlenecks(SharedEnvironment* env,
                                     const std::vector<State>& states)
{
    if (env == nullptr || !is_orz_map(env))
        return;

    initialize_orz_dynamic_bottlenecks(env);
    runtime_dynamic_context.last_timestep =
        std::max(env->curr_timestep, env->system_timestep);
    update_corridor_phase(env, states);
}

const OrzDynamicBottleneckContext& get_runtime_orz_dynamic_bottlenecks()
{
    return runtime_dynamic_context;
}

void update_orz_dynamic_feedback(const std::vector<int>& wait_streak,
                                 const std::vector<int>& blocker,
                                 const std::vector<int>& blocker_streak,
                                 const std::vector<int>& blocking_pressure)
{
    if (!runtime_dynamic_context.initialized)
        return;

    if (wait_streak.size() == runtime_dynamic_context.agent_wait_streak.size())
        runtime_dynamic_context.agent_wait_streak = wait_streak;
    if (blocker.size() == runtime_dynamic_context.agent_blocker.size())
        runtime_dynamic_context.agent_blocker = blocker;
    if (blocker_streak.size() == runtime_dynamic_context.agent_blocker_streak.size())
        runtime_dynamic_context.agent_blocker_streak = blocker_streak;
    if (blocking_pressure.size() == runtime_dynamic_context.agent_blocking_pressure.size())
        runtime_dynamic_context.agent_blocking_pressure = blocking_pressure;
}

int orz_zone_for_location(const OrzRoadGraphContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.zone_id.size()))
        return -1;
    return context.zone_id[location];
}

int orz_location_static_price(const OrzRoadGraphContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.location_type.size()))
        return 0;

    int type_penalty = 0;
    switch (context.location_type[location])
    {
        case OrzLocationType::Corridor:
            type_penalty = 10;
            break;
        case OrzLocationType::Gate:
            type_penalty = 18;
            break;
        case OrzLocationType::Buffer:
            type_penalty = -6;
            break;
        case OrzLocationType::Junction:
            type_penalty = 2;
            break;
        case OrzLocationType::Normal:
        case OrzLocationType::Obstacle:
        default:
            type_penalty = 0;
            break;
    }

    return type_penalty + context.critical_score[location] / 4;
}

bool orz_is_gate_like(const OrzRoadGraphContext& context, int location)
{
    return location >= 0 &&
           location < static_cast<int>(context.location_type.size()) &&
           context.location_type[location] == OrzLocationType::Gate;
}

bool orz_is_buffer_like(const OrzRoadGraphContext& context, int location)
{
    return location >= 0 &&
           location < static_cast<int>(context.location_type.size()) &&
           context.location_type[location] == OrzLocationType::Buffer;
}

} // namespace DefaultPlanner
