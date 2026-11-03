#include "maze_guidance.h"
#include "maze_corridor_control.h"

#include "Tasks.h"
#include "utils.h"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>

namespace DefaultPlanner {
namespace {

struct MazeSpineData
{
    int rows = 0;
    int cols = 0;
    long long fingerprint = 0;
    std::vector<int> path;
    std::vector<int> projection;
    std::vector<int> distance;
};

MazeSpineData cached_spine;

constexpr int MAZE_ASSIGNMENT_TIME_BUCKET_TICKS = 60;
constexpr int MAZE_ASSIGNMENT_TIME_BUCKETS = 10;

struct MazeFlowScale
{
    int opposite_threshold = 2;
    int opposite_weight = 7;
    int same_threshold = 6;
    int same_weight = 1;
    int local_cap = 8;
    int total_cap = 24;
};

MazeFlowScale flow_scale_for_agents(const SharedEnvironment* env)
{
    MazeFlowScale scale;
    const int agents = std::max(1, env == nullptr ? 50 : env->num_of_agents);
    const double root_agents = std::sqrt(static_cast<double>(agents));

    scale.opposite_threshold = agents < 40 ? 3 : 2;
    scale.opposite_weight = std::max(5, static_cast<int>(std::lround(root_agents)));
    scale.same_threshold = std::max(
        6, static_cast<int>(std::lround(root_agents * 0.9)) +
               std::max(0, 50 - agents) / 20);
    scale.same_weight = 1;
    scale.local_cap = std::max(6, static_cast<int>(std::lround(root_agents + 1.0)));
    scale.total_cap = std::max(14, scale.local_cap * 3);

    return scale;
}

MazeFlowScale flow_scale_for_context(const SharedEnvironment* env,
                                     const MazeTrafficContext& context)
{
    MazeFlowScale scale = flow_scale_for_agents(env);
    if (env == nullptr || env->num_of_agents <= 0 || !context.initialized)
        return scale;

    int active_agents = 0;
    for (int agent = 0;
         agent < env->num_of_agents &&
         agent < static_cast<int>(env->goal_locations.size());
         agent++)
    {
        if (!env->goal_locations[agent].empty())
            active_agents++;
    }

    int max_pass_load = 0;
    const int pass_blocks = std::min(context.active_pass_load.size(),
                                    context.assigned_pass_load.size());
    for (int block = 0; block < pass_blocks; block++)
    {
        max_pass_load = std::max(
            max_pass_load,
            context.active_pass_load[block] + context.assigned_pass_load[block]);
    }

    int max_entrance_load = 0;
    for (int load : context.entrance_agent_load)
        max_entrance_load = std::max(max_entrance_load, load);

    int max_block_load = 0;
    for (int load : context.agent_load)
        max_block_load = std::max(max_block_load, load);

    const bool light_workload = active_agents * 10 < env->num_of_agents * 7;
    const bool concentrated =
        max_block_load >= std::max(7, env->num_of_agents / 7) ||
        max_entrance_load >= std::max(4, env->num_of_agents / 18);
    const bool pass_pressure =
        max_pass_load >= std::max(scale.same_threshold + 1,
                                  env->num_of_agents / 7);

    if (light_workload && !concentrated)
    {
        scale.opposite_threshold++;
        scale.opposite_weight = std::max(3, scale.opposite_weight - 2);
        scale.same_threshold += 2;
        scale.local_cap = std::max(4, scale.local_cap - 2);
        scale.total_cap = std::max(10, scale.total_cap - 6);
    }
    else if (concentrated || pass_pressure)
    {
        scale.opposite_weight += concentrated ? 2 : 1;
        scale.same_threshold += 1;
        scale.local_cap += concentrated ? 3 : 1;
        scale.total_cap += concentrated ? 8 : 4;
    }

    return scale;
}

long long map_fingerprint(const SharedEnvironment* env)
{
    long long value = 1469598103934665603LL;
    value ^= env->rows + 0x9e3779b97f4a7c15LL + (value << 6) + (value >> 2);
    value ^= env->cols + 0x9e3779b97f4a7c15LL + (value << 6) + (value >> 2);
    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc += 17)
    {
        value ^= (static_cast<long long>(loc + 1) * 1315423911LL) ^
                 static_cast<long long>(env->map[loc] + 31);
        value *= 1099511628211LL;
    }
    value ^= static_cast<long long>(env->map.size()) * 1000003LL;
    return value;
}

int safe_time(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(env->system_timestep, env->curr_timestep);
}

int block_id_for_location(const SharedEnvironment* env,
                          const MazeTrafficContext& context,
                          int location)
{
    if (env == nullptr || env->cols <= 0 || location < 0)
        return 0;
    const int row = location / env->cols;
    const int col = location % env->cols;
    const int block_row = std::max(0, std::min(context.block_rows - 1,
                                               row / context.block_size));
    const int block_col = std::max(0, std::min(context.block_cols - 1,
                                               col / context.block_size));
    return block_row * context.block_cols + block_col;
}

int block_row_for_id(const MazeTrafficContext& context, int block)
{
    if (context.block_cols <= 0)
        return 0;
    return std::max(0, std::min(context.block_rows - 1, block / context.block_cols));
}

int block_col_for_id(const MazeTrafficContext& context, int block)
{
    if (context.block_cols <= 0)
        return 0;
    return std::max(0, std::min(context.block_cols - 1, block % context.block_cols));
}

int block_id_for_row_col(const MazeTrafficContext& context, int row, int col)
{
    const int block_row = std::max(0, std::min(context.block_rows - 1, row));
    const int block_col = std::max(0, std::min(context.block_cols - 1, col));
    return block_row * context.block_cols + block_col;
}

int macro_edge_index(const MazeTrafficContext& context, int block, int direction)
{
    const int num_blocks = context.block_rows * context.block_cols;
    if (block < 0 || block >= num_blocks || direction < 0 || direction >= 4)
        return -1;
    return block * 4 + direction;
}

int reverse_direction(int direction)
{
    return (direction + 2) % 4;
}

template <typename Visitor>
void visit_macro_route_edges(const MazeTrafficContext& context,
                             int source_block,
                             int target_block,
                             Visitor visitor)
{
    int row = block_row_for_id(context, source_block);
    int col = block_col_for_id(context, source_block);
    const int target_row = block_row_for_id(context, target_block);
    const int target_col = block_col_for_id(context, target_block);

    bool prefer_horizontal = std::abs(target_col - col) >= std::abs(target_row - row);
    while (row != target_row || col != target_col)
    {
        int direction = -1;
        if ((prefer_horizontal && col != target_col) || row == target_row)
            direction = target_col > col ? 0 : 2;
        else if (row != target_row)
            direction = target_row > row ? 1 : 3;

        if (direction < 0)
            break;

        const int current_block = block_id_for_row_col(context, row, col);
        const int edge = macro_edge_index(context, current_block, direction);
        if (edge >= 0)
            visitor(edge, direction);

        if (direction == 0)
            col++;
        else if (direction == 1)
            row++;
        else if (direction == 2)
            col--;
        else
            row--;

        prefer_horizontal = !prefer_horizontal;
    }
}

void add_macro_flow_between_blocks(MazeTrafficContext& context,
                                   int source_block,
                                   int target_block,
                                   bool assigned_flow)
{
    if (source_block == target_block)
        return;
    std::vector<int>& flow =
        assigned_flow ? context.macro_assigned_flow : context.macro_active_flow;
    visit_macro_route_edges(context, source_block, target_block,
                            [&](int edge, int) {
                                if (edge >= 0 && edge < static_cast<int>(flow.size()))
                                    flow[edge]++;
                            });
}

int timed_macro_flow_index(const MazeTrafficContext& context,
                           int edge,
                           int bucket)
{
    const int edge_count = context.block_rows * context.block_cols * 4;
    if (edge < 0 || edge >= edge_count ||
        bucket < 0 || bucket >= MAZE_ASSIGNMENT_TIME_BUCKETS)
    {
        return -1;
    }
    return bucket * edge_count + edge;
}

int assignment_time_bucket_for_eta(int eta_ticks)
{
    return std::max(0, std::min(MAZE_ASSIGNMENT_TIME_BUCKETS - 1,
                                eta_ticks / MAZE_ASSIGNMENT_TIME_BUCKET_TICKS));
}

void visit_timed_macro_route_edges(const SharedEnvironment* env,
                                   const MazeTrafficContext& context,
                                   int source_block,
                                   int target_block,
                                   int leg_distance,
                                   int prefix_ticks,
                                   const std::function<void(int, int, int, int)>& visitor)
{
    if (env == nullptr || source_block == target_block)
        return;

    std::vector<int> edges;
    visit_macro_route_edges(context, source_block, target_block,
                            [&](int edge, int) {
                                if (edge >= 0)
                                    edges.push_back(edge);
                            });
    if (edges.empty())
        return;

    const int edge_total = static_cast<int>(edges.size());
    const int route_ticks =
        std::max(edge_total * env->max_counter,
                 std::max(0, leg_distance) * env->max_counter);
    for (int index = 0; index < edge_total; index++)
    {
        const int eta =
            std::max(0, prefix_ticks) +
            route_ticks * (index + 1) /
                std::max(1, edge_total + 1);
        visitor(edges[index], assignment_time_bucket_for_eta(eta),
                index, edge_total);
    }
}

void add_timed_macro_flow_between_blocks(const SharedEnvironment* env,
                                         MazeTrafficContext& context,
                                         int source_block,
                                         int target_block,
                                         int leg_distance,
                                         int prefix_ticks,
                                         bool assigned_flow)
{
    std::vector<int>& timed_flow =
        assigned_flow ? context.macro_assigned_timed_flow :
                        context.macro_active_timed_flow;
    if (timed_flow.empty())
        return;

    visit_timed_macro_route_edges(
        env, context, source_block, target_block, leg_distance, prefix_ticks,
        [&](int edge, int bucket, int, int) {
            const int index = timed_macro_flow_index(context, edge, bucket);
            if (index >= 0 && index < static_cast<int>(timed_flow.size()))
                timed_flow[index]++;
        });
}

void add_pass_load_between_blocks(MazeTrafficContext& context,
                                  int source_block,
                                  int target_block,
                                  bool assigned_flow)
{
    if (source_block == target_block)
        return;

    std::vector<int>& pass_load =
        assigned_flow ? context.assigned_pass_load : context.active_pass_load;
    if (pass_load.empty())
        return;

    int row = block_row_for_id(context, source_block);
    int col = block_col_for_id(context, source_block);
    const int target_row = block_row_for_id(context, target_block);
    const int target_col = block_col_for_id(context, target_block);
    bool prefer_horizontal = std::abs(target_col - col) >= std::abs(target_row - row);

    while (row != target_row || col != target_col)
    {
        int direction = -1;
        if ((prefer_horizontal && col != target_col) || row == target_row)
            direction = target_col > col ? 0 : 2;
        else if (row != target_row)
            direction = target_row > row ? 1 : 3;

        if (direction < 0)
            break;

        if (direction == 0)
            col++;
        else if (direction == 1)
            row++;
        else if (direction == 2)
            col--;
        else
            row--;

        const int block = block_id_for_row_col(context, row, col);
        if (block == target_block)
            break;
        if (block >= 0 && block < static_cast<int>(pass_load.size()))
            pass_load[block]++;

        prefer_horizontal = !prefer_horizontal;
    }
}

void build_macro_edge_structure_pressure(const SharedEnvironment* env,
                                         MazeTrafficContext& context)
{
    const int edge_count = context.block_rows * context.block_cols * 4;
    context.macro_edge_entrance_pressure.assign(edge_count, 0);
    context.macro_edge_bottleneck_pressure.assign(edge_count, 0);
    if (env == nullptr || edge_count <= 0)
        return;

    std::vector<int> crossing_cells(edge_count, 0);
    std::vector<int> narrow_crossings(edge_count, 0);
    std::vector<int> entrance_sum(edge_count, 0);

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;
        const int from_block = block_id_for_location(env, context, loc);
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int direction = 0; direction < 4; direction++)
        {
            const int next = candidates[direction];
            if (!validateMove(loc, next, env))
                continue;
            const int to_block = block_id_for_location(env, context, next);
            if (from_block == to_block)
                continue;
            const int edge = macro_edge_index(context, from_block, direction);
            if (edge < 0 || edge >= edge_count)
                continue;
            crossing_cells[edge]++;
            const int loc_degree =
                loc >= 0 && loc < static_cast<int>(context.degree.size()) ?
                    context.degree[loc] : 0;
            const int next_degree =
                next >= 0 && next < static_cast<int>(context.degree.size()) ?
                    context.degree[next] : 0;
            if (loc_degree <= 2 || next_degree <= 2)
                narrow_crossings[edge]++;
            const int loc_entrance =
                loc >= 0 && loc < static_cast<int>(context.entrance_value.size()) ?
                    context.entrance_value[loc] : 0;
            const int next_entrance =
                next >= 0 && next < static_cast<int>(context.entrance_value.size()) ?
                    context.entrance_value[next] : 0;
            entrance_sum[edge] += loc_entrance + next_entrance;
        }
    }

    for (int edge = 0; edge < edge_count; edge++)
    {
        if (crossing_cells[edge] == 0)
            continue;
        const int narrow_ratio = narrow_crossings[edge] * 100 / crossing_cells[edge];
        const int entrance_avg = entrance_sum[edge] / crossing_cells[edge];
        if (crossing_cells[edge] <= 2)
            context.macro_edge_bottleneck_pressure[edge] += 3;
        else if (crossing_cells[edge] <= 3)
            context.macro_edge_bottleneck_pressure[edge] += 1;
        if (narrow_ratio >= 80)
            context.macro_edge_bottleneck_pressure[edge] += 3;
        else if (narrow_ratio >= 55)
            context.macro_edge_bottleneck_pressure[edge] += 1;
        context.macro_edge_entrance_pressure[edge] = entrance_avg;
        if (entrance_avg >= 10)
            context.macro_edge_bottleneck_pressure[edge] += 1;
    }
}

int next_block_for_macro_edge(const MazeTrafficContext& context, int edge)
{
    const int block = edge / 4;
    const int direction = edge % 4;
    if (direction == 0)
        return block + 1;
    if (direction == 1)
        return block + context.block_cols;
    if (direction == 2)
        return block - 1;
    return block - context.block_cols;
}

int timed_flow_window(const MazeTrafficContext& context,
                      const std::vector<int>& flow,
                      int edge,
                      int bucket,
                      int center_weight,
                      int neighbor_weight)
{
    int value = 0;
    const int center = timed_macro_flow_index(context, edge, bucket);
    if (center >= 0 && center < static_cast<int>(flow.size()))
        value += flow[center] * center_weight;
    for (int neighbor_bucket : {bucket - 1, bucket + 1})
    {
        const int index = timed_macro_flow_index(context, edge, neighbor_bucket);
        if (index >= 0 && index < static_cast<int>(flow.size()))
            value += flow[index] * neighbor_weight;
    }
    return value;
}

int macro_flow_penalty(const MazeTrafficContext& context,
                       int source_block,
                       int target_block)
{
    if (source_block == target_block || context.macro_active_flow.empty())
        return 0;

    int penalty = 0;
    int crossings = 0;
    visit_macro_route_edges(context, source_block, target_block,
                            [&](int edge, int direction) {
                                if (edge < 0 ||
                                    edge >= static_cast<int>(context.macro_active_flow.size()))
                                {
                                    return;
                                }

                                const int from_block = edge / 4;
                                int reverse_block = from_block;
                                if (direction == 0)
                                    reverse_block++;
                                else if (direction == 1)
                                    reverse_block += context.block_cols;
                                else if (direction == 2)
                                    reverse_block--;
                                else
                                    reverse_block -= context.block_cols;

                                const int reverse_edge =
                                    macro_edge_index(context, reverse_block,
                                                     reverse_direction(direction));
                                const int active_same = context.macro_active_flow[edge];
                                const int assigned_same = context.macro_assigned_flow[edge];
                                const int active_opposite =
                                    reverse_edge >= 0 &&
                                    reverse_edge < static_cast<int>(context.macro_active_flow.size()) ?
                                        context.macro_active_flow[reverse_edge] : 0;
                                const int assigned_opposite =
                                    reverse_edge >= 0 &&
                                    reverse_edge < static_cast<int>(context.macro_assigned_flow.size()) ?
                                        context.macro_assigned_flow[reverse_edge] : 0;

                                penalty += active_same * 2;
                                penalty += assigned_same * 5;
                                penalty += active_opposite * 8;
                                penalty += assigned_opposite * 18;
                                crossings++;
                            });

    if (crossings >= 2)
        penalty += crossings * 3;
    return penalty;
}

int timed_assignment_flow_penalty(const SharedEnvironment* env,
                                  const MazeTrafficContext& context,
                                  int source_block,
                                  int target_block,
                                  int leg_distance,
                                  int prefix_ticks)
{
    if (env == nullptr || source_block == target_block ||
        context.macro_assigned_timed_flow.empty())
    {
        return 0;
    }

    const MazeFlowScale scale = flow_scale_for_context(env, context);
    int penalty = 0;
    visit_timed_macro_route_edges(
        env, context, source_block, target_block, leg_distance, prefix_ticks,
        [&](int edge, int bucket, int route_index, int route_edges) {
            const int edge_count = context.block_rows * context.block_cols * 4;
            if (edge < 0 || edge >= edge_count)
                return;

            const int reverse_edge = macro_edge_index(
                context, next_block_for_macro_edge(context, edge),
                reverse_direction(edge % 4));

            const int assigned_same_window = timed_flow_window(
                context, context.macro_assigned_timed_flow, edge, bucket, 4, 2);
            const int active_same_window = timed_flow_window(
                context, context.macro_active_timed_flow, edge, bucket, 1, 0);
            int assigned_opposite_window = 0;
            int active_opposite_window = 0;
            if (reverse_edge >= 0 && reverse_edge < edge_count)
            {
                assigned_opposite_window = timed_flow_window(
                    context, context.macro_assigned_timed_flow,
                    reverse_edge, bucket, 4, 2);
                active_opposite_window = timed_flow_window(
                    context, context.macro_active_timed_flow,
                    reverse_edge, bucket, 2, 1);
            }

            const int normalized_same =
                (assigned_same_window + active_same_window + 3) / 4;
            const int normalized_opposite =
                (assigned_opposite_window + active_opposite_window + 3) / 4;
            const int assigned_opposite = (assigned_opposite_window + 3) / 4;
            const int active_opposite = (active_opposite_window + 3) / 4;

            const int entrance_pressure =
                edge < static_cast<int>(context.macro_edge_entrance_pressure.size()) ?
                    context.macro_edge_entrance_pressure[edge] : 0;
            const int bottleneck_pressure =
                edge < static_cast<int>(context.macro_edge_bottleneck_pressure.size()) ?
                    context.macro_edge_bottleneck_pressure[edge] : 0;
            const bool structural_entrance = entrance_pressure >= 10;
            const bool structural_bottleneck = bottleneck_pressure >= 5;
            const bool route_entrance = route_index <= 1;
            const bool entrance_edge = structural_entrance || (route_entrance && bottleneck_pressure > 0);
            const bool bottleneck_edge = structural_bottleneck || route_edges <= 3;
            const bool same_direction_platoon =
                normalized_same >= normalized_opposite * 2 + 2;

            int local = 0;
            if (normalized_opposite >= scale.opposite_threshold)
            {
                const int conflict = normalized_opposite - scale.opposite_threshold + 1;
                local += conflict * scale.opposite_weight;
                local += active_opposite;
                local += assigned_opposite * 2;
                if (!same_direction_platoon)
                    local += std::min(4, std::max(0, normalized_same - 2));
                if (entrance_edge)
                    local += std::min(4, conflict + entrance_pressure / 8);
                if (bottleneck_edge)
                    local += std::min(3, conflict + bottleneck_pressure / 3);
            }
            else if (normalized_same >= scale.same_threshold + 4 &&
                     entrance_edge && bottleneck_edge)
            {
                const int burst = normalized_same - scale.same_threshold - 3;
                local += std::min(3, burst);
            }

            // Scale by agentCounter: slower agents (higher counter) generate less
            // simultaneous flow contention, so dampen the penalty.
            const int counter = env->max_counter > 0 ? env->max_counter : 10;
            const int counter_dampen = std::max(4, counter * 3 / 2);
            local = local * 10 / counter_dampen;

            penalty += std::min(local, scale.local_cap);
        });

    return std::min(flow_scale_for_context(env, context).total_cap, penalty);
}

int pass_through_bottleneck_penalty(const MazeTrafficContext& context,
                                    int source_block,
                                    int target_block)
{
    if (source_block == target_block || context.active_pass_load.empty())
        return 0;

    int penalty = 0;
    int samples = 0;
    int row = block_row_for_id(context, source_block);
    int col = block_col_for_id(context, source_block);
    const int target_row = block_row_for_id(context, target_block);
    const int target_col = block_col_for_id(context, target_block);
    bool prefer_horizontal = std::abs(target_col - col) >= std::abs(target_row - row);

    while (row != target_row || col != target_col)
    {
        int direction = -1;
        if ((prefer_horizontal && col != target_col) || row == target_row)
            direction = target_col > col ? 0 : 2;
        else if (row != target_row)
            direction = target_row > row ? 1 : 3;

        if (direction < 0)
            break;

        const int current_block = block_id_for_row_col(context, row, col);
        const int edge = macro_edge_index(context, current_block, direction);
        int reverse_edge = -1;
        if (edge >= 0)
        {
            int next_block = current_block;
            if (direction == 0)
                next_block++;
            else if (direction == 1)
                next_block += context.block_cols;
            else if (direction == 2)
                next_block--;
            else
                next_block -= context.block_cols;
            reverse_edge = macro_edge_index(context, next_block,
                                            reverse_direction(direction));
        }

        if (direction == 0)
            col++;
        else if (direction == 1)
            row++;
        else if (direction == 2)
            col--;
        else
            row--;

        const int block = block_id_for_row_col(context, row, col);
        if (block == target_block)
            break;
        if (block < 0 || block >= static_cast<int>(context.active_pass_load.size()))
        {
            prefer_horizontal = !prefer_horizontal;
            continue;
        }

        const int active_pass = context.active_pass_load[block];
        const int assigned_pass =
            block < static_cast<int>(context.assigned_pass_load.size()) ?
                context.assigned_pass_load[block] : 0;
        const int threshold = context.rows >= 32 && context.cols >= 32 ? 4 : 3;
        const int overload = std::max(0, active_pass + assigned_pass - threshold);

        int local = overload * 5 + assigned_pass * 3;
        if (block < static_cast<int>(context.agent_load.size()) &&
            block < static_cast<int>(context.free_cells.size()))
        {
            const int density =
                context.agent_load[block] * 1000 /
                std::max(1, context.free_cells[block]);
            if (density >= 260)
                local += (density - 220) / 28;
        }
        if (block < static_cast<int>(context.entrance_agent_load.size()))
            local += context.entrance_agent_load[block] * 4;

        if (edge >= 0 && edge < static_cast<int>(context.macro_active_flow.size()))
        {
            const int same =
                context.macro_active_flow[edge] + context.macro_assigned_flow[edge];
            const int opposite =
                reverse_edge >= 0 &&
                reverse_edge < static_cast<int>(context.macro_active_flow.size()) ?
                    context.macro_active_flow[reverse_edge] +
                    context.macro_assigned_flow[reverse_edge] : 0;
            local += std::max(0, same - 3) * 2;
            local += opposite * 6;
        }

        penalty += std::min(local, 28);
        samples++;
        prefer_horizontal = !prefer_horizontal;
    }

    if (samples == 0)
        return 0;
    return std::min(85, penalty);
}

int active_goal_agent_count(const SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;

    int active = 0;
    for (int agent = 0;
         agent < env->num_of_agents &&
         agent < static_cast<int>(env->goal_locations.size());
         agent++)
    {
        if (!env->goal_locations[agent].empty())
            active++;
    }
    return active;
}

bool adaptive_flow_stability_active(const SharedEnvironment* env,
                                    const MazeTrafficContext& context)
{
    if (env == nullptr || env->num_of_agents <= 0 ||
        context.active_pass_load.empty())
    {
        return false;
    }

    const int active_agents = active_goal_agent_count(env);
    if (active_agents * 10 < env->num_of_agents * 8)
        return false;

    const int agents = env->num_of_agents;
    const int root_agents = std::max(
        1, static_cast<int>(std::lround(std::sqrt(static_cast<double>(agents)))));
    const int overloaded_pass_threshold = std::max(6, root_agents);
    const int max_pass_threshold =
        overloaded_pass_threshold + std::max(2, agents / 80);
    const int bidirectional_threshold =
        std::max(9, static_cast<int>(std::lround(root_agents * 1.45)));
    const int entrance_threshold =
        std::max(4, static_cast<int>(std::lround(root_agents * 0.75)));

    int overloaded_pass_blocks = 0;
    int max_pass_load = 0;
    const int pass_blocks = std::min(context.active_pass_load.size(),
                                    context.assigned_pass_load.size());
    for (int block = 0; block < pass_blocks; block++)
    {
        const int pass_load =
            context.active_pass_load[block] + context.assigned_pass_load[block];
        max_pass_load = std::max(max_pass_load, pass_load);
        if (pass_load >= overloaded_pass_threshold)
            overloaded_pass_blocks++;
    }

    int max_bidirectional_flow = 0;
    const int edge_count = std::min(context.macro_active_flow.size(),
                                   context.macro_assigned_flow.size());
    for (int edge = 0; edge < edge_count; edge++)
    {
        const int block = edge / 4;
        const int direction = edge % 4;
        int reverse_block = block;
        if (direction == 0)
            reverse_block++;
        else if (direction == 1)
            reverse_block += context.block_cols;
        else if (direction == 2)
            reverse_block--;
        else
            reverse_block -= context.block_cols;

        const int reverse_edge =
            macro_edge_index(context, reverse_block,
                             reverse_direction(direction));
        if (reverse_edge < 0 || reverse_edge >= edge_count)
            continue;

        const int forward =
            context.macro_active_flow[edge] + context.macro_assigned_flow[edge];
        const int backward =
            context.macro_active_flow[reverse_edge] +
            context.macro_assigned_flow[reverse_edge];
        max_bidirectional_flow =
            std::max(max_bidirectional_flow, forward + backward);
    }

    int max_entrance_load = 0;
    for (int load : context.entrance_agent_load)
        max_entrance_load = std::max(max_entrance_load, load);

    return overloaded_pass_blocks >= 3 ||
           max_pass_load >= max_pass_threshold ||
           max_bidirectional_flow >= bidirectional_threshold ||
           max_entrance_load >= entrance_threshold;
}

int adaptive_flow_stability_penalty(const SharedEnvironment* env,
                                    const MazeTrafficContext& context,
                                    int source_block,
                                    int target_block)
{
    if (env == nullptr || source_block == target_block ||
        context.active_pass_load.empty())
    {
        return 0;
    }

    if (!adaptive_flow_stability_active(env, context))
        return 0;

    int penalty = 0;
    int row = block_row_for_id(context, source_block);
    int col = block_col_for_id(context, source_block);
    const int target_row = block_row_for_id(context, target_block);
    const int target_col = block_col_for_id(context, target_block);
    bool prefer_horizontal = std::abs(target_col - col) >= std::abs(target_row - row);

    while (row != target_row || col != target_col)
    {
        int direction = -1;
        if ((prefer_horizontal && col != target_col) || row == target_row)
            direction = target_col > col ? 0 : 2;
        else if (row != target_row)
            direction = target_row > row ? 1 : 3;

        if (direction < 0)
            break;

        const int current_block = block_id_for_row_col(context, row, col);
        const int edge = macro_edge_index(context, current_block, direction);
        int reverse_edge = -1;
        if (edge >= 0)
        {
            int next_block = current_block;
            if (direction == 0)
                next_block++;
            else if (direction == 1)
                next_block += context.block_cols;
            else if (direction == 2)
                next_block--;
            else
                next_block -= context.block_cols;
            reverse_edge = macro_edge_index(context, next_block,
                                            reverse_direction(direction));
        }

        if (direction == 0)
            col++;
        else if (direction == 1)
            row++;
        else if (direction == 2)
            col--;
        else
            row--;

        const int block = block_id_for_row_col(context, row, col);
        if (block == target_block)
            break;
        if (block < 0 || block >= static_cast<int>(context.active_pass_load.size()))
        {
            prefer_horizontal = !prefer_horizontal;
            continue;
        }

        const int active_pass = context.active_pass_load[block];
        const int assigned_pass =
            block < static_cast<int>(context.assigned_pass_load.size()) ?
                context.assigned_pass_load[block] : 0;
        const int pass_load = active_pass + assigned_pass;

        int local = 0;
        const int local_pass_threshold =
            env->num_of_agents <= 35 ? 9 :
            (env->num_of_agents <= 65 ? 8 :
             (env->num_of_agents <= 100 ? 10 : 12));
        const int assigned_pass_threshold =
            env->num_of_agents <= 35 ? 6 :
            (env->num_of_agents <= 65 ? 5 :
             (env->num_of_agents <= 100 ? 7 : 9));
        if (pass_load >= local_pass_threshold)
            local += (pass_load - local_pass_threshold + 1) * 6;
        if (assigned_pass >= assigned_pass_threshold)
            local += (assigned_pass - assigned_pass_threshold + 1) * 4;

        if (edge >= 0 && edge < static_cast<int>(context.macro_active_flow.size()))
        {
            const int same_flow =
                context.macro_active_flow[edge] + context.macro_assigned_flow[edge];
            const int opposite_flow =
                reverse_edge >= 0 &&
                reverse_edge < static_cast<int>(context.macro_active_flow.size()) ?
                    context.macro_active_flow[reverse_edge] +
                    context.macro_assigned_flow[reverse_edge] : 0;

            if (same_flow + opposite_flow >= 9)
                local += std::max(0, same_flow + opposite_flow - 8) * 3;
            local += opposite_flow * 4;
        }

        if (block < static_cast<int>(context.entrance_agent_load.size()) &&
            context.entrance_agent_load[block] >= 4)
        {
            local += (context.entrance_agent_load[block] - 3) * 5;
        }

        penalty += std::min(local, 18);
        prefer_horizontal = !prefer_horizontal;
    }

    return std::min(36, penalty);
}

int degree_at(const MazeTrafficContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.degree.size()))
        return 0;
    return context.degree[location];
}

int corridor_for_location(const MazeTrafficContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.corridor_id.size()))
        return -1;
    return context.corridor_id[location];
}

int corridor_shadow_near_location(const MazeTrafficContext& context,
                                  const SharedEnvironment* env,
                                  int location)
{
    if (env == nullptr || location < 0 ||
        location >= static_cast<int>(env->map.size()) ||
        env->map[location] != 0)
    {
        return 0;
    }

    int best = 0;
    const int corridor = corridor_for_location(context, location);
    if (corridor >= 0 &&
        corridor < static_cast<int>(context.corridor_shadow_price.size()))
    {
        best = std::max(best, context.corridor_shadow_price[corridor]);
    }

    const int candidates[4] = {location + 1, location + env->cols,
                               location - 1, location - env->cols};
    for (int next : candidates)
    {
        if (!validateMove(location, next, env))
            continue;
        const int next_corridor = corridor_for_location(context, next);
        if (next_corridor >= 0 &&
            next_corridor < static_cast<int>(context.corridor_shadow_price.size()))
        {
            best = std::max(best, context.corridor_shadow_price[next_corridor]);
        }
    }

    return best;
}

int corridor_shadow_price(const MazeTrafficContext& context, int corridor)
{
    if (corridor < 0 ||
        corridor >= static_cast<int>(context.corridor_shadow_price.size()))
    {
        return 0;
    }
    return context.corridor_shadow_price[corridor];
}

int corridor_pressure_penalty(const MazeTrafficContext& context,
                              int agent_corridor,
                              int target_corridor)
{
    if (target_corridor < 0 ||
        target_corridor >= static_cast<int>(context.corridor_size.size()))
    {
        return 0;
    }

    const int size = std::max(1, context.corridor_size[target_corridor]);
    const int active = context.corridor_active_goal_load[target_corridor];
    const int assigned = context.corridor_assigned_goal_load[target_corridor];
    const int resident = context.corridor_agent_load[target_corridor];

    int penalty = active + assigned * 2;
    penalty += resident / size;
    if (size <= 4)
        penalty += assigned * 2;
    penalty += corridor_shadow_price(context, target_corridor);
    if (agent_corridor == target_corridor)
        penalty -= std::min(10, penalty / 4);
    return penalty;
}

void build_macro_edge_shadow_price(const SharedEnvironment* env,
                                   MazeTrafficContext& context)
{
    const int edge_count = context.block_rows * context.block_cols * 4;
    context.macro_edge_shadow_price.assign(edge_count, 0);
    if (env == nullptr || edge_count <= 0)
        return;

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;

        const int from_block = block_id_for_location(env, context, loc);
        const int loc_shadow = corridor_shadow_near_location(context, env, loc);
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int direction = 0; direction < 4; direction++)
        {
            const int next = candidates[direction];
            if (!validateMove(loc, next, env))
                continue;
            const int to_block = block_id_for_location(env, context, next);
            if (from_block == to_block)
                continue;

            const int edge = macro_edge_index(context, from_block, direction);
            if (edge < 0 || edge >= edge_count)
                continue;

            const int next_shadow = corridor_shadow_near_location(context, env, next);
            context.macro_edge_shadow_price[edge] = std::max(
                context.macro_edge_shadow_price[edge],
                std::max(loc_shadow, next_shadow));
        }
    }
}

int macro_route_shadow_penalty(const MazeTrafficContext& context,
                               int source_block,
                               int target_block)
{
    if (source_block == target_block || context.macro_edge_shadow_price.empty())
        return 0;

    int penalty = 0;
    int crossings = 0;
    visit_macro_route_edges(context, source_block, target_block,
                            [&](int edge, int) {
                                if (edge < 0 ||
                                    edge >= static_cast<int>(context.macro_edge_shadow_price.size()))
                                {
                                    return;
                                }
                                penalty += context.macro_edge_shadow_price[edge];
                                crossings++;
                            });

    if (crossings == 0)
        return 0;
    return std::min(100, penalty / std::max(2, crossings + 1));
}

int next_task_location(const SharedEnvironment* env, int task_id)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.locations.empty())
        return -1;
    const Task& task = task_it->second;
    const int index = std::max(0, std::min(task.idx_next_loc,
                                           static_cast<int>(task.locations.size()) - 1));
    return task.locations[index];
}

int next_task_location_at_offset(const SharedEnvironment* env, int task_id, int offset)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.locations.empty())
        return -1;
    const Task& task = task_it->second;
    const int index = task.idx_next_loc + offset;
    if (index < 0 || index >= static_cast<int>(task.locations.size()))
        return -1;
    return task.locations[index];
}

int block_goal_pressure(const MazeTrafficContext& context, int block)
{
    if (block < 0 || block >= static_cast<int>(context.active_goal_load.size()) ||
        block >= static_cast<int>(context.assigned_goal_load.size()))
    {
        return 0;
    }
    return context.active_goal_load[block] * 8 +
           context.assigned_goal_load[block] * 20;
}

int block_density_penalty(const MazeTrafficContext& context, int block)
{
    if (block < 0 || block >= static_cast<int>(context.agent_load.size()) ||
        block >= static_cast<int>(context.free_cells.size()))
    {
        return 0;
    }
    const int free_cells = std::max(1, context.free_cells[block]);
    return (context.agent_load[block] * 1000 / free_cells) / 40;
}

int target_geometry_penalty(const MazeTrafficContext& context,
                            int target,
                            int assigned_goals)
{
    const int degree = degree_at(context, target);
    if (degree <= 1)
        return 35 + assigned_goals * 25;
    if (degree == 2)
        return 10 + assigned_goals * 8;
    return 0;
}

int bounded_task_age(const SharedEnvironment* env, int task_id)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end() || task_it->second.t_revealed < 0)
        return 0;
    return std::max(0, std::min(1000, safe_time(env) - task_it->second.t_revealed));
}

std::vector<int> compute_obstacle_clearance(const SharedEnvironment* env)
{
    const int num_cells = env->rows * env->cols;
    const int kInf = 1000000000;
    std::vector<int> clearance(num_cells, kInf);
    std::queue<int> q;

    for (int loc = 0; loc < num_cells; loc++)
    {
        if (loc >= static_cast<int>(env->map.size()) || env->map[loc] != 0)
        {
            clearance[loc] = 0;
            q.push(loc);
        }
    }

    while (!q.empty())
    {
        const int loc = q.front();
        q.pop();
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (next < 0 || next >= num_cells)
                continue;
            const int loc_row = loc / env->cols;
            const int loc_col = loc % env->cols;
            const int next_row = next / env->cols;
            const int next_col = next % env->cols;
            if (std::abs(loc_row - next_row) + std::abs(loc_col - next_col) != 1)
                continue;
            if (clearance[loc] != 0 && !validateMove(loc, next, env))
                continue;
            if (clearance[next] <= clearance[loc] + 1)
                continue;
            clearance[next] = clearance[loc] + 1;
            q.push(next);
        }
    }
    return clearance;
}

MazeSpineData build_spine_data(const SharedEnvironment* env)
{
    MazeSpineData data;
    if (env == nullptr || env->rows <= 0 || env->cols <= 0)
        return data;

    const long long fingerprint = map_fingerprint(env);
    if (cached_spine.rows == env->rows &&
        cached_spine.cols == env->cols &&
        cached_spine.fingerprint == fingerprint &&
        static_cast<int>(cached_spine.projection.size()) == env->rows * env->cols)
    {
        return cached_spine;
    }

    data.rows = env->rows;
    data.cols = env->cols;
    data.fingerprint = fingerprint;
    const int num_cells = env->rows * env->cols;
    data.projection.assign(num_cells, -1);
    data.distance.assign(num_cells, 1000000000);

    std::vector<int> clearance = compute_obstacle_clearance(env);
    int min_col = env->cols;
    int max_col = -1;
    for (int loc = 0; loc < num_cells && loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;
        const int col = loc % env->cols;
        min_col = std::min(min_col, col);
        max_col = std::max(max_col, col);
    }
    if (min_col > max_col)
    {
        cached_spine = data;
        return data;
    }

    std::vector<int> best_clearance(num_cells, -1);
    std::vector<int> best_distance(num_cells, 1000000000);
    std::vector<int> parent(num_cells, -1);
    using QueueNode = std::tuple<int, int, int>; // clearance, -distance, location
    std::priority_queue<QueueNode> open;

    for (int loc = 0; loc < num_cells && loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] == 0 && loc % env->cols == min_col)
        {
            best_clearance[loc] = clearance[loc];
            best_distance[loc] = 0;
            open.emplace(best_clearance[loc], 0, loc);
        }
    }

    int target = -1;
    while (!open.empty())
    {
        const auto [path_clearance, negative_distance, loc] = open.top();
        open.pop();
        const int distance = -negative_distance;
        if (path_clearance != best_clearance[loc] || distance != best_distance[loc])
            continue;
        if (loc % env->cols == max_col)
        {
            target = loc;
            break;
        }

        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (next < 0 || next >= num_cells ||
                next >= static_cast<int>(env->map.size()) || env->map[next] != 0 ||
                !validateMove(loc, next, env))
            {
                continue;
            }
            const int next_clearance = std::min(path_clearance, clearance[next]);
            const int next_distance = distance + 1;
            if (next_clearance > best_clearance[next] ||
                (next_clearance == best_clearance[next] &&
                 next_distance < best_distance[next]))
            {
                best_clearance[next] = next_clearance;
                best_distance[next] = next_distance;
                parent[next] = loc;
                open.emplace(next_clearance, -next_distance, next);
            }
        }
    }

    if (target >= 0)
    {
        for (int loc = target; loc != -1; loc = parent[loc])
            data.path.push_back(loc);
        std::reverse(data.path.begin(), data.path.end());
    }

    std::queue<int> q;
    for (int index = 0; index < static_cast<int>(data.path.size()); index++)
    {
        const int loc = data.path[index];
        if (loc < 0 || loc >= num_cells)
            continue;
        if (data.distance[loc] == 0)
            continue;
        data.distance[loc] = 0;
        data.projection[loc] = index;
        q.push(loc);
    }

    while (!q.empty())
    {
        const int loc = q.front();
        q.pop();
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (next < 0 || next >= num_cells ||
                next >= static_cast<int>(env->map.size()) || env->map[next] != 0 ||
                !validateMove(loc, next, env))
            {
                continue;
            }
            if (data.distance[next] <= data.distance[loc] + 1)
                continue;
            data.distance[next] = data.distance[loc] + 1;
            data.projection[next] = data.projection[loc];
            q.push(next);
        }
    }

    cached_spine = data;
    return data;
}

int spine_bin_for_location(const MazeTrafficContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.spine_projection.size()))
        return -1;
    return context.spine_projection[location];
}

void add_spine_flow(MazeTrafficContext& context,
                    int source_location,
                    int target_location,
                    bool assigned_flow)
{
    const int source = spine_bin_for_location(context, source_location);
    const int target = spine_bin_for_location(context, target_location);
    if (source < 0 || target < 0 || source == target)
        return;

    std::vector<int>& flow = source < target ?
        (assigned_flow ? context.spine_assigned_forward_flow :
                         context.spine_active_forward_flow) :
        (assigned_flow ? context.spine_assigned_backward_flow :
                         context.spine_active_backward_flow);

    const int begin = std::min(source, target);
    const int end = std::max(source, target);
    for (int bin = begin; bin <= end && bin < static_cast<int>(flow.size()); bin++)
        flow[bin]++;
}

int spine_interval_penalty(const MazeTrafficContext& context,
                           int source_location,
                           int target_location)
{
    const int source = spine_bin_for_location(context, source_location);
    const int target = spine_bin_for_location(context, target_location);
    if (source < 0 || target < 0)
        return 0;

    const bool forward = source <= target;
    const int middle = (source + target) / 2;
    const int sample_bins[3] = {source, middle, target};
    int pressure = 0;
    int samples = 0;
    for (int sample = 0; sample < 3; sample++)
    {
        const int bin = sample_bins[sample];
        if (bin < 0 || bin >= static_cast<int>(context.spine_agent_load.size()))
            continue;
        pressure += context.spine_agent_load[bin] * 2;
        pressure += context.spine_active_goal_load[bin] * 8;
        pressure += context.spine_assigned_goal_load[bin] * 18;
        pressure += forward ? context.spine_active_backward_flow[bin] * 7 :
                              context.spine_active_forward_flow[bin] * 7;
        pressure += forward ? context.spine_assigned_backward_flow[bin] * 16 :
                              context.spine_assigned_forward_flow[bin] * 16;
        pressure += forward ? context.spine_assigned_forward_flow[bin] * 3 :
                              context.spine_assigned_backward_flow[bin] * 3;
        samples++;
    }
    if (samples == 0)
        return 0;
    return pressure / std::max(2, samples);
}

int spine_goal_penalty(const MazeTrafficContext& context, int location)
{
    const int bin = spine_bin_for_location(context, location);
    if (bin < 0 || bin >= static_cast<int>(context.spine_agent_load.size()))
        return 0;

    int penalty = context.spine_agent_load[bin] * 2;
    penalty += context.spine_active_goal_load[bin] * 8;
    penalty += context.spine_assigned_goal_load[bin] * 20;
    if (location >= 0 && location < static_cast<int>(context.spine_distance.size()) &&
        context.spine_distance[location] <= 2)
    {
        penalty += context.spine_assigned_goal_load[bin] * 10;
    }
    return penalty;
}

int empty_travel_bottleneck_penalty(const SharedEnvironment* env,
                                    const MazeTrafficContext& context,
                                    int agent_location,
                                    int target_location,
                                    int first_leg_distance)
{
    if (env == nullptr || agent_location < 0 || target_location < 0)
        return 0;

    int penalty = spine_interval_penalty(context, agent_location, target_location);

    const int agent_corridor = corridor_for_location(context, agent_location);
    const int target_corridor = corridor_for_location(context, target_location);
    if (agent_corridor >= 0 && agent_corridor == target_corridor)
    {
        penalty -= 8;
        if (first_leg_distance <= 8)
            penalty -= 8;
    }
    else if (target_corridor >= 0 &&
             target_corridor < static_cast<int>(context.corridor_agent_load.size()))
    {
        const int size = std::max(1, context.corridor_size[target_corridor]);
        const int load = context.corridor_agent_load[target_corridor] +
                         context.corridor_active_goal_load[target_corridor] +
                         context.corridor_assigned_goal_load[target_corridor];
        if (size <= 5)
            penalty += load * 2;
    }

    const int target_degree = degree_at(context, target_location);
    if (target_degree <= 2 && first_leg_distance > 12)
        penalty += 8;

    return penalty;
}

int block_zone_pressure(const MazeTrafficContext& context, int block)
{
    if (block < 0 ||
        block >= static_cast<int>(context.free_cells.size()) ||
        block >= static_cast<int>(context.agent_load.size()))
    {
        return 0;
    }

    const int free_cells = std::max(1, context.free_cells[block]);
    int pressure = context.agent_load[block] * 100 / free_cells;
    if (block < static_cast<int>(context.idle_agent_load.size()))
        pressure += context.idle_agent_load[block] * 5;
    if (block < static_cast<int>(context.entrance_agent_load.size()))
        pressure += context.entrance_agent_load[block] * 16;
    if (block < static_cast<int>(context.active_goal_load.size()))
        pressure += context.active_goal_load[block] * 8;
    if (block < static_cast<int>(context.assigned_goal_load.size()))
        pressure += context.assigned_goal_load[block] * 14;
    return pressure;
}

int total_free_cells(const MazeTrafficContext& context)
{
    int total = 0;
    for (int cells : context.free_cells)
        total += cells;
    return std::max(1, total);
}

int total_idle_agents(const MazeTrafficContext& context)
{
    int total = 0;
    for (int count : context.idle_agent_load)
        total += count;
    return total;
}

int expected_idle_agents_for_block(const MazeTrafficContext& context,
                                   int block,
                                   int total_free,
                                   int total_idle)
{
    if (block < 0 || block >= static_cast<int>(context.free_cells.size()) ||
        total_idle <= 0)
    {
        return 0;
    }
    return (total_idle * context.free_cells[block] + total_free - 1) / total_free;
}

int zone_entry_penalty(const SharedEnvironment* env,
                       const MazeTrafficContext& context,
                       int source_block,
                       int target_block)
{
    if (env == nullptr || source_block < 0 || target_block < 0 ||
        target_block >= static_cast<int>(context.free_cells.size()))
    {
        return 0;
    }

    const int pressure = block_zone_pressure(context, target_block);
    int penalty = pressure / 5;
    if (source_block != target_block)
        penalty += pressure / 3;
    else
        penalty -= std::min(10, pressure / 12);

    if (target_block < static_cast<int>(context.entrance_agent_load.size()))
        penalty += context.entrance_agent_load[target_block] * 10;
    return penalty;
}

int entrance_value_at(const MazeTrafficContext& context, int location)
{
    if (location < 0 || location >= static_cast<int>(context.entrance_value.size()))
        return 0;
    return context.entrance_value[location];
}

} // namespace

MazeTrafficContext build_maze_traffic_context(
    const SharedEnvironment* env,
    const std::vector<State>& states)
{
    MazeTrafficContext context;
    if (env == nullptr || env->rows <= 0 || env->cols <= 0)
        return context;

    context.initialized = true;
    context.rows = env->rows;
    context.cols = env->cols;
    context.block_size = std::max(4, std::min(8, env->rows / 4));
    context.block_rows = std::max(1, (env->rows + context.block_size - 1) /
                                      context.block_size);
    context.block_cols = std::max(1, (env->cols + context.block_size - 1) /
                                      context.block_size);
    const int num_blocks = context.block_rows * context.block_cols;
    const int num_cells = env->rows * env->cols;

    context.degree.assign(num_cells, 0);
    context.entrance_value.assign(num_cells, 0);
    context.free_cells.assign(num_blocks, 0);
    context.agent_load.assign(num_blocks, 0);
    context.idle_agent_load.assign(num_blocks, 0);
    context.entrance_agent_load.assign(num_blocks, 0);
    context.entrance_cell_count.assign(num_blocks, 0);
    context.active_goal_load.assign(num_blocks, 0);
    context.assigned_goal_load.assign(num_blocks, 0);
    context.active_pass_load.assign(num_blocks, 0);
    context.assigned_pass_load.assign(num_blocks, 0);
    context.macro_active_flow.assign(num_blocks * 4, 0);
    context.macro_assigned_flow.assign(num_blocks * 4, 0);
    context.macro_active_timed_flow.assign(
        num_blocks * 4 * MAZE_ASSIGNMENT_TIME_BUCKETS, 0);
    context.macro_assigned_timed_flow.assign(
        num_blocks * 4 * MAZE_ASSIGNMENT_TIME_BUCKETS, 0);
    context.macro_edge_entrance_pressure.assign(num_blocks * 4, 0);
    context.macro_edge_bottleneck_pressure.assign(num_blocks * 4, 0);
    context.macro_edge_shadow_price.assign(num_blocks * 4, 0);
    context.corridor_id.assign(num_cells, -1);

    const MazeSpineData spine_data = build_spine_data(env);
    context.spine_path = spine_data.path;
    context.spine_projection = spine_data.projection;
    context.spine_distance = spine_data.distance;
    const int spine_bins = static_cast<int>(context.spine_path.size());
    context.spine_agent_load.assign(spine_bins, 0);
    context.spine_active_goal_load.assign(spine_bins, 0);
    context.spine_assigned_goal_load.assign(spine_bins, 0);
    context.spine_active_forward_flow.assign(spine_bins, 0);
    context.spine_active_backward_flow.assign(spine_bins, 0);
    context.spine_assigned_forward_flow.assign(spine_bins, 0);
    context.spine_assigned_backward_flow.assign(spine_bins, 0);

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;
        context.free_cells[block_id_for_location(env, context, loc)]++;

        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (validateMove(loc, next, env))
                context.degree[loc]++;
        }
    }

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;

        bool touches_narrow = false;
        bool touches_open = false;
        const int candidates[4] = {loc + 1, loc + env->cols, loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (!validateMove(loc, next, env))
                continue;
            const int next_degree = degree_at(context, next);
            touches_narrow = touches_narrow || next_degree <= 2;
            touches_open = touches_open || next_degree >= 3;
        }

        const int degree = degree_at(context, loc);
        if ((degree <= 2 && touches_open) || (degree >= 3 && touches_narrow))
        {
            context.entrance_value[loc] = degree <= 2 ? 12 : 7;
            const int block = block_id_for_location(env, context, loc);
            if (block >= 0 && block < num_blocks)
                context.entrance_cell_count[block]++;
        }
    }

    build_macro_edge_structure_pressure(env, context);

    for (int agent = 0;
         agent < env->num_of_agents && agent < static_cast<int>(states.size());
         agent++)
    {
        const int loc = states[agent].location;
        const int block = block_id_for_location(env, context, loc);
        if (block >= 0 && block < num_blocks)
            context.agent_load[block]++;
        const bool active_agent =
            agent < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[agent].empty();
        if (block >= 0 && block < num_blocks && !active_agent)
            context.idle_agent_load[block]++;
        if (block >= 0 && block < num_blocks && entrance_value_at(context, loc) > 0)
            context.entrance_agent_load[block]++;
        const int spine_bin = spine_bin_for_location(context, loc);
        if (spine_bin >= 0 && spine_bin < spine_bins)
            context.spine_agent_load[spine_bin]++;

        if (active_agent)
        {
            const int agent_block = block_id_for_location(env, context, loc);
            const int goal_block =
                block_id_for_location(env, context, env->goal_locations[agent].front().first);
            if (goal_block >= 0 && goal_block < num_blocks)
            {
                context.active_goal_load[goal_block]++;
                add_macro_flow_between_blocks(context, agent_block, goal_block, false);
                add_pass_load_between_blocks(context, agent_block, goal_block, false);
                add_timed_macro_flow_between_blocks(
                    env, context, agent_block, goal_block,
                    manhattanDistance(loc, env->goal_locations[agent].front().first, env),
                    0, false);
            }
            const int goal_location = env->goal_locations[agent].front().first;
            const int goal_spine_bin = spine_bin_for_location(context, goal_location);
            if (goal_spine_bin >= 0 && goal_spine_bin < spine_bins)
                context.spine_active_goal_load[goal_spine_bin]++;
            add_spine_flow(context, loc, goal_location, false);
        }
    }

    std::queue<int> queue;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0 || degree_at(context, loc) > 2 ||
            context.corridor_id[loc] != -1)
        {
            continue;
        }

        const int corridor = static_cast<int>(context.corridor_size.size());
        context.corridor_size.push_back(0);
        context.corridor_id[loc] = corridor;
        queue.push(loc);

        while (!queue.empty())
        {
            const int current = queue.front();
            queue.pop();
            context.corridor_size[corridor]++;

            const int row = current / env->cols;
            const int col = current % env->cols;
            const int candidates[4] = {current + 1, current + env->cols,
                                       current - 1, current - env->cols};
            for (int next : candidates)
            {
                if (next < 0 || next >= static_cast<int>(env->map.size()) ||
                    env->map[next] != 0 || degree_at(context, next) > 2 ||
                    context.corridor_id[next] != -1)
                {
                    continue;
                }
                const int next_row = next / env->cols;
                const int next_col = next % env->cols;
                if (std::abs(next_row - row) + std::abs(next_col - col) != 1)
                    continue;
                context.corridor_id[next] = corridor;
                queue.push(next);
            }
        }
    }

    const int corridor_count = static_cast<int>(context.corridor_size.size());
    context.corridor_agent_load.assign(corridor_count, 0);
    context.corridor_active_goal_load.assign(corridor_count, 0);
    context.corridor_assigned_goal_load.assign(corridor_count, 0);
    context.corridor_phase_dir.assign(corridor_count, -1);
    context.corridor_shadow_price.assign(corridor_count, 0);
    for (int agent = 0;
         agent < env->num_of_agents && agent < static_cast<int>(states.size());
         agent++)
    {
        const int agent_corridor =
            corridor_for_location(context, states[agent].location);
        if (agent_corridor >= 0)
            context.corridor_agent_load[agent_corridor]++;

        if (agent < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[agent].empty())
        {
            const int goal_corridor = corridor_for_location(
                context, env->goal_locations[agent].front().first);
            if (goal_corridor >= 0)
                context.corridor_active_goal_load[goal_corridor]++;
        }
    }

    apply_maze_corridor_control_snapshot(context);
    build_macro_edge_shadow_price(env, context);

    return context;
}

int maze_task_score(const SharedEnvironment* env,
                    const MazeTrafficContext& context,
                    int agent,
                    int task_id,
                    int first_leg_distance,
                    int total_task_distance,
                    int prefix_ticks)
{
    if (env == nullptr || agent < 0 ||
        agent >= static_cast<int>(env->curr_states.size()))
    {
        return MAX_TIMESTEP;
    }

    const int first_target = next_task_location_at_offset(env, task_id, 0);
    if (first_target < 0)
        return MAX_TIMESTEP;
    const int second_target = next_task_location_at_offset(env, task_id, 1);

    const int target_block = block_id_for_location(env, context, first_target);
    const int agent_block =
        block_id_for_location(env, context, env->curr_states[agent].location);
    const int target_corridor = corridor_for_location(context, first_target);
    const int agent_corridor =
        corridor_for_location(context, env->curr_states[agent].location);
    const int free_cells = target_block >= 0 &&
                           target_block < static_cast<int>(context.free_cells.size()) ?
                               std::max(1, context.free_cells[target_block]) : 1;
    const int agent_load = target_block >= 0 &&
                           target_block < static_cast<int>(context.agent_load.size()) ?
                               context.agent_load[target_block] : 0;
    const int active_goals = target_block >= 0 &&
                             target_block < static_cast<int>(context.active_goal_load.size()) ?
                                 context.active_goal_load[target_block] : 0;
    const int assigned_goals = target_block >= 0 &&
                               target_block < static_cast<int>(context.assigned_goal_load.size()) ?
                                   context.assigned_goal_load[target_block] : 0;

    const int remaining_task_distance =
        std::max(0, total_task_distance - std::max(0, first_leg_distance));

    // Congestion scaling factor: slower agents (higher counter) mean less
    // simultaneous contention, so congestion penalties are dampened.
    // counter=3 → scale=100% (fast agents, full congestion sensitivity)
    // counter=10 → scale≈55% (slow agents, dampened congestion sensitivity)
    const int counter = env->max_counter > 0 ? env->max_counter : 10;
    const int cong_scale_pct = std::max(50, 100 - (counter - 3) * 5);  // counter=10 → 65%
    const int cong_denom = 100;
    auto cong = [&](int value) { return value * cong_scale_pct / cong_denom; };

    int score = 0;
    // Maze tasks commonly have two errands. Optimising only the first errand
    // creates many attractive partial completions that later cross bottlenecks.
    // Weight the whole chain so scheduling optimises completed tasks, not just
    // first-waypoint arrivals.
    score += std::max(0, first_leg_distance) * 5;
    score += remaining_task_distance * 6;
    score += std::max(0, prefix_ticks) * 2;

    const int task_age = bounded_task_age(env, task_id);
    const int density_per_mille = agent_load * 1000 / free_cells;
    int first_congestion = 0;
    first_congestion += density_per_mille / 25;
    first_congestion += active_goals * 12;
    first_congestion += assigned_goals * 30;
    first_congestion += corridor_pressure_penalty(context, agent_corridor, target_corridor);
    first_congestion += macro_route_shadow_penalty(context, agent_block, target_block);
    first_congestion += macro_flow_penalty(context, agent_block, target_block);
    first_congestion += timed_assignment_flow_penalty(
        env, context, agent_block, target_block,
        first_leg_distance, prefix_ticks);
    first_congestion += pass_through_bottleneck_penalty(
        context, agent_block, target_block);
    first_congestion += zone_entry_penalty(env, context, agent_block, target_block);
    first_congestion += empty_travel_bottleneck_penalty(
        env, context, env->curr_states[agent].location,
        first_target, first_leg_distance);
    first_congestion += spine_goal_penalty(context, first_target);
    first_congestion += target_geometry_penalty(context, first_target, assigned_goals);
    const int first_congestion_cap = cong(env->num_of_agents >= 45 ? 170 : 140);
    score += std::min(cong(first_congestion), first_congestion_cap);
    score += cong(adaptive_flow_stability_penalty(
        env, context, agent_block, target_block));

    if (second_target >= 0)
    {
        const int second_block = block_id_for_location(env, context, second_target);
        const int second_corridor = corridor_for_location(context, second_target);
        const int second_assigned =
            second_block >= 0 &&
            second_block < static_cast<int>(context.assigned_goal_load.size()) ?
                context.assigned_goal_load[second_block] : 0;

        int second_congestion = 0;
        second_congestion += block_density_penalty(context, second_block) / 2;
        second_congestion += block_goal_pressure(context, second_block);
        second_congestion += corridor_pressure_penalty(context, target_corridor, second_corridor) / 2;
        second_congestion += macro_route_shadow_penalty(context, target_block, second_block) / 2;
        second_congestion += macro_flow_penalty(context, target_block, second_block) * 2;
        second_congestion += timed_assignment_flow_penalty(
            env, context, target_block, second_block,
            std::max(0, remaining_task_distance),
            prefix_ticks + std::max(0, first_leg_distance) * env->max_counter) / 2;
        second_congestion += pass_through_bottleneck_penalty(
            context, target_block, second_block);
        second_congestion += zone_entry_penalty(env, context, target_block, second_block);
        second_congestion += spine_interval_penalty(context, first_target, second_target);
        second_congestion += spine_goal_penalty(context, second_target) / 2;
        second_congestion += target_geometry_penalty(context, second_target, second_assigned) / 2;

        if (second_block == target_block)
            second_congestion += assigned_goals * 12;
        if (second_corridor >= 0 && second_corridor == target_corridor)
            second_congestion += second_assigned * 10;
        const int second_congestion_cap = cong(env->num_of_agents >= 45 ? 130 : 105);
        score += std::min(cong(second_congestion), second_congestion_cap);
        score += cong(adaptive_flow_stability_penalty(
            env, context, target_block, second_block) / 2);
    }

    const int agent_degree =
        degree_at(context, env->curr_states[agent].location);

    if (target_block != agent_block)
        score += active_goals * 4;

    if (agent_degree <= 2 && first_leg_distance <= 8)
        score -= 12;

    const int task_age_divisor = env->num_of_agents >= 45 ? 9 : 12;
    score -= task_age / task_age_divisor;

    // SUO-inspired path diversification: add a tiny per-agent perturbation
    // so different agents prefer different tasks. This naturally spreads
    // agents across the map instead of everyone converging on the same
    // "optimal" tasks. Perturbation is <2% of typical scores (~5-20 out of ~500+).
    score += (agent * 7727 + task_id * 131) % 13;

    return score;
}

void record_maze_task_assignment(const SharedEnvironment* env,
                                 int agent,
                                 int task_id,
                                 MazeTrafficContext& context)
{
    const int first_target = next_task_location_at_offset(env, task_id, 0);
    if (first_target < 0)
        return;
    const int agent_loc =
        agent >= 0 && agent < static_cast<int>(env->curr_states.size()) ?
            env->curr_states[agent].location : -1;
    const int agent_block = block_id_for_location(env, context, agent_loc);
    const int block = block_id_for_location(env, context, first_target);
    if (block >= 0 && block < static_cast<int>(context.assigned_goal_load.size()))
        context.assigned_goal_load[block]++;
    add_macro_flow_between_blocks(context, agent_block, block, true);
    add_pass_load_between_blocks(context, agent_block, block, true);
    add_spine_flow(context, agent_loc, first_target, true);
    const int first_leg_distance =
        agent_loc >= 0 ? manhattanDistance(agent_loc, first_target, env) : 0;
    add_timed_macro_flow_between_blocks(
        env, context, agent_block, block, first_leg_distance, 0, true);

    const int first_spine_bin = spine_bin_for_location(context, first_target);
    if (first_spine_bin >= 0 &&
        first_spine_bin < static_cast<int>(context.spine_assigned_goal_load.size()))
    {
        context.spine_assigned_goal_load[first_spine_bin]++;
    }

    const int corridor = corridor_for_location(context, first_target);
    if (corridor >= 0 &&
        corridor < static_cast<int>(context.corridor_assigned_goal_load.size()))
    {
        context.corridor_assigned_goal_load[corridor]++;
    }

    const int second_target = next_task_location_at_offset(env, task_id, 1);
    if (second_target < 0)
        return;

    const int second_block = block_id_for_location(env, context, second_target);
    if (second_block >= 0 &&
        second_block < static_cast<int>(context.assigned_goal_load.size()))
    {
        context.assigned_goal_load[second_block]++;
    }
    add_macro_flow_between_blocks(context, block, second_block, true);
    add_pass_load_between_blocks(context, block, second_block, true);
    add_spine_flow(context, first_target, second_target, true);
    const int second_leg_distance =
        manhattanDistance(first_target, second_target, env);
    add_timed_macro_flow_between_blocks(
        env, context, block, second_block, second_leg_distance,
        first_leg_distance * env->max_counter, true);

    const int second_spine_bin = spine_bin_for_location(context, second_target);
    if (second_spine_bin >= 0 &&
        second_spine_bin < static_cast<int>(context.spine_assigned_goal_load.size()))
    {
        context.spine_assigned_goal_load[second_spine_bin]++;
    }

    const int second_corridor = corridor_for_location(context, second_target);
    if (second_corridor >= 0 &&
        second_corridor < static_cast<int>(context.corridor_assigned_goal_load.size()))
    {
        context.corridor_assigned_goal_load[second_corridor]++;
    }
}

std::vector<int> build_maze_dynamic_planning_penalty(
    const SharedEnvironment* env,
    const MazeTrafficContext& context)
{
    if (env == nullptr || env->rows <= 0 || env->cols <= 0 ||
        !context.initialized)
    {
        return {};
    }

    const int num_cells = env->rows * env->cols;
    std::vector<int> penalty(num_cells, 0);
    const bool adaptive_flow_pressure =
        adaptive_flow_stability_active(env, context);

    // Higher counter = slower agents = more reason to avoid congested cells
    // since recovery from congestion takes more execution ticks.
    // Use a moderate scale: counter=3 → 1x, counter=10 → ~1.7x.
    const int counter = env->max_counter > 0 ? env->max_counter : 10;
    const int counter_mul = 10 + std::max(0, counter - 3) * 2;  // counter=10 → 24
    const int counter_div = 14;

    for (int loc = 0; loc < num_cells && loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
            continue;

        int value = 0;
        const int block = block_id_for_location(env, context, loc);
        if (block >= 0 &&
            block < static_cast<int>(context.agent_load.size()) &&
            block < static_cast<int>(context.free_cells.size()))
        {
            const int free_cells = std::max(1, context.free_cells[block]);
            const int density_per_mille = context.agent_load[block] * 1000 / free_cells;
            value += density_per_mille * counter_mul / (180 * counter_div);
            value += block_zone_pressure(context, block) * counter_mul / (35 * counter_div);

            if (block < static_cast<int>(context.active_goal_load.size()))
                value += context.active_goal_load[block] * counter_mul / (2 * counter_div);
            if (block < static_cast<int>(context.entrance_agent_load.size()))
                value += context.entrance_agent_load[block] * 2 * counter_mul / counter_div;
            if (block < static_cast<int>(context.active_pass_load.size()) &&
                block < static_cast<int>(context.assigned_pass_load.size()))
            {
                const int active_pass = context.active_pass_load[block];
                const int assigned_pass = context.assigned_pass_load[block];
                value += (active_pass + assigned_pass * 2) * counter_mul / (5 * counter_div);
                if (adaptive_flow_pressure && active_pass + assigned_pass >= 8)
                    value += std::min(2, active_pass + assigned_pass - 7) * counter_mul / counter_div;
            }
        }

        const int spine_bin = spine_bin_for_location(context, loc);
        if (spine_bin >= 0 &&
            spine_bin < static_cast<int>(context.spine_agent_load.size()))
        {
            const int directional_pressure =
                context.spine_active_forward_flow[spine_bin] +
                context.spine_active_backward_flow[spine_bin];
            int spine_pressure = context.spine_agent_load[spine_bin] * 2 +
                                 context.spine_active_goal_load[spine_bin] * 3 +
                                 directional_pressure;

            if (loc >= 0 &&
                loc < static_cast<int>(context.spine_distance.size()) &&
                context.spine_distance[loc] > 2)
            {
                spine_pressure /= 2;
            }
            value += spine_pressure * counter_mul / (5 * counter_div);
        }

        const int corridor = corridor_for_location(context, loc);
        if (corridor >= 0 &&
            corridor < static_cast<int>(context.corridor_agent_load.size()))
        {
            value += context.corridor_agent_load[corridor] * counter_mul / (2 * counter_div);
            if (corridor < static_cast<int>(context.corridor_active_goal_load.size()))
                value += context.corridor_active_goal_load[corridor] * counter_mul / counter_div;
            value += corridor_shadow_price(context, corridor) * counter_mul / (8 * counter_div);
        }
        else if (entrance_value_at(context, loc) > 0)
        {
            value += corridor_shadow_near_location(context, env, loc) *
                     counter_mul / (6 * counter_div);
        }

        // Turn-cost bias: penalise intersections where agents frequently turn.
        // Higher degree = more turning options = more potential for wasted turns.
        const int degree = degree_at(context, loc);
        if (degree <= 1)
            value += 4 * counter_mul / counter_div;
        else if (degree == 2)
            value += 1 * counter_mul / counter_div;
        else if (degree >= 4)
            value += 2 * counter_mul / counter_div;  // intersection → avoid routing through
        value += entrance_value_at(context, loc) * counter_mul / (4 * counter_div);

        // Keep this as a soft guide-path cost, not a hard ban. The local PIBT
        // layer still decides feasibility; this only nudges global guide paths
        // away from saturated cells when an alternative exists.
        penalty[loc] = std::min(6 * counter_mul / counter_div, value);
    }

    return penalty;
}

int select_maze_idle_holding_target(
    const SharedEnvironment* env,
    const MazeTrafficContext& context,
    int agent,
    int current_location)
{
    if (env == nullptr || !context.initialized ||
        current_location < 0 ||
        current_location >= static_cast<int>(env->map.size()) ||
        env->map[current_location] != 0)
    {
        return current_location;
    }

    const int num_cells = static_cast<int>(env->map.size());
    std::vector<char> active_occupied(num_cells, 0);
    std::vector<char> occupied(num_cells, 0);
    std::vector<char> active_goal(num_cells, 0);
    const int total_free = total_free_cells(context);
    const int total_idle = total_idle_agents(context);
    const int current_block = block_id_for_location(env, context, current_location);
    const int current_expected_idle = expected_idle_agents_for_block(
        context, current_block, total_free, total_idle);
    const int current_idle_load =
        current_block >= 0 &&
        current_block < static_cast<int>(context.idle_agent_load.size()) ?
            context.idle_agent_load[current_block] : 0;
    const bool current_zone_overfilled =
        current_idle_load > current_expected_idle + 2 ||
        block_zone_pressure(context, current_block) >= 105 ||
        entrance_value_at(context, current_location) > 0;

    for (int other = 0;
         other < env->num_of_agents &&
         other < static_cast<int>(env->start_states.size());
         other++)
    {
        const int loc = env->start_states[other].location;
        if (loc < 0 || loc >= num_cells)
            continue;

        occupied[loc] = 1;
        if (other < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[other].empty())
        {
            active_occupied[loc] = 1;
            const int goal = env->goal_locations[other].front().first;
            if (goal >= 0 && goal < num_cells)
                active_goal[goal] = 1;
        }
    }

    // Pre-position idle agents near the map center to minimise expected
    // empty-travel distance to arbitrary task locations.
    const int center_row = env->rows / 2;
    const int center_col = env->cols / 2;

    auto pressure = [&](int loc, int distance) {
        if (loc < 0 || loc >= num_cells ||
            loc >= static_cast<int>(env->map.size()) ||
            env->map[loc] != 0)
        {
            return MAX_TIMESTEP;
        }

        // Hub bonus: prefer cells closer to map centre.
        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int center_dist = std::abs(row - center_row) +
                                std::abs(col - center_col);

        int score = distance * 2 - center_dist / 2;  // centre → lower score
        const int block = block_id_for_location(env, context, loc);
        score += block_zone_pressure(context, block) / 4;
        const int expected_idle = expected_idle_agents_for_block(
            context, block, total_free, total_idle);
        const int idle_load =
            block >= 0 &&
            block < static_cast<int>(context.idle_agent_load.size()) ?
                context.idle_agent_load[block] : 0;
        if (idle_load > expected_idle)
            score += (idle_load - expected_idle) * 14;
        else
            score -= std::min(24, (expected_idle - idle_load) * 10);
        if (block >= 0 &&
            block < static_cast<int>(context.entrance_agent_load.size()))
        {
            score += context.entrance_agent_load[block] * 8;
        }

        const int degree = degree_at(context, loc);
        if (degree <= 1)
            score += 1;
        else if (degree == 2)
            score += 3;
        else
            score += 7;
        score += entrance_value_at(context, loc) * 5;

        const int corridor = corridor_for_location(context, loc);
        if (corridor >= 0 &&
            corridor < static_cast<int>(context.corridor_agent_load.size()))
        {
            score += context.corridor_agent_load[corridor] * 2;
            if (corridor < static_cast<int>(context.corridor_active_goal_load.size()))
                score += context.corridor_active_goal_load[corridor] * 6;
            if (corridor < static_cast<int>(context.corridor_assigned_goal_load.size()))
                score += context.corridor_assigned_goal_load[corridor] * 8;
        }

        const int spine_bin = spine_bin_for_location(context, loc);
        if (spine_bin >= 0 &&
            spine_bin < static_cast<int>(context.spine_agent_load.size()))
        {
            score += context.spine_agent_load[spine_bin] * 2;
            score += context.spine_active_goal_load[spine_bin] * 8;
            score += context.spine_assigned_goal_load[spine_bin] * 10;
            score += context.spine_active_forward_flow[spine_bin] * 3;
            score += context.spine_active_backward_flow[spine_bin] * 3;
            score += context.spine_assigned_forward_flow[spine_bin] * 5;
            score += context.spine_assigned_backward_flow[spine_bin] * 5;
        }

        if (active_goal[loc])
            score += 80;
        if (active_occupied[loc])
            score += 80;
        if (loc != current_location && occupied[loc])
            score += 35;

        return score;
    };

    const int current_pressure = pressure(current_location, 0);
    const int max_search_distance = current_zone_overfilled ? 16 : 12;
    std::vector<int> distance(num_cells, -1);
    std::queue<int> open;
    distance[current_location] = 0;
    open.push(current_location);

    int best_location = current_location;
    int best_score = current_pressure;
    while (!open.empty())
    {
        const int loc = open.front();
        open.pop();
        const int dist = distance[loc];

        const int score = pressure(loc, dist);
        if (score < best_score ||
            (score == best_score && dist < distance[best_location]))
        {
            best_score = score;
            best_location = loc;
        }

        if (dist >= max_search_distance)
            continue;

        const int candidates[4] = {loc + 1, loc + env->cols,
                                   loc - 1, loc - env->cols};
        for (int next : candidates)
        {
            if (next < 0 ||
                next >= num_cells ||
                distance[next] != -1 ||
                !validateMove(loc, next, env))
            {
                continue;
            }
            distance[next] = dist + 1;
            open.push(next);
        }
    }

    if (current_pressure <= best_score + 10)
        return current_location;
    return best_location;
}

void reserve_maze_idle_holding_target(
    const SharedEnvironment* env,
    int current_location,
    int target_location,
    MazeTrafficContext& context)
{
    if (env == nullptr || !context.initialized ||
        current_location < 0 ||
        target_location < 0 ||
        current_location >= static_cast<int>(env->map.size()) ||
        target_location >= static_cast<int>(env->map.size()) ||
        current_location == target_location)
    {
        return;
    }

    const int source_block = block_id_for_location(env, context, current_location);
    const int target_block = block_id_for_location(env, context, target_location);
    const int num_blocks = static_cast<int>(context.agent_load.size());
    if (source_block < 0 || target_block < 0 ||
        source_block >= num_blocks || target_block >= num_blocks)
    {
        return;
    }

    if (context.agent_load[source_block] > 0)
        context.agent_load[source_block]--;
    context.agent_load[target_block]++;

    if (source_block < static_cast<int>(context.idle_agent_load.size()) &&
        context.idle_agent_load[source_block] > 0)
    {
        context.idle_agent_load[source_block]--;
    }
    if (target_block < static_cast<int>(context.idle_agent_load.size()))
        context.idle_agent_load[target_block]++;

    if (entrance_value_at(context, current_location) > 0 &&
        source_block < static_cast<int>(context.entrance_agent_load.size()) &&
        context.entrance_agent_load[source_block] > 0)
    {
        context.entrance_agent_load[source_block]--;
    }
    if (entrance_value_at(context, target_location) > 0 &&
        target_block < static_cast<int>(context.entrance_agent_load.size()))
    {
        context.entrance_agent_load[target_block]++;
    }
}

} // namespace DefaultPlanner
