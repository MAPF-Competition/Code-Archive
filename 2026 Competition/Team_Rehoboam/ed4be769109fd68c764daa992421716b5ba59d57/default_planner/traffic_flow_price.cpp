#include "traffic_flow_price.h"

#include "map_strategy.h"

#include <algorithm>
#include <cmath>

namespace DefaultPlanner {
namespace {

int block_size_for_map(const SharedEnvironment* env)
{
    switch (classify_map(env))
    {
        case MapKind::Maze:
            return 4;
        case MapKind::Random:
        case MapKind::Room:
            return 8;
        case MapKind::City:
            return 16;
        case MapKind::Warehouse:
            return 10;
        case MapKind::Game:
            return 24;
        case MapKind::Iron:
            return 32;
        case MapKind::General:
        default:
            return 12;
    }
}

int block_id_for_location(const TrafficFlowPriceContext& context, int location)
{
    if (location < 0 || context.cols <= 0)
        return -1;

    const int row = location / context.cols;
    const int col = location % context.cols;
    const int block_row = std::max(
        0, std::min(context.block_rows - 1, row / context.block_size));
    const int block_col = std::max(
        0, std::min(context.block_cols - 1, col / context.block_size));
    return block_row * context.block_cols + block_col;
}

int block_row_for_id(const TrafficFlowPriceContext& context, int block)
{
    if (context.block_cols <= 0)
        return 0;
    return std::max(0, std::min(context.block_rows - 1, block / context.block_cols));
}

int block_col_for_id(const TrafficFlowPriceContext& context, int block)
{
    if (context.block_cols <= 0)
        return 0;
    return std::max(0, std::min(context.block_cols - 1, block % context.block_cols));
}

int block_id_for_row_col(const TrafficFlowPriceContext& context, int row, int col)
{
    const int block_row = std::max(0, std::min(context.block_rows - 1, row));
    const int block_col = std::max(0, std::min(context.block_cols - 1, col));
    return block_row * context.block_cols + block_col;
}

int macro_edge_index(const TrafficFlowPriceContext& context,
                     int block,
                     int direction)
{
    const int block_count = context.block_rows * context.block_cols;
    if (block < 0 || block >= block_count || direction < 0 || direction >= 4)
        return -1;
    return block * 4 + direction;
}

int reverse_direction(int direction)
{
    return (direction + 2) % 4;
}

int route_step_weight_numerator(int step_index)
{
    if (step_index <= 0)
        return 16;
    if (step_index == 1)
        return 12;
    if (step_index == 2)
        return 9;
    if (step_index == 3)
        return 7;
    if (step_index == 4)
        return 5;
    if (step_index == 5)
        return 4;
    if (step_index <= 7)
        return 3;
    if (step_index <= 11)
        return 2;
    return 1;
}

template <typename Visitor>
void visit_macro_route_edges(const TrafficFlowPriceContext& context,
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

        const int block = block_id_for_row_col(context, row, col);
        const int edge = macro_edge_index(context, block, direction);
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

int task_location_at_offset(const SharedEnvironment* env, int task_id, int offset)
{
    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
        return -1;
    const Task& task = task_it->second;
    const int index = task.idx_next_loc + offset;
    if (index < 0 || index >= static_cast<int>(task.locations.size()))
        return -1;
    return task.locations[index];
}

} // namespace

TrafficFlowPriceContext build_traffic_flow_price_context(
    const SharedEnvironment* env,
    const std::vector<State>& states)
{
    TrafficFlowPriceContext context;
    if (env == nullptr || env->rows <= 0 || env->cols <= 0)
        return context;

    context.initialized = true;
    context.rows = env->rows;
    context.cols = env->cols;
    context.block_size = std::max(1, block_size_for_map(env));
    context.block_rows = std::max(1, (env->rows + context.block_size - 1) / context.block_size);
    context.block_cols = std::max(1, (env->cols + context.block_size - 1) / context.block_size);

    const int block_count = context.block_rows * context.block_cols;
    const int edge_count = block_count * 4;
    context.block_agent_load.assign(block_count, 0);
    context.block_idle_load.assign(block_count, 0);
    context.block_goal_load.assign(block_count, 0);
    context.macro_flow.assign(edge_count, 0);
    context.macro_shadow_price.assign(edge_count, 0);
    context.block_price.assign(block_count, 0);
    context.location_price.assign(env->rows * env->cols, 0);

    const int num_agents = std::min(
        static_cast<int>(states.size()),
        std::max(0, env->num_of_agents));
    for (int agent = 0; agent < num_agents; agent++)
    {
        const int location = states[agent].location;
        const int source_block = block_id_for_location(context, location);
        if (source_block >= 0 && source_block < block_count)
            context.block_agent_load[source_block]++;

        int first_goal = -1;
        if (agent < static_cast<int>(env->goal_locations.size()) &&
            !env->goal_locations[agent].empty())
        {
            first_goal = env->goal_locations[agent].front().first;
        }
        else if (agent < static_cast<int>(env->curr_task_schedule.size()) &&
                 env->curr_task_schedule[agent] >= 0)
        {
            first_goal = task_location_at_offset(env, env->curr_task_schedule[agent], 0);
        }

        if (first_goal < 0)
        {
            if (source_block >= 0 && source_block < block_count)
                context.block_idle_load[source_block]++;
            continue;
        }

        const int target_block = block_id_for_location(context, first_goal);
        if (target_block >= 0 && target_block < block_count)
            context.block_goal_load[target_block]++;

        if (source_block >= 0 && target_block >= 0)
        {
            visit_macro_route_edges(
                context, source_block, target_block,
                [&](int edge, int) {
                    if (edge >= 0 && edge < edge_count)
                        context.macro_flow[edge]++;
                });
        }
    }

    for (int block = 0; block < block_count; block++)
    {
        for (int direction = 0; direction < 4; direction++)
        {
            const int edge = macro_edge_index(context, block, direction);
            if (edge < 0 || edge >= edge_count)
                continue;

            const int neighbor_row = block_row_for_id(context, block) +
                (direction == 1 ? 1 : (direction == 3 ? -1 : 0));
            const int neighbor_col = block_col_for_id(context, block) +
                (direction == 0 ? 1 : (direction == 2 ? -1 : 0));
            const int reverse_edge = macro_edge_index(
                context,
                block_id_for_row_col(context, neighbor_row, neighbor_col),
                reverse_direction(direction));

            const int same = context.macro_flow[edge];
            const int opposite =
                reverse_edge >= 0 && reverse_edge < edge_count ?
                    context.macro_flow[reverse_edge] : 0;

            context.macro_shadow_price[edge] =
                std::min(48, same * 2 + opposite * 4);
        }
    }

    for (int block = 0; block < block_count; block++)
    {
        int incident_shadow = 0;
        for (int direction = 0; direction < 4; direction++)
        {
            const int edge = macro_edge_index(context, block, direction);
            if (edge >= 0 && edge < edge_count)
                incident_shadow = std::max(incident_shadow, context.macro_shadow_price[edge]);
        }

        context.block_price[block] =
            std::min(64,
                     context.block_agent_load[block] * 3 +
                         context.block_idle_load[block] +
                         context.block_goal_load[block] * 5 +
                         incident_shadow);
    }

    for (int location = 0; location < static_cast<int>(context.location_price.size()); location++)
    {
        if (location >= static_cast<int>(env->map.size()) || env->map[location] != 0)
            continue;

        const int block = block_id_for_location(context, location);
        int price =
            block >= 0 && block < block_count ? context.block_price[block] : 0;

        const int row = location / env->cols;
        const int col = location % env->cols;
        const bool boundary =
            row == 0 || col == 0 || row + 1 == env->rows || col + 1 == env->cols;
        if (boundary)
            price += 2;

        context.location_price[location] = price;
    }

    return context;
}

int traffic_flow_location_price(const TrafficFlowPriceContext& context,
                                int location)
{
    if (!context.initialized || location < 0 ||
        location >= static_cast<int>(context.location_price.size()))
    {
        return 0;
    }
    return context.location_price[location];
}

int traffic_flow_route_price(const TrafficFlowPriceContext& context,
                             int from_location,
                             int to_location)
{
    if (!context.initialized)
        return 0;

    const int source_block = block_id_for_location(context, from_location);
    const int target_block = block_id_for_location(context, to_location);
    if (source_block < 0 || target_block < 0 || source_block == target_block)
        return 0;

    int price = 0;
    int step_index = 0;
    visit_macro_route_edges(context, source_block, target_block,
                            [&](int edge, int) {
                                if (edge >= 0 &&
                                    edge < static_cast<int>(context.macro_shadow_price.size()))
                                {
                                    price +=
                                        (context.macro_shadow_price[edge] *
                                         route_step_weight_numerator(step_index)) / 16;
                                    step_index++;
                                }
                            });
    return std::min(96, price);
}

int traffic_flow_task_price(const SharedEnvironment* env,
                            const TrafficFlowPriceContext& context,
                            int task_id)
{
    if (env == nullptr || !context.initialized)
        return 0;

    const int first = task_location_at_offset(env, task_id, 0);
    if (first < 0)
        return 0;

    const int second = task_location_at_offset(env, task_id, 1);
    int price = traffic_flow_location_price(context, first) * 2;
    if (second >= 0)
        price += traffic_flow_location_price(context, second);

    if (second >= 0)
        price += traffic_flow_route_price(context, first, second) / 2;

    return std::min(128, price);
}

TrafficFlowPriceContext& get_runtime_traffic_flow_price_context()
{
    static TrafficFlowPriceContext context;
    return context;
}

} // namespace DefaultPlanner
