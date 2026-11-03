#pragma once

#include "SharedEnv.h"

#include <vector>

namespace DefaultPlanner {

struct TrafficFlowPriceContext
{
    bool initialized = false;
    int rows = 0;
    int cols = 0;
    int block_size = 1;
    int block_rows = 1;
    int block_cols = 1;
    std::vector<int> block_agent_load;
    std::vector<int> block_idle_load;
    std::vector<int> block_goal_load;
    std::vector<int> macro_flow;
    std::vector<int> macro_shadow_price;
    std::vector<int> block_price;
    std::vector<int> location_price;
};

TrafficFlowPriceContext build_traffic_flow_price_context(
    const SharedEnvironment* env,
    const std::vector<State>& states);

int traffic_flow_location_price(const TrafficFlowPriceContext& context,
                                int location);

int traffic_flow_route_price(const TrafficFlowPriceContext& context,
                             int from_location,
                             int to_location);

int traffic_flow_task_price(const SharedEnvironment* env,
                            const TrafficFlowPriceContext& context,
                            int task_id);

TrafficFlowPriceContext& get_runtime_traffic_flow_price_context();

} // namespace DefaultPlanner
