#pragma once

#include "SharedEnv.h"

#include <string>
#include <vector>

namespace DefaultPlanner {

enum class OrzLocationType : unsigned char
{
    Obstacle = 0,
    Normal = 1,
    Corridor = 2,
    Junction = 3,
    Gate = 4,
    Buffer = 5
};

struct OrzRoadGraphContext
{
    bool initialized = false;
    std::string map_name;
    int rows = 0;
    int cols = 0;
    int zone_block_size = 32;
    int zone_rows = 1;
    int zone_cols = 1;
    std::vector<int> degree;
    std::vector<int> zone_id;
    std::vector<int> corridor_id;
    std::vector<int> corridor_size;
    std::vector<int> corridor_end_a;
    std::vector<int> corridor_end_b;
    std::vector<int> gate_id;
    std::vector<int> critical_score;
    std::vector<int> corridor_dist_a;
    std::vector<int> corridor_dist_b;
    std::vector<OrzLocationType> location_type;
};

struct OrzDynamicBottleneckContext
{
    bool initialized = false;
    int last_timestep = -1;
    std::vector<int> corridor_phase;
    std::vector<int> corridor_phase_until;
    std::vector<int> corridor_pressure;
    std::vector<int> corridor_queue_a;
    std::vector<int> corridor_queue_b;
    std::vector<int> corridor_inside_a_to_b;
    std::vector<int> corridor_inside_b_to_a;
    std::vector<int> corridor_starvation_a;
    std::vector<int> corridor_starvation_b;
    std::vector<int> agent_wait_streak;
    std::vector<int> agent_blocker;
    std::vector<int> agent_blocker_streak;
    std::vector<int> agent_blocking_pressure;
};

void initialize_orz_road_graph(SharedEnvironment* env);

const OrzRoadGraphContext& get_runtime_orz_road_graph_context();

void initialize_orz_dynamic_bottlenecks(SharedEnvironment* env);

void refresh_orz_dynamic_bottlenecks(SharedEnvironment* env,
                                     const std::vector<State>& states);

const OrzDynamicBottleneckContext& get_runtime_orz_dynamic_bottlenecks();

void update_orz_dynamic_feedback(const std::vector<int>& wait_streak,
                                 const std::vector<int>& blocker,
                                 const std::vector<int>& blocker_streak,
                                 const std::vector<int>& blocking_pressure);

int orz_zone_for_location(const OrzRoadGraphContext& context, int location);

int orz_location_static_price(const OrzRoadGraphContext& context, int location);

bool orz_is_gate_like(const OrzRoadGraphContext& context, int location);

bool orz_is_buffer_like(const OrzRoadGraphContext& context, int location);

} // namespace DefaultPlanner
