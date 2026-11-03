#ifndef MAZE_GUIDANCE_H
#define MAZE_GUIDANCE_H

#include "SharedEnv.h"
#include "Types.h"

#include <vector>

namespace DefaultPlanner {

struct MazeTrafficContext
{
    bool initialized = false;
    int rows = 0;
    int cols = 0;
    int block_size = 4;
    int block_rows = 1;
    int block_cols = 1;
    std::vector<int> degree;
    std::vector<int> entrance_value;
    std::vector<int> free_cells;
    std::vector<int> agent_load;
    std::vector<int> idle_agent_load;
    std::vector<int> entrance_agent_load;
    std::vector<int> entrance_cell_count;
    std::vector<int> active_goal_load;
    std::vector<int> assigned_goal_load;
    std::vector<int> active_pass_load;
    std::vector<int> assigned_pass_load;
    std::vector<int> corridor_id;
    std::vector<int> corridor_size;
    std::vector<int> corridor_agent_load;
    std::vector<int> corridor_active_goal_load;
    std::vector<int> corridor_assigned_goal_load;
    std::vector<int> corridor_phase_dir;
    std::vector<int> corridor_shadow_price;
    std::vector<int> macro_active_flow;
    std::vector<int> macro_assigned_flow;
    std::vector<int> macro_active_timed_flow;
    std::vector<int> macro_assigned_timed_flow;
    std::vector<int> macro_edge_entrance_pressure;
    std::vector<int> macro_edge_bottleneck_pressure;
    std::vector<int> macro_edge_shadow_price;
    std::vector<int> spine_path;
    std::vector<int> spine_projection;
    std::vector<int> spine_distance;
    std::vector<int> spine_agent_load;
    std::vector<int> spine_active_goal_load;
    std::vector<int> spine_assigned_goal_load;
    std::vector<int> spine_active_forward_flow;
    std::vector<int> spine_active_backward_flow;
    std::vector<int> spine_assigned_forward_flow;
    std::vector<int> spine_assigned_backward_flow;
};

MazeTrafficContext build_maze_traffic_context(
    const SharedEnvironment* env,
    const std::vector<State>& states);

int maze_task_score(const SharedEnvironment* env,
                    const MazeTrafficContext& context,
                    int agent,
                    int task_id,
                    int first_leg_distance,
                    int total_task_distance,
                    int prefix_ticks);

void record_maze_task_assignment(const SharedEnvironment* env,
                                 int agent,
                                 int task_id,
                                 MazeTrafficContext& context);

std::vector<int> build_maze_dynamic_planning_penalty(
    const SharedEnvironment* env,
    const MazeTrafficContext& context);

int select_maze_idle_holding_target(
    const SharedEnvironment* env,
    const MazeTrafficContext& context,
    int agent,
    int current_location);

void reserve_maze_idle_holding_target(
    const SharedEnvironment* env,
    int current_location,
    int target_location,
    MazeTrafficContext& context);

} // namespace DefaultPlanner

#endif
