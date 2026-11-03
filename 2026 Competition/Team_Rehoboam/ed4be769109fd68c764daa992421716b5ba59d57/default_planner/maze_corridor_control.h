#ifndef MAZE_CORRIDOR_CONTROL_H
#define MAZE_CORRIDOR_CONTROL_H

#include "maze_guidance.h"

namespace DefaultPlanner {

struct MazeCorridorControlSnapshot
{
    bool active = false;
    std::vector<int> phase_dir;
    std::vector<int> phase_pressure;
    std::vector<int> corridor_shadow_price;
};

void reset_maze_corridor_control();

void update_maze_corridor_control(
    const SharedEnvironment* env,
    const MazeTrafficContext& traffic_context,
    const std::vector<int>& next_guide_location,
    const std::vector<char>& active_goal);

const MazeCorridorControlSnapshot& maze_corridor_control_snapshot();

void apply_maze_corridor_control_snapshot(MazeTrafficContext& context);

} // namespace DefaultPlanner

#endif
