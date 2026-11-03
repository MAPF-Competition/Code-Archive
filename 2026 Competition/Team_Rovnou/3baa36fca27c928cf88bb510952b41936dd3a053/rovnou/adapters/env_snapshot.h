#pragma once
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"

namespace rovnou {

struct EnvSnapshot {
    Grid grid;
    FleetState fleet;

    template <typename Env>
    static EnvSnapshot from_env_like(const Env& env) {
        EnvSnapshot snapshot;
        snapshot.grid.rows = env.rows;
        snapshot.grid.cols = env.cols;
        snapshot.grid.walk.assign(
            static_cast<size_t>(env.rows * env.cols), 0);
        for (int cell = 0; cell < env.rows * env.cols; ++cell) {
            snapshot.grid.walk[static_cast<size_t>(cell)] =
                env.map[static_cast<size_t>(cell)] == 0 ? 1 : 0;
        }

        std::vector<Cell> positions;
        positions.reserve(static_cast<size_t>(env.num_of_agents));
        for (int agent = 0; agent < env.num_of_agents; ++agent) {
            positions.push_back(env.curr_states[static_cast<size_t>(agent)].location);
        }
        snapshot.fleet = FleetState::from_positions(positions);
        for (int agent = 0; agent < env.num_of_agents; ++agent) {
            snapshot.fleet.ori[static_cast<size_t>(agent)] =
                static_cast<std::int8_t>(
                    env.curr_states[static_cast<size_t>(agent)].orientation);
            if (agent < static_cast<int>(env.goal_locations.size()) &&
                !env.goal_locations[static_cast<size_t>(agent)].empty()) {
                snapshot.fleet.goal_cell[static_cast<size_t>(agent)] =
                    env.goal_locations[static_cast<size_t>(agent)][0].first;
            }
        }
        return snapshot;
    }
};

}  // namespace rovnou
