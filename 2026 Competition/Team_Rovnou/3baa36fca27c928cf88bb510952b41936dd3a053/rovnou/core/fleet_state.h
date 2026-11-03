#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

#include "types.h"

namespace rovnou {

enum class AdmitState : std::int8_t {
    kActive = 0,
    kParked = 1,
    kEvicting = 2,
};

struct FleetState {
    int32_t K = 0;
    std::vector<Cell> loc;
    std::vector<std::int8_t> ori;
    std::vector<std::int8_t> cur_action;
    std::vector<std::int16_t> action_ticks_left;
    std::vector<Cell> goal_cell;
    std::vector<std::int16_t> errand_idx;
    std::vector<int32_t> guide_id;
    std::vector<std::uint32_t> guide_gen;
    std::vector<AdmitState> admit_state;
    std::vector<Cell> park_cell;
    std::vector<std::int16_t> delay_ticks_left;
    std::vector<std::uint32_t> tie_seed;

    static FleetState from_positions(const std::vector<Cell>& positions) {
        FleetState state;
        state.K = static_cast<int32_t>(positions.size());
        state.loc = positions;
        state.ori.assign(positions.size(), 0);
        state.cur_action.assign(positions.size(), 0);
        state.action_ticks_left.assign(positions.size(), 0);
        state.goal_cell = positions;
        state.errand_idx.assign(positions.size(), 0);
        state.guide_id.assign(positions.size(), -1);
        state.guide_gen.assign(positions.size(), 0);
        state.admit_state.assign(positions.size(), AdmitState::kActive);
        state.park_cell = positions;
        state.delay_ticks_left.assign(positions.size(), 0);
        state.tie_seed.assign(positions.size(), 0);
        return state;
    }

    int active_count() const {
        return static_cast<int>(std::count(admit_state.begin(),
                                           admit_state.end(),
                                           AdmitState::kActive));
    }

    FleetState with_admit_state(AgentId agent, AdmitState state,
                                Cell park) const {
        FleetState next = *this;
        if (agent >= 0 && agent < static_cast<AgentId>(next.admit_state.size())) {
            next.admit_state[static_cast<size_t>(agent)] = state;
            next.park_cell[static_cast<size_t>(agent)] = park;
        }
        return next;
    }
};

}  // namespace rovnou
