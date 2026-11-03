#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

#include "door_jam_horizon.h"

namespace DPFork {
namespace DoorJam {

struct RuntimeAgent {
    int location = -1;
    int goal_location = -1;
    int remaining_cost = -1;
    bool assigned = false;
    bool externally_delayed = false;
};

struct RuntimeState {
    int agent_count = -1;
    int last_timestep = -1;
    Trace trace;
};

inline Frame make_runtime_frame(const std::vector<RuntimeAgent>& agents) {
    Frame frame;
    frame.reserve(agents.size());
    for (const auto& agent : agents) {
        frame.push_back(AgentFrame{
            agent.location,
            agent.location,
            agent.remaining_cost,
            agent.assigned,
            agent.externally_delayed,
            agent.goal_location,
        });
    }
    return frame;
}

inline RuntimeState observe_runtime(const RuntimeState& current,
                                    const std::vector<RuntimeAgent>& agents,
                                    int timestep,
                                    std::size_t maximum_frames) {
    RuntimeState next;
    next.agent_count = static_cast<int>(agents.size());
    next.last_timestep = timestep;
    if (maximum_frames == 0 || agents.empty()) return next;

    const bool same_episode = current.last_timestep < timestep &&
                              current.agent_count == next.agent_count;
    next.trace = same_episode ? current.trace : Trace{};
    next.trace.push_back(make_runtime_frame(agents));
    if (next.trace.size() > maximum_frames) {
        const auto overflow = next.trace.size() - maximum_frames;
        next.trace.erase(next.trace.begin(), next.trace.begin() + overflow);
    }
    return next;
}

}  // namespace DoorJam
}  // namespace DPFork
