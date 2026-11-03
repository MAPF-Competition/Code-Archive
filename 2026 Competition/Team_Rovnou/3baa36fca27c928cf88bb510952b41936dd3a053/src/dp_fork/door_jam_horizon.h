#pragma once

// Pure, production-inert feasibility core for detecting persistent congestion
// around a chokepoint. A frame records the committed next cell and the next
// frame records what the executor actually realized. The detector therefore
// ignores one-step intent and only fires after a configurable history window.

#include <algorithm>
#include <cstddef>
#include <queue>
#include <vector>

#include "lacam_grid.h"

namespace DPFork {
namespace DoorJam {

struct AgentFrame {
    int location = -1;
    int requested_location = -1;
    int remaining_cost = -1;
    bool assigned = false;
    bool externally_delayed = false;
    int goal_location = -1;
};

using Frame = std::vector<AgentFrame>;
using Trace = std::vector<Frame>;

struct DetectorConfig {
    int history_transitions = 16;
    int minimum_blocked_transitions = 12;
    int minimum_near_door_transitions = 12;
    int minimum_jammed_agents = 2;
    int door_radius = 2;
    int maximum_progress = 1;
    int minimum_service_stall_transitions = 6;
    int maximum_service_transitions = 0;
    int minimum_recovery_horizon = 20;
    int maximum_recovery_horizon = 40;
    int extra_steps_per_agent = 2;
};

struct JamReport {
    bool detected = false;
    bool has_wait_cycle = false;
    bool service_stalled = false;
    int door_cell = -1;
    int observed_transitions = 0;
    int blocked_agent_transitions = 0;
    int demand_agent_transitions = 0;
    int service_stall_transitions = 0;
    int service_transitions = 0;
    int delay_blocked_transitions = 0;
    int recommended_horizon = 0;
    std::vector<int> agent_ids;
    std::vector<int> approach_cells;
};

namespace detail {

inline bool is_valid_config(const DetectorConfig& config) {
    return config.history_transitions > 0 &&
           config.minimum_blocked_transitions > 0 &&
           config.minimum_blocked_transitions <= config.history_transitions &&
           config.minimum_near_door_transitions > 0 &&
           config.minimum_near_door_transitions <=
               config.history_transitions &&
           config.minimum_jammed_agents > 0 && config.door_radius >= 0 &&
           config.maximum_progress >= 0 &&
           config.minimum_service_stall_transitions > 0 &&
           config.minimum_service_stall_transitions <=
               config.history_transitions &&
           config.maximum_service_transitions >= 0 &&
           config.minimum_recovery_horizon > 0 &&
           config.maximum_recovery_horizon >=
               config.minimum_recovery_horizon &&
           config.extra_steps_per_agent >= 0;
}

inline bool has_consistent_shape(const Trace& trace, std::size_t start,
                                 std::size_t agents) {
    if (agents == 0) return false;
    for (std::size_t frame = start; frame < trace.size(); ++frame) {
        if (trace[frame].size() != agents) return false;
    }
    return true;
}

struct DoorField {
    std::vector<int> distances;
    std::vector<int> door_cells;
    std::vector<int> approach_cells;
};

inline DoorField build_door_field(const Lacam::Grid& grid,
                                  const std::vector<int>& doors) {
    DoorField field;
    const std::size_t cells = static_cast<std::size_t>(grid.cells());
    field.distances.assign(cells, -1);
    field.door_cells.assign(cells, -1);
    field.approach_cells.assign(cells, -1);
    std::queue<int> frontier;
    for (int door : doors) {
        if (!grid.is_free(door) || field.distances[door] == 0) continue;
        field.distances[door] = 0;
        field.door_cells[door] = door;
        frontier.push(door);
    }
    std::vector<int> neighbors;
    while (!frontier.empty()) {
        const int cell = frontier.front();
        frontier.pop();
        grid.cell_neighbors(cell, neighbors);
        for (int neighbor : neighbors) {
            if (field.distances[neighbor] >= 0) continue;
            field.distances[neighbor] = field.distances[cell] + 1;
            field.door_cells[neighbor] = field.door_cells[cell];
            field.approach_cells[neighbor] = field.distances[cell] == 0
                ? neighbor
                : field.approach_cells[cell];
            frontier.push(neighbor);
        }
    }
    return field;
}

inline std::vector<std::vector<int>> build_occupancy(
        const Lacam::Grid& grid, const Trace& trace, std::size_t start) {
    std::vector<std::vector<int>> occupancy;
    occupancy.reserve(trace.size() - start);
    for (std::size_t tick = start; tick < trace.size(); ++tick) {
        std::vector<int> occupants(static_cast<std::size_t>(grid.cells()), -1);
        for (std::size_t agent = 0; agent < trace[tick].size(); ++agent) {
            const int location = trace[tick][agent].location;
            if (!grid.is_free(location) || occupants[location] >= 0) continue;
            occupants[location] = static_cast<int>(agent);
        }
        occupancy.push_back(std::move(occupants));
    }
    return occupancy;
}

struct AgentEvidence {
    bool jammed = false;
    int blocked_transitions = 0;
    int door_cell = -1;
    int approach_cell = -1;
    int blocker_agent = -1;
};

inline AgentEvidence analyze_agent(
        const Lacam::Grid& grid, const Trace& trace, std::size_t start,
        std::size_t agent, const DoorField& door_field,
        const std::vector<std::vector<int>>& occupancy,
        const DetectorConfig& config) {
    int blocked = 0;
    int near_door = 0;
    int blocker = -1;
    for (int offset = 0; offset < config.history_transitions; ++offset) {
        const AgentFrame& current = trace[start + offset][agent];
        const AgentFrame& realized = trace[start + offset + 1][agent];
        if (!current.assigned || current.externally_delayed ||
            !grid.is_free(current.location) ||
            !grid.is_free(current.requested_location)) {
            return {};
        }
        const int distance = door_field.distances[current.location];
        if (distance >= 0 && distance <= config.door_radius) ++near_door;
        const int occupant =
            occupancy[static_cast<std::size_t>(offset)]
                     [current.requested_location];
        const bool blocked_by_agent =
            current.requested_location != current.location && occupant >= 0 &&
            occupant != static_cast<int>(agent) &&
            realized.location == current.location;
        if (blocked_by_agent) {
            ++blocked;
            blocker = occupant;
        }
    }
    const AgentFrame& first = trace[start][agent];
    const AgentFrame& last = trace.back()[agent];
    if (!last.assigned || last.externally_delayed ||
        !grid.is_free(last.location) || first.remaining_cost < 0 ||
        last.remaining_cost < 0) {
        return {};
    }
    const int progress = first.remaining_cost - last.remaining_cost;
    const bool jammed = blocked >= config.minimum_blocked_transitions &&
                        near_door >= config.minimum_near_door_transitions &&
                        progress <= config.maximum_progress;
    const int location = trace.back()[agent].location;
    return {jammed, blocked, door_field.door_cells[location],
            door_field.approach_cells[location], blocker};
}

inline int find_root(std::vector<int>& parents, int node) {
    int root = node;
    while (parents[root] != root) root = parents[root];
    while (parents[node] != node) {
        const int next = parents[node];
        parents[node] = root;
        node = next;
    }
    return root;
}

inline std::vector<int> largest_component(
        const std::vector<AgentEvidence>& evidence, int door) {
    const int agents = static_cast<int>(evidence.size());
    std::vector<int> parents(static_cast<std::size_t>(agents));
    std::vector<int> sizes(static_cast<std::size_t>(agents), 1);
    for (int agent = 0; agent < agents; ++agent) parents[agent] = agent;
    for (int agent = 0; agent < agents; ++agent) {
        const int blocker = evidence[agent].blocker_agent;
        if (!evidence[agent].jammed || evidence[agent].door_cell != door ||
            blocker < 0 || blocker >= agents || !evidence[blocker].jammed ||
            evidence[blocker].door_cell != door) {
            continue;
        }
        int lhs = find_root(parents, agent);
        int rhs = find_root(parents, blocker);
        if (lhs == rhs) continue;
        if (sizes[lhs] < sizes[rhs]) std::swap(lhs, rhs);
        parents[rhs] = lhs;
        sizes[lhs] += sizes[rhs];
    }
    int best_root = -1;
    for (int agent = 0; agent < agents; ++agent) {
        if (!evidence[agent].jammed || evidence[agent].door_cell != door) continue;
        const int root = find_root(parents, agent);
        if (best_root < 0 || sizes[root] > sizes[best_root]) best_root = root;
    }
    std::vector<int> component;
    for (int agent = 0; agent < agents; ++agent) {
        if (best_root >= 0 && evidence[agent].jammed &&
            evidence[agent].door_cell == door &&
            find_root(parents, agent) == best_root) {
            component.push_back(agent);
        }
    }
    return component;
}

inline bool contains_wait_cycle(const std::vector<AgentEvidence>& evidence,
                                const std::vector<int>& component) {
    std::vector<std::uint8_t> selected(evidence.size(), 0);
    std::vector<int> visit_stamp(evidence.size(), 0);
    for (int agent : component) selected[agent] = 1;
    int stamp = 0;
    for (int start : component) {
        ++stamp;
        int agent = start;
        while (agent >= 0 && agent < static_cast<int>(evidence.size()) &&
               selected[agent] && visit_stamp[agent] == 0) {
            visit_stamp[agent] = stamp;
            agent = evidence[agent].blocker_agent;
        }
        if (agent >= 0 && agent < static_cast<int>(evidence.size()) &&
            selected[agent] && visit_stamp[agent] == stamp) {
            return true;
        }
    }
    return false;
}

}  // namespace detail

inline JamReport detect(const Lacam::Grid& grid,
                        const std::vector<int>& doors, const Trace& trace,
                        const DetectorConfig& config = {}) {
    JamReport report;
    if (!detail::is_valid_config(config) || doors.empty() ||
        trace.size() < static_cast<std::size_t>(
                           config.history_transitions + 1)) {
        return report;
    }
    const std::size_t start = trace.size() -
        static_cast<std::size_t>(config.history_transitions + 1);
    const std::size_t agents = trace.back().size();
    if (!detail::has_consistent_shape(trace, start, agents)) return report;
    const detail::DoorField door_field =
        detail::build_door_field(grid, doors);
    const std::vector<std::vector<int>> occupancy =
        detail::build_occupancy(grid, trace, start);
    report.observed_transitions = config.history_transitions;
    std::vector<detail::AgentEvidence> evidence(agents);
    for (std::size_t agent = 0; agent < agents; ++agent) {
        evidence[agent] = detail::analyze_agent(
            grid, trace, start, agent, door_field, occupancy, config);
    }
    for (int door : doors) {
        const std::vector<int> component =
            detail::largest_component(evidence, door);
        if (component.size() > report.agent_ids.size()) {
            report.door_cell = door;
            report.agent_ids = component;
        }
    }
    report.detected = report.door_cell >= 0 &&
        static_cast<int>(report.agent_ids.size()) >=
        config.minimum_jammed_agents;
    if (!report.detected) return report;
    for (int agent : report.agent_ids) {
        report.blocked_agent_transitions +=
            evidence[agent].blocked_transitions;
        report.approach_cells.push_back(evidence[agent].approach_cell);
    }
    report.has_wait_cycle =
        detail::contains_wait_cycle(evidence, report.agent_ids);
    const int extra_agents = static_cast<int>(report.agent_ids.size()) -
        config.minimum_jammed_agents;
    report.recommended_horizon = std::min(
        config.maximum_recovery_horizon,
        config.minimum_recovery_horizon +
            config.extra_steps_per_agent * std::max(0, extra_agents));
    return report;
}

}  // namespace DoorJam
}  // namespace DPFork
