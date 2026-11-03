#pragma once

// Executor-causal door service detector. Unlike the wait-for detector, this
// does not require head-on intent. It observes actual locations at planner
// boundaries and fires when cross-door demand persists without a physical side
// change. A delayed door occupant removes that transition from planner-owned
// evidence, so the recovery never claims a delay it cannot control.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "door_jam_horizon.h"

namespace DPFork {
namespace DoorJam {

struct ServiceGeometry {
    int cells = -1;
    std::vector<int> doors;
    detail::DoorField field;
};

inline ServiceGeometry build_service_geometry(
        const Lacam::Grid& grid, const std::vector<int>& doors) {
    ServiceGeometry geometry;
    geometry.cells = grid.cells();
    for (int door : doors) {
        if (!grid.is_free(door)) continue;
        geometry.doors.push_back(door);
    }
    geometry.field = detail::build_door_field(grid, geometry.doors);
    return geometry;
}

namespace service_detail {

struct DoorServiceEvidence {
    int door_cell = -1;
    int demand_agent_transitions = 0;
    int stall_transitions = 0;
    int service_transitions = 0;
    int delay_blocked_transitions = 0;
    std::vector<int> agent_ids;
    std::vector<int> approach_cells;
};

inline bool is_valid_config(const DetectorConfig& config) {
    return config.history_transitions > 0 &&
           config.minimum_service_stall_transitions > 0 &&
           config.minimum_service_stall_transitions <=
               config.history_transitions &&
           config.maximum_service_transitions >= 0 &&
           config.minimum_jammed_agents > 0 && config.door_radius >= 0 &&
           config.minimum_recovery_horizon > 0 &&
           config.maximum_recovery_horizon >=
               config.minimum_recovery_horizon &&
           config.extra_steps_per_agent >= 0;
}

inline bool has_delayed_occupant(const Frame& frame, int door) {
    for (const AgentFrame& agent : frame) {
        if (agent.location == door && agent.externally_delayed) return true;
    }
    return false;
}

inline bool has_cross_door_demand(const Lacam::Grid& grid,
                                  const detail::DoorField& field,
                                  const AgentFrame& agent, int door,
                                  int radius) {
    if (!agent.assigned || agent.externally_delayed ||
        !grid.is_free(agent.location) || !grid.is_free(agent.goal_location) ||
        agent.location == agent.goal_location) {
        return false;
    }
    if (field.door_cells[agent.location] != door ||
        field.distances[agent.location] > radius) {
        return false;
    }
    const int current_side = field.approach_cells[agent.location];
    const int goal_side = field.approach_cells[agent.goal_location];
    return goal_side >= 0 &&
        (agent.location == door ||
         (current_side >= 0 && current_side != goal_side));
}

inline std::vector<int> demand_agents(const Lacam::Grid& grid,
                                      const detail::DoorField& field,
                                      const Frame& frame, int door,
                                      int radius) {
    std::vector<int> agents;
    for (std::size_t agent = 0; agent < frame.size(); ++agent) {
        if (has_cross_door_demand(grid, field, frame[agent], door, radius)) {
            agents.push_back(static_cast<int>(agent));
        }
    }
    return agents;
}

inline int count_services(const detail::DoorField& field, int door,
                          const Trace& trace, std::size_t start) {
    const std::size_t agents = trace.back().size();
    std::vector<int> last_side(agents, -1);
    int services = 0;
    for (std::size_t tick = start; tick < trace.size(); ++tick) {
        for (std::size_t agent = 0; agent < agents; ++agent) {
            const int location = trace[tick][agent].location;
            if (location < 0 ||
                location >= static_cast<int>(field.approach_cells.size())) {
                continue;
            }
            const int side = field.approach_cells[location];
            if (field.door_cells[location] != door) {
                last_side[agent] = -1;
                continue;
            }
            if (side < 0) continue;
            if (last_side[agent] >= 0 && last_side[agent] != side) ++services;
            last_side[agent] = side;
        }
    }
    return services;
}

inline DoorServiceEvidence analyze_door(
        const Lacam::Grid& grid, int door, const detail::DoorField& field,
        const Trace& trace,
        std::size_t start, const DetectorConfig& config) {
    DoorServiceEvidence evidence;
    evidence.door_cell = door;
    std::vector<int> latest_demand;
    for (int offset = 0; offset < config.history_transitions; ++offset) {
        const Frame& frame = trace[start + static_cast<std::size_t>(offset)];
        const Frame& next = trace[start + static_cast<std::size_t>(offset + 1)];
        const std::vector<int> demand = demand_agents(
            grid, field, frame, door, config.door_radius);
        evidence.demand_agent_transitions += static_cast<int>(demand.size());
        const bool delay_blocked = has_delayed_occupant(frame, door) ||
                                   has_delayed_occupant(next, door);
        if (delay_blocked) {
            ++evidence.delay_blocked_transitions;
            latest_demand.clear();
            continue;
        }
        latest_demand = demand;
        if (static_cast<int>(demand.size()) >= config.minimum_jammed_agents) {
            ++evidence.stall_transitions;
        }
    }
    evidence.service_transitions = count_services(field, door, trace, start);
    for (int agent : latest_demand) {
        evidence.agent_ids.push_back(agent);
        const int location = trace.back()[agent].location;
        evidence.approach_cells.push_back(
            grid.is_free(location) ? field.approach_cells[location] : -1);
    }
    return evidence;
}

inline bool is_better(const DoorServiceEvidence& candidate,
                      const DoorServiceEvidence& incumbent) {
    if (candidate.stall_transitions != incumbent.stall_transitions) {
        return candidate.stall_transitions > incumbent.stall_transitions;
    }
    if (candidate.demand_agent_transitions !=
        incumbent.demand_agent_transitions) {
        return candidate.demand_agent_transitions >
               incumbent.demand_agent_transitions;
    }
    return candidate.delay_blocked_transitions >
           incumbent.delay_blocked_transitions;
}

inline bool is_service_stalled(const DoorServiceEvidence& evidence,
                               const DetectorConfig& config) {
    return evidence.stall_transitions >=
               config.minimum_service_stall_transitions &&
           evidence.service_transitions <=
               config.maximum_service_transitions &&
           static_cast<int>(evidence.agent_ids.size()) >=
               config.minimum_jammed_agents;
}

inline int recovery_horizon(int agents, const DetectorConfig& config) {
    const int extra_agents = agents - config.minimum_jammed_agents;
    return std::min(
        config.maximum_recovery_horizon,
        config.minimum_recovery_horizon +
            config.extra_steps_per_agent * std::max(0, extra_agents));
}

}  // namespace service_detail

inline JamReport service_report(
        service_detail::DoorServiceEvidence evidence,
        const DetectorConfig& config) {
    JamReport report;
    const bool stalled = service_detail::is_service_stalled(evidence, config);
    report.door_cell = evidence.door_cell;
    report.observed_transitions = config.history_transitions;
    report.demand_agent_transitions = evidence.demand_agent_transitions;
    report.service_stall_transitions = evidence.stall_transitions;
    report.service_transitions = evidence.service_transitions;
    report.delay_blocked_transitions = evidence.delay_blocked_transitions;
    report.agent_ids = std::move(evidence.agent_ids);
    report.approach_cells = std::move(evidence.approach_cells);
    report.service_stalled = stalled;
    report.detected = report.service_stalled;
    if (report.detected) {
        report.recommended_horizon = service_detail::recovery_horizon(
            static_cast<int>(report.agent_ids.size()), config);
    }
    return report;
}

inline std::vector<JamReport> detect_service_stalls(
        const Lacam::Grid& grid, const ServiceGeometry& geometry,
        const Trace& trace, const DetectorConfig& config = {}) {
    std::vector<JamReport> reports;
    if (!service_detail::is_valid_config(config) ||
        geometry.cells != grid.cells() || geometry.doors.empty() ||
        trace.size() < static_cast<std::size_t>(config.history_transitions + 1)) {
        return reports;
    }
    const std::size_t start = trace.size() -
        static_cast<std::size_t>(config.history_transitions + 1);
    if (!detail::has_consistent_shape(trace, start, trace.back().size())) {
        return reports;
    }
    for (int door : geometry.doors) {
        auto evidence = service_detail::analyze_door(
            grid, door, geometry.field, trace, start, config);
        if (service_detail::is_service_stalled(evidence, config)) {
            reports.push_back(service_report(std::move(evidence), config));
        }
    }
    return reports;
}

inline std::vector<JamReport> detect_service_stalls(
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const Trace& trace, const DetectorConfig& config = {}) {
    return detect_service_stalls(
        grid, build_service_geometry(grid, doors), trace, config);
}

inline JamReport detect_service_stall(
        const Lacam::Grid& grid, const ServiceGeometry& geometry,
        const Trace& trace, const DetectorConfig& config = {}) {
    JamReport report;
    if (!service_detail::is_valid_config(config) ||
        geometry.cells != grid.cells() || geometry.doors.empty() ||
        trace.size() < static_cast<std::size_t>(config.history_transitions + 1)) {
        return report;
    }
    const std::size_t start = trace.size() -
        static_cast<std::size_t>(config.history_transitions + 1);
    if (!detail::has_consistent_shape(trace, start, trace.back().size())) {
        return report;
    }
    service_detail::DoorServiceEvidence best;
    bool has_evidence = false;
    for (int door : geometry.doors) {
        auto candidate = service_detail::analyze_door(
            grid, door, geometry.field, trace, start, config);
        if (!has_evidence || service_detail::is_better(candidate, best)) {
            best = std::move(candidate);
            has_evidence = true;
        }
    }
    const auto stalled = detect_service_stalls(grid, geometry, trace, config);
    if (stalled.empty()) return service_report(std::move(best), config);
    JamReport selected = stalled.front();
    for (const JamReport& candidate : stalled) {
        if (candidate.service_stall_transitions >
                selected.service_stall_transitions ||
            (candidate.service_stall_transitions ==
                 selected.service_stall_transitions &&
             candidate.demand_agent_transitions >
                 selected.demand_agent_transitions)) {
            selected = candidate;
        }
    }
    return selected;
}

inline JamReport detect_service_stall(
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const Trace& trace, const DetectorConfig& config = {}) {
    return detect_service_stall(
        grid, build_service_geometry(grid, doors), trace, config);
}

}  // namespace DoorJam
}  // namespace DPFork
