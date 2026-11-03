#pragma once

// Persistent, value-oriented ownership for a congested one-wide door.
// The planner may publish only a short commit block, but the direction lease
// survives across planner boundaries until physical side-change receipts show
// that both queues have received service.  No alternate door is required.

#include <algorithm>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include "door_jam_horizon.h"

namespace DPFork {
namespace DoorJam {

inline constexpr int kDefaultMaximumPhaseServices = 8;
inline constexpr int kDefaultMaximumOpposingWaitWindows = 8;

enum class LeasePhase {
    kServeFirst,
    kServeSecond,
    kComplete,
    kAborted,
};

inline const char* lease_phase_name(LeasePhase phase) {
    switch (phase) {
        case LeasePhase::kServeFirst: return "first";
        case LeasePhase::kServeSecond: return "second";
        case LeasePhase::kComplete: return "complete";
        case LeasePhase::kAborted: return "aborted";
    }
    return "aborted";
}

struct DoorLeaseConfig {
    int minimum_clearance_horizon = 96;
    int maximum_clearance_horizon = 256;
    int clearance_padding_steps = 12;
    int service_steps_per_agent = 4;
    int minimum_phase_services = 2;
    int maximum_idle_windows = 8;
    int minimum_queue_agents = 2;
    int maximum_active_leases = 4;
    int local_agent_radius = 16;
    int clearance_exit_distance = 6;
    int maximum_local_agents = 64;
    // Zero means deadline-bounded anytime search.
    int maximum_lns_iterations_per_worker = 1;
    int search_workers = 0;
    int maximum_phase_services = kDefaultMaximumPhaseServices;
    int maximum_opposing_wait_windows =
        kDefaultMaximumOpposingWaitWindows;
};

struct LeaseObservation {
    int timestep = -1;
    int first_demand = 0;
    int second_demand = 0;
    int services_to_first = 0;
    int services_to_second = 0;
};

struct DoorServiceLease {
    bool active = false;
    int door_cell = -1;
    int first_approach = -1;
    int second_approach = -1;
    int favored_approach = -1;
    int planned_horizon = 0;
    int started_timestep = -1;
    int last_timestep = -1;
    int phase_services = 0;
    int total_services = 0;
    int idle_windows = 0;
    int phase_switches = 0;
    int phase_service_target = 0;
    int first_wait_windows = 0;
    int second_wait_windows = 0;
    LeasePhase phase = LeasePhase::kAborted;
};

inline bool valid_door_lease_config(const DoorLeaseConfig& config) {
    return config.minimum_clearance_horizon > 0 &&
           config.maximum_clearance_horizon >=
               config.minimum_clearance_horizon &&
           config.clearance_padding_steps >= 0 &&
           config.service_steps_per_agent > 0 &&
           config.minimum_phase_services > 0 &&
           config.maximum_idle_windows > 0 &&
           config.minimum_queue_agents > 0 &&
           config.maximum_active_leases > 0 && config.local_agent_radius > 0 &&
           config.clearance_exit_distance > 0 &&
           config.clearance_exit_distance <= config.local_agent_radius &&
           config.maximum_local_agents >= config.minimum_queue_agents &&
           config.maximum_lns_iterations_per_worker >= 0 &&
           config.search_workers >= 0 &&
           config.maximum_phase_services >= config.minimum_phase_services &&
           config.maximum_opposing_wait_windows > 0;
}

inline int resolve_service_search_workers(int requested,
                                          int hardware_threads) {
    const int resolved = requested > 0 ? requested : hardware_threads;
    return std::max(1, resolved);
}

inline int service_search_workers(const DoorLeaseConfig& config) {
    const unsigned hardware = std::thread::hardware_concurrency();
    return resolve_service_search_workers(
        config.search_workers, hardware == 0 ? 1 : static_cast<int>(hardware));
}

inline int adaptive_clearance_horizon(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const JamReport& report, const DoorLeaseConfig& config = {}) {
    if (!valid_door_lease_config(config) || !grid.is_free(report.door_cell) ||
        report.agent_ids.empty()) {
        return 0;
    }
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{report.door_cell});
    int tail_distance = 0;
    int queued_agents = 0;
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size()) {
            return 0;
        }
        const int location = starts[agent].loc;
        if (!grid.is_free(location) || field.distances[location] < 0) continue;
        tail_distance = std::max(tail_distance, field.distances[location]);
        ++queued_agents;
    }
    if (queued_agents < config.minimum_queue_agents) return 0;
    const int one_direction = tail_distance + config.clearance_padding_steps +
        queued_agents * config.service_steps_per_agent;
    const int requested = 2 * one_direction;
    return std::clamp(requested, config.minimum_clearance_horizon,
                      config.maximum_clearance_horizon);
}

inline DoorServiceLease start_service_lease(
        int door, int first_approach, int second_approach, int horizon,
        int timestep, const DoorLeaseConfig& config = {}) {
    if (!valid_door_lease_config(config) || door < 0 || first_approach < 0 ||
        second_approach < 0 || first_approach == second_approach ||
        horizon < config.minimum_clearance_horizon || timestep < 0) {
        return {};
    }
    return {true, door, first_approach, second_approach, first_approach,
            std::min(horizon, config.maximum_clearance_horizon), timestep,
            timestep, 0, 0, 0, 0, config.minimum_phase_services, 0, 0,
            LeasePhase::kServeFirst};
}

inline int occupied_door_destination(
        const detail::DoorField& field, const Lacam::Config& starts,
        const std::vector<int>& goals, const JamReport& report) {
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size() ||
            static_cast<std::size_t>(agent) >= goals.size() ||
            starts[agent].loc != report.door_cell) {
            continue;
        }
        const int destination = field.approach_cells[goals[agent]];
        if (destination >= 0) return destination;
    }
    return -1;
}

inline std::pair<int, int> ordered_lease_approaches(
        const std::pair<int, int>& busiest, int occupied_destination) {
    if (occupied_destination < 0 || occupied_destination == busiest.first) {
        return busiest;
    }
    if (occupied_destination == busiest.second) {
        return {busiest.second, busiest.first};
    }
    return {occupied_destination, busiest.first};
}

inline std::vector<int> destination_approach_counts(
        const detail::DoorField& field, const Lacam::Config& starts,
        const std::vector<int>& goals, const JamReport& report) {
    std::vector<int> counts(field.distances.size(), 0);
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size() ||
            static_cast<std::size_t>(agent) >= goals.size()) {
            continue;
        }
        const int destination = field.approach_cells[goals[agent]];
        if (destination >= 0 && starts[agent].loc != goals[agent]) {
            ++counts[destination];
        }
    }
    return counts;
}

inline std::pair<int, int> two_busiest_approaches(
        const std::vector<int>& counts) {
    int first = -1;
    int second = -1;
    for (int cell = 0; cell < static_cast<int>(counts.size()); ++cell) {
        if (counts[cell] <= 0) continue;
        if (first < 0 || counts[cell] > counts[first]) {
            second = first;
            first = cell;
        } else if (second < 0 || counts[cell] > counts[second]) {
            second = cell;
        }
    }
    return {first, second};
}

inline DoorServiceLease start_service_lease_from_report(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals, const JamReport& report, int timestep,
        const DoorLeaseConfig& config = {}) {
    const int horizon = adaptive_clearance_horizon(
        grid, starts, report, config);
    if (horizon <= 0 || goals.size() != starts.size()) return {};
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{report.door_cell});
    const auto busiest = two_busiest_approaches(
        destination_approach_counts(field, starts, goals, report));
    const auto approaches = ordered_lease_approaches(
        busiest, occupied_door_destination(field, starts, goals, report));
    return start_service_lease(
        report.door_cell, approaches.first, approaches.second, horizon,
        timestep, config);
}

inline DoorServiceLease finish_service_lease(
        const DoorServiceLease& current, int timestep, LeasePhase phase) {
    DoorServiceLease next = current;
    next.active = false;
    next.last_timestep = timestep;
    next.phase = phase;
    return next;
}

inline DoorServiceLease switch_service_phase(
        const DoorServiceLease& current, int timestep) {
    DoorServiceLease next = current;
    next.phase = current.phase == LeasePhase::kServeFirst
        ? LeasePhase::kServeSecond
        : LeasePhase::kServeFirst;
    next.favored_approach = next.phase == LeasePhase::kServeFirst
        ? current.first_approach
        : current.second_approach;
    next.last_timestep = timestep;
    next.phase_services = 0;
    next.idle_windows = 0;
    next.phase_service_target = 0;
    ++next.phase_switches;
    return next;
}

inline int next_wait_windows(int current, int demand, int services) {
    return demand > 0 && services == 0 ? current + 1 : 0;
}

inline int adaptive_phase_service_target(
        int current_target, int favored_demand,
        const DoorLeaseConfig& config) {
    const int observed_target = std::clamp(
        favored_demand, config.minimum_phase_services,
        config.maximum_phase_services);
    return std::max(current_target, observed_target);
}

inline std::string lease_policy_summary(int phase_service_target,
                                        int first_wait_windows,
                                        int second_wait_windows) {
    std::ostringstream output;
    output << "phase_target=" << phase_service_target
           << " wait_first=" << first_wait_windows
           << " wait_second=" << second_wait_windows;
    return output.str();
}

inline std::string lease_policy_summary(const DoorServiceLease& lease) {
    return lease_policy_summary(
        lease.phase_service_target, lease.first_wait_windows,
        lease.second_wait_windows);
}

inline DoorServiceLease advance_service_lease(
        const DoorServiceLease& current, const LeaseObservation& observation,
        const DoorLeaseConfig& config = {}) {
    if (!current.active || !valid_door_lease_config(config)) return current;
    if (observation.timestep <= current.last_timestep ||
        observation.first_demand < 0 || observation.second_demand < 0 ||
        observation.services_to_first < 0 ||
        observation.services_to_second < 0) {
        return finish_service_lease(
            current, observation.timestep, LeasePhase::kAborted);
    }
    if (observation.first_demand + observation.second_demand <
        config.minimum_queue_agents) {
        return finish_service_lease(
            current, observation.timestep, LeasePhase::kComplete);
    }

    const bool serving_first = current.phase == LeasePhase::kServeFirst;
    const int phase_receipts = serving_first
        ? observation.services_to_first
        : observation.services_to_second;
    DoorServiceLease next = current;
    next.last_timestep = observation.timestep;
    next.phase_services += phase_receipts;
    next.total_services += observation.services_to_first +
                           observation.services_to_second;
    next.idle_windows = phase_receipts > 0 ? 0 : current.idle_windows + 1;
    next.first_wait_windows = next_wait_windows(
        current.first_wait_windows, observation.first_demand,
        observation.services_to_first);
    next.second_wait_windows = next_wait_windows(
        current.second_wait_windows, observation.second_demand,
        observation.services_to_second);
    if (next.idle_windows > config.maximum_idle_windows) {
        return finish_service_lease(
            next, observation.timestep, LeasePhase::kAborted);
    }

    const int favored_demand = serving_first
        ? observation.first_demand
        : observation.second_demand;
    const int opposing_demand = serving_first
        ? observation.second_demand
        : observation.first_demand;
    next.phase_service_target = adaptive_phase_service_target(
        current.phase_service_target, favored_demand, config);
    const int opposing_wait_windows = serving_first
        ? next.second_wait_windows
        : next.first_wait_windows;
    const bool opposing_starved =
        opposing_wait_windows >= config.maximum_opposing_wait_windows &&
        next.phase_services >= config.minimum_phase_services;
    const bool phase_complete = favored_demand == 0 || opposing_starved ||
        next.phase_services >= next.phase_service_target;
    if (!phase_complete) return next;
    if (opposing_demand == 0) return next;
    return switch_service_phase(next, observation.timestep);
}

inline bool lease_agent_has_demand(
        const AgentFrame& agent, const detail::DoorField& field,
        const DoorServiceLease& lease, int door_radius, int& destination) {
    destination = -1;
    if (!agent.assigned || agent.externally_delayed ||
        agent.location < 0 || agent.goal_location < 0 ||
        agent.location >= static_cast<int>(field.distances.size()) ||
        agent.goal_location >= static_cast<int>(field.distances.size()) ||
        field.distances[agent.location] < 0 ||
        field.distances[agent.location] > door_radius ||
        agent.location == agent.goal_location) {
        return false;
    }
    const int current = field.approach_cells[agent.location];
    destination = field.approach_cells[agent.goal_location];
    if (agent.location != lease.door_cell &&
        (current < 0 || current == destination)) {
        return false;
    }
    return destination == lease.first_approach ||
           destination == lease.second_approach;
}

inline LeaseObservation make_lease_observation(
        const Lacam::Grid& grid, const Trace& trace,
        const DoorServiceLease& lease, int timestep, int door_radius) {
    LeaseObservation observation;
    if (trace.empty() || !lease.active) return observation;
    observation.timestep = timestep;
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{lease.door_cell});
    const Frame& latest = trace.back();
    for (const AgentFrame& agent : latest) {
        int destination = -1;
        if (!lease_agent_has_demand(
                agent, field, lease, door_radius, destination)) continue;
        if (destination == lease.first_approach) ++observation.first_demand;
        if (destination == lease.second_approach) ++observation.second_demand;
    }
    if (trace.size() < 2 || trace[trace.size() - 2].size() != latest.size()) {
        return observation;
    }
    const Frame& previous = trace[trace.size() - 2];
    for (std::size_t agent = 0; agent < latest.size(); ++agent) {
        if (previous[agent].externally_delayed || latest[agent].externally_delayed)
            continue;
        const int before = previous[agent].location;
        const int after = latest[agent].location;
        if (before < 0 || after < 0 ||
            before >= static_cast<int>(field.distances.size()) ||
            after >= static_cast<int>(field.distances.size()) ||
            std::min(field.distances[before], field.distances[after]) >
                door_radius) {
            continue;
        }
        const int before_side = field.approach_cells[before];
        const int after_side = field.approach_cells[after];
        if (before_side < 0 || after_side < 0 || before_side == after_side)
            continue;
        if (after_side == lease.first_approach) ++observation.services_to_first;
        if (after_side == lease.second_approach) ++observation.services_to_second;
    }
    return observation;
}

}  // namespace DoorJam
}  // namespace DPFork
