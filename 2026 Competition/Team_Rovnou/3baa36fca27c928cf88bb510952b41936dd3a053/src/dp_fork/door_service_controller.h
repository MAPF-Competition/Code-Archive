#pragma once

#include <algorithm>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "door_jam_recovery.h"
#include "door_service_runtime.h"

namespace DPFork {
namespace DoorJam {

inline constexpr long long kMinimumServiceRecoveryBudgetUs = 250000;
inline constexpr long long kProductionServiceReturnReserveUs = 250000;
inline constexpr int kMaximumServiceRecoveryAgents = 400;
inline constexpr int kMaximumServiceRecoveryCells = 20000;
inline constexpr int kMinimumProductionDoorQueue = 6;
inline constexpr int kMaximumProductionDoorLeases = 1;
inline constexpr int kProductionServiceRecoveryHorizon = 512;
inline constexpr int kProductionMaximumLnsIterationsPerWorker = 0;

inline long long production_service_search_budget_us(
        long long remaining_budget_us) {
    return std::max(
        0LL, remaining_budget_us - kProductionServiceReturnReserveUs);
}

inline int production_service_search_workers(int hardware_threads) {
    return std::max(1, hardware_threads);
}

inline int production_service_search_workers() {
    return production_service_search_workers(
        static_cast<int>(std::thread::hardware_concurrency()));
}

inline DetectorConfig production_service_detector_config() {
    return {/*history_transitions=*/8,
            /*minimum_blocked_transitions=*/12,
            /*minimum_near_door_transitions=*/12,
            /*minimum_jammed_agents=*/kMinimumProductionDoorQueue,
            /*door_radius=*/8,
            /*maximum_progress=*/1,
            /*minimum_service_stall_transitions=*/6,
            /*maximum_service_transitions=*/2,
            /*minimum_recovery_horizon=*/48,
            /*maximum_recovery_horizon=*/256,
            /*extra_steps_per_agent=*/2};
}

inline RecoveryConfig production_service_recovery_config() {
    return {/*minimum_horizon=*/kProductionServiceRecoveryHorizon,
            /*maximum_horizon=*/kProductionServiceRecoveryHorizon,
            /*minimum_phase_horizon=*/24,
            /*minimum_staging_distance=*/3,
            /*neighbor_size=*/4,
            /*minimum_queue_agents=*/kMinimumProductionDoorQueue,
            /*minimum_queue_reduction_percent=*/50};
}

inline DoorLeaseConfig production_door_lease_config() {
    return {/*minimum_clearance_horizon=*/kProductionServiceRecoveryHorizon,
            /*maximum_clearance_horizon=*/kProductionServiceRecoveryHorizon,
            /*clearance_padding_steps=*/12,
            /*service_steps_per_agent=*/4,
            /*minimum_phase_services=*/2,
            /*maximum_idle_windows=*/8,
            /*minimum_queue_agents=*/kMinimumProductionDoorQueue,
            /*maximum_active_leases=*/kMaximumProductionDoorLeases,
            /*local_agent_radius=*/16,
            /*clearance_exit_distance=*/6,
            /*maximum_local_agents=*/64,
            /*maximum_lns_iterations_per_worker=*/
                kProductionMaximumLnsIterationsPerWorker,
            /*search_workers=*/production_service_search_workers(),
            /*maximum_phase_services=*/kDefaultMaximumPhaseServices,
            /*maximum_opposing_wait_windows=*/
                kDefaultMaximumOpposingWaitWindows};
}

struct ServiceControllerState {
    std::shared_ptr<const ServiceGeometry> geometry;
    RuntimeState runtime;
    JamReport report;
    std::vector<JamReport> reports;
    std::vector<DoorServiceLease> leases;
    long long physical_services = 0;
    long long lease_switches = 0;
    long long completed_leases = 0;
    long long aborted_leases = 0;
};

struct ServiceRecoveryAttempt {
    bool budget_eligible = false;
    bool committed_queue_improved = false;
    bool committed_queue_safe = false;
    int incumbent_committed_queue = -1;
    int recovery_committed_queue = -1;
    int executor_committed_services = 0;
    int lease_door = -1;
    LeasePhase lease_phase = LeasePhase::kAborted;
    int phase_service_target = 0;
    int first_wait_windows = 0;
    int second_wait_windows = 0;
    RecoveryResult recovery;
};

inline bool executor_progress_certified(int committed_services,
                                        bool queue_improved) {
    return committed_services > 0 || queue_improved;
}

inline ServiceControllerState consume_recovery_evidence(
        const ServiceControllerState& current, bool recovery_committed) {
    (void)recovery_committed;
    return current;
}

inline bool geometry_matches(const ServiceControllerState& state,
                             const Lacam::Grid& grid,
                             const std::vector<int>& doors) {
    return state.geometry && state.geometry->cells == grid.cells() &&
           state.geometry->doors == doors;
}

inline ServiceControllerState observe_service_controller(
        const ServiceControllerState& current, const Lacam::Grid& grid,
        const std::vector<int>& doors,
        const std::vector<RuntimeAgent>& agents, int timestep,
        const DetectorConfig& detector_config = {},
        const DoorLeaseConfig& lease_config = {}) {
    ServiceControllerState next;
    next.geometry = geometry_matches(current, grid, doors)
        ? current.geometry
        : std::make_shared<const ServiceGeometry>(
              build_service_geometry(grid, doors));
    next.runtime = observe_runtime(
        current.runtime, agents, timestep,
        static_cast<std::size_t>(detector_config.history_transitions + 1));
    next.report = detect_service_stall(
        grid, *next.geometry, next.runtime.trace, detector_config);
    next.reports = detect_service_stalls(
        grid, *next.geometry, next.runtime.trace, detector_config);
    const bool continuing_episode = current.runtime.last_timestep < timestep &&
        current.runtime.agent_count == static_cast<int>(agents.size());
    if (!continuing_episode) return next;
    next.physical_services = current.physical_services;
    next.lease_switches = current.lease_switches;
    next.completed_leases = current.completed_leases;
    next.aborted_leases = current.aborted_leases;
    for (const DoorServiceLease& lease : current.leases) {
        const LeaseObservation observation = make_lease_observation(
            grid, next.runtime.trace, lease, timestep,
            detector_config.door_radius);
        const DoorServiceLease advanced = advance_service_lease(
            lease, observation, lease_config);
        next.physical_services += std::max(
            0, advanced.total_services - lease.total_services);
        next.lease_switches += std::max(
            0, advanced.phase_switches - lease.phase_switches);
        if (advanced.active) next.leases.push_back(advanced);
        else if (advanced.phase == LeasePhase::kComplete)
            ++next.completed_leases;
        else if (advanced.phase == LeasePhase::kAborted)
            ++next.aborted_leases;
    }
    return next;
}

inline bool has_active_lease(const std::vector<DoorServiceLease>& leases,
                             int door) {
    return std::any_of(
        leases.begin(), leases.end(), [&](const DoorServiceLease& lease) {
            return lease.active && lease.door_cell == door;
        });
}

inline bool more_urgent_report(const JamReport& left,
                               const JamReport& right) {
    if (left.service_stall_transitions != right.service_stall_transitions) {
        return left.service_stall_transitions > right.service_stall_transitions;
    }
    if (left.demand_agent_transitions != right.demand_agent_transitions) {
        return left.demand_agent_transitions > right.demand_agent_transitions;
    }
    return left.door_cell < right.door_cell;
}

inline ServiceControllerState activate_detected_service_leases(
        const ServiceControllerState& current, const Lacam::Grid& grid,
        const Lacam::Config& starts, const std::vector<int>& goals,
        int timestep, const DoorLeaseConfig& config = {}) {
    ServiceControllerState next = current;
    std::vector<JamReport> reports = current.reports;
    std::sort(reports.begin(), reports.end(), more_urgent_report);
    for (const JamReport& report : reports) {
        if (static_cast<int>(next.leases.size()) >=
                config.maximum_active_leases ||
            has_active_lease(next.leases, report.door_cell)) {
            continue;
        }
        const DoorServiceLease lease = start_service_lease_from_report(
            grid, starts, goals, report, timestep, config);
        if (lease.active) next.leases.push_back(lease);
    }
    return next;
}

inline bool recovery_problem_is_bounded(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        long long remaining_budget_us) {
    return remaining_budget_us >= kMinimumServiceRecoveryBudgetUs &&
           static_cast<int>(starts.size()) <= kMaximumServiceRecoveryAgents &&
           grid.cells() <= kMaximumServiceRecoveryCells;
}

inline ServiceRecoveryAttempt attempt_service_recovery(
        const ServiceControllerState& state, const Lacam::Grid& grid,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen, std::uint32_t seed,
        long long remaining_budget_us,
        const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {}) {
    ServiceRecoveryAttempt attempt;
    attempt.budget_eligible = state.report.service_stalled &&
        recovery_problem_is_bounded(grid, starts, remaining_budget_us);
    if (!attempt.budget_eligible ||
        !service_goals_match(state.runtime.trace, state.report, goals)) {
        return attempt;
    }
    attempt.recovery = recover_from_report(
        grid, state.report, starts, goals, frozen, seed, detector_config,
        recovery_config);
    return attempt;
}

inline ServiceRecoveryAttempt attempt_lease_recovery(
        const DoorServiceLease& lease, const Lacam::Grid& grid,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen, std::uint32_t seed,
        long long remaining_budget_us, int committed_steps,
        const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {},
        const DoorLeaseConfig& lease_config = {}) {
    ServiceRecoveryAttempt attempt;
    attempt.lease_door = lease.door_cell;
    attempt.lease_phase = lease.phase;
    attempt.phase_service_target = lease.phase_service_target;
    attempt.first_wait_windows = lease.first_wait_windows;
    attempt.second_wait_windows = lease.second_wait_windows;
    const long long search_budget_us =
        production_service_search_budget_us(remaining_budget_us);
    attempt.budget_eligible = lease.active &&
        recovery_problem_is_bounded(grid, starts, search_budget_us);
    if (!attempt.budget_eligible) return attempt;
    attempt.recovery = recover_lease_phase(
        grid, lease, starts, goals, frozen, seed, search_budget_us,
        service_search_workers(lease_config), committed_steps, detector_config,
        recovery_config, lease_config);
    return attempt;
}

inline std::vector<std::vector<Lacam::Action>> committed_recovery_actions(
        const RecoveryResult& recovery, int steps) {
    std::vector<std::vector<Lacam::Action>> actions;
    if (!recovery.applied || recovery.paths.empty() || steps <= 0) {
        return actions;
    }
    int available = steps;
    for (const WLns::Path& path : recovery.paths) {
        if (path.empty()) return {};
        available = std::min(
            available, static_cast<int>(path.size()) - 1);
    }
    if (available <= 0) return {};
    actions.resize(recovery.paths.size());
    for (std::size_t agent = 0; agent < recovery.paths.size(); ++agent) {
        actions[agent].reserve(static_cast<std::size_t>(available));
        for (int tick = 1; tick <= available; ++tick) {
            actions[agent].push_back(Lacam::action_of(
                recovery.paths[agent][tick - 1],
                recovery.paths[agent][tick]));
        }
    }
    return actions;
}

}  // namespace DoorJam
}  // namespace DPFork
