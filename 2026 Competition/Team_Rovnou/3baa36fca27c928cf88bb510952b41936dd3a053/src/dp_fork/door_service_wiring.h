#pragma once

#include <cstdint>
#include <ostream>
#include <vector>

#include "SharedEnv.h"
#include "delay_state.h"
#include "door_recovery_merge.h"
#include "door_service_controller.h"

namespace DPFork {
namespace DoorJam {

inline constexpr int kServiceLogCadenceTicks = 200;

struct ServiceWiringResult {
    ServiceControllerState controller;
    ServiceRecoveryAttempt attempt;
    std::vector<ServiceRecoveryAttempt> attempts;
    std::vector<std::vector<Action>> actions;
};

struct ServiceProblem {
    Lacam::Config starts;
    std::vector<int> goals;
    std::vector<std::uint8_t> frozen;
};

struct ServiceWiringState {
    ServiceControllerState controller;
    long long windows = 0;
    long long detections = 0;
    long long recoveries = 0;
    long long physical_services = 0;
    long long lns_iterations = 0;
};

struct EnvironmentServiceResult {
    ServiceWiringState state;
    ServiceRecoveryAttempt attempt;
    std::vector<ServiceRecoveryAttempt> attempts;
    std::vector<std::vector<Action>> actions;
};

inline std::vector<RuntimeAgent> make_runtime_agents(
        const SharedEnvironment* env, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen) {
    std::vector<RuntimeAgent> agents;
    if (env == nullptr || env->system_states.size() != goals.size() ||
        frozen.size() != goals.size()) {
        return agents;
    }
    agents.reserve(goals.size());
    for (std::size_t agent = 0; agent < goals.size(); ++agent) {
        const State& state = env->system_states[agent];
        const bool assigned = agent < env->goal_locations.size() &&
                              !env->goal_locations[agent].empty();
        agents.push_back({state.location, goals[agent], -1, assigned,
                          state.delay.inDelay || frozen[agent] != 0});
    }
    return agents;
}

inline std::vector<std::vector<Action>> framework_actions(
        const std::vector<std::vector<Lacam::Action>>& source) {
    std::vector<std::vector<Action>> actions(source.size());
    for (std::size_t agent = 0; agent < source.size(); ++agent) {
        actions[agent].reserve(source[agent].size());
        for (Lacam::Action action : source[agent]) {
            actions[agent].push_back(static_cast<Action>(action));
        }
    }
    return actions;
}

inline RecoveryActionRows recovery_actions(
        const std::vector<std::vector<Action>>& source) {
    RecoveryActionRows actions(source.size());
    for (std::size_t agent = 0; agent < source.size(); ++agent) {
        actions[agent].reserve(source[agent].size());
        for (Action action : source[agent]) {
            if (action == Action::FW) actions[agent].push_back(Lacam::FW);
            else if (action == Action::CR) actions[agent].push_back(Lacam::CR);
            else if (action == Action::CCR) actions[agent].push_back(Lacam::CCR);
            else if (action == Action::W) actions[agent].push_back(Lacam::W);
            else return {};
        }
    }
    return actions;
}

inline bool advance_service_state(const Lacam::Grid& grid,
                                  const Lacam::State& current,
                                  Action action, Lacam::State& next) {
    next = current;
    if (action == Action::CR) {
        next.ori = Lacam::rotate_cw(current.ori);
    } else if (action == Action::CCR) {
        next.ori = Lacam::rotate_ccw(current.ori);
    } else if (action == Action::FW) {
        next.loc = grid.forward_cell(current.loc, current.ori);
        if (next.loc < 0) return false;
    } else if (action != Action::W) {
        return false;
    }
    return true;
}

inline std::vector<std::vector<Action>> merge_recovery_actions(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<std::vector<Action>>& incumbent,
        const std::vector<std::vector<Action>>& recovery,
        const std::vector<int>& recovery_agents, int steps) {
    const RecoveryActionRows incumbent_recovery = recovery_actions(incumbent);
    const RecoveryActionRows candidate_recovery = recovery_actions(recovery);
    if (incumbent_recovery.size() != starts.size() ||
        candidate_recovery.size() != starts.size()) return {};
    return framework_actions(DoorJam::merge_recovery_actions(
        grid, starts, incumbent_recovery, candidate_recovery,
        recovery_agents, steps));
}

struct SimulatedServiceConfig {
    bool valid = false;
    Lacam::Config config;
};

inline SimulatedServiceConfig config_after_actions(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<std::vector<Action>>& actions, int steps) {
    if (actions.size() != starts.size() || steps <= 0) return {};
    Lacam::Config current = starts;
    for (int tick = 0; tick < steps; ++tick) {
        Lacam::Config next(starts.size());
        for (std::size_t agent = 0; agent < starts.size(); ++agent) {
            if (actions[agent].size() <= static_cast<std::size_t>(tick) ||
                !advance_service_state(
                    grid, current[agent], actions[agent][tick], next[agent])) {
                return {};
            }
        }
        current = std::move(next);
    }
    return {true, std::move(current)};
}

inline recovery_detail::ServiceProgress measure_action_service_progress(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<std::vector<Action>>& actions,
        const JamReport& report, int destination, int steps) {
    if (actions.size() != starts.size() || report.door_cell < 0 || steps <= 0) {
        return {};
    }
    std::vector<WLns::Path> paths(starts.size());
    Lacam::Config current = starts;
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        paths[agent].push_back(starts[agent]);
    }
    for (int tick = 0; tick < steps; ++tick) {
        Lacam::Config next(starts.size());
        for (std::size_t agent = 0; agent < starts.size(); ++agent) {
            if (actions[agent].size() <= static_cast<std::size_t>(tick) ||
                !advance_service_state(
                    grid, current[agent], actions[agent][tick], next[agent])) {
                return {};
            }
            paths[agent].push_back(next[agent]);
        }
        current = std::move(next);
    }
    const detail::DoorField field = detail::build_door_field(
        grid, {report.door_cell});
    return recovery_detail::measure_service_progress(
        field, report.door_cell, destination, report.agent_ids, paths, steps);
}

struct CommittedQueueComparison {
    bool improved = false;
    bool safe = false;
    int incumbent_queue = -1;
    int recovery_queue = -1;
};

inline CommittedQueueComparison compare_committed_queue(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<std::vector<Action>>& incumbent_actions,
        const std::vector<WLns::Path>& recovery_paths,
        const std::vector<int>& goals, const JamReport& report,
        int door_radius, int steps) {
    const SimulatedServiceConfig incumbent = config_after_actions(
        grid, starts, incumbent_actions, steps);
    if (!incumbent.valid || recovery_paths.size() != starts.size() ||
        report.door_cell < 0) return {};
    Lacam::Config recovery(starts.size());
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        if (recovery_paths[agent].size() <= static_cast<std::size_t>(steps)) {
            return {};
        }
        recovery[agent] = recovery_paths[agent][steps];
    }
    const detail::DoorField field = detail::build_door_field(
        grid, {report.door_cell});
    const int incumbent_queue = recovery_detail::queue_size(
        field, incumbent.config, goals, report, door_radius);
    const int recovery_queue = recovery_detail::queue_size(
        field, recovery, goals, report, door_radius);
    return {recovery_queue < incumbent_queue,
            recovery_queue <= incumbent_queue,
            incumbent_queue, recovery_queue};
}

inline CommittedQueueComparison compare_committed_action_queues(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<std::vector<Action>>& incumbent_actions,
        const std::vector<std::vector<Action>>& recovery_actions,
        const std::vector<int>& goals, const JamReport& report,
        int door_radius, int steps) {
    const SimulatedServiceConfig incumbent = config_after_actions(
        grid, starts, incumbent_actions, steps);
    const SimulatedServiceConfig recovery = config_after_actions(
        grid, starts, recovery_actions, steps);
    if (!incumbent.valid || !recovery.valid || report.door_cell < 0) return {};
    const detail::DoorField field = detail::build_door_field(
        grid, {report.door_cell});
    const int incumbent_queue = recovery_detail::queue_size(
        field, incumbent.config, goals, report, door_radius);
    const int recovery_queue = recovery_detail::queue_size(
        field, recovery.config, goals, report, door_radius);
    return {recovery_queue < incumbent_queue,
            recovery_queue <= incumbent_queue,
            incumbent_queue, recovery_queue};
}

inline std::vector<int> changed_action_agents(
        const std::vector<std::vector<Action>>& before,
        const std::vector<std::vector<Action>>& after) {
    std::vector<int> changed;
    if (before.size() != after.size()) return changed;
    for (std::size_t agent = 0; agent < before.size(); ++agent) {
        if (before[agent] != after[agent]) {
            changed.push_back(static_cast<int>(agent));
        }
    }
    return changed;
}

inline bool overlaps_owned_agents(
        const std::vector<int>& changed,
        const std::vector<std::uint8_t>& owned) {
    return std::any_of(changed.begin(), changed.end(), [&](int agent) {
        return agent >= 0 && static_cast<std::size_t>(agent) < owned.size() &&
               owned[agent] != 0;
    });
}

struct LeaseMergeAttempt {
    ServiceRecoveryAttempt attempt;
    std::vector<std::vector<Action>> actions;
    std::vector<int> changed_agents;
};

inline LeaseMergeAttempt evaluate_lease_merge(
        const DoorServiceLease& lease, const Lacam::Grid& grid,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen,
        const std::vector<std::vector<Action>>& incumbent_actions,
        int committed_steps, long long lease_budget, std::uint32_t seed,
        const DetectorConfig& detector, const RecoveryConfig& recovery_config,
        const DoorLeaseConfig& lease_config) {
    LeaseMergeAttempt result;
    result.attempt = attempt_lease_recovery(
        lease, grid, starts, goals, frozen, seed, lease_budget,
        committed_steps, detector, recovery_config, lease_config);
    if (result.attempt.recovery.planned_services <= 0) {
        return result;
    }
    const auto recovery = framework_actions(
        committed_recovery_actions(result.attempt.recovery, committed_steps));
    result.actions = merge_recovery_actions(
        grid, starts, incumbent_actions, recovery,
        result.attempt.recovery.report.agent_ids, committed_steps);
    if (result.actions.empty()) return result;
    const recovery_detail::ServiceProgress executor_progress =
        measure_action_service_progress(
            grid, starts, result.actions, result.attempt.recovery.report,
            lease.favored_approach, committed_steps);
    result.attempt.executor_committed_services =
        executor_progress.committed_services;
    const CommittedQueueComparison comparison =
        compare_committed_action_queues(
            grid, starts, incumbent_actions, result.actions, goals,
            result.attempt.recovery.report, detector.door_radius,
            committed_steps);
    result.attempt.committed_queue_improved = comparison.improved;
    result.attempt.committed_queue_safe = comparison.safe;
    result.attempt.incumbent_committed_queue = comparison.incumbent_queue;
    result.attempt.recovery_committed_queue = comparison.recovery_queue;
    if (!comparison.safe || !executor_progress_certified(
            executor_progress.committed_services, comparison.improved)) {
        result.attempt.executor_committed_services = 0;
        result.actions.clear();
        return result;
    }
    result.changed_agents = changed_action_agents(
        incumbent_actions, result.actions);
    if (result.changed_agents.empty()) {
        result.attempt.executor_committed_services = 0;
        result.actions.clear();
    }
    return result;
}

inline ServiceWiringResult evaluate_service_recovery(
        const ServiceControllerState& current, const SharedEnvironment* env,
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen,
        const std::vector<std::vector<Action>>& incumbent_actions,
        int committed_steps,
        long long remaining_budget_us, std::uint32_t seed) {
    ServiceWiringResult result;
    const DetectorConfig detector = production_service_detector_config();
    const std::vector<RuntimeAgent> runtime_agents =
        make_runtime_agents(env, goals, frozen);
    if (runtime_agents.empty()) return result;
    result.controller = observe_service_controller(
        current, grid, doors, runtime_agents, env->system_timestep, detector);
    const DoorLeaseConfig lease_config = production_door_lease_config();
    result.controller = activate_detected_service_leases(
        result.controller, grid, starts, goals, env->system_timestep,
        lease_config);
    std::vector<std::vector<Action>> merged_actions = incumbent_actions;
    std::vector<std::uint8_t> owned(starts.size(), 0);
    const int lease_count = static_cast<int>(result.controller.leases.size());
    for (int index = 0; index < lease_count; ++index) {
        const long long lease_budget = remaining_budget_us /
            std::max(1, lease_count - index);
        LeaseMergeAttempt merge = evaluate_lease_merge(
            result.controller.leases[index], grid, starts, goals, frozen,
            merged_actions, committed_steps, lease_budget,
            seed + static_cast<std::uint32_t>(index) * 2246822519u,
            detector, production_service_recovery_config(), lease_config);
        if (result.attempts.empty()) result.attempt = merge.attempt;
        if (merge.actions.empty() ||
            overlaps_owned_agents(merge.changed_agents, owned)) {
            result.attempts.push_back(std::move(merge.attempt));
            continue;
        }
        for (int agent : merge.changed_agents) owned[agent] = 1;
        merged_actions = std::move(merge.actions);
        result.attempts.push_back(merge.attempt);
        result.actions = merged_actions;
        remaining_budget_us = std::max(0LL, remaining_budget_us - lease_budget);
    }
    return result;
}

inline ServiceProblem make_service_problem(
        const SharedEnvironment* env,
        const std::vector<State>& planning_states) {
    ServiceProblem problem;
    if (env == nullptr || planning_states.size() !=
                              static_cast<std::size_t>(env->num_of_agents) ||
        env->goal_locations.size() != planning_states.size()) {
        return problem;
    }
    problem.starts.resize(planning_states.size());
    problem.goals.resize(planning_states.size());
    problem.frozen.resize(planning_states.size(), 0);
    for (std::size_t agent = 0; agent < planning_states.size(); ++agent) {
        int orientation = planning_states[agent].orientation;
        if (orientation < 0 || orientation > 3) orientation = 0;
        problem.starts[agent] = {planning_states[agent].location, orientation};
        problem.goals[agent] = env->goal_locations[agent].empty()
            ? planning_states[agent].location
            : env->goal_locations[agent].front().first;
        problem.frozen[agent] = DelayState::is_frozen_agent(
            static_cast<int>(agent)) ? 1 : 0;
    }
    return problem;
}

inline EnvironmentServiceResult evaluate_environment_service_recovery(
        const ServiceWiringState& current, const SharedEnvironment* env,
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const std::vector<State>& planning_states,
        const std::vector<std::vector<Action>>& incumbent_actions,
        int committed_steps,
        long long remaining_budget_us, std::uint32_t seed) {
    EnvironmentServiceResult result;
    const bool restarted = env != nullptr &&
        current.controller.runtime.last_timestep >= env->system_timestep;
    result.state = restarted ? ServiceWiringState{} : current;
    const ServiceProblem problem = make_service_problem(env, planning_states);
    if (problem.starts.empty()) return result;
    ServiceWiringResult evaluated = evaluate_service_recovery(
        result.state.controller, env, grid, doors, problem.starts, problem.goals,
        problem.frozen, incumbent_actions, committed_steps,
        remaining_budget_us, seed);
    result.attempt = std::move(evaluated.attempt);
    result.attempts = std::move(evaluated.attempts);
    result.actions = std::move(evaluated.actions);
    result.state.controller = consume_recovery_evidence(
        evaluated.controller, !result.actions.empty());
    if (evaluated.controller.report.observed_transitions > 0) {
        ++result.state.windows;
    }
    if (evaluated.controller.report.service_stalled) {
        ++result.state.detections;
    }
    if (!result.actions.empty()) ++result.state.recoveries;
    result.state.physical_services =
        result.state.controller.physical_services;
    for (const ServiceRecoveryAttempt& attempt : result.attempts) {
        result.state.lns_iterations += attempt.recovery.search_iterations;
    }
    return result;
}

inline bool should_log_service(const EnvironmentServiceResult& result,
                               int plan_tick) {
    const bool early_recovery = !result.actions.empty() &&
        (result.state.recoveries <= 3 ||
         (result.state.recoveries % 5) == 0);
    return (plan_tick % kServiceLogCadenceTicks) == 0 || early_recovery;
}

inline void log_service_result(std::ostream& output,
                               const EnvironmentServiceResult& result,
                               int system_timestep, long long recovery_us) {
    const JamReport& report = result.state.controller.report;
    const RecoveryResult& recovery = result.attempt.recovery;
    output << "[DOORSERVICE] tick=" << system_timestep
           << " detected=" << (report.service_stalled ? 1 : 0)
           << " door=" << report.door_cell
           << " demand=" << report.demand_agent_transitions
           << " stalls=" << report.service_stall_transitions
           << " services=" << report.service_transitions
           << " agents=" << report.agent_ids.size()
           << " budget_ok=" << (result.attempt.budget_eligible ? 1 : 0)
           << " emitted=" << (!result.actions.empty() ? 1 : 0)
           << " queue=" << recovery.initial_queue << "->"
           << recovery.remaining_queue << " commit_queue="
           << result.attempt.incumbent_committed_queue << "->"
           << result.attempt.recovery_committed_queue
           << " commit_ok="
           << (result.attempt.committed_queue_improved ? 1 : 0)
           << " commit_safe="
           << (result.attempt.committed_queue_safe ? 1 : 0)
           << " horizon=" << recovery.horizon
           << " planned_services=" << recovery.planned_services
           << " executor_services="
           << result.attempt.executor_committed_services
           << " active_leases=" << result.state.controller.leases.size()
           << " stalled_doors=" << result.state.controller.reports.size()
           << " phase=" << lease_phase_name(result.attempt.lease_phase)
           << ' ' << lease_policy_summary(
                  result.attempt.phase_service_target,
                  result.attempt.first_wait_windows,
                  result.attempt.second_wait_windows)
           << " receipts=" << result.state.controller.physical_services
           << " switches=" << result.state.controller.lease_switches
           << " completed=" << result.state.controller.completed_leases
           << " aborted=" << result.state.controller.aborted_leases
           << " lns_workers=" << recovery.search_workers
           << " lns_agents=" << recovery.search_agents
           << " lns_iters=" << recovery.search_iterations
           << " us=" << recovery_us << " windows=" << result.state.windows
           << " detections=" << result.state.detections
           << " recoveries=" << result.state.recoveries << '\n';
}

}  // namespace DoorJam
}  // namespace DPFork
