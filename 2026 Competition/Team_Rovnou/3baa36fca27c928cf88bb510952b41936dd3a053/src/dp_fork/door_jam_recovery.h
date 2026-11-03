#pragma once

// Production-inert local recovery for a persistent bidirectional door queue.
// It does not require an alternate door: the blocked component is served in
// three time phases. One direction receives the door while the opposite cohort
// moves to unique side pockets, ownership reverses, then both cohorts settle.

#include <algorithm>
#include <cstdint>
#include <queue>
#include <utility>
#include <vector>

#include "door_jam_horizon.h"
#include "door_service_candidate_rank.h"
#include "door_service_lease.h"
#include "door_service_stall.h"

namespace DPFork {
namespace DoorJam {

struct RecoveryConfig {
    int minimum_horizon = 32;
    int maximum_horizon = 64;
    int minimum_phase_horizon = 16;
    int minimum_staging_distance = 3;
    int neighbor_size = 8;
    int minimum_queue_agents = 1;
    int minimum_queue_reduction_percent = 50;
};

struct RecoveryResult {
    bool applied = false;
    int horizon = 0;
    int phase_count = 0;
    int initial_queue = 0;
    int remaining_queue = 0;
    int search_workers = 0;
    int search_agents = 0;
    long long search_iterations = 0;
    int planned_services = 0;
    int committed_services = 0;
    int first_service_tick = -1;
    JamReport report;
    std::vector<int> staged_agent_ids;
    std::vector<WLns::Path> paths;
};

namespace recovery_detail {

struct LocalRecoveryProblem {
    bool valid = false;
    std::vector<int> global_agents;
    Lacam::Config starts;
    std::vector<int> goals;
    std::vector<std::uint8_t> frozen;
};

inline LocalRecoveryProblem build_local_problem(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen, const JamReport& report,
        const DoorLeaseConfig& config) {
    LocalRecoveryProblem problem;
    if (starts.size() != goals.size() || starts.size() != frozen.size() ||
        report.agent_ids.empty() || !grid.is_free(report.door_cell) ||
        !valid_door_lease_config(config) ||
        static_cast<int>(report.agent_ids.size()) >
            config.maximum_local_agents) {
        return problem;
    }
    std::vector<std::uint8_t> selected(starts.size(), 0);
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size() ||
            selected[agent]) return problem;
        selected[agent] = 1;
        problem.global_agents.push_back(agent);
    }
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{report.door_cell});
    std::vector<std::pair<int, int>> nearby;
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        const int location = starts[agent].loc;
        if (selected[agent] || !grid.is_free(location) ||
            field.distances[location] < 0 ||
            field.distances[location] > config.local_agent_radius) continue;
        nearby.push_back({field.distances[location], static_cast<int>(agent)});
    }
    std::sort(nearby.begin(), nearby.end());
    for (const auto& candidate : nearby) {
        if (static_cast<int>(problem.global_agents.size()) >=
            config.maximum_local_agents) break;
        problem.global_agents.push_back(candidate.second);
    }
    for (int agent : problem.global_agents) {
        problem.starts.push_back(starts[agent]);
        problem.goals.push_back(goals[agent]);
        problem.frozen.push_back(frozen[agent]);
    }
    problem.valid = !problem.starts.empty();
    return problem;
}

inline std::vector<WLns::Path> expand_local_paths(
        const Lacam::Config& starts, const LocalRecoveryProblem& problem,
        const std::vector<WLns::Path>& local_paths, int horizon) {
    if (!problem.valid || local_paths.size() != problem.global_agents.size() ||
        horizon <= 0) return {};
    std::vector<WLns::Path> paths(
        starts.size(), WLns::Path(static_cast<std::size_t>(horizon + 1)));
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        std::fill(paths[agent].begin(), paths[agent].end(), starts[agent]);
    }
    for (std::size_t local = 0; local < local_paths.size(); ++local) {
        if (local_paths[local].size() != static_cast<std::size_t>(horizon + 1))
            return {};
        paths[problem.global_agents[local]] = local_paths[local];
    }
    return paths;
}

inline bool is_valid(const RecoveryConfig& config) {
    return config.minimum_horizon > 0 &&
           config.maximum_horizon >= config.minimum_horizon &&
           config.minimum_phase_horizon > 0 &&
           config.minimum_phase_horizon * 3 <= config.maximum_horizon &&
           config.minimum_staging_distance > 0 && config.neighbor_size > 0 &&
           config.minimum_queue_agents > 0 &&
           config.minimum_queue_reduction_percent > 0 &&
           config.minimum_queue_reduction_percent <= 100;
}

inline bool has_valid_problem(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen) {
    if (starts.empty() || starts.size() != goals.size() ||
        starts.size() != frozen.size()) {
        return false;
    }
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        if (!grid.is_free(starts[agent].loc) || !grid.is_free(goals[agent]) ||
            starts[agent].ori < 0 || starts[agent].ori > 3) {
            return false;
        }
    }
    return true;
}

inline bool report_fits_problem(const JamReport& report,
                                std::size_t agents) {
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= agents) return false;
    }
    return true;
}

inline int queue_size(const detail::DoorField& field,
                      const Lacam::Config& positions,
                      const std::vector<int>& goals, const JamReport& report,
                      int door_radius) {
    int queued = 0;
    for (int agent : report.agent_ids) {
        const int location = positions[agent].loc;
        if (location == goals[agent]) continue;
        if (field.door_cells[location] == report.door_cell &&
            field.distances[location] <= door_radius) {
            ++queued;
        }
    }
    return queued;
}

inline int choose_first_destination(const detail::DoorField& field,
                                    const Lacam::Config& starts,
                                    const std::vector<int>& goals,
                                    const JamReport& report) {
    for (int agent : report.agent_ids) {
        if (starts[agent].loc != report.door_cell) continue;
        const int destination = field.approach_cells[goals[agent]];
        if (destination >= 0) return destination;
    }
    std::vector<int> counts(static_cast<std::size_t>(field.distances.size()), 0);
    for (int agent : report.agent_ids) {
        const int destination = field.approach_cells[goals[agent]];
        if (destination >= 0) ++counts[destination];
    }
    int best = -1;
    for (int cell = 0; cell < static_cast<int>(counts.size()); ++cell) {
        if (counts[cell] > 0 &&
            (best < 0 || counts[cell] > counts[best])) {
            best = cell;
        }
    }
    return best;
}

inline std::vector<int> choose_staged_agents(
        const detail::DoorField& field, const std::vector<int>& goals,
        const JamReport& report, int first_destination) {
    std::vector<int> staged;
    for (int agent : report.agent_ids) {
        const int destination = field.approach_cells[goals[agent]];
        if (destination >= 0 && destination != first_destination) {
            staged.push_back(agent);
        }
    }
    return staged;
}

struct LeasePhaseAdmission {
    bool valid = false;
    std::vector<int> admitted_agents;
    std::vector<int> staged_agents;
};

inline LeasePhaseAdmission lease_phase_admission(
        const detail::DoorField& field, const std::vector<int>& goals,
        const JamReport& report, int favored_approach) {
    LeasePhaseAdmission admission;
    if (favored_approach < 0) return admission;
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= goals.size() ||
            goals[agent] < 0 ||
            goals[agent] >= static_cast<int>(field.approach_cells.size())) {
            return {};
        }
        if (field.approach_cells[goals[agent]] == favored_approach) {
            admission.admitted_agents.push_back(agent);
        } else {
            admission.staged_agents.push_back(agent);
        }
    }
    admission.valid = !admission.admitted_agents.empty();
    return admission;
}

inline std::vector<int> other_component_agents(
        const JamReport& report, const std::vector<int>& staged) {
    const int maximum_agent = report.agent_ids.empty()
        ? -1
        : *std::max_element(report.agent_ids.begin(), report.agent_ids.end());
    std::vector<std::uint8_t> is_staged(
        static_cast<std::size_t>(maximum_agent + 1), 0);
    for (int agent : staged) {
        if (agent >= static_cast<int>(is_staged.size())) {
            is_staged.resize(static_cast<std::size_t>(agent + 1), 0);
        }
        is_staged[agent] = 1;
    }
    std::vector<int> others;
    for (int agent : report.agent_ids) {
        if (agent >= static_cast<int>(is_staged.size()) || !is_staged[agent]) {
            others.push_back(agent);
        }
    }
    return others;
}

inline std::vector<int> cell_distances(const Lacam::Grid& grid, int start) {
    std::vector<int> distances(static_cast<std::size_t>(grid.cells()), -1);
    if (!grid.is_free(start)) return distances;
    std::queue<int> frontier;
    distances[start] = 0;
    frontier.push(start);
    std::vector<int> neighbors;
    while (!frontier.empty()) {
        const int cell = frontier.front();
        frontier.pop();
        grid.cell_neighbors(cell, neighbors);
        for (int neighbor : neighbors) {
            if (distances[neighbor] >= 0) continue;
            distances[neighbor] = distances[cell] + 1;
            frontier.push(neighbor);
        }
    }
    return distances;
}

inline bool is_side_pocket(const Lacam::Grid& grid, int door, int approach,
                           int candidate) {
    const int door_row = door / grid.cols;
    const int door_col = door % grid.cols;
    const int approach_row = approach / grid.cols;
    const int approach_col = approach % grid.cols;
    const int candidate_row = candidate / grid.cols;
    const int candidate_col = candidate % grid.cols;
    const int side_row = approach_row - door_row;
    const int side_col = approach_col - door_col;
    const int offset_row = candidate_row - door_row;
    const int offset_col = candidate_col - door_col;
    return side_row * offset_col - side_col * offset_row != 0;
}

struct StagingGoals {
    bool valid = false;
    std::vector<int> goals;
};

inline int choose_stage_cell(const Lacam::Grid& grid,
                             const detail::DoorField& field,
                             const std::vector<int>& distances,
                             const std::vector<std::uint8_t>& reserved,
                             int door, int approach, int minimum_distance) {
    int best = -1;
    for (int cell = 0; cell < grid.cells(); ++cell) {
        if (distances[cell] < 0 || reserved[cell] ||
            field.door_cells[cell] != door ||
            field.approach_cells[cell] != approach ||
            field.distances[cell] < minimum_distance ||
            !is_side_pocket(grid, door, approach, cell)) {
            continue;
        }
        if (best < 0 || distances[cell] < distances[best] ||
            (distances[cell] == distances[best] &&
             field.distances[cell] > field.distances[best])) {
            best = cell;
        }
    }
    return best;
}

inline StagingGoals make_staging_goals(
        const Lacam::Grid& grid, const detail::DoorField& field,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<int>& staged, int door,
        const RecoveryConfig& config) {
    Lacam::Grid blocked_grid = grid;
    blocked_grid.set_wall(door);
    std::vector<std::uint8_t> reserved(
        static_cast<std::size_t>(grid.cells()), 0);
    for (const Lacam::State& state : starts) reserved[state.loc] = 1;
    for (int goal : goals) {
        if (grid.is_free(goal)) reserved[goal] = 1;
    }
    std::vector<int> staged_goals = goals;
    for (int agent : staged) {
        const int approach = field.approach_cells[starts[agent].loc];
        const std::vector<int> distances =
            cell_distances(blocked_grid, starts[agent].loc);
        const int stage = choose_stage_cell(
            grid, field, distances, reserved, door, approach,
            config.minimum_staging_distance);
        if (stage < 0) return {};
        staged_goals[agent] = stage;
        reserved[stage] = 1;
    }
    return {true, std::move(staged_goals)};
}

inline int choose_clearance_cell(
        const Lacam::Grid& grid, const detail::DoorField& field,
        const std::vector<int>& distances,
        const std::vector<std::uint8_t>& reserved, int approach, int task_goal,
        const DoorLeaseConfig& config) {
    if (!grid.is_free(task_goal)) return -1;
    const std::vector<int> goal_distances = cell_distances(grid, task_goal);
    int best = -1;
    for (int cell = 0; cell < grid.cells(); ++cell) {
        if (distances[cell] < 0 || goal_distances[cell] < 0 || reserved[cell] ||
            field.approach_cells[cell] != approach ||
            field.distances[cell] < config.clearance_exit_distance ||
            field.distances[cell] > config.local_agent_radius) continue;
        if (best < 0 || goal_distances[cell] < goal_distances[best] ||
            (goal_distances[cell] == goal_distances[best] &&
             distances[cell] < distances[best]) ||
            (goal_distances[cell] == goal_distances[best] &&
             distances[cell] == distances[best] && cell < best)) {
            best = cell;
        }
    }
    return best;
}

inline StagingGoals make_lease_phase_goals(
        const Lacam::Grid& grid, const detail::DoorField& field,
        const Lacam::Config& starts, const std::vector<int>& task_goals,
        const JamReport& report,
        const std::vector<int>& staged, const StagingGoals& staging,
        int favored_approach, const DoorLeaseConfig& config) {
    if (starts.size() != task_goals.size()) return {};
    std::vector<int> goals;
    goals.reserve(starts.size());
    for (const Lacam::State& state : starts) goals.push_back(state.loc);
    std::vector<std::uint8_t> reserved(grid.cells(), 0);
    std::vector<std::uint8_t> is_staged(starts.size(), 0);
    for (const Lacam::State& state : starts) reserved[state.loc] = 1;
    for (int agent : staged) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size())
            return {};
        goals[agent] = staging.goals[agent];
        reserved[goals[agent]] = 1;
        is_staged[agent] = 1;
    }
    for (int agent : report.agent_ids) {
        if (is_staged[agent]) continue;
        const std::vector<int> distances = cell_distances(grid, starts[agent].loc);
        const int goal = choose_clearance_cell(
            grid, field, distances, reserved, favored_approach,
            task_goals[agent], config);
        if (goal < 0) return {};
        goals[agent] = goal;
        reserved[goal] = 1;
    }
    return {true, std::move(goals)};
}

inline Lacam::Grid restrict_to_door_neighborhood(
        const Lacam::Grid& grid, const detail::DoorField& field,
        int radius) {
    Lacam::Grid local = grid;
    for (int cell = 0; cell < grid.cells(); ++cell) {
        if (grid.is_free(cell) &&
            (field.distances[cell] < 0 || field.distances[cell] > radius)) {
            local.set_wall(cell);
        }
    }
    return local;
}

inline Lacam::Config final_config(const std::vector<WLns::Path>& paths) {
    Lacam::Config config;
    config.reserve(paths.size());
    for (const WLns::Path& path : paths) config.push_back(path.back());
    return config;
}

inline std::vector<WLns::Path> join_phases(
        const std::vector<WLns::Path>& first,
        const std::vector<WLns::Path>& second) {
    std::vector<WLns::Path> joined = first;
    for (std::size_t agent = 0; agent < joined.size(); ++agent) {
        joined[agent].insert(joined[agent].end(), second[agent].begin() + 1,
                             second[agent].end());
    }
    return joined;
}

struct PhasedPlan {
    bool valid = false;
    std::vector<WLns::Path> paths;
    int search_workers = 0;
    long long search_iterations = 0;
};

inline PhasedPlan plan_three_phases(
        const Lacam::Grid& grid, const detail::DoorField& field,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen, const JamReport& report,
        const std::vector<int>& staged, const StagingGoals& staging,
        std::uint32_t seed, int horizon, const RecoveryConfig& config,
        long long search_budget_us, int search_workers) {
    const int first_horizon = horizon / 3;
    const int second_horizon = horizon / 3;
    const int third_horizon = horizon - first_horizon - second_horizon;
    if (first_horizon < config.minimum_phase_horizon ||
        second_horizon < config.minimum_phase_horizon ||
        third_horizon < config.minimum_phase_horizon) {
        return {};
    }
    const long long phase_budget_us = search_budget_us > 0
        ? std::max(1LL, search_budget_us / 3)
        : 0;
    const auto first = plan_phase(
        grid, starts, staging.goals, frozen, seed, first_horizon,
        config.neighbor_size, phase_budget_us, search_workers);
    if (first.paths.empty()) return {};
    const Lacam::Config second_starts = final_config(first.paths);
    const StagingGoals reverse_staging = make_staging_goals(
        grid, field, second_starts, goals,
        other_component_agents(report, staged), report.door_cell, config);
    if (!reverse_staging.valid) return {};
    const auto second = plan_phase(
        grid, second_starts, reverse_staging.goals, frozen, seed + 1,
        second_horizon, config.neighbor_size, phase_budget_us, search_workers);
    if (second.paths.empty()) return {};
    const auto third = plan_phase(
        grid, final_config(second.paths), goals, frozen, seed + 2, third_horizon,
        config.neighbor_size, phase_budget_us, search_workers);
    if (third.paths.empty()) return {};
    return {true, join_phases(join_phases(first.paths, second.paths), third.paths),
            search_workers, first.search_iterations + second.search_iterations +
                   third.search_iterations};
}

}  // namespace recovery_detail

inline RecoveryResult recover_from_report(
        const Lacam::Grid& grid, JamReport report, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {},
        const DoorLeaseConfig& lease_config = {},
        long long search_budget_us = 0, int search_workers = 1) {
    RecoveryResult result;
    result.report = std::move(report);
    if (!result.report.detected || !recovery_detail::is_valid(recovery_config) ||
        !recovery_detail::has_valid_problem(grid, starts, goals, frozen) ||
        !recovery_detail::report_fits_problem(result.report, starts.size())) {
        return result;
    }
    const detail::DoorField field = detail::build_door_field(
        grid, {result.report.door_cell});
    result.initial_queue = recovery_detail::queue_size(
        field, starts, goals, result.report, detector_config.door_radius);
    if (result.initial_queue < recovery_config.minimum_queue_agents) {
        return result;
    }
    const int first_destination = recovery_detail::choose_first_destination(
        field, starts, goals, result.report);
    result.staged_agent_ids = recovery_detail::choose_staged_agents(
        field, goals, result.report, first_destination);
    if (first_destination < 0 || result.staged_agent_ids.empty()) return result;
    const recovery_detail::StagingGoals staging =
        recovery_detail::make_staging_goals(
            grid, field, starts, goals, result.staged_agent_ids,
            result.report.door_cell, recovery_config);
    if (!staging.valid) return result;
    const int phase_floor = recovery_config.minimum_phase_horizon * 3;
    const int clearance_horizon = search_budget_us > 0
        ? adaptive_clearance_horizon(grid, starts, result.report, lease_config)
        : 0;
    result.horizon = std::clamp(
        std::max({result.report.recommended_horizon,
                  recovery_config.minimum_horizon, phase_floor,
                  clearance_horizon}),
        recovery_config.minimum_horizon, recovery_config.maximum_horizon);
    const recovery_detail::PhasedPlan phased =
        recovery_detail::plan_three_phases(
            grid, field, starts, goals, frozen, result.report,
            result.staged_agent_ids, staging, seed, result.horizon,
            recovery_config, search_budget_us, search_workers);
    if (!phased.valid) return result;
    result.paths = phased.paths;
    result.phase_count = 3;
    result.search_workers = phased.search_workers;
    result.search_iterations = phased.search_iterations;
    result.remaining_queue = recovery_detail::queue_size(
        field, recovery_detail::final_config(result.paths), goals,
        result.report, detector_config.door_radius);
    const int retained_percent =
        100 - recovery_config.minimum_queue_reduction_percent;
    result.applied = result.initial_queue > 0 &&
        result.remaining_queue * 100 <=
            result.initial_queue * retained_percent;
    return result;
}

inline JamReport current_demand_report(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals, int door, int door_radius) {
    JamReport report;
    if (!grid.is_free(door) || starts.size() != goals.size()) return report;
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{door});
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        const int location = starts[agent].loc;
        const int goal = goals[agent];
        if (!grid.is_free(location) || !grid.is_free(goal) || location == goal ||
            field.distances[location] < 0 ||
            field.distances[location] > door_radius) {
            continue;
        }
        const int current_side = field.approach_cells[location];
        const int goal_side = field.approach_cells[goal];
        if (goal_side < 0 ||
            (location != door && current_side == goal_side)) continue;
        report.agent_ids.push_back(static_cast<int>(agent));
        report.approach_cells.push_back(current_side);
    }
    report.door_cell = door;
    report.detected = !report.agent_ids.empty();
    report.service_stalled = report.detected;
    return report;
}

inline int count_planned_services(
        const detail::DoorField& field, int door, int destination,
        const std::vector<int>& agents, const std::vector<WLns::Path>& paths) {
    int services = 0;
    for (int agent : agents) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= paths.size()) continue;
        int previous_side = -1;
        bool touched_door = false;
        for (const Lacam::State& state : paths[agent]) {
            if (state.loc == door) touched_door = true;
            const int side = field.approach_cells[state.loc];
            if (side < 0) continue;
            if (touched_door && previous_side >= 0 && previous_side != side &&
                side == destination) {
                ++services;
                break;
            }
            previous_side = side;
        }
    }
    return services;
}

inline RecoveryResult recover_lease_phase(
        const Lacam::Grid& grid, const DoorServiceLease& lease,
        const Lacam::Config& starts, const std::vector<int>& goals,
        const std::vector<std::uint8_t>& frozen, std::uint32_t seed,
        long long search_budget_us, int search_workers, int committed_steps,
        const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {},
        const DoorLeaseConfig& lease_config = {}) {
    RecoveryResult result;
    result.report = current_demand_report(
        grid, starts, goals, lease.door_cell, detector_config.door_radius);
    if (!lease.active || !recovery_detail::is_valid(recovery_config) ||
        !recovery_detail::has_valid_problem(grid, starts, goals, frozen) ||
        static_cast<int>(result.report.agent_ids.size()) <
            recovery_config.minimum_queue_agents) {
        return result;
    }
    const detail::DoorField field = detail::build_door_field(
        grid, std::vector<int>{lease.door_cell});
    result.initial_queue = recovery_detail::queue_size(
        field, starts, goals, result.report, detector_config.door_radius);
    const recovery_detail::LeasePhaseAdmission admission =
        recovery_detail::lease_phase_admission(
            field, goals, result.report, lease.favored_approach);
    if (!admission.valid) return result;
    result.staged_agent_ids = admission.staged_agents;
    recovery_detail::StagingGoals staging{true, goals};
    if (!result.staged_agent_ids.empty()) {
        staging = recovery_detail::make_staging_goals(
            grid, field, starts, goals, result.staged_agent_ids,
            lease.door_cell, recovery_config);
    }
    if (!staging.valid) return result;
    const recovery_detail::StagingGoals phase_goals =
        recovery_detail::make_lease_phase_goals(
            grid, field, starts, goals, result.report,
            result.staged_agent_ids, staging, lease.favored_approach,
            lease_config);
    if (!phase_goals.valid) return result;
    result.horizon = std::clamp(
        lease.planned_horizon, recovery_config.minimum_horizon,
        recovery_config.maximum_horizon);
    const Lacam::Grid local_grid =
        recovery_detail::restrict_to_door_neighborhood(
            grid, field, lease_config.local_agent_radius);
    const recovery_detail::LocalRecoveryProblem local =
        recovery_detail::build_local_problem(
            local_grid, starts, phase_goals.goals, frozen, result.report,
            lease_config);
    if (!local.valid) return result;
    const auto evaluate_progress = [&](const std::vector<WLns::Path>& paths) {
        const std::vector<WLns::Path> expanded =
            recovery_detail::expand_local_paths(
                starts, local, paths, result.horizon);
        return recovery_detail::measure_service_progress(
            field, lease.door_cell, lease.favored_approach,
            result.report.agent_ids, expanded, committed_steps);
    };
    const recovery_detail::PhasePlan planned = recovery_detail::plan_phase(
        local_grid, local.starts, local.goals, local.frozen, seed, result.horizon,
        recovery_config.neighbor_size, search_budget_us, search_workers,
        lease_config.maximum_lns_iterations_per_worker, evaluate_progress);
    result.paths = recovery_detail::expand_local_paths(
        starts, local, planned.paths, result.horizon);
    if (result.paths.size() != starts.size()) return result;
    result.phase_count = 1;
    result.search_workers = planned.search_workers;
    result.search_agents = static_cast<int>(local.starts.size());
    result.search_iterations = planned.search_iterations;
    result.committed_services = planned.committed_services;
    result.first_service_tick = planned.first_service_tick;
    result.planned_services = count_planned_services(
        field, lease.door_cell, lease.favored_approach,
        result.report.agent_ids, result.paths);
    result.remaining_queue = recovery_detail::queue_size(
        field, recovery_detail::final_config(result.paths), goals,
        result.report, detector_config.door_radius);
    result.applied = result.planned_services > 0;
    return result;
}

inline bool service_goals_match(const Trace& trace, const JamReport& report,
                                const std::vector<int>& goals) {
    if (trace.empty()) return false;
    for (int agent : report.agent_ids) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= goals.size() ||
            static_cast<std::size_t>(agent) >= trace.back().size() ||
            trace.back()[agent].goal_location != goals[agent]) {
            return false;
        }
    }
    return true;
}

inline RecoveryResult recover(
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const Trace& trace, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {}) {
    JamReport report = detect(grid, doors, trace, detector_config);
    if (!report.has_wait_cycle) {
        RecoveryResult result;
        result.report = std::move(report);
        return result;
    }
    return recover_from_report(grid, std::move(report), starts, goals,
                               frozen, seed, detector_config, recovery_config);
}

inline RecoveryResult recover_service_stall(
        const Lacam::Grid& grid, const std::vector<int>& doors,
        const Trace& trace, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, const DetectorConfig& detector_config = {},
        const RecoveryConfig& recovery_config = {}) {
    JamReport report = detect_service_stall(grid, doors, trace, detector_config);
    if (!report.service_stalled ||
        !service_goals_match(trace, report, goals)) {
        RecoveryResult result;
        result.report = std::move(report);
        return result;
    }
    return recover_from_report(grid, std::move(report), starts, goals,
                               frozen, seed, detector_config, recovery_config);
}

}  // namespace DoorJam
}  // namespace DPFork
