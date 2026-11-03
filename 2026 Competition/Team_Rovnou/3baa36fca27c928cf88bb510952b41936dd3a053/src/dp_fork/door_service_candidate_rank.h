#pragma once

// Executor-causal ranking for fork-join door-service candidates.
// Conflict safety remains primary.  Among equally safe plans, prefer physical
// service that reaches the next executor commit before eventual path cost.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <thread>
#include <utility>
#include <vector>

#include "door_jam_horizon.h"
#include "parallel_lns.h"
#include "winner_lns.h"

namespace DPFork {
namespace DoorJam {
namespace recovery_detail {

struct ServiceProgress {
    int committed_services = 0;
    int first_service_tick = -1;
};

inline ServiceProgress measure_service_progress(
        const detail::DoorField& field, int door, int destination,
        const std::vector<int>& agents, const std::vector<WLns::Path>& paths,
        int committed_steps) {
    ServiceProgress progress;
    if (door < 0 || destination < 0 || committed_steps <= 0) return progress;
    int first_tick = std::numeric_limits<int>::max();
    for (int agent : agents) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= paths.size()) {
            continue;
        }
        int previous_side = -1;
        bool touched_door = false;
        const WLns::Path& path = paths[agent];
        for (std::size_t tick = 0; tick < path.size(); ++tick) {
            const int location = path[tick].loc;
            if (location < 0 ||
                location >= static_cast<int>(field.approach_cells.size())) {
                break;
            }
            if (location == door) touched_door = true;
            const int side = field.approach_cells[location];
            if (side < 0) continue;
            const bool serviced = touched_door && previous_side >= 0 &&
                previous_side != side && side == destination;
            if (serviced) {
                first_tick = std::min(first_tick, static_cast<int>(tick));
                if (static_cast<int>(tick) <= committed_steps) {
                    ++progress.committed_services;
                }
                break;
            }
            previous_side = side;
        }
    }
    if (first_tick != std::numeric_limits<int>::max()) {
        progress.first_service_tick = first_tick;
    }
    return progress;
}

using PhaseProgressEvaluator = std::function<ServiceProgress(
    const std::vector<WLns::Path>&)>;

struct PhasePlan {
    std::vector<WLns::Path> paths;
    int search_workers = 0;
    long long search_iterations = 0;
    long long best_conflicts = 0;
    long long best_cost = 0;
    int committed_services = 0;
    int first_service_tick = -1;
};

struct PhaseCandidate {
    bool valid = false;
    WLns::WLnsResult result;
    ServiceProgress progress;
};

inline bool better_phase_candidate(const PhaseCandidate& candidate,
                                   const PhaseCandidate& incumbent) {
    if (candidate.valid != incumbent.valid) return candidate.valid;
    if (!candidate.valid) return false;
    if (candidate.result.best_conf != incumbent.result.best_conf) {
        return candidate.result.best_conf < incumbent.result.best_conf;
    }
    if (candidate.progress.committed_services !=
        incumbent.progress.committed_services) {
        return candidate.progress.committed_services >
               incumbent.progress.committed_services;
    }
    const bool candidate_has_service =
        candidate.progress.first_service_tick >= 0;
    const bool incumbent_has_service =
        incumbent.progress.first_service_tick >= 0;
    if (candidate_has_service != incumbent_has_service) {
        return candidate_has_service;
    }
    if (candidate_has_service && candidate.progress.first_service_tick !=
            incumbent.progress.first_service_tick) {
        return candidate.progress.first_service_tick <
               incumbent.progress.first_service_tick;
    }
    return candidate.result.best_cost < incumbent.result.best_cost;
}

using PhaseSearchDeadline = std::chrono::steady_clock::time_point;

inline long long remaining_phase_search_budget_us(
        const PhaseSearchDeadline& deadline) {
    return std::max<long long>(0LL,
        std::chrono::duration_cast<std::chrono::microseconds>(
            deadline - std::chrono::steady_clock::now()).count());
}

inline WLns::WLnsConfig make_phase_search_config(
        int horizon, int neighbor_size, std::size_t agent_count) {
    WLns::WLnsConfig config;
    config.window = horizon;
    config.neighbor = std::min(
        neighbor_size, static_cast<int>(agent_count));
    config.deadline_check_stride = 1;
    return config;
}

inline std::vector<WLns::Path> build_phase_seed_paths(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, int horizon, int neighbor_size,
        const Lacam::CostToGo& heuristic) {
    WLns::WinnerLns planner(
        grid, goals, heuristic, frozen, seed,
        make_phase_search_config(horizon, neighbor_size, goals.size()));
    planner.init(starts);
    return planner.paths();
}

inline PhaseCandidate search_phase_candidate_until(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, int horizon, int neighbor_size,
        const PhaseSearchDeadline& deadline, int maximum_iterations,
        const PhaseProgressEvaluator& evaluate_progress = {},
        const Lacam::CostToGo& shared_heuristic = {},
        const std::vector<WLns::Path>* shared_initial = nullptr) {
    const WLns::WLnsConfig config =
        make_phase_search_config(horizon, neighbor_size, goals.size());
    const Lacam::CostToGo local_heuristic = shared_heuristic
        ? shared_heuristic
        : grid.make_self_heuristic();
    WLns::WinnerLns planner(
        grid, goals, local_heuristic, frozen, seed, config);
    if (shared_initial == nullptr) {
        planner.init(starts);
    } else {
        planner.init_from(*shared_initial, {});
    }
    WLns::WLnsResult result;
    const long long remaining_us =
        remaining_phase_search_budget_us(deadline);
    if (remaining_us <= 0) {
        result.paths = planner.paths();
        result.best_conf = planner.conflicts();
        result.best_cost = planner.cost();
    } else {
        result = planner.improve(remaining_us, maximum_iterations);
    }
    const ServiceProgress progress = evaluate_progress
        ? evaluate_progress(result.paths)
        : ServiceProgress{};
    return {true, std::move(result), progress};
}

inline PhasePlan plan_phase(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const std::vector<int>& goals, const std::vector<std::uint8_t>& frozen,
        std::uint32_t seed, int horizon, int neighbor_size,
        long long budget_us = 0, int requested_workers = 1,
        int maximum_iterations_per_worker = 0,
        const PhaseProgressEvaluator& evaluate_progress = {}) {
    const int workers = std::max(1, requested_workers);
    const PhaseSearchDeadline deadline = std::chrono::steady_clock::now() +
        std::chrono::microseconds(std::max(0LL, budget_us));
    // Precompute one immutable heuristic table before the fork.  This removes
    // N copies of the lazy goal cache and lets every worker spend the shared
    // residual wall budget on its independent 512-step joint search.
    const WLns::SealedHeuristic sealed_heuristic(grid, goals);
    const Lacam::CostToGo shared_heuristic = sealed_heuristic.cost_to_go();
    const std::vector<WLns::Path> shared_initial = build_phase_seed_paths(
        grid, starts, goals, frozen, seed, horizon, neighbor_size,
        shared_heuristic);
    std::vector<PhaseCandidate> candidates(static_cast<std::size_t>(workers));
    auto run = [&](int worker) {
        try {
            candidates[worker] = search_phase_candidate_until(
                grid, starts, goals, frozen,
                seed + static_cast<std::uint32_t>(worker) * 2654435761u,
                horizon, neighbor_size, deadline,
                maximum_iterations_per_worker, evaluate_progress,
                shared_heuristic, &shared_initial);
        } catch (...) {
            candidates[worker] = {};
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(static_cast<std::size_t>(workers - 1));
    for (int worker = 1; worker < workers; ++worker) {
        threads.emplace_back(run, worker);
    }
    run(0);
    for (std::thread& worker : threads) worker.join();

    int best = -1;
    long long iterations = 0;
    for (int worker = 0; worker < workers; ++worker) {
        if (!candidates[worker].valid) continue;
        iterations += candidates[worker].result.iters;
        if (best < 0 ||
            better_phase_candidate(candidates[worker], candidates[best])) {
            best = worker;
        }
    }
    if (best < 0) return {};
    const PhaseCandidate& selected = candidates[best];
    return {selected.result.paths, workers, iterations,
            selected.result.best_conf, selected.result.best_cost,
            selected.progress.committed_services,
            selected.progress.first_service_tick};
}

}  // namespace recovery_detail
}  // namespace DoorJam
}  // namespace DPFork
