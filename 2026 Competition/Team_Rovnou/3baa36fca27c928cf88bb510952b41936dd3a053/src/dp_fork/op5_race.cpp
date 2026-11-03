#include "op5_race.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cstring>
#include <thread>

namespace DPFork {
namespace Op5 {
namespace {

constexpr std::int64_t kRaceReconstructBudget = 1000;

std::uint64_t splitmix64(std::uint64_t value) {
    value += 0x9E3779B97F4A7C15ULL;
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31);
}

int bounded_workers(int requested) {
    const int fallback = std::max(
        1, static_cast<int>(std::thread::hardware_concurrency()));
    return std::max(1, requested > 0 ? requested : fallback);
}

SearchResult run_one(
        const GridView& grid, const Heuristic& heuristic,
        const std::vector<RobotState>& robots, std::uint64_t seed,
        int max_iterations, const std::function<bool()>& should_stop) {
    AssignConfig assign_config;
    assign_config.seed = seed;
    assign_config.reconstruct_budget = kRaceReconstructBudget;
    assign_config.nms_random_power = true;
    JointAssigner assigner(grid, heuristic, assign_config);
    return assigner.search(robots, max_iterations, should_stop);
}

template <typename WorkerFunction>
std::vector<SearchResult> run_workers(int requested, WorkerFunction worker) {
    const int workers = bounded_workers(requested);
    std::vector<SearchResult> results(static_cast<std::size_t>(workers));
    std::atomic<int> ready{0};
    std::atomic<bool> start{false};
    auto synchronized = [&](int worker_id) {
        if (ready.fetch_add(1) + 1 == workers) start.store(true);
        while (!start.load()) std::this_thread::yield();
        results[static_cast<std::size_t>(worker_id)] = worker(worker_id);
    };
    std::vector<std::thread> pool;
    pool.reserve(static_cast<std::size_t>(workers - 1));
    for (int worker_id = 1; worker_id < workers; ++worker_id) {
        pool.emplace_back(synchronized, worker_id);
    }
    synchronized(0);
    for (std::thread& thread : pool) thread.join();
    return results;
}

RaceResult reduce_results(const std::vector<SearchResult>& results,
                          long long wall_us) {
    RaceResult race;
    race.workers_started = static_cast<int>(results.size());
    race.wall_us = wall_us;
    if (results.empty()) return race;
    race.best = results.front().best;
    for (const SearchResult& result : results) {
        race.iterations_run += result.iterations_run;
        race.accepted += result.accepted;
        race.improving += result.improving;
        if (result.best.score > race.best.score) race.best = result.best;
    }
    return race;
}

}  // namespace

bool race_supported_map(const char* map_name) {
    return map_name != nullptr && std::strcmp(map_name, "random") == 0;
}

int worker_count_for_topology(int logical_cpus, int physical_cores) {
    constexpr int kMinimumWorkerCount = 1;
    if (logical_cpus > 0) return logical_cpus;
    return std::max(kMinimumWorkerCount, physical_cores);
}

int visible_cpu_worker_count() {
    const int logical_cpus =
        static_cast<int>(std::thread::hardware_concurrency());
    return worker_count_for_topology(logical_cpus, 0);
}

RaceResult run_fixed_race(const GridView& grid, const Heuristic& heuristic,
                          const std::vector<RobotState>& robots,
                          const RaceConfig& config) {
    const auto start = std::chrono::steady_clock::now();
    const auto results = run_workers(config.workers, [&](int worker_id) {
        const std::uint64_t seed = splitmix64(
            config.seed ^ static_cast<std::uint64_t>(worker_id));
        return run_one(grid, heuristic, robots, seed,
                       std::max(0, config.iterations_per_worker), [] {
                           return false;
                       });
    });
    const long long wall_us = std::chrono::duration_cast<
        std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start).count();
    return reduce_results(results, wall_us);
}

RaceResult run_deadline_race(
        const GridView& grid, const Heuristic& heuristic,
        const std::vector<RobotState>& robots, int workers, std::uint64_t seed,
        const std::chrono::steady_clock::time_point& deadline) {
    const auto start = std::chrono::steady_clock::now();
    const auto results = run_workers(workers, [&](int worker_id) {
        const std::uint64_t worker_seed = splitmix64(
            seed ^ static_cast<std::uint64_t>(worker_id));
        return run_one(grid, heuristic, robots, worker_seed, INT_MAX,
                       [&deadline] {
                           return std::chrono::steady_clock::now() >= deadline;
                       });
    });
    const long long wall_us = std::chrono::duration_cast<
        std::chrono::microseconds>(
        std::chrono::steady_clock::now() - start).count();
    return reduce_results(results, wall_us);
}

void attach_race_receipt(const RaceResult& race, EngineResult& engine) {
    engine.funnel.race_workers = race.workers_started;
    engine.funnel.race_iterations = race.iterations_run;
    engine.funnel.race_wall_us = race.wall_us;
}

}  // namespace Op5
}  // namespace DPFork
