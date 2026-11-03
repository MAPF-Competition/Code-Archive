#pragma once

// Rand-only NMS-shaped OP5 clone race.  Every worker owns a JointAssigner,
// starts from a complete greedy five-step assignment, and improves it until a
// shared deadline.  Reduction is worker-id ordered, so scheduling never enters
// the decision.  LORR_OP5 remains the sole gate in planner.cpp.

#include <chrono>
#include <cstdint>
#include <vector>

#include "op5_engine.h"

namespace DPFork {
namespace Op5 {

struct RaceConfig {
    int workers = 1;
    int iterations_per_worker = 0;
    std::uint64_t seed = 0;
};

struct RaceResult {
    AssignResult best;
    int workers_started = 0;
    int iterations_run = 0;
    int accepted = 0;
    int improving = 0;
    long long wall_us = 0;
};

bool race_supported_map(const char* map_name);
int worker_count_for_topology(int logical_cpus, int physical_cores);
int visible_cpu_worker_count();

RaceResult run_fixed_race(const GridView& grid, const Heuristic& heuristic,
                          const std::vector<RobotState>& robots,
                          const RaceConfig& config);

RaceResult run_deadline_race(
    const GridView& grid, const Heuristic& heuristic,
    const std::vector<RobotState>& robots, int workers, std::uint64_t seed,
    const std::chrono::steady_clock::time_point& deadline);

void attach_race_receipt(const RaceResult& race, EngineResult& engine);

}  // namespace Op5
}  // namespace DPFork
