#pragma once

#include <cstdint>
#include <vector>

#include "lorr_lib/PrecomputedData.h"

namespace lorr {

struct PreprocessConfig {
    int max_keys = 5000;          // cap on BFS source count
    int traffic_walks = 5000;     // random-walk count for traffic map
    int walk_length = 200;        // steps per random walk
    int time_limit_ms = 300'000;  // 5 minutes default per module
    uint64_t seed = 42;
};

namespace preprocess {

// Pick BFS source cells: all free task endpoints + uniform grid samples up to max_keys.
// Drops task endpoints that coincide with obstacles (grid value != 0).
std::vector<int> sample_key_cells(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints, int max_keys);

// Parallel BFS from N sources. Returns N distance vectors of size rows*cols.
// Unreachable cells get INT_MAX. Thread-safe (each source processed independently).
std::vector<std::vector<int>> bfs_from_sources(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& sources);

// Random-walk traffic prior. Normalized so sum(out) == 1.0 over free cells.
// Obstacle cells have 0 traffic.
std::vector<float> random_walk_traffic(
    const std::vector<int>& grid, int rows, int cols,
    int walks, int walk_length, uint64_t seed);

// 2D prefix-sum over a traffic map: out[r*(cols+1) + c] = sum of traffic cells in
// the r-row-by-c-col rectangle (0,0)..(r-1,c-1). Size (rows+1) * (cols+1).
std::vector<float> build_prefix_sum(
    const std::vector<float>& traffic, int rows, int cols);

// Returns sorted unique list of bottleneck cell ids. A cell is a bottleneck if
// it's an articulation point (Tarjan) OR has free-neighbor degree <= 2 (corridor cell).
std::vector<int> detect_bottlenecks(
    const std::vector<int>& grid, int rows, int cols);

// Classify every cell into RegionClass. Obstacles => UNKNOWN. Free-degree 1-2 =>
// CORRIDOR, 3+ => INTERSECTION (if part of a corridor junction) or OPEN (if
// surrounded by similar open cells). Lightweight: degree-based only.
std::vector<RegionClass> classify_regions(
    const std::vector<int>& grid, int rows, int cols);

// Run all preprocess steps and fill a PrecomputedData. Honors time_limit_ms with
// per-stage early exits.
PrecomputedData run(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& task_endpoints,
    const PreprocessConfig& cfg);

}  // namespace preprocess
}  // namespace lorr
