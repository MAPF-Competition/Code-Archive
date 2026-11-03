#pragma once

#include <cstdint>
#include <unordered_set>
#include <vector>

namespace lorr {

enum class RegionClass : std::uint8_t {
    UNKNOWN = 0,
    OPEN = 1,
    CORRIDOR = 2,
    ROOM = 3,
    INTERSECTION = 4,
};

// Shared precomputed artifacts produced by Preprocess::run. Consumed read-only
// by CostMatrix, SafetyScorer, and other runtime components.
struct PrecomputedData {
    int rows = 0;
    int cols = 0;

    // h_table[k][cell] = Manhattan-style BFS distance from key_cells[k] to `cell`.
    // For cells the BFS never reached (obstacles or unreachable), value = INT_MAX.
    std::vector<std::vector<int>> h_table;
    std::vector<int> key_cells;              // source cell ids (row*cols + col)

    // Traffic prior: normalized cell visit frequency under uniform random walks.
    std::vector<float> traffic_map;          // size rows*cols
    std::vector<float> traffic_prefix_sum;   // 2D prefix sum for O(1) rect queries, size (rows+1)*(cols+1)

    // Bottlenecks from Tarjan articulation + corridor (degree <= 2) cells.
    std::vector<int> bottleneck_cells;
    std::unordered_set<int> bottleneck_set;

    // Per-cell rough classification. Size rows*cols.
    std::vector<RegionClass> region_class;
};

}  // namespace lorr
