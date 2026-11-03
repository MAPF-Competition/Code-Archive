#pragma once
// Phase 0: Bottleneck Ranking Estimator.
// Identifies which corridors saturate first and ranks them by utilization.
// Pure combinatorial — no external solver needed.

#include "corridor_resource.h"
#include <vector>
#include <algorithm>
#include <cmath>
#include <climits>

struct CapacityEstimate {
    int heuristic_flow;                     // total agent-traversals assigned
    std::vector<int> bottleneck_corridors;  // corridors with utilization >= 0.8
    std::vector<float> corridor_utilization; // per-corridor utilization [0.0, 1.0]
};

// Zone-pair demand: how many agent-traversals route through each zone pair.
struct ZonePairDemand {
    int src_zone;
    int dst_zone;
    int demand;                          // number of agent-traversals
    std::vector<int> path_corridor_ids;  // corridor IDs on this zone-pair path
};

// Estimate corridor capacity utilization given a corridor network and demand.
//
// For each corridor:
//   raw_throughput = floor(horizon_ticks / traverse_time)
//   effective_throughput = raw_throughput * direction_switch_factor (0.7)
//
// Greedy assignment: demand paths sorted by bottleneck (tightest first),
// assign demand up to the minimum remaining capacity on the path.
inline CapacityEstimate estimate_capacity(
    const CorridorNetwork& network,
    const std::vector<ZonePairDemand>& demands,
    int horizon_ticks,
    float direction_switch_factor = 0.7f
) {
    int nc = network.num_corridors();
    CapacityEstimate result;
    result.heuristic_flow = 0;
    result.corridor_utilization.assign(nc, 0.0f);

    // Compute effective throughput per corridor
    std::vector<int> effective_throughput(nc);
    std::vector<int> remaining_capacity(nc);
    for (int c = 0; c < nc; c++) {
        int raw = (network.corridors[c].traverse_time > 0)
            ? horizon_ticks / network.corridors[c].traverse_time
            : 0;
        effective_throughput[c] = static_cast<int>(raw * direction_switch_factor);
        if (effective_throughput[c] < 1 && raw > 0)
            effective_throughput[c] = 1;  // at least 1 if raw > 0
        remaining_capacity[c] = effective_throughput[c];
    }

    // Sort demands by path bottleneck (tightest paths first — greedy)
    struct DemandEntry {
        int idx;
        int bottleneck;
    };
    std::vector<DemandEntry> sorted_demands;
    for (int i = 0; i < static_cast<int>(demands.size()); i++) {
        int bn = INT_MAX;
        for (int cid : demands[i].path_corridor_ids) {
            if (cid >= 0 && cid < nc) {
                bn = std::min(bn, effective_throughput[cid]);
            }
        }
        sorted_demands.push_back({i, bn});
    }
    std::sort(sorted_demands.begin(), sorted_demands.end(),
        [](const DemandEntry& a, const DemandEntry& b) {
            return a.bottleneck < b.bottleneck;  // tightest first
        });

    // Greedy assignment
    for (const auto& de : sorted_demands) {
        const auto& d = demands[de.idx];
        // Find min remaining capacity along path
        int min_cap = INT_MAX;
        for (int cid : d.path_corridor_ids) {
            if (cid >= 0 && cid < nc) {
                min_cap = std::min(min_cap, remaining_capacity[cid]);
            }
        }
        if (min_cap == INT_MAX) min_cap = 0;

        int assigned = std::min(d.demand, min_cap);
        if (assigned <= 0) continue;

        // Consume capacity
        for (int cid : d.path_corridor_ids) {
            if (cid >= 0 && cid < nc) {
                remaining_capacity[cid] -= assigned;
            }
        }
        result.heuristic_flow += assigned;
    }

    // Compute utilization
    for (int c = 0; c < nc; c++) {
        if (effective_throughput[c] > 0) {
            int consumed = effective_throughput[c] - remaining_capacity[c];
            result.corridor_utilization[c] =
                static_cast<float>(consumed) / static_cast<float>(effective_throughput[c]);
        } else {
            result.corridor_utilization[c] = 0.0f;
        }
    }

    // Identify bottleneck corridors (utilization >= 0.8)
    for (int c = 0; c < nc; c++) {
        if (result.corridor_utilization[c] >= 0.8f) {
            result.bottleneck_corridors.push_back(c);
        }
    }

    return result;
}
