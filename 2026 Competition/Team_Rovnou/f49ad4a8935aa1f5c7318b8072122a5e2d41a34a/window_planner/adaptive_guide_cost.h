#pragma once
// Phase 1: Adaptive Guide Cost.
// Online per-edge cost for guide paths based on live corridor metrics.
// Soft guidance: discourages congested corridors, NEVER hard-blocks.

#include "corridor_metrics.h"
#include <vector>
#include <cmath>
#include <algorithm>

struct AdaptiveGuideWeights {
    float ws_stall = 5.0f;    // stall dominant per Phase 0 profile
    float ws_queue = 3.0f;    // queue is secondary
    float ws_demand = 8.0f;   // oversaturation penalty
    float ws_contra = 2.0f;   // contraflow penalty
    int max_penalty = 80;     // hard cap, well below v1's 500
};

struct AdaptiveGuideCost {
    const CorridorMetricsTracker* metrics = nullptr;
    AdaptiveGuideWeights weights;

    void set_metrics(const CorridorMetricsTracker* m) { metrics = m; }

    // Compute adaptive cost for edge (from_cell → to_cell).
    // Returns 0 for non-corridor edges or when metrics unavailable.
    // cell_to_corridor: maps cell → corridor id (-1 if not corridor)
    int edge_cost(int from_cell, int to_cell,
                  const std::vector<int>* cell_to_corridor) const {
        if (!metrics || !cell_to_corridor) return 0;

        // Check if this edge enters a corridor
        auto ei = metrics->check_entering(from_cell, to_cell);
        if (ei.corridor_id < 0) return 0;

        int c = ei.corridor_id;
        int dir = ei.direction;
        if (c >= metrics->num_corridors || dir < 0 || dir > 1) return 0;

        // Compute pressure components from live metrics
        float queue_p = metrics->get_queue_pressure(c, dir);
        float stall_p = metrics->get_stall_pressure(c);
        float demand_r = metrics->get_demand_ratio(c, dir);
        int contra_intent = (dir == 0)
            ? metrics->snapshot[c].entry_intent[1]
            : metrics->snapshot[c].entry_intent[0];

        float cost = weights.ws_stall * stall_p
                   + weights.ws_queue * queue_p
                   + weights.ws_demand * std::max(0.0f, demand_r - 1.0f)
                   + weights.ws_contra * std::sqrt(static_cast<float>(std::max(0, contra_intent)));

        int result = static_cast<int>(cost + 0.5f);
        return std::clamp(result, 0, weights.max_penalty);
    }
};
