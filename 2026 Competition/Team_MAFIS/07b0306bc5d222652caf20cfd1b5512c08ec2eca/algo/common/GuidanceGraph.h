#pragma once
#include "SharedEnv.h"
#include "Types.h"
#include <vector>
#include <string>

using namespace DefaultPlanner;

// Precomputed directional guidance weights for structured maps.
// Creates one-way "highways" in warehouse/sortation aisles to eliminate head-on conflicts.
// For open maps, uses uniform weights (no guidance).

class GuidanceGraph {
public:
    // Build guidance weights for the given map
    void build(SharedEnvironment* env);

    // Get the guidance flow array (can be added to existing flow)
    const std::vector<Int4>& get_weights() const { return weights; }

    // Check if guidance is active for this map
    bool is_active() const { return active; }

    // Apply guidance to a flow array (adds guidance weights)
    void apply_to_flow(std::vector<Int4>& flow) const;

private:
    std::vector<Int4> weights;
    bool active = false;

    void build_warehouse_guidance(SharedEnvironment* env);
    void build_open_guidance(SharedEnvironment* env);

    // Detect if map is warehouse-like (has regular aisle structure)
    bool detect_warehouse_structure(SharedEnvironment* env);
};
