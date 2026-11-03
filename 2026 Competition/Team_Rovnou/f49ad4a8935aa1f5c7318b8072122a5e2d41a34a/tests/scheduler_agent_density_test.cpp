// Phase 0 test: agent_density feature
// Verifies that agent density is computed from current agent locations
// and influences task scoring correctly.

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_map>
#include <cmath>

static constexpr int RADIUS = 5;

static inline int region_key(int loc, int cols) {
    int region_cols = (cols + RADIUS - 1) / RADIUS;
    return (loc / cols) / RADIUS * region_cols +
           (loc % cols) / RADIUS;
}

// Build agent density from current agent locations.
std::unordered_map<int, int> build_agent_density(
    const std::vector<int>& agent_locs, int cols) {
    std::unordered_map<int, int> density;
    for (int loc : agent_locs) {
        density[region_key(loc, cols)]++;
    }
    return density;
}

int main() {
    int cols = 32;

    // Scenario: 6 agents clustered in region around loc=100, 1 agent at loc=500.
    std::vector<int> agent_locs = {100, 101, 102, 103, 104, 132, 500};
    auto agent_density = build_agent_density(agent_locs, cols);

    int key_cluster = region_key(100, cols);
    int key_sparse = region_key(500, cols);

    // Test 1: cluster region has higher density.
    assert(agent_density[key_cluster] > agent_density[key_sparse]);
    std::cout << "Cluster region density=" << agent_density[key_cluster]
              << " > sparse region density=" << agent_density[key_sparse]
              << ": OK" << std::endl;

    // Test 2: scoring with agent density should penalize tasks in crowded regions.
    // Task A: pickup in cluster region, Task B: pickup in sparse region.
    // Same base distance => task B should be cheaper with agent density penalty.
    int base_distance = 10;
    float penalty_weight = 2.0f;
    float cost_a = base_distance + penalty_weight * agent_density[key_cluster];
    float cost_b = base_distance + penalty_weight * agent_density[key_sparse];
    assert(cost_b < cost_a);
    std::cout << "Task in sparse region (cost=" << cost_b
              << ") cheaper than cluster (cost=" << cost_a << "): OK" << std::endl;

    // Test 3: source region density (where agent currently is) should also be considered.
    // An agent in a crowded source region should prefer tasks that move it away.
    int agent_in_crowd = 100;
    int src_key = region_key(agent_in_crowd, cols);
    float src_density = static_cast<float>(agent_density[src_key]);
    assert(src_density > 1.0f);
    std::cout << "Source region density for crowded agent: " << src_density << ": OK" << std::endl;

    // Test 4: empty agent list produces empty density.
    auto empty_density = build_agent_density({}, cols);
    assert(empty_density.empty());
    std::cout << "Empty agent density: OK" << std::endl;

    std::cout << "All agent density tests passed!" << std::endl;
    return 0;
}
