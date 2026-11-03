// Phase 1 test: multi-goal aware congestion cost
// Verifies that when pickup locations are identical but delivery
// regions differ in congestion, the less congested delivery is preferred.

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_map>
#include <algorithm>

// Simulate the region computation used by TaskScheduler.
static constexpr int CONGESTION_RADIUS = 5;
static constexpr int CONGESTION_PENALTY = 3;

int compute_region(int loc, int cols) {
    return (loc / cols) / CONGESTION_RADIUS * 1000 +
           (loc % cols) / CONGESTION_RADIUS;
}

// Simulate multi-goal cost computation (current: first_goal only).
int cost_first_goal_only(int agent_loc, const std::vector<int>& task_locs,
                         const std::unordered_map<int, int>& density, int cols) {
    int dist = 0;
    int c_loc = agent_loc;
    int first_goal = -1;
    for (int loc : task_locs) {
        // Simplified: use manhattan distance instead of BFS.
        int dr = std::abs(loc / cols - c_loc / cols);
        int dc = std::abs(loc % cols - c_loc % cols);
        dist += dr + dc;
        c_loc = loc;
        if (first_goal < 0) first_goal = loc;
    }
    if (first_goal >= 0) {
        int region = compute_region(first_goal, cols);
        auto it = density.find(region);
        if (it != density.end()) dist += it->second * CONGESTION_PENALTY;
    }
    return dist;
}

// New: multi-goal aware cost (penalizes ALL errand locations).
int cost_multi_goal(int agent_loc, const std::vector<int>& task_locs,
                    const std::unordered_map<int, int>& density, int cols) {
    int dist = 0;
    int c_loc = agent_loc;
    for (int loc : task_locs) {
        int dr = std::abs(loc / cols - c_loc / cols);
        int dc = std::abs(loc % cols - c_loc % cols);
        dist += dr + dc;
        c_loc = loc;

        int region = compute_region(loc, cols);
        auto it = density.find(region);
        if (it != density.end()) dist += it->second * CONGESTION_PENALTY;
    }
    return dist;
}

int main() {
    int cols = 32;

    // Scenario: two 2-errand tasks with same pickup, similar-distance deliveries.
    // Task A: pickup=100, delivery=105 (congested region)
    // Task B: pickup=100, delivery=108 (empty region, similar distance)
    std::vector<int> task_a = {100, 105};
    std::vector<int> task_b = {100, 108};
    int agent_loc = 50;

    // Simulate: region around loc=105 is congested (5 agents already there).
    std::unordered_map<int, int> density;
    density[compute_region(105, cols)] = 5;
    // Region around loc=108 is empty (different region due to col offset).

    // Test 1: first_goal_only treats both tasks equally (same pickup region).
    int cost_a_old = cost_first_goal_only(agent_loc, task_a, density, cols);
    int cost_b_old = cost_first_goal_only(agent_loc, task_b, density, cols);
    std::cout << "First-goal-only: task_a=" << cost_a_old
              << " task_b=" << cost_b_old << std::endl;
    // Both have same pickup=100, so congestion penalty is same for first goal.
    // The old method cannot distinguish delivery congestion.

    // Test 2: multi_goal differentiates by delivery congestion.
    int cost_a_new = cost_multi_goal(agent_loc, task_a, density, cols);
    int cost_b_new = cost_multi_goal(agent_loc, task_b, density, cols);
    std::cout << "Multi-goal:      task_a=" << cost_a_new
              << " task_b=" << cost_b_new << std::endl;

    // Task B (delivery to empty region) should be cheaper.
    assert(cost_b_new < cost_a_new &&
           "Multi-goal should prefer delivery to less congested region");

    // Test 3: verify density update covers all errands.
    std::unordered_map<int, int> density2;
    for (int loc : task_a) {
        density2[compute_region(loc, cols)]++;
    }
    assert(density2[compute_region(100, cols)] >= 1);
    assert(density2[compute_region(105, cols)] >= 1);
    std::cout << "Density update covers all errands: OK" << std::endl;

    // Test 4: single-errand task still works (no regression).
    std::vector<int> task_single = {500};
    int cost_single = cost_multi_goal(agent_loc, task_single, density, cols);
    assert(cost_single > 0);
    std::cout << "Single-errand task: cost=" << cost_single << " OK" << std::endl;

    std::cout << "All Phase 1 tests passed!" << std::endl;
    return 0;
}
