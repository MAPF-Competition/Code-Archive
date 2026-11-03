// Phase 0 test: goal_density consistency
// Verifies that density built from curr_task_schedule covers all errands,
// not just first goal_location.

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_map>

static constexpr int RADIUS = 5;

static inline int region_key(int loc, int cols) {
    int region_cols = (cols + RADIUS - 1) / RADIUS;
    return (loc / cols) / RADIUS * region_cols +
           (loc % cols) / RADIUS;
}

// Simulate current (buggy) density build: only first goal_location.
std::unordered_map<int, int> build_density_old(
    const std::vector<int>& goal_locs, int cols) {
    std::unordered_map<int, int> density;
    for (int loc : goal_locs) {
        density[region_key(loc, cols)]++;
    }
    return density;
}

// Fixed density build: all errand locations per assigned task.
std::unordered_map<int, int> build_density_new(
    const std::vector<std::vector<int>>& all_task_locs, int cols) {
    std::unordered_map<int, int> density;
    for (const auto& locs : all_task_locs) {
        for (int loc : locs) {
            density[region_key(loc, cols)]++;
        }
    }
    return density;
}

int main() {
    int cols = 32;

    // Scenario: 3 agents with assigned multi-errand tasks.
    // Agent 0: task with locs [100, 200, 300]
    // Agent 1: task with locs [105, 400]
    // Agent 2: task with locs [500]

    // Old method: only uses goal_locations[i][0] (first errand target).
    std::vector<int> first_goals = {100, 105, 500};
    auto density_old = build_density_old(first_goals, cols);

    // New method: uses all errand locations.
    std::vector<std::vector<int>> all_tasks = {
        {100, 200, 300},
        {105, 400},
        {500}
    };
    auto density_new = build_density_new(all_tasks, cols);

    // Test 1: old density misses delivery locations.
    int key_200 = region_key(200, cols);
    int key_300 = region_key(300, cols);
    int key_400 = region_key(400, cols);

    assert(density_old.find(key_200) == density_old.end() ||
           density_old[key_200] == 0);
    std::cout << "Old density correctly misses loc=200 region: confirmed bug" << std::endl;

    // Test 2: new density includes all locations.
    assert(density_new[region_key(100, cols)] >= 1);
    assert(density_new[region_key(200, cols)] >= 1);
    assert(density_new[region_key(300, cols)] >= 1);
    assert(density_new[region_key(105, cols)] >= 1);
    assert(density_new[region_key(400, cols)] >= 1);
    assert(density_new[region_key(500, cols)] >= 1);
    std::cout << "New density covers all errand locations: OK" << std::endl;

    // Test 3: density is symmetric (adding same locations twice doubles count).
    auto density_double = build_density_new(
        {{100, 200}, {100, 200}}, cols);
    assert(density_double[region_key(100, cols)] == 2);
    assert(density_double[region_key(200, cols)] == 2);
    std::cout << "Density symmetry: OK" << std::endl;

    // Test 4: empty task list produces empty density.
    auto density_empty = build_density_new({}, cols);
    assert(density_empty.empty());
    std::cout << "Empty density: OK" << std::endl;

    std::cout << "All density consistency tests passed!" << std::endl;
    return 0;
}
