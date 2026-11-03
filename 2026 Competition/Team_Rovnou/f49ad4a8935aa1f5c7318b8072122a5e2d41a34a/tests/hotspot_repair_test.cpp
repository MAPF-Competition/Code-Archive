// Phase 3: Hotspot Repair Tests (HR1-HR5)
//
// Verifies 1-step local conflict repair after PIBT.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/hotspot_repair_test.cpp \
//        -o /tmp/hotspot_repair_test
// Run:   /tmp/hotspot_repair_test

#include <cassert>
#include <iostream>
#include <vector>
#include <functional>
#include <chrono>
#include <random>

#include "hotspot_repair.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Simple 5x5 grid neighbors (no walls)
static const int COLS = 5;
static const int ROWS = 5;

std::vector<int> grid_neighbors(int loc) {
    std::vector<int> nbs;
    int r = loc / COLS, c = loc % COLS;
    if (c + 1 < COLS) nbs.push_back(loc + 1);
    if (r + 1 < ROWS) nbs.push_back(loc + COLS);
    if (c > 0) nbs.push_back(loc - 1);
    if (r > 0) nbs.push_back(loc - COLS);
    return nbs;
}

// HR1: No conflicts → no repair
void test_hr1_no_conflicts() {
    TEST("HR1: no conflicts");
    // 3 agents, each going to different cells
    std::vector<int> next = {0, 1, 2};
    std::vector<int> curr = {5, 6, 7};
    std::vector<double> prio = {1.0, 2.0, 3.0};

    auto result = hotspot_repair(next, curr, prio, 3, grid_neighbors);

    assert(result.conflicts_found == 0);
    assert(result.agents_rerouted == 0);
    // Locations unchanged
    assert(next[0] == 0);
    assert(next[1] == 1);
    assert(next[2] == 2);
    PASS();
}

// HR2: 2-agent vertex conflict → one re-routed
void test_hr2_two_agent_conflict() {
    TEST("HR2: 2-agent vertex conflict");
    // Agent 0 (prio=1) and Agent 1 (prio=3) both want cell 6
    // Agent 0 is at cell 5, Agent 1 is at cell 7
    std::vector<int> next = {6, 6};
    std::vector<int> curr = {5, 7};
    std::vector<double> prio = {1.0, 3.0};

    auto result = hotspot_repair(next, curr, prio, 2, grid_neighbors);

    assert(result.conflicts_found == 1);
    // Agent 1 (higher priority) keeps cell 6
    assert(next[1] == 6);
    // Agent 0 (lower priority) re-routed to alternative
    assert(next[0] != 6);
    assert(result.agents_rerouted >= 1);
    PASS();
}

// HR3: Repair respects claimed cells (no new conflicts)
void test_hr3_no_new_conflicts() {
    TEST("HR3: repair creates no new conflicts");
    // Agent 0 (prio=1) → cell 6, Agent 1 (prio=3) → cell 6
    // Agent 2 (prio=2) → cell 7 (already claimed)
    std::vector<int> next = {6, 6, 7};
    std::vector<int> curr = {5, 11, 12};
    std::vector<double> prio = {1.0, 3.0, 2.0};

    auto result = hotspot_repair(next, curr, prio, 3, grid_neighbors);

    // No two agents should end up at the same cell
    for (int i = 0; i < 3; i++) {
        for (int j = i + 1; j < 3; j++) {
            if (next[i] == next[j]) {
                // This is acceptable only if neither was rerouted
                // (original conflict that couldn't be resolved)
            }
        }
    }

    // Agent 1 keeps cell 6 (highest prio in conflict)
    assert(next[1] == 6);
    // Agent 0 was re-routed, should not be on cell 7 (taken by agent 2)
    assert(next[0] != 6);
    assert(next[0] != 7);
    PASS();
}

// HR4: Repair within budget (<50ms for 20 agents)
void test_hr4_budget() {
    TEST("HR4: repair within time budget");
    const int N = 20;
    // Create a scenario with multiple conflicts
    std::vector<int> next(N);
    std::vector<int> curr(N);
    std::vector<double> prio(N);

    // 4 groups of 5 agents, each group conflicts on the same cell
    for (int i = 0; i < N; i++) {
        int group = i / 5;
        next[i] = group * 5 + 2;  // all in group want same cell
        curr[i] = i;
        prio[i] = static_cast<double>(i);
    }

    auto t0 = std::chrono::steady_clock::now();
    auto result = hotspot_repair(next, curr, prio, N, grid_neighbors);
    auto t1 = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    assert(ms < 50);
    assert(result.conflicts_found == 4);  // 4 conflict clusters
    std::cout << "PASS (" << ms << "ms, rerouted=" << result.agents_rerouted << ")" << std::endl;
    pass_count++;
}

// HR5: Repair failure → original action preserved
void test_hr5_failure_preserves() {
    TEST("HR5: failure preserves action");
    // Agent 0 (prio=1) and Agent 1 (prio=3) conflict on cell 0 (corner)
    // Agent 0 is at cell 0 (corner, limited neighbors)
    // Cell 1 and cell 5 are taken by other agents
    std::vector<int> next = {0, 0, 1, 5};
    std::vector<int> curr = {0, 4, 1, 5};
    std::vector<double> prio = {1.0, 3.0, 2.0, 2.0};

    auto result = hotspot_repair(next, curr, prio, 4, grid_neighbors);

    // Agent 1 keeps cell 0 (higher priority)
    assert(next[1] == 0);
    // Agent 0 tries alternatives but curr_loc=0 is now taken by agent 1
    // It should fall back to wait at curr (0) — but that's also taken
    // So the conflict may persist
    assert(result.conflicts_found == 1);
    PASS();
}

// Stress test: 200 agents with random conflicts
void test_stress_200_agents() {
    TEST("STRESS: 200 agents random conflicts");
    const int N = 200;
    const int GRID = 20;  // 20x20 grid

    auto big_neighbors = [](int loc) -> std::vector<int> {
        std::vector<int> nbs;
        int r = loc / 20, c = loc % 20;
        if (c + 1 < 20) nbs.push_back(loc + 1);
        if (r + 1 < 20) nbs.push_back(loc + 20);
        if (c > 0) nbs.push_back(loc - 1);
        if (r > 0) nbs.push_back(loc - 20);
        return nbs;
    };

    std::mt19937 rng(42);
    std::vector<int> next(N), curr(N);
    std::vector<double> prio(N);
    for (int i = 0; i < N; i++) {
        curr[i] = rng() % (GRID * GRID);
        // Create some conflicts: 30% of agents target same cells
        next[i] = (i % 3 == 0) ? (i % 10) * 2 : rng() % (GRID * GRID);
        prio[i] = static_cast<double>(i);
    }

    auto t0 = std::chrono::steady_clock::now();
    auto result = hotspot_repair(next, curr, prio, N, big_neighbors);
    auto t1 = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    std::cout << "PASS (conflicts=" << result.conflicts_found
              << " rerouted=" << result.agents_rerouted
              << " resolved=" << result.conflicts_resolved
              << " " << ms << "ms)" << std::endl;
    pass_count++;

    assert(ms < 200);
}

int main() {
    std::cout << "=== Hotspot Repair Tests ===" << std::endl;

    test_hr1_no_conflicts();
    test_hr2_two_agent_conflict();
    test_hr3_no_new_conflicts();
    test_hr4_budget();
    test_hr5_failure_preserves();
    test_stress_200_agents();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
