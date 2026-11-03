// Unit test: Corridor-load-aware scheduler cost (root cause fix).
//
// Validates the corridor load tracking and penalty computation
// that will be added to TaskScheduler.cpp.
//
// The key insight: BFS shortest path from agent to task crosses specific
// corridors. If many agents are assigned tasks that share corridors,
// those corridors become bottlenecks → STOP_TPG 45%.
//
// Build: g++ -std=c++17 -O2 -o corridor_load_scheduler_test \
//        tests/corridor_load_scheduler_test.cpp
// Run:   ./corridor_load_scheduler_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <iomanip>

// ============================================================
// Corridor load tracker for scheduler
// ============================================================

struct CorridorLoadTracker {
    // Per-corridor committed load from assignments in this scheduling round
    std::vector<int> committed_load;
    int num_corridors = 0;

    void init(int n) {
        num_corridors = n;
        committed_load.assign(n, 0);
    }

    void reset() {
        std::fill(committed_load.begin(), committed_load.end(), 0);
    }

    void commit(int corridor_id) {
        if (corridor_id >= 0 && corridor_id < num_corridors)
            committed_load[corridor_id]++;
    }

    void uncommit(int corridor_id) {
        if (corridor_id >= 0 && corridor_id < num_corridors)
            committed_load[corridor_id] = std::max(0, committed_load[corridor_id] - 1);
    }

    int load(int corridor_id) const {
        if (corridor_id < 0 || corridor_id >= num_corridors) return 0;
        return committed_load[corridor_id];
    }
};

// Corridor load penalty for task assignment.
// Penalizes tasks whose path crosses overloaded corridors.
//
// For each corridor on the path:
//   if load > capacity: penalty += weight * sqrt(load - capacity)
//
// Parameters:
//   weight: scaling factor (0 = disabled)
//   capacity: per-corridor capacity before penalty kicks in
//   max_penalty: clamp to prevent extreme values
static float corridor_load_penalty(
    const CorridorLoadTracker& tracker,
    const std::vector<int>& corridors_on_path,
    float weight,
    int capacity,
    float max_penalty)
{
    if (weight <= 0.0f) return 0.0f;
    float penalty = 0.0f;
    for (int cor : corridors_on_path) {
        int load = tracker.load(cor);
        if (load > capacity) {
            float excess = static_cast<float>(load - capacity);
            penalty += std::sqrt(excess);
        }
    }
    return std::min(weight * penalty, max_penalty);
}

// ============================================================
// Test infrastructure
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;

#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { \
        tests_passed++; \
    } \
} while(0)

// ============================================================
// Tests: tracker operations
// ============================================================

void test_tracker_init_and_reset() {
    CorridorLoadTracker t;
    t.init(10);
    CHECK(t.num_corridors == 10, "10 corridors");
    for (int i = 0; i < 10; i++)
        CHECK(t.load(i) == 0, "initial load = 0");

    t.commit(3);
    t.commit(3);
    CHECK(t.load(3) == 2, "after 2 commits");
    t.reset();
    CHECK(t.load(3) == 0, "after reset");
    std::cout << "  test_tracker_init_and_reset: PASSED" << std::endl;
}

void test_tracker_commit_uncommit() {
    CorridorLoadTracker t;
    t.init(5);

    t.commit(0); t.commit(0); t.commit(0);
    t.commit(1);
    t.commit(2); t.commit(2);
    CHECK(t.load(0) == 3, "corridor 0 = 3");
    CHECK(t.load(1) == 1, "corridor 1 = 1");
    CHECK(t.load(2) == 2, "corridor 2 = 2");
    CHECK(t.load(3) == 0, "corridor 3 = 0");

    t.uncommit(0);
    CHECK(t.load(0) == 2, "after uncommit: 2");

    // Uncommit below zero
    t.uncommit(3); t.uncommit(3);
    CHECK(t.load(3) == 0, "clamped to 0");

    // Out of range
    t.commit(-1);
    t.commit(100);
    CHECK(t.load(-1) == 0, "invalid corridor");

    std::cout << "  test_tracker_commit_uncommit: PASSED" << std::endl;
}

// ============================================================
// Tests: penalty computation
// ============================================================

void test_penalty_no_overload() {
    CorridorLoadTracker t;
    t.init(5);
    t.commit(0); t.commit(1); // load=1 each

    std::vector<int> path_corridors = {0, 1};
    float p = corridor_load_penalty(t, path_corridors, 3.0f, 2, 10.0f);
    CHECK(p == 0.0f, "no penalty when load <= capacity");
    std::cout << "  test_penalty_no_overload: PASSED" << std::endl;
}

void test_penalty_single_overloaded() {
    CorridorLoadTracker t;
    t.init(5);
    for (int i = 0; i < 5; i++) t.commit(0); // load=5

    std::vector<int> path_corridors = {0};
    // excess = 5 - 2 = 3, penalty = 3.0 * sqrt(3) ≈ 5.196
    float p = corridor_load_penalty(t, path_corridors, 3.0f, 2, 20.0f);
    CHECK(p > 5.0f && p < 5.5f, "penalty ~5.2 for load=5, cap=2");
    std::cout << "  test_penalty_single_overloaded: PASSED" << std::endl;
}

void test_penalty_multiple_corridors() {
    CorridorLoadTracker t;
    t.init(5);
    for (int i = 0; i < 8; i++) t.commit(0); // load=8
    for (int i = 0; i < 4; i++) t.commit(1); // load=4

    // Path crosses both corridor 0 (excess=6) and corridor 1 (excess=2)
    std::vector<int> path_corridors = {0, 1};
    // penalty = 3.0 * (sqrt(6) + sqrt(2)) ≈ 3.0 * (2.449 + 1.414) ≈ 11.59
    float p = corridor_load_penalty(t, path_corridors, 3.0f, 2, 20.0f);
    CHECK(p > 11.0f && p < 12.0f, "combined penalty ~11.6");
    std::cout << "  test_penalty_multiple_corridors: PASSED" << std::endl;
}

void test_penalty_clamped() {
    CorridorLoadTracker t;
    t.init(5);
    for (int i = 0; i < 50; i++) t.commit(0); // extreme load

    std::vector<int> path_corridors = {0};
    float p = corridor_load_penalty(t, path_corridors, 3.0f, 2, 10.0f);
    CHECK(p == 10.0f, "penalty clamped to max=10");
    std::cout << "  test_penalty_clamped: PASSED" << std::endl;
}

void test_penalty_disabled() {
    CorridorLoadTracker t;
    t.init(5);
    for (int i = 0; i < 10; i++) t.commit(0);

    std::vector<int> path_corridors = {0};
    float p = corridor_load_penalty(t, path_corridors, 0.0f, 2, 10.0f);
    CHECK(p == 0.0f, "disabled when weight=0");
    std::cout << "  test_penalty_disabled: PASSED" << std::endl;
}

void test_penalty_empty_path() {
    CorridorLoadTracker t;
    t.init(5);
    for (int i = 0; i < 10; i++) t.commit(0);

    std::vector<int> path_corridors = {};
    float p = corridor_load_penalty(t, path_corridors, 3.0f, 2, 10.0f);
    CHECK(p == 0.0f, "no penalty for path with no corridors");
    std::cout << "  test_penalty_empty_path: PASSED" << std::endl;
}

// ============================================================
// Tests: scheduling scenario
// ============================================================

void test_scheduling_scenario() {
    // 10 agents, 10 tasks. 3 corridors.
    // Tasks 0-4 require corridor 0.
    // Tasks 5-7 require corridor 1.
    // Tasks 8-9 require corridor 2.
    //
    // Without corridor load penalty: all agents prefer nearest task.
    // With penalty: agents spread across corridors.

    CorridorLoadTracker t;
    t.init(3);

    // Simulate greedy assignment without penalty
    struct TaskInfo {
        int corridor;
        float base_cost;
    };
    std::vector<TaskInfo> tasks = {
        {0, 5.0f}, {0, 6.0f}, {0, 4.0f}, {0, 7.0f}, {0, 5.0f},
        {1, 8.0f}, {1, 9.0f}, {1, 7.0f},
        {2, 10.0f}, {2, 11.0f},
    };

    // Without penalty: first 5 tasks are cheapest, all use corridor 0
    std::vector<int> greedy_order;
    for (int i = 0; i < 10; i++) greedy_order.push_back(i);
    std::sort(greedy_order.begin(), greedy_order.end(),
              [&](int a, int b) { return tasks[a].base_cost < tasks[b].base_cost; });

    std::cout << "  Without penalty:" << std::endl;
    std::cout << "    Assignment order: ";
    for (int i : greedy_order) std::cout << i << "(c" << tasks[i].corridor << ") ";
    std::cout << std::endl;

    // With penalty: simulate sequential assignment with corridor tracking
    t.reset();
    std::vector<bool> assigned(10, false);
    std::vector<int> penalty_order;

    float WEIGHT = 3.0f;
    int CAPACITY = 2;
    float MAX_PEN = 10.0f;

    for (int round = 0; round < 10; round++) {
        int best = -1;
        float best_total = 1e9f;
        for (int i = 0; i < 10; i++) {
            if (assigned[i]) continue;
            std::vector<int> cors = {tasks[i].corridor};
            float pen = corridor_load_penalty(t, cors, WEIGHT, CAPACITY, MAX_PEN);
            float total = tasks[i].base_cost + pen;
            if (total < best_total) { best_total = total; best = i; }
        }
        assigned[best] = true;
        penalty_order.push_back(best);
        t.commit(tasks[best].corridor);
    }

    std::cout << "  With penalty:" << std::endl;
    std::cout << "    Assignment order: ";
    for (int i : penalty_order) std::cout << i << "(c" << tasks[i].corridor << ") ";
    std::cout << std::endl;

    // Verify: with penalty, corridor 0 should not get all 5 first
    int first_5_c0_greedy = 0, first_5_c0_penalty = 0;
    for (int i = 0; i < 5; i++) {
        if (tasks[greedy_order[i]].corridor == 0) first_5_c0_greedy++;
        if (tasks[penalty_order[i]].corridor == 0) first_5_c0_penalty++;
    }

    std::cout << "    First 5 in corridor 0: greedy=" << first_5_c0_greedy
              << " penalty=" << first_5_c0_penalty << std::endl;

    CHECK(first_5_c0_penalty < first_5_c0_greedy,
          "penalty should spread load across corridors");

    // Final load distribution
    CorridorLoadTracker final_t;
    final_t.init(3);
    for (int i : penalty_order) final_t.commit(tasks[i].corridor);
    std::cout << "    Final loads: c0=" << final_t.load(0)
              << " c1=" << final_t.load(1)
              << " c2=" << final_t.load(2) << std::endl;

    std::cout << "  test_scheduling_scenario: PASSED" << std::endl;
}

void test_incremental_cost_increase() {
    // As more agents use a corridor, the penalty should increase.
    CorridorLoadTracker t;
    t.init(1);

    std::vector<int> cors = {0};
    float prev_pen = 0.0f;
    std::cout << "  Incremental penalty (weight=3, cap=2):" << std::endl;
    std::cout << "    ";
    for (int load = 0; load <= 15; load++) {
        float p = corridor_load_penalty(t, cors, 3.0f, 2, 20.0f);
        std::cout << "load=" << load << "→" << std::fixed << std::setprecision(1) << p << " ";
        CHECK(p >= prev_pen, "penalty non-decreasing");
        prev_pen = p;
        t.commit(0);
    }
    std::cout << std::endl;
    std::cout << "  test_incremental_cost_increase: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Corridor Load Scheduler Tests ===" << std::endl;

    std::cout << std::endl << "--- Tracker operations ---" << std::endl;
    test_tracker_init_and_reset();
    test_tracker_commit_uncommit();

    std::cout << std::endl << "--- Penalty computation ---" << std::endl;
    test_penalty_no_overload();
    test_penalty_single_overloaded();
    test_penalty_multiple_corridors();
    test_penalty_clamped();
    test_penalty_disabled();
    test_penalty_empty_path();

    std::cout << std::endl << "--- Scheduling scenario ---" << std::endl;
    test_scheduling_scenario();
    test_incremental_cost_increase();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
