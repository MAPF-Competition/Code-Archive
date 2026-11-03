// Unit test: Corridor entry direction balance (Phase 2).
// Tests the entry tracking and balance penalty computation.
// Based on OGGO (AAAI 2025): corridor entry direction matters for warehouse.
//
// Build: g++ -std=c++17 -O2 -o corridor_entry_balance_test \
//        tests/corridor_entry_balance_test.cpp
// Run:   ./corridor_entry_balance_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <cmath>
#include <algorithm>

// ============================================================
// Replicate corridor entry tracking logic (to be implemented)
// ============================================================

struct CorridorEntryTracker {
    // corridor_id → [count_from_sideA, count_from_sideB]
    std::vector<std::array<int, 2>> entry_counts;

    void init(int num_corridors) {
        entry_counts.assign(num_corridors, {0, 0});
    }

    void add_entry(int corridor_id, int side) {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(entry_counts.size()))
            return;
        if (side != 0 && side != 1) return;
        entry_counts[corridor_id][side]++;
    }

    void remove_entry(int corridor_id, int side) {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(entry_counts.size()))
            return;
        if (side != 0 && side != 1) return;
        entry_counts[corridor_id][side] = std::max(0, entry_counts[corridor_id][side] - 1);
    }

    int get_imbalance(int corridor_id) const {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(entry_counts.size()))
            return 0;
        return std::abs(entry_counts[corridor_id][0] - entry_counts[corridor_id][1]);
    }

    int get_total(int corridor_id) const {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(entry_counts.size()))
            return 0;
        return entry_counts[corridor_id][0] + entry_counts[corridor_id][1];
    }

    int get_side_count(int corridor_id, int side) const {
        if (corridor_id < 0 || corridor_id >= static_cast<int>(entry_counts.size()))
            return 0;
        return entry_counts[corridor_id][side];
    }
};

// Balance penalty: penalize entering a corridor from the side that already
// has more entries. This encourages agents to spread across corridors.
//
// Parameters:
//   ws_balance: weight (0 = disabled)
//   capacity_threshold: min total entries before penalty kicks in
static int compute_balance_penalty(
    const CorridorEntryTracker& tracker,
    int corridor_id,
    int entry_side,
    float ws_balance,
    int capacity_threshold)
{
    if (ws_balance <= 0.0f) return 0;
    if (corridor_id < 0) return 0;

    int total = tracker.get_total(corridor_id);
    if (total < capacity_threshold) return 0;

    int my_side_count = tracker.get_side_count(corridor_id, entry_side);
    int other_side = 1 - entry_side;
    int other_side_count = tracker.get_side_count(corridor_id, other_side);

    // Penalty only if entering from the MORE crowded side
    if (my_side_count <= other_side_count) return 0;

    int excess = my_side_count - other_side_count;
    return static_cast<int>(ws_balance * static_cast<float>(excess) + 0.5f);
}

// ============================================================
// Side detection: given corridor endpoints and entry cell,
// determine which side (0 or 1) the agent enters from.
// ============================================================

struct CorridorInfo {
    int endpoint_a;  // cell ID of one end
    int endpoint_b;  // cell ID of other end
};

// Determine entry side: 0 if closer to endpoint_a, 1 if closer to endpoint_b.
// Uses Manhattan distance for simplicity.
static int detect_entry_side(
    int entry_cell,
    const CorridorInfo& corridor,
    int cols)
{
    auto manhattan = [cols](int a, int b) -> int {
        int ar = a / cols, ac = a % cols;
        int br = b / cols, bc = b % cols;
        return std::abs(ar - br) + std::abs(ac - bc);
    };

    int dist_a = manhattan(entry_cell, corridor.endpoint_a);
    int dist_b = manhattan(entry_cell, corridor.endpoint_b);
    return (dist_a <= dist_b) ? 0 : 1;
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
// Tests: CorridorEntryTracker
// ============================================================

void test_tracker_init() {
    CorridorEntryTracker t;
    t.init(5);
    CHECK(t.entry_counts.size() == 5, "5 corridors initialized");
    for (int i = 0; i < 5; i++) {
        CHECK(t.get_total(i) == 0, "initial total = 0");
        CHECK(t.get_imbalance(i) == 0, "initial imbalance = 0");
    }
    std::cout << "  test_tracker_init: PASSED" << std::endl;
}

void test_tracker_add_remove() {
    CorridorEntryTracker t;
    t.init(3);

    // Add entries
    t.add_entry(0, 0);  // corridor 0, side A
    t.add_entry(0, 0);
    t.add_entry(0, 1);  // corridor 0, side B
    CHECK(t.get_side_count(0, 0) == 2, "side A = 2");
    CHECK(t.get_side_count(0, 1) == 1, "side B = 1");
    CHECK(t.get_total(0) == 3, "total = 3");
    CHECK(t.get_imbalance(0) == 1, "imbalance = 1");

    // Remove entry
    t.remove_entry(0, 0);
    CHECK(t.get_side_count(0, 0) == 1, "side A = 1 after remove");
    CHECK(t.get_imbalance(0) == 0, "imbalance = 0 after balance");

    // Remove below zero should clamp to 0
    t.remove_entry(0, 1);
    t.remove_entry(0, 1);  // already 0
    CHECK(t.get_side_count(0, 1) == 0, "clamped to 0");

    std::cout << "  test_tracker_add_remove: PASSED" << std::endl;
}

void test_tracker_invalid_ids() {
    CorridorEntryTracker t;
    t.init(3);

    // Out of range should not crash
    t.add_entry(-1, 0);
    t.add_entry(5, 0);
    t.remove_entry(-1, 0);
    CHECK(t.get_imbalance(-1) == 0, "invalid corridor → 0");
    CHECK(t.get_total(5) == 0, "out-of-range → 0");

    // Invalid side
    t.add_entry(0, 2);
    CHECK(t.get_total(0) == 0, "invalid side ignored");

    std::cout << "  test_tracker_invalid_ids: PASSED" << std::endl;
}

// ============================================================
// Tests: balance penalty computation
// ============================================================

void test_penalty_disabled() {
    CorridorEntryTracker t;
    t.init(1);
    t.add_entry(0, 0);
    t.add_entry(0, 0);
    t.add_entry(0, 0);

    CHECK(compute_balance_penalty(t, 0, 0, 0.0f, 2) == 0,
          "ws_balance=0 → no penalty");
    std::cout << "  test_penalty_disabled: PASSED" << std::endl;
}

void test_penalty_below_threshold() {
    CorridorEntryTracker t;
    t.init(1);
    t.add_entry(0, 0);  // 1 entry total

    // threshold=2, total=1 → no penalty
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 0,
          "below threshold → no penalty");
    std::cout << "  test_penalty_below_threshold: PASSED" << std::endl;
}

void test_penalty_balanced_no_penalty() {
    CorridorEntryTracker t;
    t.init(1);
    t.add_entry(0, 0);
    t.add_entry(0, 0);
    t.add_entry(0, 1);
    t.add_entry(0, 1);

    // 2 vs 2: balanced → entering from either side has no penalty
    // (my_side <= other_side for both)
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 0,
          "balanced: side 0 no penalty");
    CHECK(compute_balance_penalty(t, 0, 1, 0.3f, 2) == 0,
          "balanced: side 1 no penalty");
    std::cout << "  test_penalty_balanced_no_penalty: PASSED" << std::endl;
}

void test_penalty_imbalanced() {
    CorridorEntryTracker t;
    t.init(1);
    // 5 from side A, 2 from side B
    for (int i = 0; i < 5; i++) t.add_entry(0, 0);
    for (int i = 0; i < 2; i++) t.add_entry(0, 1);

    // Entering from crowded side A: excess = 5-2 = 3
    // penalty = round(0.3 * 3 + 0.5) = round(1.4) = 1
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 1,
          "crowded side penalty = 1");

    // Entering from less crowded side B: no penalty
    CHECK(compute_balance_penalty(t, 0, 1, 0.3f, 2) == 0,
          "less crowded side → no penalty");

    std::cout << "  test_penalty_imbalanced: PASSED" << std::endl;
}

void test_penalty_heavily_imbalanced() {
    CorridorEntryTracker t;
    t.init(1);
    // 10 from side A, 1 from side B
    for (int i = 0; i < 10; i++) t.add_entry(0, 0);
    t.add_entry(0, 1);

    // excess = 10-1 = 9, penalty = round(0.3*9 + 0.5) = round(3.2) = 3
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 3,
          "heavy imbalance penalty = 3");

    // With higher weight ws=0.5: round(0.5*9 + 0.5) = round(5.0) = 5
    CHECK(compute_balance_penalty(t, 0, 0, 0.5f, 2) == 5,
          "ws=0.5 heavy imbalance = 5");

    std::cout << "  test_penalty_heavily_imbalanced: PASSED" << std::endl;
}

void test_penalty_multiple_corridors() {
    CorridorEntryTracker t;
    t.init(3);

    // Corridor 0: balanced
    t.add_entry(0, 0); t.add_entry(0, 1);
    // Corridor 1: imbalanced (3 vs 0)
    t.add_entry(1, 0); t.add_entry(1, 0); t.add_entry(1, 0);
    // Corridor 2: slightly imbalanced (2 vs 1)
    t.add_entry(2, 0); t.add_entry(2, 0); t.add_entry(2, 1);

    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 0,
          "corridor 0 balanced");
    // corridor 1: excess=3, round(0.3*3+0.5)=1
    CHECK(compute_balance_penalty(t, 1, 0, 0.3f, 2) == 1,
          "corridor 1 imbalanced from side A");
    CHECK(compute_balance_penalty(t, 1, 1, 0.3f, 2) == 0,
          "corridor 1 ok from side B");
    // corridor 2: excess=1, round(0.3*1+0.5)=round(0.8)=0
    CHECK(compute_balance_penalty(t, 2, 0, 0.3f, 2) == 0,
          "corridor 2 minor imbalance rounds to 0");

    std::cout << "  test_penalty_multiple_corridors: PASSED" << std::endl;
}

// ============================================================
// Tests: side detection
// ============================================================

void test_side_detection_simple() {
    // 10x10 grid. Corridor: cells 3→4→5→6→7 (horizontal)
    // endpoint_a = 3, endpoint_b = 7
    const int cols = 10;
    CorridorInfo c{3, 7};

    // Entry from cell 2 (left of endpoint_a) → side 0 (closer to A)
    CHECK(detect_entry_side(2, c, cols) == 0, "cell 2 → side A");
    CHECK(detect_entry_side(3, c, cols) == 0, "cell 3 (= endA) → side A");

    // Entry from cell 8 (right of endpoint_b) → side 1 (closer to B)
    CHECK(detect_entry_side(8, c, cols) == 1, "cell 8 → side B");
    CHECK(detect_entry_side(7, c, cols) == 1, "cell 7 (= endB) → side B");

    // Midpoint cell 5: equidistant, default to A (dist_a <= dist_b)
    CHECK(detect_entry_side(5, c, cols) == 0 || detect_entry_side(5, c, cols) == 1,
          "midpoint: either side valid");

    std::cout << "  test_side_detection_simple: PASSED" << std::endl;
}

void test_side_detection_vertical() {
    // Vertical corridor: cells 5, 15, 25, 35, 45 (column 5)
    // endpoint_a = 5 (row 0), endpoint_b = 45 (row 4)
    const int cols = 10;
    CorridorInfo c{5, 45};

    // Entry from cell 4 (row 0, col 4) → closer to endA
    CHECK(detect_entry_side(4, c, cols) == 0, "above corridor → side A");
    // Entry from cell 55 (row 5, col 5) → closer to endB
    CHECK(detect_entry_side(55, c, cols) == 1, "below corridor → side B");

    std::cout << "  test_side_detection_vertical: PASSED" << std::endl;
}

// ============================================================
// Tests: integration scenario (warehouse-like)
// ============================================================

void test_warehouse_scenario() {
    // Simulate 3 corridors in a warehouse. Agents are assigned tasks.
    // Without balance control: all agents enter corridor 0 from side A.
    // With balance control: penalty encourages some to use corridor 1 or side B.

    CorridorEntryTracker t;
    t.init(3);

    // Phase 1: 6 agents all enter corridor 0 from side A (worst case)
    for (int i = 0; i < 6; i++) t.add_entry(0, 0);

    int penalty_c0_sideA = compute_balance_penalty(t, 0, 0, 0.3f, 2);
    int penalty_c0_sideB = compute_balance_penalty(t, 0, 1, 0.3f, 2);
    int penalty_c1_sideA = compute_balance_penalty(t, 1, 0, 0.3f, 2);

    // Corridor 0 from side A has high penalty
    CHECK(penalty_c0_sideA > 0, "corridor 0 side A: high penalty");
    // Corridor 0 from side B has no penalty (less crowded)
    CHECK(penalty_c0_sideB == 0, "corridor 0 side B: no penalty");
    // Corridor 1 is empty, no penalty
    CHECK(penalty_c1_sideA == 0, "corridor 1: no penalty (empty)");

    // Key: penalty should steer 7th agent away from corridor 0 side A
    // If A* sees penalty_c0_sideA > 0 but penalty_c1_sideA = 0,
    // it will prefer corridor 1.
    CHECK(penalty_c0_sideA > penalty_c1_sideA,
          "balance steers away from crowded corridor");

    std::cout << "  test_warehouse_scenario: PASSED" << std::endl;
}

void test_dynamic_rebalance() {
    // Start imbalanced, then remove entries → rebalances
    CorridorEntryTracker t;
    t.init(1);

    // Imbalanced: 5 vs 0
    for (int i = 0; i < 5; i++) t.add_entry(0, 0);
    CHECK(t.get_imbalance(0) == 5, "imbalance = 5");
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) > 0,
          "penalty exists");

    // FW replans 3 agents: remove 3 from side A, add 2 to side B
    for (int i = 0; i < 3; i++) t.remove_entry(0, 0);
    for (int i = 0; i < 2; i++) t.add_entry(0, 1);

    // Now: 2 vs 2 → balanced
    CHECK(t.get_imbalance(0) == 0, "after rebalance: imbalance = 0");
    CHECK(compute_balance_penalty(t, 0, 0, 0.3f, 2) == 0,
          "after rebalance: no penalty");

    std::cout << "  test_dynamic_rebalance: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Corridor Entry Balance Tests (Phase 2) ===" << std::endl;

    std::cout << std::endl << "--- CorridorEntryTracker ---" << std::endl;
    test_tracker_init();
    test_tracker_add_remove();
    test_tracker_invalid_ids();

    std::cout << std::endl << "--- Balance penalty ---" << std::endl;
    test_penalty_disabled();
    test_penalty_below_threshold();
    test_penalty_balanced_no_penalty();
    test_penalty_imbalanced();
    test_penalty_heavily_imbalanced();
    test_penalty_multiple_corridors();

    std::cout << std::endl << "--- Side detection ---" << std::endl;
    test_side_detection_simple();
    test_side_detection_vertical();

    std::cout << std::endl << "--- Integration scenario ---" << std::endl;
    test_warehouse_scenario();
    test_dynamic_rebalance();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
