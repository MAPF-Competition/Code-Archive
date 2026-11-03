// Unit test: per-corridor saturating penalty logic.
// Verifies that same-direction penalty is applied ONCE per corridor,
// not accumulated per-edge.
//
// Build: g++ -std=c++17 -o per_corridor_penalty_test per_corridor_penalty_test.cpp
// Run:   ./per_corridor_penalty_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_set>

// ============================================================
// Simulate the per-corridor saturating penalty logic
// ============================================================

// cell_to_corridor: maps each cell to a corridor ID (-1 = not in corridor)
// This mimics CorridorRegistry::cell_to_corridor

struct CorridorPenaltyTracker {
    // Corridors already penalized on the current path (tracked during A*)
    // In the real implementation, this is stored in the search node
    // and inherited from parent.
    std::unordered_set<int> penalized_corridors;

    // Returns the penalty for entering this cell.
    // If the cell is in a corridor we haven't penalized yet, return penalty.
    // If already penalized (same corridor), return 0.
    // If not in a corridor, return 0.
    int compute_penalty(int cell, int same_dir_flow,
                        const std::vector<int>& cell_to_corridor,
                        float ws) {
        int cor = cell_to_corridor[cell];
        if (cor < 0) return 0;  // not in a corridor

        // Already penalized this corridor on this path
        if (penalized_corridors.count(cor)) return 0;

        // First time entering this corridor: apply penalty
        // Use max same-dir flow in corridor as representative
        int penalty = static_cast<int>(ws * static_cast<float>(same_dir_flow) + 0.5f);
        if (penalty > 0) {
            penalized_corridors.insert(cor);
        }
        return penalty;
    }
};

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
// Tests
// ============================================================

void test_single_corridor_once() {
    // Path through a 5-cell corridor: penalty applied ONCE at entry
    // Cells: [0, 1, 2, 3, 4], all in corridor 0
    std::vector<int> cell_to_corridor = {0, 0, 0, 0, 0};
    float ws = 0.5f;
    int same_dir_flow = 3;

    CorridorPenaltyTracker tracker;

    int p0 = tracker.compute_penalty(0, same_dir_flow, cell_to_corridor, ws);
    int p1 = tracker.compute_penalty(1, same_dir_flow, cell_to_corridor, ws);
    int p2 = tracker.compute_penalty(2, same_dir_flow, cell_to_corridor, ws);
    int p3 = tracker.compute_penalty(3, same_dir_flow, cell_to_corridor, ws);
    int p4 = tracker.compute_penalty(4, same_dir_flow, cell_to_corridor, ws);

    CHECK(p0 == 2, "first cell: penalty = round(0.5*3 + 0.5) = 2");
    CHECK(p1 == 0, "second cell: same corridor, penalty = 0");
    CHECK(p2 == 0, "third cell: same corridor, penalty = 0");
    CHECK(p3 == 0, "fourth cell: same corridor, penalty = 0");
    CHECK(p4 == 0, "fifth cell: same corridor, penalty = 0");

    int total = p0 + p1 + p2 + p3 + p4;
    CHECK(total == 2, "total penalty for 5-cell corridor = 2 (not 10)");

    std::cout << "  test_single_corridor_once: PASSED" << std::endl;
}

void test_per_edge_vs_per_corridor() {
    // Compare: per-edge gives 5*penalty, per-corridor gives 1*penalty
    std::vector<int> cell_to_corridor = {0, 0, 0, 0, 0};
    float ws = 0.5f;
    int S = 4;  // penalty per edge = round(0.5*4 + 0.5) = 2

    // Per-edge (old behavior): 5 edges * 2 = 10
    int per_edge_total = 0;
    for (int i = 0; i < 5; i++) {
        per_edge_total += static_cast<int>(ws * S + 0.5f);
    }
    CHECK(per_edge_total == 10, "per-edge: 5 * 2 = 10");

    // Per-corridor (new behavior): 1 * 2 = 2
    CorridorPenaltyTracker tracker;
    int per_corridor_total = 0;
    for (int i = 0; i < 5; i++) {
        per_corridor_total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(per_corridor_total == 2, "per-corridor: 1 * 2 = 2");

    CHECK(per_corridor_total < per_edge_total,
          "per-corridor must be less than per-edge");

    std::cout << "  test_per_edge_vs_per_corridor: PASSED" << std::endl;
}

void test_two_corridors() {
    // Path crosses two corridors: penalty applied once per corridor
    // Cells: [0,1,2] in corridor 0, [3] not in corridor, [4,5] in corridor 1
    std::vector<int> cell_to_corridor = {0, 0, 0, -1, 1, 1};
    float ws = 0.5f;
    int S = 4;

    CorridorPenaltyTracker tracker;
    int total = 0;
    for (int i = 0; i < 6; i++) {
        total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }

    CHECK(total == 4, "two corridors: 2 + 0 + 0 + 0(hub) + 2 + 0 = 4");
    CHECK(tracker.penalized_corridors.size() == 2, "2 corridors penalized");

    std::cout << "  test_two_corridors: PASSED" << std::endl;
}

void test_non_corridor_cells() {
    // Path through non-corridor cells: no penalty
    std::vector<int> cell_to_corridor = {-1, -1, -1, -1, -1};
    float ws = 0.5f;
    int S = 10;

    CorridorPenaltyTracker tracker;
    int total = 0;
    for (int i = 0; i < 5; i++) {
        total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(total == 0, "no corridor cells: no penalty");

    std::cout << "  test_non_corridor_cells: PASSED" << std::endl;
}

void test_low_flow_no_penalty() {
    // Low same-dir flow rounds to 0: no penalty even in corridor
    std::vector<int> cell_to_corridor = {0, 0, 0};
    float ws = 0.2f;
    int S = 2;  // round(0.2*2 + 0.5) = round(0.9) = 0

    CorridorPenaltyTracker tracker;
    int total = 0;
    for (int i = 0; i < 3; i++) {
        total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(total == 0, "low flow: penalty rounds to 0, no corridor marked");
    CHECK(tracker.penalized_corridors.empty(), "no corridors marked when penalty=0");

    std::cout << "  test_low_flow_no_penalty: PASSED" << std::endl;
}

void test_re_enter_same_corridor() {
    // Path leaves corridor 0, goes through hub, re-enters corridor 0
    // Should NOT double-penalize
    std::vector<int> cell_to_corridor = {0, 0, -1, 0, 0};
    float ws = 0.5f;
    int S = 4;

    CorridorPenaltyTracker tracker;
    int total = 0;
    for (int i = 0; i < 5; i++) {
        total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(total == 2, "re-entry to same corridor: penalized only once");

    std::cout << "  test_re_enter_same_corridor: PASSED" << std::endl;
}

void test_ws_zero_no_penalty() {
    // ws=0: per-corridor penalty is always 0 (original behavior)
    std::vector<int> cell_to_corridor = {0, 0, 0, 1, 1};
    float ws = 0.0f;
    int S = 10;

    CorridorPenaltyTracker tracker;
    int total = 0;
    for (int i = 0; i < 5; i++) {
        total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(total == 0, "ws=0: no penalty regardless of flow");
    CHECK(tracker.penalized_corridors.empty(), "ws=0: no corridors marked");

    std::cout << "  test_ws_zero_no_penalty: PASSED" << std::endl;
}

void test_cumulative_comparison() {
    // Realistic scenario: 15-edge path, 3 corridors of length 3, rest hub cells
    // Per-edge (old): 9 corridor edges * penalty + 6 hub edges * 0 = 9 * penalty
    // Per-corridor (new): 3 corridors * 1 penalty = 3 * penalty
    // Reduction factor: 3x less penalty
    std::vector<int> cell_to_corridor = {
        -1, 0, 0, 0, -1, 1, 1, 1, -1, -1, 2, 2, 2, -1, -1
    };
    float ws = 0.3f;
    int S = 5;
    int per_edge_penalty = static_cast<int>(ws * S + 0.5f);  // round(1.5+0.5) = 2

    // Per-edge: 9 corridor cells * 2 = 18
    int per_edge_total = 0;
    for (int i = 0; i < 15; i++) {
        if (cell_to_corridor[i] >= 0)
            per_edge_total += per_edge_penalty;
    }
    CHECK(per_edge_total == 18, "per-edge: 9 corridor cells * 2 = 18");

    // Per-corridor: 3 corridors * 2 = 6
    CorridorPenaltyTracker tracker;
    int per_corridor_total = 0;
    for (int i = 0; i < 15; i++) {
        per_corridor_total += tracker.compute_penalty(i, S, cell_to_corridor, ws);
    }
    CHECK(per_corridor_total == 6, "per-corridor: 3 corridors * 2 = 6");
    CHECK(per_corridor_total * 3 == per_edge_total, "3x reduction");

    // Distance (f) for 15-edge path: ~15
    // Per-edge penalty 18 > distance 15 → dominates (bad)
    // Per-corridor penalty 6 < distance 15 → subordinate (good)
    CHECK(per_corridor_total < 15, "per-corridor penalty < path distance");

    std::cout << "  test_cumulative_comparison: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Per-Corridor Saturating Penalty Tests ===" << std::endl;

    test_single_corridor_once();
    test_per_edge_vs_per_corridor();
    test_two_corridors();
    test_non_corridor_cells();
    test_low_flow_no_penalty();
    test_re_enter_same_corridor();
    test_ws_zero_no_penalty();
    test_cumulative_comparison();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
