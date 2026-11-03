// Unit test: custom flow cost formula + map-type gating validation.
// Tests the additive same-direction penalty and map-type gating logic.
//
// Build: g++ -std=c++17 -o custom_flow_cost_test custom_flow_cost_test.cpp
// Run:   ./custom_flow_cost_test

#include <cassert>
#include <iostream>
#include <string>
#include <cmath>

// ============================================================
// Replicate the flow cost logic from custom_search.cpp
// ============================================================

static int original_flow_cost(int S, int O) {
    return (S + 1) * O;
}

static int custom_flow_cost(int S, int O, float ws) {
    int original_cost = (S + 1) * O;
    int same_dir_penalty = static_cast<int>(ws * static_cast<float>(S) + 0.5f);
    return original_cost + same_dir_penalty;
}

// Replicate map-type gating from custom_planner.cpp
static bool is_corridor_map(const std::string& map_name) {
    std::string name = map_name;
    auto slash = name.find_last_of("/\\");
    if (slash != std::string::npos) name = name.substr(slash + 1);
    return (name.find("warehouse") != std::string::npos ||
            name.find("sortation") != std::string::npos);
}

static float effective_ws(const std::string& map_name, float base_ws) {
    return is_corridor_map(map_name) ? base_ws : 0.0f;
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
// Tests: additive flow cost formula
// ============================================================

void test_ws_zero_equals_original() {
    // When ws=0, custom formula must equal original for ALL inputs
    for (int S = 0; S <= 20; S++) {
        for (int O = 0; O <= 20; O++) {
            CHECK(custom_flow_cost(S, O, 0.0f) == original_flow_cost(S, O),
                  "ws=0 must equal original");
        }
    }
    std::cout << "  test_ws_zero_equals_original: PASSED (441 cases)" << std::endl;
}

void test_additive_preserves_original() {
    // Additive penalty: custom >= original for all inputs
    float ws = 0.2f;
    for (int S = 0; S <= 20; S++) {
        for (int O = 0; O <= 20; O++) {
            CHECK(custom_flow_cost(S, O, ws) >= original_flow_cost(S, O),
                  "custom must be >= original (additive)");
        }
    }
    std::cout << "  test_additive_preserves_original: PASSED (441 cases)" << std::endl;
}

void test_same_dir_now_visible() {
    // Root cause fix: S>0, O=0 should have penalty when ws>0
    float ws = 0.2f;

    // S=0, O=0: no penalty
    CHECK(custom_flow_cost(0, 0, ws) == 0, "S=0,O=0 should be 0");

    // S=3, O=0: penalty = round(0.2*3 + 0.5) = round(1.1) = 1
    CHECK(custom_flow_cost(3, 0, ws) == 1, "S=3,O=0 should be 1");

    // S=5, O=0: penalty = round(0.2*5 + 0.5) = round(1.5) = 1
    CHECK(custom_flow_cost(5, 0, ws) == 1, "S=5,O=0 should be 1");

    // S=8, O=0: penalty = round(0.2*8 + 0.5) = round(2.1) = 2
    CHECK(custom_flow_cost(8, 0, ws) == 2, "S=8,O=0 should be 2");

    // S=10, O=0: penalty = round(0.2*10 + 0.5) = round(2.5) = 2
    CHECK(custom_flow_cost(10, 0, ws) == 2, "S=10,O=0 should be 2");

    // All these were 0 in original
    for (int S = 3; S <= 20; S++) {
        CHECK(original_flow_cost(S, 0) == 0, "original is blind to same-dir");
        CHECK(custom_flow_cost(S, 0, ws) > 0, "custom sees same-dir");
    }

    std::cout << "  test_same_dir_now_visible: PASSED" << std::endl;
}

void test_opposite_flow_dominant() {
    // Opposite flow should still dominate the cost
    float ws = 0.2f;

    // S=3, O=5: original = 4*5=20, penalty = 1, custom = 21
    // Penalty is 5% of total — small bias, not dominant
    int orig = original_flow_cost(3, 5);
    int cust = custom_flow_cost(3, 5, ws);
    CHECK(orig == 20, "original S=3,O=5 = 20");
    CHECK(cust == 21, "custom S=3,O=5 = 21");
    CHECK((cust - orig) <= orig / 5, "penalty should be <=20% of original when O>0");

    std::cout << "  test_opposite_flow_dominant: PASSED" << std::endl;
}

void test_penalty_rounding() {
    // Verify integer rounding behavior for various ws values.
    // Formula: int(ws * S + 0.5) — standard rounding to nearest integer.
    // S=1: int(0.2 + 0.5) = int(0.7) = 0
    // S=2: int(0.4 + 0.5) = int(0.9) = 0
    // S=3: int(0.6 + 0.5) = int(1.1) = 1
    // S=5: int(1.0 + 0.5) = int(1.5) = 1
    // S=8: int(1.6 + 0.5) = int(2.1) = 2
    float ws = 0.2f;

    CHECK(custom_flow_cost(0, 0, ws) == 0, "S=0,ws=0.2: penalty=0");
    CHECK(custom_flow_cost(1, 0, ws) == 0, "S=1,ws=0.2: int(0.7)=0");
    CHECK(custom_flow_cost(2, 0, ws) == 0, "S=2,ws=0.2: int(0.9)=0");
    CHECK(custom_flow_cost(3, 0, ws) == 1, "S=3,ws=0.2: int(1.1)=1");
    CHECK(custom_flow_cost(4, 0, ws) == 1, "S=4,ws=0.2: int(1.3)=1");
    CHECK(custom_flow_cost(5, 0, ws) == 1, "S=5,ws=0.2: int(1.5)=1");
    CHECK(custom_flow_cost(8, 0, ws) == 2, "S=8,ws=0.2: int(2.1)=2");
    CHECK(custom_flow_cost(13, 0, ws) == 3, "S=13,ws=0.2: int(3.1)=3");

    std::cout << "  test_penalty_rounding: PASSED" << std::endl;
}

void test_cumulative_path_cost() {
    // Simulate path through 10 edges with same-direction flow
    float ws = 0.2f;
    int same_flows[] = {0, 1, 3, 5, 3, 2, 0, 4, 6, 1};

    int cumul_orig = 0;
    int cumul_custom = 0;
    for (int i = 0; i < 10; i++) {
        cumul_orig += original_flow_cost(same_flows[i], 0);
        cumul_custom += custom_flow_cost(same_flows[i], 0, ws);
    }
    CHECK(cumul_orig == 0, "original: all same-dir O=0 paths = 0");
    CHECK(cumul_custom > 0, "custom: same-dir paths get some penalty");
    // Expected: S=3→1, S=5→1, S=3→1, S=4→1, S=6→1 = 5 total
    CHECK(cumul_custom == 5, "cumulative custom penalty over 10 edges");

    std::cout << "  test_cumulative_path_cost: PASSED" << std::endl;
}

// ============================================================
// Tests: map-type gating
// ============================================================

void test_map_gating_warehouse() {
    CHECK(is_corridor_map("warehouse_small") == true, "warehouse_small is corridor");
    CHECK(is_corridor_map("warehouse_large") == true, "warehouse_large is corridor");
    CHECK(is_corridor_map("/path/to/warehouse_small.map") == true, "full path warehouse");
    CHECK(is_corridor_map("maps/warehouse_33x36.map") == true, "warehouse variant");

    std::cout << "  test_map_gating_warehouse: PASSED" << std::endl;
}

void test_map_gating_sortation() {
    CHECK(is_corridor_map("sortation_large") == true, "sortation_large is corridor");
    CHECK(is_corridor_map("/maps/sortation_500x140.map") == true, "full path sortation");

    std::cout << "  test_map_gating_sortation: PASSED" << std::endl;
}

void test_map_gating_other() {
    CHECK(is_corridor_map("random-32-32-20") == false, "random is NOT corridor");
    CHECK(is_corridor_map("paris_1_256") == false, "paris is NOT corridor");
    CHECK(is_corridor_map("brc202d") == false, "brc202d is NOT corridor");
    CHECK(is_corridor_map("/path/to/random.map") == false, "random full path");

    std::cout << "  test_map_gating_other: PASSED" << std::endl;
}

void test_effective_ws() {
    float base_ws = 0.2f;

    // Warehouse: ws preserved
    CHECK(effective_ws("warehouse_small", base_ws) == 0.2f, "warehouse gets ws=0.2");
    CHECK(effective_ws("sortation_large", base_ws) == 0.2f, "sortation gets ws=0.2");

    // Other maps: ws=0 (original behavior)
    CHECK(effective_ws("random-32-32-20", base_ws) == 0.0f, "random gets ws=0");
    CHECK(effective_ws("paris_1_256", base_ws) == 0.0f, "paris gets ws=0");
    CHECK(effective_ws("brc202d", base_ws) == 0.0f, "brc202d gets ws=0");

    // Verify ws=0 means no regression on non-warehouse maps
    for (int S = 0; S <= 10; S++) {
        for (int O = 0; O <= 10; O++) {
            float ws_eff = effective_ws("random-32-32-20", base_ws);
            CHECK(custom_flow_cost(S, O, ws_eff) == original_flow_cost(S, O),
                  "non-warehouse must equal original");
        }
    }

    std::cout << "  test_effective_ws: PASSED (incl 121 regression checks)" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Custom Flow Cost + Map Gating Tests ===" << std::endl;
    std::cout << std::endl << "--- Flow cost formula ---" << std::endl;
    test_ws_zero_equals_original();
    test_additive_preserves_original();
    test_same_dir_now_visible();
    test_opposite_flow_dominant();
    test_penalty_rounding();
    test_cumulative_path_cost();

    std::cout << std::endl << "--- Map-type gating ---" << std::endl;
    test_map_gating_warehouse();
    test_map_gating_sortation();
    test_map_gating_other();
    test_effective_ws();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
