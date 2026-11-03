// Phase 0: Capacity Estimator Tests (CE1-CE6)
//
// Verifies bottleneck ranking estimator on synthetic corridor networks.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/capacity_estimator_test.cpp \
//        -o /tmp/capacity_estimator_test
// Run:   /tmp/capacity_estimator_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <queue>
#include <unordered_map>

#include "capacity_estimator.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// CE1: Single corridor, 1 direction → raw_throughput = 1000/traverse_time
// With no direction switching (factor=1.0), check raw throughput.
void test_ce1_single_corridor_raw() {
    TEST("CE1: single corridor raw throughput");

    CorridorNetwork net;
    // Corridor: capacity=2 (body=2 cells), traverse_time=20 ticks
    net.add_corridor(0, 2, 100, 200);

    // Single demand path through this corridor, demand = 100
    std::vector<ZonePairDemand> demands = {
        {0, 1, 100, {0}}
    };

    // No direction switching loss (factor=1.0)
    auto result = estimate_capacity(net, demands, 1000, 1.0f);

    // raw_throughput = floor(1000 / 20) = 50
    // effective = 50 * 1.0 = 50
    // demand=100 > capacity=50 → assigned=50, utilization=1.0
    assert(result.heuristic_flow == 50);
    assert(std::fabs(result.corridor_utilization[0] - 1.0f) < 0.01f);
    assert(result.bottleneck_corridors.size() == 1);
    PASS();
}

// CE2: Parallel corridors → additive capacity
// Two parallel corridors serving the same zone pair.
void test_ce2_parallel_corridors() {
    TEST("CE2: parallel corridors additive capacity");

    CorridorNetwork net;
    net.add_corridor(0, 2, 100, 200);  // traverse=20, raw=50
    net.add_corridor(1, 3, 100, 200);  // traverse=30, raw=33

    // Two demand paths (same zone pair), each through one corridor
    std::vector<ZonePairDemand> demands = {
        {0, 1, 50, {0}},  // through corridor 0
        {0, 1, 50, {1}},  // through corridor 1
    };

    auto result = estimate_capacity(net, demands, 1000, 1.0f);

    // Corridor 0: cap=50, demand=50 → assigned=50, util=1.0
    // Corridor 1: cap=33, demand=50 → assigned=33, util=1.0
    // total flow = 50 + 33 = 83
    assert(result.heuristic_flow == 83);
    assert(result.bottleneck_corridors.size() == 2);
    PASS();
}

// CE3: Serial corridors → min of individual capacities
// One demand path through two corridors in series.
void test_ce3_serial_corridors() {
    TEST("CE3: serial corridors min capacity");

    CorridorNetwork net;
    net.add_corridor(0, 2, 100, 200);  // traverse=20, raw=50
    net.add_corridor(1, 5, 200, 300);  // traverse=50, raw=20

    // Demand through both corridors in series
    std::vector<ZonePairDemand> demands = {
        {0, 2, 100, {0, 1}}
    };

    auto result = estimate_capacity(net, demands, 1000, 1.0f);

    // min(50, 20) = 20 → assigned=20
    assert(result.heuristic_flow == 20);
    // Corridor 0: 20/50 = 0.4
    assert(std::fabs(result.corridor_utilization[0] - 0.4f) < 0.01f);
    // Corridor 1: 20/20 = 1.0
    assert(std::fabs(result.corridor_utilization[1] - 1.0f) < 0.01f);
    // Only corridor 1 is bottleneck (>=0.8)
    assert(result.bottleneck_corridors.size() == 1);
    assert(result.bottleneck_corridors[0] == 1);
    PASS();
}

// CE4: Direction switching → 70% of raw
void test_ce4_direction_switching() {
    TEST("CE4: direction switching 70% factor");

    CorridorNetwork net;
    net.add_corridor(0, 2, 100, 200);  // traverse=20, raw=50

    std::vector<ZonePairDemand> demands = {
        {0, 1, 100, {0}}
    };

    // With default 0.7 direction switching factor
    auto result = estimate_capacity(net, demands, 1000, 0.7f);

    // effective = floor(50 * 0.7) = 35
    assert(result.heuristic_flow == 35);
    assert(std::fabs(result.corridor_utilization[0] - 1.0f) < 0.01f);
    PASS();
}

// CE5: Demand exceeds capacity → capped at capacity
void test_ce5_demand_exceeds_capacity() {
    TEST("CE5: demand capped at capacity");

    CorridorNetwork net;
    net.add_corridor(0, 1, 100, 200);  // traverse=10, raw=100

    std::vector<ZonePairDemand> demands = {
        {0, 1, 500, {0}}  // demand=500, way more than capacity
    };

    auto result = estimate_capacity(net, demands, 1000, 0.7f);

    // effective = floor(100 * 0.7) = 70
    // demand=500 > 70 → assigned=70
    assert(result.heuristic_flow == 70);
    assert(std::fabs(result.corridor_utilization[0] - 1.0f) < 0.01f);
    PASS();
}

// CE6: Warehouse_small-like network → compute and print
// Uses a realistic scenario with multiple corridors and zone pairs.
void test_ce6_warehouse_like() {
    TEST("CE6: warehouse-like network estimation");

    CorridorNetwork net;
    // Simulate ~20 corridors with varying capacities (warehouse_small has ~146)
    // We use a smaller set to keep the test fast and deterministic.
    for (int i = 0; i < 20; i++) {
        int cap = 1 + (i % 4);  // capacity 1-4
        net.add_corridor(i, cap, i * 100, i * 100 + 50);
    }

    // Simulate ~50 zone-pair demands, each routing through 1-3 corridors
    std::vector<ZonePairDemand> demands;
    for (int i = 0; i < 50; i++) {
        ZonePairDemand d;
        d.src_zone = i % 10;
        d.dst_zone = (i + 3) % 10;
        d.demand = 5 + (i % 10);  // 5-14 traversals per pair

        // Route through 1-3 corridors
        d.path_corridor_ids.push_back(i % 20);
        if (i % 3 == 0) d.path_corridor_ids.push_back((i + 5) % 20);
        if (i % 5 == 0) d.path_corridor_ids.push_back((i + 10) % 20);

        demands.push_back(d);
    }

    auto result = estimate_capacity(net, demands, 1000, 0.7f);

    // Print summary
    std::cout << std::endl;
    std::cout << "    heuristic_flow: " << result.heuristic_flow << std::endl;
    std::cout << "    bottleneck_corridors: " << result.bottleneck_corridors.size() << std::endl;

    int saturated = 0;
    float max_util = 0;
    for (int c = 0; c < 20; c++) {
        if (result.corridor_utilization[c] >= 0.8f) saturated++;
        if (result.corridor_utilization[c] > max_util) max_util = result.corridor_utilization[c];
    }
    std::cout << "    saturated (>=0.8): " << saturated << "/20" << std::endl;
    std::cout << "    max utilization: " << max_util << std::endl;

    // Sanity checks
    assert(result.heuristic_flow > 0);
    assert(result.corridor_utilization.size() == 20);
    for (float u : result.corridor_utilization) {
        assert(u >= 0.0f && u <= 1.0f);
    }

    std::cout << "  CE6: warehouse-like network estimation... ";
    PASS();
}

// CE7: Empty network → zero flow
void test_ce7_empty_network() {
    TEST("CE7: empty network");

    CorridorNetwork net;
    std::vector<ZonePairDemand> demands;

    auto result = estimate_capacity(net, demands, 1000);

    assert(result.heuristic_flow == 0);
    assert(result.bottleneck_corridors.empty());
    PASS();
}

// CE8: Demand with no corridors on path → zero assignment for that demand
void test_ce8_demand_no_corridors() {
    TEST("CE8: demand with empty path");

    CorridorNetwork net;
    net.add_corridor(0, 2, 100, 200);

    std::vector<ZonePairDemand> demands = {
        {0, 1, 10, {}},   // empty path → no corridors consumed
        {0, 2, 10, {0}},  // through corridor 0
    };

    auto result = estimate_capacity(net, demands, 1000, 1.0f);

    // Only the second demand is assigned (first has no corridors)
    assert(result.heuristic_flow == 10);
    PASS();
}

int main() {
    std::cout << "=== Capacity Estimator Tests ===" << std::endl;

    test_ce1_single_corridor_raw();
    test_ce2_parallel_corridors();
    test_ce3_serial_corridors();
    test_ce4_direction_switching();
    test_ce5_demand_exceeds_capacity();
    test_ce6_warehouse_like();
    test_ce7_empty_network();
    test_ce8_demand_no_corridors();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
