// Phase 1: Adaptive Guide Cost Tests (AG1-AG8)
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/adaptive_guide_cost_test.cpp \
//        -o /tmp/adaptive_guide_cost_test
// Run:   /tmp/adaptive_guide_cost_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>

#include "adaptive_guide_cost.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Build a tracker with 1 corridor: body={2,3}, hub_a=1, hub_b=4
CorridorMetricsTracker build_test_tracker() {
    CorridorMetricsTracker t;
    std::vector<MetricCorridorInfo> corridors = {
        {0, 1, 4, {2, 3}, 0, 1},
    };
    t.init(corridors, 10);
    t.add_entry_edge(1, 2, 0, 0);  // hub_a → body
    t.add_entry_edge(4, 3, 0, 1);  // hub_b → body
    t.init_agents(0);
    return t;
}

// AG1: No congestion → adaptive_cost = 0
void test_ag1() {
    TEST("AG1: no congestion → cost 0");
    auto tracker = build_test_tracker();
    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);

    // No agents, no metrics accumulated
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    assert(cost == 0);
    PASS();
}

// AG2: High queue_ticks → positive cost
void test_ag2() {
    TEST("AG2: high queue → positive cost");
    auto tracker = build_test_tracker();
    tracker.init_agents(2);

    // Simulate: 2 agents at hub 1 with intent, 5 cycles
    for (int i = 0; i < 5; i++) {
        tracker.update({1, 1}, {0, 0}, {2, 2}, 10);
    }
    // queue_ticks[0][0] = 2*10*5 = 100

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    assert(cost > 0);
    std::cout << "PASS (cost=" << cost << ")" << std::endl;
    pass_count++;
}

// AG3: High stall_ticks → positive cost
void test_ag3() {
    TEST("AG3: high stall → positive cost");
    auto tracker = build_test_tracker();
    tracker.init_agents(1);

    // Agent stalled on body cell 2 for 10 cycles
    for (int i = 0; i < 10; i++) {
        tracker.update({2}, {2}, {-1}, 10);
    }
    // stall_ticks = 100

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    // stall_pressure = sqrt(100/100) = 1.0, cost = 5*1 = 5
    assert(cost >= 5);
    PASS();
}

// AG4: Demand > crossings → demand penalty
void test_ag4() {
    TEST("AG4: demand > crossings → penalty");
    auto tracker = build_test_tracker();
    tracker.init_agents(3);

    // 3 agents with intent, but only 1 crossing
    tracker.update({1, 1, 1}, {0, 0, 0}, {2, 2, 2}, 10);
    // Manually add 1 crossing
    tracker.accum[0].crossings[0] = 1;
    // entry_intent[0] = 3, crossings[0] = 1 → demand_ratio = 3.0

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    // demand component = ws_demand * max(0, 3.0-1.0) = 8 * 2 = 16
    assert(cost >= 16);
    PASS();
}

// AG5: Contraflow entry → contra penalty
void test_ag5() {
    TEST("AG5: contraflow → penalty");
    auto tracker = build_test_tracker();
    tracker.init_agents(2);

    // Agent at hub 4 with intent toward body 3 (dir 1 = opposite of dir 0)
    tracker.update({4, 4}, {9, 9}, {3, 3}, 10);
    // entry_intent[1] = 2 (contra for dir 0 entry)

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    // Cost for entering from dir 0 (hub 1 → body 2)
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    // contra component = ws_contra * sqrt(2) = 2 * 1.41 ≈ 3
    assert(cost >= 2);
    PASS();
}

// AG6: Cost capped at max_penalty
void test_ag6() {
    TEST("AG6: cost capped at max_penalty");
    auto tracker = build_test_tracker();
    tracker.init_agents(1);

    // Extreme: stall + queue + demand + contra all maxed
    for (int i = 0; i < 200; i++) {
        tracker.update({2}, {2}, {-1}, 100);
    }
    // Also add queue and contra
    tracker.accum[0].queue_ticks[0] = 100000;
    tracker.snapshot[0].entry_intent[0] = 50;
    tracker.snapshot[0].entry_intent[1] = 50;  // contra

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    int cost = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    assert(cost <= 80);  // max_penalty
    assert(cost == 80);  // should hit cap with all components maxed
    PASS();
}

// AG7: Non-corridor edge → zero
void test_ag7() {
    TEST("AG7: non-corridor edge → 0");
    auto tracker = build_test_tracker();
    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);

    // Edge 5→6 is not a corridor entry
    int cost = agc.edge_cost(5, 6, &tracker.cell_to_corridor);
    assert(cost == 0);
    PASS();
}

// AG8: Cost decreases when congestion resolves
void test_ag8() {
    TEST("AG8: cost decreases when resolved");
    auto tracker = build_test_tracker();
    tracker.init_agents(1);

    // Phase 1: high stall
    for (int i = 0; i < 10; i++) {
        tracker.update({2}, {2}, {-1}, 10);
    }

    AdaptiveGuideCost agc;
    agc.set_metrics(&tracker);
    int cost_high = agc.edge_cost(1, 2, &tracker.cell_to_corridor);

    // Phase 2: reset and no stall
    tracker.log_and_reset(100);
    tracker.update({5}, {2}, {-1}, 10);  // agent moved away

    int cost_low = agc.edge_cost(1, 2, &tracker.cell_to_corridor);
    assert(cost_low < cost_high);
    PASS();
}

int main() {
    std::cout << "=== Adaptive Guide Cost Tests ===" << std::endl;
    test_ag1();
    test_ag2();
    test_ag3();
    test_ag4();
    test_ag5();
    test_ag6();
    test_ag7();
    test_ag8();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
