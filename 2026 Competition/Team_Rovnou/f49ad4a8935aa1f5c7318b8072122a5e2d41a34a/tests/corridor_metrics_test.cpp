// Phase 0: Corridor Metrics Tracker Tests (CM1-CM10)
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/corridor_metrics_test.cpp \
//        -o /tmp/corridor_metrics_test
// Run:   /tmp/corridor_metrics_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>

#include "corridor_metrics.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Test grid: 5x3 (15 cells)
// Corridor 0: body={2,3}, hub_a=1, hub_b=4, zone_a=0, zone_b=1
// Corridor 1: body={12}, hub_a=11, hub_b=13, zone_a=2, zone_b=3
static const int MAP_SIZE = 15;
static const int COLS = 5;

CorridorMetricsTracker build_tracker() {
    CorridorMetricsTracker t;
    std::vector<MetricCorridorInfo> corridors = {
        {0, 1, 4, {2, 3}, 0, 1},
        {1, 11, 13, {12}, 2, 3},
    };
    t.init(corridors, MAP_SIZE);
    // Entry edges: hub → body
    t.add_entry_edge(1, 2, 0, 0);   // hub_a=1 → body=2, dir 0
    t.add_entry_edge(4, 3, 0, 1);   // hub_b=4 → body=3, dir 1
    t.add_entry_edge(11, 12, 1, 0); // hub_a=11 → body=12, dir 0
    t.add_entry_edge(13, 12, 1, 1); // hub_b=13 → body=12, dir 1
    return t;
}

// CM1: No agents → all zero
void test_cm1() {
    TEST("CM1: no agents all zero");
    auto t = build_tracker();
    t.init_agents(0);
    t.update({}, {}, {}, 10);
    for (int c = 0; c < 2; c++) {
        assert(t.snapshot[c].in_body == 0);
        assert(t.snapshot[c].entry_intent[0] == 0);
        assert(t.snapshot[c].entry_intent[1] == 0);
        assert(t.accum[c].stall_ticks == 0);
        assert(t.accum[c].queue_ticks[0] == 0);
    }
    PASS();
}

// CM2: Stalled body agent → stall_ticks += elapsed
void test_cm2() {
    TEST("CM2: stalled body agent");
    auto t = build_tracker();
    t.init_agents(1);
    // Agent 0 on body cell 2, not moving (prev=2, curr=2)
    t.update({2}, {2}, {-1}, 10);
    assert(t.accum[0].stall_ticks == 10);
    t.update({2}, {2}, {-1}, 10);
    assert(t.accum[0].stall_ticks == 20);
    PASS();
}

// CM3: Moving body agent → stall_ticks unchanged
void test_cm3() {
    TEST("CM3: moving body agent");
    auto t = build_tracker();
    t.init_agents(1);
    // Agent 0 on body cell 3, moved from cell 2
    t.update({3}, {2}, {-1}, 10);
    assert(t.accum[0].stall_ticks == 0);
    PASS();
}

// CM4: Agent exits body → crossings increments
void test_cm4() {
    TEST("CM4: crossing detection");
    auto t = build_tracker();
    t.init_agents(1);
    // Cycle 1: agent on body cell 2 of corridor 0
    t.update({2}, {1}, {-1}, 10);
    assert(t.prev_body_corridor[0] == 0);
    // Cycle 2: agent moved to hub cell 1 (off body, exited via hub_a)
    // check_entering(1, 2) = {cor 0, dir 0} → exit_dir = 1 - 0 = 1 (traveled b→a)
    t.update({1}, {2}, {-1}, 10);
    assert(t.accum[0].crossings[1] == 1);  // dir 1 (b→a)
    PASS();
}

// CM5: Agent at hub with entry intent
void test_cm5() {
    TEST("CM5: entry intent");
    auto t = build_tracker();
    t.init_agents(1);
    // Agent at hub 1, goal neighbor = body cell 2 → entry intent dir 0
    t.update({1}, {0}, {2}, 10);
    assert(t.snapshot[0].entry_intent[0] == 1);
    assert(t.snapshot[0].entry_intent[1] == 0);
    PASS();
}

// CM6: Hotspot formula correctness
void test_cm6() {
    TEST("CM6: hotspot score formula");
    auto t = build_tracker();
    t.init_agents(3);
    // 2 agents with entry intent at corridor 0, 1 stalled on body
    t.update({1, 4, 2}, {0, 9, 2}, {2, 3, -1}, 10);
    // queue_ticks[0][0] = 1*10 = 10 (agent at hub 1 → body 2)
    // queue_ticks[0][1] = 1*10 = 10 (agent at hub 4 → body 3)
    // entry_intent = {1, 1}, total_intent = 1+1+1 = 3
    // stall = 10. stall_factor = 1 + 10/100 = 1.1
    // corridor 0 body = {2,3}, length_factor = 2
    // parallel_count[0] = 0 → par = 1
    t.compute_hotspot_scores();
    float expected = (10.0f + 10.0f) * 3.0f * 1.1f * 2.0f * (1.0f / 1.0f); // 132
    assert(std::fabs(t.accum[0].hotspot_score - expected) < 1.0f);
    PASS();
}

// CM7: parallel_count for same-zone corridors
void test_cm7() {
    TEST("CM7: parallel count");
    CorridorMetricsTracker t;
    // 3 corridors: 2 connecting zone 0↔1, 1 connecting zone 2↔3
    std::vector<MetricCorridorInfo> corridors = {
        {0, 1, 4, {2, 3}, 0, 1},
        {1, 5, 8, {6, 7}, 0, 1},  // same zone pair as corridor 0
        {2, 11, 13, {12}, 2, 3},
    };
    t.init(corridors, 15);
    assert(t.parallel_count[0] == 1); // 1 parallel (corridor 1)
    assert(t.parallel_count[1] == 1); // 1 parallel (corridor 0)
    assert(t.parallel_count[2] == 0); // no parallel
    PASS();
}

// CM8: log_and_reset clears accum, keeps snapshot
void test_cm8() {
    TEST("CM8: log_and_reset");
    auto t = build_tracker();
    t.init_agents(1);
    t.update({2}, {2}, {-1}, 10);
    assert(t.accum[0].stall_ticks == 10);
    assert(t.snapshot[0].in_body == 1);
    t.compute_hotspot_scores();
    t.log_and_reset(100);
    assert(t.accum[0].stall_ticks == 0);     // reset
    assert(t.accum[0].hotspot_score == 0.0f); // reset
    // snapshot is rebuilt each update, so it's whatever was last set
    PASS();
}

// CM9: Multi-cycle accumulation
void test_cm9() {
    TEST("CM9: multi-cycle accumulation");
    auto t = build_tracker();
    t.init_agents(1);
    // 3 cycles of stalled agent
    t.update({2}, {2}, {-1}, 10);
    t.update({2}, {2}, {-1}, 10);
    t.update({2}, {2}, {-1}, 10);
    assert(t.accum[0].stall_ticks == 30);
    PASS();
}

// CM10: Queue ticks = intent × elapsed (not total intent)
void test_cm10() {
    TEST("CM10: queue ticks = intent * elapsed");
    auto t = build_tracker();
    t.init_agents(2);
    // 2 agents at hub 1 with intent toward body 2
    t.update({1, 1}, {0, 0}, {2, 2}, 10);
    // entry_intent[0][0] = 2, queue_ticks[0][0] = 2 * 10 = 20
    assert(t.accum[0].queue_ticks[0] == 20);
    // Another cycle: same agents
    t.update({1, 1}, {1, 1}, {2, 2}, 10);
    assert(t.accum[0].queue_ticks[0] == 40); // cumulative
    PASS();
}

int main() {
    std::cout << "=== Corridor Metrics Tests ===" << std::endl;
    test_cm1();
    test_cm2();
    test_cm3();
    test_cm4();
    test_cm5();
    test_cm6();
    test_cm7();
    test_cm8();
    test_cm9();
    test_cm10();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
