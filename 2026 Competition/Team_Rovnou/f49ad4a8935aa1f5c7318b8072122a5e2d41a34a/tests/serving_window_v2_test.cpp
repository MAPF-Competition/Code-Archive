// Serving Window Controller v2 Tests
//
// Tests selective enabling, corridor-specific min_green, and stats tracking.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/serving_window_v2_test.cpp \
//        -o /tmp/serving_window_v2_test
// Run:   /tmp/serving_window_v2_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>

#include "serving_window_controller.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// V2-1: Disabled corridors always admit both directions
void test_v2_disabled_admits_all() {
    TEST("V2-1: disabled corridor admits all");
    ServingWindowController ctrl;
    std::vector<int> lengths = {2, 3, 1};
    std::vector<bool> mask = {true, false, true};  // corridor 1 disabled
    ctrl.init(3, lengths, mask);

    // Corridor 1 (disabled) admits both directions
    assert(ctrl.admits(-1, 1, 0) == true);
    assert(ctrl.admits(-1, 1, 1) == true);

    // Corridor 0 (enabled) admits only current direction
    assert(ctrl.admits(-1, 0, 0) == true);
    assert(ctrl.admits(-1, 0, 1) == false);
    PASS();
}

// V2-2: Corridor-specific min_green = max(10, length * 10)
void test_v2_corridor_specific_min_green() {
    TEST("V2-2: corridor-specific min_green");
    ServingWindowController ctrl;
    std::vector<int> lengths = {1, 2, 5};
    std::vector<bool> mask = {true, true, true};
    ctrl.init(3, lengths, mask);

    // length=1 → min_green=max(10,10)=10
    assert(ctrl.windows[0].min_green == 10);
    assert(ctrl.windows[0].max_hold == 20);

    // length=2 → min_green=max(10,20)=20
    assert(ctrl.windows[1].min_green == 20);
    assert(ctrl.windows[1].max_hold == 40);

    // length=5 → min_green=max(10,50)=50
    assert(ctrl.windows[2].min_green == 50);
    assert(ctrl.windows[2].max_hold == 100);
    PASS();
}

// V2-3: Short corridor (length=1) switches faster than long (length=5)
void test_v2_short_switches_faster() {
    TEST("V2-3: short corridor switches faster");
    ServingWindowController ctrl;
    std::vector<int> lengths = {1, 5};
    std::vector<bool> mask = {true, true};
    ctrl.init(2, lengths, mask);

    std::vector<int> bodies = {0, 0};
    std::vector<std::array<int,2>> queues = {{0, 3}, {0, 3}};

    // After 11 ticks: corridor 0 (min_green=10) can switch, corridor 1 (min_green=50) cannot
    ctrl.update(11, bodies, queues);

    assert(ctrl.windows[0].current_dir == 1);  // switched
    assert(ctrl.windows[1].current_dir == 0);  // not yet

    // After 40 more ticks (total 51): corridor 1 can now switch
    ctrl.update(40, bodies, queues);
    assert(ctrl.windows[1].current_dir == 1);  // now switched
    PASS();
}

// V2-4: Stats: rejected_by_serving increments on direction mismatch
void test_v2_stats_rejected() {
    TEST("V2-4: stats rejected tracking");
    ServingWindowController ctrl;
    std::vector<int> lengths = {2};
    std::vector<bool> mask = {true};
    ctrl.init(1, lengths, mask);

    assert(ctrl.stats[0].rejected_by_serving == 0);

    // Direction 0 is current → direction 1 is rejected
    ctrl.admits(0, 0, 1);  // rejected
    ctrl.admits(1, 0, 1);  // rejected
    ctrl.admits(2, 0, 0);  // admitted

    assert(ctrl.stats[0].rejected_by_serving == 2);
    PASS();
}

// V2-5: Stats: idle_at_mouth accumulates blocked queue * elapsed
void test_v2_stats_idle() {
    TEST("V2-5: stats idle_at_mouth tracking");
    ServingWindowController ctrl;
    std::vector<int> lengths = {2};
    std::vector<bool> mask = {true};
    ctrl.init(1, lengths, mask);

    // Current dir=0 → queued_b is blocked
    std::vector<int> bodies = {1};  // body occupied, no switch
    std::vector<std::array<int,2>> queues = {{2, 5}};  // 5 agents blocked at b

    ctrl.update(10, bodies, queues);
    // idle = 5 agents * 10 ticks = 50
    assert(ctrl.stats[0].idle_at_mouth == 50);

    ctrl.update(10, bodies, queues);
    // cumulative: 50 + 50 = 100
    assert(ctrl.stats[0].idle_at_mouth == 100);
    PASS();
}

// V2-6: Stats: drain_ticks accumulates during drain mode
void test_v2_stats_drain() {
    TEST("V2-6: stats drain_ticks tracking");
    ServingWindowController ctrl;
    std::vector<int> lengths = {1};
    std::vector<bool> mask = {true};
    ctrl.init(1, lengths, mask);
    // min_green=10, max_hold=20

    // Enter drain mode: hold > max_hold with body > 0
    std::vector<int> bodies = {2};
    std::vector<std::array<int,2>> queues = {{0, 3}};
    ctrl.update(21, bodies, queues);
    assert(ctrl.windows[0].drain_mode == true);

    // Drain mode accumulates ticks
    ctrl.update(5, bodies, queues);
    assert(ctrl.stats[0].drain_ticks == 5);

    ctrl.update(5, bodies, queues);
    assert(ctrl.stats[0].drain_ticks == 10);
    PASS();
}

// V2-7: Stats: switches count
void test_v2_stats_switches() {
    TEST("V2-7: stats switches tracking");
    ServingWindowController ctrl;
    std::vector<int> lengths = {1};
    std::vector<bool> mask = {true};
    ctrl.init(1, lengths, mask);

    std::vector<int> bodies = {0};
    std::vector<std::array<int,2>> queues = {{0, 3}};

    ctrl.update(11, bodies, queues);  // switch 1
    assert(ctrl.stats[0].switches == 1);

    queues = {{3, 0}};
    ctrl.update(11, bodies, queues);  // switch 2
    assert(ctrl.stats[0].switches == 2);
    PASS();
}

// V2-8: Disabled corridor is skipped in update (no stats, no state change)
void test_v2_disabled_no_update() {
    TEST("V2-8: disabled corridor skipped in update");
    ServingWindowController ctrl;
    std::vector<int> lengths = {2, 2};
    std::vector<bool> mask = {true, false};
    ctrl.init(2, lengths, mask);

    std::vector<int> bodies = {0, 0};
    std::vector<std::array<int,2>> queues = {{0, 5}, {0, 5}};

    ctrl.update(21, bodies, queues);

    // Corridor 0 (enabled): switched
    assert(ctrl.windows[0].current_dir == 1);
    assert(ctrl.stats[0].switches == 1);

    // Corridor 1 (disabled): unchanged, no stats
    assert(ctrl.windows[1].current_dir == 0);
    assert(ctrl.stats[1].switches == 0);
    assert(ctrl.stats[1].idle_at_mouth == 0);
    PASS();
}

// V2-9: reset_stats clears all counters
void test_v2_reset_stats() {
    TEST("V2-9: reset_stats");
    ServingWindowController ctrl;
    std::vector<int> lengths = {2};
    std::vector<bool> mask = {true};
    ctrl.init(1, lengths, mask);

    ctrl.admits(0, 0, 1);  // rejected
    assert(ctrl.stats[0].rejected_by_serving == 1);

    ctrl.reset_stats();
    assert(ctrl.stats[0].rejected_by_serving == 0);
    assert(ctrl.stats[0].idle_at_mouth == 0);
    PASS();
}

int main() {
    std::cout << "=== Serving Window Controller v2 Tests ===" << std::endl;

    test_v2_disabled_admits_all();
    test_v2_corridor_specific_min_green();
    test_v2_short_switches_faster();
    test_v2_stats_rejected();
    test_v2_stats_idle();
    test_v2_stats_drain();
    test_v2_stats_switches();
    test_v2_disabled_no_update();
    test_v2_reset_stats();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
