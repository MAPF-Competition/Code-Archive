// Phase 1: Serving Window Controller Tests (SW1-SW11)
//
// Verifies direction scheduling, body-empty switching invariant,
// drain mode, and edge cases.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/serving_window_test.cpp \
//        -o /tmp/serving_window_test
// Run:   /tmp/serving_window_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <random>

#include "serving_window_controller.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Helper: create body/queue vectors for a single corridor
std::vector<int> body_vec(int val) { return {val}; }
std::vector<std::array<int,2>> queue_vec(int qa, int qb) { return {{qa, qb}}; }

// SW1: Initial state — all corridors open in default direction (0 = a→b)
void test_sw1_initial_state() {
    TEST("SW1: initial state");
    ServingWindowController ctrl;
    ctrl.init(3, 30, 100);

    for (int c = 0; c < 3; c++) {
        assert(ctrl.windows[c].current_dir == 0);
        assert(ctrl.windows[c].remaining_green == 30);
        assert(ctrl.windows[c].drain_mode == false);
        assert(ctrl.admits(-1, c, 0) == true);   // direction 0 open
        assert(ctrl.admits(-1, c, 1) == false);   // direction 1 closed
    }
    PASS();
}

// SW2: After min_green, body empty, opposite queue > 0 → switch
void test_sw2_switch_on_opposite_demand() {
    TEST("SW2: switch when opposite has demand");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Advance past min_green with no body, opposite queue has demand
    ctrl.update(31, body_vec(0), queue_vec(0, 5));

    // Should have switched to direction 1
    assert(ctrl.windows[0].current_dir == 1);
    assert(ctrl.windows[0].remaining_green == 30);
    assert(ctrl.windows[0].total_hold == 0);
    PASS();
}

// SW3: After min_green, body NOT empty → hold (no switch)
void test_sw3_hold_when_body_occupied() {
    TEST("SW3: hold when body not empty");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Advance past min_green BUT body has agents
    ctrl.update(31, body_vec(2), queue_vec(0, 5));

    // Should NOT have switched (body > 0)
    assert(ctrl.windows[0].current_dir == 0);
    PASS();
}

// SW4: After max_hold, body NOT empty → drain_mode ON, no new admissions
void test_sw4_drain_mode_on() {
    TEST("SW4: drain mode activated");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // First: advance past min_green but body occupied → hold
    ctrl.update(101, body_vec(2), queue_vec(0, 3));

    // total_hold=101 > max_hold=100, body=2 → drain_mode
    assert(ctrl.windows[0].drain_mode == true);
    assert(ctrl.windows[0].admits_new_entry() == false);
    assert(ctrl.windows[0].current_dir == 0);  // NOT switched
    PASS();
}

// SW5: drain_mode + body drains to 0 → switch to opposite
void test_sw5_drain_then_switch() {
    TEST("SW5: drain complete → switch");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Enter drain mode
    ctrl.update(101, body_vec(2), queue_vec(0, 3));
    assert(ctrl.windows[0].drain_mode == true);

    // Body drains to 0, opposite has demand
    ctrl.update(1, body_vec(0), queue_vec(0, 3));

    assert(ctrl.windows[0].current_dir == 1);  // switched
    assert(ctrl.windows[0].drain_mode == false);
    assert(ctrl.windows[0].remaining_green == 30);
    PASS();
}

// SW6: Both queues empty → no switch, total_hold resets
void test_sw6_both_queues_empty() {
    TEST("SW6: both queues empty → reset");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Advance past min_green, body empty, no demand on either side
    ctrl.update(31, body_vec(0), queue_vec(0, 0));

    assert(ctrl.windows[0].current_dir == 0);  // no switch
    assert(ctrl.windows[0].total_hold == 0);    // reset
    PASS();
}

// SW7: Agent rejected at mouth against serving direction
void test_sw7_reject_against_direction() {
    TEST("SW7: reject against serving direction");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Default direction is 0 (a→b)
    assert(ctrl.admits(10, 0, 0) == true);   // with direction
    assert(ctrl.admits(10, 0, 1) == false);  // against direction
    PASS();
}

// SW8: Agent admitted at mouth with serving direction
void test_sw8_admit_with_direction() {
    TEST("SW8: admit with serving direction");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    assert(ctrl.admits(10, 0, 0) == true);

    // Switch direction
    ctrl.update(31, body_vec(0), queue_vec(0, 5));
    assert(ctrl.windows[0].current_dir == 1);

    assert(ctrl.admits(10, 0, 0) == false);  // old direction blocked
    assert(ctrl.admits(10, 0, 1) == true);   // new direction open
    PASS();
}

// SW9: drain_mode blocks same-direction entry too
void test_sw9_drain_blocks_all() {
    TEST("SW9: drain mode blocks all entries");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Enter drain mode
    ctrl.update(101, body_vec(2), queue_vec(5, 3));
    assert(ctrl.windows[0].drain_mode == true);

    // Both directions blocked
    assert(ctrl.admits(10, 0, 0) == false);
    assert(ctrl.admits(10, 0, 1) == false);
    PASS();
}

// SW10: in_body tracks correctly as agents enter/exit
void test_sw10_in_body_tracking() {
    TEST("SW10: in_body tracking");
    ServingWindowController ctrl;
    ctrl.init(1, 30, 100);

    // Cycle 1: 3 agents in body
    ctrl.update(10, body_vec(3), queue_vec(2, 1));
    assert(ctrl.windows[0].in_body == 3);

    // Cycle 2: 1 agent left
    ctrl.update(10, body_vec(1), queue_vec(0, 0));
    assert(ctrl.windows[0].in_body == 1);

    // Cycle 3: body empty
    ctrl.update(10, body_vec(0), queue_vec(0, 0));
    assert(ctrl.windows[0].in_body == 0);
    PASS();
}

// SW11: NEVER switch while in_body > 0 (fuzz 1000 random sequences)
void test_sw11_invariant_fuzz() {
    TEST("SW11: body-empty invariant (1000 random sequences)");
    std::mt19937 rng(42);

    for (int trial = 0; trial < 1000; trial++) {
        ServingWindowController ctrl;
        int min_g = 10 + rng() % 50;
        int max_h = 50 + rng() % 200;
        ctrl.init(1, min_g, max_h);

        int prev_dir = ctrl.windows[0].current_dir;

        for (int step = 0; step < 100; step++) {
            int body = rng() % 5;         // 0-4 agents in body
            int qa = rng() % 10;
            int qb = rng() % 10;
            int elapsed = 1 + rng() % 20;

            // Record pre-state
            int pre_body = body;

            ctrl.update(elapsed, body_vec(body), queue_vec(qa, qb));

            int new_dir = ctrl.windows[0].current_dir;

            // INVARIANT: if direction changed, body must have been 0
            if (new_dir != prev_dir) {
                assert(pre_body == 0);  // switch only when body empty
            }

            prev_dir = new_dir;
        }
    }
    PASS();
}

// Multi-corridor test
void test_multi_corridor() {
    TEST("MULTI: 10 corridors, independent switching");
    ServingWindowController ctrl;
    ctrl.init(10, 20, 80);

    // Each corridor gets different queue patterns
    std::vector<int> bodies(10, 0);
    std::vector<std::array<int,2>> queues(10);
    for (int c = 0; c < 10; c++) {
        queues[c] = {(c % 2 == 0) ? 5 : 0, (c % 2 == 1) ? 5 : 0};
    }

    // Advance past min_green
    ctrl.update(21, bodies, queues);

    // Even corridors: opposite (b) has demand → switch to 1
    // Odd corridors: opposite (a) has no demand, current (b) has demand → not applicable
    // Wait — direction 0 means current=a→b, so queued_a is current side, queued_b is opposite
    // Even: queued_a=5, queued_b=0 → queued_current>0, queued_opposite=0 → EXTEND
    // Odd: queued_a=0, queued_b=5 → queued_opposite>0 → SWITCH

    for (int c = 0; c < 10; c++) {
        if (c % 2 == 1) {
            assert(ctrl.windows[c].current_dir == 1);  // switched
        } else {
            assert(ctrl.windows[c].current_dir == 0);  // extended
        }
    }
    PASS();
}

int main() {
    std::cout << "=== Serving Window Controller Tests ===" << std::endl;

    test_sw1_initial_state();
    test_sw2_switch_on_opposite_demand();
    test_sw3_hold_when_body_occupied();
    test_sw4_drain_mode_on();
    test_sw5_drain_then_switch();
    test_sw6_both_queues_empty();
    test_sw7_reject_against_direction();
    test_sw8_admit_with_direction();
    test_sw9_drain_blocks_all();
    test_sw10_in_body_tracking();
    test_sw11_invariant_fuzz();
    test_multi_corridor();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
