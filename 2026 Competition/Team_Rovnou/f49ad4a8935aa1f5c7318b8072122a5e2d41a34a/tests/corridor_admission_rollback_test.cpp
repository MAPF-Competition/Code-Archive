// Corridor Admission Rollback Tests (CA8-CA10)
//
// Verifies that rollback_entry() correctly restores corridor slots
// after PIBT backtracking, preventing phantom grants.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/corridor_admission_rollback_test.cpp \
//        -o /tmp/corridor_admission_rollback_test
// Run:   /tmp/corridor_admission_rollback_test

#include <cassert>
#include <iostream>
#include <vector>

#include "corridor_admission.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// CA1: Token granted when corridor has capacity
void test_ca1_token_granted() {
    TEST("CA1: token granted with capacity");
    AdmissionController ac;
    ac.init(3, {2, 3, 1});

    assert(ac.request_entry(0, 0, 0) == true);
    assert(ac.remaining_slots[0] == 1);
    PASS();
}

// CA2: Token denied when corridor at capacity
void test_ca2_token_denied_at_capacity() {
    TEST("CA2: token denied at capacity");
    AdmissionController ac;
    ac.init(1, {1});

    assert(ac.request_entry(0, 0, 0) == true);
    assert(ac.request_entry(1, 0, 0) == false);
    assert(ac.remaining_slots[0] == 0);
    PASS();
}

// CA3: Token released on corridor exit
void test_ca3_release() {
    TEST("CA3: release restores slot");
    AdmissionController ac;
    ac.init(1, {2});

    ac.request_entry(0, 0, 0);
    ac.request_entry(1, 0, 0);
    assert(ac.remaining_slots[0] == 0);

    ac.release(0, 0);
    assert(ac.remaining_slots[0] == 1);
    PASS();
}

// CA4: refresh() resets from in_body
void test_ca4_refresh() {
    TEST("CA4: refresh resets from in_body");
    AdmissionController ac;
    ac.init(2, {3, 5});

    // Simulate some entries consumed
    ac.request_entry(0, 0, 0);
    ac.request_entry(1, 0, 0);

    // Refresh with actual in_body counts
    ac.refresh({1, 2});
    assert(ac.remaining_slots[0] == 2);  // cap=3, in_body=1
    assert(ac.remaining_slots[1] == 3);  // cap=5, in_body=2
    PASS();
}

// CA8: rollback_entry() restores remaining_slots after grant
void test_ca8_rollback_restores_slot() {
    TEST("CA8: rollback restores slot after grant");
    AdmissionController ac;
    ac.init(2, {3, 2});

    int orig_slots_0 = ac.remaining_slots[0];  // 3

    // Agent requests entry — granted
    assert(ac.request_entry(10, 0, 0) == true);
    assert(ac.remaining_slots[0] == orig_slots_0 - 1);

    // PIBT backtrack — rollback
    ac.rollback_entry(10, 0);
    assert(ac.remaining_slots[0] == orig_slots_0);
    PASS();
}

// CA9: request_entry() + rollback_entry() is idempotent
void test_ca9_request_rollback_idempotent() {
    TEST("CA9: request + rollback is idempotent");
    AdmissionController ac;
    ac.init(3, {4, 2, 1});

    std::vector<int> original = ac.remaining_slots;

    // 5 cycles of request + rollback on each corridor
    for (int cycle = 0; cycle < 5; cycle++) {
        for (int c = 0; c < 3; c++) {
            assert(ac.request_entry(cycle, c, 0) == true);
            ac.rollback_entry(cycle, c);
        }
    }

    // Slots must be exactly as original
    for (int c = 0; c < 3; c++) {
        assert(ac.remaining_slots[c] == original[c]);
    }
    PASS();
}

// CA10: rollback_entry() does not exceed corridor capacity
void test_ca10_rollback_bounded_by_capacity() {
    TEST("CA10: rollback never exceeds capacity");
    AdmissionController ac;
    ac.init(1, {2});

    // Rollback without a prior request — should be capped at capacity
    ac.rollback_entry(0, 0);
    assert(ac.remaining_slots[0] == 2);  // capped at capacity, not 3

    // Double rollback after single request
    ac.request_entry(0, 0, 0);  // slots: 1
    ac.rollback_entry(0, 0);    // slots: 2
    ac.rollback_entry(0, 0);    // should stay at 2 (capacity)
    assert(ac.remaining_slots[0] == 2);
    PASS();
}

// Stress: simulate PIBT-like backtracking pattern
void test_stress_pibt_backtrack_pattern() {
    TEST("STRESS: PIBT-like backtrack pattern (200 agents, 50 corridors)");
    const int num_corridors = 50;
    const int num_agents = 200;
    std::vector<int> caps(num_corridors);
    for (int i = 0; i < num_corridors; i++) caps[i] = 2 + (i % 4);

    AdmissionController ac;
    ac.init(num_corridors, caps);
    std::vector<int> original = ac.remaining_slots;

    // Each agent tries up to 3 corridor entries, backtracks 2, commits 1
    int committed = 0;
    for (int a = 0; a < num_agents; a++) {
        int target_cor = a % num_corridors;
        bool found = false;

        // Try 3 candidates, rollback first 2
        for (int attempt = 0; attempt < 3; attempt++) {
            int cor = (target_cor + attempt) % num_corridors;
            if (ac.request_entry(a, cor, 0)) {
                if (attempt < 2) {
                    // Simulate backtrack
                    ac.rollback_entry(a, cor);
                } else {
                    // Commit the 3rd attempt
                    found = true;
                    committed++;
                }
            }
        }
    }

    // Verify: total consumed slots == committed entries
    int total_consumed = 0;
    for (int c = 0; c < num_corridors; c++) {
        int consumed = original[c] - ac.remaining_slots[c];
        assert(consumed >= 0);
        total_consumed += consumed;
    }
    assert(total_consumed == committed);

    // No slot is negative
    for (int c = 0; c < num_corridors; c++) {
        assert(ac.remaining_slots[c] >= 0);
        assert(ac.remaining_slots[c] <= caps[c]);
    }

    std::cout << "PASS (committed=" << committed << "/" << num_agents << ")" << std::endl;
    pass_count++;
}

int main() {
    std::cout << "=== Corridor Admission Rollback Tests ===" << std::endl;

    test_ca1_token_granted();
    test_ca2_token_denied_at_capacity();
    test_ca3_release();
    test_ca4_refresh();
    test_ca8_rollback_restores_slot();
    test_ca9_request_rollback_idempotent();
    test_ca10_rollback_bounded_by_capacity();
    test_stress_pibt_backtrack_pattern();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
