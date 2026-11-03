// Forked PIBT Rollback Tests (FP8-FP10)
//
// Simulates the causalPIBT backtracking pattern with token rollback.
// Does NOT depend on the full PIBT codebase — uses a minimal simulation
// of the forkedPIBT successor loop to verify rollback correctness.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/forked_pibt_rollback_test.cpp \
//        -o /tmp/forked_pibt_rollback_test
// Run:   /tmp/forked_pibt_rollback_test

#include <cassert>
#include <iostream>
#include <vector>
#include <functional>

#include "corridor_admission.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Minimal simulation of forkedPIBT successor loop with rollback.
// Returns the chosen corridor_id, or -1 if all successors failed.
//
// successors: list of (corridor_id, direction) pairs to try
// lower_agent_ok: callback simulating whether the lower-priority agent
//                 can move out of the way for a given successor
struct Successor {
    int corridor_id;  // -1 if not a corridor entry
    int direction;
    bool lower_blocks; // true = lower agent fails to move
};

int simulate_forked_pibt(
    AdmissionController& ac,
    int agent_id,
    const std::vector<Successor>& successors
) {
    for (const auto& succ : successors) {
        bool token_granted = false;
        int granted_cor_id = -1;

        // Token check (only for corridor entries)
        if (succ.corridor_id >= 0) {
            if (!ac.request_entry(agent_id, succ.corridor_id, succ.direction))
                continue;
            token_granted = true;
            granted_cor_id = succ.corridor_id;
        }

        // Simulate lower-agent recursive call
        if (succ.lower_blocks) {
            // Lower agent failed — rollback token and try next
            if (token_granted) {
                ac.rollback_entry(agent_id, granted_cor_id);
            }
            continue;
        }

        // Success — this successor is chosen
        return succ.corridor_id;
    }
    return -1; // all failed
}

// FP8: Token rollback on backtrack
// Agent A gets token for corridor 0, lower agent B fails to move,
// A backtracks → remaining_slots restored to pre-grant value.
void test_fp8_rollback_on_backtrack() {
    TEST("FP8: token rollback on backtrack");

    AdmissionController ac;
    ac.init(2, {2, 3});
    int orig_slots_0 = ac.remaining_slots[0]; // 2

    // Agent tries corridor 0 first (lower blocks), then corridor 1 (succeeds)
    std::vector<Successor> succs = {
        {0, 0, true},   // corridor 0 — lower agent blocks
        {1, 0, false},  // corridor 1 — succeeds
    };

    int chosen = simulate_forked_pibt(ac, 10, succs);
    assert(chosen == 1);

    // Corridor 0 slot must be restored
    assert(ac.remaining_slots[0] == orig_slots_0);
    // Corridor 1 slot consumed
    assert(ac.remaining_slots[1] == 2); // 3 - 1
    PASS();
}

// FP9: Multiple backtrack cycles
// Agent tries 3 corridor successors, all fail due to lower agents.
// remaining_slots must equal original (no phantom grants).
void test_fp9_multiple_backtrack() {
    TEST("FP9: multiple backtracks, no phantom grants");

    AdmissionController ac;
    ac.init(3, {2, 2, 2});
    std::vector<int> orig = ac.remaining_slots;

    // All 3 corridor entries fail (lower agents block)
    std::vector<Successor> succs = {
        {0, 0, true},
        {1, 1, true},
        {2, 0, true},
    };

    int chosen = simulate_forked_pibt(ac, 5, succs);
    assert(chosen == -1); // all failed

    // All slots must be exactly original
    for (int c = 0; c < 3; c++) {
        assert(ac.remaining_slots[c] == orig[c]);
    }
    PASS();
}

// FP10: Successful entry after rollback
// Agent backtracks from corridor 0, then enters corridor 1.
// Only corridor 1's slot is consumed.
void test_fp10_success_after_rollback() {
    TEST("FP10: success after rollback");

    AdmissionController ac;
    ac.init(3, {1, 1, 1});

    // Pre-fill corridor 2 to capacity
    ac.request_entry(99, 2, 0);

    std::vector<Successor> succs = {
        {0, 0, true},    // corridor 0 — lower blocks → rollback
        {2, 0, false},   // corridor 2 — at capacity → request_entry fails → skip
        {1, 0, false},   // corridor 1 — succeeds
    };

    int chosen = simulate_forked_pibt(ac, 7, succs);
    assert(chosen == 1);

    assert(ac.remaining_slots[0] == 1); // restored after rollback
    assert(ac.remaining_slots[1] == 0); // consumed
    assert(ac.remaining_slots[2] == 0); // still full (agent 99)
    PASS();
}

// Stress test: 200 agents, each tries up to 4 corridor successors
// with varying backtrack patterns
void test_stress_200_agents() {
    TEST("STRESS: 200 agents, varying backtrack patterns");

    const int NC = 30;
    const int NA = 200;
    std::vector<int> caps(NC);
    for (int i = 0; i < NC; i++) caps[i] = 3 + (i % 3);

    AdmissionController ac;
    ac.init(NC, caps);
    std::vector<int> orig = ac.remaining_slots;

    int total_committed = 0;

    for (int a = 0; a < NA; a++) {
        // Build 4 successors: first 2 are corridors with lower blocking,
        // 3rd is non-corridor (junction move), 4th is corridor that succeeds
        int base_cor = a % NC;
        std::vector<Successor> succs = {
            {base_cor, 0, true},                       // backtrack
            {(base_cor + 1) % NC, 1, true},            // backtrack
            {-1, 0, false},                             // junction (no token needed)
        };

        // 50% of agents also try a 4th corridor successor
        if (a % 2 == 0) {
            succs[2].lower_blocks = true;  // junction also fails for these agents
            succs.push_back({(base_cor + 2) % NC, 0, false}); // corridor succeeds
        }

        int chosen = simulate_forked_pibt(ac, a, succs);
        if (chosen >= 0) total_committed++;
    }

    // Verify: no slot is negative, no slot exceeds capacity
    int total_consumed = 0;
    for (int c = 0; c < NC; c++) {
        assert(ac.remaining_slots[c] >= 0);
        assert(ac.remaining_slots[c] <= caps[c]);
        total_consumed += (orig[c] - ac.remaining_slots[c]);
    }

    // total_consumed should account for committed corridor entries only
    // (non-corridor entries don't consume slots)
    std::cout << "PASS (committed=" << total_committed
              << ", corridor_slots_consumed=" << total_consumed << ")" << std::endl;
    pass_count++;
}

int main() {
    std::cout << "=== Forked PIBT Rollback Tests ===" << std::endl;

    test_fp8_rollback_on_backtrack();
    test_fp9_multiple_backtrack();
    test_fp10_success_after_rollback();
    test_stress_200_agents();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
