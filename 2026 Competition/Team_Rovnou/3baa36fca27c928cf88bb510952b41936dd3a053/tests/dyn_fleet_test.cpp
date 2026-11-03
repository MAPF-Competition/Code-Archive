// P1 dynamic priority cap RED-first tests (NMS-2024 port, orz lane).
// docs/MAP_ANALYSIS/00_INDEX.md port matrix + the 2024 audit: winners also
// hard-cap the active fleet but select DYNAMICALLY -- closest-to-COMPLETING
// keeps task completions flowing -- with parked agents yielding (weight-0
// WAIT analog) and their unopened tasks stealable. This is mechanism-level
// DISTINCT from the refuted dyn_cap.h (-3.42% room), whose key was
// distance-to-nearest-FREE-task (assignment-travel minimization that
// clustered the working set and clogged doors). Pure seams only; the
// planner/scheduler integration is gated LORR_DYN_FLEET, default OFF =
// byte-identical. Build with -UNDEBUG.
#include <cassert>
#include <cstdlib>
#include <vector>

#include "../src/dp_fork/dyn_fleet.h"

using namespace DPFork::DynFleet;

// t1: gate -- default OFF; alpha default 0.5; env overrides parse.
static void test_gate_and_alpha(bool expect_on) {
    assert(enabled() == expect_on);
    const double a = alpha();
    assert(a > 0.0 && a <= 1.0);
}

// t2: budget = max(pin_cap, alpha*n), clamped to n; pin 0 = uncapped pin
// (budget = alpha*n); the ORZ arithmetic: pin 1200, n 3600, alpha .5 -> 1800.
static void test_budget() {
    assert(budget(3600, 1200, 0.5) == 1800);
    assert(budget(1800, 1200, 0.5) == 1200);  // alpha*n=900 < pin -> pin
    assert(budget(1000, 1200, 0.5) == 1000);  // clamp to n (uncapped regime)
    assert(budget(3600, 0, 0.5) == 1800);     // no pin: pure alpha
    assert(budget(0, 1200, 0.5) == 0);
}

// t3: selection key = closest-to-completing: agents WITH goals rank by
// remaining distance ascending; goal-less agents fill leftover slots in id
// order AFTER all goal-holders. Deterministic (stable ties by id).
static void test_select_active_key() {
    // agents: 0 far(10), 1 near(2), 2 goal-less, 3 mid(5), 4 near-tie(2)
    std::vector<long long> rem = {10, 2, -1, 5, 2};
    std::vector<char> has_goal = {1, 1, 0, 1, 1};
    std::vector<char> active = select_active(5, 3, rem, has_goal);
    assert(active[1] == 1);  // nearest
    assert(active[4] == 1);  // tie with 1, higher id -> still in (2nd)
    assert(active[3] == 1);  // mid takes the 3rd slot
    assert(active[0] == 0);  // far -> parked
    assert(active[2] == 0);  // goal-less after goal-holders -> parked
}

// t4: goal-less agents DO activate when slots remain after goal-holders
// (they must be able to pick up new tasks -- starving them would stall
// task starts at steady state).
static void test_select_active_goalless_fill() {
    std::vector<long long> rem = {4, -1, -1};
    std::vector<char> has_goal = {1, 0, 0};
    std::vector<char> active = select_active(3, 2, rem, has_goal);
    assert(active[0] == 1);
    assert(active[1] == 1);  // goal-less fills slot 2 (id order)
    assert(active[2] == 0);
}

// t5: uncapped identity -- budget >= n parks nobody (the byte-identical
// regime for public orz 1800 at alpha 0.5 with pin 1200 ... budget 1200 <
// 1800 DOES park; identity here means budget>=n only).
static void test_select_active_uncapped() {
    std::vector<long long> rem = {3, 1, 2};
    std::vector<char> has_goal = {1, 1, 1};
    std::vector<char> active = select_active(3, 3, rem, has_goal);
    assert(active[0] == 1 && active[1] == 1 && active[2] == 1);
    std::vector<char> a2 = select_active(3, 5, rem, has_goal);
    assert(a2[0] == 1 && a2[1] == 1 && a2[2] == 1);
}

// t6: determinism -- identical inputs give identical masks.
static void test_select_active_deterministic() {
    std::vector<long long> rem = {7, 7, 7, 7};
    std::vector<char> has_goal = {1, 1, 1, 1};
    const std::vector<char> a = select_active(4, 2, rem, has_goal);
    const std::vector<char> b = select_active(4, 2, rem, has_goal);
    assert(a == b);
    assert(a[0] == 1 && a[1] == 1 && a[2] == 0 && a[3] == 0);  // tie -> id order
}

// t7: process-global mask store: refresh + parked() round-trip; empty store
// (never refreshed / disabled) parks nobody.
static void test_mask_store() {
    assert(!parked(0));
    std::vector<char> active = {1, 0, 1};
    refresh_active_mask(active);
    assert(!parked(0));
    assert(parked(1));
    assert(!parked(2));
    assert(!parked(99));  // out of range: never parked
    clear_active_mask();
    assert(!parked(1));
}

int main(int argc, char** argv) {
    const bool expect_on =
        argc >= 2 && std::strcmp(argv[1], "on") == 0;
    test_gate_and_alpha(expect_on);
    test_budget();
    test_select_active_key();
    test_select_active_goalless_fill();
    test_select_active_uncapped();
    test_select_active_deterministic();
    test_mask_store();
    return 0;
}
