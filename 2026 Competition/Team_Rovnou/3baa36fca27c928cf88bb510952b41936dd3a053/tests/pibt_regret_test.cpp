// RED-first unit tests for production PIBT regret tie-break
// (docs/LACAM_REVIVAL_PLAN.md Phase R). Pure per-agent x 5-slot regret EWMA that
// persists across steps/ticks (lifelong preference-construction, arXiv:2505.12623)
// -- the tri-state gate + wiring live at the pibt.cpp comparator; this tests the
// pure learning core. Build -UNDEBUG so asserts are live.
#include <cassert>
#include <cstdlib>
#include <cstring>

#include "../src/dp_fork/pibt_regret.h"

using namespace DPFork::PibtRegret;

// t7 (gate): OFF unless LORR_PIBT_REGRET on/1. Checked first so later tests use
// the pure State directly (independent of env).
static void test_gate() {
    // env is controlled by the harness (argv); here assert the parser contract.
    assert(!parse_on(nullptr));
    assert(!parse_on("off"));
    assert(parse_on("on"));
    assert(parse_on("1"));
}

// t6: direction slot indexing is get_d-consistent (0=E,1=S,2=W,3=N) with wait=4.
static void test_dir_slot() {
    const int cols = 10;
    assert(dir_slot(5, 6, cols) == 0);        // +1 East
    assert(dir_slot(5, 15, cols) == 1);       // +cols South
    assert(dir_slot(5, 4, cols) == 2);        // -1 West
    assert(dir_slot(15, 5, cols) == 3);       // -cols North
    assert(dir_slot(5, 5, cols) == 4);        // wait (same cell)
}

// t1: a fresh regret slot is 0 (neutral) -> no tie-break effect until learned.
static void test_fresh_is_neutral() {
    State s;
    s.ensure(4);
    for (int a = 0; a < 4; ++a)
        for (int d = 0; d < 5; ++d)
            assert(s.key(a, d) == 0.0f);
}

// t2: a block raises the slot's regret; a success lowers it (toward 0).
static void test_blocked_raises_success_lowers() {
    State s;
    s.ensure(2);
    const double w = 0.5;
    s.note_blocked(0, 2, w);                  // West slot blocked
    const float after_block = s.key(0, 2);
    assert(after_block > 0.0f);
    s.note_success(0, 2, w);                   // then it works
    assert(s.key(0, 2) < after_block);         // regret decayed toward 0
    // untouched slots stay neutral
    assert(s.key(0, 0) == 0.0f && s.key(1, 2) == 0.0f);
}

// t3: EWMA weight controls the step size (bigger w -> bigger jump toward 1).
static void test_ewma_weight() {
    State a, b;
    a.ensure(1); b.ensure(1);
    a.note_blocked(0, 0, 0.1);
    b.note_blocked(0, 0, 0.5);
    assert(b.key(0, 0) > a.key(0, 0));
    // one block at weight w lands exactly at w (from 0): (1-w)*0 + w*1 = w
    assert(a.key(0, 0) > 0.09f && a.key(0, 0) < 0.11f);
}

// t4: regret saturates in [0,1] under repeated blocks / successes.
static void test_saturation() {
    State s;
    s.ensure(1);
    for (int i = 0; i < 100; ++i) s.note_blocked(0, 1, 0.3);
    assert(s.key(0, 1) <= 1.0f && s.key(0, 1) > 0.99f);
    for (int i = 0; i < 100; ++i) s.note_success(0, 1, 0.3);
    assert(s.key(0, 1) >= 0.0f && s.key(0, 1) < 0.01f);
}

// t5: determinism -- same op sequence yields identical state.
static void test_determinism() {
    State a, b;
    a.ensure(3); b.ensure(3);
    for (State* s : {&a, &b}) {
        s->note_blocked(1, 3, 0.2);
        s->note_success(1, 3, 0.2);
        s->note_blocked(2, 0, 0.2);
    }
    for (int ag = 0; ag < 3; ++ag)
        for (int d = 0; d < 5; ++d)
            assert(a.key(ag, d) == b.key(ag, d));
}

// t8: key ordering is the tie-break contract -- a lower-regret slot compares
// "better" (the comparator prefers it). We expose compare_slots for the wiring.
static void test_key_ordering() {
    State s;
    s.ensure(1);
    s.note_blocked(0, 0, 0.5);                 // East now regretted
    // West (untouched, 0) should be preferred over East (0.5).
    assert(s.key(0, 2) < s.key(0, 0));
    assert(prefers(s, /*agent=*/0, /*slot_a=*/2, /*slot_b=*/0));   // West < East
    assert(!prefers(s, 0, 0, 2));
}

// t9: ensure() growth preserves existing slots and zero-inits new agents.
static void test_ensure_growth() {
    State s;
    s.ensure(2);
    s.note_blocked(1, 4, 0.5);
    s.ensure(5);                               // grow
    assert(s.key(1, 4) > 0.0f);                // preserved
    assert(s.key(4, 0) == 0.0f);               // new agent neutral
}

int main(int argc, char** argv) {
    (void)argc; (void)argv;
    test_gate();
    test_dir_slot();
    test_fresh_is_neutral();
    test_blocked_raises_success_lowers();
    test_ewma_weight();
    test_saturation();
    test_determinism();
    test_key_ordering();
    test_ensure_growth();
    return 0;
}
