// Unit test for the Lightweight Traffic Map (src/dp_fork/ltm_field.h): a
// DYNAMIC directed edge-weight map learned online from executed moves, the
// FW-free successor to the static lane_field (arXiv 2603.07891, Shen et al.
// 2026). Guards the four properties the guide-path A* relies on:
//   (a) recording a committed move raises that directed edge's penalty;
//   (b) penalties are always bounded to [0, pmax] (no edge becomes a wall);
//   (c) a wait AT GOAL is ignored (goal cells are never penalised), a wait
//       off-goal propagates vertex congestion to all outgoing edges;
//   (d) decay fades stale congestion so an edge that stops being used loses
//       its penalty relative to freshly congested edges.
#include <cassert>
#include <cstdio>

#include "ltm_field.h"

using DPFork::LtmField;

// (a) recording committed moves raises that edge; an unused edge stays 0.
static void test_record_raises_penalty() {
    LtmField f;
    f.init(25);  // 5x5 grid
    for (int t = 0; t < 10; ++t) f.record_move(12, 1);  // hammer edge (12,E)
    f.step();
    const int pm = LtmField::pmax();
    assert(f.penalty(12, 1) == pm);  // most-trafficked edge saturates to pmax
    assert(f.penalty(12, 0) == 0);   // a sibling direction stays neutral
    assert(f.penalty(7, 1) == 0);    // an untouched cell stays neutral
    std::printf("  record raises penalty: (12,E)=%d (12,N)=%d: OK\n",
                f.penalty(12, 1), f.penalty(12, 0));
}

// (b) penalties never exceed pmax regardless of raw count magnitude.
static void test_bounded() {
    LtmField f;
    f.init(25);
    for (int t = 0; t < 100000; ++t) f.record_move(3, 2);
    f.step();
    const int pm = LtmField::pmax();
    for (int c = 0; c < 25; ++c)
        for (int d = 0; d < 4; ++d)
            assert(f.penalty(c, d) >= 0 && f.penalty(c, d) <= pm);
    std::printf("  bounded [0,%d] under 1e5 hits: OK\n", pm);
}

// (c) goal-wait ignored; off-goal wait propagates to all outgoing edges.
static void test_wait_semantics() {
    LtmField f;
    f.init(25);
    for (int t = 0; t < 10; ++t) f.record_wait(8, /*at_goal=*/true);
    f.step();
    for (int d = 0; d < 4; ++d) assert(f.penalty(8, d) == 0);  // goal not penalised

    LtmField g;
    g.init(25);
    for (int t = 0; t < 10; ++t) g.record_wait(8, /*at_goal=*/false);
    g.step();
    const int pm = LtmField::pmax();
    for (int d = 0; d < 4; ++d) assert(g.penalty(8, d) == pm);  // congestion spreads
    std::printf("  wait: goal ignored / off-goal spreads to 4 edges: OK\n");
}

// (d) decay: an edge that stops being used loses penalty relative to fresh
// congestion elsewhere.
static void test_decay() {
    LtmField f;
    f.init(25);
    for (int t = 0; t < 10; ++t) f.record_move(0, 0);  // edge A hot
    f.step();
    const int pm = LtmField::pmax();
    assert(f.penalty(0, 0) == pm);
    // Now hammer a DIFFERENT edge for many ticks; A is never used again.
    for (int it = 0; it < 30; ++it) {
        for (int t = 0; t < 10; ++t) f.record_move(1, 0);  // edge B hot
        f.step();
    }
    assert(f.penalty(1, 0) == pm);       // fresh edge saturates
    assert(f.penalty(0, 0) < pm);        // stale edge faded
    std::printf("  decay: stale (0,E)=%d < fresh (1,E)=%d: OK\n",
                f.penalty(0, 0), f.penalty(1, 0));
}

int main() {
    test_record_raises_penalty();
    test_bounded();
    test_wait_semantics();
    test_decay();
    std::printf("ltm_field (dynamic directed traffic map): all OK\n");
    return 0;
}
