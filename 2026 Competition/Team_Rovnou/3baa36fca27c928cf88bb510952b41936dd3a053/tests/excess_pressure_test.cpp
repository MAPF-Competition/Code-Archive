// Unit test for src/dp_fork/excess_pressure.h — the ACTUAL-congestion field
// (the LORR_TRAFFIC redesign). Pins the pure layer:
//   * EMA field: begin/zero, observe-accumulate, decay-multiply, bounds-safe,
//     excess = max(0, pressure - baseline), determinism;
//   * bounded scheduler penalty min(SMAX, lambda * log1p(excess)) — the C1
//     shape that must NEVER dominate the get_h distance cost;
//   * param resolution (LORR_TRAFFIC_WS as hundredths -> lambda; SMAX; BASE;
//     DECAY).
//
// WHY a new field (review root-cause): the old signal was raw PLANNED occupancy
// (begin_episode seeds + K-step rollout adds) — large, unbounded, and HIGH on
// normal lane flow, so using it as a cost/threshold froze the fleet. This field
// is fed ONLY by observed execution congestion (waits / failed GOs), so a busy
// lane that actually flows accrues little pressure; only genuinely stuck cells
// do. No current-cell seed, no planned count.
//
// Pure logic, no framework headers; compiled standalone by make test-standalone
// in arms that exercise the param env reads (cached per process).
#include <cassert>
#include <cmath>
#include <cstring>

#include "../src/dp_fork/excess_pressure.h"

namespace EP = DPFork::ExcessPressure;

static void test_field_observe_decay() {
    EP::Field f;
    f.begin(16);
    assert(f.size() == 16);
    for (int i = 0; i < 16; ++i) assert(f.pressure(i) == 0.0);

    f.observe(3, 2.0);
    f.observe(3, 1.0);   // accumulates
    f.observe(7, 5.0);
    assert(f.pressure(3) == 3.0 && f.pressure(7) == 5.0 && f.pressure(0) == 0.0);

    f.observe(3, -1.0);  // non-positive amounts ignored (defensive)
    f.observe(3, 0.0);
    assert(f.pressure(3) == 3.0);

    f.decay(0.5);        // EMA decay multiplies every cell
    assert(std::fabs(f.pressure(3) - 1.5) < 1e-9);
    assert(std::fabs(f.pressure(7) - 2.5) < 1e-9);

    f.decay(2.0);        // keep clamps to [0,1] -> 1.0 (no growth)
    assert(std::fabs(f.pressure(3) - 1.5) < 1e-9);
    f.decay(-1.0);       // clamps to 0 -> wipes
    assert(f.pressure(3) == 0.0);
}

static void test_excess_and_bounds() {
    EP::Field f;
    f.begin(4);
    f.observe(2, 10.0);
    // excess clamps at 0 below baseline; equals pressure-baseline above.
    assert(f.excess(2, 0.0) == 10.0);
    assert(std::fabs(f.excess(2, 4.0) - 6.0) < 1e-9);
    assert(f.excess(2, 50.0) == 0.0);   // below baseline -> 0, never negative

    // Out-of-range: pressure/excess read 0, observe is a no-op, never UB.
    assert(f.pressure(-1) == 0.0 && f.pressure(4) == 0.0 && f.pressure(1 << 20) == 0.0);
    f.observe(-1, 5.0);
    f.observe(99, 5.0);
    assert(f.excess(-1, 0.0) == 0.0);
}

static void test_determinism() {
    EP::Field a, b;
    for (EP::Field* f : {&a, &b}) {
        f->begin(32);
        for (int i = 0; i < 300; ++i) f->observe((i * 7) % 32, 0.25);
        f->decay(0.9);
        for (int i = 0; i < 100; ++i) f->observe((i * 5) % 32, 1.5);
    }
    for (int i = 0; i < 32; ++i) assert(a.pressure(i) == b.pressure(i));
}

// Bounded scheduler penalty: the C1 shape. MUST stay <= SMAX so it can never
// dominate the get_h distance cost (the freeze cause was an unbounded term).
static void test_sched_penalty(double lambda, double smax) {
    // 0 excess -> 0 penalty regardless of lambda.
    assert(EP::sched_penalty(0.0) == 0.0);
    if (lambda > 0.0) {
        // INVARIANT: the penalty never exceeds SMAX, for any excess (the clamp
        // is the freeze-prevention guarantee). log grows slowly, so it only
        // BINDS when lambda*log1p(excess) > smax.
        for (double ex : {1.0, 10.0, 1e3, 1e9})
            assert(EP::sched_penalty(ex) >= 0.0 && EP::sched_penalty(ex) <= smax + 1e-9);
        // monotonic non-decreasing in excess.
        assert(EP::sched_penalty(100.0) >= EP::sched_penalty(1.0) - 1e-12);
        // un-clamped exact value at a modest excess (when below the clamp).
        const double want = lambda * std::log1p(10.0);
        if (want <= smax) assert(std::fabs(EP::sched_penalty(10.0) - want) < 1e-9);
        // clamp behaviour at a huge excess: saturate at SMAX iff the raw value
        // would exceed it, else equal the raw value.
        const double raw_big = lambda * std::log1p(1e9);
        if (raw_big > smax) assert(std::fabs(EP::sched_penalty(1e9) - smax) < 1e-6);
        else assert(std::fabs(EP::sched_penalty(1e9) - raw_big) < 1e-9);
    } else {
        // lambda 0 (gate/param off) -> penalty always 0.
        assert(EP::sched_penalty(1e9) == 0.0);
    }
}

int main(int argc, char** argv) {
    // Param arm decode (env cached per process): argv mirrors the env so the
    // Makefile can assert the resolved lambda/smax.
    double lambda = (argc > 1) ? std::strtod(argv[1], nullptr) : 0.0;
    double smax = (argc > 2) ? std::strtod(argv[2], nullptr) : 8.0;
    test_field_observe_decay();
    test_excess_and_bounds();
    test_determinism();
    test_sched_penalty(lambda, smax);
    return 0;
}
