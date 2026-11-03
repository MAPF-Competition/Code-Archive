// Unit test for DPFork::Meter::RampMeter — the STATEFUL ramp-metering controller
// (junction inflow admission control, LORR_METER).
//
// WHY stateful (the review's key correction): STOP-only is collision-safe but
// NOT liveness-safe — a pure occ>=crit threshold self-locks (the 2026-06-29
// traffic freeze was GO->STOP only). RampMeter adds the liveness machinery:
//   C5 liveness    : an agent is never held for >= max_hold consecutive ticks.
//   C6 hysteresis  : region closes at occ >= hi*cap, opens at occ <= lo*cap;
//                    inside the band the state is held (no flapping).
//   C7 exit-priority: a move LEAVING a region is never metered.
//   C8 boundary-only: only entry moves (from_region != to_region) are metered.
//   C9 action-only : a mid-action robot (not at an action boundary) is never
//                    metered (hold only at the cell center before the entrance).
//   token bucket   : even while closed, one waiter is admitted every
//                    release_period ticks, so inflow is throttled, never sealed.
//
// t-wada TDD: written FIRST — RampMeter does not exist in meter.h yet, so this
// file must FAIL TO COMPILE (RED) before the GREEN implementation.
// Compiled standalone by `make test-standalone`:
//   g++ -std=c++17 -O2 tests/ramp_meter_test.cpp -o /tmp/ramp_meter_test
//
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "../src/dp_fork/meter.h"

using namespace DPFork::Meter;

static int g_checks = 0;
#define CHECK(cond, msg)                                                        \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            std::fprintf(stderr, "FAIL: %s (line %d)\n", (msg), __LINE__);      \
            std::abort();                                                       \
        }                                                                       \
    } while (0)

static int rc(int r, int c, int cols) { return r * cols + c; }

// Fixture: 8x8, block 4 -> 4 regions, capacity 16 each. hi=0.5 (>=8 closes),
// lo=0.25 (<=4 opens). A move from region 0 (top-left) into region 3
// (bottom-right) is the metered entry move under test.
static const int kRows = 8, kCols = 8, kBlock = 4;
static const int kFromR0 = rc(0, 0, kCols);  // region 0
static const int kIntoR3 = rc(4, 4, kCols);  // region 3
static const int kWithinR0 = rc(1, 1, kCols);  // region 0 (intra-region)

// C6: hysteresis — close above hi*cap, open below lo*cap, hold inside the band.
static void test_hysteresis() {
    RampMeter m;
    m.begin(/*num_regions=*/4, /*num_agents=*/8,
            compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
            /*hi_ratio=*/0.5, /*lo_ratio=*/0.25, /*max_hold=*/3,
            /*release_period=*/2);
    std::vector<int> occ(4, 0);

    occ[3] = 8;  // == hi (8) -> closes
    m.update_states(occ);
    CHECK(m.region_closed(3), "occ==hi closes region");

    occ[3] = 6;  // in band (4 < 6 < 8) -> stays closed
    m.update_states(occ);
    CHECK(m.region_closed(3), "in-band keeps closed (hysteresis)");

    occ[3] = 4;  // == lo -> opens
    m.update_states(occ);
    CHECK(!m.region_closed(3), "occ==lo opens region");

    occ[3] = 6;  // in band again -> stays open
    m.update_states(occ);
    CHECK(!m.region_closed(3), "in-band keeps open (hysteresis)");
}

// C7/C8/C9 + open-region: never hold unless it is a boundary entry move into a
// currently-closed region.
static void test_only_boundary_entry_into_closed() {
    RampMeter m;
    m.begin(4, 8, compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
            0.5, 0.25, 3, 2);
    std::vector<int> occ(4, 0);
    occ[3] = 16;  // region 3 jammed
    m.update_states(occ);

    // C9: mid-action robot (at_boundary=false) is never metered.
    CHECK(!m.decide_hold(/*ai=*/0, kFromR0, kIntoR3, occ, /*t=*/0,
                         /*at_boundary=*/false, kRows, kCols, kBlock),
          "C9: mid-action never held");
    // C8: intra-region move is never metered.
    CHECK(!m.decide_hold(0, kFromR0, kWithinR0, occ, 0, true, kRows, kCols, kBlock),
          "C8: intra-region never held");
    // Open region is never metered (region 1 is empty/open).
    const int into_r1 = rc(0, 4, kCols);  // region 1
    CHECK(!m.decide_hold(0, kFromR0, into_r1, occ, 0, true, kRows, kCols, kBlock),
          "open region entry never held");
}

// token bucket: first waiter into a closed region is admitted, the rest are
// held that tick; one waiter is admitted every release_period ticks.
static void test_token_bucket() {
    RampMeter m;
    m.begin(4, 8, compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
            0.5, 0.25, /*max_hold=*/100, /*release_period=*/2);
    std::vector<int> occ(4, 0);
    occ[3] = 16;  // jammed -> closed
    m.update_states(occ);

    // tick 0: first agent admitted (token available), second/third held.
    CHECK(!m.decide_hold(0, kFromR0, kIntoR3, occ, 0, true, kRows, kCols, kBlock),
          "token: first waiter admitted at t0");
    CHECK(m.decide_hold(1, kFromR0, kIntoR3, occ, 0, true, kRows, kCols, kBlock),
          "token: second waiter held at t0");
    CHECK(m.decide_hold(2, kFromR0, kIntoR3, occ, 0, true, kRows, kCols, kBlock),
          "token: third waiter held at t0");

    // tick 1: still within release_period (1-0 < 2) -> all held.
    m.update_states(occ);
    CHECK(m.decide_hold(1, kFromR0, kIntoR3, occ, 1, true, kRows, kCols, kBlock),
          "token: held at t1 (period not elapsed)");

    // tick 2: release_period elapsed (2-0 >= 2) -> one admitted again.
    m.update_states(occ);
    CHECK(!m.decide_hold(1, kFromR0, kIntoR3, occ, 2, true, kRows, kCols, kBlock),
          "token: waiter admitted at t2 (period elapsed)");
}

// C5 liveness: with the token bucket effectively off (huge release_period), a
// single agent must STILL be admitted after at most max_hold consecutive holds.
static void test_liveness_max_hold() {
    RampMeter m;
    const int max_hold = 3;
    m.begin(4, 8, compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
            0.5, 0.25, max_hold, /*release_period=*/100000);
    std::vector<int> occ(4, 0);
    occ[3] = 16;
    m.update_states(occ);

    // agent 0 consumes the single token at t0 (admitted), so agent 5 is the one
    // whose liveness we track from a held state.
    (void)m.decide_hold(0, kFromR0, kIntoR3, occ, 0, true, kRows, kCols, kBlock);

    int consecutive = 0;
    bool saw_forced_admit = false;
    for (int t = 0; t < max_hold + 2; ++t) {
        const bool hold =
            m.decide_hold(5, kFromR0, kIntoR3, occ, t, true, kRows, kCols, kBlock);
        if (hold) {
            ++consecutive;
            CHECK(consecutive <= max_hold,
                  "C5: never exceeds max_hold consecutive holds");
        } else {
            saw_forced_admit = true;
            consecutive = 0;
        }
    }
    CHECK(saw_forced_admit, "C5: agent is force-admitted within max_hold ticks");
}

// determinism (R5): identical call sequences -> identical decisions.
static void test_determinism() {
    auto run = [] {
        RampMeter m;
        m.begin(4, 8, compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
                0.5, 0.25, 3, 2);
        std::vector<int> occ(4, 0);
        occ[3] = 16;
        std::vector<int> out;
        for (int t = 0; t < 5; ++t) {
            m.update_states(occ);
            for (int a = 0; a < 4; ++a)
                out.push_back(m.decide_hold(a, kFromR0, kIntoR3, occ, t, true,
                                            kRows, kCols, kBlock) ? 1 : 0);
        }
        return out;
    };
    CHECK(run() == run(), "deterministic across identical runs");
}

int main() {
    test_hysteresis();
    test_only_boundary_entry_into_closed();
    test_token_bucket();
    test_liveness_max_hold();
    test_determinism();
    std::printf("ramp_meter: OK (%d checks)\n", g_checks);
    return 0;
}
