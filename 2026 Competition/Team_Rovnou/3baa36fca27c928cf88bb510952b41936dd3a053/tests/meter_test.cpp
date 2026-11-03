// Unit test for src/dp_fork/meter.h — JUNCTION INFLOW METERING (LORR_METER,
// per-map, default OFF).
//
// IDEA (traffic ramp-metering, the one congestion direction NOT yet tried):
// throughput through a congested region is maximized at a CRITICAL density;
// beyond it, throughput COLLAPSES into gridlock. Every prior lever either
// moved MORE agents into the jam (exec_chain/bypass — all net-negative) or
// rerouted AROUND it (CONG/OCC/lanes — refuted: room junctions have no
// alternate route). Metering does the OPPOSITE: it HOLDS agents OUT of a
// region that is already at critical density, keeping the region flowing
// instead of jamming. Holding == emitting STOP, which is ALWAYS collision-
// safe (unlike exec_chain which added moves and reverted), so this can never
// produce an invalid action.
//
// This file pins the PURE decision layer (region partition + the hold rule);
// the executor wiring (downgrade a granted GO->STOP when entering an over-
// capacity region) is integration-tested via the room A/B, not here.
//
// t-wada TDD: written FIRST. Compiled standalone by `make test-standalone`:
//   g++ -std=c++17 -O2 tests/meter_test.cpp -o /tmp/meter_test
// Gate arms (cached env reads => one process each):
//   /tmp/meter_test                 (unset -> map_default)
//   LORR_METER=on  ... on
//   LORR_METER=off ... off

#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../src/dp_fork/meter.h"

using namespace DPFork::Meter;

static int g_checks = 0;
#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            std::fprintf(stderr, "FAIL: %s (line %d)\n", (msg), __LINE__);     \
            std::abort();                                                      \
        }                                                                      \
    } while (0)

static int rc(int r, int c, int cols) { return r * cols + c; }

// region_id partitions the grid into block x block coarse regions (row-major
// region indexing). An 8x8 grid with block=4 -> 2x2 = 4 regions.
static void test_region_id() {
    const int rows = 8, cols = 8, block = 4;
    CHECK(num_regions(rows, cols, block) == 4, "4 regions in 8x8 block4");
    CHECK(region_id(rc(0, 0, cols), rows, cols, block) == 0, "top-left -> r0");
    CHECK(region_id(rc(3, 3, cols), rows, cols, block) == 0, "still r0");
    CHECK(region_id(rc(0, 7, cols), rows, cols, block) == 1, "top-right -> r1");
    CHECK(region_id(rc(7, 0, cols), rows, cols, block) == 2, "bot-left -> r2");
    CHECK(region_id(rc(7, 7, cols), rows, cols, block) == 3, "bot-right -> r3");
    CHECK(region_id(rc(4, 4, cols), rows, cols, block) == 3, "(4,4) -> r3");
    // out-of-range cell -> -1 (caller must skip).
    CHECK(region_id(-1, rows, cols, block) == -1, "oob -> -1");
    CHECK(region_id(rows * cols, rows, cols, block) == -1, "oob hi -> -1");
}

// should_hold: HOLD iff the move CROSSES into a different region whose current
// occupancy is at/over the critical capacity. Intra-region moves are never
// metered; crit<=0 disables metering entirely.
static void test_should_hold() {
    const int rows = 8, cols = 8, block = 4;
    const int nreg = num_regions(rows, cols, block);  // 4
    std::vector<int> occ(nreg, 0);
    occ[3] = 5;  // region 3 (bottom-right) is crowded
    occ[1] = 1;  // region 1 lightly used

    const int crit = 4;
    const int from_r0 = rc(3, 3, cols);   // region 0
    const int into_r3 = rc(4, 4, cols);   // region 3 (crowded, occ=5 >= crit)
    const int into_r1 = rc(0, 4, cols);   // region 1 (occ=1 < crit)
    const int within_r0 = rc(0, 0, cols); // region 0 (same as from)

    // crossing into an over-capacity region -> HOLD.
    CHECK(should_hold(from_r0, into_r3, occ, rows, cols, block, crit),
          "cross into full region -> hold");
    // crossing into an under-capacity region -> allow.
    CHECK(!should_hold(from_r0, into_r1, occ, rows, cols, block, crit),
          "cross into open region -> allow");
    // intra-region move -> never metered (even if the region were full).
    CHECK(!should_hold(from_r0, within_r0, occ, rows, cols, block, crit),
          "intra-region move -> allow");
    // crit<=0 disables metering.
    CHECK(!should_hold(from_r0, into_r3, occ, rows, cols, block, 0),
          "crit=0 -> metering off");
    // exactly-at-crit holds (>= crit), one-below allows.
    occ[1] = crit;
    CHECK(should_hold(from_r0, into_r1, occ, rows, cols, block, crit),
          "occ==crit -> hold");
    occ[1] = crit - 1;
    CHECK(!should_hold(from_r0, into_r1, occ, rows, cols, block, crit),
          "occ==crit-1 -> allow");
    // out-of-range endpoints -> never hold (caller safety).
    CHECK(!should_hold(-1, into_r3, occ, rows, cols, block, crit),
          "oob from -> allow");
    CHECK(!should_hold(from_r0, -1, occ, rows, cols, block, crit),
          "oob to -> allow");
}

// GATE: LORR_METER three-state (env on/off wins, else per-map default).
static void test_gate(const char* arm) {
    if (std::strcmp(arm, "on") == 0) {
        CHECK(enabled(), "env on -> enabled");
    } else if (std::strcmp(arm, "off") == 0) {
        map_default() = true;
        CHECK(!enabled(), "env off overrides map default");
    } else {
        CHECK(!enabled(), "unset + default false -> disabled");
        map_default() = true;
        CHECK(enabled(), "unset + default true -> enabled");
        map_default() = false;
    }
}

int main(int argc, char** argv) {
    test_region_id();
    test_should_hold();
    test_gate(argc > 1 ? argv[1] : "unset");
    std::printf("meter: OK (%d checks, arm=%s)\n", g_checks,
                argc > 1 ? argv[1] : "unset");
    return 0;
}
