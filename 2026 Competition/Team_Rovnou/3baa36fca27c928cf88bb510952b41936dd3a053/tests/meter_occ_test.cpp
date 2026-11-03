// Unit test for DPFork::Meter::compute_region_occ — per-region agent occupancy,
// the missing INPUT to should_hold (junction inflow metering, LORR_METER).
//
// should_hold(from,to,region_occ,...) already decides the HOLD; this helper
// builds region_occ from the live agent positions each tick. Keeping it pure
// (no SharedEnv / RNG / clock) lets the executor wiring stay a thin call and
// keeps the whole admission decision unit-testable standalone.
//
// t-wada TDD: written FIRST — compute_region_occ does not exist in meter.h yet,
// so this file must FAIL TO COMPILE (RED) before the GREEN implementation.
// Compiled standalone by `make test-standalone`:
//   g++ -std=c++17 -O2 tests/meter_occ_test.cpp -o /tmp/meter_occ_test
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

// compute_region_occ: count agents per row-major block region from their cells.
// 8x8 / block 4 -> 2x2 = 4 regions (matches meter_test region layout).
static void test_compute_region_occ() {
    const int rows = 8, cols = 8, block = 4;
    const int nreg = num_regions(rows, cols, block);  // 4

    // 2 agents in region 0, 1 in region 3, plus one out-of-range (must skip).
    std::vector<int> pos = {rc(0, 0, cols), rc(3, 3, cols), rc(4, 4, cols), -1};
    std::vector<int> occ = compute_region_occ(pos, rows, cols, block);

    CHECK(static_cast<int>(occ.size()) == nreg, "occ size == num_regions");
    CHECK(occ[0] == 2, "region 0 counts both top-left agents");
    CHECK(occ[1] == 0, "region 1 empty");
    CHECK(occ[2] == 0, "region 2 empty");
    CHECK(occ[3] == 1, "region 3 counts the (4,4) agent");

    // out-of-range-high cell is skipped (caller safety, no crash).
    std::vector<int> pos2 = {rows * cols, rc(7, 7, cols)};
    std::vector<int> occ2 = compute_region_occ(pos2, rows, cols, block);
    CHECK(occ2[3] == 1, "oob-high skipped; only bottom-right counted");

    // sum of occupancy == number of in-range agents (invariant).
    int total = 0;
    for (int v : occ) total += v;
    CHECK(total == 3, "in-range agents summed across regions == 3");

    // empty input -> correctly-sized all-zero vector.
    std::vector<int> occ3 = compute_region_occ({}, rows, cols, block);
    CHECK(static_cast<int>(occ3.size()) == nreg && occ3[0] == 0,
          "empty positions -> zero occupancy, correct size");

    // degenerate grid -> empty vector, no crash (num_regions == 0).
    std::vector<int> occ4 = compute_region_occ({0, 1}, 0, 0, block);
    CHECK(occ4.empty(), "degenerate grid -> empty occupancy");
}

// compute_region_capacity: count FREE (non-obstacle) cells per region. This is
// the denominator for the hysteresis thresholds crit_hi/lo = ratio * capacity,
// so obstacle cells MUST be excluded (a wall-heavy region has a smaller real
// capacity). map[cell] != 0 means blocked (the env->map convention used by
// has_room_wall_signature in map_config.h).
static void test_compute_region_capacity() {
    const int rows = 8, cols = 8, block = 4;  // 4 regions, 16 cells each
    const int n = rows * cols;

    // all free -> every region capacity == 16.
    std::vector<int> all_free(n, 0);
    std::vector<int> cap = compute_region_capacity(all_free, rows, cols, block);
    CHECK(static_cast<int>(cap.size()) == num_regions(rows, cols, block),
          "capacity size == num_regions");
    CHECK(cap[0] == 16 && cap[1] == 16 && cap[2] == 16 && cap[3] == 16,
          "all-free -> capacity 16 per region");

    // block 3 cells inside region 0 -> its capacity drops to 13; others 16.
    std::vector<int> walled(n, 0);
    walled[rc(0, 0, cols)] = 1;
    walled[rc(0, 1, cols)] = 1;
    walled[rc(1, 0, cols)] = 1;
    std::vector<int> cap2 = compute_region_capacity(walled, rows, cols, block);
    CHECK(cap2[0] == 13, "region 0 capacity excludes 3 obstacles");
    CHECK(cap2[3] == 16, "region 3 capacity unaffected");

    // degenerate grid -> empty (no crash).
    std::vector<int> cap3 = compute_region_capacity({}, 0, 0, block);
    CHECK(cap3.empty(), "degenerate grid -> empty capacity");
}

int main() {
    test_compute_region_occ();
    test_compute_region_capacity();
    std::printf("meter_occ: OK (%d checks)\n", g_checks);
    return 0;
}
