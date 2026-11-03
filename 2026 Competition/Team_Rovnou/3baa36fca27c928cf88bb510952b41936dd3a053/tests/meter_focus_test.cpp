// Unit test for focused junction-meter regions. NOVEL_ARCHITECTURE_PROPOSALS
// §3 says room congestion is measured at specific junction/corner cells, not
// coarse room doors; the meter must therefore support radius-limited regions
// around selected junction cells while keeping the existing block mode intact.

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

static void test_focused_region_ids_and_capacity() {
    const int rows = 7, cols = 7;
    const int center = rc(3, 3, cols);
    const int second = rc(1, 5, cols);
    const Regions regions = make_focus_regions(rows, cols, {center, second}, 1);

    CHECK(regions.count == 2, "one focused region per center");
    CHECK(region_id(regions, center) == 0, "center belongs to first focus");
    CHECK(region_id(regions, rc(3, 4, cols)) == 0, "manhattan radius cell in first focus");
    CHECK(region_id(regions, rc(2, 3, cols)) == 0, "vertical radius cell in first focus");
    CHECK(region_id(regions, rc(2, 4, cols)) == -1, "diagonal cell outside radius");
    CHECK(region_id(regions, second) == 1, "second center gets second region");
    CHECK(region_id(regions, rc(1, 4, cols)) == 1, "second focus radius cell");
    CHECK(region_id(regions, rc(6, 6, cols)) == -1, "non-junction background unmetered");

    std::vector<int> map(rows * cols, 0);
    map[rc(3, 4, cols)] = 1;  // obstacle inside first focus.
    const std::vector<int> cap = compute_region_capacity(map, regions);
    CHECK(cap.size() == 2u, "focused capacity vector sized by centers");
    CHECK(cap[0] == 4, "radius-1 cross has five cells minus one obstacle");
    CHECK(cap[1] == 5, "unblocked radius-1 cross has five cells");
}

static void test_focused_hold_only_targets_selected_junctions() {
    const int rows = 7, cols = 7;
    const int center = rc(3, 3, cols);
    const Regions regions = make_focus_regions(rows, cols, {center}, 1);

    std::vector<int> occ = compute_region_occ(
        {center, rc(3, 4, cols), rc(2, 3, cols)}, regions);
    CHECK(occ.size() == 1u && occ[0] == 3, "only focused cells count occupancy");

    const int from_outside = rc(3, 1, cols);
    CHECK(should_hold(from_outside, center, occ, regions, 3),
          "entry into overfull focused junction is held");
    CHECK(!should_hold(from_outside, rc(6, 6, cols), occ, regions, 3),
          "entry into background stays unmetered");
    CHECK(!should_hold(center, rc(3, 4, cols), occ, regions, 3),
          "intra-focus move is not metered");
    CHECK(!should_hold(center, from_outside, occ, regions, 3),
          "exit from focus is not metered");
}

static void test_block_region_compatibility() {
    const Regions block_regions = make_block_regions(8, 8, 4);
    CHECK(block_regions.count == 4, "block mode still has four regions");
    CHECK(region_id(block_regions, rc(7, 7, 8)) == 3, "block region id preserved");
    const std::vector<int> occ =
        compute_region_occ({rc(0, 0, 8), rc(4, 4, 8)}, block_regions);
    CHECK(occ.size() == 4u && occ[0] == 1 && occ[3] == 1,
          "block occupancy compatibility");
}

int main() {
    test_focused_region_ids_and_capacity();
    test_focused_hold_only_targets_selected_junctions();
    test_block_region_compatibility();
    std::printf("meter_focus: OK (%d checks)\n", g_checks);
    return 0;
}
