// Differential parity: atlas::box_motion vs the REAL simulator primitives.
//
// oracle.h textually includes src/ActionModel.cpp, so the anonymous-namespace
// swept-box helpers (moving_boxes_collide, make_swept_rect,
// motion_hits_hard_obstacle, motion_swept_bounds_valid, BoxMotion) are visible
// at global scope here. This test feeds the SAME float bit patterns to the
// oracle and to atlas's mirror and asserts identical verdicts. The whole ATLAS
// architecture rests on the touching boundary (edge-adjacent boxes, relative
// velocity zero), so a single differing rounding must fail loudly.
//
// AGENT SIZE. The provided instances use agent_size 1.0, but the official
// ActionModelWithRotate accepts any positive value and our mirror carries the
// same raw float into the swept-box math. A size-dependent rounding bug in
// intersect_open_linear_interval (teps = eps/|dv|) or in the make_swept_rect
// +size extents would be a real algorithmic defect, so the sweeps below run the
// SAME differential over a range of sizes rather than pinning 1.0. Within-cell
// sizes {0.25,0.5,0.75,1.0} keep placements legal on a real-shaped walled grid;
// the larger sizes {1.25,2.0} run only on an obstacle-free synthetic grid big
// enough that a legal box stays in bounds -- there the point is that Atlas and
// the oracle AGREE even where a full step()'s sanity_check_states would later
// throw, because the primitive itself is size-parametric and must stay faithful.
//
// The comparison counts are asserted against what each sweep is intended to
// cover, PER SIZE, and printed per size: a zero-iteration loop is the classic
// way a differential test passes while testing nothing, and an all-skip on one
// size would be just as silent.
#include <cassert>
#include <cstdio>
#include <vector>

#include "oracle.h"                // real primitives (global anonymous namespace)
#include "../../geom/box_motion.h"    // atlas mirror under test

using namespace atlas_test;

namespace {

long g_mbc_comparisons = 0;   // moving_boxes_collide comparisons performed
long g_mbc_true = 0;          // ... of which the oracle reported a collision
long g_mbc_false = 0;         // ... of which the oracle reported no collision

// Within-cell sizes keep every start placement legal on a real-shaped grid.
const float kStdSizes[4] = {0.25f, 0.5f, 0.75f, 1.0f};
// Larger-than-a-cell sizes: obstacle-free synthetic grid only.
const float kBigSizes[2] = {1.25f, 2.0f};

// Feed identical floats to both implementations of moving_boxes_collide.
// The oracle BoxMotion and atlas::BoxMotion are distinct types; we build each
// from the same primitive floats so the inputs are byte-for-byte equal.
void compare_collide(float ax0, float ay0, float ax1, float ay1,
                     float bx0, float by0, float bx1, float by1, float size) {
    const BoxMotion oa{ax0, ay0, ax1, ay1, size};
    const BoxMotion ob{bx0, by0, bx1, by1, size};
    const atlas::BoxMotion aa{ax0, ay0, ax1, ay1, size};
    const atlas::BoxMotion ab{bx0, by0, bx1, by1, size};

    const bool want = moving_boxes_collide(oa, ob);
    const bool got = atlas::moving_boxes_collide(aa, ab);
    assert(want == got);

    ++g_mbc_comparisons;
    if (want) ++g_mbc_true; else ++g_mbc_false;
}

// (a) Exhaustive lattice sweep. Every combination of both boxes' start cells
// and per-axis deltas, at box side length `size`. moving_boxes_collide takes no
// grid, so this pure primitive sweep is valid at every size.
void sweep_exhaustive_lattice(float size) {
    const float starts[9] = {-2.0f, -1.5f, -1.0f, -0.5f, 0.0f,
                             0.5f,  1.0f,  1.5f,  2.0f};
    const float deltas[5] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};

    const long before = g_mbc_comparisons;
    for (float ax0 : starts)
        for (float ay0 : starts)
            for (float adx : deltas)
                for (float ady : deltas)
                    for (float bx0 : starts)
                        for (float by0 : starts)
                            for (float bdx : deltas)
                                for (float bdy : deltas)
                                    compare_collide(ax0, ay0, ax0 + adx,
                                                    ay0 + ady, bx0, by0,
                                                    bx0 + bdx, by0 + bdy, size);

    // 9*9*5*5 motions per box, squared for the pair.
    const long expected = 2025L * 2025L;
    assert(g_mbc_comparisons - before == expected);
}

// (b) The fractional mid-action offsets a real run produces: frac = k/d, exactly
// as get_real_locations computes (static_cast<float>(count)/maxCount). Duplicates
// across d (0/1==0/2, 1/2==2/4, ...) are kept deliberately: they exercise the
// distinct float bit patterns a live counter yields. Two boxes of side `size` in
// one row, one cell apart, in four leader/follower motion combinations --
// including the zero-relative-velocity train case the architecture rests on.
void sweep_fractional_midaction(float size) {
    std::vector<float> offs;
    for (int d = 1; d <= 10; ++d)
        for (int k = 0; k < d; ++k)
            offs.push_back(static_cast<float>(k) / static_cast<float>(d));
    assert(offs.size() == 55);  // sum_{d=1..10} d

    // (a moves east one cell?, b moves east one cell?) for each of 4 combos.
    const float amove[4] = {1.0f, 0.0f, 1.0f, 0.0f};
    const float bmove[4] = {0.0f, 1.0f, 1.0f, 0.0f};

    const long before = g_mbc_comparisons;
    for (float fa : offs)
        for (float fb : offs)
            for (int v = 0; v < 4; ++v) {
                const float ax0 = 0.0f + fa;
                const float bx0 = 1.0f + fb;
                compare_collide(ax0, 0.0f, ax0 + amove[v], 0.0f,
                                bx0, 0.0f, bx0 + bmove[v], 0.0f, size);
            }

    const long expected = 55L * 55L * 4L;
    assert(g_mbc_comparisons - before == expected);
}

// (c) Obstacle and boundary rejection on a small walled map, at within-cell
// `size`. Parity of motion_hits_hard_obstacle (against the framework Grid) and
// motion_swept_bounds_valid, swept over starts that straddle the map edges and
// the interior wall. Both verdicts must occur at each size or "parity" is empty.
void sweep_obstacle_and_bounds(float size) {
    // 5x5, single interior wall at (row 2, col 2) == loc 12.
    Grid g = make_grid(".....\n.....\n..@..\n.....\n.....\n", 5, 5,
                       "/tmp/atlas_geom_parity.map");
    assert(g.map[12] == 1);  // pin the wall the oracle sees
    const atlas::GridView view{g.rows, g.cols, &g.map};

    const float starts[11] = {-0.5f, 0.0f, 0.5f, 1.0f, 1.5f, 2.0f,
                              2.5f,  3.0f, 3.5f, 4.0f, 4.5f};
    const float deltas[3] = {-1.0f, 0.0f, 1.0f};

    long obstacle_cmp = 0, obstacle_true = 0, obstacle_false = 0;
    long bounds_cmp = 0, bounds_true = 0, bounds_false = 0;

    for (float x0 : starts)
        for (float y0 : starts)
            for (float dx : deltas)
                for (float dy : deltas) {
                    const BoxMotion mo{x0, y0, x0 + dx, y0 + dy, size};
                    const atlas::BoxMotion ma{x0, y0, x0 + dx, y0 + dy, size};

                    const bool want_obs =
                        motion_hits_hard_obstacle(mo, g, g.rows, g.cols);
                    const bool got_obs =
                        atlas::motion_hits_hard_obstacle(ma, view);
                    assert(want_obs == got_obs);
                    ++obstacle_cmp;
                    if (want_obs) ++obstacle_true; else ++obstacle_false;

                    const bool want_b =
                        motion_swept_bounds_valid(mo, g.rows, g.cols);
                    const bool got_b =
                        atlas::motion_swept_bounds_valid(ma, g.rows, g.cols);
                    assert(want_b == got_b);
                    ++bounds_cmp;
                    if (want_b) ++bounds_true; else ++bounds_false;
                }

    const long expected = 11L * 11L * 3L * 3L;  // 1089
    assert(obstacle_cmp == expected);
    assert(bounds_cmp == expected);

    // Guard against a trivially-agreeing sweep: both verdicts must actually
    // occur, or "parity" would mean nothing here.
    assert(obstacle_true > 0 && obstacle_false > 0);
    assert(bounds_true > 0 && bounds_false > 0);
}

// (d) Larger-than-a-cell boxes on an obstacle-free synthetic grid big enough
// that a legal box stays in bounds. The official model accepts any positive
// agent_size; Atlas must AGREE at these sizes across all three primitives even
// though a later step() over the resulting overlaps could have sanity_check
// throw. Grid is wall-free, so motion_hits_hard_obstacle is vacuously false on
// both sides (agreement is asserted); collide and bounds carry both outcomes.
void sweep_large_size_synthetic(float size) {
    const int rows = 16, cols = 16;
    std::string body;
    for (int r = 0; r < rows; ++r) body += std::string(cols, '.') + "\n";
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_geom_parity_big.map");
    const atlas::GridView view{g.rows, g.cols, &g.map};

    // Collide lattice: two large boxes, starts spanning near (overlap) and far
    // (clear), small per-axis deltas so both outcomes occur at each big size.
    const float starts[6] = {0.0f, 1.0f, 2.0f, 4.0f, 6.0f, 8.0f};
    const float deltas[3] = {-1.0f, 0.0f, 1.0f};
    const long collide_before = g_mbc_comparisons;
    const long true_before = g_mbc_true;
    const long false_before = g_mbc_false;
    for (float ax0 : starts)
        for (float adx : deltas)
            for (float bx0 : starts)
                for (float bdx : deltas)
                    compare_collide(ax0, 0.0f, ax0 + adx, 0.0f,
                                    bx0, 0.0f, bx0 + bdx, 0.0f, size);
    const long kBigCollidePer = 6L * 3L * 6L * 3L;  // 324
    assert(g_mbc_comparisons - collide_before == kBigCollidePer);
    // Both collide outcomes must occur for the big sizes too.
    assert(g_mbc_true - true_before > 0);
    assert(g_mbc_false - false_before > 0);

    // Bounds + obstacle agreement. Starts include placements whose size-`size`
    // box pokes past the east/south edge (bounds invalid) and interior ones
    // (bounds valid); the grid is wall-free so the obstacle verdict is always
    // false and must agree.
    const float bstarts[9] = {-0.5f, 0.0f, 2.0f, 5.0f, 10.0f,
                              12.0f, 13.0f, 14.0f, 15.0f};
    const float bdeltas[3] = {-1.0f, 0.0f, 1.0f};
    long bounds_cmp = 0, bounds_true = 0, bounds_false = 0;
    long obstacle_cmp = 0, obstacle_true = 0, obstacle_false = 0;
    for (float x0 : bstarts)
        for (float y0 : bstarts)
            for (float dx : bdeltas)
                for (float dy : bdeltas) {
                    const BoxMotion mo{x0, y0, x0 + dx, y0 + dy, size};
                    const atlas::BoxMotion ma{x0, y0, x0 + dx, y0 + dy, size};

                    const bool want_b =
                        motion_swept_bounds_valid(mo, g.rows, g.cols);
                    const bool got_b =
                        atlas::motion_swept_bounds_valid(ma, g.rows, g.cols);
                    assert(want_b == got_b);
                    ++bounds_cmp;
                    if (want_b) ++bounds_true; else ++bounds_false;

                    const bool want_obs =
                        motion_hits_hard_obstacle(mo, g, g.rows, g.cols);
                    const bool got_obs =
                        atlas::motion_hits_hard_obstacle(ma, view);
                    assert(want_obs == got_obs);
                    ++obstacle_cmp;
                    if (want_obs) ++obstacle_true; else ++obstacle_false;
                }
    const long expected = 9L * 9L * 3L * 3L;  // 729
    assert(bounds_cmp == expected);
    assert(obstacle_cmp == expected);
    // The synthetic grid is obstacle-free: the obstacle verdict is uniformly
    // false and both sides must agree; bounds carries both outcomes.
    assert(obstacle_true == 0 && obstacle_false == expected);
    assert(bounds_true > 0 && bounds_false > 0);
}

}  // namespace

int main() {
    // Within-cell sizes: the full primitive + walled-grid differential.
    for (float size : kStdSizes) {
        const long before = g_mbc_comparisons;
        sweep_exhaustive_lattice(size);
        sweep_fractional_midaction(size);
        sweep_obstacle_and_bounds(size);
        std::printf("geom_parity size=%.2f: %ld collide comparisons\n", size,
                    g_mbc_comparisons - before);
    }
    // Larger-than-a-cell sizes: obstacle-free synthetic grid only.
    for (float size : kBigSizes) {
        const long before = g_mbc_comparisons;
        sweep_large_size_synthetic(size);
        std::printf("geom_parity size=%.2f (synthetic): %ld collide comparisons\n",
                    size, g_mbc_comparisons - before);
    }

    // The collide sweeps must have exercised the intended count. Per-size deltas
    // are asserted inside each sweep; this pins the grand total so a dropped
    // size loop cannot pass silently.
    const long kStdCollidePer = 2025L * 2025L + 55L * 55L * 4L;  // 4112725
    const long kBigCollidePer = 6L * 3L * 6L * 3L;               // 324
    assert(g_mbc_comparisons == 4L * kStdCollidePer + 2L * kBigCollidePer);
    // And both outcomes occurred across the whole run.
    assert(g_mbc_true > 0 && g_mbc_false > 0);

    std::printf("geom_parity: %ld collide comparisons (%ld hit / %ld miss), "
                "all match across sizes {0.25,0.5,0.75,1.0,1.25,2.0}\n",
                g_mbc_comparisons, g_mbc_true, g_mbc_false);
    return 0;
}
