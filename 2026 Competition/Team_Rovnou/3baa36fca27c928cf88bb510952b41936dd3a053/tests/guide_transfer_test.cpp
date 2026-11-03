// Unit test for the coordinate-free structural features that drive cross-map
// guidance transfer (src/dp_fork/guide_transfer.h).
// NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.5.
//
// The offline transfer (scripts/ggo/transfer.py) re-indexes the learned field
// by these features, so their correctness is the whole contract: a one-wide
// corridor cell must read width 1 and sit on a chokepoint; an open interior
// cell must read a large width and full degree; tile aggregation must report
// the right obstacle fraction. The features must also be deterministic.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "guide_transfer.h"

namespace G = DPFork::GuideTransfer;

// A plus/cross: a 3x3 with the four corners walled, so the centre is open
// (degree 4, width 3) and each arm is a one-wide chokepoint (degree 1, width 1).
static void test_cross_features() {
    const int rows = 3, cols = 3;
    std::vector<std::uint8_t> walk = {0, 1, 0, 1, 1, 1, 0, 1, 0};
    std::vector<G::CellFeatures> f = G::extract(rows, cols, walk);
    // centre = index 4
    assert(f[4].corridor_width == 3);
    assert(f[4].free_degree == 4);
    assert(f[4].choke_dist == 1);  // adjacent to the arm chokepoints
    // top arm = index 1
    assert(f[1].corridor_width == 1);
    assert(f[1].free_degree == 1);
    assert(f[1].choke_dist == 0);  // itself a chokepoint
    // a walled corner keeps the neutral defaults
    assert(f[0].corridor_width == 0 && f[0].free_degree == 0 &&
           f[0].choke_dist == -1);
    std::printf("  cross_features: OK\n");
}

// An open 5x5: the interior cell is wide-open (width 5, degree 4) and strictly
// inside the chokepoint frontier (choke_dist > 0).
static void test_open_interior() {
    const int rows = 5, cols = 5;
    std::vector<std::uint8_t> walk(rows * cols, 1);
    std::vector<G::CellFeatures> f = G::extract(rows, cols, walk);
    const int centre = 2 * cols + 2;  // (2,2)
    assert(f[centre].corridor_width == 5);
    assert(f[centre].free_degree == 4);
    assert(f[centre].choke_dist > 0);
    std::printf("  open_interior: OK\n");
}

// A horizontal 1x5 corridor: every cell has width 1 (vertical run = 1), and the
// two endpoints have degree 1 while the interior has degree 2 -- all are
// chokepoints, so every choke_dist is 0.
static void test_thin_corridor() {
    const int rows = 1, cols = 5;
    std::vector<std::uint8_t> walk(rows * cols, 1);
    std::vector<G::CellFeatures> f = G::extract(rows, cols, walk);
    for (int c = 0; c < cols; ++c) {
        assert(f[c].corridor_width == 1);
        assert(f[c].choke_dist == 0);
    }
    assert(f[0].free_degree == 1 && f[cols - 1].free_degree == 1);
    assert(f[2].free_degree == 2);
    std::printf("  thin_corridor: OK\n");
}

// Tile aggregation: a 4x4 map with the top-left 2x2 walled, split into 2x2
// tiles, must report obstacle_frac 1.0 for that tile and 0.0 for the rest.
static void test_tile_aggregation() {
    const int rows = 4, cols = 4;
    std::vector<std::uint8_t> walk(rows * cols, 1);
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 2; ++c) walk[r * cols + c] = 0;  // wall the TL block
    std::vector<G::TileFeature> tf = G::tile_features(rows, cols, walk, 2);
    assert(tf.size() == 4);
    assert(tf[0].obstacle_frac == 1.0 && tf[0].free_cells == 0);  // TL all walls
    assert(tf[1].obstacle_frac == 0.0 && tf[1].free_cells == 4);  // TR all free
    assert(tf[2].obstacle_frac == 0.0);                           // BL all free
    assert(tf[3].obstacle_frac == 0.0);                           // BR all free
    std::printf("  tile_aggregation: OK\n");
}

// Determinism: the same grid yields byte-identical features every call.
static void test_determinism() {
    const int rows = 6, cols = 7;
    std::vector<std::uint8_t> walk(rows * cols, 1);
    for (int i = 0; i < rows * cols; i += 3) walk[i] = 0;  // scatter some walls
    std::vector<G::CellFeatures> a = G::extract(rows, cols, walk);
    std::vector<G::CellFeatures> b = G::extract(rows, cols, walk);
    assert(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        assert(a[i].corridor_width == b[i].corridor_width);
        assert(a[i].free_degree == b[i].free_degree);
        assert(a[i].choke_dist == b[i].choke_dist);
    }
    std::printf("  determinism: OK\n");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "gates_off") == 0) {
        assert(!G::enabled());
        std::printf("  gates_off: OK\n");
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "gates_on") == 0) {
        assert(G::enabled());
        std::printf("  gates_on: OK\n");
        return 0;
    }
    test_cross_features();
    test_open_interior();
    test_thin_corridor();
    test_tile_aggregation();
    test_determinism();
    std::printf("guide_transfer: ALL OK\n");
    return 0;
}
