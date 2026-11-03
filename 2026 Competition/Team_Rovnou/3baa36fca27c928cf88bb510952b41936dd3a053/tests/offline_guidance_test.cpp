// TDD for make_offline_weights (src/dp_fork/offline_guidance.h) -- the
// DATA-DRIVEN DIRECTED offline guidance field (the FUNDAMENTAL lever:
// demand-shaped one-way counter-lanes, the proven directed-static-guidance
// class, NOT the refuted undirected occupancy magnitude). Test-first (t-wada):
// pins the three properties the wiring relies on BEFORE it is injected into the
// guide-path A*. Standalone, framework-light:
//   g++ -std=c++17 -O2 -I src tests/offline_guidance_test.cpp -o /tmp/og && /tmp/og
#include <cassert>
#include <cstdio>

#include "../src/dp_fork/offline_guidance.h"

using DPFork::Lacam::Grid;
using DPFork::Lacam::MapWeights;
using DPFork::Lacam::make_offline_weights;

// A 12x12 grid with a central 4x4 obstacle block: shortest paths must route
// AROUND it through the perimeter, producing genuinely directional edge usage
// (a realistic stand-in for a map with corridors).
static Grid make_ring(int n = 12) {
    Grid g(n, n);
    for (int r = 4; r < 8; ++r)
        for (int c = 4; c < 8; ++c)
            g.set_wall(r * n + c);
    return g;
}

int main() {
    const Grid g = make_ring();
    const int penalty = 5;

    // (1) DETERMINISM: a fixed-seed field is byte-identical across builds -- the
    //     prerequisite for trusting any A/B against a frozen baseline.
    const MapWeights a = make_offline_weights(g, 2000, penalty);
    const MapWeights b = make_offline_weights(g, 2000, penalty);
    const MapWeights c = make_offline_weights(g, 2000, penalty);
    assert(a.move_w == b.move_w && b.move_w == c.move_w);
    assert(a.active());
    assert(static_cast<int>(a.move_w.size()) == g.cells() * 4);

    // (2) HOT: the field actually penalises some counter-lanes (move cost ==
    //     penalty somewhere); an all-ones field would be inert.
    int hot = 0, maxw = 0;
    for (int cell = 0; cell < g.cells(); ++cell)
        for (int d = 0; d < 4; ++d) {
            const int w = a.move(cell, d);
            if (w > 1) ++hot;
            if (w > maxw) maxw = w;
        }
    assert(hot > 0);
    assert(maxw == penalty);  // counter-lane cost is exactly the penalty

    // (3) DIRECTED: some cell costs differ between a heading and its opposite --
    //     the defining property vs an UNDIRECTED magnitude field (the refuted
    //     LORR_OCC). This is why it can act like the +90% lanes, not like occ.
    int directed = 0;
    for (int cell = 0; cell < g.cells(); ++cell)
        for (int d = 0; d < 4; ++d)
            if (a.move(cell, d) != a.move(cell, (d + 2) & 3)) ++directed;
    assert(directed > 0);

    std::printf("offline_guidance_test: PASS  hot=%d max=%d directed=%d\n",
                hot, maxw, directed);
    return 0;
}
