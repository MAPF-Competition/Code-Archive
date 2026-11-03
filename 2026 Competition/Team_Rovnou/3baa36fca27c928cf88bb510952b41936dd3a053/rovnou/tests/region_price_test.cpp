// rovnou slow-layer test: coarse-region congestion potential. On a strip of
// regions, a congested middle region raises the routing potential of cells
// behind it (steering whole routes around congestion on the tile graph).
#include <cassert>
#include <cmath>
#include <vector>

#include "../core/grid.h"
#include "../slow/region_price.h"

using namespace rovnou;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-4F; }

int main() {
    // 2x10 open grid, tile=2 -> a 1x5 strip of regions (0..4).
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 2\nwidth 10\nmap\n..........\n..........\n", g));
    RegionPrice rp;
    rp.build(g, /*tile=*/2);
    assert(rp.region_count() == 5);
    assert(rp.region_of(g.at(0, 0)) == 0);
    assert(rp.region_of(g.at(0, 9)) == 4);
    assert(rp.region_of(g.at(1, 4)) == 2);  // row 1, col 4 -> region 2

    // No congestion: EXCESS (priced-unpriced) is 0 everywhere (a clean route is
    // never perturbed by the price).
    {
        RegionPrice fresh;
        fresh.build(g, 2);
        const float p = fresh.potential(g.at(0, 0), g.at(0, 9), 1.0F, 0.0F);
        assert(near(p, 0.0F));
    }

    // Saturate the middle region (region 2): 4 agents in its 4 walkable cells,
    // so its occupancy DENSITY is 1.0. Crossing it then costs lambda extra, and
    // the EXCESS of region 0 toward region 4 rises by exactly that.
    {
        std::vector<Cell> loc = {g.at(0, 4), g.at(0, 5), g.at(1, 4), g.at(1, 5)};
        std::vector<char> active(4, 1);
        rp.observe(loc, loc, active, /*alpha=*/1.0F);  // density[region2] = 1.0
        assert(near(rp.region_density(2), 1.0F));
        rp.begin_cycle();
        const float p = rp.potential(g.at(0, 0), g.at(0, 9), 1.0F, 0.0F);
        // priced r0->r4 = 5 (entering r2 costs 1+1.0); unpriced = 4; excess = 1.
        assert(near(p, 1.0F));
        // a cell already past the congestion (region 3) has no excess.
        assert(near(rp.potential(g.at(0, 7), g.at(0, 9), 1.0F, 0.0F), 0.0F));
    }

    // Determinism.
    {
        RegionPrice a, b;
        a.build(g, 2);
        b.build(g, 2);
        std::vector<Cell> loc = {g.at(0, 4)};
        std::vector<char> ac(1, 1);
        a.observe(loc, loc, ac, 0.5F);
        b.observe(loc, loc, ac, 0.5F);
        a.begin_cycle();
        b.begin_cycle();
        assert(near(a.potential(g.at(0, 0), g.at(0, 9), 1.0F, 0.0F),
                    b.potential(g.at(0, 0), g.at(0, 9), 1.0F, 0.0F)));
    }

    return 0;
}
