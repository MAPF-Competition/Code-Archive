// rovnou slow-layer test: the coarse region graph must mirror REAL grid
// connectivity, and occupancy must be a density.
//
// WHY: the first implementation walked tile neighbours with only a bounds check,
// so two tiles separated by a solid wall were treated as adjacent. The region
// potential was then computed on a fictitious graph -- it priced routes that do
// not exist, and all-wall tiles became zero-occupancy highways. On orz (1.9%
// obstacles but a funnel formed by GLOBAL topology) that is exactly the
// structure being ignored.
//
// Occupancy must also be normalised by a region's walkable cell count: 20 agents
// in a mostly-walled tile are far more congested than 20 in an open tile, and
// only a density makes lambda's scale map-independent.
#include <cassert>
#include <cmath>
#include <vector>

#include "../core/grid.h"
#include "../slow/region_price.h"

using namespace rovnou;

static bool near(float a, float b) { return std::fabs(a - b) < 1e-4F; }

// 8x8, tile=4 -> 2x2 regions: r0 top-left, r1 top-right, r2 bottom-left,
// r3 bottom-right. The r0|r1 boundary (between col 3 and col 4, rows 0-3) is
// solid wall, so r0 reaches r1 only the long way round: r0 -> r2 -> r3 -> r1.
static Grid detour_grid() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 8\nwidth 8\nmap\n"
        "...@....\n"
        "...@....\n"
        "...@....\n"
        "...@....\n"
        "........\n"
        "........\n"
        "........\n"
        "........\n",
        g));
    return g;
}

void region_graph_respects_walls() {
    const Grid g = detour_grid();
    RegionPrice rp;
    rp.build(g, /*tile=*/4);
    assert(rp.region_count() == 4);
    assert(rp.region_of(g.at(0, 0)) == 0);
    assert(rp.region_of(g.at(0, 7)) == 1);
    assert(rp.region_of(g.at(7, 0)) == 2);
    assert(rp.region_of(g.at(7, 7)) == 3);

    // r0 and r1 are tile-adjacent but NOT grid-connected across that boundary.
    assert(!rp.region_edge(0, /*dir=*/0));  // r0 --E--> r1 must not exist
    assert(!rp.region_edge(1, /*dir=*/2));  // r1 --W--> r0 must not exist
    // The detour edges do exist.
    assert(rp.region_edge(0, 1));  // r0 --S--> r2
    assert(rp.region_edge(2, 0));  // r2 --E--> r3
    assert(rp.region_edge(3, 3));  // r3 --N--> r1

    // Unpriced region hops r0 -> r1 must be 3 (the detour), not 1.
    assert(rp.region_hops(g.at(0, 0), g.at(0, 7)) == 3);
}

// A fully-walled tile is not a free highway: it carries no walkable cells and
// must be unreachable in the region graph.
void all_wall_region_is_not_traversable() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 4\nwidth 8\nmap\n"
        "..@@@@..\n"
        "..@@@@..\n"
        "..@@@@..\n"
        "..@@@@..\n",
        g));
    RegionPrice rp;
    rp.build(g, /*tile=*/2);  // 2 rows x 4 cols of regions
    // Region column 1 and 2 (cols 2-5) are entirely wall.
    const int mid = rp.region_of(g.at(0, 3));
    assert(rp.region_walkable(mid) == 0);
    // Left and right halves are disconnected -> no finite hop count.
    assert(rp.region_hops(g.at(0, 0), g.at(0, 7)) < 0);
}

// Occupancy prices as a DENSITY (agents / walkable cells of the region), so the
// same head-count in a cramped tile costs more than in an open one.
void occupancy_is_a_density() {
    // Row of 3 tiles (tile=2, 2x6). Middle tile has 2 walkable cells (2 walls);
    // the others have 4. Same 2 agents => middle density 1.0, others 0.5.
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 2\nwidth 6\nmap\n"
        "..@...\n"
        "..@...\n",
        g));
    RegionPrice rp;
    rp.build(g, 2);
    assert(rp.region_walkable(rp.region_of(g.at(0, 0))) == 4);
    assert(rp.region_walkable(rp.region_of(g.at(0, 3))) == 2);  // col 2 walled

    std::vector<Cell> loc = {g.at(0, 3), g.at(1, 3)};  // both in middle tile
    std::vector<char> act(2, 1);
    rp.observe(loc, loc, act, /*alpha=*/1.0F);
    rp.begin_cycle();
    // density(middle) = 2/2 = 1.0 -> crossing it costs lambda*1.0 extra.
    assert(near(rp.region_density(rp.region_of(g.at(0, 3))), 1.0F));
    assert(near(rp.region_density(rp.region_of(g.at(0, 0))), 0.0F));
}

// lambda = 0 must be an exact no-op: the excess is 0 everywhere, so a priced
// heuristic reports byte-identical distances to an unpriced one.
void zero_lambda_is_identity() {
    const Grid g = detour_grid();
    RegionPrice rp;
    rp.build(g, 4);
    std::vector<Cell> loc = {g.at(0, 0), g.at(0, 1), g.at(5, 5)};
    std::vector<char> act(3, 1);
    rp.observe(loc, loc, act, 1.0F);
    rp.begin_cycle();
    for (int c = 0; c < g.cells(); ++c) {
        if (!g.walkable(c)) continue;
        assert(near(rp.potential(c, g.at(7, 7), 0.0F, 0.0F), 0.0F));
    }
}

int main() {
    region_graph_respects_walls();
    all_wall_region_is_not_traversable();
    occupancy_is_a_density();
    zero_lambda_is_identity();
    return 0;
}
