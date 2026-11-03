// Unit test for the static map_weights + weighted cost-to-go (the winners'
// congestion-baked-into-cost mechanism, cell-level + rotation correction).
// Verifies: (a) UNIFORM weights -> the cell cost-to-go (min over heading) equals
// the Manhattan distance, and a mis-faced heading only ADDS rotation; (b) the
// goal is free (dist 0); (c) every highway cell cost-to-go is >= the uniform one
// (weights >= 1) and STRICTLY greater somewhere; (d) walls are unreachable (-1).
//
//   g++ -std=c++17 -O2 -I src/dp_fork tests/weighted_dist_test.cpp
#include <cassert>
#include <cstdio>
#include <cstdlib>

#include "../src/dp_fork/map_weights.h"
#include "../src/dp_fork/weighted_dist.h"

using namespace DPFork::Lacam;

namespace {

// cell cost-to-go = min over the four arrival headings (rotation is free to pick).
int cellh(const WeightedDist& wd, int goal, int loc) {
    int best = -1;
    for (int o = 0; o < 4; ++o) {
        const int d = wd.dist(goal, loc, o);
        if (d >= 0 && (best < 0 || d < best)) best = d;
    }
    return best;
}

void test_uniform_parity() {
    Grid g = Grid::open(8, 8);
    WeightedDist wd(g, make_uniform_weights(g));
    const int goal = 27, gr = goal / 8, gc = goal % 8;
    for (int loc = 0; loc < g.cells(); ++loc) {
        const int manhattan = std::abs(loc / 8 - gr) + std::abs(loc % 8 - gc);
        assert(cellh(wd, goal, loc) == manhattan);          // best heading = cell dist
        for (int o = 0; o < 4; ++o)
            assert(wd.dist(goal, loc, o) >= manhattan);     // mis-faced only adds turns
    }
    assert(wd.dist(goal, goal, 0) == 0);  // goal is free
    std::printf("  uniform: cell cost-to-go == Manhattan, rotation adds, goal=0: OK\n");
}

void test_highway_penalty_bites() {
    Grid g = Grid::open(8, 8);
    WeightedDist raw(g, make_uniform_weights(g));
    WeightedDist hw(g, make_highway_weights(g, /*penalty=*/5));
    const int goal = 0;
    bool some_strictly_greater = false;
    for (int loc = 0; loc < g.cells(); ++loc) {
        const int rc = cellh(raw, goal, loc), hc = cellh(hw, goal, loc);
        assert(rc >= 0 && hc >= 0);   // open grid: all reachable
        assert(hc >= rc);             // weights >= 1 => never cheaper
        if (hc > rc) some_strictly_greater = true;
    }
    assert(some_strictly_greater);    // the highway penalty actually changes routing
    assert(hw.dist(goal, goal, 0) == 0);
    std::printf("  highway: cell cost-to-go >= uniform, strictly > somewhere: OK\n");
}

void test_wall_unreachable() {
    Grid g(3, 3);
    g.set_wall(1);
    g.set_wall(4);
    g.set_wall(7);  // seal the centre column
    WeightedDist wd(g, make_highway_weights(g, 5));
    const int goal = 0;
    assert(wd.dist(goal, 2, 0) < 0);     // right column: unreachable
    assert(wd.dist(goal, goal, 0) == 0);
    std::printf("  walled-off cell unreachable (-1), goal reachable: OK\n");
}

}  // namespace

int main() {
    test_uniform_parity();
    test_highway_penalty_bites();
    test_wall_unreachable();
    std::printf("weighted_dist (static map_weights cost-to-go): all OK\n");
    return 0;
}
