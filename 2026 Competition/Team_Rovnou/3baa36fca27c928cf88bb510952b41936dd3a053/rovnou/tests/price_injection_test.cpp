// rovnou fast-layer test: the congestion-price INJECTION invariants.
//
// These pin the parity check that caught a real defect: with lambda = 0 the
// price is identically zero, so it must not change a single action. The first
// diagnostic scored the unpriced candidate as a raw distance while the priced
// one carried the kDistW weight and the rotation tie-break, so it reported
// thousands of "price changed the action" on a run where the price was 0 -- it
// was measuring rotation, not price.
#include <cassert>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"
#include "../slow/region_price.h"

using namespace rovnou;

namespace {

Grid corridor() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 4\nwidth 16\nmap\n"
        "................\n"
        "................\n"
        "................\n"
        "................\n",
        g));
    return g;
}

// Agents packed on the left, all heading right: a congested fleet.
struct Fleet {
    std::vector<Cell> pos, goal;
    std::vector<std::int8_t> ori;
    std::vector<char> active;
};

Fleet packed_fleet(const Grid& g) {
    Fleet f;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            f.pos.push_back(g.at(r, c));
            f.goal.push_back(g.at(r, 15));
            f.ori.push_back(0);  // facing East
            f.active.push_back(1);
        }
    }
    return f;
}

LivePibt::Plan run(const Grid& g, GoalHeuristic& h, const Fleet& f) {
    return LivePibt::plan(g, h, f.pos, f.ori, f.goal, f.active, /*steps=*/1,
                          /*work_limit=*/1 << 20);
}

// lambda = 0 => the price is identically zero => it changes nothing. This is the
// parity invariant: any nonzero counter here is an injection bug, not a
// congestion finding.
void zero_lambda_changes_no_action() {
    const Grid g = corridor();
    Fleet f = packed_fleet(g);
    RegionPrice rp;
    rp.build(g, /*tile=*/4);
    rp.observe(f.pos, f.pos, f.active, /*alpha=*/1.0F);
    rp.begin_cycle();

    GoalHeuristic h(g);
    h.set_region_price(&rp, /*lambda_region=*/0.0F, /*lambda_contra=*/0.0F);
    const LivePibt::Plan p = run(g, h, f);

    assert(p.price_decisions == static_cast<int>(f.pos.size()));
    assert(p.price_changed_action == 0);
    assert(p.price_changed_to_wait == 0);
}

// With no agents observed there is no congestion, so even a large lambda must be
// inert: the excess is zero everywhere.
void no_congestion_means_no_price() {
    const Grid g = corridor();
    Fleet f = packed_fleet(g);
    RegionPrice rp;
    rp.build(g, 4);
    rp.begin_cycle();  // never observed -> occupancy is 0

    GoalHeuristic h(g);
    h.set_region_price(&rp, /*lambda_region=*/99.0F, /*lambda_contra=*/99.0F);
    const LivePibt::Plan p = run(g, h, f);
    assert(p.price_changed_action == 0);
    assert(p.price_changed_to_wait == 0);
}

// A priced heuristic must still agree with an unpriced one on PROGRESS: the
// price is never allowed to make distance_base disagree with distance about
// which cells exist / are reachable.
void distance_base_is_price_free() {
    const Grid g = corridor();
    const Cell goal = g.at(0, 15);  // region 3 (tile=4 -> 4 regions of 4x4)
    // Congestion must sit in a region the route PASSES THROUGH. An edge prices
    // the density of the region it ENTERS, so a to-go potential never charges an
    // agent for the region it already occupies. Saturate region 2 (cols 8-11).
    std::vector<Cell> jam;
    std::vector<char> jam_active;
    for (int r = 0; r < 4; ++r)
        for (int c = 8; c < 12; ++c) { jam.push_back(g.at(r, c)); jam_active.push_back(1); }
    RegionPrice rp;
    rp.build(g, 4);
    rp.observe(jam, jam, jam_active, /*alpha=*/1.0F);
    assert(rp.region_density(2) > 0.99F);
    rp.begin_cycle();

    GoalHeuristic priced(g), plain(g);
    priced.set_region_price(&rp, 8.0F, 0.0F);
    for (int c = 0; c < g.cells(); ++c) {
        assert(priced.distance_base(c, goal) == plain.distance(c, goal));
    }
    // Guard against a vacuous test: a cell BEHIND the jam must actually pay.
    assert(priced.distance(g.at(0, 0), goal) >
           priced.distance_base(g.at(0, 0), goal));
    // And a cell already past the jam pays nothing.
    assert(priced.distance(g.at(0, 13), goal) ==
           priced.distance_base(g.at(0, 13), goal));
}

}  // namespace

int main() {
    zero_lambda_changes_no_action();
    no_congestion_means_no_price();
    distance_base_is_price_free();
    return 0;
}
