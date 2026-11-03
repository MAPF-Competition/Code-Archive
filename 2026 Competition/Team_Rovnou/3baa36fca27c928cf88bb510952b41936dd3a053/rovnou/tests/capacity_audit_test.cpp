// rovnou telemetry test: the Capacity Audit finds 1-wide chokes and buckets
// stuck agents into choke / endpoint / dispersed.
#include <cassert>
#include <cmath>
#include <vector>

#include "../core/grid.h"
#include "../telemetry/capacity_audit.h"

using namespace rovnou;

static bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

int main() {
    // Two open rooms joined by a single door (2,2) -- the only 1-wide choke.
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 5\nwidth 5\nmap\n"
        ".....\n.....\n@@.@@\n.....\n.....\n",
        g));

    CapacityAudit audit;
    audit.build_chokes(g);
    {
        const CapacityAudit::Summary s = audit.summarize();
        assert(s.choke_count == 1);
    }

    // Three stuck agents (prev == cur): on the choke, queued at own goal, and
    // stranded in the open.
    std::vector<Cell> loc = {g.at(2, 2), g.at(0, 0), g.at(0, 4)};
    std::vector<Cell> goal = {g.at(2, 2), g.at(0, 1), g.at(4, 0)};
    std::vector<char> active = {1, 1, 1};
    audit.observe(g, loc, loc, goal, active);

    const CapacityAudit::Summary s = audit.summarize();
    assert(near(s.stuck_frac, 1.0));            // all active agents stuck
    assert(near(s.choke_frac, 1.0 / 3.0));      // agent on the door
    assert(near(s.endpoint_frac, 1.0 / 3.0));   // agent 1 cell from its goal
    assert(near(s.dispersed_frac, 1.0 / 3.0));  // agent far from goal, no choke

    // A MOVING agent (prev != cur) is not stuck.
    {
        CapacityAudit a2;
        a2.build_chokes(g);
        std::vector<Cell> prev = {g.at(0, 0)};
        std::vector<Cell> cur = {g.at(0, 1)};
        std::vector<Cell> gl = {g.at(0, 4)};
        std::vector<char> ac = {1};
        a2.observe(g, prev, cur, gl, ac);
        assert(near(a2.summarize().stuck_frac, 0.0));
    }

    // Open map: no chokes.
    {
        Grid open;
        assert(Grid::parse(
            "type octile\nheight 4\nwidth 4\nmap\n....\n....\n....\n....\n",
            open));
        CapacityAudit a3;
        a3.build_chokes(open);
        assert(a3.summarize().choke_count == 0);
    }

    // Structural dispatch classifier.
    {
        // Dense corridor map: three 1-wide horizontal corridors -> every
        // walkable cell is a choke -> dense -> lanes.
        Grid dense;
        assert(Grid::parse(
            "type octile\nheight 5\nwidth 5\nmap\n"
            ".....\n@@@@@\n.....\n@@@@@\n.....\n",
            dense));
        const CapacityAudit::MapProfile pd = CapacityAudit::classify(dense);
        assert(pd.choke_density > 0.5f);
        assert(pd.dense);
        assert(!pd.small_open);  // dense never routes to flow

        // The door map above is open (1 choke of 21 walkable) -> flow, not lanes.
        const CapacityAudit::MapProfile po = CapacityAudit::classify(g);
        assert(po.choke_density < 0.15f);
        assert(!po.dense);
        assert(po.small_open);  // open AND small -> flow

        // Size guard: an open map bigger than the flow cell cap is NOT small_open
        // (the per-cycle congestion Dijkstra would time out).
        const CapacityAudit::MapProfile pbig =
            CapacityAudit::classify(g, 0.15f, /*flow_cell_cap=*/4);
        assert(!pbig.small_open);
    }

    return 0;
}
