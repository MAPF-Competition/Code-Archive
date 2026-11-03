// rovnou mid-layer test (P3/M2): capacity-respecting region flow CONSERVES and
// never exceeds portal width. Region graph is a line 0-1-2-3 (bidirectional);
// demand flows region0 -> region3 through the middle portals.
#include <cassert>
#include <cmath>
#include <vector>

#include "../core/fleet_state.h"
#include "../mid/flow_decomposition.h"
#include "../static/region_graph.h"

using namespace rovnou;

// Line 0-1-2-3, 3 cells per region. Directed edges (index -> from->to):
//   0: 0->1   1: 1->0   2: 1->2   3: 2->1   4: 2->3   5: 3->2
static RegionGraph line_graph(const std::vector<int16_t>& portal) {
    RegionGraph g;
    g.R = 4;
    g.cell2region = {0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3};
    g.adj_offsets = {0, 1, 3, 5, 6};
    g.adj = {1, 0, 2, 1, 3, 2};
    g.portal_width = portal;
    return g;
}

static FleetState od_fleet() {
    FleetState f = FleetState::from_positions({0, 1, 2});  // all in region 0
    f.goal_cell = {9, 10, 11};                             // all to region 3
    return f;
}

int main() {
    const std::vector<int> net = {3, 0, 0, -3};  // region0 sources 3, region3 sinks 3

    // (1) Uncapped portals: all 3 units route, flow conserves at transit regions.
    {
        const RegionGraph g = line_graph({10, 10, 10, 10, 10, 10});
        const RegionFlow rf = FlowDecomposer::route(g, od_fleet());
        assert(rf.routed == 3);
        assert(rf.unroutable == 0);
        assert(rf.edge_flow[0] == 3.0F);  // 0->1
        assert(rf.edge_flow[2] == 3.0F);  // 1->2
        assert(rf.edge_flow[4] == 3.0F);  // 2->3
        assert(rf.max_transit_imbalance(g, net) < 1e-6F);
    }

    // (2) Bottleneck at portal 1->2 (capacity 2): only 2 route, 1 unroutable,
    //     flow still conserves and the portal is never over capacity.
    {
        const RegionGraph g = line_graph({10, 10, 2, 10, 10, 10});
        const RegionFlow rf = FlowDecomposer::route(g, od_fleet());
        assert(rf.routed == 2);
        assert(rf.unroutable == 1);
        assert(rf.edge_flow[2] <= 2.0F);  // portal capacity respected
        assert(rf.edge_flow[2] == 2.0F);
        assert(rf.max_transit_imbalance(g, net) < 1e-6F);
    }

    // (3) Determinism: identical inputs give identical flow.
    {
        const RegionGraph g = line_graph({5, 5, 5, 5, 5, 5});
        const RegionFlow a = FlowDecomposer::route(g, od_fleet());
        const RegionFlow b = FlowDecomposer::route(g, od_fleet());
        assert(a.edge_flow == b.edge_flow);
        assert(a.routed == b.routed);
    }

    return 0;
}
