// rovnou static-layer test: the ported directed LaneField assigns one-way
// corridors (ordinal parity) with the against-lane edge penalty, and stays
// neutral on open maps.
#include <cassert>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../static/lane_field.h"

using namespace rovnou;

int main() {
    // Two 1-wide horizontal corridors (rows 1 and 3), walls between.
    const char* map =
        "type octile\nheight 5\nwidth 7\nmap\n"
        "@@@@@@@\n"
        ".......\n"   // row 1: 1-wide E/W corridor, ordinal 0 -> East
        "@@@@@@@\n"
        ".......\n"   // row 3: 1-wide E/W corridor, ordinal 1 -> West
        "@@@@@@@\n";
    Grid g;
    assert(Grid::parse(map, g));

    LaneField lanes;
    const int biased = lanes.build(g, /*against=*/10);
    assert(biased > 0);
    assert(lanes.ready());

    const Cell row1 = g.at(1, 3);  // interior of the eastbound corridor
    const Cell row3 = g.at(3, 3);  // interior of the westbound corridor

    // Row 1 flows East: moving West is against (penalty), East is free.
    assert(lanes.weight(row1, LaneField::kW) == 10);
    assert(lanes.weight(row1, LaneField::kE) == LaneField::kOk);
    // Row 3 flows West: moving East is against, West is free.
    assert(lanes.weight(row3, LaneField::kE) == 10);
    assert(lanes.weight(row3, LaneField::kW) == LaneField::kOk);

    // Vertical moves in a horizontal corridor are not lane-biased.
    assert(lanes.weight(row1, LaneField::kN) == LaneField::kOk);
    assert(lanes.weight(row1, LaneField::kS) == LaneField::kOk);

    // penalty clamps to [2,255].
    {
        LaneField clamped;
        clamped.build(g, /*against=*/1);  // below kOk -> clamped up to 2
        assert(clamped.weight(row1, LaneField::kW) == 2);
    }

    // Open map: every cell is a junction (h==v) or a cavern -> all neutral.
    {
        Grid open;
        assert(Grid::parse(
            "type octile\nheight 9\nwidth 9\nmap\n"
            ".........\n.........\n.........\n.........\n.........\n"
            ".........\n.........\n.........\n.........\n",
            open));
        LaneField none;
        const int b = none.build(open, 10);
        assert(b == 0);
        for (Cell c = 0; c < open.cells(); ++c)
            for (int d = 0; d < 4; ++d)
                assert(none.weight(c, d) == LaneField::kOk);
    }

    // Determinism.
    {
        LaneField a, b;
        a.build(g, 10);
        b.build(g, 10);
        for (Cell c = 0; c < g.cells(); ++c)
            for (int d = 0; d < 4; ++d)
                assert(a.weight(c, d) == b.weight(c, d));
    }

    // Lane-aware distance: within the eastbound row-1 corridor, going WITH the
    // lane costs the hop count, going AGAINST pays the penalty per edge.
    {
        GoalHeuristic bfs(g);            // no lane -> hop distance
        GoalHeuristic lane_h(g, &lanes);  // lane-weighted Dijkstra
        const Cell west = g.at(1, 0);
        const Cell east = g.at(1, 6);
        // goal east: compliant eastbound route, cost == 6 hops.
        assert(bfs.distance(west, east) == 6);
        assert(lane_h.distance(west, east) == 6);
        // goal west: must travel westbound (against) -> 6 edges x penalty 10.
        assert(bfs.distance(east, west) == 6);
        assert(lane_h.distance(east, west) == 60);
    }

    return 0;
}
