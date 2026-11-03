// RED-first tests for the hierarchical PORTAL routing kernel (design (B)).
//
// This is the corrected replacement for slow/region_price.h, whose three bugs
// the tests below pin down as invariants:
//   BUG-1 the tile graph ignored map connectivity (it Dijkstra'd THROUGH walls)
//         -> `no_portal_through_a_solid_wall`, `portal_runs_are_split`
//   BUG-2 a region hop cost 1 while base distance counted CELLS (unit mismatch)
//         -> portal edges here carry TRUE intra-region cell distances
//   BUG-3 a coarse EXCESS potential was ADDED to an unpriced fine distance, so
//         h could rise in every direction and the agent braked instead of
//         rerouting (the Stage-1 failure mode).
//         -> `h_strictly_descends_everywhere` (with AND without congestion),
//            `congestion_reroutes_it_never_brakes`
//
// The descent invariant is the whole point: h is the exact distance-to-goal in
// the portal-restricted graph, so from every non-goal cell SOME neighbour has a
// strictly smaller h. A planner using it can never prefer WAIT to progress.
#include <cassert>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../fast/portal_heuristic.h"
#include "../static/open_map_partition.h"
#include "../fast/goal_heuristic.h"
#include "../static/portal_graph.h"

using namespace rovnou;

namespace {

Grid parse(const std::string& body, int rows, int cols) {
    Grid g;
    const std::string text = "type octile\nheight " + std::to_string(rows) +
                             "\nwidth " + std::to_string(cols) + "\nmap\n" + body;
    assert(Grid::parse(text, g));
    return g;
}

PortalGraph build(const Grid& g, int tile, RegionGraph& rg) {
    rg = PortalGraph::tile_partition(g, tile);
    PortalGraph pg;
    pg.build(g, rg);
    return pg;
}

// Every free cell that can reach the goal must have a strictly better neighbour.
// This is the property the broken coarse-region price violated.
void assert_strict_descent(const Grid& g, PortalHeuristic& h, Cell goal) {
    for (Cell c = 0; c < g.cells(); ++c) {
        if (!g.walkable(c) || c == goal) continue;
        const std::int32_t hc = h.distance(c, goal);
        if (hc >= PortalHeuristic::kUnreach) continue;  // disconnected: fine
        Cell nb[4];
        const int n = g.neighbors(c, nb);
        bool descends = false;
        for (int i = 0; i < n; ++i)
            if (h.distance(nb[i], goal) < hc) descends = true;
        assert(descends && "h has a local minimum => planner would WAIT (brake)");
    }
}

// ---- BUG-1: connectivity ---------------------------------------------------
void no_portal_through_a_solid_wall() {
    // 4x8, tile 4 => region 0 = cols 0..3, region 1 = cols 4..7.
    // Column 3 is solid, so NO free->free crossing exists between the tiles.
    const Grid g = parse("...@....\n...@....\n...@....\n...@....\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    assert(pg.portal_count() == 0);

    PortalHeuristic h(g, pg);
    h.begin_cycle(nullptr);
    // left half cannot reach a right-half goal: the broken tile graph reported a
    // finite (wall-crossing) distance here.
    assert(h.distance(g.at(0, 0), g.at(0, 7)) >= PortalHeuristic::kUnreach);
    // ... while same-region distances stay exact.
    assert(h.distance(g.at(0, 0), g.at(3, 0)) == 3);
}

// ---- portal extraction -----------------------------------------------------
void portal_runs_are_split() {
    // one contiguous 2-cell gap (rows 1,2) => ONE portal of width 2
    {
        const Grid g = parse("...@....\n........\n........\n...@....\n", 4, 8);
        RegionGraph rg;
        const PortalGraph pg = build(g, 4, rg);
        assert(pg.portal_count() == 1);
        assert(pg.portal(0).width == 2);
        assert(pg.portal(0).region_a == 0 && pg.portal(0).region_b == 1);
    }
    // two disjoint 1-cell gaps (rows 0 and 3) => TWO portals of width 1
    {
        const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
        RegionGraph rg;
        const PortalGraph pg = build(g, 4, rg);
        assert(pg.portal_count() == 2);
        assert(pg.portal(0).width == 1 && pg.portal(1).width == 1);
    }
}

// ---- BUG-2/3: h is a real distance => strict descent, exactness -------------
void h_strictly_descends_everywhere() {
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    PortalHeuristic h(g, pg);
    h.begin_cycle(nullptr);

    const Cell goal = g.at(0, 7);
    assert(h.distance(goal, goal) == 0);
    // portal-restricted distance is an upper bound on the true distance
    assert(h.distance(g.at(0, 0), goal) >= 7);
    assert_strict_descent(g, h, goal);
}

// ---- congestion changes the ROUTE, never the decision to move --------------
void congestion_reroutes_it_never_brakes() {
    // two portals (row 0 and row 3). Goal sits at row 0 right half, so the
    // clean optimum crosses the ROW-0 portal.
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    PortalHeuristic h(g, pg);

    const Cell start = g.at(0, 0), goal = g.at(0, 7);
    const int top = pg.portal(0).cell_a == g.at(0, 3) ? 0 : 1;  // row-0 portal
    const int bot = 1 - top;

    h.begin_cycle(nullptr);
    const std::int32_t clean = h.distance(start, goal);
    assert_strict_descent(g, h, goal);

    // price the row-0 portal out of the running
    std::vector<std::int32_t> price(static_cast<size_t>(pg.portal_count()), 0);
    price[static_cast<size_t>(top)] = 50;
    h.begin_cycle(&price);
    const std::int32_t priced = h.distance(start, goal);

    // it must REROUTE (cost rises, but stays far below the priced-out portal)
    assert(priced > clean);
    assert(priced < clean + 50);
    // and it must STILL descend from every cell: pricing never creates a
    // local minimum, so the planner can never prefer WAIT.
    assert_strict_descent(g, h, goal);

    // the detour really is the bottom portal: pricing IT too costs much more
    std::vector<std::int32_t> both(static_cast<size_t>(pg.portal_count()), 0);
    both[static_cast<size_t>(top)] = 50;
    both[static_cast<size_t>(bot)] = 50;
    h.begin_cycle(&both);
    assert(h.distance(start, goal) >= priced + 40);
}

// ---- memory: per-goal cache is O(portals), not O(cells) --------------------
void per_goal_cache_is_not_a_full_map_field() {
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    PortalHeuristic h(g, pg);
    h.begin_cycle(nullptr);
    h.distance(g.at(0, 0), g.at(0, 7));
    assert(h.cached_goals() == 1);
    // the whole point of (B): a goal costs O(portal nodes), never cells*4 B.
    const std::size_t full_map_field = static_cast<std::size_t>(g.cells()) * 4;
    assert(h.cache_bytes() < full_map_field);
}

void deterministic_build() {
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    RegionGraph a, b;
    const PortalGraph pa = build(g, 4, a);
    const PortalGraph pb = build(g, 4, b);
    assert(pa.portal_count() == pb.portal_count());
    assert(pa.gate_count() == pb.gate_count());
    for (int i = 0; i < pa.portal_count(); ++i) {
        assert(pa.portal(i).cell_a == pb.portal(i).cell_a);
        assert(pa.portal(i).width == pb.portal(i).width);
    }
    for (int i = 0; i < pa.gate_count(); ++i) {
        assert(pa.gate(i).cell == pb.gate(i).cell);
        assert(pa.gate(i).partner_gate == pb.gate(i).partner_gate);
    }
}

// ---- a funnel: one portal, no alternative. Price must NOT brake. -----------
void funnel_with_no_alternative_still_never_brakes() {
    // single 1-cell gap: the orz situation in miniature.
    const Grid g = parse("...@....\n........\n...@....\n...@....\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    assert(pg.portal_count() == 1);
    PortalHeuristic h(g, pg);

    const Cell goal = g.at(1, 7);
    std::vector<std::int32_t> price(1, 99);
    h.begin_cycle(&price);
    // With no alternative the cost rises, but h STILL descends everywhere: the
    // agent walks the funnel, it does not stand still. (The broken potential
    // made every forward move look worse than WAIT here.)
    assert_strict_descent(g, h, goal);
    assert(h.distance(g.at(1, 0), goal) == 7 + 99);
}

// ---- scale: the invariants must survive a real, walled, multi-region map ---
void descent_holds_at_scale_with_congestion() {
    const int R = 96, C = 96;
    std::string body;
    for (int r = 0; r < R; ++r) {
        for (int c = 0; c < C; ++c)
            body += (r % 8 == 3 && c % 13 != 5) ? '@' : '.';  // walls w/ gaps
        body += '\n';
    }
    const Grid g = parse(body, R, C);
    RegionGraph rg;
    const PortalGraph pg = build(g, 16, rg);
    assert(pg.portal_count() > 8);  // many real portals, none through walls

    PortalHeuristic h(g, pg);
    const Cell goal = g.at(0, 0);

    h.begin_cycle(nullptr);
    assert_strict_descent(g, h, goal);

    // price every second portal hard: routes must bend, gradients must hold.
    std::vector<std::int32_t> price(static_cast<size_t>(pg.portal_count()), 0);
    for (size_t i = 0; i < price.size(); i += 2) price[i] = 25;
    h.begin_cycle(&price);
    assert_strict_descent(g, h, goal);

    // the blocker fix: a goal costs O(GATES) -- boundary, not area -- so it is
    // never a full-map field. The ratio grows with map size and tile side
    // (orz900d: 20x at tile=8, 170x at tile=64, vs 3.73 MiB/goal before).
    h.distance(g.at(R - 1, C - 1), goal);
    const std::size_t per_goal = h.cache_bytes() / h.cached_goals();
    const std::size_t full_map_field = static_cast<std::size_t>(g.cells()) * 4;
    assert(per_goal < full_map_field);
    assert(pg.gate_count() < g.cells());  // nodes live on the boundary
}

// ---- integration seam: GoalHeuristic delegates, and stops materialising -----
void goal_heuristic_portal_backend_seam() {
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    const Cell start = g.at(0, 0), goal = g.at(0, 7);

    // default OFF: incumbent full-map BFS field, exact distance.
    GoalHeuristic base(g);
    assert(!base.portal_active());
    assert(base.distance(start, goal) == 7);
    assert(base.cached_goals() == 1);  // one FULL-MAP field materialised

    // backend ON: served by the portal graph, and NOT a single full-map field.
    PortalHeuristic ph(g, pg);
    ph.begin_cycle(nullptr);
    GoalHeuristic hooked(g);
    hooked.set_portal_backend(&ph);
    assert(hooked.portal_active());
    assert(hooked.distance(start, goal) == ph.distance(start, goal));
    assert(hooked.cached_goals() == 0);  // the 20 GB blocker: never allocated
    // unreachable maps to the incumbent sentinel, not the portal one.
    const Grid walled = parse("...@....\n...@....\n...@....\n...@....\n", 4, 8);
    RegionGraph wrg;
    const PortalGraph wpg = build(walled, 4, wrg);
    PortalHeuristic wph(walled, wpg);
    wph.begin_cycle(nullptr);
    GoalHeuristic wh(walled);
    wh.set_portal_backend(&wph);
    assert(wh.distance(walled.at(0, 0), walled.at(0, 7)) == GoalHeuristic::kUnreach);
}

// tile_partition must agree with the (quadratic-memory) reference partition on
// the ONLY field the portal kernel reads: cell -> region.
void tile_partition_matches_reference() {
    const Grid g = parse("........\n...@....\n...@....\n........\n", 4, 8);
    const RegionGraph ref = OpenMapPartition::build_tiles(g, 4);
    const RegionGraph lite = PortalGraph::tile_partition(g, 4);
    assert(ref.R == lite.R);
    assert(ref.cell2region == lite.cell2region);
    assert(lite.adj.empty());  // the R*R step is skipped: portals carry topology
    PortalGraph a, b;
    a.build(g, ref);
    b.build(g, lite);
    assert(a.portal_count() == b.portal_count());
    for (int i = 0; i < a.portal_count(); ++i)
        assert(a.portal(i).cell_a == b.portal(i).cell_a);
}

// ---- the FULL portal width must be usable (no 1-cell squeeze) --------------
// A width-3 opening collapsed onto one representative cell becomes a 1-cell
// bottleneck in h-space: every agent queues on it. On orz at tile=8 that
// squeezed 3512 wide portals (mean width 6.05, 19,415 crossing cells thrown
// away) and gridlocked the fleet by tick ~1360. Routing must use every cell.
void portal_width_is_fully_usable() {
    // rows 1..3 free at col 3 => ONE portal of width 3 == THREE gate pairs.
    const Grid g = parse("...@....\n........\n........\n........\n", 4, 8);
    RegionGraph rg;
    const PortalGraph pg = build(g, 4, rg);
    assert(pg.portal_count() == 1 && pg.portal(0).width == 3);
    assert(pg.gate_count() == 6);  // 3 crossings x 2 sides: every cell is a node
    assert(pg.gates_of(0).size() == 3 && pg.gates_of(1).size() == 3);

    // Every crossing cell is its own zero-distance entry (an earlier version
    // collapsed the run onto ONE representative cell and queued the fleet on it).
    for (std::int32_t gid : pg.gates_of(0)) {
        const Gate& ga = pg.gate(gid);
        assert(pg.intra(0, ga.slot, ga.cell) == 0);
        assert(pg.gate(ga.partner_gate).cell == ga.partner);
    }

    // h is exact here (portal-restricted == true distance on this map) and the
    // three lanes are interchangeable, so PIBT can send agents through abreast.
    PortalHeuristic h(g, pg);
    h.begin_cycle(nullptr);
    const Cell goal = g.at(2, 7);
    assert(h.distance(g.at(2, 3), goal) == 4);  // straight across, exact
    assert_strict_descent(g, h, goal);
}

}  // namespace

int main() {
    portal_width_is_fully_usable();
    tile_partition_matches_reference();
    goal_heuristic_portal_backend_seam();
    no_portal_through_a_solid_wall();
    portal_runs_are_split();
    h_strictly_descends_everywhere();
    congestion_reroutes_it_never_brakes();
    per_goal_cache_is_not_a_full_map_field();
    deterministic_build();
    funnel_with_no_alternative_still_never_brakes();
    descent_holds_at_scale_with_congestion();
    return 0;
}
