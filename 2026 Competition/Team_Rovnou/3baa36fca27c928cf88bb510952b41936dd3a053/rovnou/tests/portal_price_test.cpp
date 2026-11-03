// RED-first tests for PER-PORTAL CONGESTION PRICING.
//
// The one law this file exists to enforce:
//
//     price belongs to the EDGE COST of the portal graph, and h is the
//     shortest path in the PRICED graph.
//
//     OK:  h_price(c, goal) = shortest priced path cost
//     NG:  h(c, goal)       = exact_unpriced_h(c, goal) + price[...]
//
// The NG form is what `slow/region_price.h` did (an EXCESS potential added to
// an unpriced fine distance). It makes h rise in every direction at once, so
// the agent WAITs instead of rerouting -- it BRAKES. That is the whole reason
// coarse-region pricing measured as REFUTED on orz.
//
// `price_is_an_edge_cost_not_a_potential` is the discriminator: two equal-length
// routes, price one of them. A potential gives L + p. A priced graph gives L.
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../fast/portal_heuristic.h"
#include "../mid/portal_load.h"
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

// Two equal-length (8) left->right routes through col 4, at rows 2 and 4.
//        0123456789
//   r0   @@@@@@@@@
//   r1   @...@...@
//   r2   @.......@   <- portal cells (2,3)-(2,4)
//   r3   @...@...@
//   r4   @.......@   <- portal cells (4,3)-(4,4)
//   r5   @...@...@
//   r6   @@@@@@@@@
Grid two_route_map() {
    return parse(
        "@@@@@@@@@\n"
        "@...@...@\n"
        "@.......@\n"
        "@...@...@\n"
        "@.......@\n"
        "@...@...@\n"
        "@@@@@@@@@\n",
        7, 9);
}

// The portal whose gate sits on `cell`.
int portal_at(const PortalGraph& pg, Cell cell) {
    for (int i = 0; i < pg.gate_count(); ++i)
        if (pg.gate(i).cell == cell) return pg.gate(i).portal;
    assert(false && "no gate on that cell");
    return -1;
}

int count_descent_violations(const Grid& g, PortalHeuristic& h, Cell goal) {
    int bad = 0;
    for (Cell c = 0; c < g.cells(); ++c) {
        if (!g.walkable(c) || c == goal) continue;
        const std::int32_t hc = h.distance(c, goal);
        if (hc >= PortalHeuristic::kUnreach) continue;  // disconnected: fine
        Cell nb[4];
        const int n = g.neighbors(c, nb);
        bool descends = false;
        for (int i = 0; i < n; ++i)
            if (h.distance(nb[i], goal) < hc) descends = true;
        if (!descends) ++bad;
    }
    return bad;
}

// ---------------------------------------------------------------------------
// THE discriminator: potential-vs-edge-cost.
void price_is_an_edge_cost_not_a_potential() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);
    PortalHeuristic h(g, pg);

    const Cell start = g.at(3, 1);
    const Cell goal = g.at(3, 7);
    const int top = portal_at(pg, g.at(2, 4));
    const int bot = portal_at(pg, g.at(4, 4));
    assert(top != bot);

    h.begin_cycle(nullptr);
    const std::int32_t base = h.distance(start, goal);
    assert(base == 8);

    // Price ONE route. A priced graph reroutes through the other for free.
    // An additive potential would return base + 5 = 13.
    std::vector<std::int32_t> price(pg.portal_count(), 0);
    price[static_cast<size_t>(top)] = 5;
    h.begin_cycle(&price);
    const std::int32_t rerouted = h.distance(start, goal);
    assert(rerouted == base && "priced graph must reroute, not surcharge");
    assert(rerouted < base + 5 && "h = unpriced + price => POTENTIAL BUG");
    assert(count_descent_violations(g, h, goal) == 0);

    // Price BOTH routes: now there is genuinely no alternative, so the cost
    // rises by exactly one crossing surcharge -- and h STILL descends, because
    // it is a real distance in the priced graph. This is the funnel case the
    // old "pricing brakes when there is no alternative" law came from.
    price[static_cast<size_t>(bot)] = 5;
    h.begin_cycle(&price);
    assert(h.distance(start, goal) == base + 5);
    assert(count_descent_violations(g, h, goal) == 0 &&
           "funnel + max price must still descend (never WAIT)");
}

// The λ=0 parity the coarse-region implementation silently failed (there λ=0 and
// λ=1 were byte-identical because an int cast truncated the excess to 0).
void zero_price_equals_unpriced_everywhere() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);
    PortalHeuristic h(g, pg);
    const Cell goal = g.at(3, 7);

    h.begin_cycle(nullptr);
    std::vector<std::int32_t> unpriced;
    for (Cell c = 0; c < g.cells(); ++c)
        if (g.walkable(c)) unpriced.push_back(h.distance(c, goal));

    const std::vector<std::int32_t> zeros(pg.portal_count(), 0);
    h.begin_cycle(&zeros);
    size_t i = 0;
    for (Cell c = 0; c < g.cells(); ++c)
        if (g.walkable(c)) assert(h.distance(c, goal) == unpriced[i++]);

    // ...and a non-zero price must actually MOVE something, or the knob is inert.
    std::vector<std::int32_t> priced(pg.portal_count(), 3);
    h.begin_cycle(&priced);
    bool differs = false;
    i = 0;
    for (Cell c = 0; c < g.cells(); ++c)
        if (g.walkable(c) && h.distance(c, goal) != unpriced[i++]) differs = true;
    assert(differs && "price>0 changed nothing => not wired into the edge cost");
}

// WAIT costs h(cur); any descent move costs < h(cur). So while descent holds,
// WAIT is never the argmin. This is the contract PIBT relies on.
void wait_is_never_the_argmin_under_price() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);
    PortalHeuristic h(g, pg);

    // Sweep every portal-price combination in {0, 1, PRICE_MAX}^P is too big;
    // use a deterministic spread including the saturated all-max case.
    const int P = pg.portal_count();
    for (int mode = 0; mode < 4; ++mode) {
        std::vector<std::int32_t> price(static_cast<size_t>(P), 0);
        for (int p = 0; p < P; ++p) {
            if (mode == 1) price[static_cast<size_t>(p)] = 8;             // all max
            if (mode == 2) price[static_cast<size_t>(p)] = (p % 2) ? 8 : 0;
            if (mode == 3) price[static_cast<size_t>(p)] = (p * 7) % 9;
        }
        h.begin_cycle(&price);
        for (Cell goal : {g.at(3, 7), g.at(1, 1), g.at(5, 6)}) {
            h.begin_cycle(&price);
            const int bad = count_descent_violations(g, h, goal);
            assert(bad == 0 && "WAIT would beat every move => price BRAKES");
        }
    }
}

// ---------------------------------------------------------------------------
// PortalLoad: occupancy EWMA -> non-negative integer price.
void ewma_quantisation_and_clamp() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);

    PortalLoad load;
    load.build(pg);
    PortalPriceConfig cfg;
    cfg.enabled = true;
    cfg.lambda = 4;
    cfg.price_max = 8;
    cfg.alpha_pct = 50;

    const int top = portal_at(pg, g.at(2, 4));
    const std::vector<Cell> jam = {g.at(2, 3), g.at(2, 4)};  // both gate cells

    // Saturate: EWMA -> 1.0, price -> lambda, clamped by price_max.
    for (int i = 0; i < 40; ++i) load.observe(jam);
    load.recompute_price(cfg);
    assert(load.price()[static_cast<size_t>(top)] == cfg.lambda);

    cfg.price_max = 2;  // clamp bites
    load.recompute_price(cfg);
    assert(load.price()[static_cast<size_t>(top)] == 2);

    // Empty the portal: EWMA decays back to zero price.
    cfg.price_max = 8;
    for (int i = 0; i < 40; ++i) load.observe({});
    load.recompute_price(cfg);
    assert(load.price()[static_cast<size_t>(top)] == 0);

    // lambda = 0 must produce an all-zero price vector (the parity arm).
    for (int i = 0; i < 40; ++i) load.observe(jam);
    cfg.lambda = 0;
    load.recompute_price(cfg);
    for (std::int32_t p : load.price()) assert(p == 0);
}

// A price vector that did not change must not invalidate the goal cache: the
// per-goal Dijkstra is the expensive part, so `recompute_price` reports change.
void recompute_price_reports_change() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);

    PortalLoad load;
    load.build(pg);
    PortalPriceConfig cfg;
    cfg.enabled = true;
    cfg.lambda = 4;

    const std::vector<Cell> jam = {g.at(2, 3), g.at(2, 4)};
    for (int i = 0; i < 40; ++i) load.observe(jam);
    assert(load.recompute_price(cfg) && "first non-zero price is a change");
    for (int i = 0; i < 40; ++i) load.observe(jam);
    assert(!load.recompute_price(cfg) && "steady load => no cache invalidation");

    for (int i = 0; i < 40; ++i) load.observe({});
    assert(load.recompute_price(cfg) && "load drained => price changed");
}

void telemetry_counters_are_populated() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);

    PortalLoad load;
    load.build(pg);
    PortalPriceConfig cfg;
    cfg.enabled = true;
    cfg.lambda = 6;

    const std::vector<Cell> jam = {g.at(2, 3), g.at(2, 4)};
    for (int i = 0; i < 40; ++i) load.observe(jam);
    load.recompute_price(cfg);

    // Only one of the map's few portals is loaded, so a p95 over that tiny
    // sample is 0 by construction -- assert the max instead, and keep p50 as
    // the "most portals are free" statement.
    assert(load.nonzero_count() == 1);
    assert(load.price_percentile(100) == 6);
    assert(load.price_percentile(50) == 0);
    assert(load.occupancy_p95_permille() >= 0);
    assert(load.occupancy_percentile_permille(100) > 900);
    assert(load.samples() == 40);
}

// The per-goal Dijkstra is now re-run whenever price changes. Pin that it stays
// O(gates) and never materialises a full-map field.
void priced_rebuild_never_materialises_a_full_map_field() {
    const Grid g = two_route_map();
    RegionGraph rg = PortalGraph::tile_partition(g, 4);
    PortalGraph pg;
    pg.build(g, rg);
    PortalHeuristic h(g, pg);

    std::vector<std::int32_t> price(pg.portal_count(), 3);
    h.begin_cycle(&price);
    h.distance(g.at(1, 1), g.at(5, 6));
    assert(h.cached_goals() == 1);
    assert(h.cache_bytes() < static_cast<std::size_t>(g.cells()) * 4);
    assert(h.goal_builds() == 1);

    h.begin_cycle(&price);  // price re-supplied: cache is dropped, rebuilt lazily
    assert(h.cached_goals() == 0);
}

}  // namespace

int main() {
    price_is_an_edge_cost_not_a_potential();
    zero_price_equals_unpriced_everywhere();
    wait_is_never_the_argmin_under_price();
    ewma_quantisation_and_clamp();
    recompute_price_reports_change();
    telemetry_counters_are_populated();
    priced_rebuild_never_materialises_a_full_map_field();
    std::puts("portal_price_test ok");
    return 0;
}
