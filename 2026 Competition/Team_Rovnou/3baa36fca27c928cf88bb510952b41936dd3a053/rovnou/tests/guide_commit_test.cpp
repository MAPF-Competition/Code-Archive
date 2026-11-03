// RED-first tests for GUIDE PATH COMMITMENT (PR-H).
//
// `run_guide_supply` recomputes a fresh BFS path for EVERY active agent on
// EVERY plan call and `GuidePathPool::with_paths` resets `cursor = 0`. So the
// staleness machinery in `GuideCursor` (fallback_stale / deviation / cursor
// advance) can never fire: measured on random-64-64-10,
//
//     [ROVNOU:SUPPLY] required=399 processed=399   (every call)
//     [ROVNOU:FOLLOW] fb_stale=0 deviation=0
//
// The agent therefore chases "8 cells along a path invented this instant", not
// a route it committed to. An unweighted BFS has many equal-cost shortest
// paths, so a one-cell shift re-picks a different one -- the routes smear, and
// under congestion they smear toward the centre. That single mechanism explains
// all three measured gaps against dp_fork (which holds its Stage1 guide):
//
//     move% 48.4 vs 56.4     FWkept% 70.6 vs 78.8     lambda 4.11 vs 3.26
//
// Commitment = supply a guide only when the agent HAS none, its guide was built
// for a different errand, or it has been pushed off the path. Anything else
// keeps the path it is already following.
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../mid/guide_cursor.h"
#include "../mid/guide_path_pool.h"
#include "../mid/guide_supply.h"
#include "../mid/supply_ledger.h"

using namespace rovnou;

namespace {

Grid corridor(int cols) {
    Grid g;
    const std::string body(static_cast<std::size_t>(cols), '.');
    assert(Grid::parse("type o\nheight 1\nwidth " + std::to_string(cols) +
                       "\nmap\n" + body + "\n",
                       g));
    return g;
}

FleetState fleet_at(const std::vector<Cell>& loc, const std::vector<Cell>& goal) {
    FleetState f;
    f.loc = loc;
    f.goal_cell = goal;
    f.ori.assign(loc.size(), 0);
    f.admit_state.assign(loc.size(), AdmitState::kActive);
    return f;
}

// The whole point: an agent that already has a usable guide costs ZERO search.
void a_fresh_guide_is_not_resupplied() {
    const Grid g = corridor(12);
    FleetState f = fleet_at({0}, {11});
    GuidePathPool pool = GuidePathPool::make(1);

    const GuideSupplyResult first =
        GuideSupply::assign_bounded(g, f, pool, SupplyLedger{}, 1, 100000);
    assert(first.ledger.processed == 1);
    assert(first.expansions > 0);
    const std::uint32_t gen = first.pool.slab[0].gen;

    // The agent walked one cell along its own guide.
    f.loc[0] = 1;
    const std::vector<char> needs = {0};  // cursor says: still on the path
    const GuideSupplyResult second = GuideSupply::assign_bounded(
        g, f, first.pool, SupplyLedger{}, 1, 100000, &needs);
    assert(second.expansions == 0 && "a committed path is never re-searched");
    assert(second.pool.slab[0].gen == gen && "same path, same generation");
    assert(second.pool.slab[0].cells == first.pool.slab[0].cells);
}

void the_needs_mask_selects_who_is_searched() {
    const Grid g = corridor(12);
    FleetState f = fleet_at({0, 2}, {11, 11});
    GuidePathPool pool = GuidePathPool::make(2);

    const std::vector<char> needs = {0, 1};  // only agent 1 needs a guide
    const GuideSupplyResult r =
        GuideSupply::assign_bounded(g, f, pool, SupplyLedger{}, 1, 100000, &needs);
    assert(r.ledger.required == 1 && r.ledger.processed == 1);
    assert(r.pool.slab[0].cells.empty() && "agent 0 was not searched");
    assert(!r.pool.slab[1].cells.empty());
}

void nullptr_mask_keeps_the_old_supply_everything_behaviour() {
    const Grid g = corridor(12);
    FleetState f = fleet_at({0, 2}, {11, 11});
    GuidePathPool pool = GuidePathPool::make(2);
    const GuideSupplyResult r =
        GuideSupply::assign_bounded(g, f, pool, SupplyLedger{}, 1, 100000, nullptr);
    assert(r.ledger.required == 2 && r.ledger.processed == 2);
}

// The three conditions under which a guide MUST be rebuilt. `GuideCursor`
// already classifies them; commitment just has to believe it.
void the_cursor_reports_exactly_who_needs_a_new_guide() {
    const Grid g = corridor(12);
    GuidePathPool pool = GuidePathPool::make(3);
    // agent 0: no guide at all.
    // agent 1: a guide to cell 11, still standing on it.
    // agent 2: a guide to cell 11, but the scheduler moved its errand to 0.
    std::vector<Cell> path;
    for (Cell c = 0; c <= 11; ++c) path.push_back(c);
    pool = pool.with_paths({GuidePathUpdate{1, path}, GuidePathUpdate{2, path}});

    FleetState f = fleet_at({5, 3, 3}, {11, 11, 0});
    const GuideTargets t = GuideCursor::resolve(g, f, pool, 4, 8);
    assert(t.stats.fallback_missing == 1);  // agent 0
    assert(t.stats.consumed == 1);          // agent 1 rides its guide
    assert(t.stats.fallback_stale == 1);    // agent 2's errand changed
    assert(t.waypoint[0] == kNoCell && t.waypoint[2] == kNoCell);
    assert(t.waypoint[1] != kNoCell);
}

// Deviation: pushed off the path further than `window` ahead of the cursor.
void a_deviated_agent_needs_a_new_guide() {
    Grid g;
    assert(Grid::parse("type o\nheight 3\nwidth 5\nmap\n.....\n.....\n.....\n", g));
    GuidePathPool pool = GuidePathPool::make(1);
    // guide runs along row 0
    const std::vector<Cell> path = {g.at(0, 0), g.at(0, 1), g.at(0, 2),
                                    g.at(0, 3), g.at(0, 4)};
    pool = pool.with_paths({GuidePathUpdate{0, path}});

    FleetState on = fleet_at({g.at(0, 1)}, {g.at(0, 4)});
    assert(GuideCursor::resolve(g, on, pool, 2, 8).stats.consumed == 1);

    FleetState off = fleet_at({g.at(2, 2)}, {g.at(0, 4)});  // pushed two rows down
    const GuideTargets t = GuideCursor::resolve(g, off, pool, 2, 8);
    assert(t.stats.deviation == 1 && t.waypoint[0] == kNoCell);
}

// A committed guide keeps its cursor moving forward; the waypoint stays ahead.
void the_cursor_advances_and_never_rewinds() {
    const Grid g = corridor(12);
    GuidePathPool pool = GuidePathPool::make(1);
    std::vector<Cell> path;
    for (Cell c = 0; c <= 11; ++c) path.push_back(c);
    pool = pool.with_paths({GuidePathUpdate{0, path}});

    FleetState f = fleet_at({3}, {11});
    const GuideTargets a = GuideCursor::resolve(g, f, pool, 2, 8);
    assert(a.pool.slab[0].cursor == 3);
    assert(a.waypoint[0] == 5);

    FleetState back = fleet_at({2}, {11});  // shoved backwards
    const GuideTargets b = GuideCursor::resolve(g, back, a.pool, 2, 8);
    assert(b.pool.slab[0].cursor == 3 && "the cursor does not rewind");
    assert(b.waypoint[0] == 5 && "the waypoint stays ahead of it");
}

// observe() maintains cursors and explains every re-supply. Its reason counts
// must PARTITION the agents that need one -- otherwise a future breakage is
// invisible again.
void observe_partitions_the_resupply_reasons() {
    const Grid g = corridor(12);
    GuidePathPool pool = GuidePathPool::make(4);
    std::vector<Cell> path;
    for (Cell c = 0; c <= 11; ++c) path.push_back(c);
    pool = pool.with_paths({GuidePathUpdate{1, path}, GuidePathUpdate{2, path},
                            GuidePathUpdate{3, path}});
    //  0: no guide   1: riding it   2: errand changed   3: at goal (no errand)
    FleetState f = fleet_at({5, 3, 3, 11}, {11, 11, 0, 11});

    const GuideObservation o = GuideCursor::observe(g, f, pool, 8);
    assert(o.reasons.active == 3 && "the agent standing on its goal is not demand");
    assert(o.reasons.missing == 1 && o.reasons.stale == 1);
    assert(o.reasons.deviation == 0 && o.reasons.reused == 1);
    assert(o.reasons.needs() + o.reasons.reused == o.reasons.active);
    assert(o.needs[0] == 1 && o.needs[1] == 0 && o.needs[2] == 1 && o.needs[3] == 0);
}

// A truncated guide (its last cell is not the goal) must be re-supplied, not
// silently followed to the wrong place.
void a_truncated_guide_counts_as_stale() {
    const Grid g = corridor(12);
    GuidePathPool pool = GuidePathPool::make(1);
    pool = pool.with_paths({GuidePathUpdate{0, {0, 1, 2, 3}}});  // stops short
    FleetState f = fleet_at({1}, {11});
    const GuideObservation o = GuideCursor::observe(g, f, pool, 8);
    assert(o.reasons.stale == 1 && o.needs[0] == 1);
}

void observe_advances_the_cursor_without_choosing_a_target() {
    const Grid g = corridor(12);
    GuidePathPool pool = GuidePathPool::make(1);
    std::vector<Cell> path;
    for (Cell c = 0; c <= 11; ++c) path.push_back(c);
    pool = pool.with_paths({GuidePathUpdate{0, path}});

    FleetState f = fleet_at({4}, {11});
    const GuideObservation o = GuideCursor::observe(g, f, pool, 8);
    assert(o.pool.slab[0].cursor == 4 && o.reasons.cursor_advanced == 1);
    assert(o.reasons.reused == 1 && o.needs[0] == 0);

    FleetState back = fleet_at({2}, {11});
    const GuideObservation b = GuideCursor::observe(g, back, o.pool, 8);
    assert(b.pool.slab[0].cursor == 4 && "monotonic: the cursor never rewinds");
}

}  // namespace

int main() {
    a_fresh_guide_is_not_resupplied();
    the_needs_mask_selects_who_is_searched();
    nullptr_mask_keeps_the_old_supply_everything_behaviour();
    the_cursor_reports_exactly_who_needs_a_new_guide();
    a_deviated_agent_needs_a_new_guide();
    the_cursor_advances_and_never_rewinds();
    observe_partitions_the_resupply_reasons();
    a_truncated_guide_counts_as_stale();
    observe_advances_the_cursor_without_choosing_a_target();
    std::puts("guide_commit_test ok");
    return 0;
}
