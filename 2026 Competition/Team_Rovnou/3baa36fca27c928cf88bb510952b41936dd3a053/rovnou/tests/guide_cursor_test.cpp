// rovnou mid-layer test: guide CONSUMPTION -- the cursor/waypoint resolver that
// finally lets a supplied guide path drive PIBT.
//
// Until now supply was an observation, never a control input: GuideSupply built
// a pool every plan call and LivePibt routed on fleet.goal_cell regardless. This
// resolver turns each agent's guide into a NEAR waypoint (cursor + lookahead),
// which is what PIBT should chase instead of the distant goal.
//
// The fallbacks are the load-bearing part. A guide can be missing (never
// supplied, or its search blew the budget), stale (the scheduler handed the
// agent a new errand, so the guide's last cell is no longer the goal), or the
// agent may have been pushed off it. Every one of those must fall back to the
// raw goal -- never to a waypoint from someone else's errand.
#include <cassert>
#include <string>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../mid/guide_cursor.h"
#include "../mid/guide_path_pool.h"

using namespace rovnou;

namespace {

Grid open_grid(int rows, int cols) {
    std::string text = "type octile\nheight " + std::to_string(rows) +
                       "\nwidth " + std::to_string(cols) + "\nmap\n";
    for (int r = 0; r < rows; ++r)
        text += std::string(static_cast<size_t>(cols), '.') + "\n";
    Grid g;
    assert(Grid::parse(text, g));
    return g;
}

FleetState fleet_of(const std::vector<Cell>& loc, const std::vector<Cell>& goal) {
    FleetState f;
    f.loc = loc;
    f.goal_cell = goal;
    f.ori.assign(loc.size(), 0);
    f.admit_state.assign(loc.size(), AdmitState::kActive);
    return f;
}

// A straight guide along row 0 from (0,0) to (0,15).
std::vector<Cell> straight(const Grid& g, int cols) {
    std::vector<Cell> cells;
    for (int c = 0; c < cols; ++c) cells.push_back(g.at(0, c));
    return cells;
}

// The basic contract: an agent at the head of its guide chases the cell
// `lookahead` steps down the path, not the distant goal.
void waypoint_is_cursor_plus_lookahead() {
    const Grid g = open_grid(4, 16);
    const FleetState f = fleet_of({g.at(0, 0)}, {g.at(0, 15)});
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));

    const GuideTargets t = GuideCursor::resolve(g, f, pool, /*lookahead=*/4,
                                                /*window=*/8);
    assert(t.waypoint[0] == g.at(0, 4));
    assert(t.stats.supplied == 1);
    assert(t.stats.consumed == 1);
    assert(t.stats.fallback_missing == 0);
    assert(t.stats.fallback_stale == 0);
}

// Progress along the guide advances the cursor, and the cursor only ever grows.
void cursor_advances_monotonically() {
    const Grid g = open_grid(4, 16);
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));

    const FleetState at3 = fleet_of({g.at(0, 3)}, {g.at(0, 15)});
    GuideTargets t = GuideCursor::resolve(g, at3, pool, 4, 8);
    pool = t.pool;
    assert(pool.slab[0].cursor == 3);
    assert(t.waypoint[0] == g.at(0, 7));
    assert(t.stats.cursor_advanced == 1);

    // Sliding BACK along the guide must not rewind the cursor.
    const FleetState at1 = fleet_of({g.at(0, 1)}, {g.at(0, 15)});
    t = GuideCursor::resolve(g, at1, pool, 4, 8);
    assert(t.pool.slab[0].cursor == 3);
}

// Near the tail, the waypoint saturates at the goal rather than running off.
// (The window must reach the agent's index; in the live loop the cursor tracks
// it every call, so a cursor of 0 with the agent at index 14 never occurs.)
void lookahead_past_the_end_clamps_to_goal() {
    const Grid g = open_grid(4, 16);
    const FleetState f = fleet_of({g.at(0, 14)}, {g.at(0, 15)});
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));
    const GuideTargets t = GuideCursor::resolve(g, f, pool, /*lookahead=*/8,
                                                /*window=*/16);
    assert(t.waypoint[0] == g.at(0, 15));
    assert(t.stats.consumed == 1);
}

// No guide at all -> raw goal, counted as a missing fallback.
void missing_guide_falls_back_to_raw_goal() {
    const Grid g = open_grid(4, 16);
    const FleetState f = fleet_of({g.at(0, 0)}, {g.at(3, 15)});
    GuidePathPool pool = GuidePathPool::make(1);  // never supplied
    const GuideTargets t = GuideCursor::resolve(g, f, pool, 4, 8);
    assert(t.waypoint[0] == kNoCell);  // caller routes on fleet.goal_cell
    assert(t.stats.supplied == 0);
    assert(t.stats.consumed == 0);
    assert(t.stats.fallback_missing == 1);
}

// The scheduler reassigned the errand: the guide's last cell is no longer the
// goal. Following it would drive the agent to the PREVIOUS errand's endpoint.
void stale_guide_falls_back_to_raw_goal() {
    const Grid g = open_grid(4, 16);
    const FleetState f = fleet_of({g.at(0, 0)}, {g.at(3, 9)});  // new errand
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));
    const GuideTargets t = GuideCursor::resolve(g, f, pool, 4, 8);
    assert(t.waypoint[0] == kNoCell);
    assert(t.stats.fallback_stale == 1);
    assert(t.stats.consumed == 0);
}

// Pushed off the guide beyond the search window -> deviation, raw goal.
void deviation_beyond_window_falls_back() {
    const Grid g = open_grid(8, 16);
    const FleetState f = fleet_of({g.at(7, 0)}, {g.at(0, 15)});  // far off row 0
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));
    const GuideTargets t = GuideCursor::resolve(g, f, pool, 4, /*window=*/2);
    assert(t.waypoint[0] == kNoCell);
    assert(t.stats.deviation == 1);
    assert(t.stats.consumed == 0);
}

// A parked agent is not consuming anything.
void parked_agent_is_skipped() {
    const Grid g = open_grid(4, 16);
    FleetState f = fleet_of({g.at(0, 0)}, {g.at(0, 15)});
    f.admit_state[0] = AdmitState::kParked;
    GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));
    const GuideTargets t = GuideCursor::resolve(g, f, pool, 4, 8);
    assert(t.waypoint[0] == kNoCell);
    assert(t.stats.consumed == 0);
}

// Pure function: same inputs, same outputs, no hidden state.
void resolve_is_deterministic() {
    const Grid g = open_grid(4, 16);
    const FleetState f = fleet_of({g.at(0, 2)}, {g.at(0, 15)});
    const GuidePathPool pool = GuidePathPool::make(1).with_path(0, straight(g, 16));
    const GuideTargets a = GuideCursor::resolve(g, f, pool, 4, 8);
    const GuideTargets b = GuideCursor::resolve(g, f, pool, 4, 8);
    assert(a.waypoint == b.waypoint);
    assert(a.pool.slab[0].cursor == b.pool.slab[0].cursor);
    assert(a.stats.consumed == b.stats.consumed);
}

}  // namespace

int main() {
    waypoint_is_cursor_plus_lookahead();
    cursor_advances_monotonically();
    lookahead_past_the_end_clamps_to_goal();
    missing_guide_falls_back_to_raw_goal();
    stale_guide_falls_back_to_raw_goal();
    deviation_beyond_window_falls_back();
    parked_agent_is_skipped();
    resolve_is_deterministic();
    return 0;
}
