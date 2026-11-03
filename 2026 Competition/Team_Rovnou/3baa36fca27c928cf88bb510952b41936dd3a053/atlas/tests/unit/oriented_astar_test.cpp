// R1 unit test -- single-agent oriented A* route (A0 section 6 "R1";
// PLANNER_FOUNDATION sections 3,5,6,7,9). Framework-FREE: compiles with
// -I<atlas> only. No ../inc, no boost, no ../src.
//
// It pins the oriented route search:
//   * straight / one-turn / two-turn / rotate-then-forward optimum;
//   * an obstacle detour where a cell-only heuristic would take an illegal row
//     wrap -- the returned route is legal and reaches the goal (the classic trap);
//   * a goal walled into another component -> Unreachable; a wall goal -> Unreachable;
//   * goal at the start (uncommitted) -> AlreadyAtGoal, empty route;
//   * post-commit starts for mid-FW / mid-CR / mid-CCR: the frozen prefix is
//     preserved, the suffix begins at the correct post-commit boundary, and the
//     committed action is NOT duplicated as a suffix step;
//   * a committed FW that itself lands on the goal -> Found, empty suffix;
//   * EXHAUSTIVE tiny grids: for every small map/start/goal the returned action-
//     tick cost equals a from-scratch BFS optimum over the oriented state graph,
//     for d=3 AND d=10 (no d baked in). The count of positive legal routes is
//     reported so an all-Unreachable false pass is impossible;
//   * d scaling: the SAME query yields the same action vector for d=3 and d=10,
//     with cost == action_count * d;
//   * deterministic equality across repeated runs;
//   * the deterministic expansion cap yields Deadline, and the same query is Found
//     when the cap is lifted;
//   * REPLAY postcondition: every returned route, replayed through geom next_state
//     from the ACTUAL start, ends on the goal cell with every forward step legal.
//
// The BFS oracle is an independent ALGORITHM (breadth-first over the topology's
// own successor relation, which M1 already proved matches orientation.h) so A*'s
// optimality is checked against a different search, not against itself.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <queue>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/edge_price.h"
#include "route/oriented_astar.h"
#include "route/route_cells.h"
#include "route/lane_field.h"
#include "route/route.h"
#include "route/route_request.h"

namespace {

using atlas::Act;
using atlas::OrientedAStar;
using atlas::OrientedTopology;
using atlas::RobotState;
using atlas::Route;
using atlas::RouteRequest;
using atlas::RouteResult;
using atlas::RouteStatus;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "oriented_astar: FAIL: %s\n", what);
    }
}

constexpr int kInv = OrientedTopology::kInvalidState;

OrientedTopology build_topo(int rows, int cols, const std::vector<int>& map) {
    return OrientedTopology::build(atlas::MapView::validated(rows, cols, map));
}

RobotState boundary_robot(int cell, int ori, int d) {
    return RobotState(0, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

RobotState committed_robot(int cell, int ori, Act a, int count, int d) {
    return RobotState(0, cell, ori, a, count, d, 0, 0, false, 0);
}

int count_act(const Route& r, Act a) {
    int n = 0;
    for (const auto& ra : r.actions())
        if (ra.action() == a) ++n;
    return n;
}

// Independent oracle: min number of oriented-graph edges (CR/CCR/FW) from the
// start state to ANY orientation of the goal cell, or -1 if unreachable.
int bfs_min_edges(const OrientedTopology& t, int start_state, int goal_cell) {
    if (start_state == kInv) return -1;
    const int goal_fi = t.free_index_of(goal_cell);
    if (goal_fi == OrientedTopology::kInvalidIndex) return -1;
    const int sc = t.state_count();
    std::vector<int> dist(sc, -1);
    std::queue<int> q;
    dist[start_state] = 0;
    q.push(start_state);
    while (!q.empty()) {
        const int s = q.front();
        q.pop();
        if (t.state_free_index(s) == goal_fi) return dist[s];
        const int succ[3] = {t.cr_successor(s), t.ccr_successor(s),
                             t.forward_successor(s)};
        for (int k = 0; k < 3; ++k) {
            const int ns = succ[k];
            if (ns == kInv || dist[ns] != -1) continue;
            dist[ns] = dist[s] + 1;
            q.push(ns);
        }
    }
    return -1;
}

// Strict legality replay (independent of the search's own postcondition): drive
// the committed head then the suffix through next_state, rejecting any forward
// step that row-wraps or enters a wall, and require the final cell == goal.
bool replay_strict(const OrientedTopology& t, const RobotState& start,
                   const Route& route, int goal_cell) {
    const int rows = t.rows();
    const int cols = t.cols();
    const int d = start.counter_max();
    atlas::TubeState s = start.to_tube_state();
    if (start.is_committed()) {
        const Act c = start.current_action();
        if (c == Act::FW &&
            !atlas::forward_legal(s.location, s.orientation, rows, cols)) {
            return false;
        }
        const int remaining = start.counter_max() - start.counter_count();
        for (int i = 0; i < remaining; ++i) s = atlas::next_state(s, c, cols);
        if (!t.is_free(s.location)) return false;
    }
    for (const auto& ra : route.actions()) {
        const Act a = ra.action();
        if (a == Act::FW) {
            if (!atlas::forward_legal(s.location, s.orientation, rows, cols)) {
                return false;
            }
            const int dest = s.location + atlas::forward_delta(s.orientation, cols);
            if (!t.is_free(dest)) return false;
        }
        for (int i = 0; i < d; ++i) s = atlas::next_state(s, a, cols);
    }
    return s.location == goal_cell;
}

// ---- straight route ----------------------------------------------------------

void straight_route() {
    const std::vector<int> map(5, 0);  // 1x5 open corridor
    const OrientedTopology t = build_topo(1, 5, map);
    const OrientedAStar planner(t);
    const int d = 3;

    const RouteRequest req(boundary_robot(0, atlas::kEast, d), 4);
    const RouteResult r = planner.find_route(req);

    check(r.status == RouteStatus::Found, "straight: status Found");
    check(r.route.has_value(), "straight: route present");
    if (r.route) {
        const Route& rt = *r.route;
        const int bf = bfs_min_edges(t, t.state_of_cell(0, atlas::kEast), 4);
        check(rt.action_tick_cost() == static_cast<long long>(bf) * d,
              "straight: cost equals BFS optimum * d");
        check(rt.action_tick_cost() == 12, "straight: cost is 4*FW*3 = 12");
        check(rt.action_count() == 4, "straight: 4 actions");
        check(count_act(rt, Act::FW) == 4, "straight: all four are FW");
        check(!rt.has_committed(), "straight: no committed head");
        check(replay_strict(t, req.start(), rt, 4), "straight: replay reaches goal");
    }
}

// ---- one-turn route ----------------------------------------------------------

void one_turn_route() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Cell 0 (r0c0) facing East, goal cell 6 (r2c0): must face South then go down.
    const RouteRequest req(boundary_robot(0, atlas::kEast, d), 6);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "one-turn: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        const int bf = bfs_min_edges(t, t.state_of_cell(0, atlas::kEast), 6);
        check(rt.action_tick_cost() == static_cast<long long>(bf) * d,
              "one-turn: cost equals BFS optimum * d");
        check(rt.action_tick_cost() == 9, "one-turn: cost is (1 turn + 2 FW)*3 = 9");
        check(count_act(rt, Act::FW) == 2, "one-turn: exactly 2 FW (Manhattan)");
        check(rt.action_count() == 3, "one-turn: 3 actions total (1 turn)");
        check(replay_strict(t, req.start(), rt, 6), "one-turn: replay reaches goal");
    }
}

// ---- two-turn route ----------------------------------------------------------

void two_turn_route() {
    const std::vector<int> map(3, 0);  // 1x3 corridor
    const OrientedTopology t = build_topo(1, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Cell 2 facing East, goal cell 0 (West end): face West (2 turns) + 2 FW.
    const RouteRequest req(boundary_robot(2, atlas::kEast, d), 0);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "two-turn: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        const int bf = bfs_min_edges(t, t.state_of_cell(2, atlas::kEast), 0);
        check(rt.action_tick_cost() == static_cast<long long>(bf) * d,
              "two-turn: cost equals BFS optimum * d");
        check(rt.action_tick_cost() == 12, "two-turn: cost is (2 turns + 2 FW)*3 = 12");
        check(count_act(rt, Act::FW) == 2, "two-turn: exactly 2 FW (Manhattan)");
        check(rt.action_count() == 4, "two-turn: 4 actions total (2 turns)");
        check(replay_strict(t, req.start(), rt, 0), "two-turn: replay reaches goal");
    }
}

// ---- rotate-in-place then forward optimum ------------------------------------

void rotate_then_forward_optimum() {
    const std::vector<int> map(4, 0);  // 1x4 corridor
    const OrientedTopology t = build_topo(1, 4, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Cell 0 facing West, goal cell 3 (East end): rotate to East (2 turns), then
    // 3 FW. The turns must precede the forwards; FW count == Manhattan == 3.
    const RouteRequest req(boundary_robot(0, atlas::kWest, d), 3);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "rotate-then-fw: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        const int bf = bfs_min_edges(t, t.state_of_cell(0, atlas::kWest), 3);
        check(rt.action_tick_cost() == static_cast<long long>(bf) * d,
              "rotate-then-fw: cost equals BFS optimum * d");
        check(count_act(rt, Act::FW) == 3, "rotate-then-fw: 3 FW == Manhattan");
        check(rt.action_count() == 5, "rotate-then-fw: 2 turns + 3 FW");
        check(replay_strict(t, req.start(), rt, 3), "rotate-then-fw: replay reaches goal");
    }
}

// ---- obstacle detour: cell-only heuristic would take an illegal row wrap ------

void obstacle_detour_row_wrap_trap() {
    // 2x3 grid, all free:
    //   0 1 2
    //   3 4 5
    // Robot at cell 2 (r0c2, last column) facing East, goal cell 3 (r1c0). A
    // linear-index heuristic sees goal = start+1 and would step "East" from the
    // last column -- an illegal row wrap into cell 3. The real route detours.
    const std::vector<int> map(6, 0);
    const OrientedTopology t = build_topo(2, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    check(t.forward_successor(t.state_of_cell(2, atlas::kEast)) == kInv,
          "trap: east from the last column has no forward edge (row wrap)");

    const RouteRequest req(boundary_robot(2, atlas::kEast, d), 3);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "trap: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        const int bf = bfs_min_edges(t, t.state_of_cell(2, atlas::kEast), 3);
        check(rt.action_tick_cost() == static_cast<long long>(bf) * d,
              "trap: cost equals BFS optimum * d");
        // replay_strict rejects ANY row-wrapping / into-wall forward step.
        check(replay_strict(t, req.start(), rt, 3),
              "trap: replay is fully legal and reaches the goal (no row wrap)");
        check(count_act(rt, Act::FW) == 3, "trap: 3 FW == Manhattan(2->3)");
    }

    // A walled variant that FORCES a longer-than-Manhattan detour:
    //   0 1 2       (wall at cell 1)
    //   3 4 5
    // 0 -> 2 straight East is blocked; the route must dip through row 1.
    const std::vector<int> wmap = {0, 1, 0, 0, 0, 0};
    const OrientedTopology wt = build_topo(2, 3, wmap);
    const OrientedAStar wplanner(wt);
    const RouteRequest wreq(boundary_robot(0, atlas::kEast, d), 2);
    const RouteResult wr = wplanner.find_route(wreq);
    check(wr.status == RouteStatus::Found, "trap-wall: status Found");
    if (wr.route) {
        const int bf = bfs_min_edges(wt, wt.state_of_cell(0, atlas::kEast), 2);
        check(wr.route->action_tick_cost() == static_cast<long long>(bf) * d,
              "trap-wall: cost equals BFS optimum * d");
        check(wr.route->action_tick_cost() > 2 * d,
              "trap-wall: detour is strictly longer than the blocked Manhattan path");
        check(replay_strict(wt, wreq.start(), *wr.route, 2),
              "trap-wall: replay legal and reaches goal");
    }
}

// ---- unreachable goal (other component) and a wall goal ----------------------

void unreachable_cases() {
    const std::vector<int> map = {0, 0, 1, 0, 0};  // 1x5, wall splits it
    const OrientedTopology t = build_topo(1, 5, map);
    const OrientedAStar planner(t);
    const int d = 3;

    const RouteRequest req(boundary_robot(0, atlas::kEast, d), 4);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Unreachable, "unreachable: other component -> Unreachable");
    check(!r.route.has_value(), "unreachable: no route returned");
    // The oracle agrees it is unreachable.
    check(bfs_min_edges(t, t.state_of_cell(0, atlas::kEast), 4) == -1,
          "unreachable: BFS oracle agrees");

    // A wall goal is unreachable too.
    const RouteRequest wreq(boundary_robot(0, atlas::kEast, d), 2);
    const RouteResult wr = planner.find_route(wreq);
    check(wr.status == RouteStatus::Unreachable, "unreachable: wall goal -> Unreachable");
    check(!wr.route.has_value(), "unreachable: wall goal returns no route");
}

// ---- goal at start (uncommitted) -> AlreadyAtGoal, empty route ---------------

void goal_at_start() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    for (int o = 0; o < atlas::kOrientationCount; ++o) {
        const RouteRequest req(boundary_robot(4, o, d), 4);
        const RouteResult r = planner.find_route(req);
        check(r.status == RouteStatus::AlreadyAtGoal, "at-goal: status AlreadyAtGoal");
        check(r.route.has_value(), "at-goal: empty route present");
        if (r.route) {
            check(r.route->empty(), "at-goal: route has no actions");
            check(r.route->action_tick_cost() == 0, "at-goal: zero cost");
            check(!r.route->has_committed(), "at-goal: no committed head");
            check(replay_strict(t, req.start(), *r.route, 4),
                  "at-goal: trivial replay stays on the goal");
        }
    }
}

// ---- post-commit start: mid-FW -----------------------------------------------

void post_commit_mid_fw() {
    const std::vector<int> map(5, 0);  // 1x5 corridor
    const OrientedTopology t = build_topo(1, 5, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Robot at cell 1 facing East, mid-FW with counter 1/3: the committed FW will
    // complete at cell 2. Goal cell 4 => suffix is 2 FW from cell 2.
    const RobotState start = committed_robot(1, atlas::kEast, Act::FW, 1, d);
    const RouteRequest req(start, 4);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "mid-FW: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        check(rt.has_committed(), "mid-FW: committed head present");
        check(rt.committed()->action() == Act::FW, "mid-FW: committed action is FW");
        check(rt.committed()->remaining_ticks() == 2, "mid-FW: 2 committed ticks remain");
        check(rt.start_cell() == 2, "mid-FW: suffix starts at the forward destination");
        check(rt.start_orientation() == atlas::kEast, "mid-FW: suffix keeps orientation");
        check(rt.action_count() == 2, "mid-FW: suffix is 2 FW (committed FW not duplicated)");
        check(count_act(rt, Act::FW) == 2, "mid-FW: both suffix actions are FW");
        check(rt.action_tick_cost() == 2 * d, "mid-FW: suffix cost is 2*d");
        check(replay_strict(t, start, rt, 4), "mid-FW: replay from actual state reaches goal");
    }
}

// A committed FW that itself lands on the goal: Found, empty suffix, head kept.
void post_commit_fw_lands_on_goal() {
    const std::vector<int> map(5, 0);
    const OrientedTopology t = build_topo(1, 5, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Mid-FW at cell 1 East completes at cell 2; goal IS cell 2.
    const RobotState start = committed_robot(1, atlas::kEast, Act::FW, 2, d);
    const RouteRequest req(start, 2);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "mid-FW-goal: status Found (committed, not AlreadyAtGoal)");
    if (r.route) {
        const Route& rt = *r.route;
        check(rt.empty(), "mid-FW-goal: empty suffix");
        check(rt.action_tick_cost() == 0, "mid-FW-goal: zero suffix cost");
        check(rt.has_committed() && rt.committed()->action() == Act::FW,
              "mid-FW-goal: committed FW head preserved");
        check(rt.committed()->remaining_ticks() == 1, "mid-FW-goal: 1 committed tick remains");
        check(replay_strict(t, start, rt, 2), "mid-FW-goal: replay reaches goal");
    }
}

// ---- post-commit start: mid-CR -----------------------------------------------

void post_commit_mid_cr() {
    const std::vector<int> map(9, 0);  // 3x3
    const OrientedTopology t = build_topo(3, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Cell 0 facing East, mid-CR 2/3: completing CR turns East->South. Goal cell 6
    // (straight south) => suffix 2 FW from (0, South).
    const RobotState start = committed_robot(0, atlas::kEast, Act::CR, 2, d);
    const RouteRequest req(start, 6);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "mid-CR: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        check(rt.has_committed() && rt.committed()->action() == Act::CR,
              "mid-CR: committed CR head preserved");
        check(rt.committed()->remaining_ticks() == 1, "mid-CR: 1 committed tick remains");
        check(rt.start_cell() == 0, "mid-CR: suffix starts at the same cell");
        check(rt.start_orientation() == atlas::turn_cw(atlas::kEast),
              "mid-CR: suffix starts at the completed (South) orientation");
        check(rt.start_orientation() == atlas::kSouth, "mid-CR: completed orientation is South");
        check(count_act(rt, Act::FW) == 2, "mid-CR: 2 FW suffix");
        check(rt.action_count() == 2, "mid-CR: no turn in the suffix");
        check(replay_strict(t, start, rt, 6), "mid-CR: replay reaches goal");
    }
}

// ---- post-commit start: mid-CCR ----------------------------------------------

void post_commit_mid_ccr() {
    const std::vector<int> map(9, 0);  // 3x3
    const OrientedTopology t = build_topo(3, 3, map);
    const OrientedAStar planner(t);
    const int d = 3;

    // Cell 0 facing South, mid-CCR 1/3: completing CCR turns South->East. Goal cell
    // 2 (straight east) => suffix 2 FW from (0, East).
    const RobotState start = committed_robot(0, atlas::kSouth, Act::CCR, 1, d);
    const RouteRequest req(start, 2);
    const RouteResult r = planner.find_route(req);
    check(r.status == RouteStatus::Found, "mid-CCR: status Found");
    if (r.route) {
        const Route& rt = *r.route;
        check(rt.has_committed() && rt.committed()->action() == Act::CCR,
              "mid-CCR: committed CCR head preserved");
        check(rt.committed()->remaining_ticks() == 2, "mid-CCR: 2 committed ticks remain");
        check(rt.start_orientation() == atlas::turn_ccw(atlas::kSouth),
              "mid-CCR: suffix starts at the completed (East) orientation");
        check(rt.start_orientation() == atlas::kEast, "mid-CCR: completed orientation is East");
        check(count_act(rt, Act::FW) == 2, "mid-CCR: 2 FW suffix");
        check(replay_strict(t, start, rt, 2), "mid-CCR: replay reaches goal");
    }
}

// ---- EXHAUSTIVE tiny grids: A* action-tick cost == BFS optimum ---------------

void exhaustive_optimum() {
    const int dims[][2] = {{1, 1}, {1, 2}, {2, 1}, {1, 3}, {3, 1},
                           {2, 2}, {2, 3}, {3, 2}, {3, 3}};
    const int ds[2] = {3, 10};

    long long queries = 0;
    long long positive_routes = 0;  // Found with cost > 0
    long long already_at_goal = 0;
    long long unreachable = 0;
    int cost_mismatch = 0;
    int status_mismatch = 0;
    int replay_fail = 0;

    for (int di = 0; di < 2; ++di) {
        const int d = ds[di];
        for (const auto& dm : dims) {
            const int rows = dm[0];
            const int cols = dm[1];
            const int cells = rows * cols;
            for (int pat = 0; pat < (1 << cells); ++pat) {
                std::vector<int> map(cells, 0);
                for (int c = 0; c < cells; ++c) map[c] = ((pat >> c) & 1) ? 1 : 0;

                const OrientedTopology t = build_topo(rows, cols, map);
                const OrientedAStar planner(t);

                for (int start_cell = 0; start_cell < cells; ++start_cell) {
                    if (!t.is_free(start_cell)) continue;
                    for (int o = 0; o < atlas::kOrientationCount; ++o) {
                        for (int goal = 0; goal < cells; ++goal) {
                            if (!t.is_free(goal)) continue;
                            ++queries;
                            const RouteRequest req(boundary_robot(start_cell, o, d), goal);
                            const RouteResult r = planner.find_route(req);
                            const int bf =
                                bfs_min_edges(t, t.state_of_cell(start_cell, o), goal);

                            if (bf < 0) {
                                ++unreachable;
                                if (r.status != RouteStatus::Unreachable) ++status_mismatch;
                                continue;
                            }
                            if (bf == 0) {
                                ++already_at_goal;
                                if (r.status != RouteStatus::AlreadyAtGoal) ++status_mismatch;
                                if (r.route && !r.route->empty()) ++status_mismatch;
                                continue;
                            }
                            // bf > 0: a genuine route.
                            if (r.status != RouteStatus::Found) { ++status_mismatch; continue; }
                            if (!r.route) { ++status_mismatch; continue; }
                            ++positive_routes;
                            if (r.route->action_tick_cost() !=
                                static_cast<long long>(bf) * d) {
                                ++cost_mismatch;
                            }
                            if (!replay_strict(t, req.start(), *r.route, goal)) {
                                ++replay_fail;
                            }
                        }
                    }
                }
            }
        }
    }

    std::printf(
        "oriented_astar: exhaustive: queries=%lld positive_routes=%lld "
        "already_at_goal=%lld unreachable=%lld\n",
        queries, positive_routes, already_at_goal, unreachable);
    check(status_mismatch == 0, "exhaustive: status matches the BFS oracle everywhere");
    check(cost_mismatch == 0, "exhaustive: action-tick cost equals BFS optimum * d");
    check(replay_fail == 0, "exhaustive: every Found route replays legally to the goal");
    check(positive_routes > 0, "exhaustive: positive legal routes exist (no all-Unreachable false pass)");
}

// ---- d scaling: same path, cost scales with d --------------------------------

void d_scaling() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const OrientedAStar planner(t);

    const RouteResult r3 = planner.find_route(RouteRequest(boundary_robot(0, atlas::kEast, 3), 8));
    const RouteResult r10 = planner.find_route(RouteRequest(boundary_robot(0, atlas::kEast, 10), 8));
    check(r3.status == RouteStatus::Found && r10.status == RouteStatus::Found,
          "d-scaling: both Found");
    if (r3.route && r10.route) {
        const auto& a3 = r3.route->actions();
        const auto& a10 = r10.route->actions();
        check(a3.size() == a10.size(), "d-scaling: identical action count");
        bool same = a3.size() == a10.size();
        for (std::size_t i = 0; same && i < a3.size(); ++i)
            if (a3[i].action() != a10[i].action()) same = false;
        check(same, "d-scaling: byte-identical action vector across d");
        check(r3.route->action_tick_cost() ==
                  static_cast<long long>(r3.route->action_count()) * 3,
              "d-scaling: cost == count*3");
        check(r10.route->action_tick_cost() ==
                  static_cast<long long>(r10.route->action_count()) * 10,
              "d-scaling: cost == count*10");
    }
}

// ---- deterministic equality across repeated runs -----------------------------

void deterministic_repeat() {
    const std::vector<int> map = {0, 1, 0, 0,   // 3x4 with a couple of walls
                                  0, 0, 0, 1,
                                  1, 0, 0, 0};
    const OrientedTopology t = build_topo(3, 4, map);
    const OrientedAStar planner(t);
    const int d = 3;

    const RouteRequest req(boundary_robot(0, atlas::kSouth, d), 11);
    const RouteResult a = planner.find_route(req);
    const RouteResult b = planner.find_route(req);
    check(a.status == b.status, "determinism: same status across runs");
    if (a.route && b.route) {
        check(a.route->action_tick_cost() == b.route->action_tick_cost(),
              "determinism: same cost");
        check(a.route->action_count() == b.route->action_count(),
              "determinism: same action count");
        bool same = a.route->action_count() == b.route->action_count();
        for (std::size_t i = 0; same && i < a.route->actions().size(); ++i)
            if (a.route->actions()[i].action() != b.route->actions()[i].action())
                same = false;
        check(same, "determinism: byte-identical action vector across runs");
    } else {
        check(!a.route.has_value() && !b.route.has_value(),
              "determinism: same route presence across runs");
    }
}

// ---- deterministic expansion cap -> Deadline ---------------------------------

void deadline_cap() {
    const std::vector<int> map(9, 0);  // 1x9 corridor
    const OrientedTopology t = build_topo(1, 9, map);
    const OrientedAStar planner(t);
    const int d = 3;

    const RouteRequest req(boundary_robot(0, atlas::kEast, d), 8);

    const RouteResult capped = planner.find_route(req, /*max_expansions=*/1);
    check(capped.status == RouteStatus::Deadline, "deadline: tiny cap yields Deadline");
    check(!capped.route.has_value(), "deadline: no route on Deadline");
    const RouteResult capped2 = planner.find_route(req, 1);
    check(capped2.status == RouteStatus::Deadline, "deadline: Deadline is deterministic");

    const RouteResult lifted = planner.find_route(req, /*max_expansions=*/0);
    check(lifted.status == RouteStatus::Found, "deadline: unlimited cap yields Found");
    if (lifted.route)
        check(lifted.route->action_tick_cost() == 8 * d, "deadline: unlimited cost is 8*FW*d");

    const RouteResult big = planner.find_route(req, /*max_expansions=*/10000);
    check(big.status == RouteStatus::Found, "deadline: generous cap yields Found");
}

// ---- corrupt requests are rejected -------------------------------------------

void invalid_requests_throw() {
    const std::vector<int> map = {0, 1, 0};  // 1x3, wall at 1
    const OrientedTopology t = build_topo(1, 3, map);
    const OrientedAStar planner(t);

    auto throws = [&](const RouteRequest& req) {
        try {
            planner.find_route(req);
        } catch (const std::invalid_argument&) {
            return true;
        } catch (...) {
            return false;
        }
        return false;
    };

    check(throws(RouteRequest(boundary_robot(1, atlas::kEast, 3), 0)),
          "invalid: start on a wall cell throws");
    check(throws(RouteRequest(boundary_robot(0, atlas::kEast, 3), 99)),
          "invalid: goal out of range throws");
    check(throws(RouteRequest(boundary_robot(0, atlas::kEast, 0), 2)),
          "invalid: d < 1 throws");
    check(throws(RouteRequest(committed_robot(0, atlas::kEast, Act::W, 1, 3), 2)),
          "invalid: committed non-motion (mid-W) throws");
}

}  // namespace

// Finding 5: a single A* must stop at the wall-clock budget, not only at
// max_expansions. An unreachable goal on a large map exhausts thousands of states
// without a wall; with an EXPIRED wall the search returns Deadline at the first poll.
void wall_deadline_stops_a_single_search() {
    const int rows = 30, cols = 30, d = 3;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    map[1] = 1;                                  // r0c1 obstacle
    map[static_cast<std::size_t>(cols)] = 1;      // r1c0 obstacle -> isolates cell 0
    const OrientedTopology t = build_topo(rows, cols, map);
    const OrientedAStar planner(t);
    const RouteRequest req(boundary_robot(rows * cols / 2 + cols / 2, atlas::kEast, d),
                           /*goal_cell=*/0);  // isolated -> unreachable

    const RouteResult no_wall = planner.find_route(req);
    check(no_wall.status == RouteStatus::Unreachable,
          "wall: an unreachable goal exhausts the component without a wall");
    check(no_wall.stats.expansions > 256,
          "wall: the exhausting search really exceeds the 256-expansion poll");

    const atlas::Deadline expired = atlas::Deadline::create(
        /*start=*/0, /*budget=*/100, /*margin=*/5,
        atlas::ClockFn([] { return 1000000LL; }));
    const RouteResult walled = planner.find_route(req, /*max_expansions=*/0, &expired);
    check(walled.status == RouteStatus::Deadline,
          "wall: an expired wall returns Deadline before exhausting the search");
    check(walled.stats.expansions <= no_wall.stats.expansions,
          "wall: the wall stops the search no later than exhaustion");
}


// -------------------------------------------------------- THE PRICED ROUTE (the reference's) --
// A shortest path drives straight into oncoming traffic. That is not a hypothesis: it is why
// supplying MORE of atlas's big-map routes LOWERED throughput monotonically on both large maps
// (evidence/route_supply_kill/), and why a robot carrying one of them does worse than a robot
// navigating blind on the Manhattan bound. The reference's route is not a shortest path -- it is
// the cheapest path GIVEN THE TRAFFIC (default_planner/search.cpp:110-121).
//
// Two corridors, equal length. The top one is jammed with robots coming the other way; the bottom
// one is empty. An unpriced A* is indifferent (it breaks the tie by hash); a priced one must take
// the empty corridor. And lambda = 0 must reproduce the unpriced search EXACTLY -- that is what
// makes the A/B one number instead of two planners.
void priced_route_avoids_the_oncoming_corridor() {
    // 5 x 7. Row 1 and row 3 are corridors; row 2 is wall except at the ends.
    //   col:  0 1 2 3 4 5 6
    //   r0:   @ @ @ @ @ @ @
    //   r1:   . . . . . . .     <- TOP corridor (will be jammed with westbound traffic)
    //   r2:   . @ @ @ @ @ .     <- only the two ends connect the corridors
    //   r3:   . . . . . . .     <- BOTTOM corridor (empty)
    //   r4:   @ @ @ @ @ @ @
    const int rows = 5, cols = 7;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    auto at = [cols](int r, int c) { return r * cols + c; };
    for (int c = 0; c < cols; ++c) { map[at(0, c)] = 1; map[at(4, c)] = 1; }
    for (int c = 1; c < cols - 1; ++c) map[at(2, c)] = 1;

    const OrientedTopology topo = build_topo(rows, cols, map);
    const OrientedAStar planner(topo);

    // The fleet: 6 robots streaming WEST along the TOP corridor, straight at us.
    atlas::EdgePriceBuilder b(rows * cols);
    std::vector<int> westbound;
    for (int c = cols - 1; c >= 0; --c) westbound.push_back(at(1, c));
    for (int i = 0; i < 6; ++i) b.add_path(westbound, cols);
    const auto snap = b.seal(/*pmax=*/1000, atlas::PriceMode::kHeadOnAndCrowd);

    // Us: at the west end (0,0)->(1,0), heading EAST to the east end (1,6).
    const RobotState start = boundary_robot(at(1, 0), atlas::kEast, /*d=*/3);
    const RouteRequest req(start, at(1, cols - 1));

    const auto cells_of = [rows, cols](const atlas::RouteResult& r) {
        return r.route.has_value() ? atlas::route_cells(*r.route, rows, cols) : std::vector<int>{};
    };

    // 1. UNPRICED -- and lambda = 0 must be BYTE-IDENTICAL to it.
    const atlas::RouteResult plain = planner.find_route(req);
    OrientedAStar::RoutePrice zero;
    zero.snapshot = snap.get();
    zero.lambda = 0;
    const atlas::RouteResult lambda0 = planner.find_route(req, 0, nullptr, nullptr, &zero);
    check(plain.status == atlas::RouteStatus::Found, "priced: the unpriced route exists");
    check(cells_of(plain) == cells_of(lambda0),
          "priced: lambda=0 reproduces the unpriced route EXACTLY -- the A/B is one number");

    // 2. PRICED -- it must leave the jammed corridor. Every cell of the top corridor carries
    //    6 westbound robots; the bottom corridor carries none.
    OrientedAStar::RoutePrice priced;
    priced.snapshot = snap.get();
    priced.lambda = 1;
    const atlas::RouteResult avoid = planner.find_route(req, 0, nullptr, nullptr, &priced);
    check(avoid.status == atlas::RouteStatus::Found, "priced: a priced route still exists");
    const std::vector<int> pc = cells_of(avoid);
    int top = 0, bottom = 0;
    for (const int c : pc) {
        if (c / cols == 1) ++top;
        if (c / cols == 3) ++bottom;
    }
    check(bottom > top,
          "priced: the route LEAVES the oncoming corridor for the empty one");
    // And the unpriced route did NOT -- otherwise the test proves nothing about the price.
    int ptop = 0;
    for (const int c : cells_of(plain)) if (c / cols == 1) ++ptop;
    check(ptop > 0, "priced: the UNPRICED route drives straight down the jammed corridor");

    // 3. SELF-EXCLUSION, end to end. Deposit OUR OWN eastbound route into the field too -- as the
    //    fleet-wide snapshot really would -- and hand the search its own SelfFlow. It must still
    //    route exactly as if only the other six existed: a robot is never repelled by itself.
    atlas::EdgePriceBuilder b2(rows * cols);
    for (int i = 0; i < 6; ++i) b2.add_path(westbound, cols);
    std::vector<int> mine;
    for (int c = 0; c < cols; ++c) mine.push_back(at(1, c));   // our own top-corridor route
    b2.add_path(mine, cols);
    const auto snap2 = b2.seal(/*pmax=*/1000, atlas::PriceMode::kHeadOnAndCrowd);
    const atlas::SelfFlow self(mine, cols);

    OrientedAStar::RoutePrice excluded;
    excluded.snapshot = snap2.get();
    excluded.self = &self;
    excluded.lambda = 1;
    const atlas::RouteResult with_self = planner.find_route(req, 0, nullptr, nullptr, &excluded);
    check(cells_of(with_self) == pc,
          "priced: subtracting our own route reproduces the world in which we were never in it");

    OrientedAStar::RoutePrice charged;
    charged.snapshot = snap2.get();
    charged.lambda = 1;
    const atlas::RouteResult self_charged = planner.find_route(req, 0, nullptr, nullptr, &charged);
    check(self_charged.status == atlas::RouteStatus::Found,
          "priced: even the self-charging search returns SOMETHING (it is wrong, not broken)");
}


// ------------------------------------------- GAUSS-SEIDEL: robot i+1 SEES robot i's new route --
// This is the property that separates an equilibrium from a stampede, and it is the one atlas's
// immutable snapshot cannot have.
//
// Two robots, same start, same goal, two equal-length corridors. Under a SHARED SNAPSHOT they both
// read the same flow, both see the same empty corridor, and both take it -- a stampede, and it is
// exactly what was measured: pricing routes off a snapshot made the fleet MORE concentrated
// (busiest 1% of cells 10.87% -> 12.60%).
//
// Under GAUSS-SEIDEL, robot A's route is DEPOSITED before robot B searches. B then sees A in the
// corridor A chose, and takes the other one. Two robots, two corridors.
void gauss_seidel_makes_the_second_robot_see_the_first() {
    const int rows = 5, cols = 7;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    auto at = [cols](int r, int c) { return r * cols + c; };
    for (int c = 0; c < cols; ++c) { map[at(0, c)] = 1; map[at(4, c)] = 1; }
    for (int c = 1; c < cols - 1; ++c) map[at(2, c)] = 1;   // rows 1 and 3 are the two corridors

    const OrientedTopology topo = build_topo(rows, cols, map);
    const OrientedAStar planner(topo);
    const RobotState start = boundary_robot(at(1, 0), atlas::kEast, /*d=*/3);
    const RouteRequest req(start, at(1, cols - 1));
    const auto cells_of = [rows, cols](const atlas::RouteResult& r) {
        return r.route.has_value() ? atlas::route_cells(*r.route, rows, cols) : std::vector<int>{};
    };
    const auto uses_row = [cols](const std::vector<int>& p, int row) {
        int n = 0;
        for (const int c : p) if (c / cols == row) ++n;
        return n;
    };

    atlas::LiveFlow flow(rows * cols);

    // ROBOT A searches an EMPTY world and takes some corridor.
    OrientedAStar::RoutePrice pa;
    pa.live = &flow; pa.lambda = 1; pa.pmax = 1000; pa.mode = atlas::PriceMode::kHeadOnAndCrowd;
    const std::vector<int> a = cells_of(planner.find_route(req, 0, nullptr, nullptr, &pa));
    check(!a.empty(), "gs: robot A finds a route");

    // AND HERE IS THE ARITHMETIC THAT MATTERS, discovered by this test failing.
    //
    // A and B travel the SAME WAY. head_on = (flow[u][d] + 1) * flow[v][opposite(d)] is therefore
    // ZERO -- there is no oncoming traffic, and the reference means that: "a busy one-way lane is not
    // a problem; a contested two-way corridor is." The ONLY term that can separate two robots going
    // the same direction is the CROWD term, and it is vertex_flow(v) / 2 with INTEGER division.
    //
    // So ONE prior robot deters nobody: 1/2 == 0. The corridor is free.
    //
    // That is not a bug in the test. It is the mechanism, and it is very likely why the price does
    // not spread the fleet on fulfill -- where every robot heading to a goal flows the SAME WAY, so
    // head_on is structurally zero and the only active term is the one that was deliberately halved
    // because it once collapsed a fleet.
    check(flow.price(a[0], a[1], /*dir=*/0, /*pmax=*/1000, atlas::PriceMode::kHeadOnAndCrowd) == 0,
          "gs: an EMPTY corridor is free");
    flow.add_path(a, cols);
    check(flow.price(a[0], a[1], 0, 1000, atlas::PriceMode::kHeadOnAndCrowd) == 0,
          "gs: ONE robot ahead of you, going YOUR WAY, costs NOTHING -- head_on is 0 and 1/2 is 0");

    // Four robots deep, the crowd term finally bites (4/2 == 2), and only then can a second robot be
    // pushed off. Deposit three more, so the world B searches is one A's search never saw.
    for (int i = 0; i < 3; ++i) flow.add_path(a, cols);

    // ROBOT B searches THE SAME query -- but the world now contains A.
    OrientedAStar::RoutePrice pb;
    pb.live = &flow; pb.lambda = 1; pb.pmax = 1000; pb.mode = atlas::PriceMode::kHeadOnAndCrowd;
    const std::vector<int> b = cells_of(planner.find_route(req, 0, nullptr, nullptr, &pb));
    check(!b.empty(), "gs: robot B finds a route");

    const int a_top = uses_row(a, 1), b_top = uses_row(b, 1);
    const int a_bot = uses_row(a, 3), b_bot = uses_row(b, 3);
    const bool a_took_top = a_top > a_bot;
    const bool b_took_top = b_top > b_bot;
    check(a_took_top != b_took_top,
          "gs: robot B takes the OTHER corridor -- it saw robot A's route, which is the whole point");

    // AND THE CONTROL: with the SAME query against an EMPTY flow both times -- a Jacobi snapshot --
    // both robots make the same choice. That is the stampede, and it must be reproducible here or
    // the test above proves nothing about Gauss-Seidel.
    atlas::LiveFlow empty(rows * cols);
    OrientedAStar::RoutePrice pj;
    pj.live = &empty; pj.lambda = 1; pj.pmax = 1000; pj.mode = atlas::PriceMode::kHeadOnAndCrowd;
    const std::vector<int> j1 = cells_of(planner.find_route(req, 0, nullptr, nullptr, &pj));
    const std::vector<int> j2 = cells_of(planner.find_route(req, 0, nullptr, nullptr, &pj));
    check(j1 == j2,
          "gs: against an UNCHANGED flow both robots choose identically -- that is the stampede");

    // remove_path must undo add_path exactly, or the sweep leaks flow into the next window. FOUR
    // deposits, four withdrawals -- the sweep does exactly this, once per robot, every window.
    for (int i = 0; i < 4; ++i) flow.remove_path(a, cols);
    for (int c = 0; c < rows * cols; ++c) {
        for (int dd = 0; dd < 4; ++dd) {
            if (flow.out_flow(c, dd) != 0) {
                check(false, "gs: remove_path did not undo add_path -- the sweep leaks flow");
                return;
            }
        }
    }
    check(true, "gs: remove_path undoes add_path exactly");
}

// ------------------------------------------------- EDIT B: lane-aware forward edge (route lanes) --
// The reference prices every FORWARD step; atlas ports that to (cell, orientation) space. EDIT B
// adds a STATIC lane bias to the forward edge via RoutePrice.lanes/lane_penalty: a wrong-way
// forward costs d + penalty*d (TICK units -- penalty*d matches the congestion convention p*lambda*d,
// so a wrong-way step ties a `penalty`-cell detour). lanes==nullptr || penalty<=0 -> byte-identical
// to the unpriced search. Fixture: 7x9 warehouse, row0 aisle=East(0), row2=West(2) (probed).
namespace lane_route {
constexpr int kR = 7, kC = 9;
std::vector<int> warehouse() {
    std::vector<int> m(static_cast<std::size_t>(kR) * kC, 0);
    for (int r : {1, 3, 5})
        for (int c = 2; c <= 6; ++c) m[static_cast<std::size_t>(r * kC + c)] = 1;
    return m;
}
std::vector<int> cells_of(const atlas::RouteResult& r) {
    return r.route.has_value() ? atlas::route_cells(*r.route, kR, kC) : std::vector<int>{};
}
int uses_row(const std::vector<int>& p, int row) {
    int n = 0;
    for (const int c : p)
        if (c / kC == row) ++n;
    return n;
}
}  // namespace lane_route

// (i) two equal-length corridors: a lane-priced search must LEAVE the against-flow corridor
// (row0, East) for the with-flow one (row2, West). PROBED: the unpriced baseline drives down
// row0, so the switch is the lane term deciding the PATH, not merely the pop order.
void lane_route_takes_the_with_flow_corridor() {
    using namespace lane_route;
    std::vector<int> map = warehouse();
    const OrientedTopology t = build_topo(kR, kC, map);
    const OrientedAStar planner(t);
    const atlas::GridView grid{kR, kC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    check(lanes.corridor_cells() > 0 && lanes.alternating(), "lane-i: the warehouse actually lanes");
    check(lanes.lane_of(4) == 0 && lanes.lane_of(2 * kC + 4) == 2, "lane-i: row0=East, row2=West");
    // Westbound (1,8)->(1,0): via row0 = AGAINST (5 wrong-way steps), via row2 = with flow.
    const RouteRequest req(boundary_robot(1 * kC + 8, atlas::kWest, 3), 1 * kC + 0);
    const atlas::RouteResult plain = planner.find_route(req);
    check(plain.status == atlas::RouteStatus::Found, "lane-i: unpriced route exists");
    const std::vector<int> pc0 = cells_of(plain);
    check(uses_row(pc0, 0) > uses_row(pc0, 2), "lane-i: the UNPRICED route drives down row0 (against)");
    OrientedAStar::RoutePrice p;
    p.lanes = &lanes;
    p.lane_penalty = 100;  // lambda stays 0, no snapshot: a PURE lane test
    const atlas::RouteResult avoid = planner.find_route(req, 0, nullptr, nullptr, &p);
    check(avoid.status == atlas::RouteStatus::Found, "lane-i: a lane-priced route still exists");
    const std::vector<int> pc = cells_of(avoid);
    check(uses_row(pc, 2) > uses_row(pc, 0),
          "lane-i: the lane-priced route LEAVES the against corridor for the with-flow one");
    check(replay_strict(t, req.start(), *avoid.route, 1 * kC + 0), "lane-i: the with-flow route replays to goal");
}

// (ii) byte-identity: penalty==0 OR lanes==nullptr reduces the search EXACTLY to unpriced --
// same cell path AND identical expansion/generation counts. Guards the OFF arm and orz/iron.
void lane_penalty_zero_or_null_is_byte_identical() {
    using namespace lane_route;
    std::vector<int> map = warehouse();
    const OrientedTopology t = build_topo(kR, kC, map);
    const OrientedAStar planner(t);
    const atlas::GridView grid{kR, kC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    const RouteRequest req(boundary_robot(1 * kC + 8, atlas::kWest, 3), 1 * kC + 0);
    const atlas::RouteResult plain = planner.find_route(req);
    OrientedAStar::RoutePrice p0;
    p0.lanes = &lanes;
    p0.lane_penalty = 0;  // lanes set but penalty 0 -> off
    const atlas::RouteResult z = planner.find_route(req, 0, nullptr, nullptr, &p0);
    check(cells_of(plain) == cells_of(z), "lane-ii: penalty=0 reproduces the unpriced cell path exactly");
    check(plain.stats.expansions == z.stats.expansions, "lane-ii: penalty=0 is byte-identical in expansions");
    check(plain.stats.generated == z.stats.generated, "lane-ii: penalty=0 is byte-identical in generated");
    OrientedAStar::RoutePrice pn;
    pn.lanes = nullptr;
    pn.lane_penalty = 100;  // null lanes -> off despite the penalty
    const atlas::RouteResult n = planner.find_route(req, 0, nullptr, nullptr, &pn);
    check(cells_of(plain) == cells_of(n), "lane-ii: lanes=nullptr reproduces the unpriced cell path exactly");
    check(plain.stats.expansions == n.stats.expansions, "lane-ii: lanes=nullptr is byte-identical in expansions");
}

// (iii) a rotation (CR/CCR) is NEVER charged a lane cost: from==to -> dir<0 -> 0. A reverse-in-place
// then drive-against route keeps the SAME actions; only the against FORWARD steps are surcharged.
void lane_charges_forward_only_rotation_is_free() {
    using namespace lane_route;
    std::vector<int> map = warehouse();
    const OrientedTopology t = build_topo(kR, kC, map);
    const OrientedAStar planner(t);
    const atlas::GridView grid{kR, kC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    // Row0 (East lane): (0,6) facing EAST, goal (0,2). Optimal = reverse in place (2 turns) + 4 FW west.
    const RouteRequest req(boundary_robot(0 * kC + 6, atlas::kEast, 3), 0 * kC + 2);
    const atlas::RouteResult plain = planner.find_route(req);
    check(plain.status == atlas::RouteStatus::Found, "lane-iii: baseline reverse-then-west route exists");
    check(count_act(*plain.route, atlas::Act::FW) == 4, "lane-iii: 4 FW (col6->col2)");
    check(count_act(*plain.route, atlas::Act::CR) + count_act(*plain.route, atlas::Act::CCR) == 2,
          "lane-iii: reverses with exactly 2 rotations");
    const int penalty = 1;  // small: the against corridor stays optimal, no reroute
    OrientedAStar::RoutePrice p;
    p.lanes = &lanes;
    p.lane_penalty = penalty;
    const atlas::RouteResult pr = planner.find_route(req, 0, nullptr, nullptr, &p);
    check(pr.status == atlas::RouteStatus::Found, "lane-iii: lane-priced route exists");
    bool same = plain.route->action_count() == pr.route->action_count();
    for (std::size_t i = 0; same && i < plain.route->actions().size(); ++i)
        if (plain.route->actions()[i].action() != pr.route->actions()[i].action()) same = false;
    check(same, "lane-iii: the lane-priced route keeps the SAME actions (only its cost changes)");
    check(pr.route->action_tick_cost() == plain.route->action_tick_cost() + 4 * penalty * 3,
          "lane-iii: cost = base + 4*penalty*d; the 2 CR/CCR add ZERO lane cost");
}

// (iv) a bias, not a ban: a goal whose ONLY path runs against a lane is still Found, even at an
// astronomical penalty. avoid_cells removes the with-flow alternative so the discrimination is real.
void lane_reachable_only_against_is_still_found() {
    using namespace lane_route;
    std::vector<int> map = warehouse();
    const OrientedTopology t = build_topo(kR, kC, map);
    const OrientedAStar planner(t);
    const atlas::GridView grid{kR, kC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    // Forbid the row1 band cells that let the robot escape row0, so the ONLY path (0,6)->(0,2)
    // is straight WEST along row0 -- against the East lane.
    const std::vector<int> avoid = {1 * kC + 0, 1 * kC + 1, 1 * kC + 7, 1 * kC + 8};
    const RouteRequest req(boundary_robot(0 * kC + 6, atlas::kEast, 3), 0 * kC + 2);
    const atlas::RouteResult off = planner.find_route(req, 0, nullptr, &avoid, nullptr);
    check(off.status == atlas::RouteStatus::Found, "lane-iv: unlaned, the against-only corridor is reachable");
    OrientedAStar::RoutePrice p;
    p.lanes = &lanes;
    p.lane_penalty = 1000000;
    const atlas::RouteResult on = planner.find_route(req, 0, nullptr, &avoid, &p);
    check(on.status == atlas::RouteStatus::Found,
          "lane-iv: reachable-only-against-a-lane is STILL Found at penalty 1e6 -- a bias, not a ban");
    check(on.route.has_value() && replay_strict(t, req.start(), *on.route, 0 * kC + 2),
          "lane-iv: the against-flow route actually reaches the goal");
}

int main() {
    priced_route_avoids_the_oncoming_corridor();
    gauss_seidel_makes_the_second_robot_see_the_first();
    lane_route_takes_the_with_flow_corridor();
    lane_penalty_zero_or_null_is_byte_identical();
    lane_charges_forward_only_rotation_is_free();
    lane_reachable_only_against_is_still_found();
    straight_route();
    one_turn_route();
    wall_deadline_stops_a_single_search();
    two_turn_route();
    rotate_then_forward_optimum();
    obstacle_detour_row_wrap_trap();
    unreachable_cases();
    goal_at_start();
    post_commit_mid_fw();
    post_commit_fw_lands_on_goal();
    post_commit_mid_cr();
    post_commit_mid_ccr();
    exhaustive_optimum();
    d_scaling();
    deterministic_repeat();
    deadline_cap();
    invalid_requests_throw();

    if (g_fail != 0) {
        std::fprintf(stderr, "oriented_astar: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("oriented_astar: OK (%d checks)\n", g_checks);
    return 0;
}
