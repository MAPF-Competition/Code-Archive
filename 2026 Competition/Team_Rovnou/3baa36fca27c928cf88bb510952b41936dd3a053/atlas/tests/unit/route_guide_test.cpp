// P7 RED -- THE BOUND HAS LOCAL MINIMA; THE ROUTE DOES NOT.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (measured, orz-1800 and iron-mini). Above the large-map switch
// no per-errand distance field can exist (orz is 978k cells, iron 3.4M, one distinct
// errand per robot), so PIBT ranked its five candidate cells with the MANHATTAN bound.
// A bound is admissible, which makes it safe for A* -- and useless for a GREEDY cell
// ranking, because it has local minima that a true distance does not. Standing against
// the face of a wall with the errand behind it, EVERY neighbour scores at least as far
// as staying put, so the robot holds. Forever. MEASURED on orz: 99% of rankings used
// the bound, and 60% of ALL robot-steps held with "no neighbour is any closer".
//
// The reference planner does not rank against the errand on a big map -- it ranks
// against the agent's own TRAJECTORY. RouteGuide is that: a BFS seeded from every cell
// of the robot's route at once, each seed carrying its remaining path length, so
//     h(cell) = steps to the nearest route cell + that cell's remaining route.
// Every score is backed by a real path, so a strictly-better neighbour always exists
// until the robot arrives.
//
// The map (5x7). A U: the errand sits directly ABOVE the robot, one row up, but a wall
// spans between them; the only way is around the right end. Manhattan says "up" -- and
// "up" is a wall, so every legal neighbour (left/right/down) scores WORSE than standing
// still, and the greedy ranking holds. That is the orz trap, in miniature.
//
//   col:  0 1 2 3 4 5 6
//   row0  . . . . . . .
//   row1  . . G . . . .      G = errand (cell 8)
//   row2  @ @ @ @ @ @ .      wall, open only at col 6
//   row3  . . R . . . .      R = robot  (cell 23)
//   row4  . . . . . . .
//
// Properties pinned here:
//   1. TRAP: Manhattan ranks the robot's own cell no worse than any legal neighbour --
//      the greedy layer holds. (This is the assertion that proves the trap is real.)
//   2. ESCAPE: with the route installed, a strictly better neighbour EXISTS, and it is
//      the one that heads for the gap -- the ranking has no local minimum.
//   3. ON-ROUTE: a robot standing on its route scores exactly its remaining path, and
//      the query settles without expanding the map.
//   4. OFF-ROUTE: a robot pushed off its route is guided back (cost + togo).
//   5. NO ROUTE / SPENT BUDGET: answers kUnknown, so the caller falls back coherently.
//   6. STABILITY: re-installing the SAME path keeps the settled field (no rebuild).
#include <cstdio>
#include <vector>

#include "geom/box_motion.h"
#include "joint/route_guide.h"
#include "route/lane_field.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

constexpr int kRows = 5;
constexpr int kCols = 7;
constexpr int kRobotCell = 3 * kCols + 2;  // 23
constexpr int kGoalCell = 1 * kCols + 2;   // 9  -- directly two rows above the robot

std::vector<int> make_map() {
    std::vector<int> m(static_cast<std::size_t>(kRows) * kCols, 0);
    for (int c = 0; c < 6; ++c) m[static_cast<std::size_t>(2 * kCols + c)] = 1;  // wall
    return m;
}

int manhattan(int a, int b) {
    const int dr = (a / kCols) - (b / kCols);
    const int dc = (a % kCols) - (b % kCols);
    return (dr < 0 ? -dr : dr) + (dc < 0 ? -dc : dc);
}

std::vector<int> legal_neighbours(const std::vector<int>& map, int c) {
    std::vector<int> out;
    const int row = c / kCols;
    const int col = c % kCols;
    if (col + 1 < kCols) out.push_back(c + 1);
    if (row + 1 < kRows) out.push_back(c + kCols);
    if (col - 1 >= 0) out.push_back(c - 1);
    if (row - 1 >= 0) out.push_back(c - kCols);
    std::vector<int> free_out;
    for (const int n : out) {
        if (map[static_cast<std::size_t>(n)] != 1) free_out.push_back(n);
    }
    return free_out;
}

// The route the robot's A* would return: right along row 3 to the gap at col 6, up
// through the gap, then left along row 1 to the errand. Errand LAST.
std::vector<int> u_route() {
    std::vector<int> p;
    for (int col = 2; col <= 6; ++col) p.push_back(3 * kCols + col);  // row3: 23..27
    p.push_back(2 * kCols + 6);                                       // the gap: 20
    p.push_back(1 * kCols + 6);                                       // row1 right: 13
    for (int col = 5; col >= 2; --col) p.push_back(1 * kCols + col);  // row1: 12..9
    return p;
}

// 1: the trap is REAL. Under Manhattan the robot's own cell is a local minimum.
void test_manhattan_is_a_local_minimum() {
    const std::vector<int> map = make_map();
    const int h_own = manhattan(kRobotCell, kGoalCell);
    bool any_better = false;
    for (const int n : legal_neighbours(map, kRobotCell)) {
        if (manhattan(n, kGoalCell) < h_own) any_better = true;
    }
    check(!any_better,
          "Manhattan: NO legal neighbour beats standing still -- the greedy layer holds");
}

// 2 + 3: the route escapes the trap, and an on-route robot settles at its remaining path.
void test_route_guide_escapes() {
    const std::vector<int> map = make_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::RouteGuide g(grid, 4);
    const std::vector<int> path = u_route();
    g.set_path(0, path);
    g.begin_window(100000);

    const int h_own = g.distance(0, kRobotCell);
    check(h_own == static_cast<int>(path.size()) - 1,
          "on-route: h == the robot's REMAINING PATH LENGTH");

    int best = h_own;
    int best_cell = kRobotCell;
    for (const int n : legal_neighbours(map, kRobotCell)) {
        const int h = g.distance(0, n);
        if (h < best) {
            best = h;
            best_cell = n;
        }
    }
    check(best < h_own, "route guide: a STRICTLY BETTER neighbour exists -- no local minimum");
    check(best_cell == kRobotCell + 1,
          "route guide: the better neighbour is the one heading for the gap (right)");
}

// 4: a robot pushed OFF its route is guided back, cost + remaining path.
void test_off_route_is_guided_back() {
    const std::vector<int> map = make_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::RouteGuide g(grid, 4);
    const std::vector<int> path = u_route();
    g.set_path(0, path);
    g.begin_window(100000);

    const int pushed = 4 * kCols + 2;  // one row BELOW the route, same column
    const int h_pushed = g.distance(0, pushed);
    const int h_on = g.distance(0, kRobotCell);
    check(h_pushed == h_on + 1, "off-route: h == 1 step back to the route + its remaining path");
    check(g.distance(0, kRobotCell + 1) < h_pushed,
          "off-route: stepping back toward the route strictly improves");
}

// 5: no route, or a spent budget, answers kUnknown -- the caller falls back COHERENTLY.
void test_unknown_paths() {
    const std::vector<int> map = make_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::RouteGuide g(grid, 4);
    g.begin_window(100000);
    check(!g.has_path(1), "a robot with no route has no path");
    check(g.distance(1, kRobotCell) == atlas::GoalDistance::kUnknown,
          "no route -> kUnknown (never a fabricated distance)");

    g.set_path(2, u_route());
    g.begin_window(0);  // budget spent
    const int off = 4 * kCols + 0;  // needs expansion to settle
    check(g.distance(2, off) == atlas::GoalDistance::kUnknown,
          "budget spent -> kUnknown rather than an unbudgeted expansion");
    check(g.distance(2, kRobotCell) >= 0,
          "an already-seeded route cell still answers with no budget at all");
}

// 6: re-installing the same route keeps the settled field.
void test_same_path_is_a_noop() {
    const std::vector<int> map = make_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::RouteGuide g(grid, 4);
    g.set_path(0, u_route());
    g.begin_window(100000);
    (void)g.distance(0, 4 * kCols + 0);  // force expansion
    const long long spent = g.cells_expanded();

    g.set_path(0, u_route());  // identical
    g.begin_window(100000);
    (void)g.distance(0, 4 * kCols + 0);
    check(g.cells_expanded() == spent,
          "re-installing the SAME route expands nothing -- the field amortises");

    std::vector<int> other = u_route();
    other.pop_back();
    g.set_path(0, other);  // different
    g.begin_window(100000);
    (void)g.distance(0, 4 * kCols + 0);
    check(g.cells_expanded() > spent, "a CHANGED route rebuilds the field");
}

// ---- EDIT A: lane-aware d2p (LORR_ATLAS_ROUTE_LANES) --------------------------
// A route ranked against a lane-BLIND d2p freezes: PIBT scores h + turn + lane, and a
// robot on a route whose next step is wrong-way sees that cell at h(own)-1 while PIBT adds
// +penalty, so h(own)-1+2 > h(own) and WAITING wins -- held_no_better_cell (measured
// 1,097,726 on fulfill). The fix mirrors the shipped goal_distance field: grow the d2p over
// the lane-weighted graph (a wrong-way edge weighs 1+penalty), so the field PRE-PAYS the +2
// and PIBT's local term neutralises instead of freezing. penalty<=0 / no lanes -> the exact
// unit-cost BFS, byte-identical (orz/iron and the OFF arm are unchanged).
//
// Fixture: 7x9 warehouse, shelves at rows{1,3,5} cols2..6. PROBED lane painting (emergent
// from corridor ORDINAL parity, NOT row parity): row0 aisle=East(0), row2=West(2), row4=East,
// row6=West. The lane_of() guards below fail loudly if the fixture ever stops laning that way.
constexpr int kwR = 7, kwC = 9;
std::vector<int> make_warehouse() {
    std::vector<int> m(static_cast<std::size_t>(kwR) * kwC, 0);
    for (int r : {1, 3, 5})
        for (int c = 2; c <= 6; ++c) m[static_cast<std::size_t>(r * kwC + c)] = 1;
    return m;
}

// (i) a wrong-way route edge weighs 1+penalty in CELL units; a with-flow edge weighs 1.
void test_wrong_way_edge_drops_d2p_by_one_plus_penalty() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    check(lanes.alternating(), "warehouse fixture must lane (else the test is vacuous)");
    check(lanes.lane_of(4) == 0, "row0 aisle flows EAST (dir 0)");
    const int p = 2;
    check(lanes.cost(4, 2, p) == 2, "leaving cell 4 WEST is against the East lane");
    check(lanes.cost(2, 0, p) == 0, "leaving cell 2 EAST is with the lane");
    // WRONG-WAY route 4->3->2 walks WEST along the East lane; each edge weighs 1+p=3.
    atlas::RouteGuide g(grid, 1);
    g.set_lanes(&lanes, p);  // must precede set_path
    g.set_path(0, {4, 3, 2});
    g.begin_window(100000);
    check(g.distance(0, 2) == 0, "goal togo 0");
    check(g.distance(0, 3) == 3, "one wrong-way edge from goal = 1+penalty");
    check(g.distance(0, 4) == 6, "two wrong-way edges = 2*(1+penalty)");
    check(g.distance(0, 4) - g.distance(0, 3) == 1 + p,
          "a wrong-way step drops d2p by exactly 1+penalty");
    // WITH-FLOW contrast 2->3->4 East along the East lane; each edge weighs 1.
    atlas::RouteGuide gf(grid, 1);
    gf.set_lanes(&lanes, p);
    gf.set_path(0, {2, 3, 4});
    gf.begin_window(100000);
    check(gf.distance(0, 4) == 0 && gf.distance(0, 3) == 1 && gf.distance(0, 2) == 2,
          "with-flow edges weigh 1");
}

// (ii) the net-1 calibration at the RouteGuide level: weighted d2p + PIBT's local +2 makes a
// wrong-way forward beat waiting; unit d2p + the SAME +2 freezes. Same geometry, opposite
// outcome -- that IS the calibration the freeze story turns on.
void test_wrong_way_forward_beats_wait_only_when_weighted() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    check(lanes.lane_of(4) == 0, "row0 EAST");
    const int p = 2;
    const long long pibt_lane = lanes.cost(4, 2, p);  // PIBT's own +2, UNCHANGED by EDIT A
    check(pibt_lane == 2, "PIBT charges +2 to the wrong-way step 4->3");
    // WEIGHTED d2p pre-pays the +2 so forward NEUTRALISES instead of freezing.
    atlas::RouteGuide gw(grid, 1);
    gw.set_lanes(&lanes, p);
    gw.set_path(0, {4, 3, 2});
    gw.begin_window(100000);
    const int own_w = gw.distance(0, 4);
    const int fwd_w = gw.distance(0, 3);
    check(own_w == 6 && fwd_w == 3, "weighted: own R=6, wrong-way next R-(1+p)=3");
    check(fwd_w + pibt_lane < own_w, "UNFREEZE: (R-3)+2 = R-1 < R -> forward beats wait");
    // UNIT (today): set_lanes never called -> reproduce the freeze the fix removes.
    atlas::RouteGuide gu(grid, 1);
    gu.set_path(0, {4, 3, 2});
    gu.begin_window(100000);
    const int own_u = gu.distance(0, 4);
    const int fwd_u = gu.distance(0, 3);
    check(own_u == 2 && fwd_u == 1, "unit: own R=2, next R-1=1");
    check(fwd_u + pibt_lane > own_u, "FREEZE: (R-1)+2 = R+1 > R -> WAIT WINS");
}

// (iii) byte-identity guard: set_lanes never called, AND set_lanes(.,0), both take the exact
// current deque-BFS path -- identical d2p values AND identical cells_expanded. Protects the
// orz/iron and OFF-arm non-regression.
void test_penalty_zero_and_no_lanes_are_byte_identical() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    const std::vector<int> route = {4, 3, 2};
    atlas::RouteGuide gPlain(grid, 1);        // set_lanes never called
    atlas::RouteGuide gZero(grid, 1);
    gZero.set_lanes(&lanes, 0);               // penalty 0 -> weighted()==false
    gPlain.set_path(0, route);
    gZero.set_path(0, route);
    gPlain.begin_window(100000);
    gZero.begin_window(100000);
    check(gPlain.distance(0, 4) == 2 && gPlain.distance(0, 3) == 1 && gPlain.distance(0, 2) == 0,
          "plain unit remaining path");
    for (const int cell : route)
        check(gZero.distance(0, cell) == gPlain.distance(0, cell), "penalty=0 == no-lanes on route");
    const int off = 4 * kwC + 0;  // needs expansion to settle
    const int dp = gPlain.distance(0, off);
    const int dz = gZero.distance(0, off);
    check(dz == dp, "penalty=0 gives byte-identical off-route d2p");
    check(gZero.cells_expanded() == gPlain.cells_expanded(),
          "penalty=0 expands the SAME cells -- the deque BFS is untouched");
}

// (iv) sentinels are identical under weighting: no route -> kUnknown; spent budget on an
// unexpanded cell -> kUnknown (the weighted Dijkstra must NEVER hand back a tentative);
// a seeded cell answers with zero budget; out-of-range -> kUnreachable.
void test_sentinels_unchanged_under_weighting() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    const int p = 2;
    atlas::RouteGuide g(grid, 3);
    g.set_lanes(&lanes, p);
    g.begin_window(100000);
    check(!g.has_path(1), "robot 1 has no route");
    check(g.distance(1, 4) == atlas::GoalDistance::kUnknown, "no route -> kUnknown even weighted");
    g.set_path(2, {4, 3, 2});
    g.begin_window(0);            // budget spent
    const int off = 4 * kwC + 0;  // needs expansion
    check(g.distance(2, off) == atlas::GoalDistance::kUnknown,
          "budget spent -> kUnknown (never a tentative), the caller falls back");
    check(g.distance(2, 4) >= 0, "a seeded route cell still answers with no budget");
    check(g.distance(2, -1) == atlas::GoalDistance::kUnreachable, "cell<0 -> kUnreachable");
    check(g.distance(2, kwR * kwC) == atlas::GoalDistance::kUnreachable, "cell>=rows*cols -> kUnreachable");
}

// (v) a robot shoved OFF its route pays the lane cost of getting back: a wrong-way re-entry
// weighs 1+penalty, a with-flow one weighs 1. Exercises the weighted RELAXATION in
// expand_until (edge is charged for LEAVING the off-route cell toward the route), not just seeding.
void test_pushed_off_route_pays_lane_cost_to_return() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    check(lanes.lane_of(4) == 0, "row0 EAST");
    const int p = 2;
    // A: route ends at 4 (East lane); robot shoved EAST to 5. Coming back 5->4 is WEST = wrong-way.
    atlas::RouteGuide gA(grid, 1);
    gA.set_lanes(&lanes, p);
    gA.set_path(0, {2, 3, 4});
    gA.begin_window(100000);
    check(lanes.cost(5, 2, p) == 2, "leaving 5 WEST is against the lane");
    check(gA.distance(0, 4) == 0, "route end togo 0");
    check(gA.distance(0, 5) == 3, "pushed east: the back-step weighs 1+penalty=3");
    check(gA.distance(0, 5) - gA.distance(0, 4) == 1 + p, "return d2p accounts for the wrong-way lane cost");
    // B: with-flow return costs only 1. Route {3,4,5} East; robot shoved WEST to 2, back 2->3 is EAST = with-flow.
    atlas::RouteGuide gB(grid, 1);
    gB.set_lanes(&lanes, p);
    gB.set_path(0, {3, 4, 5});
    gB.begin_window(100000);
    check(lanes.cost(2, 0, p) == 0, "leaving 2 EAST is with the lane");
    check(gB.distance(0, 3) == 2, "togo at route start");
    check(gB.distance(0, 2) == 3, "pushed west: 1 (with-flow) + togo(3->end)=2 -> 3");
    check(gB.distance(0, 2) - gB.distance(0, 3) == 1, "a with-flow return costs only 1");
    check((gA.distance(0, 5) - gA.distance(0, 4)) - (gB.distance(0, 2) - gB.distance(0, 3)) == p,
          "a wrong-way return exceeds a with-flow return by exactly the penalty");
}

// (vi) V6 regression: the weighted query must NEVER hand back a tentative value, so the answer
// is INDEPENDENT of the order queries arrive in (goal_distance's d(8,8)-then-d(8,7) bug, ported).
// Query the far end first (forcing a partial expansion), then the near cells, and vice versa.
void test_weighted_query_is_order_independent() {
    std::vector<int> map = make_warehouse();
    const atlas::GridView grid{kwR, kwC, &map};
    atlas::LaneField lanes;
    lanes.build(grid);
    const int p = 2;
    // far-first
    atlas::RouteGuide g1(grid, 1);
    g1.set_lanes(&lanes, p);
    g1.set_path(0, {4, 3, 2});
    g1.begin_window(100000);
    const int far1 = g1.distance(0, 4);
    const int mid1 = g1.distance(0, 3);
    const int near1 = g1.distance(0, 2);
    // near-first
    atlas::RouteGuide g2(grid, 1);
    g2.set_lanes(&lanes, p);
    g2.set_path(0, {4, 3, 2});
    g2.begin_window(100000);
    const int near2 = g2.distance(0, 2);
    const int mid2 = g2.distance(0, 3);
    const int far2 = g2.distance(0, 4);
    check(far1 == far2 && mid1 == mid2 && near1 == near2,
          "weighted d2p is order-independent: no query returns a tentative over-estimate");
    check(far1 == 6 && mid1 == 3 && near1 == 0, "and the order-independent values are the true settled ones");
}

}  // namespace

int main() {
    test_manhattan_is_a_local_minimum();
    test_route_guide_escapes();
    test_off_route_is_guided_back();
    test_unknown_paths();
    test_same_path_is_a_noop();
    test_wrong_way_edge_drops_d2p_by_one_plus_penalty();
    test_wrong_way_forward_beats_wait_only_when_weighted();
    test_penalty_zero_and_no_lanes_are_byte_identical();
    test_sentinels_unchanged_under_weighting();
    test_pushed_off_route_pays_lane_cost_to_return();
    test_weighted_query_is_order_independent();

    if (failures != 0) {
        std::printf("route_guide_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("route_guide_test: OK\n");
    return 0;
}
