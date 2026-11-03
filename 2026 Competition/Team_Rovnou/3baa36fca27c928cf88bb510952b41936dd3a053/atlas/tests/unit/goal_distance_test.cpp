// THE WEIGHTED FIELD MUST RETURN THE SHORTEST WEIGHTED DISTANCE. It did not.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT, and it is in a SHIPPED mechanism, not a proposed one.
//
// GoalDistance::distance() returned f.dist[cell] the moment that entry EXISTED. In an unweighted
// BFS that is correct -- first discovery IS the shortest path, which is the whole point of a BFS.
// In a WEIGHTED field it is not: dist[c] is written when c is DISCOVERED, and at that moment it is
// only a tentative upper bound. A cheaper way to c may still be sitting in the frontier. Dijkstra
// settles a cell when it is POPPED as the cheapest thing on the frontier, and only then.
//
// expand_until() knows this -- it says so, at length, and returns `dc` only on the pop. And then
// distance() reaches around it and reads the tentative value straight out of the map.
//
// So every weighted field in this planner has been able to return a distance that is simply too
// large, and PIBT ranks its five candidate cells with exactly that number. The one-way lanes are a
// weighted field. They shipped, at 2.51x, on a field that sometimes lies.
//
// The fix is a SETTLED bit packed into the stored value: tentative on discovery, settled on pop,
// and distance() answers only from a settled entry. The unweighted path marks settled on discovery,
// because there it genuinely is.
#include <cstdio>
#include <vector>

#include "joint/goal_distance.h"
#include "route/edge_price.h"
#include "route/lane_field.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

// A corridor that FORKS: from the goal, one arm is short but EXPENSIVE (it runs against a lane),
// the other is long but FREE. A robot at the far end must be told the price of the cheap-but-long
// way, which is what a Dijkstra settles it at -- and NOT the price of the short-but-costly way,
// which is what it is DISCOVERED at first, because that arm has fewer cells.
//
//   col:  0 1 2 3 4
//   r0    . . . . .
//   r1    . @ @ @ .
//   r2    . . . . .
//
// (2,0) is the goal. (0,4) is the query. Going round the top (row 0) is 4+2 = 6 steps; going round
// the bottom (row 2) is also 6. Equal by cell count -- so the ONLY thing that can separate them is
// the weight, and the weight is what a premature answer throws away.
constexpr int kRows = 3;
constexpr int kCols = 5;
constexpr int kCells = kRows * kCols;
int rc(int r, int c) { return r * kCols + c; }

std::vector<int> forked_map() {
    std::vector<int> m(kCells, 0);
    m[rc(1, 1)] = 1;
    m[rc(1, 2)] = 1;
    m[rc(1, 3)] = 1;
    return m;
}

// THE DISCRIMINATOR. Price the TOP arm heavily and leave the bottom free. Both arms are the same
// number of cells, so a field that answers on DISCOVERY -- first-come, cell-count order -- can
// return the expensive arm's cost. Only a field that answers on the POP returns the cheap one.
void test_the_weighted_field_returns_the_settled_distance_not_the_discovered_one() {
    const std::vector<int> map = forked_map();
    const atlas::GridView grid{kRows, kCols, &map};

    // Traffic streaming EAST along row 0 -- so a robot travelling WEST along row 0 (which is what
    // going from (0,4) toward the goal means) is driving into a head-on and pays for every step.
    // Row 2 is empty and free.
    atlas::EdgePriceBuilder b(kCells);
    for (int k = 0; k < 20; ++k) {
        b.add_path({rc(0, 0), rc(0, 1), rc(0, 2), rc(0, 3), rc(0, 4)}, kCols);
    }
    const auto price = b.seal(/*pmax=*/4, atlas::PriceMode::kHeadOn);

    atlas::GoalDistance dist(grid, 64);
    dist.set_price(price);
    dist.begin_window(1000000);

    const int goal = rc(2, 0);
    const int query = rc(0, 4);

    // The two routes, by hand:
    //   TOP:    (0,4) -> (0,3) -> (0,2) -> (0,1) -> (0,0) -> (1,0) -> (2,0)
    //           four westbound steps along row 0, each into the stream, each priced.
    //   BOTTOM: (0,4) -> (1,4) -> (2,4) -> (2,3) -> (2,2) -> (2,1) -> (2,0)
    //           six steps, all free.
    // The top is 6 steps + 4 priced ones; the bottom is 6 steps and nothing else. The bottom is
    // strictly cheaper, and a Dijkstra says so. A field that answers the moment a cell is
    // DISCOVERED can hand back the top.
    const int d = dist.distance(goal, query);

    check(d != atlas::GoalDistance::kUnknown && d != atlas::GoalDistance::kUnreachable,
          "the field answers at all");
    check(d == 6,
          "THE SETTLED DISTANCE, not the discovered one. Both arms are six cells; one of them is "
          "priced and one is free, and the answer is the FREE one. A field that returns the value "
          "a cell was DISCOVERED at returns a tentative upper bound -- and PIBT ranks its five "
          "candidates with exactly that number");
}

// And the same thing with LANES, which is the mechanism that actually shipped on this defect.
void test_a_laned_field_also_returns_the_settled_distance() {
    const std::vector<int> map = forked_map();
    const atlas::GridView grid{kRows, kCols, &map};

    atlas::LaneField lanes;
    lanes.build(grid);   // may or may not lane this shape; either way the query must be honest

    atlas::GoalDistance dist(grid, 64);
    dist.set_lanes(&lanes, 4);
    dist.begin_window(1000000);

    const int goal = rc(2, 0);
    for (int c = 0; c < kCells; ++c) {
        if (map[static_cast<std::size_t>(c)] == 1) continue;
        const int d = dist.distance(goal, c);
        if (d == atlas::GoalDistance::kUnknown || d == atlas::GoalDistance::kUnreachable) continue;
        // A settled distance is CONSISTENT: no neighbour can offer a cheaper way in than the value
        // we were given. That is the Bellman condition, and a tentative value violates it.
        const int r = c / kCols;
        const int col = c % kCols;
        const int nbs[4] = {(col + 1 < kCols) ? c + 1 : -1,
                            (r + 1 < kRows) ? c + kCols : -1,
                            (col - 1 >= 0) ? c - 1 : -1,
                            (r - 1 >= 0) ? c - kCols : -1};
        for (const int nb : nbs) {
            if (nb < 0 || map[static_cast<std::size_t>(nb)] == 1) continue;
            const int dn = dist.distance(goal, nb);
            if (dn == atlas::GoalDistance::kUnknown ||
                dn == atlas::GoalDistance::kUnreachable) {
                continue;
            }
            // Every edge costs at least 1, so no neighbour can undercut us by more than its own
            // cheapest edge. d <= dn + max_edge is the loose form; d <= dn + 1 + penalty is exact.
            check(d <= dn + 1 + 4,
                  "BELLMAN: a settled distance is never more than a neighbour's plus the edge "
                  "between them. A tentative one can be, and PIBT would then rank a cell as "
                  "farther than a cell it is adjacent to");
        }
    }
}

// ------------------------------------------------- P3(1): A SLICE IS NOT A TIME BOUND --
//
// The prewarm was given a budget in EXPANSIONS and a deadline checked BETWEEN goals. Neither is a
// clock. One goal's settle on fulfill is bigger than the whole planning window, so a single slice
// can run past the hard deadline no matter how the goals are counted -- and it did: with every
// price sealed to zero, so that not one decision changed, the SHADOW arm still crossed the
// deadline 7 times. The machinery, not the price, was doing it.
//
// So the field takes an injected clock and polls it INSIDE the expansion. This test fixes the
// behaviour with a FAKE clock -- no sleep, no wall time, no flake: the clock advances one tick per
// poll, and the expansion must stop within the declared poll interval of the deadline.
void test_the_expansion_stops_on_the_clock_not_only_on_the_budget() {
    // A big open map: settling it fully is many thousands of expansions, so a budget alone would
    // let this run for as long as it likes.
    constexpr int R = 60;
    constexpr int C = 60;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    // The fake clock: every call is one millisecond later than the last. It only advances when the
    // field POLLS it, which is the point -- the test is measuring the poll, and a real clock here
    // would measure the machine.
    long long now = 0;
    auto clock = [&now]() { return now++; };

    atlas::GoalDistance dist(grid, 8);
    dist.set_clock(clock);
    dist.begin_window(/*budget=*/100000000);     // a budget it can never exhaust
    dist.set_expansion_deadline(/*at_ms=*/5);    // five polls' worth of time, and no more

    const int settled = dist.distance(/*goal=*/0, /*cell=*/R * C - 1);

    check(settled == atlas::GoalDistance::kUnknown,
          "IT STOPPED ON THE CLOCK. The budget was effectively infinite and the map is 3,600 cells "
          "-- only the deadline can have ended this, and kUnknown is what the caller must see so "
          "it falls back rather than being handed a half-built answer");
    check(dist.cells_expanded() > 0, "and it did real work before it stopped");
    // THE POLL INTERVAL IS THE CONTRACT. It may overshoot by at most that many expansions' worth of
    // clock, and no more -- a check taken once at the top of the function is not a check.
    check(now <= 5 + 2,
          "and it stopped at the FIRST poll past the deadline -- not at the second, not at the end "
          "of the field. A deadline checked once before the work starts is not a deadline; it is a "
          "wish, and it is the wish that put the shadow arm over the hard limit seven times");
    check(dist.cells_expanded() < 3600,
          "and it did NOT settle the whole map: it was cut short, which is the entire point");
}

// -------------------------------- P3(2)(3): COVERAGE IS A CELL SET, AND THE SWAP IS PER GOAL --
//
// TWO DEFECTS, AND THEY COMPOUND.
//
// (2) Coverage compared field SIZES: `warm.dist.size() >= active.dist.size()`. Two fields can have
//     settled the same NUMBER of cells and not one cell in common -- so a warming field that had
//     explored a completely different region counted as ready, and the fleet was switched onto a
//     field that could not answer a single question it was about to be asked. Worse: a goal with no
//     active field at all needed size >= 0, so a bare SEED counted as covered.
//
// (3) And the swap replaced the WHOLE BANK. Every goal that had not been warmed lost its field --
//     a cache the fleet had paid for over many windows -- and had to rebuild it from nothing, in
//     the window right after the switch. That is a decision change even in the SHADOW arm, where
//     the prices are all zero: same distances, but the field is not there to give them.
//
// THE CONTRACT. A goal is ready when the cells the fleet ACTUALLY ASKED that field about, in the
// epoch we are leaving, are SETTLED in the warming one. Not a count -- the cells. And then only
// THAT goal is swapped; every other keeps the field and the price it already had. Two goals may sit
// in different epochs, and that is fine: the certificate owns safety, and a price epoch is not a
// correctness condition. What may never happen is one ROBOT's five candidate cells being scored
// against two different worlds -- and they cannot be, because they are all queries about ONE goal.
void test_coverage_is_the_cells_the_fleet_asked_for_not_a_count() {
    constexpr int R = 9;
    constexpr int C = 9;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    atlas::GoalDistance dist(grid, 16);
    dist.begin_window(1000000);

    const int goal = 0;
    const int asked = R * C - 1;          // the far corner: the fleet asks about THIS cell
    (void)dist.distance(goal, asked);     // ... and the active field settles it

    atlas::EdgePriceBuilder b(R * C);
    b.add_path({1, 2, 3}, C);
    dist.begin_epoch(b.seal(2, atlas::PriceMode::kHeadOn), /*epoch=*/1);

    // A WARMING FIELD THAT HAS SETTLED PLENTY OF CELLS -- but not the one that was ASKED FOR. It
    // must NOT count as covered, however many cells it holds.
    dist.begin_prewarm_window(20);        // a tiny slice: it will settle the goal's neighbourhood
    dist.prewarm(goal, 20);
    const double partial = dist.warm_coverage({goal});
    check(partial < 1.0,
          "A WARMING FIELD THAT HAS NOT SETTLED THE CELLS THE FLEET ASKED ABOUT IS NOT COVERED, "
          "however many OTHER cells it has settled. Comparing sizes lets a field that explored a "
          "different region entirely count as ready");

    // Now let it finish. The demanded cell gets settled, and only now is the goal ready.
    dist.begin_prewarm_window(1000000);
    for (int i = 0; i < 20; ++i) dist.prewarm(goal, 100000);
    check(dist.warm_coverage({goal}) >= 1.0,
          "and once the cell the fleet actually asked about IS settled in the new epoch, the goal "
          "is ready");
}

void test_an_unready_goal_keeps_its_old_field() {
    constexpr int R = 9;
    constexpr int C = 9;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    atlas::GoalDistance dist(grid, 16);
    dist.begin_window(1000000);

    const int warmed = 0;
    const int cold = R * C - 1;
    const int probe = 40;
    const int d_warmed = dist.distance(warmed, probe);
    const int d_cold = dist.distance(cold, probe);
    check(d_warmed > 0 && d_cold > 0, "both goals have fields the fleet has paid for");

    atlas::EdgePriceBuilder b(R * C);
    dist.begin_epoch(b.seal(0, atlas::PriceMode::kHeadOn), /*epoch=*/1);

    // Warm ONE of them.
    dist.begin_prewarm_window(1000000);
    for (int i = 0; i < 20; ++i) dist.prewarm(warmed, 100000);

    dist.commit_ready(/*demanded=*/{warmed, cold});

    check(dist.epoch_of(warmed) == 1, "the READY goal moved to the new epoch");
    check(dist.epoch_of(cold) == 0,
          "and the UNREADY one did NOT -- it keeps the field and the price it already had. "
          "Replacing the whole bank throws away every field the fleet has not had time to rewarm, "
          "and it must rebuild them from nothing in the window right after the switch: a decision "
          "change even when every price is zero");
    check(dist.distance(cold, probe) == d_cold,
          "and its answers are unchanged, because its field was never taken away");
}

// ================================================================== THE SCALING NUMBERS LIED --
//
// I reported that a per-goal price field is UNFIT on fulfill: 26.1M cells of "epoch work" against a
// 65-window goal lifetime, 460 windows to reach coverage, therefore no number of workers can help.
// That conclusion is RETRACTED. Every one of its three inputs was measuring the wrong thing, and
// the tests below are the defects, stated as failures.

// (1) DEMAND IS HISTORICAL, NOT CURRENT -- AND IT SATURATES.
//
// note_demand() is append-only and capped at 64, and commit_ready() carries the set across epochs.
// So a goal's "demand" is every cell any robot ever asked about it, for as long as the goal lives,
// pinned at the first 64. On fulfill that came out at 59.6 of a possible 64 -- 93% of the CAP. That
// is not a measurement of what the fleet needs; it is the shape of a container overflowing.
//
// The cost is not cosmetic. A robot that has walked from the far side of the map to its errand
// still has the far side in its demand set, so a new epoch is asked to rebuild the whole path it
// has already finished walking -- to answer a question nobody will ask again.
void test_demand_is_what_the_fleet_needs_now_not_everything_it_ever_asked() {
    constexpr int R = 1;
    constexpr int C = 100;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    atlas::GoalDistance dist(grid, 8);
    dist.begin_window(10000000);

    const int goal = 0;
    // The robot walks in, window by window, asking about where it IS.
    for (int cell = 99; cell >= 1; --cell) {
        (void)dist.distance(goal, cell);
        dist.end_generation();       // a new planning window begins
    }

    // It is now standing next to its errand. The only cell it will ask about is cell 1.
    check(dist.demand_of(goal) <= 4,
          "DEMAND IS WHAT THE FLEET NEEDS NOW. The robot is one cell from its errand, so that is "
          "what a new price epoch must be able to answer -- not the ninety-nine cells it asked "
          "about on the way in, which it will never ask about again. Carrying them forward makes a "
          "new epoch rebuild a path that has already been walked");
}

// (2) A DEPARTED GOAL PINS THE EPOCH OPEN, FOREVER.
//
// commit_ready() only swaps the goals that are still ACTIVE, and it never removes the warm fields
// of goals that have gone. end_epoch_if_drained() then waits for a bank that can never empty. The
// epoch never ends, a new one can never start, and the price freezes at whatever it was.
void test_a_departed_goal_does_not_pin_the_epoch_open() {
    constexpr int R = 1;
    constexpr int C = 100;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    atlas::GoalDistance dist(grid, 8);
    dist.begin_window(10000000);
    (void)dist.distance(0, 50);
    (void)dist.distance(99, 50);       // two goals, both with fields the fleet has asked about

    atlas::EdgePriceBuilder b(R * C);
    dist.begin_epoch(b.seal(0, atlas::PriceMode::kHeadOn), 1);
    dist.begin_prewarm_window(10000000);
    for (int i = 0; i < 10; ++i) {
        dist.prewarm(0, 100000);
        dist.prewarm(99, 100000);      // BOTH warmed
    }

    // And now goal 99's errand is done. It is gone from the fleet's active set.
    dist.commit_ready({0});
    dist.end_epoch_if_drained();

    check(!dist.warming(),
          "THE EPOCH ENDS. A goal that has left the fleet cannot hold a price epoch open for ever "
          "-- and it did: commit_ready swaps only the ACTIVE goals and never reclaims the warm "
          "field of a departed one, so the bank never empties, the epoch never ends, and no new "
          "price can ever be started");
}

// (3) "EPOCH WORK" WAS THE HISTORY, NOT THE JOB.
//
// settled_cells_of() returns dist.size(): every cell the field has EVER grown to, plus (in a
// weighted field) the tentative entries that were discovered and never settled. It is the size of
// the past, not the cost of the future -- and it is what produced the 26.1M that killed the design.
//
// The honest number is: how many expansions does a NEW epoch need to answer the demand the fleet
// has RIGHT NOW?
void test_epoch_work_is_the_cost_of_answering_current_demand() {
    constexpr int R = 1;
    constexpr int C = 100;
    std::vector<int> m(static_cast<std::size_t>(R * C), 0);
    const atlas::GridView grid{R, C, &m};

    atlas::GoalDistance dist(grid, 8);
    dist.begin_window(10000000);

    const int goal = 0;
    for (int cell = 99; cell >= 1; --cell) {
        (void)dist.distance(goal, cell);
        dist.end_generation();
    }
    // The field has grown to all 100 cells -- that is its HISTORY.
    check(dist.settled_cells_of(goal) >= 90, "the field has grown across the whole corridor");

    // But the fleet's CURRENT demand is one cell, next to the goal. A new epoch needs to settle
    // that, and that is one expansion away.
    check(dist.rebuild_cost_of(goal) <= 8,
          "THE JOB IS THE CURRENT DEMAND, NOT THE HISTORY. The robot is beside its errand, so a new "
          "epoch must settle one cell -- not the hundred the field happens to have grown to on the "
          "way here. Reporting the history as the job is what produced 26.1M cells of 'epoch work' "
          "on fulfill, and the 460-window estimate, and the KILL");
}

}  // namespace

int main() {
    test_the_weighted_field_returns_the_settled_distance_not_the_discovered_one();
    test_a_laned_field_also_returns_the_settled_distance();
    test_the_expansion_stops_on_the_clock_not_only_on_the_budget();
    test_coverage_is_the_cells_the_fleet_asked_for_not_a_count();
    test_an_unready_goal_keeps_its_old_field();
    test_demand_is_what_the_fleet_needs_now_not_everything_it_ever_asked();
    test_a_departed_goal_does_not_pin_the_epoch_open();
    test_epoch_work_is_the_cost_of_answering_current_demand();

    if (failures != 0) {
        std::printf("goal_distance_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("goal_distance_test: OK\n");
    return 0;
}
