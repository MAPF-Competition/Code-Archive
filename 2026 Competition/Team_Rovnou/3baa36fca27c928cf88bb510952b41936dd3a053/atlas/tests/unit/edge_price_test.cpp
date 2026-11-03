// P3 -- THE QUANTIZED CONGESTION PRICE. What it is made of, what it may cost, who may change it.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY THIS IS A REOPENED NODE. P3 (congestion in a route A*'s cost) was measured null here and
// written up as though the reference planner warned against pricing distance. It does not -- its
// OPEN heap sorts on op_flow + all_vertex_flow + f. It prices distance, deliberately, and it beats
// us. So the refutation was an atlas-local result about one lambda in one search.
//
// But the price does not come back as a priced ROUTE. Atlas's PIBT ranks CELLS by a goal-distance
// field, and route-following lost to field-descent in six variants: a priced route nobody reads is
// a price that never reaches a decision. It goes in the FIELD -- which is what the lanes had to be
// taught, twice, at great cost (-85% as a one-step PIBT surcharge, +151% baked into the field).
// A LOCAL COST MUST LIVE IN THE GLOBAL OBJECTIVE.
//
// And that fixes the price's TYPE. The field is a Dial: its bucket ring is one wider than the
// largest edge cost, which is what makes a weighted field as cheap as the BFS it replaces. Every
// term must therefore be a small bounded non-negative integer. The reference's op_flow is a PRODUCT
// of two flows and is unbounded; used raw it would make the ring the size of the map and hand back
// the O(n^2) frontier that was crossing the hard deadline three commits ago.
#include <cstdio>
#include <memory>
#include <vector>

#include "route/edge_price.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

constexpr int kCols = 8;
constexpr int kRows = 6;
constexpr int kCells = kRows * kCols;
int rc(int r, int c) { return r * kCols + c; }

std::vector<int> east_run(int r, int c0, int n) {
    std::vector<int> p;
    for (int i = 0; i <= n; ++i) p.push_back(rc(r, c0 + i));
    return p;
}
std::vector<int> west_run(int r, int c0, int n) {
    std::vector<int> p;
    for (int i = 0; i <= n; ++i) p.push_back(rc(r, c0 - i));
    return p;
}

using Snap = std::shared_ptr<const atlas::EdgePriceSnapshot>;

// A fleet, sealed at a mode. `east`/`west` are how many robots stream each way down row 2.
Snap fleet(int east, int west, int pmax, atlas::PriceMode mode) {
    atlas::EdgePriceBuilder b(kCells);
    for (int k = 0; k < east; ++k) b.add_path(east_run(2, 1, 5), kCols);
    for (int k = 0; k < west; ++k) b.add_path(west_run(2, 6, 5), kCols);
    return b.seal(pmax, mode);
}

// ------------------------------------------------- THE TWO MODES ARE TWO SEPARATE MECHANISMS --
// They are separated BEFORE the measurement, and each is pinned here. Bundling them means that if
// the arm wins we cannot say which half won, and if it loses we cannot say which half lost -- and
// one of the halves is already under a refutation in this repo.

// kHeadOn: how many robots are coming AT me down the cell I want. A busy one-way lane costs
// NOTHING, however busy: a queue I can join is not a jam.
void test_head_on_prices_the_meeting_and_not_the_queue() {
    constexpr int kPmax = 8;
    const Snap lane = fleet(/*east=*/10, /*west=*/0, kPmax, atlas::PriceMode::kHeadOn);
    const Snap meet = fleet(/*east=*/5, /*west=*/5, kPmax, atlas::PriceMode::kHeadOn);

    check(lane->price(rc(2, 3), rc(2, 4), atlas::kEast) == 0,
          "HEAD-ON MODE: ten robots ahead of me, all going MY way, cost ZERO. A queue I can join "
          "is not a jam -- and pricing raw usage is what collapsed a fleet here once (486 -> 173)");
    check(meet->price(rc(2, 3), rc(2, 4), atlas::kEast) > 0,
          "and five coming the OTHER way down the cell I want IS priced");
    check(lane->mode() == atlas::PriceMode::kHeadOn, "and the snapshot names its own mode");
}

// kHeadOnAndCrowd: that, PLUS volume. It is the only term that can say anything at all on an OPEN
// map -- where there are no corridors to have a head-on in -- and it is ALSO the term this repo
// measured as a fleet collapse. It ships as its own arm precisely so it can be blamed alone.
void test_crowd_prices_volume_and_that_is_the_whole_risk() {
    constexpr int kPmax = 8;
    const Snap lane_head = fleet(10, 0, kPmax, atlas::PriceMode::kHeadOn);
    const Snap lane_crowd = fleet(10, 0, kPmax, atlas::PriceMode::kHeadOnAndCrowd);

    check(lane_head->price(rc(2, 3), rc(2, 4), atlas::kEast) == 0,
          "the same busy one-way lane is FREE under head-on...");
    check(lane_crowd->price(rc(2, 3), rc(2, 4), atlas::kEast) > 0,
          "...and CHARGED under crowd. That single line IS the difference between the two arms: "
          "crowd prices a lane nobody is fighting me for. It is the reference's term, it is under "
          "a refutation here, and so it is measured alone or not at all");

    // WHAT MUST HOLD IN EITHER MODE: direction still beats volume. Same ten robots, five turned
    // around. If a head-on ever stops costing more than a queue of the same size, the price has
    // become the popularity contest that collapsed the fleet.
    const Snap meet_crowd = fleet(5, 5, kPmax, atlas::PriceMode::kHeadOnAndCrowd);
    check(meet_crowd->price(rc(2, 3), rc(2, 4), atlas::kEast) >
              lane_crowd->price(rc(2, 3), rc(2, 4), atlas::kEast),
          "SAME VOLUME, opposite directions: even in crowd mode the HEAD-ON costs strictly more");
}

// --------------------------------------------------------------------------------- THE CLAMP --
void test_nothing_ever_exceeds_pmax() {
    constexpr int kPmax = 4;
    atlas::EdgePriceBuilder b(kCells);
    for (int k = 0; k < 400; ++k) {
        b.add_path(east_run(2, 1, 5), kCols);
        b.add_path(west_run(2, 6, 5), kCols);
    }
    const Snap brutal = b.seal(kPmax, atlas::PriceMode::kHeadOnAndCrowd);

    int worst = 0;
    for (int c = 0; c < kCells; ++c) {
        for (int d = 0; d < 4; ++d) {
            const int nb = c + (d == 0 ? 1 : d == 1 ? kCols : d == 2 ? -1 : -kCols);
            if (nb < 0 || nb >= kCells) continue;
            const int p = brutal->price(c, nb, d);
            check(p >= 0, "a price is never negative -- the Dial cannot represent one");
            if (p > worst) worst = p;
        }
    }
    check(worst <= kPmax,
          "NOTHING exceeds Pmax under 800 robots. The price is CLAMPED, which is what keeps the "
          "Dial's ring small and the weighted field as cheap as the BFS it replaces -- an "
          "unbounded price would make that ring the size of the map");
    check(worst == kPmax, "and under that much traffic it SATURATES: the clamp is reachable");
    check(brutal->pmax() == kPmax, "and the snapshot carries its own clamp");
}

// ------------------------------------------------------- IMMUTABLE, AND THE TYPE ENFORCES IT --
// The previous snapshot had reset() and add_path() and merely SET A FLAG called `sealed`. A flag is
// a comment, not an invariant: any caller could still reset a snapshot the goal fields were reading
// -- and the driver DID exactly that, overwriting the active price at every epoch while the active
// fields still pointed into it. Epoch N's fields were then scored against epoch N+1's prices: the
// torn world the two banks exist to prevent, reintroduced one line under the comment saying so.
//
// EdgePriceSnapshot now has NO METHOD THAT CAN CHANGE IT. The builder hands over a new object and
// goes on accumulating; the snapshot is owned by shared_ptr and dies only when the last field built
// against it does. This test cannot even EXPRESS the old bug, which is the point of writing it.
void test_the_builder_may_go_on_after_the_snapshot_is_taken() {
    constexpr int kPmax = 8;
    atlas::EdgePriceBuilder b(kCells);
    for (int k = 0; k < 5; ++k) b.add_path(east_run(2, 1, 5), kCols);
    for (int k = 0; k < 5; ++k) b.add_path(west_run(2, 6, 5), kCols);
    const Snap epoch1 = b.seal(kPmax, atlas::PriceMode::kHeadOn);
    const int was = epoch1->price(rc(2, 3), rc(2, 4), atlas::kEast);
    check(was > 0, "epoch 1 priced the head-on");

    // The NEXT epoch's traffic goes into the SAME builder -- a different fleet, all flowing one
    // way. If the snapshot were still writable, epoch 1's price would move under the fields that
    // were built with it.
    b.reset();
    for (int k = 0; k < 20; ++k) b.add_path(east_run(2, 1, 5), kCols);
    const Snap epoch2 = b.seal(kPmax, atlas::PriceMode::kHeadOn);

    check(epoch1->price(rc(2, 3), rc(2, 4), atlas::kEast) == was,
          "EPOCH 1'S PRICE DID NOT MOVE. The fields built against it are still being read, and a "
          "price that changes under them scores one robot's five candidates in two different "
          "worlds -- which is a ranking of nothing");
    check(epoch2->price(rc(2, 3), rc(2, 4), atlas::kEast) == 0,
          "and epoch 2, which is all one-way, prices it at zero: two live snapshots, two answers, "
          "neither disturbing the other");
}

// Deterministic: integer addition commutes, so the order the fleet is reduced in cannot change one
// price. A price that moved when nothing moved would poison every paired measurement downstream.
void test_the_order_of_the_fleet_cannot_matter() {
    constexpr int kPmax = 4;
    std::vector<std::vector<int>> fl;
    for (int k = 0; k < 6; ++k) fl.push_back(east_run(2, 1, 4));
    for (int k = 0; k < 4; ++k) fl.push_back(west_run(2, 6, 4));
    for (int k = 0; k < 3; ++k) fl.push_back(east_run(3, 0, 6));

    atlas::EdgePriceBuilder a(kCells);
    atlas::EdgePriceBuilder b(kCells);
    for (std::size_t i = 0; i < fl.size(); ++i) a.add_path(fl[i], kCols);
    for (std::size_t i = fl.size(); i-- > 0;) b.add_path(fl[i], kCols);
    const Snap sa = a.seal(kPmax, atlas::PriceMode::kHeadOnAndCrowd);
    const Snap sb = b.seal(kPmax, atlas::PriceMode::kHeadOnAndCrowd);

    bool same = true;
    for (int c = 0; c < kCells && same; ++c) {
        for (int d = 0; d < 4; ++d) {
            const int nb = c + (d == 0 ? 1 : d == 1 ? kCols : d == 2 ? -1 : -kCols);
            if (nb < 0 || nb >= kCells) continue;
            if (sa->price(c, nb, d) != sb->price(c, nb, d)) same = false;
        }
    }
    check(same, "the order the fleet is reduced in cannot change ONE price");
}

// THE PRICE IS PAID FOR TRAFFIC THAT EXISTS.
void test_only_staged_traffic_is_charged() {
    atlas::EdgePriceBuilder b(kCells);
    const Snap none = b.seal(4, atlas::PriceMode::kHeadOnAndCrowd);
    check(none->empty(), "no staged traffic, no price");
    check(none->price(rc(2, 3), rc(2, 4), atlas::kEast) == 0,
          "every edge is free: charging for INTENT charges for traffic that never happens, and on "
          "fulfill 28.6% of everything the planner publishes is cut before it runs");
}


// ---------------------------------------------------------------- SELF-EXCLUSION (RED) --
// THE INVARIANT THE REFERENCE HOLDS AND ATLAS BREAKS.
//
// In the reference a robot's own trajectory is REMOVED from the flow field before its own search
// runs and added back after (`remove_traj` -> astar -> `add_traj`, default_planner/planner.cpp:175,
// flow.cpp:125). That is what makes the `+1` in the head-on term correct: `out_flow(u,dir)` is
// everyone ELSE, and the `+1` puts the searcher back exactly once.
//
// Atlas's snapshot is an immutable reduction over the WHOLE fleet -- the searcher included -- and
// then `price()` applies `out_flow(u,dir) + 1` anyway. So a robot is charged for its own traffic
// TWICE, on precisely the edges it already intends to use: the price pushes it off its own path.
//
// This is not a style point. It is the most likely mechanism behind the measured -21.0% on random
// (evidence/price_predicate/), and it is why the price cannot simply be turned on everywhere.
//
// The fix cannot live in the shared snapshot: atlas builds ONE FIELD PER GOAL, shared by every
// robot heading there (goal_distance.h:207), and a shared field structurally cannot subtract the
// robot that is asking. So the price must be able to answer "what would this cost if THIS robot's
// own route were not in the field" -- which is what a per-robot priced route search needs.
void test_a_robot_is_not_charged_for_its_own_traffic() {
    atlas::EdgePriceBuilder b(kCells);
    // ONE robot, alone in the world, running east along row 2.
    const std::vector<int> mine = east_run(2, 1, 4);
    b.add_path(mine, kCols);
    const atlas::SelfFlow self(mine, kCols);
    const auto snap = b.seal(/*pmax=*/1000, atlas::PriceMode::kHeadOnAndCrowd);

    const int u = rc(2, 1), v = rc(2, 2);
    // With SELF EXCLUDED, this robot is the only traffic there is, so every term is zero and
    // stepping along its own route must be FREE. That is the reference's arithmetic exactly.
    check(snap->price(u, v, /*dir=*/0, &self) == 0,
          "a robot alone in the world pays NOTHING to walk its own route");

    // And the unexcluded query must still see it -- otherwise the exclusion is not excluding,
    // the flow is simply empty.
    check(snap->out_flow(u, 0) == 1, "the fleet-wide flow DOES contain that robot's step");

    // A SECOND robot, head-on into the first: mine goes east through v, theirs goes west out of v.
    atlas::EdgePriceBuilder b2(kCells);
    b2.add_path(mine, kCols);
    std::vector<int> theirs;                      // west along row 2, out of v
    for (int c = 4; c >= 1; --c) theirs.push_back(rc(2, c));
    b2.add_path(theirs, kCols);
    const auto snap2 = b2.seal(/*pmax=*/1000, atlas::PriceMode::kHeadOnAndCrowd);

    // For MY search: out_flow(u,east) excluding me is 0, so head_on = (0+1) * out_flow(v,west).
    // The other robot leaves v heading west exactly once => head_on = 1. Crowd at v: departures
    // from v are mine (east) and theirs (west) = 2, minus MY one = 1, halved = 0.
    check(snap2->price(u, v, 0, &self) == 1,
          "head-on is priced against the OTHER robot, and only the other robot");

    // And WITHOUT the exclusion -- the code as it ships -- the same step costs MORE, because the
    // robot is paying for itself: (out_flow(u,east)=1 + 1) * out_flow(v,west)=1 = 2, plus crowd
    // (2/2)=1 => 3. Three times the honest price, on the robot's own chosen edge.
    check(snap2->price_unexcluded(u, v, 0) == 3,
          "RED: without self-exclusion the robot pays 3x for a step it is already committed to");
}

}  // namespace

int main() {
    test_head_on_prices_the_meeting_and_not_the_queue();
    test_crowd_prices_volume_and_that_is_the_whole_risk();
    test_nothing_ever_exceeds_pmax();
    test_the_builder_may_go_on_after_the_snapshot_is_taken();
    test_the_order_of_the_fleet_cannot_matter();
    test_only_staged_traffic_is_charged();
    test_a_robot_is_not_charged_for_its_own_traffic();

    if (failures != 0) {
        std::printf("edge_price_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("edge_price_test: OK\n");
    return 0;
}
