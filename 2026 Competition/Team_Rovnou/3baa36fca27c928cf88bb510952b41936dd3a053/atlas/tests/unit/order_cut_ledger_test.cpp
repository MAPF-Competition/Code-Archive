// M0-cut v2 RED -- THE CAUSAL LEDGER. It closes in MOTIONS, or it is not a ledger.
// Framework-FREE: stdlib + atlas headers only.
//
// WHAT THE FIRST VERSION GOT WRONG, and it is worth stating precisely, because a decomposition that
// does not close cannot refuse a node -- and I refused one with it.
//
//   THE UNITS DID NOT MATCH. `order_cut` counts CUT MOTIONS (`cut += have - k`). The buckets counted
//   CUT ROBOT-WINDOWS, one apiece. Closure was 52-74%: a third to a half of every cut went
//   unattributed, and every share quoted was a share of the wrong denominator.
//
//   THE CHAIN WAS NOT FOLLOWED TO ITS ROOT. A robot stuck behind a robot stuck behind an EMPTY one
//   was booked CHAINED -- so the supply loss it actually is never reached the supply bucket, and the
//   recoverable share was an underestimate by exactly the amplification a chain provides.
//
//   `had_supply` WAS NOT ROUTE SUPPLY. One motion of any kind made it true, so a robot with no
//   errand and a robot merely rotating in place were the same thing to it.
//
//   THE FLOOR CAME AFTER. A committed robot's front motion is never cut -- the tube model carries it
//   to completion -- but the classification ran before that floor was applied, so motions the floor
//   RETAINS were counted as lost.
//
//   AND "CONTENDED IS UNRECOVERABLE" MISTOOK THE NODE IT WAS REFUSING. P1 does not push through
//   mutual exclusion. It RETAINS A LEGAL SUFFIX for the next window, so a contended robot's route
//   survives instead of being re-searched and re-published. That saving is real whether or not the
//   motion ran this window. There are TWO axes and the old ledger measured neither cleanly.
//
// So this file pins BOTH, and the first one is the one that makes the rest mean anything:
//
//   1. EXACT MOTION CLOSURE. The buckets sum to the motions actually cut, with ZERO residue, AFTER
//      the committed floor. Not 99%. Zero.
//   2. THE COMMITTED FLOOR IS INSIDE THE LEDGER, not after it.
//   3. A CHAIN IS BOOKED AT ITS ROOT. A -> B -> C(empty): A's loss is C's fault, not B's.
//   4. A MOVING LEADER IS NOT A SUPPLY FAILURE. If the robot ahead went, that is the corridor
//      working -- but see (6): "working" is not the same as "nothing to recover".
//   5. A TURNING ROOT IS ITS OWN CAUSE. A robot whose queue is all rotations cannot vacate its cell,
//      and it is not out of route -- calling it starved would send a route mechanism after a robot
//      that has one.
//   6. AND THE SECOND AXIS EXISTS AT ALL: for every cut motion, was the suffix still LEGAL for the
//      next window? That is what P1 would retain, and it is orthogonal to why the motion was cut.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "exec/temporal_order.h"
#include "geom/box_motion.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

constexpr int kRows = 3;
constexpr int kCols = 12;
constexpr int kCells = kRows * kCols;
constexpr int kWindow = 4;

std::vector<int> open_map() { return std::vector<int>(kCells, 0); }
int rc(int r, int c) { return r * kCols + c; }

atlas::RobotState east_at(int id, int cell) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::NA, 0, 3, 0, 0, false, 0);
}
// A robot MID-MOTION: its front action is committed and the floor must retain it.
atlas::RobotState committed_east(int id, int cell) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::FW, 1, 3, 0, 0, false, 0);
}

std::vector<atlas::Act> fw(int n) { return std::vector<atlas::Act>(n, atlas::Act::FW); }
std::vector<atlas::Act> spin(int n) { return std::vector<atlas::Act>(n, atlas::Act::CR); }

// Run one window and return the ledger the order produced.
atlas::OrderSimulation run(atlas::TemporalOrder& o,
                           const std::vector<atlas::RobotState>& states,
                           const std::vector<std::vector<atlas::Act>>& motions,
                           const atlas::GridView& grid) {
    o.ensure_seeded(states);
    o.append_plan(states, motions, std::vector<char>(states.size(), 1), kWindow, grid);
    return o.simulate_window(states, motions, kWindow, grid);
}

// THE INVARIANT, checked on every fixture in this file: the buckets sum to the motions actually cut.
void must_close(const atlas::OrderSimulation& s, const char* where) {
    const long long sum = s.cut_oversupply + s.cut_contended + s.cut_no_supply +
                          s.cut_turning_root + s.cut_held_root + s.cut_unknown;
    if (sum != s.cut_motions) {
        ++failures;
        std::printf("  FAIL: LEDGER DOES NOT CLOSE at %s -- buckets=%lld cut_motions=%lld "
                    "(residue %lld). A decomposition that does not close cannot refuse a node, and "
                    "the first version of this refused P1 at 52-74%% closure.\n",
                    where, sum, s.cut_motions, s.cut_motions - sum);
    }
    if (s.cut_unknown != 0) {
        ++failures;
        std::printf("  FAIL: %lld motions cut for an UNKNOWN reason at %s. Every cut has a cause; "
                    "'unknown' is the bucket that lets a ledger close while explaining nothing.\n",
                    s.cut_unknown, where);
    }
}

// ------------------------------------------------ 1 + 3. THE CHAIN IS BOOKED AT ITS ROOT --
// A -> B -> C, and C HAS NOTHING STAGED. C is standing in the way with no route at all. B cannot
// pass C; A cannot pass B. BOTH losses are C's fault -- and the old ledger booked A as CHAINED,
// which is how a supply failure disappears from the supply bucket.
void test_a_chain_is_booked_at_its_root() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder o(kCells, 3);

    // C at (1,4) with NO motions. B at (1,3) wants two cells east. A at (1,2) wants two.
    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),   // A
                                                   east_at(1, rc(1, 3)),   // B
                                                   east_at(2, rc(1, 4))};  // C: no route
    const std::vector<std::vector<atlas::Act>> motions = {fw(2), fw(2), {}};

    const atlas::OrderSimulation s = run(o, states, motions, grid);
    must_close(s, "a chain rooted in an empty robot");

    check(s.cut_no_supply == s.cut_motions && s.cut_motions > 0,
          "EVERY CUT MOTION IN THE CHAIN IS BOOKED TO C, THE ROOT. A is not 'chained', it is "
          "STARVED -- by a robot with no route, two links away. Booking A at its direct blocker is "
          "how a supply failure vanishes from the supply bucket, and it is exactly the "
          "underestimate that closed P1");
    check(s.chain_root(0) == 2 && s.chain_root(1) == 2,
          "and both robots name C as the root, not each other");
}

// ---------------------------------------------- 4. A MOVING LEADER IS GENUINE CONTENTION --
void test_a_moving_leader_is_contention_not_starvation() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder o(kCells, 2);

    // The leader has a long run and takes it. The follower is simply behind it in a corridor.
    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),   // follower
                                                   east_at(1, rc(1, 3))};  // leader, and it GOES
    const std::vector<std::vector<atlas::Act>> motions = {fw(4), fw(4)};

    const atlas::OrderSimulation s = run(o, states, motions, grid);
    must_close(s, "a follower behind a moving leader");
    check(s.cut_no_supply == 0,
          "A ROBOT BEHIND A ROBOT THAT MOVED IS NOT STARVED. The leader had a route and took it; "
          "sending a route mechanism after it would be sending it after a robot that has one");
}

// ------------------------------------------------- 5. A TURNING ROOT IS ITS OWN CAUSE --
// The blocker's queue is all ROTATIONS. It has a route -- it is simply not going to vacate this
// cell in this window, because it is turning around in it. `had_supply` could not tell this from a
// robot with no errand at all, and would have called it starved.
void test_a_turning_root_is_not_starved() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder o(kCells, 2);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),   // wants to go east
                                                   east_at(1, rc(1, 3))};  // spins in place
    const std::vector<std::vector<atlas::Act>> motions = {fw(3), spin(4)};

    const atlas::OrderSimulation s = run(o, states, motions, grid);
    must_close(s, "a follower behind a rotating robot");
    check(s.cut_turning_root == s.cut_motions && s.cut_motions > 0,
          "THE BLOCKER IS TURNING, NOT STARVED. It has a route and is spending the window rotating "
          "in the cell the follower wants. `had_supply` -- true for one motion of ANY kind -- could "
          "not tell this from a robot with no errand, and would have sent a route mechanism after a "
          "robot that already has a route");
    check(s.cut_no_supply == 0, "and nothing lands in the supply bucket");
}

// ------------------------------------------ 2. THE COMMITTED FLOOR IS INSIDE THE LEDGER --
// A committed robot's front motion is NEVER cut: the tube model carries it to completion. The old
// ledger classified BEFORE that floor was applied, so a motion the floor RETAINS was counted as
// lost -- inflating the very number it was measuring.
void test_the_committed_floor_is_counted_before_the_buckets() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder o(kCells, 2);

    // The blocker has no route. The follower is MID-MOTION into the blocker's cell: its front
    // action is committed and survives whatever the order says.
    const std::vector<atlas::RobotState> states = {committed_east(0, rc(1, 2)),
                                                   east_at(1, rc(1, 3))};
    const std::vector<std::vector<atlas::Act>> motions = {fw(3), {}};

    const atlas::OrderSimulation s = run(o, states, motions, grid);
    must_close(s, "a committed robot behind an empty one");

    check(s.executable[0] >= 1,
          "A COMMITTED MOTION IS NEVER CUT -- the tube model carries it to completion whatever the "
          "order decides, and the floor is part of the ledger, not something applied after it");
    check(s.cut_motions == 2,
          "and exactly the TWO unstarted motions are the loss: the committed one is retained, so "
          "counting it as cut would inflate the number the ledger exists to measure");
}

// ----------------------------------------------------------- 6. AND THE SECOND AXIS EXISTS --
// WHY a motion was cut and WHETHER IT COULD HAVE BEEN KEPT are different questions, and P1 lives
// entirely in the second. A contended robot's suffix is still a legal path from where it is
// standing: nothing about it has been invalidated -- it simply did not get its turn. Retaining it
// would save the whole re-search, and that saving is real whether or not the motion ran.
//
// The old ledger called CONTENDED unrecoverable, which mistook mutual exclusion (which P1 cannot
// fix) for re-search (which is all P1 was ever about).
void test_the_retainable_suffix_is_measured_separately() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder o(kCells, 2);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)), east_at(1, rc(1, 3))};
    const std::vector<std::vector<atlas::Act>> motions = {fw(4), fw(4)};

    const atlas::OrderSimulation s = run(o, states, motions, grid);
    must_close(s, "the retainable-suffix fixture");

    check(s.cut_motions > 0, "the follower loses motions to the leader");
    check(s.retainable_motions > 0,
          "AND THEY ARE STILL A LEGAL SUFFIX. The follower did not get its turn -- nothing about its "
          "path was invalidated. P1 would carry exactly these motions into the next window instead "
          "of re-searching them, and THAT is the currency the first ledger never counted");
    check(s.retainable_motions <= s.cut_motions,
          "and a retainable motion is a CUT motion: the two axes describe the same motions, they do "
          "not add to each other");
}

}  // namespace

int main() {
    test_a_chain_is_booked_at_its_root();
    test_a_moving_leader_is_contention_not_starvation();
    test_a_turning_root_is_not_starved();
    test_the_committed_floor_is_counted_before_the_buckets();
    test_the_retainable_suffix_is_measured_separately();

    if (failures != 0) {
        std::printf("order_cut_ledger_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("order_cut_ledger_test: OK\n");
    return 0;
}
