// P9/P10c RED -- THE PLAN MUST SURVIVE A DELAY, AND THE ORDER MUST BE THE PLANNER'S.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (measured, fulfill-2500). atlas could only ever stage TWO actions
// per robot per window; the framework's own formula, and both reference planners, commit
// 4. At depth 3 or 4 atlas COLLAPSED, and the executor DESTROYED more staged motions than
// it ran (277,578 superseded against 134,509 completed at depth 4). The deeper plans were
// not wrong -- they were UNENFORCEABLE.
//
// A joint plan is a sentence about TIME: "B enters this cell at slot 0; A, which waits
// first, enters it at slot 1." The per-tick certificate is a SAFETY check with no memory
// of that sentence. It asks only "is this legal right now?" -- and when a delay reorders
// the fleet, A finds the cell EMPTY, entering it is perfectly legal, so A takes it. Now B
// cannot pass, B stalls, the stall-release drops its queue, and the deeper the queue the
// more work dies.
//
// The order is DECLARED from the plan (append_plan: waits included, rolled from where the
// residual leaves the robot) and the window is then RUN against it (simulate: from the
// physical state, over the motion-only staged queue). Three details are load-bearing, and
// every one of them was got WRONG first and caught by review rather than by me:
//
//   1. WAITS ARE PART OF THE ORDER. Strip them and a robot that planned to YIELD first is
//      ordered as if it MOVED first.        (test_order_is_the_planners_timeline)
//   2. A REJECTED PREFIX CLAIMS NOTHING. A robot whose fresh prefix was refused at
//      adoption stages no motion, so it must not hold a cell against anyone on behalf of
//      a motion that will never run.        (test_rejected_prefix_claims_nothing)
//   3. THE ORDER CARRIES ACROSS WINDOWS. Work already in flight keeps the order it was
//      planned with, instead of having a new one invented from motion indices and robot
//      ids.                    (test_residual_order_survives_the_next_adoption)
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
constexpr int kCols = 10;
constexpr int kCells = kRows * kCols;
constexpr int kWindow = 4;

std::vector<int> open_map() { return std::vector<int>(kCells, 0); }
int rc(int r, int c) { return r * kCols + c; }

atlas::RobotState facing(int id, int cell, int ori) {
    return atlas::RobotState(id, cell, ori, atlas::Act::NA, 0, 3, 0, 0, false, 0);
}
atlas::RobotState east_at(int id, int cell) { return facing(id, cell, atlas::kEast); }

// The motion subsequence of a schedule -- what the framework actually stages.
std::vector<atlas::Act> motions_of(const std::vector<atlas::Act>& sched) {
    std::vector<atlas::Act> m;
    for (const atlas::Act a : sched) {
        if (atlas::is_motion(a)) m.push_back(a);
    }
    return m;
}
std::vector<std::vector<atlas::Act>> all_motions(
    const std::vector<std::vector<atlas::Act>>& scheds) {
    std::vector<std::vector<atlas::Act>> out;
    for (const std::vector<atlas::Act>& s : scheds) out.push_back(motions_of(s));
    return out;
}

// One adoption: seed, declare the plan, run the window.
std::vector<int> adopt(atlas::TemporalOrder& order,
                       const std::vector<atlas::RobotState>& physical,
                       const std::vector<std::vector<atlas::Act>>& schedules,
                       const std::vector<char>& accepted, const atlas::GridView& grid) {
    order.ensure_seeded(physical);
    order.append_plan(physical, schedules, accepted, kWindow, grid);
    return order.simulate(physical, all_motions(schedules), kWindow, grid);
}

// ------------------------------------------------------------------- 1. THE TIMELINE --
// A T-junction on the contested cell (1,5).
//   A (id 0) at (1,4) facing east: it YIELDS TWO SLOTS, then enters (1,5).
//   B (id 1) at (0,5) facing south: it enters (1,5) at slot 0 and passes through.
// The planner solved for B, THEN A. Strip the waits and A's single FW and B's first FW
// both sit at motion-index 0, the tie falls to robot id, and A -- the robot that planned
// to WAIT -- is put FIRST. That reversal is what this test exists to catch.
void test_order_is_the_planners_timeline() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder order(kCells, 2);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 4)),
                                                   facing(1, rc(0, 5), atlas::kSouth)};
    const std::vector<std::vector<atlas::Act>> schedules = {
        {atlas::Act::W, atlas::Act::W, atlas::Act::FW},  // A: enters (1,5) at SLOT 2
        {atlas::Act::FW, atlas::Act::FW}};               // B: in at slot 0, out at slot 1

    const std::vector<int> ran =
        adopt(order, states, schedules, std::vector<char>{1, 1}, grid);
    check(ran[1] == 2, "B runs both motions: into the junction, then out of it");
    check(ran[0] == 1, "A's one motion runs -- but only AFTER B has passed through");

    // THE DISCRIMINATOR. Order the SAME situation the pre-fix way -- motion-only, waits
    // stripped -- and watch the plan invert. A test both versions pass proves nothing.
    atlas::TemporalOrder wrong(kCells, 2);
    const std::vector<std::vector<atlas::Act>> stripped = all_motions(schedules);
    wrong.ensure_seeded(states);
    wrong.append_plan(states, stripped, std::vector<char>{1, 1}, kWindow, grid);
    const std::vector<int> inverted = wrong.simulate(states, stripped, kWindow, grid);
    check(inverted[0] == 1 && inverted[1] == 0,
          "PRE-FIX: ordered by the motion queue, A -- which planned to WAIT -- takes the "
          "junction FIRST, and B, whom the planner sent first, gets NOTHING");
}

// -------------------------------------------------------- 2. A REJECTED PREFIX CLAIMS --
// B's fresh prefix is REJECTED at adoption (a residual divergence, or the stall latch),
// so B stages no motion. Its schedule must therefore claim nothing: holding the junction
// against A on behalf of a motion that will never run is a pure loss, and the order was
// being handed every schedule regardless of whether it was adopted.
void test_rejected_prefix_claims_nothing() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 4)),
                                                   facing(1, rc(0, 5), atlas::kSouth)};
    const std::vector<std::vector<atlas::Act>> schedules = {
        {atlas::Act::W, atlas::Act::FW},    // A: enters (1,5) at slot 1
        {atlas::Act::FW, atlas::Act::FW}};  // B: would enter at slot 0 -- but is REJECTED

    atlas::TemporalOrder accepted(kCells, 2);
    accepted.ensure_seeded(states);
    accepted.append_plan(states, schedules, std::vector<char>{1, 1}, kWindow, grid);
    check(accepted.claims_on(rc(1, 5)) == 2,
          "ACCEPTED: both robots' schedules claim the junction");

    atlas::TemporalOrder rejected(kCells, 2);
    rejected.ensure_seeded(states);
    rejected.append_plan(states, schedules, std::vector<char>{1, 0}, kWindow, grid);
    check(rejected.claims_on(rc(1, 5)) == 1,
          "REJECTED: B's schedule claims NOTHING -- only A's claim stands");

    // And A, whose own prefix WAS staged, runs it instead of being held for a motion that
    // is never going to happen.
    const std::vector<std::vector<atlas::Act>> staged = {motions_of(schedules[0]), {}};
    const std::vector<int> ran = rejected.simulate(states, staged, kWindow, grid);
    check(ran[0] == 1, "and A runs its motion rather than yielding to a phantom");
}

// ------------------------------------------------- 3. THE ORDER CARRIES ACROSS WINDOWS --
// A dependency declared in one window must still be there in the next. Rebuilding the
// order from scratch each adoption re-derives the claims of work ALREADY IN FLIGHT from
// motion indices and robot ids -- inventing a new order for a plan that was already
// solved.
void test_residual_order_survives_the_next_adoption() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder order(kCells, 2);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 3)),
                                                   east_at(1, rc(1, 2))};
    const std::vector<std::vector<atlas::Act>> schedules = {
        {atlas::Act::FW, atlas::Act::FW},   // A crosses (1,4) then (1,5)
        {atlas::Act::FW, atlas::Act::FW}};  // B follows through (1,3), (1,4)
    (void)adopt(order, states, schedules, std::vector<char>{1, 1}, grid);
    check(order.claims_on(rc(1, 4)) > 0, "the window's dependencies are recorded");

    // Nobody moved (both delayed). A fresh adoption arrives carrying NO new plan at all --
    // so the ONLY thing the order can be built from is what is already in flight.
    const std::vector<std::vector<atlas::Act>> no_plan = {{}, {}};
    order.append_plan(states, no_plan, std::vector<char>{1, 1}, kWindow, grid);
    const std::vector<int> ran = order.simulate(
        states, std::vector<std::vector<atlas::Act>>{{atlas::Act::FW}, {atlas::Act::FW}},
        kWindow, grid);
    check(ran[0] == 1, "the leader still runs its residual motion");
    check(order.claims_on(rc(1, 3)) > 0,
          "and the follower's dependency on the leader's cell SURVIVED the adoption");
}

// -------------------------------------------------------------------- the rest of P9 --
void test_unclaimed_cells_are_free() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder order(kCells, 2);
    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),
                                                   east_at(1, rc(1, 1))};
    (void)adopt(order, states, {{atlas::Act::FW}, {atlas::Act::FW}},
                std::vector<char>{1, 1}, grid);
    check(order.may_enter(0, rc(0, 5)), "an unclaimed cell is open to anyone");
    check(order.may_enter(1, rc(2, 7)), "and to everyone -- a stale order freezes nobody");
}

void test_platoon_flows_as_a_wave() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder order(kCells, 3);
    const std::vector<atlas::RobotState> states = {
        east_at(0, rc(1, 4)), east_at(1, rc(1, 3)), east_at(2, rc(1, 2))};
    const std::vector<atlas::Act> four = {atlas::Act::FW, atlas::Act::FW, atlas::Act::FW,
                                          atlas::Act::FW};
    const std::vector<int> ran =
        adopt(order, states, {four, four, four}, std::vector<char>{1, 1, 1}, grid);
    // A column moves like a WAVE, not in lockstep: each waits one slot for the cell ahead
    // to clear. That is the reference executor's behaviour, and its cost is known --
    // the platoon tax was measured at 0.884% of throughput [CI 0.835, 0.932] against a 5%
    // bar. Cheap, for a plan that survives delay.
    check(ran[0] == 4, "platoon head runs its full plan");
    check(ran[1] == 3, "the one behind it runs 3 -- one slot back");
    check(ran[2] == 2, "and the next runs 2: the column flows as a WAVE");
    check(ran[1] > 0 && ran[2] > 0, "crucially it FLOWS -- ordering never freezes a queue");
}

void test_unrunnable_suffix_is_cut() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::TemporalOrder order(kCells, 2);
    // Robot 1 sits still, with no plan, directly in robot 0's path.
    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),
                                                   east_at(1, rc(1, 3))};
    const std::vector<int> ran =
        adopt(order, states, {{atlas::Act::FW, atlas::Act::FW, atlas::Act::FW}, {}},
              std::vector<char>{1, 1}, grid);
    check(ran[0] == 0,
          "a plan the order cannot run is CUT to zero, not staged and stalled for 24 ticks");
    check(ran[1] == 0, "the stationary robot runs nothing, as planned");
}

}  // namespace

int main() {
    test_order_is_the_planners_timeline();
    test_rejected_prefix_claims_nothing();
    test_residual_order_survives_the_next_adoption();
    test_unclaimed_cells_are_free();
    test_platoon_flows_as_a_wave();
    test_unrunnable_suffix_is_cut();

    if (failures != 0) {
        std::printf("temporal_order_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("temporal_order_test: OK\n");
    return 0;
}
