// M0-starve RED -- TWO LEDGERS: what emptied the queue, and whether keeping it would have helped.
// Framework-FREE: stdlib + atlas headers only.
//
// STARVED is the largest loss class on three of six maps (fulfill 17.4%, room 26.0%, orz 17.6%).
// It names no owner, and the first version of this file made that worse by asserting one.
//
// TWO THINGS WERE WRONG WITH IT, and they are the same two things that produced an invalid gate
// for P1, so they are worth stating plainly:
//
//   THE ORIGIN WAS AMBIGUOUS. `PlanDisposition` is decided ONCE PER PLANNING WINDOW and then read
//   on every execution tick of that window. At tick level a robot that was staged and drained
//   normally is indistinguishable from one whose motions never reached a queue -- and from one the
//   order cut, one whose adopt was refused, one the stall-release dropped. Six histories, one name.
//   Worse, the joint layer marked a robot STANDING ON ITS ERRAND as kPlanned (pibt.cpp, with the
//   comment "not a loss"), so with an empty queue it was booked STARVED: the ledger's largest loss
//   class was partly robots that had ARRIVED.
//
//   AND A CAUSE IS NOT A RECOVERABLE AMOUNT. "The order cut this queue to zero" is a fact about the
//   past. It does not say the robot could have MOVED had we kept the motions. If the blocker never
//   moves, retaining the suffix buys NOTHING -- and the first fixture here used a permanent blocker
//   and would have let me quote its whole bucket as headroom. That is exactly the error that
//   refused P1 on a ledger that did not close: quoting a bucket's SIZE as an OPPORTUNITY.
//
// So: two ledgers, both closing against the starved count.
//
//   STARVE_ORIGIN       what emptied the queue. History.
//   STARVE_OPPORTUNITY  put the RETAINED FRONT back and run it through the SAME two authorities the
//                       real tick uses -- the EXACT certificate and the ORDER gate. Only
//                       `would_go` is headroom. Decisions are not touched; the answer is read and
//                       discarded.
#include <cstdio>
#include <memory>
#include <vector>

#include "core/action.h"
#include "core/loss_class.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"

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

std::vector<int> open_map() { return std::vector<int>(kCells, 0); }
int rc(int r, int c) { return r * kCols + c; }

atlas::RobotState east_at(int id, int cell) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::NA, 0, 3, 0, 0, false, 0);
}

std::shared_ptr<const atlas::PlanGeneration> gen(
    long long id, const std::vector<atlas::RobotState>& states,
    const std::vector<std::vector<atlas::Act>>& prefixes) {
    const std::size_t n = states.size();
    std::vector<atlas::Act> certified(n, atlas::Act::W);
    std::vector<atlas::RobotContinuation> conts(n);
    for (std::size_t r = 0; r < n; ++r) {
        conts[r].prefix = prefixes[r];
        if (!prefixes[r].empty()) certified[r] = prefixes[r][0];
    }
    std::vector<atlas::Act> proposed = certified;
    std::vector<atlas::RobotState> predicted = states;
    const std::uint64_t d = atlas::plan_digest(id, certified);
    return std::make_shared<const atlas::PlanGeneration>(
        id, std::move(proposed), std::move(certified), std::move(predicted), d, std::move(conts));
}

int staged_motions(const atlas::ExecutionRuntime& rt, int r) {
    int c = 0;
    for (const atlas::StagedEntry& e :
         rt.staged_queues()[static_cast<std::size_t>(r)].entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

// ============================================ 1. AT-ERRAND IS NOT STARVATION ==============
// A robot STANDING ON its errand cell has no motion because none is needed. The joint layer knew
// this -- its own comment said "not a loss" -- and then returned kPlanned, so `classify` with an
// empty queue booked it STARVED. The ledger's largest loss class included robots that had ARRIVED.
void test_at_errand_is_never_starved() {
    atlas::TickFacts f;
    f.disposition = atlas::PlanDisposition::kAtErrand;
    f.queue_empty = true;
    f.executed = false;

    check(atlas::classify(f) == atlas::LossClass::kAtErrand,
          "A ROBOT STANDING ON ITS ERRAND IS NOT STARVED. It has nothing staged because it needs "
          "nothing staged. Booking it as a supply failure inflates the very class a mechanism "
          "would be chosen against");

    atlas::TickFacts p;
    p.disposition = atlas::PlanDisposition::kPlanned;
    p.queue_empty = true;
    check(atlas::classify(p) == atlas::LossClass::kStarved,
          "and a robot the planner DID produce a motion for, with an empty queue, still is");
}

// ================================ 2. A PERMANENT BLOCKER: CAUSE YES, OPPORTUNITY ZERO ======
// B stands in A's way and NEVER MOVES. The order refuses A's whole queue, so the ORIGIN is the cut
// -- that much is true and the ledger must say it.
//
// BUT THE OPPORTUNITY IS ZERO. Retaining A's suffix would have changed NOTHING: the cell is still
// occupied, the certificate still refuses, and A still does not move. This is the fixture the first
// version of this file got wrong -- it proved the cut emptied the queue and then let that stand in
// for headroom. A cause is not a recoverable amount.
void test_a_permanent_blocker_is_cause_without_opportunity() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 2, 0);
    rt.set_order_enabled(true);
    rt.set_window_size(4);
    rt.set_starve_probe(true);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),   // A wants east
                                                   east_at(1, rc(1, 3))};  // B: no route, never moves
    rt.publish(gen(1, states, {{atlas::Act::FW, atlas::Act::FW}, {}}));
    rt.adopt_pending(states, nullptr);

    check(staged_motions(rt, 0) == 0, "the order refused every motion A had");
    check(rt.starve_origin(0) == atlas::StarveOrigin::kCutToZero,
          "ORIGIN: the ORDER cut it to zero. The queue is empty because the order emptied it, and "
          "M0 will book the resulting ticks STARVED and hand the bill to PUBLICATION");

    rt.next_command(states);
    rt.probe_starve_opportunity(states);

    check(rt.starve_opportunity(0) != atlas::StarveOpportunity::kRetainedFrontWouldGo,
          "OPPORTUNITY: ZERO. B is still standing in the cell and is never going to leave. "
          "RETAINING A's SUFFIX WOULD HAVE CHANGED NOTHING -- and if the ledger cannot say that, "
          "then every CUT_TO_ZERO tick becomes 'headroom' for an order mechanism, which is exactly "
          "the reasoning that refused P1 on a gate that did not close");
}

// ================================ 3. THE BLOCKER LEAVES: NOW IT IS RECOVERABLE =============
// Same cut. But this time B is GONE, the cell is free, its turn has come, and the certificate would
// allow the move. A's retained front WOULD have gone -- and did not, only because the cut left
// nothing in the queue to go with. THIS, and only this, is headroom.
void test_a_cleared_blocker_makes_the_retained_front_recoverable() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 2, 0);
    rt.set_order_enabled(true);
    rt.set_window_size(4);
    rt.set_starve_probe(true);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)), east_at(1, rc(1, 3))};
    rt.publish(gen(1, states, {{atlas::Act::FW, atlas::Act::FW}, {}}));
    rt.adopt_pending(states, nullptr);
    check(rt.starve_origin(0) == atlas::StarveOrigin::kCutToZero, "same cut, same origin");

    // B IS GONE. It vacated the cell A wanted; nothing occupies it now.
    const std::vector<atlas::RobotState> after = {east_at(0, rc(1, 2)), east_at(1, rc(1, 8))};
    rt.next_command(after);
    rt.probe_starve_opportunity(after);

    check(rt.starve_opportunity(0) == atlas::StarveOpportunity::kRetainedFrontWouldGo,
          "THE RETAINED FRONT WOULD HAVE GONE. The cell is empty, the certificate allows it, its "
          "turn has come -- and it stands still ONLY because the cut left nothing to run. That is "
          "the recoverable amount, and it is the ONLY thing that may be quoted as headroom");
}

// ================================ 4. A DRAINED QUEUE BELONGS TO THE HORIZON ================
// Nothing was cut: an empty corridor refuses no one. It ran everything it was given. There is no
// retained front, because nothing was ever taken -- so no order mechanism can give it one, and
// sending one after this robot would be sending it after a robot the order never touched.
void test_a_drained_queue_is_the_horizons_and_has_no_retained_front() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 1, 0);
    rt.set_order_enabled(true);
    rt.set_window_size(4);
    rt.set_starve_probe(true);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2))};
    rt.publish(gen(1, states, {{atlas::Act::CR}}));
    rt.adopt_pending(states, nullptr);
    check(staged_motions(rt, 0) == 1, "the order cut nothing");
    check(rt.starve_origin(0) == atlas::StarveOrigin::kNone, "a queue with work names no cause");

    const int c = rc(1, 2);
    atlas::RobotState before = east_at(0, c);
    for (int t = 1; t <= 3; ++t) {
        rt.next_command({before});
        const atlas::RobotState after =
            t < 3 ? atlas::RobotState(0, c, atlas::kEast, atlas::Act::CR, t, 3, 0, 0, false, 0)
                  : atlas::RobotState(0, c, atlas::kSouth, atlas::Act::NA, 0, 3, 0, 0, false, 0);
        rt.observe_transition({before}, {after}, {atlas::Act::CR});
        before = after;
    }
    check(rt.starve_origin(0) == atlas::StarveOrigin::kStagedThenDrained,
          "ORIGIN: it RAN EVERYTHING IT WAS GIVEN. That is the HORIZON's failure, not the ORDER's");

    rt.next_command({before});
    rt.probe_starve_opportunity({before});
    check(rt.starve_opportunity(0) == atlas::StarveOpportunity::kNoLegalRetainedFront,
          "and there is NO RETAINED FRONT: nothing was ever taken from it, so there is nothing an "
          "order mechanism could hand back. Merging this with the cut is how a depth problem gets "
          "an order mechanism sent after it");
}

// ================================ 5. AN ADOPT REJECTION IS ITS OWN OWNER ===================
void test_a_stale_generation_is_recorded_as_such() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 1, 0);
    rt.set_order_enabled(true);
    rt.set_window_size(4);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2))};
    rt.publish(gen(5, states, {{atlas::Act::CR}}));
    rt.adopt_pending(states, nullptr);
    check(staged_motions(rt, 0) == 1, "generation 5 is adopted");

    // An OLDER generation arrives. It is refused, and the staged state is untouched.
    const atlas::AdoptOutcome out = rt.adopt(gen(2, states, {{atlas::Act::FW}}), states, nullptr);
    check(out.status == atlas::AdoptStatus::Stale, "the stale generation is refused");
    check(staged_motions(rt, 0) == 1, "and the queue is untouched -- a true transaction");
}

// ================================ 6. THE STALL-RELEASE IS ITS OWN OWNER ====================
void test_the_stall_release_names_itself() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 2, 0);
    rt.set_order_enabled(false);   // isolate the stall-release: no cut in this fixture
    rt.set_window_size(4);
    rt.set_stall_release_ticks(1);

    // A holds staged work it cannot run (B is in the cell ahead and never moves).
    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)), east_at(1, rc(1, 3))};
    rt.publish(gen(1, states, {{atlas::Act::FW, atlas::Act::FW}, {}}));
    rt.adopt_pending(states, nullptr);
    check(staged_motions(rt, 0) == 2, "with the order OFF nothing is cut: the queue is intact");

    for (int t = 0; t < 3; ++t) {
        rt.next_command(states);
        rt.observe_transition(states, states, {atlas::Act::W, atlas::Act::W});
    }
    const int released = rt.release_stalled(states);
    check(released > 0, "the stall-release fires on a robot welded to a permanent blocker");
    check(staged_motions(rt, 0) == 0, "and it drops the whole unstarted queue");
    check(rt.starve_origin(0) == atlas::StarveOrigin::kStallReleased,
          "THE STALL-RELEASE DROPPED IT, and it says so. This is not the order's damage and not "
          "the horizon's -- it is a third owner, and a ledger that hides it inside 'starved' would "
          "send a mechanism after the wrong one");
}

// ================================ 7. THE LEDGER CLOSES, AND UNKNOWN IS EMPTY ===============
// A mixed fleet: one cut to zero, one the planner never supplied, one supplied and free. Every
// robot names an origin, and no robot names UNKNOWN -- the bucket that lets a ledger close while
// explaining nothing.
void test_every_robot_names_an_origin_and_none_is_unknown() {
    const std::vector<int> map = open_map();
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::ExecutionRuntime rt(grid, atlas::AgentSize(1.0f), 3, 0);
    rt.set_order_enabled(true);
    rt.set_window_size(4);
    rt.set_starve_probe(true);

    const std::vector<atlas::RobotState> states = {east_at(0, rc(1, 2)),   // cut by B
                                                   east_at(1, rc(1, 3)),   // no supply
                                                   east_at(2, rc(1, 8))};  // supplied, free
    rt.publish(gen(1, states, {{atlas::Act::FW, atlas::Act::FW}, {}, {atlas::Act::CR}}));
    rt.adopt_pending(states, nullptr);

    for (int r = 0; r < 3; ++r) {
        check(rt.starve_origin(r) != atlas::StarveOrigin::kUnknown,
              "EVERY ROBOT NAMES ITS ORIGIN. 'unknown' is the bucket that lets a ledger close "
              "while explaining nothing, and a ledger that does not close cannot refuse a node");
    }
    check(rt.starve_origin(0) == atlas::StarveOrigin::kCutToZero, "0: the order cut it");
    check(rt.starve_origin(1) == atlas::StarveOrigin::kNoPrefix, "1: the planner supplied nothing");
    check(rt.starve_origin(2) == atlas::StarveOrigin::kNone, "2: it has work, so it has no cause");
}

}  // namespace

int main() {
    test_at_errand_is_never_starved();
    test_a_permanent_blocker_is_cause_without_opportunity();
    test_a_cleared_blocker_makes_the_retained_front_recoverable();
    test_a_drained_queue_is_the_horizons_and_has_no_retained_front();
    test_a_stale_generation_is_recorded_as_such();
    test_the_stall_release_names_itself();
    test_every_robot_names_an_origin_and_none_is_unknown();

    if (failures != 0) {
        std::printf("starve_cause_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("starve_cause_test: OK\n");
    return 0;
}
