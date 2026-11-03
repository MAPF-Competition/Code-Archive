// A-lite RED (1/2) -- THE EXECUTOR'S SIX DECISIONS, NAMED, SO THE SHADOW CAN COUNT THEM.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY THIS EXISTS AND WHY IT IS AN EXTRACTION, NOT A COPY. The shadow cross-tab has to record WHICH
// decision the executor took for each robot on each tick. It could re-derive that from the queue
// and the state -- and then there would be TWO implementations of the rule, and the day they drift
// the shadow would be measuring a decision the executor never took. `executor_core.h` therefore
// loses nothing and gains a name: the same block, moved behind `decide_request`, called by the
// executor and read by the shadow.
//
// THE SIX ARE EXCLUSIVE AND ORDERED, AND THE ORDER IS THE EXECUTOR'S OWN:
//
//   1 kQueueEmpty              nothing staged                       -> STOP
//   2 kDelayBefore             s.in_delay()                         -> STOP
//   3 kCommittedFrontMatch     mid-action, front IS that action     -> GO candidate
//   4 kCommittedFrontMismatch  mid-action, front is not             -> STOP (fail safe)
//   5 kBoundaryMotionFront     at a boundary, front is a motion     -> GO candidate
//   6 kBoundaryWaitFront       at a boundary, front is a STAGED W   -> GO candidate, requesting W
//
// SIX IS THE ONE TO WATCH. A staged W is a GO CANDIDATE requesting `Act::W`, and certification only
// ever demotes a non-W to W -- so its request always survives and the robot is commanded GO. To M0
// that reads as `go && !queue_empty`, which is `moving`, and the action it then reads off the front
// is a W, which is not FW -- so M0 books a ROTATION. Whether the robot actually rotated is a
// question about the protected observation on the next tick, and this is the enum that lets the
// shadow ask it.
//
// `s.in_delay()` (2) is the STALE flag: env->system_states is synced before this tick's
// simulate_delay() runs. The measured consequence is filed under L0b-3a.1 and frozen as D0.
#include <cstdio>
#include <utility>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "exec/exec_decision.h"
#include "exec/staged_queue.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::Act;
using atlas::ExecShape;
using atlas::RobotState;
using atlas::StagedEntry;
using atlas::StagedQueue;

constexpr int kCell = 10;
constexpr int kOri = 0;
constexpr int kCounterMax = 3;

RobotState boundary(bool in_delay = false) {
    return RobotState(0, kCell, kOri, Act::NA, /*counter_count=*/0, kCounterMax,
                      /*delay_min=*/0, /*delay_max=*/0, in_delay, /*simulation_tick=*/0);
}

RobotState committed(Act action, bool in_delay = false) {
    return RobotState(0, kCell, kOri, action, /*counter_count=*/1, kCounterMax,
                      /*delay_min=*/0, /*delay_max=*/0, in_delay, /*simulation_tick=*/0);
}

StagedQueue queue_of(std::vector<StagedEntry> entries) {
    return StagedQueue(std::move(entries));
}

StagedQueue motion(Act a) { return queue_of({StagedEntry::motion(a)}); }
StagedQueue wait_front() { return queue_of({StagedEntry::wait()}); }

void test_empty_queue_is_its_own_decision() {
    const atlas::ExecRequest r = atlas::decide_request(StagedQueue(), boundary());
    check(r.shape == ExecShape::kQueueEmpty, "nothing staged is not a stop 'because of' anything "
                                             "else -- it is the absence of work");
    check(!r.go_candidate, "and it cannot be a GO candidate");
    check(r.requested == Act::W, "it requests a wait");
}

void test_a_known_delay_outranks_the_queue() {
    const atlas::ExecRequest r = atlas::decide_request(motion(Act::FW), committed(Act::FW, true));
    check(r.shape == ExecShape::kDelayBefore,
          "the delay flag is read BEFORE the front, and before commitment -- it is the executor's "
          "first refusal, and it is taken on a flag that is one tick old");
    check(!r.go_candidate, "a robot the executor believes is delayed is never a GO candidate");
}

void test_a_committed_robot_may_only_request_its_own_action() {
    const atlas::ExecRequest ok = atlas::decide_request(motion(Act::FW), committed(Act::FW));
    check(ok.shape == ExecShape::kCommittedFrontMatch, "mid-action, and the front IS that action");
    check(ok.go_candidate && ok.requested == Act::FW, "so it may ask to continue it");

    const atlas::ExecRequest bad = atlas::decide_request(motion(Act::CR), committed(Act::FW));
    check(bad.shape == ExecShape::kCommittedFrontMismatch,
          "a front that is not the committed action is an INCONSISTENCY, not an alternative");
    check(!bad.go_candidate && bad.requested == Act::W,
          "and the executor fails safe to a wait rather than attempt a different spatial action");

    const atlas::ExecRequest w = atlas::decide_request(wait_front(), committed(Act::FW));
    check(w.shape == ExecShape::kCommittedFrontMismatch,
          "a non-motion front under a committed robot is the same inconsistency");
    check(!w.go_candidate, "and the same refusal");
}

void test_a_boundary_robot_requests_its_front() {
    const atlas::ExecRequest r = atlas::decide_request(motion(Act::CCR), boundary());
    check(r.shape == ExecShape::kBoundaryMotionFront, "at a boundary the front is the request");
    check(r.go_candidate && r.requested == Act::CCR, "and it is a GO candidate");
}

void test_a_staged_wait_is_a_go_candidate_that_requests_a_wait() {
    const atlas::ExecRequest r = atlas::decide_request(wait_front(), boundary());
    check(r.shape == ExecShape::kBoundaryWaitFront,
          "THE ONE TO WATCH. A staged W is not an empty queue and it is not a motion");
    check(r.go_candidate,
          "and it IS a GO candidate -- certification only ever demotes a non-W to W, so a request "
          "for W always survives and the robot is COMMANDED GO");
    check(r.requested == Act::W, "while requesting nothing but a wait");
    // The consequence, which is what the shadow exists to measure: M0 reads `go && !queue_empty`
    // as `moving`, and the front action as W, and books a ROTATION for a robot that is standing
    // still on purpose.
}

}  // namespace

int main() {
    test_empty_queue_is_its_own_decision();
    test_a_known_delay_outranks_the_queue();
    test_a_committed_robot_may_only_request_its_own_action();
    test_a_boundary_robot_requests_its_front();
    test_a_staged_wait_is_a_go_candidate_that_requests_a_wait();

    if (failures != 0) {
        std::printf("exec_decision_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("exec_decision_test: OK\n");
    return 0;
}
