#pragma once
// THE EXECUTOR'S PER-ROBOT DECISION, NAMED. Framework-FREE: stdlib + atlas headers only.
//
// This is `ExecutorCore::next_command`'s candidate-building block, MOVED rather than copied. The
// shadow cross-tab (A-lite) has to record WHICH decision the executor took for each robot on each
// tick; if it re-derived that from the queue and the state there would be two implementations of
// one rule, and the day they drift the shadow would be counting a decision the executor never took.
// So the executor calls this and the shadow reads the same answer. Behaviour is unchanged: this is
// the same code, in the same order, with a name.
//
// THE SIX ARE EXCLUSIVE AND THE ORDER IS THE EXECUTOR'S OWN. A robot is a GO candidate only if it
// could legally attempt its front action this tick; certification is the authority on whether it
// actually may, and it lives in the caller.
#include <cstdint>

#include "../core/action.h"
#include "../core/robot_state.h"
#include "staged_queue.h"

namespace atlas {

enum class ExecShape : std::uint8_t {
    kQueueEmpty = 0,           // nothing staged                              -> STOP
    kDelayBefore = 1,          // the executor believes the robot is delayed  -> STOP
    kCommittedFrontMatch = 2,  // mid-action, the front IS that action        -> GO candidate
    kCommittedFrontMismatch = 3,  // mid-action, the front is not             -> STOP (fail safe)
    kBoundaryMotionFront = 4,  // at a boundary, the front is a motion        -> GO candidate
    kBoundaryWaitFront = 5,    // at a boundary, the front is a STAGED W      -> GO candidate (W)
    kCount = 6,
};

inline const char* exec_shape_name(ExecShape s) {
    switch (s) {
        case ExecShape::kQueueEmpty: return "queue_empty";
        case ExecShape::kDelayBefore: return "delay_before";
        case ExecShape::kCommittedFrontMatch: return "committed_match";
        case ExecShape::kCommittedFrontMismatch: return "committed_mismatch";
        case ExecShape::kBoundaryMotionFront: return "boundary_motion";
        case ExecShape::kBoundaryWaitFront: return "boundary_wait";
        default: return "?";
    }
}

struct ExecRequest {
    ExecShape shape = ExecShape::kQueueEmpty;
    Act requested = Act::W;
    bool go_candidate = false;
};

// kDelayBefore READS A FLAG THAT IS ONE TICK OLD. `s.in_delay()` comes from env->system_states,
// which the framework syncs BEFORE this tick's simulate_delay() runs (src/CompetitionSystem.cpp:234
// -> src/Simulator.cpp:611 -> :345). On the tick a delay ENDS the executor still refuses, and the
// measured cost of that -- one tick per delay event, 22,380 robot-ticks on fulfilment against the
// incumbent's 2,932 -- is filed under L0b-3a.1 and frozen as node D0. It is an execution POLICY
// under partial observation, not a typo: at the moment the flag is true, whether the delay ends
// this tick is genuinely unknown, and a robot released optimistically would hand the certificate a
// vacancy the simulator may then refuse. Nothing here changes it.
//
// kBoundaryWaitFront IS A GO CANDIDATE. A staged W requests Act::W, and certification only ever
// demotes a non-W to W -- so the request always survives and the robot is COMMANDED GO. It is
// standing still on purpose, and to any observer reading `go && !queue_empty` it looks like motion.
inline ExecRequest decide_request(const StagedQueue& queue, const RobotState& s) {
    ExecRequest r;
    if (queue.empty()) {
        r.shape = ExecShape::kQueueEmpty;      // -> W / STOP
        return r;
    }
    if (s.in_delay()) {
        r.shape = ExecShape::kDelayBefore;     // -> W / STOP (forced to wait regardless)
        return r;
    }
    const StagedEntry& f = queue.front();
    if (s.is_committed()) {
        // mid-action: only the matching committed front may request GO. A mismatched or non-motion
        // front is an inconsistency; fail safe to STOP rather than attempt a different spatial
        // action.
        if (f.is_motion() && f.action() == s.current_action()) {
            r.shape = ExecShape::kCommittedFrontMatch;
            r.requested = f.action();
            r.go_candidate = true;
        } else {
            r.shape = ExecShape::kCommittedFrontMismatch;
        }
        return r;
    }
    // boundary: the front action requests GO. A staged W front stays a W request (consumed by one
    // wait tick) but is still a candidate.
    r.shape = f.is_motion() ? ExecShape::kBoundaryMotionFront : ExecShape::kBoundaryWaitFront;
    r.requested = f.action();
    r.go_candidate = true;
    return r;
}

}  // namespace atlas
