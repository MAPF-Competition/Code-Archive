#pragma once
// A-lite -- THE SHADOW CROSS-TAB. Framework-FREE: stdlib + atlas headers only. DEFAULT-OFF.
//
// WHAT IT IS FOR. The M0-vs-ledger reconciliation left `queue_unknown` on the table: +7/+1 on maze,
// +345/+268 on room, in fw_go and rotation, after the executor stops and both delay edges were
// accounted. That residual cannot be read out of the run JSON, because it turns on `go` and
// `queue_empty` -- Atlas's own state, which the JSON never records. This is the instrument that can
// see them, and it exists ONLY to see them.
//
// M0'S ROOT DEFECT, RESTATED, because this instrument is built around it. M0 classifies what the
// executor INTENDED at the moment it was called and books it as EXECUTED. RULES.md section 7 says
// the opposite in as many words:
//
//     "A planned, published, staged, or GO-commanded action is not called executed until the NEXT
//      PROTECTED OBSERVATION confirms counter, cell, or orientation progress."
//
// So this keeps the decision taken at tick t, and judges it at tick t+1 against exactly that
// observation. It does not re-derive the executor's decision (exec/exec_decision.h owns it) and it
// does not re-derive M0's class (core/loss_class.h's classify() owns it): it records both verbatim
// and asks what the protected state did next.
//
// WHAT IT IS NOT. It is not a per-tick log. It is an EXCLUSIVE AGGREGATE: one cell per
// (decision, M0's class, what was observed), counted. Every robot-tick lands in exactly one cell,
// and the total plus `pending_final` must equal the fleet-episode -- unclassified is zero or the
// cross-tab is not a cross-tab.
//
// THE FINAL TICK IS NOT GUESSED. A decision taken on the last tick has no next observation, so it
// is reported as `pending_final = robot_count` and classified as nothing at all. Inventing an
// observation for it would be inventing the one number this whole node exists to stop inventing.
//
// It changes no classification, no fleet gate, no M0 count, no GO/STOP, and no published action.
#include <cstddef>
#include <cstdint>

#include "core/action.h"
#include "core/loss_class.h"
#include "exec/exec_decision.h"

namespace atlas {

// WHAT THE NEXT PROTECTED OBSERVATION CONFIRMED about the tick before it.
enum class Observed : std::uint8_t {
    kNone = 0,     // nothing moved: no cell, no orientation, no counter. It did NOT execute.
    kForward = 1,  // a forward move advanced or completed
    kTurn = 2,     // a rotation advanced or completed
    kCount = 3,
};

inline const char* observed_name(Observed o) {
    switch (o) {
        case Observed::kNone: return "none";
        case Observed::kForward: return "forward";
        case Observed::kTurn: return "turn";
        default: return "?";
    }
}

// THE PROTECTED OBSERVATION, AND NOTHING ELSE. This is the whole of RULES.md section 7 in four
// lines: an action is not executed until the next observation confirms counter, cell, or
// orientation progress. `before_*` is the state at tick t; the rest is the state at t+1.
//
// A completed motion changes the cell or the orientation and RESETS the counter, so those are
// checked first -- the counter alone would read a completion as "no progress". A motion that merely
// ADVANCED changes only the counter, and the action still in flight names which kind it was.
// Anything else DID NOT EXECUTE, whatever the executor meant by it.
inline Observed observe(int before_cell, int before_orientation, int before_counter,
                        int cell, int orientation, int counter, Act in_flight) {
    if (cell != before_cell) return Observed::kForward;
    if (orientation != before_orientation) return Observed::kTurn;
    if (counter != before_counter) {
        return in_flight == Act::FW ? Observed::kForward : Observed::kTurn;
    }
    return Observed::kNone;
}

class ShadowCrossTab {
public:
    void add(ExecShape s, LossClass m0, Observed x) {
        cells_[idx(s)][static_cast<std::size_t>(m0)][static_cast<std::size_t>(x)] += 1;
        ++total_;
    }

    long long cell(ExecShape s, LossClass m0, Observed x) const {
        return cells_[idx(s)][static_cast<std::size_t>(m0)][static_cast<std::size_t>(x)];
    }

    // THE PROTECTED FRONT. The cross-tab above says a robot was commanded GO on a motion front and
    // then did not move. It cannot say WHY, and the difference matters: Atlas's internal StagedQueue
    // keeps staged W entries the framework's `staged_actions` never sees, so the two fronts can
    // disagree -- and a GO against an EMPTY protected queue is recorded by the simulator as a W
    // (src/Simulator.cpp:392-401). These count that, so the mechanism is measured and not asserted.
    void note_go_on_motion_front(bool protected_front_empty) {
        if (protected_front_empty) {
            ++go_motion_protected_empty_;
        } else {
            ++go_motion_protected_present_;
        }
    }
    long long go_motion_protected_empty() const { return go_motion_protected_empty_; }
    long long go_motion_protected_present() const { return go_motion_protected_present_; }

    // WAS IT REALLY DELAYED? At tick t+1 the framework's `in_delay` flag is D(t) -- the delay state
    // of the tick being judged. That makes the last unattributed thing attributable: of every
    // robot-tick M0 booked as a MOTION and the protected observation says did not move, how many
    // were robots whose delay had STARTED on that tick (M0 could not know: it read D(t-1)), and how
    // many were robots the executor simply STOPPED mid-action. Two mechanisms, one root -- state
    // read before the tick it decides.
    void note_motion_not_executed(bool really_delayed) {
        if (really_delayed) {
            ++motion_not_executed_delayed_;
        } else {
            ++motion_not_executed_not_delayed_;
        }
    }
    long long motion_not_executed_delayed() const { return motion_not_executed_delayed_; }
    long long motion_not_executed_not_delayed() const { return motion_not_executed_not_delayed_; }

    long long total() const { return total_; }

    // The decisions taken on the final tick, which no observation ever judged. STATED, never
    // guessed: an invented verdict for them is the exact failure this node was opened to remove.
    void set_pending_final(long long n) { pending_final_ = n; }
    long long pending_final() const { return pending_final_; }

    // THE CONSERVATION GATE. Every robot-tick of the episode is either classified here or is
    // explicitly pending. `unclassified` is what is left, and it must be zero.
    long long unclassified(long long fleet_episode) const {
        return fleet_episode - total_ - pending_final_;
    }
    bool closes(long long fleet_episode) const {
        return fleet_episode > 0 && unclassified(fleet_episode) == 0;
    }

private:
    static std::size_t idx(ExecShape s) { return static_cast<std::size_t>(s); }

    long long cells_[static_cast<std::size_t>(ExecShape::kCount)]
                    [static_cast<std::size_t>(LossClass::kCount)]
                    [static_cast<std::size_t>(Observed::kCount)] = {};
    long long total_ = 0;
    long long pending_final_ = 0;
    long long go_motion_protected_empty_ = 0;
    long long go_motion_protected_present_ = 0;
    long long motion_not_executed_delayed_ = 0;
    long long motion_not_executed_not_delayed_ = 0;
};

}  // namespace atlas
