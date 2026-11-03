#pragma once
// C2 telemetry -- run-end conservation-ledger closure audit (recovery §6.4 the two
// conservation equations; §7-R6 deliverable 1: "conservation ledgers CLOSE at run
// end -- not just at sampled cycles"; §8.1 "assignment, action, and queue ledgers
// close"). Framework-FREE: C++ standard library only.
//
// WHY this type exists. The ExecutionLedger already exposes closes() per cycle, and
// the bridge already emits it on a bounded cadence + on any open cycle. But the
// driver terminates with POSIX _exit(), which skips std::atexit, so there is no
// single "run end" hook where a final closure could be asserted. A percentile-style
// sampled emission could also miss the very last cycle. This audit closes that gap:
// it folds every observed cycle's two-equation verdict into a STICKY run-level
// state, so all_closed() is a true RUN-END statement (every cycle closed both eq1
// and eq2) and ever_open() latches the first violation permanently. Emitting the
// audit on a bounded cadence (and always when a cycle opens) then makes the run-end
// closure visible in the log without an atexit hook: the last cadence emission is
// within the cadence window of the true end, and any non-closure forces an
// immediate emission -- a non-zero unexplained residue is a correctness failure,
// never a telemetry warning (recovery §6.4).
//
// It stores only scalars, so it is O(1) memory and allocation-free.
#include <cstdint>

namespace atlas::telemetry {

// Accumulates the per-cycle closure verdict of the two documented conservation
// equations (recovery §6.4): eq1 (published = rejected + staged + superseded) and
// eq2 (staged = completed + committed-front + retained-suffix, split-consistent).
// A caller feeds the two booleans each cycle; the audit tells the run whether the
// ledgers closed at EVERY observed cycle.
class LedgerClosureAudit {
public:
    // Fold one cycle's two-equation verdict into the run state. A cycle is CLOSED
    // only when both equations hold; the first open cycle latches ever_open() and
    // records its 1-based index. Sticky: a later closed cycle never clears an
    // earlier violation.
    void observe(bool eq1_closed, bool eq2_closed) {
        ++cycles_;
        last_eq1_closed_ = eq1_closed;
        last_eq2_closed_ = eq2_closed;
        if (eq1_closed && eq2_closed) {
            ++cycles_closed_;
        } else {
            if (!ever_open_) first_open_cycle_ = cycles_;
            ever_open_ = true;
            last_open_cycle_ = cycles_;
        }
    }

    // The RUN-END statement: every observed cycle closed both equations. False
    // before the first observation (nothing has been proven to close yet).
    bool all_closed() const { return cycles_ > 0 && !ever_open_; }

    // Latched true the moment any cycle failed to close either equation.
    bool ever_open() const { return ever_open_; }

    long long cycles() const { return cycles_; }
    long long cycles_closed() const { return cycles_closed_; }
    // The 1-based index of the FIRST cycle that failed to close (0 if none did).
    long long first_open_cycle() const { return first_open_cycle_; }
    long long last_open_cycle() const { return last_open_cycle_; }
    bool last_eq1_closed() const { return last_eq1_closed_; }
    bool last_eq2_closed() const { return last_eq2_closed_; }

private:
    long long cycles_ = 0;
    long long cycles_closed_ = 0;
    long long first_open_cycle_ = 0;
    long long last_open_cycle_ = 0;
    bool ever_open_ = false;
    bool last_eq1_closed_ = false;
    bool last_eq2_closed_ = false;
};

}  // namespace atlas::telemetry
