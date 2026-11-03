#pragma once
// atlas::LossClass -- the SEVEN EXCLUSIVE loss classes of the M0 headroom ledger.
// Framework-FREE: standard library only.
//
// WHY M0 EXISTS. P11 established a better seed, not 2x headroom. On fulfill the candidate
// completed 694 tasks against the incumbent's 1981; the 2x bar is 3962, a further 5.7x.
// That cannot be reached by tuning one objective, so before any node is opened the loss has
// to be ATTRIBUTED -- and attributed EXCLUSIVELY, because a waterfall whose buckets overlap
// can show a 3x opportunity that is really the same 1.5x counted twice.
//
// Every non-productive robot-tick lands in EXACTLY ONE class, and the classes sum to the
// total. That is the whole contract, and `M0Ledger::exclusive()` asserts it rather than
// asking to be believed:
//
//   1 NO_ERRAND      the scheduler never gave it work
//   2 NO_ROUTE       it has an errand, and the planner had no route or potential for it
//                    (unreachable, or the route search was cut by the deadline)
//   3 STARVED        it has an errand AND a route AND the planner produced a motion for it
//                    -- and nothing was staged. The motion was lost between plan and queue.
//                    THIS CLASS IS A SYMPTOM, NOT AN OWNER. `disposition` is decided once per
//                    PLANNING WINDOW and then read on every execution tick of that window, so a
//                    robot that was staged and drained normally looks identical here to one whose
//                    motions never reached a queue at all. Every tick that lands in this class
//                    must therefore ALSO name a STARVE ORIGIN (what emptied the queue) and a
//                    STARVE OPPORTUNITY (whether a retained front would have reached the
//                    executor). Without both, "starved is 26%" nominates no mechanism -- and a
//                    cause is not a recoverable amount, which is the exact error that produced
//                    an invalid gate for P1.
//   4 CONTENDED      it has an errand and a route, and the PLANNER held it: the joint layer
//                    could not give it a motion (spatial contention, or a vacate chain that
//                    could not be satisfied)
//   5 STOPPED        it has staged work and the executor STOPped it this tick -- split into
//                    5a the temporal ORDER (its turn has not come) and
//                    5b the exact CERTIFICATE (the move is not safe right now)
//   6 DELAYED        the simulator's exogenous delay. Nobody's fault, and excluded from
//                    every share so it cannot flatter or damn anyone.
//   7 TURNING        it is executing a legal motion that does not close a task: a rotation.
//                    Real work, real time, zero progress toward the errand.
//
//   + PRODUCTIVE     a forward move. The only class that finishes tasks.
//
// THE OWNERS ARE DIFFERENT, WHICH IS THE POINT. 1 is the scheduler's. 2 is route supply's.
// 3 is publication's. 4 is the joint layer's. 5a is the order's, 5b is the geometry's. 6 is
// nobody's. 7 is the route's shape. A node may only be opened against a class that
// DOMINATES, and an improvement is retained only when its class shrinks WITHOUT an
// offsetting rise elsewhere -- which is a claim this ledger can actually check.
#include <cstddef>
#include <cstdint>
#include <vector>

namespace atlas {

// What the PLANNER decided about a robot this window. The executor cannot know this: by
// the time a queue is empty, "the planner held it" and "the plan was lost on the way to the
// queue" look identical -- and they have completely different owners.
enum class PlanDisposition : std::uint8_t {
    kNoErrand = 0,   // the scheduler gave it nothing
    kNoRoute = 1,    // errand, but no route/potential (unreachable, or deadline-cut)
    kHeld = 2,       // errand + route, and the joint layer could not move it
    kPlanned = 3,    // errand + route + A MOTION WAS PRODUCED FOR IT
    kAtErrand = 4,   // it is STANDING ON its errand cell. No motion was produced, and none was
                     // needed. The joint layer said so and its own comment said "not a loss" --
                     // and then handed back kPlanned, so an empty queue booked it STARVED. A
                     // robot standing on the cell it was sent to is not a supply failure, and
                     // counting it as one inflates the largest loss class in the ledger.
};

enum class LossClass : std::uint8_t {
    kProductive = 0,  // a forward move: the only thing that finishes a task
    kNoErrand = 1,
    kNoRoute = 2,
    kStarved = 3,
    kContended = 4,
    kStoppedByOrder = 5,
    kStoppedByCertificate = 6,
    kDelayed = 7,
    kTurning = 8,
    kAtErrand = 9,    // standing on its errand cell with nothing staged: the SCHEDULER has not
                      // advanced it. Not the planner's failure, and never STARVED.
    kCount = 10,
};

inline const char* loss_class_name(LossClass c) {
    switch (c) {
        case LossClass::kProductive: return "productive";
        case LossClass::kNoErrand: return "no_errand";
        case LossClass::kNoRoute: return "no_route";
        case LossClass::kStarved: return "starved";
        case LossClass::kContended: return "contended";
        case LossClass::kStoppedByOrder: return "stopped_order";
        case LossClass::kStoppedByCertificate: return "stopped_cert";
        case LossClass::kDelayed: return "delayed";
        case LossClass::kTurning: return "turning";
        case LossClass::kAtErrand: return "at_errand";
        default: return "?";
    }
}

// The state of ONE robot on ONE tick, as the two halves of the system see it.
//
// EXECUTED IS NOT INTENDED, AND THIS LEDGER USED TO CONFUSE THEM. RULES.md section 7, verbatim:
//
//     "A planned, published, staged, or GO-commanded action is not called executed until the NEXT
//      PROTECTED OBSERVATION confirms counter, cell, or orientation progress."
//
// The old fields were `executing` and `forward`, filled from what the executor INTENDED at the
// moment it was called: `committed || (go && !queue_empty)`. The A-lite cross-tab measured the
// cost against the simulator's own record -- 58 robot-ticks on maze, 2283 on room, booked as
// motion that never moved -- and decomposed it to ZERO residual over exactly two causes:
//
//     the executor STOPPED a committed robot   (its counter did not advance)
//     the robot's DELAY STARTED that tick      (M0 read D(t-1); the simulator applied D(t))
//
// Both are the same root: a decision taken on state read BEFORE the tick it decides. So these
// fields are now filled ONE TICK LATE, from the protected observation that confirms them, and
// `delayed` is the TRUE delay of that tick -- which is only knowable on the next one.
struct TickFacts {
    PlanDisposition disposition = PlanDisposition::kNoErrand;
    bool delayed = false;        // the simulator held it -- D(t), read at t+1, never D(t-1)
    bool queue_empty = true;     // nothing staged
    bool executed = false;       // the NEXT protected observation confirmed counter/cell/orientation
                                 // progress. Not "a GO was commanded"; not "a counter was live".
    bool executed_forward = false;  // ... and what advanced was a FORWARD move, not a rotation
    bool stopped_by_order = false;  // the executor STOPped it, and the ORDER is why
};

// THE ATTRIBUTION. Exactly one class, and the precedence is not arbitrary:
// an exogenous delay outranks everything (we did not cause it and cannot fix it); actually
// moving outranks any explanation of why it is not moving; and among the reasons for
// standing still, the PLANNER's verdict outranks the executor's, because a robot the
// planner never moved cannot meaningfully be "stopped by the executor".
inline LossClass classify(const TickFacts& f) {
    if (f.delayed) return LossClass::kDelayed;
    if (f.executed) {
        return f.executed_forward ? LossClass::kProductive : LossClass::kTurning;
    }
    switch (f.disposition) {
        case PlanDisposition::kNoErrand: return LossClass::kNoErrand;
        case PlanDisposition::kNoRoute: return LossClass::kNoRoute;
        case PlanDisposition::kHeld: return LossClass::kContended;
        case PlanDisposition::kAtErrand: return LossClass::kAtErrand;
        case PlanDisposition::kPlanned: break;
    }
    // The planner DID produce a motion for this robot. So either it never reached the queue
    // (a publication loss) or it is in the queue and the executor is holding it.
    if (f.queue_empty) return LossClass::kStarved;
    return f.stopped_by_order ? LossClass::kStoppedByOrder
                              : LossClass::kStoppedByCertificate;
}

class M0Ledger {
public:
    void add(const TickFacts& f) {
        ++total_;
        ++bucket_[static_cast<std::size_t>(classify(f))];
    }

    long long total() const { return total_; }
    long long count(LossClass c) const {
        return bucket_[static_cast<std::size_t>(c)];
    }
    double share(LossClass c) const {
        return total_ > 0 ? static_cast<double>(count(c)) / static_cast<double>(total_)
                          : 0.0;
    }
    // The share over the ticks anyone could have done something about: the exogenous delay
    // is removed from the denominator, so a map with heavy delays cannot make the planner
    // look good by diluting its own failures.
    double actionable_share(LossClass c) const {
        const long long d = total_ - count(LossClass::kDelayed);
        return d > 0 ? static_cast<double>(count(c)) / static_cast<double>(d) : 0.0;
    }

    // THE CONTRACT, HALF ONE: the classes are exclusive and exhaustive. If this is false, every
    // number above is worthless and no node may be opened on the strength of it.
    //
    // AND IT IS ONLY HALF, WHICH TOOK A RETRACTION TO LEARN. `total_` IS the number of add()
    // calls, so this asks "did I file every tick I counted" and never "did I count every tick of
    // the episode". A SELF-REFERENTIAL conservation check cannot see a tick that never arrived.
    // Every row of the committed six-map evidence (atlas/plans/evidence/m0cut_v2/) printed
    // `exclusive=1` while reporting 2870 robot-ticks per robot of a 3000-tick episode.
    bool exclusive() const {
        long long sum = 0;
        for (std::size_t i = 0; i < static_cast<std::size_t>(LossClass::kCount); ++i) {
            sum += bucket_[i];
        }
        return sum == total_;
    }

    // THE CONTRACT, HALF TWO: the fleet-episode. The ledger cannot derive this and must never
    // try -- it counts the ticks it was called on, and whether that is every tick of the episode
    // is the entire question. Only the simulator's own clock can answer it, so the caller that
    // observes that clock states it here, and the ledger reports whether it agrees.
    void expect(long long expected_ticks) { expected_ticks_ = expected_ticks; }
    long long expected_ticks() const { return expected_ticks_; }

    // THE TICKS NO OBSERVATION COULD JUDGE. A tick is classified from the NEXT protected
    // observation, so the LAST tick of the episode has none. It is STATED here, at exactly n, and
    // `expected_ticks` STAYS the fleet-episode: shrinking the expectation to n*(T-1) would make
    // the tick vanish instead of accounting for it, which is the one thing this ledger exists to
    // stop. Silence is not a pass -- a deferred ledger that never says so does not close.
    void set_unobserved_final(long long robot_ticks) { unobserved_final_ = robot_ticks; }
    long long unobserved_final() const { return unobserved_final_; }

    // Signed on purpose. A NEGATIVE residue is a different bug with a different owner -- the
    // ledger was called MORE often than the clock advanced -- and it must surface, not wrap.
    long long residue() const { return expected_ticks_ - total_ - unobserved_final_; }

    // THE GATE. Both halves, and an unstated expectation FAILS: a ledger that was never told what
    // the episode was may not report that it covered it. Silence is not a pass.
    bool closes() const { return exclusive() && expected_ticks_ > 0 && residue() == 0; }

private:
    long long total_ = 0;
    long long expected_ticks_ = 0;
    long long unobserved_final_ = 0;
    long long bucket_[static_cast<std::size_t>(LossClass::kCount)] = {0};
};

}  // namespace atlas
