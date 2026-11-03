// M0 RED -- THE HEADROOM LEDGER MUST BE EXCLUSIVE, OR IT INVENTS HEADROOM.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY. P11 gave a better seed, not 2x. On fulfill the candidate finished 694 tasks against
// the incumbent's 1981; the 2x bar is 3962 -- a further 5.7x. A gap that size cannot be
// tuned away, so the loss has to be ATTRIBUTED before anything is built. And it has to be
// attributed EXCLUSIVELY: a waterfall whose buckets overlap can show a 3x opportunity that
// is really the same 1.5x counted twice, and then every node it authorises is built against
// a number that was never there.
//
// The classes have DIFFERENT OWNERS, which is the entire reason for splitting them:
//   no_errand      the scheduler's           starved        publication's
//   no_route       route supply's            contended      the joint layer's
//   stopped_order  the temporal order's      stopped_cert   geometry's
//   delayed        nobody's                  turning        the route's shape
//
// Properties pinned here:
//   1. EXCLUSIVE AND EXHAUSTIVE. Every tick lands in exactly one class; the classes sum to
//      the total. If this fails, every share is worthless.
//   2. THE PLANNER'S VERDICT OUTRANKS THE EXECUTOR'S. A robot the planner HELD has an empty
//      queue -- but it is CONTENDED, not STARVED. Reading the empty queue and calling it
//      starvation blames publication for the joint layer's failure, and that is the single
//      most tempting mistake this ledger exists to prevent.
//   3. A DELAY IS NOBODY'S FAULT and outranks everything, so it can neither flatter nor damn
//      a mechanism -- and it is removed from the actionable denominator.
//   4. A ROTATION IS NOT PROGRESS. It is legal, it is necessary, it costs three ticks, and
//      it closes no task. It gets its own class rather than hiding inside "moving".
//   5. STOPPED SPLITS BY WHO STOPPED IT. The order and the certificate are different
//      defects with different fixes.
#include <cstdio>
#include <vector>

#include "core/loss_class.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::LossClass;
using atlas::PlanDisposition;
using atlas::TickFacts;

TickFacts planned_and_stuck() {
    TickFacts f;
    f.disposition = PlanDisposition::kPlanned;
    f.queue_empty = false;
    f.executed = false;
    return f;
}

// 2: THE ONE THAT MATTERS. A robot the PLANNER held has an empty queue -- and calling that
// "starved" blames the publication layer for the joint layer's failure.
void test_held_is_contended_not_starved() {
    TickFacts held;
    held.disposition = PlanDisposition::kHeld;
    held.queue_empty = true;        // ... which is EXACTLY what a starved robot looks like
    check(atlas::classify(held) == LossClass::kContended,
          "a robot the PLANNER held is CONTENDED -- not starved, though its queue is empty");

    TickFacts starved;
    starved.disposition = PlanDisposition::kPlanned;   // the planner DID move it
    starved.queue_empty = true;                        // and the motion never arrived
    check(atlas::classify(starved) == LossClass::kStarved,
          "a robot the planner MOVED, whose motion never reached the queue, IS starved");

    // The two are indistinguishable from the executor's side. That is why the planner has
    // to publish its verdict, and why this ledger takes it.
    check(held.queue_empty == starved.queue_empty,
          "and the executor cannot tell them apart -- both have an empty queue");
}

// 1: exclusive and exhaustive, over every reachable combination.
void test_exclusive_and_exhaustive() {
    atlas::M0Ledger led;
    long long n = 0;
    for (int d = 0; d < 4; ++d) {
        for (int delayed = 0; delayed < 2; ++delayed) {
            for (int empty = 0; empty < 2; ++empty) {
                for (int exec = 0; exec < 2; ++exec) {
                    for (int fwd = 0; fwd < 2; ++fwd) {
                        for (int ord = 0; ord < 2; ++ord) {
                            TickFacts f;
                            f.disposition = static_cast<PlanDisposition>(d);
                            f.delayed = delayed != 0;
                            f.queue_empty = empty != 0;
                            f.executed = exec != 0;
                            f.executed_forward = fwd != 0;
                            f.stopped_by_order = ord != 0;
                            led.add(f);
                            ++n;
                        }
                    }
                }
            }
        }
    }
    check(led.total() == n, "every tick is counted once");
    check(led.exclusive(),
          "EXCLUSIVE AND EXHAUSTIVE: the classes sum to the total over every combination");
}

// 3: a delay is nobody's fault, outranks everything, and leaves the actionable denominator.
void test_delay_outranks_and_is_excluded() {
    TickFacts f = planned_and_stuck();
    f.delayed = true;
    check(atlas::classify(f) == LossClass::kDelayed,
          "an exogenous delay outranks every explanation we might prefer");

    atlas::M0Ledger led;
    for (int i = 0; i < 50; ++i) {
        TickFacts d;
        d.delayed = true;
        led.add(d);
    }
    for (int i = 0; i < 50; ++i) led.add(planned_and_stuck());   // stopped by certificate
    check(led.share(LossClass::kStoppedByCertificate) == 0.5,
          "raw share dilutes a real defect with the simulator's own delays");
    check(led.actionable_share(LossClass::kStoppedByCertificate) == 1.0,
          "the ACTIONABLE share does not -- a delay-heavy map cannot flatter the planner");
    check(led.exclusive(), "and it still closes");
}

// 4: a rotation is legal, necessary, three ticks long, and closes no task.
void test_a_rotation_is_not_progress() {
    TickFacts turning;
    turning.disposition = PlanDisposition::kPlanned;
    turning.queue_empty = false;
    turning.executed = true;
    turning.executed_forward = false;
    check(atlas::classify(turning) == LossClass::kTurning,
          "a rotation is TURNING -- real work, real time, zero progress");

    TickFacts forward = turning;
    forward.executed_forward = true;
    check(atlas::classify(forward) == LossClass::kProductive,
          "only a forward move is productive");
}

// 5: the order and the certificate are different defects with different fixes.
void test_stopped_splits_by_owner() {
    TickFacts by_order = planned_and_stuck();
    by_order.stopped_by_order = true;
    check(atlas::classify(by_order) == LossClass::kStoppedByOrder,
          "held by the ORDER: its turn has not come");

    TickFacts by_cert = planned_and_stuck();
    by_cert.stopped_by_order = false;
    check(atlas::classify(by_cert) == LossClass::kStoppedByCertificate,
          "held by the CERTIFICATE: the move is not safe right now");
}

// 1 (the other half): the scheduler's and route supply's classes are not the planner's.
void test_upstream_classes() {
    TickFacts none;
    none.disposition = PlanDisposition::kNoErrand;
    check(atlas::classify(none) == LossClass::kNoErrand,
          "no errand: the SCHEDULER's account, never the planner's");

    TickFacts unroutable;
    unroutable.disposition = PlanDisposition::kNoRoute;
    check(atlas::classify(unroutable) == LossClass::kNoRoute,
          "errand but no route: ROUTE SUPPLY's account, never the joint layer's");
}

// 6: THE FLEET-EPISODE CONTRACT -- exclusive() CANNOT SEE A TICK THAT WAS NEVER COUNTED.
//
// This is the hole the ledger shipped with, and it is not hypothetical. `exclusive()` returns
// `sum(buckets) == total_`, and `total_` IS the number of add() calls. It answers "did I file
// every tick I counted" and never "did I count every tick of the episode" -- a SELF-REFERENTIAL
// conservation check, which is no check at all.
//
// MEASURED, on the committed six-map evidence (atlas/plans/evidence/m0cut_v2/): every row prints
// `exclusive=1`, and every row's `ticks` divided by its fleet is 2870 -- against a 3000-tick
// episode. Identically on all six maps, from a 40-robot maze to a 3600-robot orz. (That instance
// of the gap turned out to be a telemetry CADENCE artifact, not lost ticks. Which is the point:
// the ledger could not tell the difference, and neither could anyone reading it.)
//
// So the ledger must be TOLD what the episode was, by the only thing that knows -- the simulator's
// own clock -- and must then say whether it counted it. `expected_ticks` is that statement,
// `residue` is the arithmetic, and `closes()` is the gate.
void test_ledger_does_not_close_when_ticks_were_never_counted() {
    const long long robots = 40;
    const long long episode = 3000;
    const long long counted = 2870;    // what the six-map evidence actually reported

    atlas::M0Ledger led;
    for (long long i = 0; i < robots * counted; ++i) led.add(planned_and_stuck());
    led.expect(robots * episode);

    check(led.exclusive(),
          "the buckets DO sum to the number of add() calls -- exclusive() is TRUE, and it is "
          "true in every one of the six evidence rows that were 130 robot-ticks per robot short");
    check(led.expected_ticks() == robots * episode,
          "the ledger must carry the fleet-episode the simulator says happened");
    check(led.residue() == robots * (episode - counted),
          "and it must say exactly how many robot-ticks it never saw (40 x 130 = 5200)");
    check(!led.closes(),
          "THE GATE: a ledger that never counted 4.33% of the episode DOES NOT CLOSE, however "
          "neatly the ticks it did count are filed");
}

void test_ledger_closes_when_the_episode_is_complete() {
    const long long robots = 7;
    const long long episode = 11;

    atlas::M0Ledger led;
    for (long long i = 0; i < robots * episode; ++i) led.add(planned_and_stuck());
    led.expect(robots * episode);

    check(led.residue() == 0, "every robot-tick of the episode is accounted for");
    check(led.closes(), "and only then does the ledger close");
}

void test_a_ledger_never_told_the_episode_cannot_claim_to_close() {
    atlas::M0Ledger led;
    for (int i = 0; i < 100; ++i) led.add(planned_and_stuck());
    check(led.exclusive(), "its buckets still sum to its own total");
    check(!led.closes(),
          "but an unstated expectation is not a satisfied one. A ledger that was never told what "
          "the episode was may not report that it covered it -- silence must fail, not pass");
}

// A residue can be NEGATIVE, and that is a different bug with a different owner: the ledger was
// called MORE often than the simulator's clock advanced. It must fail too, not wrap into a pass.
void test_over_counting_also_fails() {
    atlas::M0Ledger led;
    for (int i = 0; i < 120; ++i) led.add(planned_and_stuck());
    led.expect(100);
    check(led.residue() == -20, "over-counting is reported as a negative residue, not hidden");
    check(!led.closes(), "and it does not close either");
}

// 7: EXECUTED IS NOT INTENDED, AND THE LEDGER CONFUSED THEM. RULES.md section 7, verbatim:
//
//     "A planned, published, staged, or GO-commanded action is not called executed until the NEXT
//      PROTECTED OBSERVATION confirms counter, cell, or orientation progress."
//
// The old ledger read `executing = committed || (go && !queue_empty)` -- what the executor INTENDED
// at the moment it was called. The A-lite cross-tab measured what that cost, on one run of each map,
// against the simulator's own record of what happened:
//
//     maze    58 robot-ticks booked as a motion that never moved   (30 stopped, 28 delay-started)
//     room  2283                                                   (478 stopped, 1805 delay-started)
//
// Residual: ZERO. There is no third mechanism, and both causes are the same root -- a decision taken
// on state read BEFORE the tick it decides. So `executed` now means CONFIRMED, and the thing that
// confirms it is the next protected observation.
void test_a_committed_robot_the_executor_stopped_is_not_productive() {
    TickFacts f;
    f.disposition = PlanDisposition::kPlanned;
    f.queue_empty = false;          // it HAS work staged
    f.executed = false;             // ... and the next observation says its counter did not move
    f.executed_forward = false;
    check(atlas::classify(f) == LossClass::kStoppedByCertificate,
          "a robot mid-forward that was STOPPED made no progress. Its counter is live, which is why "
          "the old ledger called it PRODUCTIVE -- and the simulator recorded a W");
}

void test_a_robot_whose_delay_started_this_tick_is_delayed_not_productive() {
    TickFacts f;
    f.disposition = PlanDisposition::kPlanned;
    f.queue_empty = false;
    f.executed = false;
    f.delayed = true;               // the TRUE delay OF THAT TICK, readable only on the next one
    check(atlas::classify(f) == LossClass::kDelayed,
          "the executor read D(t-1) and commanded GO; the simulator applied D(t) and forced a W. "
          "The tick belongs to the delay, not to the planner -- and this was 79% of room's gap");
}

void test_only_a_confirmed_motion_is_a_motion() {
    TickFacts fw;
    fw.disposition = PlanDisposition::kPlanned;
    fw.queue_empty = false;
    fw.executed = true;
    fw.executed_forward = true;
    check(atlas::classify(fw) == LossClass::kProductive, "a CONFIRMED forward is productive");

    TickFacts turn = fw;
    turn.executed_forward = false;
    check(atlas::classify(turn) == LossClass::kTurning, "a CONFIRMED rotation is turning");
}

// 8: THE FINAL TICK HAS NO NEXT OBSERVATION. It is STATED, and `expected` is NOT shrunk to hide it.
void test_the_unobserved_final_tick_is_accounted_never_dropped() {
    const long long robots = 5;
    const long long episode = 4;

    atlas::M0Ledger led;
    for (long long i = 0; i < robots * (episode - 1); ++i) led.add(planned_and_stuck());
    led.expect(robots * episode);

    check(!led.closes(),
          "a deferred ledger is one tick short until it SAYS so -- silence must fail, not pass");
    led.set_unobserved_final(robots);
    check(led.unobserved_final() == robots, "and it says how many");
    check(led.residue() == 0, "and only then does the arithmetic close");
    check(led.closes(), "and the ledger closes");
    check(led.expected_ticks() == robots * episode,
          "EXPECTED IS STILL THE FLEET-EPISODE. Shrinking it to n*(T-1) would make the missing tick "
          "vanish instead of accounting for it, which is the one thing this ledger exists to stop");
}

}  // namespace

int main() {
    test_held_is_contended_not_starved();
    test_exclusive_and_exhaustive();
    test_delay_outranks_and_is_excluded();
    test_a_rotation_is_not_progress();
    test_stopped_splits_by_owner();
    test_upstream_classes();
    test_ledger_does_not_close_when_ticks_were_never_counted();
    test_ledger_closes_when_the_episode_is_complete();
    test_a_ledger_never_told_the_episode_cannot_claim_to_close();
    test_over_counting_also_fails();
    test_a_committed_robot_the_executor_stopped_is_not_productive();
    test_a_robot_whose_delay_started_this_tick_is_delayed_not_productive();
    test_only_a_confirmed_motion_is_a_motion();
    test_the_unobserved_final_tick_is_accounted_never_dropped();

    if (failures != 0) {
        std::printf("loss_class_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("loss_class_test: OK\n");
    return 0;
}
