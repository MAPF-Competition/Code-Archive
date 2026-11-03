// A-lite RED (2/2) -- THE SHADOW CROSS-TAB. Framework-FREE.
//
// It answers ONE question, and it must not be able to answer it approximately: for each robot-tick,
// what did the executor DECIDE, what did M0 BOOK, and what did the next protected observation
// actually CONFIRM. Every robot-tick lands in exactly one cell. What is left over is `pending_final`
// -- the last tick, which no observation ever judged -- and `unclassified`, which must be ZERO.
//
// RULES.md section 7 is the definition of "executed", quoted rather than paraphrased:
//     "A planned, published, staged, or GO-commanded action is not called executed until the next
//      protected observation confirms counter, cell, or orientation progress."
#include <cstdio>

#include "core/action.h"
#include "core/loss_class.h"
#include "exec/exec_decision.h"
#include "telemetry/shadow_crosstab.h"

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
using atlas::LossClass;
using atlas::Observed;
using atlas::ShadowCrossTab;

// 1: THE PROTECTED OBSERVATION IS THE ONLY AUTHORITY ON WHETHER SOMETHING EXECUTED.
void test_a_stopped_robot_did_not_execute_however_it_was_classified() {
    check(atlas::observe(/*before*/10, 0, 2, /*now*/10, 0, 2, Act::FW) == Observed::kNone,
          "same cell, same orientation, same counter: NOTHING happened. A robot mid-forward that "
          "was STOPPED looks exactly like this -- and M0 books it as productive");
}

void test_an_advancing_counter_is_execution() {
    check(atlas::observe(10, 0, 1, 10, 0, 2, Act::FW) == Observed::kForward,
          "the counter moved and a forward is in flight: it executed a forward tick");
    check(atlas::observe(10, 0, 1, 10, 0, 2, Act::CR) == Observed::kTurn,
          "the counter moved and a rotation is in flight: it executed a rotation tick");
}

void test_a_completed_motion_is_read_from_the_cell_and_the_orientation() {
    check(atlas::observe(10, 0, 2, /*cell=*/11, 0, /*counter=*/0, Act::NA) == Observed::kForward,
          "the CELL changed: a forward completed, and the counter reset -- so the counter alone "
          "would have read as 'no progress'");
    check(atlas::observe(10, 0, 2, 10, /*ori=*/1, /*counter=*/0, Act::NA) == Observed::kTurn,
          "the ORIENTATION changed: a rotation completed");
}

// 2: EXCLUSIVE, AND IT CLOSES, OR IT IS NOT A CROSS-TAB.
void test_every_robot_tick_lands_in_exactly_one_cell() {
    ShadowCrossTab t;
    t.add(ExecShape::kCommittedFrontMatch, LossClass::kProductive, Observed::kForward);
    t.add(ExecShape::kCommittedFrontMatch, LossClass::kProductive, Observed::kForward);
    t.add(ExecShape::kBoundaryWaitFront, LossClass::kTurning, Observed::kNone);
    check(t.total() == 3, "three robot-ticks, three counts");
    check(t.cell(ExecShape::kCommittedFrontMatch, LossClass::kProductive, Observed::kForward) == 2,
          "and they land where they were put");
    check(t.cell(ExecShape::kBoundaryWaitFront, LossClass::kTurning, Observed::kNone) == 1,
          "THE CELL TO WATCH: a staged W is commanded GO, M0 books a ROTATION, and the protected "
          "observation says the robot did not move at all");
    check(t.cell(ExecShape::kQueueEmpty, LossClass::kStarved, Observed::kNone) == 0,
          "and nowhere else");
}

void test_the_final_tick_is_pending_and_never_guessed() {
    ShadowCrossTab t;
    const long long robots = 4;
    const long long ticks = 3;
    // Ticks 0 and 1 are judged by the observations at 1 and 2. The decisions of tick 2 are not.
    for (int k = 0; k < robots * (ticks - 1); ++k) {
        t.add(ExecShape::kQueueEmpty, LossClass::kNoErrand, Observed::kNone);
    }
    t.set_pending_final(robots);

    check(t.total() == robots * (ticks - 1), "only the ticks an observation could judge");
    check(t.pending_final() == robots,
          "and the final tick's decisions are STATED as unjudged, not invented");
    check(t.unclassified(robots * ticks) == 0,
          "UNCLASSIFIED IS ZERO: every robot-tick of the episode is either classified or pending");
    check(t.closes(robots * ticks), "and only then does the cross-tab close");
}

void test_a_dropped_robot_tick_fails_the_gate() {
    ShadowCrossTab t;
    t.add(ExecShape::kQueueEmpty, LossClass::kNoErrand, Observed::kNone);
    t.set_pending_final(4);
    check(!t.closes(4 * 3),
          "a cross-tab that lost 7 of 12 robot-ticks does not close, and must not be readable as "
          "though it had merely found nothing there");
    check(t.unclassified(4 * 3) == 7, "and it says exactly how many it lost");
}

}  // namespace

int main() {
    test_a_stopped_robot_did_not_execute_however_it_was_classified();
    test_an_advancing_counter_is_execution();
    test_a_completed_motion_is_read_from_the_cell_and_the_orientation();
    test_every_robot_tick_lands_in_exactly_one_cell();
    test_the_final_tick_is_pending_and_never_guessed();
    test_a_dropped_robot_tick_fails_the_gate();

    if (failures != 0) {
        std::printf("shadow_crosstab_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("shadow_crosstab_test: OK\n");
    return 0;
}
