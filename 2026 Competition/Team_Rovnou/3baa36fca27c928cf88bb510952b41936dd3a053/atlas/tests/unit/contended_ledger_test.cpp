// RED -- W0. "held_contended is 7.4% of every actionable tick" is a COUNTER, not a headroom.
// Framework-FREE: stdlib + atlas headers only.
//
// S2 proved the campaign's most expensive lesson twice: a wait counter is not recoverable
// throughput until a counterfactual says so. `no_errand` was 9.2% and filling it was HARM. Now
// `held_contended` is the largest ACTIONABLE hold in the default arm -- and before one line of a
// congestion-rematch mechanism is written, W0 must answer the only question that licenses it:
//
//   of the ticks a robot GAVE WAY because a rival took the one cell that closed its distance, how
//   many would have received GO if the SAME active fleet had been assigned so their routes did not
//   oppose on that edge -- and how many are structural, a queue or a shared bottleneck no
//   permutation of tasks can dissolve?
//
// The plan (H0) forbids selecting the A2 mechanism from the raw counter. It requires a closed
// counterfactual owner ledger: recoverable + structural + unknown == total contended, with
// unknown == 0. If the recoverable, opposite-edge share does not clear the pre-registered bar, the
// plan STOPS here and A2 is never built. This test pins that ledger.
//
// classify_contended is a PURE function of the facts available at the PIBT hold (pibt.cpp:416,
// the `best_nb_h < h_own_v` branch): who holds the cell the robot wanted, whether that blocker is
// itself moving, whether it shares this robot's errand, and how the two desired steps relate on the
// contended edge. It invents nothing the joint layer does not already know.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "telemetry/contended_ledger.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::classify_contended;
using atlas::ContendClass;
using atlas::ContendFacts;
using atlas::ContendLedger;
using atlas::EdgeRelation;

long long field(const std::string& s, const char* key) {
    const std::string k = std::string(" ") + key + "=";
    const std::size_t at = s.find(k);
    if (at == std::string::npos) return -1;
    return std::strtoll(s.c_str() + at + k.size(), nullptr, 10);
}

// A blocker that holds the cell we wanted, has its own errand, is itself advancing, and whose step
// relation on the contended edge we vary. Defaults describe the COMMON case: a moving, errand-
// holding rival crossing our path.
ContendFacts moving_rival() {
    ContendFacts f;
    f.blocker_identified = true;
    f.blocker_has_errand = true;
    f.blocker_is_moving = true;
    f.blocker_wants_my_cell = false;
    f.blocker_same_goal = false;
    f.edge_relation = EdgeRelation::kCrossing;
    return f;
}

void test_head_on_swap_is_recoverable_and_opposite_edge() {
    ContendFacts f = moving_rival();
    f.blocker_wants_my_cell = true;   // it wants MY cell and I want ITS cell: a pure swap
    const ContendClass c = classify_contended(f);
    check(c == ContendClass::kHeadOnSwap,
          "a robot that wants my cell while I want its cell is a HEAD-ON. PIBT cannot resolve a swap "
          "in one step; a different assignment that never opposed them on this edge could -- and it "
          "is exactly what the A2 opposite-edge mechanism would target");
    check(atlas::is_recoverable(c) && atlas::is_opposite_edge(c),
          "head-on is BOTH assignment-recoverable AND the opposite-edge subset A2 acts on");
}

void test_opposing_edge_is_recoverable_and_opposite_edge() {
    ContendFacts f = moving_rival();
    f.edge_relation = EdgeRelation::kOpposing;  // it is traversing the same corridor against me
    const ContendClass c = classify_contended(f);
    check(c == ContendClass::kOpposingEdge, "opposite-direction traffic on the contended edge");
    check(atlas::is_recoverable(c) && atlas::is_opposite_edge(c),
          "opposing traffic is the reference planner's whole mechanism: charge the wrong-way step "
          "and the aisle becomes one-way. It is recoverable and opposite-edge");
}

void test_shared_goal_is_recoverable_but_not_opposite_edge() {
    ContendFacts f = moving_rival();
    f.blocker_same_goal = true;   // we were assigned tasks whose current errand is the SAME cell
    const ContendClass c = classify_contended(f);
    check(c == ContendClass::kSharedGoal,
          "two robots routed to the SAME errand cell contend at the destination. Only one can be "
          "there; reassigning one to a different task dissolves it -- so it is assignment-"
          "recoverable -- but it is not an opposite-edge conflict and A2's edge term does not see it");
    check(atlas::is_recoverable(c) && !atlas::is_opposite_edge(c),
          "recoverable, but OUTSIDE A2's opposite-edge objective: W0 must report the two separately "
          "so A2 is not credited with headroom its mechanism cannot reach");
}

void test_crossing_is_recoverable_by_timing_not_opposite_edge() {
    ContendFacts f = moving_rival();  // kCrossing, different goal, moving, has errand
    const ContendClass c = classify_contended(f);
    check(c == ContendClass::kCrossing,
          "two differently-tasked robots whose paths merely cross at this cell: one goes, one waits "
          "a tick. Different timing resolves it, a different permutation might route around it");
    check(atlas::is_recoverable(c) && !atlas::is_opposite_edge(c), "recoverable by timing, not opposite-edge");
}

void test_same_direction_queue_is_structural() {
    ContendFacts f = moving_rival();
    f.edge_relation = EdgeRelation::kSameDir;   // it is ahead of me going the SAME way
    const ContendClass c = classify_contended(f);
    check(c == ContendClass::kSameDirQueue,
          "a rival moving the same direction ahead of me is a FOLLOWING QUEUE, not a conflict. No "
          "permutation of tasks removes the robot in front; it is structural");
    check(!atlas::is_recoverable(c), "a queue is not assignment-recoverable");
}

void test_a_parked_or_idle_blocker_is_structural() {
    ContendFacts held = moving_rival();
    held.blocker_is_moving = false;   // the blocker itself did not advance this step
    check(classify_contended(held) == ContendClass::kBlockerHeld,
          "if the cell I wanted is held by a robot that is ITSELF stuck, my wait belongs to that "
          "robot's cause (charged at its root elsewhere), not to my assignment");
    check(!atlas::is_recoverable(classify_contended(held)), "a stuck blocker is structural to my assignment");

    ContendFacts idle = moving_rival();
    idle.blocker_has_errand = false;  // the blocker is an idle robot with no errand
    check(classify_contended(idle) == ContendClass::kBlockerIdle,
          "an IDLE robot parked in my path is the S2 shape -- and S2 proved activating idle robots "
          "is HARM. It is not this mechanism's headroom");
    check(!atlas::is_recoverable(classify_contended(idle)), "an idle blocker is structural here");
}

void test_an_unidentified_blocker_is_the_closure_alarm() {
    ContendFacts f = moving_rival();
    f.blocker_identified = false;   // the cell was vetoed with no nameable holder
    check(classify_contended(f) == ContendClass::kUnknown,
          "if the ledger cannot name what blocked the cell, it says UNKNOWN and never guesses. The "
          "closure gate forbids this from being nonzero: an unexplained hold is an unclosed ledger");
    check(!atlas::is_recoverable(ContendClass::kUnknown), "unknown is never counted as headroom");
}

void test_the_ledger_closes_and_reports_the_two_shares() {
    ContendLedger led;
    // One of every class, plus a second head-on, built from the same fact fixtures.
    ContendFacts headon = moving_rival(); headon.blocker_wants_my_cell = true;
    ContendFacts opposing = moving_rival(); opposing.edge_relation = EdgeRelation::kOpposing;
    ContendFacts shared = moving_rival(); shared.blocker_same_goal = true;
    ContendFacts crossing = moving_rival();
    ContendFacts queue = moving_rival(); queue.edge_relation = EdgeRelation::kSameDir;
    ContendFacts held = moving_rival(); held.blocker_is_moving = false;
    ContendFacts idle = moving_rival(); idle.blocker_has_errand = false;

    led.note(classify_contended(headon));
    led.note(classify_contended(headon));   // two head-ons
    led.note(classify_contended(opposing));
    led.note(classify_contended(shared));
    led.note(classify_contended(crossing));
    led.note(classify_contended(queue));
    led.note(classify_contended(held));
    led.note(classify_contended(idle));

    check(led.total() == 8, "eight contended holds went in");
    check(led.unknown == 0, "and none was unexplained: unknown == 0 is the closure gate");
    check(led.recoverable() + led.structural() + led.unknown == led.total(),
          "recoverable + structural + unknown == total. A ledger whose parts do not sum to its "
          "whole cannot nominate anything");
    check(led.recoverable() == 5,
          "recoverable = 2 head-on + 1 opposing + 1 shared + 1 crossing = 5");
    check(led.opposite_edge() == 3, "opposite-edge subset = 2 head-on + 1 opposing");
    check(led.structural() == 3, "structural = queue + held + idle");
}

void test_the_line_carries_the_integer_counts_and_both_shares() {
    ContendLedger led;
    ContendFacts headon = moving_rival(); headon.blocker_wants_my_cell = true;
    ContendFacts queue = moving_rival(); queue.edge_relation = EdgeRelation::kSameDir;
    led.note(classify_contended(headon));
    led.note(classify_contended(queue));

    char buf[1024];
    const int n = atlas::format_contend_line(buf, sizeof(buf), led, /*errand_ticks=*/100);
    check(n > 0 && n == static_cast<int>(std::strlen(buf)), "the line reports the length it wrote");
    const std::string s(buf);
    check(s.rfind("[ATLAS:CONTEND] ", 0) == 0, "the owner tag leads the line");
    check(field(s, "contended_n") == 2, "contended_n");
    check(field(s, "head_on_n") == 1, "head_on_n");
    check(field(s, "same_dir_queue_n") == 1, "same_dir_queue_n");
    check(field(s, "recoverable_n") == 1, "recoverable_n");
    check(field(s, "opposite_edge_n") == 1, "opposite_edge_n");
    check(field(s, "structural_n") == 1, "structural_n");
    check(field(s, "unknown_n") == 0, "unknown_n -- the closure gate, printed so a verifier reads it");
}

}  // namespace

int main() {
    test_head_on_swap_is_recoverable_and_opposite_edge();
    test_opposing_edge_is_recoverable_and_opposite_edge();
    test_shared_goal_is_recoverable_but_not_opposite_edge();
    test_crossing_is_recoverable_by_timing_not_opposite_edge();
    test_same_direction_queue_is_structural();
    test_a_parked_or_idle_blocker_is_structural();
    test_an_unidentified_blocker_is_the_closure_alarm();
    test_the_ledger_closes_and_reports_the_two_shares();
    test_the_line_carries_the_integer_counts_and_both_shares();

    if (failures != 0) {
        std::printf("contended_ledger_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("contended_ledger_test: OK\n");
    return 0;
}
