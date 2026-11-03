// P4d RED -- THE ERRAND AGE. Framework-FREE: stdlib + atlas headers only.
//
// TWO OF THE FIVE PRIORITY TERMS ARE DEAD CODE. `priority_key` (joint/priority_seed.cpp:34-52)
// reads five things:
//
//     committed_rank      set   (a binary)
//     opened_rank         set   (a binary)
//     starvation_rank     <-- READ FROM `in.starvation_urgency`, WHICH NOTHING IN THE CODEBASE
//                             EVER WRITES. I grepped: the only occurrence outside the struct
//                             declaration is the line that reads it.
//     errand_soon_rank    <-- READ FROM `in.next_errand_completes_within_prefix`, ALSO NEVER
//                             WRITTEN. Same story.
//     blocked_age_rank    set   -- from FairnessLedger::wait_age, WHICH RESETS TO 0 THE MOMENT
//                             THE ROBOT MOVES (fairness_ledger.h:47).
//
// So for a FLOWING fleet -- one where robots are moving, which is the fleet we are trying to make
// faster -- three of the five terms are CONSTANT, and the order collapses to
//
//     fairness_rank = (id + tick/period) % modulus
//
// a rotating ring that carries NO INFORMATION about who is closest to finishing a task. Atlas has
// been resolving every contested cell in the fleet with a round-robin.
//
// THE INCUMBENT USES ERRAND AGE (planner.cpp:405, :731): a counter that grows for as long as a
// robot KEEPS THE SAME TASK, is bumped hard on a dead-end cell, and RESETS ONLY WHEN THE ROBOT IS
// GIVEN A NEW ERRAND -- crucially, NOT when it moves. So a robot that has been carrying one task a
// long time outranks a robot that just picked one up, and it keeps outranking it all the way to the
// drop-off. That is a strict, stable total order over "who should be allowed through first", and it
// is exactly what atlas's rotating ring throws away.
//
// WHY THIS BLOCKS P4c. The multi-step cell claim (measured: -8.0% on maze, which is DETERMINISTIC,
// so real) makes a claiming robot UNPUSHABLE for the rest of the rollout. Locking in a decision is
// only an improvement if the decision was worth locking. Lock in a round-robin and you have merely
// made an arbitrary order permanent -- which is what the counters said: PIBT `moved` fell 23%,
// held_contended ROSE 12%, and every quantity the mechanism was supposed to improve moved the other
// way.
#include <cstdio>
#include <vector>

#include "core/orientation.h"
#include "core/robot_state.h"
#include "joint/priority_seed.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

atlas::RobotState at(int id, int cell, long long tick) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::NA, 0, 3, 0, 0, false, tick);
}

// ============ 1. AN OLD ERRAND OUTRANKS A FRESH ONE, EVEN WHEN BOTH ROBOTS ARE MOVING ==========
// This is the whole point. Both robots are flowing, so blocked_age is 0 for both (it resets on
// every move) and the CURRENT key cannot tell them apart at all -- it falls through to the rotating
// ring. The robot that has been carrying its task for 200 steps must win.
void test_an_older_errand_outranks_a_fresher_one() {
    atlas::FairnessConfig fair;

    atlas::PriorityInputs old_errand;
    old_errand.blocked_age = 0;          // it is MOVING, so the fairness ledger has cleared it
    old_errand.starvation_urgency = 200; // ...but it has held this task for 200 steps

    atlas::PriorityInputs fresh;
    fresh.blocked_age = 0;               // also moving
    fresh.starvation_urgency = 1;        // and it picked its task up a moment ago

    const atlas::PriorityKey a = atlas::priority_key(at(7, 10, 500), old_errand, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(3, 20, 500), fresh, fair, 64);

    check(a < b,
          "THE OLDER ERRAND GOES FIRST. Both robots are moving, so blocked_age is 0 for both and "
          "the rest of the key is identical -- today atlas would resolve this with a ROUND ROBIN "
          "on robot id. The robot that has been carrying its task longest is the one closest to "
          "finishing it, and it is the one that should be let through a contested cell");
}

// ================== 2. AND THE AGE MUST NOT BE THE ONE THAT RESETS WHEN IT MOVES ===============
// FairnessLedger::wait_age resets to 0 on every move (fairness_ledger.h:47) -- correct for what it
// is (an anti-starvation backstop for a robot that keeps YIELDING), and useless as a measure of who
// is close to finishing. The errand age is a DIFFERENT quantity and must not be confused with it:
// it survives movement, and dies only when the errand does.
void test_the_errand_age_is_not_the_blocked_age() {
    atlas::FairnessConfig fair;

    // A robot that has moved every single step -- blocked_age 0 -- but has carried its task 300
    // steps. It is nearly at the drop-off.
    atlas::PriorityInputs nearly_done;
    nearly_done.blocked_age = 0;
    nearly_done.starvation_urgency = 300;

    // A robot that has been stuck yielding for 5 steps with a task it just took.
    atlas::PriorityInputs just_started_but_stuck;
    just_started_but_stuck.blocked_age = 5;
    just_started_but_stuck.starvation_urgency = 0;

    const atlas::PriorityKey a = atlas::priority_key(at(1, 10, 900), nearly_done, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(2, 20, 900), just_started_but_stuck, fair, 64);

    check(a < b,
          "ERRAND AGE OUTRANKS BLOCKED AGE, and it must: `starvation_rank` sits ABOVE "
          "`blocked_age_rank` in the key. A robot three hundred steps into a task beats one that "
          "has been stuck for five with a task it just picked up. blocked_age is an anti-starvation "
          "backstop for a robot that keeps YIELDING -- it is not, and was never, a measure of who "
          "is close to finishing");
}

// ================== 3. THE FIELD THE KEY READS IS ACTUALLY REACHABLE ===========================
// Before this node, `starvation_urgency` was declared, read by priority_key, and WRITTEN BY
// NOTHING. A field nobody sets is not a policy; it is a comment with a type.
void test_the_urgency_field_changes_the_order_at_all() {
    atlas::FairnessConfig fair;
    atlas::PriorityInputs lo;
    atlas::PriorityInputs hi;
    hi.starvation_urgency = 1;

    const atlas::PriorityKey a = atlas::priority_key(at(5, 10, 0), hi, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(5, 10, 0), lo, fair, 64);
    check(a < b,
          "the urgency field REACHES the order. It always could -- priority_key has read it since "
          "R4 -- and nothing in the codebase has ever written a nonzero value into it");
}

}  // namespace

int main() {
    test_an_older_errand_outranks_a_fresher_one();
    test_the_errand_age_is_not_the_blocked_age();
    test_the_urgency_field_changes_the_order_at_all();

    if (failures != 0) {
        std::printf("errand_age_priority_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("errand_age_priority_test: OK\n");
    return 0;
}
