// P4d-fix RED -- THE BACKSTOP MUST BE REACHABLE. Framework-FREE: stdlib + atlas headers only.
//
// THE LIVELOCK P4d SHIPPED WITH, AND WHY THE KEY ORDER CAUSED IT.
//
// `priority_key` compares lexicographically (joint/priority_seed.h:89-97):
//
//     committed_rank  ->  opened_rank  ->  starvation_rank  ->  errand_soon_rank
//                                                            ->  blocked_age_rank
//                                                            ->  fairness_rank  ->  robot_id
//
// P4d fills starvation_rank with the ERRAND AGE. That age is EQUAL-RATE MONOTONE: every task-holder
// gains exactly +1 per window. So two robots' ages differ by a CONSTANT FIXED AT PICKUP -- a gap
// that never closes, in either direction, for as long as both hold their tasks.
//
// Which means starvation_rank essentially NEVER TIES. Which means the two terms below it --
// blocked_age_rank (the ONLY term that can close a gap: it grows for a robot that keeps YIELDING,
// fairness_ledger.h:49) and fairness_rank (the rotating epoch that exists precisely to stop a robot
// being permanently outranked) -- are STRUCTURALLY UNREACHABLE for essentially every contention in
// the fleet.
//
// IN A CORRIDOR, THE SAME ROBOT THEN WINS EVERY STEP, FOR EVER.
//
// Measured, and it is a NAMED GATE FAILURE, not a wobble:
//     maze_seed5_B:  no_progress_max=0.441  GATE_no_progress(<=0.10)=FAIL
//     maze_seed5_A:  no_progress_max=0.000  PASS  (worst of all eight controls: 0.079)
//     maze deltas:   [+7, -3, -5, -9, -52, -3, -18, -3]     <- the -52 IS seed 5.
//
// I demoted the anti-starvation backstop below seniority and it stopped working. That is the whole
// bug, and it is mine.
//
// THE PRINCIPLE: seniority may order a fleet that is FLOWING. But a robot that has been BLOCKED past
// a bar must jump the queue regardless of anyone's seniority, or it never moves again. An
// anti-starvation term that a senior robot can outrank is not a backstop; it is a suggestion.
#include <cstdio>
#include <vector>

#include "core/orientation.h"
#include "core/robot_state.h"
#include "joint/priority_seed.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) { ++failures; std::printf("  FAIL: %s\n", what); }
}

atlas::RobotState at(int id, int cell) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::NA, 0, 3, 0, 0, false, 500);
}

// ============ 1. A ROBOT BLOCKED PAST THE BAR OUTRANKS ANY SENIORITY ==========================
void test_the_blocked_robot_jumps_the_queue() {
    atlas::FairnessConfig fair;

    // The veteran: 300 windows into its errand, flowing (blocked_age 0). Under P4d as shipped it
    // wins every contested cell against anyone younger, for ever.
    atlas::PriorityInputs veteran;
    veteran.starvation_urgency = atlas::escalated_urgency(300, 0, /*bar=*/3);

    // The corked robot: it picked its task up moments ago (age 1) and has YIELDED for five
    // consecutive windows. It is the one that is starving.
    atlas::PriorityInputs corked;
    corked.starvation_urgency = atlas::escalated_urgency(1, 5, /*bar=*/3);
    corked.blocked_age = 5;

    const atlas::PriorityKey v = atlas::priority_key(at(1, 10), veteran, fair, 64);
    const atlas::PriorityKey c = atlas::priority_key(at(2, 20), corked, fair, 64);

    check(c < v,
          "THE STARVING ROBOT GOES FIRST, and no amount of seniority may outrank it. A robot that "
          "has yielded five windows running is not merely unlucky -- it is in a LIVELOCK, and the "
          "term that exists to break it (blocked_age) sits BELOW seniority in the key, where a "
          "veteran can outrank it for ever. That is what livelocked maze seed 5 at "
          "no_progress_max=0.441");
}

// ============ 2. BUT A BRIEF YIELD MUST NOT OVERTURN THE ORDER =================================
// If ANY blocked_age beat seniority, the errand-age order would be destroyed: in a busy fleet
// robots yield transiently all the time, and the mechanism that won room +14.45% would be gone.
// The escalation is a BAR, not a gradient.
void test_a_brief_yield_does_not_overturn_seniority() {
    atlas::FairnessConfig fair;

    atlas::PriorityInputs veteran;
    veteran.starvation_urgency = atlas::escalated_urgency(300, 0, /*bar=*/3);

    atlas::PriorityInputs briefly_yielded;   // ONE window of yielding: normal traffic, not starving
    briefly_yielded.starvation_urgency = atlas::escalated_urgency(1, 1, /*bar=*/3);
    briefly_yielded.blocked_age = 1;

    const atlas::PriorityKey v = atlas::priority_key(at(1, 10), veteran, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(2, 20), briefly_yielded, fair, 64);

    check(v < b,
          "AND A BRIEF YIELD CHANGES NOTHING. Robots yield transiently all the time; if any yield "
          "beat seniority, the order that won room +14.45% would be gone. The escalation is a BAR "
          "-- cross it and you jump the queue -- not a gradient that erodes the mechanism");
}

// ============ 3. AND IT ESCALATES, SO THE LOSER OF A LIVELOCK EVENTUALLY WINS ==================
void test_two_corked_robots_are_ordered_by_how_long_they_have_starved() {
    atlas::FairnessConfig fair;

    atlas::PriorityInputs stuck_longer;
    stuck_longer.starvation_urgency = atlas::escalated_urgency(1, 9, /*bar=*/3);
    stuck_longer.blocked_age = 9;

    atlas::PriorityInputs stuck_less;
    stuck_less.starvation_urgency = atlas::escalated_urgency(1, 4, /*bar=*/3);
    stuck_less.blocked_age = 4;

    const atlas::PriorityKey a = atlas::priority_key(at(1, 10), stuck_longer, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(2, 20), stuck_less, fair, 64);

    check(a < b,
          "and among robots that are BOTH starving, the one starving longest goes first -- so a "
          "livelock always resolves, and always in favour of the robot that has waited most");
}

}  // namespace

int main() {
    test_the_blocked_robot_jumps_the_queue();
    test_a_brief_yield_does_not_overturn_seniority();
    test_two_corked_robots_are_ordered_by_how_long_they_have_starved();
    if (failures != 0) { std::printf("starvation_escalation_test: %d FAILURE(S)\n", failures); return 1; }
    std::printf("starvation_escalation_test: OK\n");
    return 0;
}
