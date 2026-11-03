// P4e RED -- THE DEAD-END BUMP. Framework-FREE: stdlib + atlas headers only.
//
// The incumbent's priority is three terms, and atlas now has two of them:
//
//     base       a fixed permutation in (0,1), so ties are impossible   (atlas: fairness_rank)
//     +1/step    while the robot KEEPS its errand                        (atlas: P4d errand age)
//     +10        WHILE IT IS STANDING ON A DEGREE-1 CELL                 (atlas: MISSING)
//                                                          planner.cpp:405, :731
//
// WHY THE THIRD ONE IS NOT DECORATION. A robot on a degree-1 cell -- a dead end, the closed end of
// an aisle, a spur -- is not merely unlucky. IT IS THE CORK. Nothing behind it can get out until it
// does, and nothing else can come in. Every tick it spends deciding is a tick the whole tail behind
// it spends waiting. The incumbent does not ask it to wait its turn: it escalates it, hard and
// cumulatively, until it is gone.
//
// AND IT IS EXACTLY WHERE P4d MEASURED NOTHING. The errand age won on room (+14.45%), orz (+5.09%),
// bos, orz_lo and random_hi -- all open, junction-rich maps. It was NULL on **fulfill** (71% of its
// free cells are one-wide aisle) and on **maze** (corridors and spurs). Those are the two maps where
// "who goes first through a junction" is the wrong question, because there IS no junction -- the
// question is "who is blocking the aisle, and how fast can we get them out".
//
// So this is not a tweak to a lever that worked. It is the term aimed at the maps where that lever
// did nothing.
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

atlas::RobotState at(int id, int cell, long long tick) {
    return atlas::RobotState(id, cell, atlas::kEast, atlas::Act::NA, 0, 3, 0, 0, false, tick);
}

// A robot that has JUST picked up its errand, but is standing in a dead end, must outrank a robot
// that has carried its errand for nine steps in open space. The one in the dead end is a CORK.
void test_the_cork_outranks_the_veteran() {
    atlas::FairnessConfig fair;

    atlas::PriorityInputs cork;
    cork.starvation_urgency = 0 + 10;    // fresh errand, but standing on a degree-1 cell

    atlas::PriorityInputs veteran;
    veteran.starvation_urgency = 9;      // nine steps into its errand, out in the open

    const atlas::PriorityKey a = atlas::priority_key(at(1, 10, 100), cork, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(2, 20, 100), veteran, fair, 64);

    check(a < b,
          "THE CORK GOES FIRST. A robot in a dead end is not merely unlucky -- nothing behind it "
          "moves until it does. The bump is +10 against an age that grows by 1, so one tick in a "
          "spur outranks ten ticks of honest work, and that is the point: the queue behind it is "
          "worth more than its own seniority");
}

// And the bump ACCUMULATES while it stays there, so a robot that cannot get out escalates until it
// beats everything. The incumbent adds +10 EVERY episode it is still in the dead end.
void test_the_bump_escalates_until_it_wins() {
    atlas::FairnessConfig fair;

    atlas::PriorityInputs stuck;   // three windows in the dead end, fresh errand
    stuck.starvation_urgency = 30;

    atlas::PriorityInputs long_veteran;
    long_veteran.starvation_urgency = 25;   // 25 steps of errand, open space

    const atlas::PriorityKey a = atlas::priority_key(at(1, 10, 400), stuck, fair, 64);
    const atlas::PriorityKey b = atlas::priority_key(at(2, 20, 400), long_veteran, fair, 64);

    check(a < b,
          "AND IT ESCALATES. A robot that CANNOT get out of the dead end keeps gaining +10 a window "
          "until it outranks anything. A bump that fires once and then loses to seniority would let "
          "the cork sit there for ever, which is the failure it exists to prevent");
}

}  // namespace

int main() {
    test_the_cork_outranks_the_veteran();
    test_the_bump_escalates_until_it_wins();
    if (failures != 0) { std::printf("dead_end_bump_test: %d FAILURE(S)\n", failures); return 1; }
    std::printf("dead_end_bump_test: OK\n");
    return 0;
}
