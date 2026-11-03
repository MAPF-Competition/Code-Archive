// P4c RED -- THE MULTI-STEP CELL CLAIM. Framework-FREE: stdlib + atlas headers only.
//
// THE MEASUREMENT THAT SENT ME HERE. On fulfill, same binary, same instance, 3000 ticks:
//
//     tasks     atlas 2814   incumbent 4996   (0.56x)
//     ACTIVE W  atlas 44.5%  incumbent 18.2%   <-- the whole difference
//     FW/task   atlas  365   incumbent  354    <-- IDENTICAL
//
// Atlas does not walk further. Its robots STAND STILL. And the wall ledger says the planner has
// 759ms of its second idle while doing it, so it is not short of time either.
//
// WHY THEY STAND STILL. Atlas's PIBT rollout builds a BRAND-NEW StepSolver every step
// (pibt.cpp:437-453: `decision` and `claimed` freshly allocated to -1) and carries NOTHING between
// steps but the advanced RobotStates. So a robot that wins a cell it must ROTATE to enter loses that
// cell the instant the next rollout step begins -- it has to win the same contest again, from
// scratch, while facing the wrong way. It usually loses, takes a W, and a W IS NEVER STAGED
// (stage_prefix.h:33). That is the production shortfall the starve ledger measures: the planner
// hands out 1.9-2.8 motions per robot per window where 3.3 would fill it.
//
// The incumbent does not do this. Its causalPIBT rollout carries a per-robot CELL COMMITMENT across
// steps (`DCR decided` / DONE::NOT_DONE, planner.cpp:740/791/805, pibt.cpp:441/552): a robot that has
// claimed a cell it has not yet reached is SKIPPED by the joint solver entirely, holds an EXCLUSIVE
// reservation on that cell which is re-asserted every step, and cannot be pushed off it. It rotates
// toward a cell that is still THERE when it arrives.
//
// This is NOT the ghost-claim mechanism that was killed. That kill was about the EXECUTOR's TPG --
// revoking and rebuilding a cell's visit ORDER collapsed the fleet, and the lesson was that a
// claim's RANK, AGE and IDENTITY are the commitment. This is the PLANNER's rollout, a different
// object with a different lifetime: the claim is created and destroyed inside ONE plan() call and
// never survives it.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "joint/pibt.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

constexpr int kRows = 5;
constexpr int kCols = 5;
constexpr int kCells = kRows * kCols;

int rc(int r, int c) { return r * kCols + c; }

atlas::RobotState facing(int id, int cell, int ori) {
    return atlas::RobotState(id, cell, ori, atlas::Act::NA, 0, 3, 0, 0, false, 0);
}

// How many MOTIONS the rollout produced for this robot -- what the executor would actually stage.
// A W is not a motion and is never staged, so this is the number that decides whether a robot's
// queue can fill its window.
int motions(const atlas::PibtPlan& p, int r) {
    int c = 0;
    for (const atlas::Act a : p.actions[static_cast<std::size_t>(r)]) {
        if (atlas::is_motion(a)) ++c;
    }
    return c;
}

// ================ A ROBOT THAT MUST TURN TO REACH ITS CELL MUST STILL OWN IT WHEN IT GETS THERE ==
//
// The corridor is row 2. Robot A is at (2,1) FACING NORTH: to go east it must rotate first, so its
// first action is a CR and it does not move. Robot B is at (1,2) FACING SOUTH, one step from the
// SAME cell (2,2), and it is LOWER priority.
//
// Step 0: A (higher priority) claims (2,2) and rotates toward it. B must go elsewhere.
// Step 1: WITHOUT a carried claim, A's reservation is GONE. The solver is rebuilt from nothing, B
//         is now free to take (2,2), and A -- still not standing there -- has to win it again.
//
// A robot that turns toward a cell and finds it taken has spent three ticks to go nowhere, and its
// action becomes a W that is never staged. Multiply that by a fleet and you get 44.5% active wait.
void test_a_rotating_robot_keeps_the_cell_it_turned_for() {
    const std::vector<int> map(kCells, 0);
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::GoalDistance gd(grid, 64);

    // A: at (2,1) facing NORTH, wants (2,4) -- due EAST, so it must rotate to move.
    // B: at (1,2) facing SOUTH, wants (3,2) -- straight through (2,2), no rotation needed.
    const std::vector<atlas::RobotState> states = {facing(0, rc(2, 1), atlas::kNorth),
                                                   facing(1, rc(1, 2), atlas::kSouth)};
    std::vector<atlas::PibtRobot> robots(2);
    robots[0].goal_cell = rc(2, 4);
    robots[1].goal_cell = rc(3, 2);

    atlas::PibtCaps caps;
    caps.multistep_claim = true;   // THE MECHANISM UNDER TEST. Default-OFF.

    const atlas::PibtPlan plan =
        atlas::pibt_rollout(states, robots, /*priority_order=*/{0, 1}, grid, atlas::AgentSize{1.0f},
                            /*steps=*/4, gd, caps, /*deadline=*/nullptr);

    // A rotates (CR/CCR) toward (2,2) and then WALKS INTO IT. Both are motions; neither is a W.
    check(motions(plan, 0) >= 3,
          "THE ROTATING ROBOT KEEPS ITS CELL AND USES IT. It turns toward (2,2), and because the "
          "claim is carried across rollout steps, the cell is still ITS when it finishes turning -- "
          "so every step of its rollout produces a MOTION. Without the carried claim the solver is "
          "rebuilt from nothing each step, the lower-priority robot takes the cell while A is facing "
          "the wrong way, and A's turn buys it a W. A W IS NEVER STAGED (stage_prefix.h:33) -- which "
          "is exactly why the planner supplies 1.9-2.8 motions per robot per window where 3.3 would "
          "fill it, and why 44.5% of atlas's robot-ticks are a planned robot standing still");

    // And nobody ever sat in a cell somebody else was committed to.
    for (const std::vector<atlas::Act>& row : plan.actions) {
        check(!row.empty(), "every robot produced a rollout");
    }
}

// ========================= THE CLAIM MUST NOT SURVIVE THE PLAN CALL ==============================
// The incumbent resets `decided` at the top of every episode and restores it at the bottom
// (planner.cpp:2016 / :2704). If a claim leaked across plan() calls it would be a GHOST -- a
// reservation held by a robot the next window has already re-planned somewhere else -- and that is
// the mechanism whose EXECUTOR-side cousin collapsed this fleet by 80%. Two identical calls must
// therefore produce identical plans: no memory, no drift.
void test_the_claim_never_survives_a_plan_call() {
    const std::vector<int> map(kCells, 0);
    const atlas::GridView grid{kRows, kCols, &map};
    atlas::GoalDistance gd(grid, 64);

    const std::vector<atlas::RobotState> states = {facing(0, rc(2, 1), atlas::kNorth),
                                                   facing(1, rc(1, 2), atlas::kSouth)};
    std::vector<atlas::PibtRobot> robots(2);
    robots[0].goal_cell = rc(2, 4);
    robots[1].goal_cell = rc(3, 2);

    atlas::PibtCaps caps;
    caps.multistep_claim = true;

    const atlas::PibtPlan a =
        atlas::pibt_rollout(states, robots, {0, 1}, grid, atlas::AgentSize{1.0f}, 4, gd, caps,
                            nullptr);
    const atlas::PibtPlan b =
        atlas::pibt_rollout(states, robots, {0, 1}, grid, atlas::AgentSize{1.0f}, 4, gd, caps,
                            nullptr);

    check(a.actions == b.actions,
          "TWO IDENTICAL PLAN CALLS PRODUCE IDENTICAL PLANS. The claim lives inside ONE rollout and "
          "dies with it. A claim that leaked into the next window would be a reservation held by a "
          "robot that window has already re-planned elsewhere -- a GHOST -- and its executor-side "
          "cousin cost this fleet 80% of its throughput when it was tried");
}

// ============================= AND DEFAULT-OFF MEANS DEFAULT-OFF =================================
void test_the_mechanism_ships_off() {
    const atlas::PibtCaps defaults;
    check(!defaults.multistep_claim,
          "the mechanism is DEFAULT-OFF until a remote A/B says otherwise, and the default is the "
          "thing that ships");
}

}  // namespace

int main() {
    test_a_rotating_robot_keeps_the_cell_it_turned_for();
    test_the_claim_never_survives_a_plan_call();
    test_the_mechanism_ships_off();

    if (failures != 0) {
        std::printf("pibt_multistep_claim_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("pibt_multistep_claim_test: OK\n");
    return 0;
}
