// P4 RED -- the JOINT DECISION LAYER (PIBT): priority inheritance + pushing.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (measured). With route supply healthy, atlas scored 16 tasks
// on random-400 against the incumbent planner's 1,163. The old joint layer proposed each robot's
// route head INDEPENDENTLY and let the exact resolver VETO the collisions, so a robot
// blocked by a stationary robot simply lost its motion -- nothing could ask the
// blocker to move. Plus one action per 10-tick window left 77.3% of all agent-ticks
// in W. PIBT fixes the first (a blocker inherits the pusher's priority and vacates)
// and the multi-step rollout fixes the second (a whole window of jointly-certified
// actions).
//
// The properties pinned here:
//   1. PUSH: a high-priority robot blocked by an idle one MOVES; the idle one is
//      pushed forward. The old layer left both standing.
//   2. CHAIN: a column of three (two idle) all step forward for the one that wants to.
//   3. SAFETY: every returned vector is a CERTIFIED resolver fixed point --
//      resolve(certified) == certified -- so nothing uncertified can escape.
//   4. NO-SOLUTION SAFETY: a pocketless head-on produces all-W, never an unsafe swap.
//   5. DETERMINISM: byte-identical output over repeated runs.
//   6. ROLLOUT: K steps produce K actions per robot, each step certified on the state
//      the previous step predicts, and a robot with a clear lane advances K cells.
//   7. DEADLINE: an already-expired deadline yields an EMPTY rollout (no work begun).
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "exec/resolution_kernel.h"
#include "geom/box_motion.h"
#include "joint/goal_distance.h"
#include "joint/pibt.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AgentState;
using atlas::ClockFn;
using atlas::Deadline;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::PibtCaps;
using atlas::PibtPlan;
using atlas::PibtRobot;
using atlas::PibtTelemetry;
using atlas::RobotState;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "pibt: FAIL: %s\n", what);
    }
}

const char* name_of(Act a) {
    switch (a) {
        case Act::FW: return "FW";
        case Act::CR: return "CR";
        case Act::CCR: return "CCR";
        case Act::W: return "W";
        default: return "NA";
    }
}

// d = 1 (an action completes in one tick) keeps the fixtures readable; the rollout
// test below also exercises d = 3, the real competition value.
RobotState rb(int id, int cell, int ori, int d = 1) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

// Every returned vector must be a resolver FIXED POINT: feeding it back to the exact
// kernel returns it unchanged (no forced waits). This is the safety contract.
void assert_certified(const std::vector<RobotState>& states,
                      const std::vector<Act>& acts, const GridView& grid,
                      const char* where) {
    std::vector<AgentState> prev;
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());
    const atlas::KernelResult r = atlas::resolve(grid, prev, acts, AgentSize{1.0f});
    bool same = true;
    for (std::size_t i = 0; i < acts.size(); ++i) {
        if (r.decided[i] != acts[i]) same = false;
    }
    check(same, where);
}

// ---- 1. PUSH: an idle blocker is moved out of the way -------------------------
void high_priority_robot_pushes_an_idle_blocker() {
    // 1x5 open corridor. Robot 0 at cell 1 facing east WANTS cell 4. Robot 1 sits at
    // cell 2 facing east with NO demand. The old layer: robot 0 requests FW, the
    // resolver sees robot 1 holding cell 2 and vetoes -- both stand still forever.
    std::vector<int> map(5, 0);
    const GridView grid{1, 5, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 1, atlas::kEast), rb(1, 2, atlas::kEast)};
    std::vector<PibtRobot> robots(2);
    robots[0].goal_cell = 4;
    robots[1].goal_cell = -1;  // idle

    PibtTelemetry tel;
    const std::vector<Act> acts = atlas::pibt_step(states, robots, /*priority=*/{0, 1}, grid, AgentSize{1.0f}, PibtCaps{}, tel, gd);
    std::fprintf(stderr, "pibt: push fixture -> r0=%s r1=%s (pushes=%lld)\n",
                 name_of(acts[0]), name_of(acts[1]), tel.pushes);

    check(acts[0] == Act::FW, "PUSH: the demanding robot advances");
    check(acts[1] == Act::FW, "PUSH: the idle blocker is pushed forward");
    check(tel.pushes >= 1, "PUSH: a priority-inheritance push is recorded");
    assert_certified(states, acts, grid, "PUSH: the joint action is certified");
}

// ---- 2. CHAIN: a column of blockers all step forward --------------------------
void push_chains_through_a_column() {
    // 1x6: robot 0 at cell 1 wants cell 5; robots 1 and 2 idle at cells 2 and 3.
    // Only a RECURSIVE push (0 pushes 1, which pushes 2) frees the lane.
    std::vector<int> map(6, 0);
    const GridView grid{1, 6, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 1, atlas::kEast), rb(1, 2, atlas::kEast),
                                      rb(2, 3, atlas::kEast)};
    std::vector<PibtRobot> robots(3);
    robots[0].goal_cell = 5;

    PibtTelemetry tel;
    const std::vector<Act> acts = atlas::pibt_step(states, robots, {0, 1, 2}, grid, AgentSize{1.0f}, PibtCaps{}, tel, gd);
    std::fprintf(stderr, "pibt: chain -> %s %s %s (depth=%lld pushes=%lld)\n",
                 name_of(acts[0]), name_of(acts[1]), name_of(acts[2]), tel.max_depth,
                 tel.pushes);
    check(acts[0] == Act::FW && acts[1] == Act::FW && acts[2] == Act::FW,
          "CHAIN: the whole column advances (recursive priority inheritance)");
    check(tel.max_depth >= 2, "CHAIN: the push recursed through both blockers");
    assert_certified(states, acts, grid, "CHAIN: the joint action is certified");
}

// ---- 3. NO-SOLUTION SAFETY: a pocketless head-on stands still -----------------
void pocketless_head_on_is_safe() {
    // 1x2: robot 0 at cell 0 facing east (goal 1), robot 1 at cell 1 facing west
    // (goal 0). There is no third cell; a swap is physically illegal.
    std::vector<int> map(2, 0);
    const GridView grid{1, 2, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 0, atlas::kEast), rb(1, 1, atlas::kWest)};
    std::vector<PibtRobot> robots(2);
    robots[0].goal_cell = 1;
    robots[1].goal_cell = 0;

    PibtTelemetry tel;
    const std::vector<Act> acts =
        atlas::pibt_step(states, robots, {0, 1}, grid, AgentSize{1.0f}, PibtCaps{}, tel, gd);
    check(!atlas::is_motion(acts[0]) || !atlas::is_motion(acts[1]),
          "SAFETY: an unsolvable head-on never swaps two robots through each other");
    assert_certified(states, acts, grid, "SAFETY: the head-on result is certified");
}

// ---- 4. DETERMINISM ----------------------------------------------------------
void repeated_runs_are_byte_identical() {
    std::vector<int> map(9 * 9, 0);
    const GridView grid{9, 9, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states;
    std::vector<PibtRobot> robots;
    std::vector<int> order;
    for (int i = 0; i < 20; ++i) {
        const int cell = (i * 7 + 3) % 81;
        states.push_back(rb(i, cell, i % 4));
        PibtRobot pr;
        pr.goal_cell = (cell * 13 + 5) % 81;
        robots.push_back(pr);
        order.push_back(i);
    }
    PibtTelemetry t1, t2;
    const std::vector<Act> a1 =
        atlas::pibt_step(states, robots, order, grid, AgentSize{1.0f}, PibtCaps{}, t1, gd);
    const std::vector<Act> a2 =
        atlas::pibt_step(states, robots, order, grid, AgentSize{1.0f}, PibtCaps{}, t2, gd);
    check(a1 == a2, "DETERMINISM: the same fleet produces the same joint action");
    assert_certified(states, a1, grid, "DETERMINISM: the crowd result is certified");
}

// ---- 5. ROLLOUT: K certified steps, K actions per robot -----------------------
void rollout_supplies_a_whole_window() {
    // 1x12 clear lane, d = 3 (the real competition action duration). One robot with a
    // clear run to cell 10: a 4-step rollout must give it FOUR forward actions, so the
    // executor is busy for 12 ticks instead of idling 7 in 10.
    std::vector<int> map(12, 0);
    const GridView grid{1, 12, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 1, atlas::kEast, /*d=*/3)};
    std::vector<PibtRobot> robots(1);
    robots[0].goal_cell = 10;

    const PibtPlan plan = atlas::pibt_rollout(states, robots, {0}, grid,
                                              AgentSize{1.0f}, /*steps=*/4, gd);
    check(plan.telemetry.steps == 4, "ROLLOUT: four steps produced");
    check(plan.actions[0].size() == 4, "ROLLOUT: four actions for the robot");
    bool all_fw = true;
    for (const Act a : plan.actions[0]) {
        if (a != Act::FW) all_fw = false;
    }
    check(all_fw, "ROLLOUT: a clear lane yields four FORWARD actions");
    check(plan.predicted[0].cell() == 5,
          "ROLLOUT: the prediction advances the robot four cells (1 -> 5)");
    std::fprintf(stderr, "pibt: rollout -> %zu actions, predicted cell %d\n",
                 plan.actions[0].size(), plan.predicted[0].cell());
}

// ---- 6. ROLLOUT in a crowd stays certified at every step ----------------------
void rollout_in_a_crowd_is_certified_every_step() {
    std::vector<int> map(10 * 10, 0);
    const GridView grid{10, 10, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states;
    std::vector<PibtRobot> robots;
    std::vector<int> order;
    for (int i = 0; i < 30; ++i) {
        const int cell = (i * 3 + 1) % 100;
        states.push_back(rb(i, cell, i % 4, /*d=*/3));
        PibtRobot pr;
        pr.goal_cell = (cell * 17 + 9) % 100;
        robots.push_back(pr);
        order.push_back(i);
    }
    const PibtPlan plan = atlas::pibt_rollout(states, robots, order, grid,
                                              AgentSize{1.0f}, /*steps=*/4, gd);
    check(plan.telemetry.steps == 4, "CROWD ROLLOUT: four steps produced");

    // Re-certify EVERY step from scratch against the state that step planned on.
    std::vector<RobotState> cur = states;
    for (int step = 0; step < 4; ++step) {
        std::vector<Act> acts;
        for (int i = 0; i < 30; ++i) acts.push_back(plan.actions[i][step]);
        assert_certified(cur, acts, grid,
                         "CROWD ROLLOUT: every step is a certified fixed point");
        std::vector<AgentState> prev;
        for (const RobotState& s : cur) prev.push_back(s.to_tube_state());
        for (int i = 0; i < 30; ++i) {
            atlas::TubeState t = prev[static_cast<std::size_t>(i)];
            for (int k = 0; k < cur[static_cast<std::size_t>(i)].counter_max(); ++k) {
                t = atlas::next_state(t, acts[static_cast<std::size_t>(i)], grid.cols);
            }
            cur[static_cast<std::size_t>(i)] =
                RobotState::from_tube_state(t, i, 0, 0, false);
        }
    }
    check(plan.telemetry.certified_motions > 0,
          "CROWD ROLLOUT: the crowd actually moves (certified motions > 0)");
    std::fprintf(stderr,
                 "pibt: crowd rollout -> certified_motions=%lld demoted=%lld "
                 "pushes=%lld\n",
                 plan.telemetry.certified_motions,
                 plan.telemetry.demoted_by_certificate, plan.telemetry.pushes);
}

// ---- 7. NO SPIN: a blocked robot HOLDS instead of rotating --------------------
// The measured defect (full-episode ledger, random-400 @3000t, before this fix):
// 19.3% of all agent-ticks were ROTATIONS against 3.8% forward moves -- 193 rotations
// per robot for 37 forward moves. Cause: the cost-to-go charged ONE turn whenever the
// facing was not "productive", so for a DIAGONAL goal east and north tied, and the
// action order broke the tie in favour of rotating. A robot whose forward cell was
// blocked flipped east/north/east/north forever, and the fleet stopped completing
// tasks after ~750 ticks even though nothing was ever "all-wait".
void a_blocked_robot_holds_instead_of_spinning() {
    // 3x3. Robot 0 at the centre-left cell (3) facing EAST; goal is the NORTH-EAST
    // corner (2) -- a DIAGONAL goal, so east and north are both productive. Its FW
    // (cell 4) is occupied by robot 1, which cannot move (its own FW, cell 5, is
    // walled and it has no goal, so it can only be pushed forward -- into a wall).
    std::vector<int> map = {0, 0, 0,
                            0, 0, 1,   // wall east of cell 4: robot 1 cannot vacate
                            0, 0, 0};
    const GridView grid{3, 3, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 3, atlas::kEast), rb(1, 4, atlas::kEast)};
    std::vector<PibtRobot> robots(2);
    robots[0].goal_cell = 2;  // north-east of the robot: DIAGONAL
    robots[1].goal_cell = -1;

    // Run several steps: a spinning robot alternates CCR/CR forever.
    const PibtPlan plan =
        atlas::pibt_rollout(states, robots, {0, 1}, grid, AgentSize{1.0f}, /*steps=*/8, gd);
    int rotations = 0;
    for (const Act a : plan.actions[0]) {
        if (a == Act::CR || a == Act::CCR) ++rotations;
    }
    std::fprintf(stderr, "pibt: blocked-diagonal ->");
    for (const Act a : plan.actions[0]) std::fprintf(stderr, " %s", name_of(a));
    std::fprintf(stderr, "  (rotations=%d)\n", rotations);
    // Routing AROUND the blocker legitimately costs two rotations (turn north to leave,
    // turn east to run in) and TWO WAITS: the blocker only ROTATES on the step it is
    // pushed -- it has claimed the cell it will enter but has not vacated its own yet --
    // so moveCheck correctly holds the pusher for a step. A spin, by contrast, rotates
    // every step forever and never arrives. The property that separates them is
    // ARRIVAL with a bounded rotation count.
    check(plan.predicted[0].cell() == 2,
          "NO SPIN: the blocked robot routes around and REACHES its diagonal goal");
    check(rotations <= 3,
          "NO SPIN: it rotates only the few times the detour actually requires");
}

// ---- 8. U-TURN: a robot facing AWAY from its goal still turns around -----------
// The anti-spin fix must not overshoot into never rotating: with a 2-rotation cost-to-go
// the robot must still prefer turning around over waiting forever.
void a_robot_facing_away_turns_around() {
    std::vector<int> map(7, 0);
    const GridView grid{1, 7, &map};
    GoalDistance gd(grid);
    // Robot at cell 3 facing WEST; its goal is cell 6, due EAST -- a 180 degree turn.
    std::vector<RobotState> states = {rb(0, 3, atlas::kWest)};
    std::vector<PibtRobot> robots(1);
    robots[0].goal_cell = 6;
    const PibtPlan plan =
        atlas::pibt_rollout(states, robots, {0}, grid, AgentSize{1.0f}, /*steps=*/5, gd);
    std::fprintf(stderr, "pibt: u-turn ->");
    for (const Act a : plan.actions[0]) std::fprintf(stderr, " %s", name_of(a));
    std::fprintf(stderr, "  final cell %d\n", plan.predicted[0].cell());
    check(plan.predicted[0].cell() > 3,
          "U-TURN: a robot facing away from its goal turns around and makes progress");
    bool waited = false;
    for (const Act a : plan.actions[0]) {
        if (a == Act::W) waited = true;
    }
    check(!waited, "U-TURN: it never idles on a clear map (waiting is not cheaper)");
}

// ---- 9. DEADLINE: an expired budget begins no work ----------------------------
void expired_deadline_produces_no_steps() {
    std::vector<int> map(6, 0);
    const GridView grid{1, 6, &map};
    GoalDistance gd(grid);
    std::vector<RobotState> states = {rb(0, 1, atlas::kEast)};
    std::vector<PibtRobot> robots(1);
    robots[0].goal_cell = 5;
    const Deadline expired =
        Deadline::create(0, 100, 5, ClockFn([] { return 1000000LL; }));
    const PibtPlan plan = atlas::pibt_rollout(states, robots, {0}, grid,
                                              AgentSize{1.0f}, 4, gd, PibtCaps{}, &expired);
    check(plan.telemetry.steps == 0,
          "DEADLINE: an already-expired budget begins NO rollout step");
    check(plan.actions[0].empty(), "DEADLINE: no actions are fabricated");
    check(plan.telemetry.deadline_hit, "DEADLINE: the cut is reported");
}

}  // namespace

int main() {
    high_priority_robot_pushes_an_idle_blocker();
    push_chains_through_a_column();
    pocketless_head_on_is_safe();
    repeated_runs_are_byte_identical();
    rollout_supplies_a_whole_window();
    rollout_in_a_crowd_is_certified_every_step();
    a_blocked_robot_holds_instead_of_spinning();
    a_robot_facing_away_turns_around();
    expired_deadline_produces_no_steps();

    if (g_fail != 0) {
        std::fprintf(stderr, "pibt: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("pibt: OK (%d checks)\n", g_checks);
    return 0;
}
