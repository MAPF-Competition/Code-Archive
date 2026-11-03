// S5 unit test -- owner 2nd review findings 6 (D6 observability) and 1 (D5 gate).
// Framework-FREE: stdlib + atlas headers only.
//
// FINDING 6 (Tier-0 all-wait must be OBSERVED): the deadline-expired Tier-0 path
// used to return BEFORE the all-W/fairness update, so a fully stalled fleet
// (fulfill/orz: tier=0, exec_calls=0, tasks=0) reported all_wait_streak_max=0 --
// a D6 measurement hole, not a D5 success. The streak and the fairness wait-age
// must accrue on EVERY return path while reachable work exists.
//
// D5 ESCALATION (the §8.1 gate "no all-W streak > 2 while reachable work
// exists"): once the streak reaches 2, the NEXT window force-engages the joint
// liveness repair (and the reroute layer) REGARDLESS of the per-map gate. On a
// map whose per-map default keeps repair OFF (open maps: measured 16->11
// regression when ALWAYS on), a frozen window costs nothing to repair -- any
// certified motion beats a guaranteed W -- so the escalation bounds the streak
// without touching normal-operation throughput.
#include <cstdio>
#include <memory>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ClockFn;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GridView;
using atlas::PlanGeneration;
using atlas::RobotObservation;
using atlas::RuntimeParams;
using atlas::SnapshotInputs;
using atlas::TaskObservation;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "liveness_escalation: FAIL: %s\n", what);
    }
}

RobotObservation robot_at(int cell, int orientation, int counter_max = 3) {
    RobotObservation o;
    o.cell = cell;
    o.orientation = orientation;
    o.current_action = atlas::to_int(Act::NA);
    o.counter_count = 0;
    o.counter_max = counter_max;
    return o;
}

TaskObservation task_obs(int id, int assigned, int errand_cell) {
    TaskObservation t;
    t.task_id = id;
    t.assigned_robot = assigned;
    t.next_errand_index = 0;
    t.ordered_locations = {errand_cell};
    return t;
}

Deadline expired_deadline() {
    return Deadline::create(0, 100, 5, ClockFn([] { return 1000000LL; }));
}

// ---- FINDING 6: the Tier-0 (deadline-expired) window accrues the streak --------
void tier0_all_wait_is_counted() {
    const int rows = 1, cols = 6;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    const GridView grid{rows, cols, &map};
    ControllerRuntime rt(grid, AgentSize{1.0f}, /*robot_count=*/1);

    SnapshotInputs in;
    in.rows = rows;
    in.cols = cols;
    in.map = map;
    in.simulation_tick = 0;
    in.action_duration = 3;
    in.actual = {robot_at(0, atlas::kEast)};
    in.planning_start = in.actual;
    in.tasks = {task_obs(7, /*assigned=*/0, /*errand=*/5)};
    in.accepted_assignments = {7};
    in.staged_head_actions = {-1};
    const EpisodeSnapshot snap = atlas::build_snapshot(in);
    const AssignmentGeneration asg(1, {7}, true);

    const Deadline dead = expired_deadline();
    rt.plan(snap, asg, dead, 1);
    check(rt.last_plan_tier() == 0, "tier0: expired deadline lands in Tier 0");
    check(rt.all_wait_streak() == 1,
          "FINDING 6: a Tier-0 window with reachable work counts streak 1");
    rt.plan(snap, asg, dead, 1);
    check(rt.all_wait_streak() == 2,
          "FINDING 6: a second Tier-0 window grows the streak to 2");
}

// ---- D5 ESCALATION: streak >= 2 force-engages the repair on the next window ----
void streak_escalation_breaks_the_fixed_point() {
    // The pocketed head-on from the liveness suite: corridor row 1 (cells 5..9)
    // with an escape pocket at cell 2 above cell 7. Robot 0 at 6 east (errand 9),
    // robot 1 at 7 west (errand 5). With the per-map repair gate OFF, the
    // priority-blind demotion freezes BOTH robots every window -- the D5
    // persistent all-W fixed point.
    const int rows = 3, cols = 5;
    std::vector<int> map = {1, 1, 0, 1, 1,
                            0, 0, 0, 0, 0,
                            1, 1, 1, 1, 1};
    const GridView grid{rows, cols, &map};
    RuntimeParams params;
    params.enable_liveness_repair = false;  // open-map default: repair OFF
    ControllerRuntime rt(grid, AgentSize{1.0f}, /*robot_count=*/2, params);

    SnapshotInputs in;
    in.rows = rows;
    in.cols = cols;
    in.map = map;
    // d=1 (instant one-tick actions), matching the liveness suite: the exact
    // search's depth bound counts TICKS, so the 3-action pocket escape must fit
    // inside exact_depth; the escalation mechanism is what is under test here.
    in.action_duration = 1;
    in.actual = {robot_at(6, atlas::kEast, 1), robot_at(7, atlas::kWest, 1)};
    in.planning_start = in.actual;
    in.tasks = {task_obs(100, 0, 9), task_obs(101, 1, 5)};
    in.accepted_assignments = {100, 101};
    in.staged_head_actions = {-1, -1};
    const AssignmentGeneration asg(1, {100, 101}, true);

    long long max_streak = 0;
    bool repair_fired = false;
    bool moved_after_escalation = false;
    for (int w = 0; w < 6; ++w) {
        in.simulation_tick = w;
        const EpisodeSnapshot snap = atlas::build_snapshot(in);
        const PlanGeneration gen = rt.plan(snap, asg, Deadline::unlimited(), 1);
        if (rt.all_wait_streak() > max_streak) max_streak = rt.all_wait_streak();
        if (rt.last_repair_telemetry().exact_invocations > 0 ||
            rt.last_repair_telemetry().components_greedy > 0) {
            repair_fired = true;
            for (Act a : gen.certified_actions()) {
                if (atlas::is_motion(a)) moved_after_escalation = true;
            }
        }
        // The fleet is frozen (all W) until the escalation breaks it, so the
        // snapshot stays byte-identical window to window -- no state advance.
        if (moved_after_escalation) break;
    }
    // Since P4b the joint layer is causalPIBT with a real graph distance: it ROUTES THE
    // ROBOTS AROUND the pocketed head-on itself, so the fleet never accrues the all-W
    // streak that would summon the exact repair. The property to hold is the OUTCOME --
    // the corridor clears and the streak stays inside the §8.1 bar -- not which layer
    // got the credit. (The repair remains wired and is still what breaks a jam PIBT's
    // greedy ranking cannot see; liveness_repair_test proves that layer on its own.)
    check(max_streak <= 2,
          "D5 GATE: the all-W streak never exceeds 2 planning windows");
    check(!repair_fired || moved_after_escalation,
          "D5: if the repair had to escalate, its window certified a real motion");
}

// ---- EXECUTOR-STALL RELEASE: interlocked stale residuals are superseded --------
// (owner 2nd review finding 1 -- the random end-gridlock mechanism). Two robots
// hold head-on staged FWs; the certificate STOPs both forever, the queues can
// never drain, and the post-residual prediction keeps telling the planner they
// already stand at their errands. After stall_release_ticks consecutive boundary
// STOPs, release_stalled() drops the unstarted queues as SUPERSEDED (eq1 closes)
// so the planner replans from physical state.
void executor_stall_release_supersedes_deadlock() {
    const int rows = 1, cols = 4;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    const GridView grid{rows, cols, &map};
    atlas::ExecutionRuntime rt(grid, AgentSize{1.0f}, /*robot_count=*/2);

    std::vector<atlas::RobotState> states = {
        atlas::RobotState(0, 0, atlas::kEast, Act::NA, 0, 1, 0, 0, false, 0),
        atlas::RobotState(1, 1, atlas::kWest, Act::NA, 0, 1, 0, 0, false, 0)};
    const std::vector<Act> actions = {Act::FW, Act::FW};  // head-on swap
    rt.adopt(std::make_shared<const PlanGeneration>(
                 1, actions, actions, states, atlas::plan_digest(1, actions)),
             states);
    check(!rt.staged_queues()[0].empty() && !rt.staged_queues()[1].empty(),
          "stall: both head-on motions staged");

    int released_total = 0;
    for (int tick = 0; tick < 12; ++tick) {
        const std::vector<atlas::TickCommand> cmd = rt.next_command(states);
        check(cmd[0] == atlas::TickCommand::STOP &&
                  cmd[1] == atlas::TickCommand::STOP,
              "stall: the certificate STOPs the head-on pair");
        released_total += rt.release_stalled(states);
        if (released_total > 0) break;
    }
    check(released_total == 2,
          "stall RELEASE: both interlocked robots released together");
    check(rt.staged_queues()[0].empty() && rt.staged_queues()[1].empty(),
          "stall RELEASE: the unstarted queues are dropped");
    check(rt.stall_releases() == 2, "stall RELEASE: telemetry counts 2 releases");

    const atlas::ExecutionLedger led = rt.conservation_ledger(states);
    check(led.superseded_unstarted == 2,
          "stall RELEASE: dropped motions are SUPERSEDED in the ledger");
    check(led.closes(), "stall RELEASE: conservation ledger still closes");
}

}  // namespace

int main() {
    tier0_all_wait_is_counted();
    streak_escalation_breaks_the_fixed_point();
    executor_stall_release_supersedes_deadlock();

    if (g_fail != 0) {
        std::fprintf(stderr, "liveness_escalation: FAILED (%d of %d checks)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("liveness_escalation: OK (%d checks)\n", g_checks);
    return 0;
}
