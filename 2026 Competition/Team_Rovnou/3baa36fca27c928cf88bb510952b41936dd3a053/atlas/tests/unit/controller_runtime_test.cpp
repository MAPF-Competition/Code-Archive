// Framework-FREE vertical-slice smoke for the Atlas controller (node I1a;
// A0_VERTICAL_SLICE 6 "I1"; EXECUTOR 4; PLANNER_FOUNDATION 2.1). It drives a WHOLE
// synthetic episode to a completed task WITHOUT the framework: the ATLAS physics
// mirror (atlas::resolve / next_state) stands in for the protected simulator, and
// the test itself plays the task manager (advancing idx_next_loc on arrival).
//
// R3 SINGLE OWNER SPLIT. The episode now runs through BOTH R3 runtimes exactly as
// the production bridge does: the PLANNING runtime (ControllerRuntime: schedule +
// plan) publishes an immutable PlanGeneration, and the SINGLE execution owner
// (ExecutionRuntime: publish -> adopt -> next_command -> observe) stages and executes
// it. ControllerRuntime no longer owns any execution state, so the execution half of
// this episode is driven through ExecutionRuntime -- the same object the bridge
// delegates to (D3). The planning (schedule/plan) assertions stay on the planning
// runtime; the execution (queue/GO-STOP/conservation) assertions move to the
// execution runtime.
//
// It pins the A4 correctness contract end to end:
//   * at least one task completes within a bounded tick budget;
//   * EVERY issued GO is certified -- the whole emitted command vector is a resolver
//     fixed point, so no GO is forced to wait under the mirror with no injected delay;
//   * the assignment is legal on every planning call (independently re-validated);
//   * a committed action is never replaced (the staged front of a committed robot
//     always equals its committed action);
//   * the staged queue stays a normalized prefix of old ++ new every adopt call;
//   * the execution conservation ledger closes, with published() equal to the
//     INDEPENDENT published-visit count, on every tick;
//   * an opened task stays locked to its owner across replans;
//   * determinism: the whole episode replays byte-identically twice;
//   * all-STOP degradation: no assignable task yields all-STOP, no motion, no crash,
//     and no completed-task claim; ExecutionRuntime::emergency_all_stop is all-STOP.
//
// Standard library + atlas headers only. Linked against controller_runtime.cpp,
// execution_runtime.cpp, snapshot_adapter.cpp, greedy_scheduler.cpp,
// ownership_ledger.cpp, priority_seed.cpp and the header-inline route/topology/exec
// translation units.
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"   // the SINGLE execution owner (R3 / D3)
#include "exec/resolution_kernel.h"   // resolve, KernelResult, AgentState
#include "exec/staged_queue.h"        // is_normalized_prefix
#include "geom/action_tube.h"         // next_state
#include "geom/box_motion.h"          // GridView
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "schedule/greedy_scheduler.h"
#include "schedule/ownership_ledger.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::EpisodeSnapshot;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GreedyScheduler;
using atlas::GridView;
using atlas::KernelResult;
using atlas::OwnershipLedger;
using atlas::PlanGeneration;
using atlas::RobotObservation;
using atlas::RobotState;
using atlas::RouteAction;
using atlas::SnapshotInputs;
using atlas::StagedQueue;
using atlas::TaskObservation;
using atlas::TaskSnapshot;
using atlas::TickCommand;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "controller_runtime: FAIL: %s\n", what);
    }
}

// ---- the shared synthetic fixture -------------------------------------------
// 5x5 open grid with two interior obstacles at r1c2 (7) and r3c2 (17). Row 0 is a
// clear lane for robot 0's 1-errand task; row 4 is a clear lane for robot 1's
// 2-errand task; robot 2 idles. The lanes never cross, so the episode is a clean
// deterministic run and at least one task completes quickly.
struct Fixture {
    int rows = 5;
    int cols = 5;
    int d = 3;
    std::vector<int> map;
    std::vector<RobotState> robots;
    std::vector<TaskObservation> tasks;

    Fixture() {
        map.assign(25, 0);
        map[7] = 1;
        map[17] = 1;
        // Robot 0 at r0c0 east; robot 1 at r4c0 east; robot 2 at r3c0 east.
        robots = {RobotState(0, 0, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0),
                  RobotState(1, 20, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0),
                  RobotState(2, 15, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0)};
        // Task 100: one errand at r0c3 (cell 3). Task 101: two errands r4c3, r4c4.
        TaskObservation t100;
        t100.task_id = 100;
        t100.ordered_locations = {3};
        TaskObservation t101;
        t101.task_id = 101;
        t101.ordered_locations = {23, 24};
        tasks = {t100, t101};
    }
};

// One completed run's observable trace, for the determinism comparison.
struct EpisodeRecord {
    int completed_tasks = 0;
    int ticks = 0;
    std::vector<std::vector<int>> command_trace;  // per tick: 0 GO, 1 STOP
};

// Build a plain per-robot observation from a controller-side RobotState.
RobotObservation obs_of(const RobotState& s) { return atlas::observe(s); }

// The generation the execution runtime adopts, built from the planner's plan exactly
// as the bridge builds it: a COMMITTED robot's certified action is its committed
// action (the seed "progresses" it), which ExecutionRuntime::adopt already RETAINS
// from the queue front, so re-offering it would double-stage -- normalize such robots
// to W so adopt keeps only the retained committed front. A boundary robot's motion is
// offered as-is. The publish digest matches the normalized certified vector. This is
// a SENTINEL generation (no source-identity claim), matching the current depth-1
// production publish; the transactional identity path is proven in execution_runtime_test.
std::shared_ptr<const PlanGeneration> bridge_generation(
    const PlanGeneration& plan, const std::vector<RobotState>& states) {
    const std::size_t n = states.size();
    std::vector<Act> norm = plan.certified_actions();
    for (std::size_t r = 0; r < n && r < norm.size(); ++r) {
        if (states[r].is_committed()) norm[r] = Act::W;
    }
    return std::make_shared<const PlanGeneration>(
        plan.generation_id(), norm, norm, plan.predicted_states(),
        atlas::plan_digest(plan.generation_id(), norm));
}

// Drive the whole episode. `assert_invariants` runs the per-tick correctness
// assertions (skipped on the second determinism replay, which only compares traces).
EpisodeRecord run_episode(const Fixture& fx, int tick_budget,
                          bool assert_invariants) {
    EpisodeRecord rec;
    GridView grid{fx.rows, fx.cols, &fx.map};
    const AgentSize agent_size{1.0f};
    const int n = static_cast<int>(fx.robots.size());
    ControllerRuntime planner(grid, agent_size, n);   // slow domain: schedule + plan
    ExecutionRuntime exec(grid, agent_size, n);        // the SINGLE execution owner

    // An INDEPENDENT scheduler/topology (not the runtime's) to re-validate each
    // published assignment. Named locals: GreedyScheduler holds a reference to the
    // topology, which must outlive it and the whole episode loop.
    const atlas::OrientedTopology validator_topo =
        atlas::OrientedTopology::build(
            atlas::MapView::validated(fx.rows, fx.cols, fx.map));
    const GreedyScheduler validator(validator_topo);

    std::vector<RobotState> actual = fx.robots;
    std::vector<TaskObservation> tasks = fx.tasks;
    std::vector<int> accepted(static_cast<std::size_t>(n), -1);
    std::vector<bool> finished(tasks.size(), false);

    for (int tick = 0; tick < tick_budget; ++tick) {
        // 1. build the EpisodeSnapshot from plain state through the adapter seam. The
        //    residual staged-queue fronts come from the SINGLE execution owner.
        SnapshotInputs in;
        in.rows = fx.rows;
        in.cols = fx.cols;
        in.map = fx.map;
        in.simulation_tick = tick;
        in.action_duration = fx.d;
        for (int r = 0; r < n; ++r) in.actual.push_back(obs_of(actual[r]));
        in.planning_start = in.actual;  // one-cadence slice: the two are equal
        in.tasks = tasks;
        in.accepted_assignments = accepted;
        for (const StagedQueue& q : exec.staged_queues()) {
            in.staged_head_actions.push_back(
                q.empty() ? -1 : atlas::to_int(q.front().action()));
        }
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        // 2. scheduler->plan: greedy assignment, legal on every call.
        const AssignmentGeneration asg = planner.schedule(snap);
        if (assert_invariants) {
            check(asg.legal(), "schedule: self-reported legal");
            check(asg.robot_count() == n, "schedule: one entry per robot");
            // Independent legality re-validation (not the runtime's own verdict).
            const OwnershipLedger ledger = OwnershipLedger::reconstruct(
                n, snap.accepted_assignments(), snap.tasks());
            check(validator.validate_schedule(asg.assignment(), snap.tasks(), ledger),
                  "schedule: assignment independently validated legal");
            // An opened, unfinished task stays locked to its owner.
            for (int ti = 0; ti < static_cast<int>(tasks.size()); ++ti) {
                const TaskSnapshot& t = snap.tasks()[ti];
                if (t.opened() && !t.is_finished()) {
                    const int owner = t.assigned_robot();
                    check(owner >= 0 && owner < n &&
                              asg.assignment()[owner] == t.task_id(),
                          "schedule: opened task stays locked to its owner");
                }
            }
        }
        accepted = asg.assignment();
        // Mirror the accepted ownership back into the task pool (the framework task
        // manager would): each task's assigned_robot is whoever now holds it.
        for (TaskObservation& t : tasks) {
            int owner = -1;
            for (int r = 0; r < n; ++r) {
                if (accepted[r] == t.task_id) {
                    owner = r;
                    break;
                }
            }
            t.assigned_robot = owner;
        }

        // 3. planner->plan: R1 route head -> J1 certified one-action generation.
        const PlanGeneration plan = planner.plan(snap, asg);
        if (assert_invariants) {
            check(plan.robot_count() == n, "plan: one action per robot");
            check(plan.digest() ==
                      atlas::plan_digest(plan.generation_id(),
                                         plan.certified_actions()),
                  "plan: published digest matches its certified actions");
        }

        // 4. SINGLE OWNER stages the generation. Capture the residual BEFORE adoption
        //    so the staged-prefix invariant can be re-verified independently.
        std::vector<StagedQueue> prev_residual = exec.staged_queues();
        const std::shared_ptr<const PlanGeneration> gen =
            bridge_generation(plan, actual);
        exec.publish(gen);
        exec.adopt_pending(actual);
        const std::vector<StagedQueue>& staged = exec.staged_queues();

        std::vector<Act> front_actions(static_cast<std::size_t>(n), Act::W);
        for (int r = 0; r < n; ++r) {
            front_actions[r] =
                staged[r].empty() ? Act::W : staged[r].front().action();
        }

        if (assert_invariants) {
            for (int r = 0; r < n; ++r) {
                // The adopted spatial action for robot r (after the committed->W
                // normalization) is the new-plan tail the staging appended.
                std::vector<RouteAction> np;
                const Act a = gen->certified_actions()[r];
                if (atlas::is_motion(a)) np.push_back(RouteAction::motion(a));
                check(atlas::is_normalized_prefix(prev_residual[r].entries(), np,
                                                  staged[r].entries()),
                      "adopt: staged queue is a normalized prefix of old ++ new");
                if (actual[r].is_committed()) {
                    check(front_actions[r] == actual[r].current_action(),
                          "adopt: committed robot's staged front is its commit");
                }
            }
        }

        // 5. the SINGLE owner emits GO/STOP against the ACTUAL states.
        const std::vector<TickCommand> commands = exec.next_command(actual);
        std::vector<int> ct;
        ct.reserve(static_cast<std::size_t>(n));
        for (TickCommand c : commands) ct.push_back(c == TickCommand::GO ? 0 : 1);
        rec.command_trace.push_back(ct);

        // 6. ATLAS physics mirror as the stand-in simulator. GO drives the staged
        //    front action; STOP drives a wait. resolve() is the exact resolver.
        std::vector<atlas::AgentState> prev;
        prev.reserve(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) prev.push_back(actual[r].to_tube_state());
        std::vector<Act> requested(static_cast<std::size_t>(n), Act::W);
        for (int r = 0; r < n; ++r) {
            requested[r] =
                commands[r] == TickCommand::GO ? front_actions[r] : Act::W;
        }
        const KernelResult k = atlas::resolve(grid, prev, requested, agent_size);
        if (assert_invariants) {
            for (int r = 0; r < n; ++r) {
                check(k.decided[r] == requested[r],
                      "tick: every issued command is a resolver fixed point "
                      "(no forced wait, so every GO is certified)");
            }
        }
        std::vector<RobotState> after;
        after.reserve(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) {
            after.push_back(RobotState::from_tube_state(
                k.decided_states[r], r, actual[r].delay_min(), actual[r].delay_max(),
                actual[r].in_delay()));
        }

        // 7. the SINGLE owner observes the realized transition; advance queue cursors
        //    on completion. Then the conservation ledger must close with published()
        //    equal to the INDEPENDENT published-visit count.
        exec.observe_transition(actual, after, k.decided);
        if (assert_invariants) {
            const ExecutionLedger led = exec.conservation_ledger(after);
            check(led.closes(), "exec: conservation ledger closes every tick");
            check(led.published() == exec.published_visits(),
                  "exec: published() equals the INDEPENDENT published-visit count");
            check(exec.reconcile_mismatches() == 0, "exec: no reconcile anomaly");
            check(exec.degraded_count() == 0, "exec: no robot degraded on a clean run");
        }

        // 8. task manager: on arrival at the current errand cell, advance idx; a task
        //    whose idx reaches its errand count is finished. Free a robot whose task
        //    finished so the accepted schedule never references a finished task.
        for (int r = 0; r < n; ++r) {
            const int tid = accepted[r];
            if (tid == -1) continue;
            for (TaskObservation& t : tasks) {
                if (t.task_id != tid) continue;
                const int cnt = static_cast<int>(t.ordered_locations.size());
                if (t.next_errand_index >= cnt) break;  // already finished
                if (after[r].cell() == t.ordered_locations[t.next_errand_index]) {
                    ++t.next_errand_index;
                    if (t.next_errand_index >= cnt) {
                        // task finished
                        for (std::size_t ti = 0; ti < tasks.size(); ++ti) {
                            if (tasks[ti].task_id == tid && !finished[ti]) {
                                finished[ti] = true;
                                ++rec.completed_tasks;
                            }
                        }
                        accepted[r] = -1;
                        t.assigned_robot = -1;
                    }
                }
                break;
            }
        }

        actual = after;
        rec.ticks = tick + 1;
    }
    return rec;
}

// -----------------------------------------------------------------------------
// the whole-episode smoke: a task completes with every invariant held.
// -----------------------------------------------------------------------------
void whole_episode_completes_a_task() {
    Fixture fx;
    const EpisodeRecord rec = run_episode(fx, /*tick_budget=*/40,
                                          /*assert_invariants=*/true);
    check(rec.completed_tasks >= 1,
          "episode: at least one task completes within the tick budget");
    std::printf("controller_runtime: episode completed %d task(s) in %d tick(s)\n",
                rec.completed_tasks, rec.ticks);
}

// -----------------------------------------------------------------------------
// determinism: the whole episode replays byte-identically twice.
// -----------------------------------------------------------------------------
void episode_replays_identically() {
    Fixture fx;
    const EpisodeRecord a = run_episode(fx, 40, /*assert_invariants=*/false);
    const EpisodeRecord b = run_episode(fx, 40, /*assert_invariants=*/false);
    check(a.completed_tasks == b.completed_tasks,
          "determinism: identical completed-task count");
    check(a.ticks == b.ticks, "determinism: identical tick count");
    check(a.command_trace == b.command_trace,
          "determinism: identical per-tick GO/STOP trace");
}

// -----------------------------------------------------------------------------
// all-STOP degradation: no assignable task yields all-STOP, no motion, no crash.
// -----------------------------------------------------------------------------
void no_task_yields_all_stop() {
    Fixture fx;
    fx.tasks.clear();  // an empty revealed pool: nothing to assign
    GridView grid{fx.rows, fx.cols, &fx.map};
    const AgentSize agent_size{1.0f};
    const int n = static_cast<int>(fx.robots.size());
    ControllerRuntime planner(grid, agent_size, n);
    ExecutionRuntime exec(grid, agent_size, n);

    std::vector<RobotState> actual = fx.robots;
    std::vector<int> accepted(static_cast<std::size_t>(n), -1);

    bool any_go = false;
    bool any_motion = false;
    for (int tick = 0; tick < 6; ++tick) {
        SnapshotInputs in;
        in.rows = fx.rows;
        in.cols = fx.cols;
        in.map = fx.map;
        in.simulation_tick = tick;
        in.action_duration = fx.d;
        for (int r = 0; r < n; ++r) in.actual.push_back(obs_of(actual[r]));
        in.planning_start = in.actual;
        in.accepted_assignments = accepted;
        for (const StagedQueue& q : exec.staged_queues()) {
            in.staged_head_actions.push_back(
                q.empty() ? -1 : atlas::to_int(q.front().action()));
        }
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        const AssignmentGeneration asg = planner.schedule(snap);
        check(asg.legal(), "all-stop: empty-pool schedule still legal");
        for (int r = 0; r < n; ++r) {
            check(asg.assignment()[r] == -1, "all-stop: no robot assigned");
        }
        accepted = asg.assignment();

        const PlanGeneration plan = planner.plan(snap, asg);
        for (int r = 0; r < n; ++r) {
            check(plan.certified_actions()[r] == Act::W,
                  "all-stop: every planned action is a wait");
        }

        exec.publish(bridge_generation(plan, actual));
        exec.adopt_pending(actual);
        const std::vector<TickCommand> commands = exec.next_command(actual);
        for (int r = 0; r < n; ++r) {
            if (commands[r] != TickCommand::STOP) any_go = true;
        }

        // advance the mirror (all waits): states must stay put but for the tick.
        std::vector<atlas::AgentState> prev;
        for (int r = 0; r < n; ++r) prev.push_back(actual[r].to_tube_state());
        std::vector<Act> requested(static_cast<std::size_t>(n), Act::W);
        const KernelResult k = atlas::resolve(grid, prev, requested, agent_size);
        std::vector<RobotState> after;
        for (int r = 0; r < n; ++r) {
            after.push_back(RobotState::from_tube_state(k.decided_states[r], r, 0, 0,
                                                        false));
            if (after[r].cell() != actual[r].cell() ||
                after[r].orientation() != actual[r].orientation()) {
                any_motion = true;
            }
        }
        exec.observe_transition(actual, after, k.decided);
        check(exec.conservation_ledger(after).closes(),
              "all-stop: conservation ledger closes");
        actual = after;
    }
    check(!any_go, "all-stop: no GO is ever emitted with no assignable task");
    check(!any_motion, "all-stop: no robot moves under all-STOP");

    // emergency tier is unconditionally all-STOP (now owned by ExecutionRuntime).
    const std::vector<TickCommand> emerg = exec.emergency_all_stop();
    check(static_cast<int>(emerg.size()) == n, "emergency: one command per robot");
    bool all_stop = true;
    for (TickCommand c : emerg) {
        if (c != TickCommand::STOP) all_stop = false;
    }
    check(all_stop, "emergency: every command is STOP");
}

}  // namespace

// ---- R1: the planner routes the COMPOSED assignment, not the greedy proposal ------
// schedule() publishes the greedy proposal, but the bridge accepts only a guarded
// SUBSET (SchedulePatch). If the planner routes the full proposal, it plans tasks the
// framework never accepted -- a divergence schedule errors cannot detect.
// publish_patch + compose_assignment (owner 2nd review finding 2) make the routed
// assignment = the planner's own FRESH snapshot + the guarded patch, so plan()
// follows exactly the accepted subset. Purely a PLANNING-runtime property.
void planner_routes_post_patch_not_greedy() {
    Fixture fx;
    GridView grid{fx.rows, fx.cols, &fx.map};
    const AgentSize agent_size{1.0f};
    const int n = static_cast<int>(fx.robots.size());
    ControllerRuntime planner(grid, agent_size, n);

    SnapshotInputs in;
    in.rows = fx.rows;
    in.cols = fx.cols;
    in.map = fx.map;
    in.simulation_tick = 0;
    in.action_duration = fx.d;
    for (int r = 0; r < n; ++r) in.actual.push_back(obs_of(fx.robots[r]));
    in.planning_start = in.actual;
    in.tasks = fx.tasks;
    in.accepted_assignments.assign(static_cast<std::size_t>(n), -1);
    in.staged_head_actions.assign(static_cast<std::size_t>(n), -1);
    const EpisodeSnapshot snap = atlas::build_snapshot(in);

    const AssignmentGeneration greedy = planner.schedule(snap);
    check(greedy.assignment()[1] == 101,
          "R1 fixture: greedy proposes robot1 -> task 101");

    // The bridge's guarded patch accepted only a subset: robot 1 stays unassigned
    // (its proposal is dropped before build, so the patch carries no entry for it).
    std::vector<int> proposal = greedy.assignment();
    proposal[1] = -1;
    const atlas::OwnershipLedger ledger = atlas::OwnershipLedger::reconstruct(
        n, snap.accepted_assignments(), snap.tasks());
    const atlas::SchedulePatch patch = atlas::SchedulePatch::build(
        proposal, ledger, snap.tasks(), snap.accepted_assignments(),
        /*generation=*/1);
    planner.publish_patch(std::make_shared<const atlas::SchedulePatch>(patch));

    // Plan-time compose (finding 2): fresh snapshot + guarded patch.
    const AssignmentGeneration routed = planner.compose_assignment(snap);
    check(routed.assignment()[1] == -1,
          "R1: composed assignment keeps robot1 unassigned (patched subset)");
    check(routed.assignment()[0] == 100,
          "R1: robot0's patched assignment is kept");

    // The planner must route the COMPOSED assignment: an unassigned robot waits.
    // With the pre-R1 greedy front, robot 1 would route toward task 101.
    const PlanGeneration plan = planner.plan(snap, routed);
    check(plan.certified_actions()[1] == Act::W,
          "R1: planner follows the COMPOSED assignment -- robot1 waits, not greedy-routed");
}

int main() {
    whole_episode_completes_a_task();
    episode_replays_identically();
    no_task_yields_all_stop();
    planner_routes_post_patch_not_greedy();

    if (g_fail != 0) {
        std::fprintf(stderr,
                     "controller_runtime: FAILED (%d of %d checks failed)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("controller_runtime: OK (%d checks)\n", g_checks);
    return 0;
}
