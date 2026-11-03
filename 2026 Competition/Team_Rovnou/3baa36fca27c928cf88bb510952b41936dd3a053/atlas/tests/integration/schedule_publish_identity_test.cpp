// R1 identity integration test -- the post-patch PROPOSAL the bridge publishes is
// the SAME vector the framework accepts UNCHANGED and the SAME vector the planner
// routes (recovery plan §R1 assignment commit closure; R1-reopen findings 1-3).
//
// This closes the gap the owner reopened R1 for. The three earlier findings were:
//   1. FULL-VECTOR RACE -- controller_schedule published by COPYING the whole shared
//      proposed_schedule while the main thread wrote finishing robots' slots to -1.
//   2. WRONG NAME -- the copied vector was mislabelled "confirmed"; the framework's
//      real acceptance is TaskManager::set_task_assignment, which runs AFTER the
//      planner returns.
//   3. NO IDENTITY TEST -- the older integration test only ran SchedulePatch then
//      TaskManager back to back; it never proved the three vectors are ONE.
//
// The S1 fix (owner 2nd review finding 2) publishes the guarded PATCH itself and
// composes it onto the planner's OWN fresh snapshot at plan time -- never any
// vector frozen at schedule time. This test proves the resulting identity END TO
// END, driving the exact bridge logic:
//
//   snapshot.accepted_assignments()  (race-free deep copy of the frozen observation)
//        + SchedulePatch::build(proposal) . apply(local copy)   ==  post_patch
//   publish_patch(patch)  =>  compose_assignment(plan-time snapshot)  ==  routed
//   TaskManager::set_task_assignment(post_patch)  =>  get_number_errors()==0 AND the
//        accepted current_assignment (read via the public actual_schedule) EQUALS
//        post_patch unchanged.
//
// The SUT for acceptance is the PRISTINE, unmodified protected TaskManager
// (atlas/tests/pristine/src/TaskManager.cpp); the pristine headers come first on the
// include path (Makefile `integration` recipe), so a locally contaminated
// inc/TaskManager.h is shadowed. The framework Logger is a pure I/O sink and is
// replaced by no-op definitions so the test links without boost::log.
//
// The interleaving includes a COMPLETION DURING THE WINDOW: robot 0 finishes its
// single-errand task 0 while the (frozen) planner reasons, so the main thread clears
// robot 0's live slot to -1. Because the snapshot the bridge reasons over reflects
// that completion (as it does per cycle in the real framework: the snapshot for the
// next planning call is synced AFTER the previous window's completions), the finished
// task is NEVER reintroduced into the published vector, and the identity holds.
#include <cstdio>
#include <list>
#include <memory>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)

#include "core/task.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"

// ---- no-op Logger sink (I/O double; the SUT is the validator, not the log) -----
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

namespace {

using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::EpisodeSnapshot;
using atlas::GridView;
using atlas::OwnershipLedger;
using atlas::PatchApplyResult;
using atlas::RobotObservation;
using atlas::SchedulePatch;
using atlas::SnapshotInputs;
using atlas::TaskObservation;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "schedule_publish_identity: FAIL: %s\n", what);
    }
}

// The accepted current_assignment[a] the pristine validator holds AFTER a
// set_task_assignment, read through the PUBLIC actual_schedule ledger (the manager
// appends the accepted value whenever it changes, so the back() is always the current
// accepted value). current_assignment itself is private.
int accepted_slot(const TaskManager& tm, int a) {
    return tm.actual_schedule[static_cast<std::size_t>(a)].back().second;
}

RobotObservation robot_at(int cell) {
    RobotObservation o;
    o.cell = cell;
    o.orientation = 0;  // east
    o.current_action = atlas::to_int(atlas::Act::NA);
    o.counter_count = 0;
    o.counter_max = 3;
    return o;
}

// The PLAN-TIME observation rebuilt AFTER robot 2 finished task 2 in the async
// window (owner 2nd review finding 2): robot 2 is free again (-1), task 2 is gone
// (finished tasks are not observed), task 1 is accepted-tentative at robot 0, task 3
// is still Available. controller_plan rebuilds its snapshot fresh per call, so this
// is exactly what the planner sees at PLAN time.
EpisodeSnapshot build_plan_time_snapshot() {
    SnapshotInputs in;
    in.rows = 4;
    in.cols = 4;
    in.map.assign(16, 0);
    in.simulation_tick = 3;
    in.action_duration = 3;
    in.actual = {robot_at(10), robot_at(5), robot_at(13)};
    in.planning_start = in.actual;

    TaskObservation t1;  // accepted-tentative at robot 0 (unopened)
    t1.task_id = 1;
    t1.assigned_robot = 0;
    t1.next_errand_index = 0;
    t1.ordered_locations = {11};
    TaskObservation t3;  // still Available
    t3.task_id = 3;
    t3.assigned_robot = -1;
    t3.next_errand_index = 0;
    t3.ordered_locations = {10};
    in.tasks = {t1, t3};

    in.accepted_assignments = {1, -1, -1};  // robot 2 free after the completion
    in.staged_head_actions = {-1, -1, -1};
    return atlas::build_snapshot(in);
}

// The FROZEN observation the planner reasons over for THIS planning call, reflecting
// the post-window task-manager state: robot 0 is free again (its task 0 finished),
// robot 2 is LOCKED to the now-opened task 2, task 1 and the freshly revealed task 3
// are Available. 4x4 open grid so every errand/robot cell is valid.
EpisodeSnapshot build_frozen_snapshot() {
    SnapshotInputs in;
    in.rows = 4;
    in.cols = 4;
    in.map.assign(16, 0);
    in.simulation_tick = 2;
    in.action_duration = 3;
    in.actual = {robot_at(10), robot_at(5), robot_at(12)};
    in.planning_start = in.actual;

    TaskObservation t1;  // Available (unopened, unassigned)
    t1.task_id = 1;
    t1.assigned_robot = -1;
    t1.next_errand_index = 0;
    t1.ordered_locations = {11};
    TaskObservation t2;  // opened -> locked to robot 2
    t2.task_id = 2;
    t2.assigned_robot = 2;
    t2.next_errand_index = 1;
    t2.ordered_locations = {12, 13};
    TaskObservation t3;  // freshly revealed Available task (reveal refilled the pool)
    t3.task_id = 3;
    t3.assigned_robot = -1;
    t3.next_errand_index = 0;
    t3.ordered_locations = {10};
    in.tasks = {t1, t2, t3};

    in.accepted_assignments = {-1, -1, 2};  // robot 0 free after completion; r2 locked
    in.staged_head_actions = {-1, -1, -1};
    return atlas::build_snapshot(in);
}

}  // namespace

int main() {
    // The task template outlives the TaskManager (which holds a reference to it).
    std::vector<std::list<int>> templ = {{10}, {11}, {12, 13}};

    Logger lg("/dev/null");
    TaskManager tm(templ, /*num_of_agents=*/3);
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);  // 1.0 * 3 agents = 3 revealed
    tm.reveal_tasks(0);             // task 0 {10}, task 1 {11}, task 2 {12,13}

    // Accept the initial assignment robot0->task0, robot2->task2.
    std::vector<int> init = {0, -1, 2};
    tm.set_task_assignment(init, 0);

    // --- COMPLETION DURING THE WINDOW ---------------------------------------
    // Robot 0 reaches task 0's single errand (cell 10) -> task 0 FINISHES; the main
    // thread clears robot 0's live slot to -1. Robot 2 reaches task 2's first errand
    // (cell 12) -> task 2 OPENS (idx 0->1) but is not finished, so robot 2 keeps it.
    // reveal_tasks then refills the pool with task 3 {10}.
    std::vector<State> window_states = {State(10), State(0), State(12)};
    std::vector<int> live = {0, -1, 2};                 // the shared proposed_schedule
    tm.update_tasks(window_states, live, 1);
    check(live == (std::vector<int>{-1, -1, 2}),
          "window: task0 completed (r0 slot cleared), task2 kept opened at r2");
    check(tm.get_number_errors() == 0, "window produced no schedule error");

    // --- DRIVE THE REAL BRIDGE LOGIC ----------------------------------------
    const EpisodeSnapshot snap = build_frozen_snapshot();
    check(snap.accepted_assignments() == (std::vector<int>{-1, -1, 2}),
          "snapshot accepted_assignments reflects the post-window locks");

    // The greedy proposal the scheduler hands the bridge (hand-crafted, as the older
    // integration test does): free robot 0 -> Available task 1; robot 2 keeps its lock.
    const std::vector<int> proposed = {1, -1, 2};
    const OwnershipLedger ledger = OwnershipLedger::reconstruct(
        snap.robot_count(), snap.accepted_assignments(), snap.tasks());
    const SchedulePatch patch = SchedulePatch::build(
        proposed, ledger, snap.tasks(), snap.accepted_assignments(),
        /*generation=*/11);

    // Finding 1 fix: build the published vector from the RACE-FREE snapshot copy plus
    // the patch's free-robot changes -- NEVER a whole-vector read of the shared live
    // vector. For every free entry the local slot equals expected_current_task, so the
    // guarded apply() writes each entry into the local copy identically.
    std::vector<int> post_patch = snap.accepted_assignments();  // deep copy
    const PatchApplyResult rp = patch.apply(post_patch);
    check(post_patch == (std::vector<int>{1, -1, 2}),
          "post_patch built from snapshot+patch (race-free), no shared read");
    check(rp.applied == 1, "one free-robot assignment applied to the local copy");

    // The bridge ALSO writes the free-slot changes back to the shared live vector
    // (only free slots; disjoint from the main thread's locked-slot clears). Because
    // the snapshot reflects the completion, the live vector and post_patch agree.
    const PatchApplyResult rl = patch.apply(live);
    check(live == (std::vector<int>{1, -1, 2}),
          "live write-back changes only the free slot; equals post_patch");
    check(rl.applied == 1, "one free-robot assignment applied to the live vector");

    // Publish the guarded PATCH to the runtime (finding 2: never a schedule-time
    // vector copy); the planner composes it onto its own snapshot at plan time.
    std::vector<int> map = std::vector<int>(16, 0);
    const GridView grid{4, 4, &map};
    ControllerRuntime runtime(grid, AgentSize{1.0f}, /*robot_count=*/3);
    runtime.publish_patch(std::make_shared<const SchedulePatch>(patch));

    // --- IDENTITY, THREE WAYS -----------------------------------------------
    // (a) what the planner ROUTES: composed at plan time. With no completion since
    // the schedule-time snapshot, compose(frozen snapshot + patch) == post_patch.
    const AssignmentGeneration routed_now = runtime.compose_assignment(snap);
    check(routed_now.assignment() == post_patch,
          "IDENTITY: plan-time compose routes exactly the post-patch vector");

    // (b) what the framework ACCEPTS unchanged. Feed the SAME vector to the pristine
    // TaskManager. Zero schedule errors, and the vector is not mutated.
    const std::vector<int> proposal_before = post_patch;
    tm.set_task_assignment(post_patch, 2);
    check(tm.get_number_errors() == 0,
          "IDENTITY: pristine validator accepts the published vector with ZERO errors");
    check(post_patch == proposal_before,
          "IDENTITY: the validator left the proposal UNCHANGED (no slot reset)");

    // (c) the accepted current_assignment equals the proposal, slot by slot.
    check(accepted_slot(tm, 0) == 1, "accepted robot0 -> task1 (the free assignment)");
    check(accepted_slot(tm, 1) == -1, "accepted robot1 -> unassigned");
    check(accepted_slot(tm, 2) == 2, "accepted robot2 -> task2 (lock kept)");

    // The completed task 0 is never reintroduced anywhere.
    check(routed_now.assignment()[0] == 1 && routed_now.assignment()[2] == 2,
          "finished task0 not reintroduced: robot0 routes task1, robot2 keeps task2");

    // --- OWNER 2ND REVIEW FINDING 2: COMPLETION AFTER THE SNAPSHOT --------------
    // The window above completed task 0 BEFORE the bridge snapshot was frozen, so the
    // published copy could never carry a stale slot. This scenario reverses the
    // order: the schedule-time snapshot (and whatever the bridge published from it)
    // is already frozen, and the LOCKED robot 2 then completes task 2 in the async
    // window. The framework's live truth becomes {1,-1,-1}; a planner that keeps
    // routing the frozen schedule-time copy {1,-1,2} sends robot 2 to a finished
    // task's errand -- a divergence schedule errors cannot police. THE PROPERTY: the
    // vector the planner routes AT PLAN TIME equals the framework-accepted live
    // truth, robot by robot.
    std::vector<State> after_snapshot_states = {State(5), State(0), State(13)};
    std::vector<int> live_after = post_patch;  // the accepted live vector {1,-1,2}
    tm.update_tasks(after_snapshot_states, live_after, 3);
    check(live_after == (std::vector<int>{1, -1, -1}),
          "after-snapshot window: task2 finished, robot2 live slot cleared");
    check(tm.get_number_errors() == 0,
          "after-snapshot completion produced no schedule error");

    // PLAN TIME: controller_plan rebuilds its observation fresh per call; it
    // reflects the completion the schedule-time snapshot could not see.
    const EpisodeSnapshot plan_snap = build_plan_time_snapshot();
    check(plan_snap.accepted_assignments() == live_after,
          "plan-time snapshot reflects the after-snapshot completion");

    // What the planner ROUTES for this plan call must match the live truth. The
    // published patch is still the schedule-time one; composing it onto the FRESH
    // plan-time snapshot yields the accepted truth (the stale task-2 slot comes from
    // the fresh observation as -1; the r0->t1 entry is already accepted there and
    // the guarded apply skips it as no-longer-Available without altering the slot).
    const AssignmentGeneration routed = runtime.compose_assignment(plan_snap);
    check(routed.assignment()[2] == -1,
          "FINDING 2: planner does NOT route the completed task for robot 2");
    check(routed.assignment()[0] == 1,
          "FINDING 2: the patched free-robot assignment (r0->t1) survives");
    check(routed.assignment() == live_after,
          "FINDING 2 IDENTITY: routed vector == framework-accepted live truth");

    std::fprintf(stderr, "schedule_publish_identity: %d checks, %d failures\n",
                 g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
