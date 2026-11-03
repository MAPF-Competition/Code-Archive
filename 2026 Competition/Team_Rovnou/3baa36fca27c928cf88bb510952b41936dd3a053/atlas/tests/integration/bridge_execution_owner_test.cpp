// R3 integration test -- the SINGLE execution owner driven through the REAL Atlas
// modules against the PRISTINE protected TaskManager (A4_A5_CORRECTNESS_RECOVERY
// defect D3; recovery 4.2/7-R3 exit: "production-path integration test proves that
// the tested execution runtime owns adoption and reconciliation; queue ledger
// closes").
//
// WHY a faithful DRIVER and not the literal bridge functions. The bridge translation
// unit (integration/framework_bridge_entry.cpp) includes both SharedEnv.h (which
// pulls <ActionModel.h>) and Plan.h (which pulls "ActionModel.h"). Under the pristine
// overlay the angle-bracket include resolves to the vendored pristine ActionModel.h
// while the quote include resolves to ../inc/ActionModel.h, and the two `#pragma once`
// copies collide (redefinition of ActionModelWithRotate). So this test drives the
// EXACT SAME modules the bridge drives, in the EXACT SAME sequence -- the R1
// SchedulePatch publication, ControllerRuntime schedule/plan (the planning runtime),
// and the single ExecutionRuntime's reconcile_executed -> adopt -> next_command --
// with a test-owned outer loop. The recovery plan explicitly permits "the closest
// faithful driver".
//
// The SUT for schedule-error truth is the PRISTINE, unmodified protected TaskManager
// (atlas/tests/pristine/src/TaskManager.cpp); the pristine headers come first on the
// include path (Makefile `integration` recipe), so a locally contaminated
// inc/TaskManager.h is shadowed. Physics is advanced by the Atlas resolver mirror
// (atlas::resolve), which is proven equal to the protected ActionModel by the
// contract suite (T6 differential). The framework Logger is a pure I/O sink and is
// replaced by no-op definitions so the test links without boost::log.
//
// It asserts the four R3 exit properties:
//   1. SINGLE OWNER   -- one ExecutionRuntime owns every residual queue, cursor, and
//                        GO/STOP command; the planning runtime holds no execution
//                        state (its class no longer exposes any);
//   2. DIGEST RECONCILIATION -- reconcile_executed keeps the residual a clean
//                        front-suffix of the protected truth (reconcile_mismatches
//                        stays 0), and the transactional adopt composes on an identity
//                        match and rejects UNCHANGED on a mismatch;
//   3. LEDGER CLOSURE -- the conservation ledger closes every step AND published()
//                        equals the INDEPENDENT published-visit count;
//   4. ZERO SCHEDULE / STAGED ERRORS -- the pristine TaskManager records zero schedule
//                        errors on the published vector, and every residual the owner
//                        produces is a valid protected staged prefix.
#include <cstdio>
#include <list>
#include <memory>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "exec/execution_runtime.h"
#include "exec/resolution_kernel.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "map/map_view.h"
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

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::EpisodeSnapshot;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::KernelResult;
using atlas::OwnershipLedger;
using atlas::PatchApplyResult;
using atlas::PlanGeneration;
using atlas::RobotObservation;
using atlas::RobotState;
using atlas::RouteAction;
using atlas::SchedulePatch;
using atlas::SnapshotInputs;
using atlas::StagedEntry;
using atlas::StagedQueue;
using atlas::TaskObservation;
using atlas::TickCommand;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "bridge_execution_owner: FAIL: %s\n", what);
    }
}

int motions_in(const StagedQueue& q) {
    int c = 0;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

// The generation the execution owner adopts, built exactly as the bridge builds it:
// a committed robot's certified action is its committed action (the seed progresses
// it), which adopt already RETAINS from the queue front, so it is normalized to W;
// a boundary robot's motion is offered as-is. Sentinel (no source-identity claim) --
// the depth-1 production publish shape. The digest matches the normalized vector.
std::shared_ptr<const PlanGeneration> bridge_generation(
    const PlanGeneration& plan, const std::vector<RobotState>& states) {
    std::vector<Act> norm = plan.certified_actions();
    for (std::size_t r = 0; r < states.size() && r < norm.size(); ++r) {
        if (states[r].is_committed()) norm[r] = Act::W;
    }
    return std::make_shared<const PlanGeneration>(
        plan.generation_id(), norm, norm, plan.predicted_states(),
        atlas::plan_digest(plan.generation_id(), norm));
}

// -----------------------------------------------------------------------------
// PART 1: R1 schedule publication is STILL race-free and error-free under the R3
// planning-only ControllerRuntime (removing its execution state must not regress
// R1). Drives the completion-during-window interleaving against the pristine
// TaskManager, exactly as schedule_publish_identity_test does.
// -----------------------------------------------------------------------------
int accepted_slot(const TaskManager& tm, int a) {
    return tm.actual_schedule[static_cast<std::size_t>(a)].back().second;
}

void part1_schedule_publication_still_error_free() {
    std::vector<std::list<int>> templ = {{10}, {11}, {12, 13}};
    Logger lg("/dev/null");
    TaskManager tm(templ, /*num_of_agents=*/3);
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);  // 1.0 * 3 agents = 3 revealed
    tm.reveal_tasks(0);             // task 0 {10}, task 1 {11}, task 2 {12,13}

    std::vector<int> init = {0, -1, 2};  // robot0->task0, robot2->task2
    tm.set_task_assignment(init, 0);

    // COMPLETION DURING THE WINDOW: robot 0 finishes task 0; robot 2 opens task 2.
    std::vector<State> window_states = {State(10), State(0), State(12)};
    std::vector<int> live = {0, -1, 2};
    tm.update_tasks(window_states, live, 1);
    check(live == (std::vector<int>{-1, -1, 2}),
          "part1: task0 completed (r0 cleared), task2 kept opened at r2");
    check(tm.get_number_errors() == 0, "part1: window produced no schedule error");

    // The frozen post-window observation the planner reasons over.
    const std::vector<atlas::TaskSnapshot> snaps = {
        atlas::TaskSnapshot(1, /*reveal*/ 0, /*assigned*/ -1, /*next*/ 0, {11}),
        atlas::TaskSnapshot(2, /*reveal*/ 0, /*assigned*/ 2, /*next*/ 1, {12, 13}),
    };
    const std::vector<int> observed_current = {-1, -1, 2};
    const OwnershipLedger ledger =
        OwnershipLedger::reconstruct(3, observed_current, snaps);

    // The greedy proposal: free robot 1 -> Available task 1; robot 2 keeps its lock.
    const std::vector<int> proposed = {-1, 1, 2};
    const SchedulePatch patch = SchedulePatch::build(proposed, ledger, snaps,
                                                     observed_current,
                                                     /*generation=*/11);
    std::vector<int> post_patch = observed_current;  // race-free deep copy
    const PatchApplyResult rp = patch.apply(post_patch);
    check(post_patch == (std::vector<int>{-1, 1, 2}),
          "part1: post-patch = snapshot + free-robot change (race-free)");
    check(rp.applied == 1, "part1: exactly one free-robot assignment applied");

    // The planning runtime publishes the PATCH (finding 2); the plan-time compose
    // onto a fresh copy of the same frozen observation reproduces the post-patch
    // vector (the post-snapshot-completion scenarios live in
    // schedule_publish_identity_test).
    std::vector<int> map = std::vector<int>(16, 0);
    const GridView grid{4, 4, &map};
    ControllerRuntime planner(grid, AgentSize{1.0f}, /*robot_count=*/3);
    planner.publish_patch(std::make_shared<const SchedulePatch>(patch));
    check(planner.front_patch() != nullptr, "part1: the guarded patch is published");
    std::vector<int> composed = observed_current;
    patch.apply_guarded(composed, ledger, snaps);
    check(composed == post_patch,
          "part1: plan-time compose (fresh observation + guarded patch) == post-patch");

    // The pristine validator accepts the published vector with ZERO schedule errors.
    tm.set_task_assignment(post_patch, 2);
    check(tm.get_number_errors() == 0,
          "part1: pristine validator accepts the published vector, ZERO errors");
    check(accepted_slot(tm, 1) == 1, "part1: accepted robot1 -> task1 (free)");
    check(accepted_slot(tm, 2) == 2, "part1: accepted robot2 -> task2 (lock kept)");
}

// -----------------------------------------------------------------------------
// PART 2: SINGLE-OWNER execution over a short run through the real modules and the
// bridge's reconcile_executed -> adopt -> next_command sequence, with a protected
// staged-queue truth the mini-simulator advances (as the framework simulator does).
// -----------------------------------------------------------------------------
RobotObservation obs_of(const RobotState& s) { return atlas::observe(s); }

void part2_single_owner_execution_run() {
    // 1x8 open corridor. One robot at cell 0 facing east; a 1-errand task at cell 5.
    const int rows = 1, cols = 8, d = 3, n = 1;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    const GridView grid{rows, cols, &map};
    const AgentSize agent_size{1.0f};

    ControllerRuntime planner(grid, agent_size, n);   // planning runtime (no exec state)
    ExecutionRuntime exec(grid, agent_size, n);        // the SINGLE execution owner

    std::vector<RobotState> states = {
        RobotState(0, 0, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0)};

    TaskObservation task;
    task.task_id = 500;
    task.ordered_locations = {5};
    task.assigned_robot = 0;
    std::vector<TaskObservation> tasks = {task};

    // The PROTECTED staged truth the simulator advances; the owner reconciles to it.
    std::vector<StagedQueue> protected_staged(static_cast<std::size_t>(n));
    std::vector<int> accepted(static_cast<std::size_t>(n), -1);
    bool reached_goal = false;

    for (int cycle = 0; cycle < 8 && !reached_goal; ++cycle) {
        // ---- planner thread: schedule + plan over the current observation -------
        SnapshotInputs in;
        in.rows = rows;
        in.cols = cols;
        in.map = map;
        in.simulation_tick = cycle * (d + 1);
        in.action_duration = d;
        in.actual.push_back(obs_of(states[0]));
        in.planning_start = in.actual;
        in.tasks = tasks;
        in.accepted_assignments = accepted;
        for (const StagedQueue& q : protected_staged) {
            in.staged_head_actions.push_back(
                q.empty() ? -1 : atlas::to_int(q.front().action()));
        }
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        const AssignmentGeneration asg = planner.schedule(snap);
        check(asg.legal(), "part2: schedule legal");
        accepted = asg.assignment();
        const PlanGeneration plan = planner.plan(snap, asg);

        // ---- main thread process_new_plan: reconcile -> adopt -> write back -----
        exec.reconcile_executed(protected_staged);
        const std::vector<StagedQueue> before_adopt = exec.staged_queues();
        exec.publish(bridge_generation(plan, states));
        exec.adopt_pending(states);

        // ZERO STAGED ERRORS: the owner's residual is a valid protected prefix of
        // (pre-adopt residual) ++ (offered new plan).
        const Act offered = bridge_generation(plan, states)->certified_actions()[0];
        std::vector<RouteAction> np;
        if (atlas::is_motion(offered)) np.push_back(RouteAction::motion(offered));
        check(atlas::is_normalized_prefix(before_adopt[0].entries(), np,
                                          exec.staged_queues()[0].entries()),
              "part2: adopted residual is a valid protected staged prefix");

        // The bridge writes the owner's residual back as the new protected staged.
        protected_staged = exec.staged_queues();

        // ---- main thread next_command ticks: reconcile -> GO/STOP -> advance ----
        for (int t = 0; t < d && !reached_goal; ++t) {
            exec.reconcile_executed(protected_staged);
            const std::vector<TickCommand> cmds = exec.next_command(states);

            // SINGLE OWNER: the only GO/STOP in the whole test comes from `exec`.
            // Drive the Atlas resolver mirror with the protected front on a GO.
            std::vector<atlas::AgentState> prev = {states[0].to_tube_state()};
            std::vector<Act> requested = {Act::W};
            if (cmds[0] == TickCommand::GO && !protected_staged[0].empty()) {
                requested[0] = protected_staged[0].front().action();
            }
            const KernelResult k = atlas::resolve(grid, prev, requested, agent_size);
            check(k.decided[0] == requested[0],
                  "part2: every issued command is a resolver fixed point");
            const RobotState after = RobotState::from_tube_state(
                k.decided_states[0], 0, 0, 0, false);

            // The simulator consumes the protected front on completion.
            protected_staged[0] = protected_staged[0].advance_on_completion(
                states[0].cell(), states[0].orientation(), after.cell(),
                after.orientation(), k.decided[0]);
            states[0] = after;

            // DIGEST RECONCILIATION + LEDGER: the owner tracks the protected truth
            // with no anomaly, and the conservation ledger closes with published()
            // equal to the INDEPENDENT count.
            exec.reconcile_executed(protected_staged);
            const ExecutionLedger led = exec.conservation_ledger(states);
            check(led.closes(), "part2: conservation ledger closes every tick");
            check(led.published() == exec.published_visits(),
                  "part2: published() == INDEPENDENT published-visit count");
            check(exec.reconcile_mismatches() == 0,
                  "part2: no reconcile anomaly on the clean run");
            check(exec.degraded_count() == 0, "part2: no robot degraded");

            if (states[0].cell() == 5) reached_goal = true;
        }
    }

    check(reached_goal, "part2: the robot reached its errand cell (execution works)");
    const ExecutionLedger fin = exec.conservation_ledger(states);
    check(fin.completed >= 1, "part2: at least one motion completed and reconciled");
    check(fin.closes() && fin.published() == exec.published_visits(),
          "part2: final ledger closes with the independent published count");
}

// -----------------------------------------------------------------------------
// PART 3: the R3 TRANSACTIONAL mechanism through the real ExecutionRuntime -- an
// identity MATCH composes (queue grows), an identity MISMATCH rejects UNCHANGED, and
// an injected protected divergence FAILS CLOSED (the robot is degraded and STOPped).
// -----------------------------------------------------------------------------
std::shared_ptr<const PlanGeneration> identity_gen(
    long long id, const std::vector<Act>& actions,
    const std::vector<RobotState>& states, std::uint64_t src_residual) {
    std::vector<RobotState> predicted = states;  // carried, not required valid here
    return std::make_shared<const PlanGeneration>(
        id, actions, actions, predicted, atlas::plan_digest(id, actions),
        /*source_tick=*/id, /*source_assignment=*/id,
        atlas::plan_public_digest(id, atlas::public_rows_of(actions)), src_residual);
}

void part3_transactional_reconciliation_and_fail_closed() {
    const int rows = 1, cols = 6, d = 3, n = 1;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    const GridView grid{rows, cols, &map};
    ExecutionRuntime exec(grid, AgentSize{1.0f}, n);
    std::vector<RobotState> states = {
        RobotState(0, 0, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0)};

    // MATCH: the residual is empty, and the planner stamped digest(empty). Compose.
    exec.publish(identity_gen(1, {Act::FW}, states, atlas::residual_digest(exec.staged_queues())));
    check(exec.adopt_pending(states).accepted(), "part3: identity match composes (1)");
    check(motions_in(exec.staged_queues()[0]) == 1, "part3: depth 1 after compose");

    // MATCH again: the fresh CR is a CONTINUATION of the still-present [FW] -- APPENDED
    // (the depth-cap fix), not rejected.
    exec.publish(identity_gen(2, {Act::CR}, states, atlas::residual_digest(exec.staged_queues())));
    const atlas::AdoptOutcome o2 = exec.adopt_pending(states);
    check(o2.accepted() && o2.newly_staged == 1 && o2.rejected == 0,
          "part3: identity match APPENDS the fresh continuation (depth grows)");
    check(motions_in(exec.staged_queues()[0]) == 2,
          "part3: queue depth grew to 2 through the real owner");

    // MISMATCH: a generation claiming an empty source residual while the live residual
    // is [FW,CR] is rejected with the queue UNCHANGED (a true transaction).
    const std::vector<StagedQueue> empty(static_cast<std::size_t>(n));
    exec.publish(identity_gen(3, {Act::CCR}, states, atlas::residual_digest(empty)));
    const std::vector<Act> before = exec.staged_queues()[0].normalized();
    const atlas::AdoptOutcome o3 = exec.adopt_pending(states);
    check(!o3.accepted() &&
              o3.status == atlas::AdoptStatus::ResidualMismatch,
          "part3: identity mismatch is rejected");
    check(exec.staged_queues()[0].normalized() == before,
          "part3: the queue is UNCHANGED after a mismatch reject");
    check(exec.conservation_ledger(states).closes() &&
              exec.conservation_ledger(states).published() == exec.published_visits(),
          "part3: ledger closes with the independent count after compose+reject");

    // FAIL CLOSED: inject a protected staged that is NOT a front-suffix of the
    // residual (an action divergence). The robot is degraded and next_command STOPs
    // it even though its reset queue would otherwise certify a GO.
    ExecutionRuntime owner(grid, AgentSize{1.0f}, n);
    owner.adopt(identity_gen(1, {Act::FW}, states, atlas::residual_digest(owner.staged_queues())),
                states);
    std::vector<StagedQueue> divergent(static_cast<std::size_t>(n));
    divergent[0] = StagedQueue(std::vector<StagedEntry>{StagedEntry::motion(Act::CR)});
    owner.reconcile_executed(divergent);
    check(owner.reconcile_mismatches() == 1, "part3: divergence flagged as an anomaly");
    check(owner.is_degraded(0) && owner.degraded_count() == 1,
          "part3: the anomalous robot is degraded (fail closed)");
    const std::vector<TickCommand> cmd = owner.next_command(states);
    check(cmd[0] == TickCommand::STOP,
          "part3: a degraded robot is STOPped despite a GO-able reset queue");
}

}  // namespace

int main() {
    part1_schedule_publication_still_error_free();
    part2_single_owner_execution_run();
    part3_transactional_reconciliation_and_fail_closed();

    std::fprintf(stderr, "bridge_execution_owner: %d checks, %d failures\n", g_checks,
                 g_fail);
    return g_fail == 0 ? 0 : 1;
}
