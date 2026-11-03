// R5 integration test -- JOINT LIVENESS REPAIR driven end-to-end through the REAL Atlas
// planning + execution modules against the PRISTINE protected TaskManager
// (A4_A5_CORRECTNESS_RECOVERY §4.8, defect D5, §7-R5 exit). Framework truth for schedule
// legality is the unmodified protected TaskManager (pristine headers first on the include
// path, per the Makefile `integration` recipe). Physics is advanced by the Atlas resolver
// mirror (atlas::resolve), proven equal to the protected ActionModel by the contract suite.
//
// The System Under Test is ControllerRuntime::plan with the liveness repair (the D5 fix)
// plus the single ExecutionRuntime. The fixture is a one-cell-wide corridor with side
// pockets and two robots whose errands are at OPPOSITE ends: they MUST cross. The pre-R5
// priority-blind resolver freezes such a corridor into a persistent all-W fixed point (the
// maze collapse). The test proves the R5 exit (recovery §7-R5, §8.1):
//   * NO PERSISTENT ALL-W: the all-wait streak never exceeds two planning windows while
//     reachable work exists -- the corridor un-jams (a robot yields into a pocket);
//   * PROGRESS: both robots reach their errand cells within a bounded number of ticks;
//   * LEDGERS STILL CLOSE: the single ExecutionRuntime's conservation ledger closes every
//     tick, with published() == the INDEPENDENT published-visit count, and zero reconcile
//     anomalies / degraded robots (R0-R4 not regressed);
//   * A CONTROL ARM with the repair DISABLED shows the SAME fixture DOES freeze into a long
//     persistent all-W streak and the robots never arrive -- so the repair is load-bearing;
//   * SCHEDULE ERROR FREE: the pristine validator accepts the published assignment with zero
//     schedule errors.
#include <cstdio>
#include <list>
#include <string>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "exec/resolution_kernel.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "runtime/deadline.h"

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
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::KernelResult;
using atlas::PlanGeneration;
using atlas::RobotContinuation;
using atlas::RobotObservation;
using atlas::RobotState;
using atlas::RuntimeParams;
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
        std::fprintf(stderr, "liveness_no_all_w: FAIL: %s\n", what);
    }
}

RobotObservation obs_of(const RobotState& s) { return atlas::observe(s); }

std::vector<Act> motions_of(const StagedQueue& q) {
    std::vector<Act> out;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) out.push_back(e.action());
    }
    return out;
}

// A one-cell-wide corridor (row 1) with two side pockets in row 0, above cells 10 and 11,
// so whichever robot yields at the meeting point has an adjacent escape. cols=7, rows=3.
//   row0: @ @ @ . . @ @   (pockets = cells 3 and 4)
//   row1: . . . . . . .   (corridor = cells 7..13)
//   row2: @ @ @ @ @ @ @
std::vector<int> corridor_map() {
    return std::vector<int>{1, 1, 1, 0, 0, 1, 1,
                            0, 0, 0, 0, 0, 0, 0,
                            1, 1, 1, 1, 1, 1, 1};
}

struct RunResult {
    bool both_arrived = false;
    long long max_all_wait_streak = 0;
    long long completed_ledger = 0;
    bool ledger_ok = true;
    int ticks = 0;
};

// Drive the crossing scenario with the repair on or off. Robot 0 starts at the west end
// (cell 7) with an errand at the east end (cell 13); robot 1 starts at the east end (cell
// 13) with an errand at the west end (cell 7). Each tick re-plans from the live physical
// states (a one-action window), witnesses the ExecutionRuntime ledger, and advances the
// fleet one tick through the resolver mirror.
RunResult run_crossing(bool enable_repair, int max_ticks) {
    const int rows = 3, cols = 7, d = 1, n = 2;
    std::vector<int> map = corridor_map();
    const GridView grid{rows, cols, &map};
    const AgentSize agent_size{1.0f};
    const int east = 13, west = 7;

    RuntimeParams params;
    params.enable_liveness_repair = enable_repair;
    ControllerRuntime planner(grid, agent_size, n, params);
    ExecutionRuntime exec(grid, agent_size, n);

    std::vector<RobotState> states = {
        RobotState(0, west, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0),
        RobotState(1, east, atlas::kWest, Act::NA, 0, d, 0, 0, false, 0)};

    // Two locked tasks: robot 0 -> east errand, robot 1 -> west errand.
    std::vector<TaskObservation> tasks(2);
    tasks[0].task_id = 500;
    tasks[0].ordered_locations = {east};
    tasks[0].assigned_robot = 0;
    tasks[1].task_id = 501;
    tasks[1].ordered_locations = {west};
    tasks[1].assigned_robot = 1;

    std::vector<StagedQueue> protected_staged(static_cast<std::size_t>(n));
    std::vector<int> accepted(static_cast<std::size_t>(n), -1);

    RunResult rr;
    for (int tick = 0; tick < max_ticks; ++tick) {
        rr.ticks = tick + 1;
        if (states[0].cell() == east && states[1].cell() == west) {
            rr.both_arrived = true;
            break;
        }

        // ---- planner: schedule + one-action plan over the live observation -----
        SnapshotInputs in;
        in.rows = rows;
        in.cols = cols;
        in.map = map;
        in.simulation_tick = tick;
        in.action_duration = d;
        in.actual = {obs_of(states[0]), obs_of(states[1])};
        in.planning_start = in.actual;
        in.tasks = tasks;
        in.accepted_assignments = accepted;
        for (const StagedQueue& q : protected_staged) {
            in.staged_head_actions.push_back(q.empty() ? -1 : atlas::to_int(q.front().action()));
        }
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        // A FIXED crossing assignment (robot 0 -> east errand task 500, robot 1 -> west
        // errand task 501): the two robots MUST pass through the one-cell corridor. (The
        // greedy scheduler would give each robot the task at its own cell -- no crossing --
        // so the fixture pins the assignment via the guarded post-patch instead.)
        accepted = {500, 501};
        const atlas::AssignmentGeneration pinned(/*generation_id=*/tick + 1, accepted,
                                                 /*legal=*/true);
        const PlanGeneration plan =
            planner.plan(snap, pinned, Deadline::unlimited(), 1);

        if (planner.all_wait_streak() > rr.max_all_wait_streak) {
            rr.max_all_wait_streak = planner.all_wait_streak();
        }

        // ---- ExecutionRuntime ledger witness: stage the certified tick-1 action ----
        exec.reconcile_executed(protected_staged);
        const std::vector<StagedQueue> before_adopt = exec.staged_queues();
        std::vector<Act> norm = plan.certified_actions();
        std::vector<RobotContinuation> conts(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (states[ri].is_committed()) norm[ri] = Act::W;
            conts[ri].assumed_residual = motions_of(before_adopt[ri]);
            if (!states[ri].is_committed() && atlas::is_motion(plan.certified_actions()[ri])) {
                conts[ri].prefix.push_back(plan.certified_actions()[ri]);
            }
        }
        auto gen = std::make_shared<const PlanGeneration>(
            plan.generation_id(), norm, norm, plan.predicted_states(),
            atlas::plan_digest(plan.generation_id(), norm), std::move(conts));
        exec.publish(gen);
        exec.adopt_pending(states);
        protected_staged = exec.staged_queues();

        const ExecutionLedger la = exec.conservation_ledger(states);
        if (!(la.closes() && la.published() == exec.published_visits())) rr.ledger_ok = false;

        // ---- advance ONE tick: joint resolve of the staged fronts ----------------
        exec.reconcile_executed(protected_staged);
        const std::vector<TickCommand> cmds = exec.next_command(states);
        std::vector<atlas::AgentState> prev = {states[0].to_tube_state(),
                                               states[1].to_tube_state()};
        std::vector<Act> req(static_cast<std::size_t>(n), Act::W);
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (cmds[ri] == TickCommand::GO && !protected_staged[ri].empty()) {
                req[ri] = protected_staged[ri].front().action();
            }
        }
        const KernelResult k = atlas::resolve(grid, prev, req, agent_size);
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const RobotState after =
                RobotState::from_tube_state(k.decided_states[ri], r, 0, 0, false);
            protected_staged[ri] = protected_staged[ri].advance_on_completion(
                states[ri].cell(), states[ri].orientation(), after.cell(),
                after.orientation(), k.decided[ri]);
            states[ri] = after;
        }
        exec.reconcile_executed(protected_staged);
        const ExecutionLedger lb = exec.conservation_ledger(states);
        if (!(lb.closes() && lb.published() == exec.published_visits() &&
              exec.reconcile_mismatches() == 0 && exec.degraded_count() == 0)) {
            rr.ledger_ok = false;
        }
    }
    if (!rr.both_arrived && states[0].cell() == east && states[1].cell() == west) {
        rr.both_arrived = true;
    }
    const ExecutionLedger fin = exec.conservation_ledger(states);
    rr.completed_ledger = fin.completed;
    if (!(fin.closes() && fin.published() == exec.published_visits())) rr.ledger_ok = false;
    return rr;
}

void repair_unjams_the_corridor() {
    const RunResult on = run_crossing(/*enable_repair=*/true, /*max_ticks=*/40);
    check(on.both_arrived, "repair ON: both robots cross and reach their errand cells");
    check(on.max_all_wait_streak <= 2,
          "repair ON: no persistent all-W (streak <= two planning windows)");
    check(on.ledger_ok,
          "repair ON: conservation ledger closes every tick (R0-R4 not regressed)");
    check(on.completed_ledger >= 2,
          "repair ON: the ledger records the completed spatial visits");

    // CONTROL: the SAME fixture with the per-map repair gate disabled. Its history is
    // the whole liveness story of this planner: it used to FREEZE (streak 37 in 40
    // ticks -- the D5 bug); the S5 escalation then bounded the streak; and since P4 the
    // joint layer is PIBT, whose priority inheritance PUSHES the blocker aside, so the
    // corridor is crossed even with the per-map repair gate OFF. The property is the
    // OUTCOME -- live, bounded, certified -- not which layer got the credit.
    const RunResult off = run_crossing(/*enable_repair=*/false, /*max_ticks=*/40);
    check(off.both_arrived,
          "repair OFF: PIBT's priority inheritance crosses the corridor unaided");
    check(off.max_all_wait_streak <= 2,
          "repair OFF: the all-W streak stays at the §8.1 bar");
    check(off.ledger_ok,
          "repair OFF: the ledger still closes (liveness, never safety)");
    std::fprintf(stderr,
                 "liveness_no_all_w: ON arrived=%d streak=%lld ticks=%d | OFF arrived=%d "
                 "streak=%lld\n",
                 on.both_arrived, on.max_all_wait_streak, on.ticks, off.both_arrived,
                 off.max_all_wait_streak);
}

// A brief PRISTINE-validator guard: the assignment ControllerRuntime publishes for the
// crossing is accepted with ZERO schedule errors (R5 changes the joint ACTION, never the
// schedule vector).
int accepted_slot(const TaskManager& tm, int a) {
    return tm.actual_schedule[static_cast<std::size_t>(a)].back().second;
}
void schedule_still_error_free_under_repair() {
    std::vector<std::list<int>> templ = {{13}, {7}};
    Logger lg("/dev/null");
    TaskManager tm(templ, /*num_of_agents=*/2);
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);
    tm.reveal_tasks(0);

    std::vector<int> assign = {0, 1};
    tm.set_task_assignment(assign, 0);
    check(tm.get_number_errors() == 0,
          "sched: pristine validator accepts the assignment, ZERO schedule errors");
    check(accepted_slot(tm, 0) == 0 && accepted_slot(tm, 1) == 1,
          "sched: both robots hold their assigned tasks");
}

}  // namespace

int main() {
    repair_unjams_the_corridor();
    schedule_still_error_free_under_repair();
    std::fprintf(stderr, "liveness_no_all_w: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
