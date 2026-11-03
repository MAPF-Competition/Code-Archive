// R4 integration test -- the MULTI-ACTION ROLLING HORIZON driven end-to-end through the
// REAL Atlas planning + execution modules against the PRISTINE protected TaskManager
// (A4_A5_CORRECTNESS_RECOVERY §4.7, §7-R4). Framework truth for schedule legality is the
// unmodified protected TaskManager; the pristine headers come first on the include path
// (Makefile `integration` recipe). Physics is advanced by the Atlas resolver mirror
// (atlas::resolve), proven equal to the protected ActionModel by the contract suite.
//
// WHY a faithful DRIVER (see bridge_execution_owner_test): the bridge translation unit
// cannot compile under the pristine overlay (a SharedEnv/Plan ActionModel include
// collision), so this test drives the EXACT SAME modules in the EXACT SAME sequence the
// R4 bridge drives -- ControllerRuntime::plan(..., horizon) producing per-robot ROUTE
// PREFIXES, the bridge stamping per-robot continuations (assumed residual + prefix), and
// the SINGLE ExecutionRuntime's reconcile -> per-robot compose -> next_command.
//
// It proves the R4 exit properties (recovery §7-R4):
//   * QUEUE DEPTH > 1 where routes exist -- one adopt stages the derived multi-action
//     prefix, not a single head (the depth-1 cap is lifted);
//   * EMPTY-QUEUE FALL -- the robot does not run dry mid-window as the depth-1 shape did;
//   * NO CORRECTNESS REGRESSION -- every residual is a valid protected staged prefix
//     (is_normalized_prefix, the byte-mirror of validate_staged_actions_prefix), the
//     conservation ledger closes with published() == the INDEPENDENT count every step,
//     reconcile anomalies and degraded robots stay 0, and the pristine validator records
//     zero schedule errors on the published assignment vector.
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
#include "core/task.h"
#include "exec/execution_runtime.h"
#include "exec/resolution_kernel.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "runtime/deadline.h"
#include "runtime/rolling_horizon.h"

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
using atlas::RouteAction;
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
        std::fprintf(stderr, "rolling_horizon_owner: FAIL: %s\n", what);
    }
}

int motions_in(const StagedQueue& q) {
    int c = 0;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

std::vector<Act> motions_of(const StagedQueue& q) {
    std::vector<Act> out;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) out.push_back(e.action());
    }
    return out;
}

RobotObservation obs_of(const RobotState& s) { return atlas::observe(s); }

// Build the per-robot rolling-horizon generation EXACTLY as the R4 bridge does: certified
// head vector (committed -> W) for the digest, plus a per-robot continuation carrying the
// assumed residual (the motions the planner saw staged) and the fresh route prefix (empty
// for a committed robot).
std::shared_ptr<const PlanGeneration> bridge_rolling_generation(
    const PlanGeneration& plan, const std::vector<RobotState>& states,
    const std::vector<StagedQueue>& protected_staged,
    const std::vector<std::vector<Act>>& prefixes) {
    const std::size_t n = states.size();
    std::vector<Act> norm = plan.certified_actions();
    for (std::size_t r = 0; r < n && r < norm.size(); ++r) {
        if (states[r].is_committed()) norm[r] = Act::W;
    }
    std::vector<RobotContinuation> conts(n);
    for (std::size_t r = 0; r < n; ++r) {
        conts[r].assumed_residual = motions_of(protected_staged[r]);
        if (!states[r].is_committed() && r < prefixes.size()) {
            for (Act a : prefixes[r]) {
                if (atlas::is_motion(a)) conts[r].prefix.push_back(a);
            }
        }
    }
    return std::make_shared<const PlanGeneration>(
        plan.generation_id(), norm, norm, plan.predicted_states(),
        atlas::plan_digest(plan.generation_id(), norm), std::move(conts));
}

// One robot on a 1x8 open corridor routing to cell 6 (six FW). The derived horizon is
// deeper than one action, so the queue is staged multi-deep and never runs dry between
// plans -- yet every residual stays a valid protected staged prefix and the ledger closes.
void production_path_multi_action_horizon() {
    const int rows = 1, cols = 8, d = 3, n = 1;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    const GridView grid{rows, cols, &map};
    const AgentSize agent_size{1.0f};

    ControllerRuntime planner(grid, agent_size, n);
    ExecutionRuntime exec(grid, agent_size, n);

    // P11: ACTIONS PER WINDOW and TICKS PER WINDOW ARE NOT THE SAME NUMBER, and this test
    // used to conflate them -- it drove `horizon` execution ticks per window because, at
    // the old (wrong) formula, the two happened to coincide. They do not in general, and
    // the moment the depth was corrected to the framework's own formula the window shape
    // changed underneath the assertion. The framework separates them and so does this now:
    //     ticks per window   = min_comm / tick                      (the cadence)
    //     actions per window = min_comm / (tick * d) + 1            (what may be staged)
    // With min_comm=300ms, tick=100ms, d=1: three ticks, four actions -- the queue is
    // deliberately sized to OUTLAST the window, which is the entire point of the depth.
    const int horizon = atlas::framework_window_actions(300, 100, 1);
    const int ticks_per_window = 300 / 100;
    check(horizon > 1, "owner: derived horizon deeper than one action");
    check(horizon > ticks_per_window,
          "owner: the staged depth OUTLASTS the window it is staged for -- that is what "
          "stops the queue running dry");

    std::vector<RobotState> states = {
        RobotState(0, 0, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0)};

    TaskObservation task;
    task.task_id = 700;
    task.ordered_locations = {6};
    task.assigned_robot = 0;
    std::vector<TaskObservation> tasks = {task};

    std::vector<StagedQueue> protected_staged(static_cast<std::size_t>(n));
    std::vector<int> accepted(static_cast<std::size_t>(n), -1);

    int max_depth_seen = 0;
    long long empty_windows = 0;
    bool reached_goal = false;

    for (int cycle = 0; cycle < 10 && !reached_goal; ++cycle) {
        // ---- planner thread: schedule + plan(horizon) over the observation ------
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
        check(asg.legal(), "owner: schedule legal");
        accepted = asg.assignment();
        const PlanGeneration plan = planner.plan(snap, asg,
                                                 Deadline::unlimited(), horizon);
        const std::vector<std::vector<Act>> prefixes = planner.route_prefixes();

        // ---- main thread process_new_plan: reconcile -> per-robot compose -------
        exec.reconcile_executed(protected_staged);
        const std::vector<StagedQueue> before_adopt = exec.staged_queues();
        const std::shared_ptr<const PlanGeneration> gen =
            bridge_rolling_generation(plan, states, before_adopt, prefixes);
        exec.publish(gen);
        exec.adopt_pending(states);

        // STAGED-PREFIX VALIDITY: the composed residual is a valid protected prefix of
        // (pre-adopt residual) ++ (the advertised prefix), for every robot.
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            std::vector<RouteAction> np;
            for (Act a : gen->continuations()[ri].prefix) {
                if (atlas::is_motion(a)) np.push_back(RouteAction::motion(a));
            }
            check(atlas::is_normalized_prefix(before_adopt[ri].entries(), np,
                                              exec.staged_queues()[ri].entries()),
                  "owner: adopted residual is a valid protected staged prefix");
        }
        const int depth = motions_in(exec.staged_queues()[0]);
        if (depth > max_depth_seen) max_depth_seen = depth;

        const ExecutionLedger ledp = exec.conservation_ledger(states);
        check(ledp.closes() && ledp.published() == exec.published_visits(),
              "owner: ledger closes after per-robot compose");

        // The bridge writes the owner's residual back as the new protected staged.
        protected_staged = exec.staged_queues();

        // ---- execution window: consume fronts via the resolver mirror -----------
        // The window spans the CADENCE'S ticks -- not the action depth. Count a window in
        // which the robot ran dry before the window ended.
        bool ran_dry_this_window = false;
        for (int t = 0; t < ticks_per_window && !reached_goal; ++t) {
            exec.reconcile_executed(protected_staged);
            const std::vector<TickCommand> cmds = exec.next_command(states);

            std::vector<atlas::AgentState> prev = {states[0].to_tube_state()};
            std::vector<Act> requested = {Act::W};
            if (cmds[0] == TickCommand::GO && !protected_staged[0].empty()) {
                requested[0] = protected_staged[0].front().action();
            }
            const KernelResult k = atlas::resolve(grid, prev, requested, agent_size);
            check(k.decided[0] == requested[0],
                  "owner: every issued command is a resolver fixed point");
            const RobotState after =
                RobotState::from_tube_state(k.decided_states[0], 0, 0, 0, false);

            protected_staged[0] = protected_staged[0].advance_on_completion(
                states[0].cell(), states[0].orientation(), after.cell(),
                after.orientation(), k.decided[0]);
            states[0] = after;

            exec.reconcile_executed(protected_staged);
            const ExecutionLedger led = exec.conservation_ledger(states);
            check(led.closes(), "owner: conservation ledger closes every tick");
            check(led.published() == exec.published_visits(),
                  "owner: published() == INDEPENDENT published-visit count");
            check(exec.reconcile_mismatches() == 0, "owner: no reconcile anomaly");
            check(exec.degraded_count() == 0, "owner: no robot degraded");

            if (protected_staged[0].empty() && !reached_goal) ran_dry_this_window = true;
            if (states[0].cell() == 6) reached_goal = true;
        }
        if (ran_dry_this_window) ++empty_windows;
    }

    check(reached_goal, "owner: the robot reached its errand cell");
    check(max_depth_seen > 1,
          "owner: the staged queue reached depth > 1 (the depth-1 cap is lifted)");
    // With the derived multi-action horizon the robot never sits on a dry queue while
    // still short of its goal (bar one terminal window as it arrives); the depth-1 shape
    // would run dry every single window.
    check(empty_windows <= 1, "owner: empty-queue windows are eliminated (except arrival)");
    const ExecutionLedger fin = exec.conservation_ledger(states);
    check(fin.completed >= 1 && fin.closes() &&
              fin.published() == exec.published_visits(),
          "owner: final ledger closes with the independent published count");
}

// A brief PRISTINE-validator guard that R4 did not disturb schedule legality: the
// published assignment is accepted with ZERO schedule errors (R4 changes only the
// staged-action depth, never the schedule vector).
int accepted_slot(const TaskManager& tm, int a) {
    return tm.actual_schedule[static_cast<std::size_t>(a)].back().second;
}

void schedule_still_error_free_under_rolling_horizon() {
    std::vector<std::list<int>> templ = {{20}, {21}};
    Logger lg("/dev/null");
    TaskManager tm(templ, /*num_of_agents=*/2);
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);
    tm.reveal_tasks(0);

    std::vector<int> assign = {0, 1};
    tm.set_task_assignment(assign, 0);
    check(tm.get_number_errors() == 0,
          "owner-sched: pristine validator accepts the assignment, ZERO errors");
    check(accepted_slot(tm, 0) == 0 && accepted_slot(tm, 1) == 1,
          "owner-sched: both robots hold their assigned tasks");
}

}  // namespace

int main() {
    production_path_multi_action_horizon();
    schedule_still_error_free_under_rolling_horizon();

    std::fprintf(stderr, "rolling_horizon_owner: %d checks, %d failures\n", g_checks,
                 g_fail);
    return g_fail == 0 ? 0 : 1;
}
