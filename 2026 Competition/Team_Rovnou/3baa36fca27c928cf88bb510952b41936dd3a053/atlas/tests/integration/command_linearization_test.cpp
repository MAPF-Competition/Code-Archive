// B3 / I2 -- THE COMMAND-PLANE LINEARIZATION ORACLE. This is the PRIMARY correctness gate for the
// command plane, and it is written to be RED against today's unmodified bridge.
//
// ============================== THE PROPERTY ==================================================
// The executor acquires the planner's published state EXACTLY ONCE, at the TOP of the tick; THE
// WHOLE FLEET uses THAT ONE GENERATION for the whole tick; only a COMPLETE old snapshot or a
// COMPLETE new snapshot is ever observable. A HYBRID GENERATION -- robot 2 commanded from the old
// publish and robot 4 from the new one, in the same published command vector -- IS FORBIDDEN.
//
// ============================== WHY IT IS NOT A TIMING TEST ===================================
// ThreadSanitizer proved the race exists (`next_command` reads `accepted_asg_gen_[ri]` while the
// planner thread writes it through `set_assignment_generation`; the fall-through of that branch is
// `out[ri] = TickCommand::STOP`, so the raced load is the branch that turns a GO into a STOP, and
// a STOP is a PUBLISHED COMMAND). But TSan's detection rate tracks executor write density: at a
// production 1000 ms planner budget the sibling M0 race was seen 0 times in 6 runs. An instrument
// that quiet cannot be the primary gate.
//
// So this test does not race a thread against the fleet loop and hope. It is a LINEARIZABILITY
// ORACLE, and the interleaving is a FACT OF THE PROGRAM rather than a hope about the scheduler:
//
//   C(G1)  = the command vector of one tick from state S with the OLD generation      (complete)
//   C(G2)  = the command vector of one tick from state S with the NEW generation       (complete)
//   C(obs) = the command vector of one tick from state S while the publish of G2 lands
//            BETWEEN robot k-1 and robot k of that very tick.
//
//   LINEARIZABLE  <=>  C(obs) == C(G1) exactly, OR C(obs) == C(G2) exactly.
//   ANYTHING ELSE IS A HYBRID, and the fixture fails and names the robots.
//
// The oracle never has to know WHICH of the two wins. That is the whole point: it is checkable
// without predicting the schedule, so it cannot be tuned green.
//
// ============================== HOW THE PUBLISH LANDS (mechanism (a): a SEAM) =================
// `atlas::testing::run_command_fleet_seam` is called once per robot at the TOP of the barrier's
// fleet-loop iteration in ExecutionRuntime::next_command -- AFTER robots [0,r) have read their
// generation and BEFORE robot r reads its own. It exists only under -DATLAS_COMMAND_SEAM, which is
// defined on exactly ONE compile line in this tree (this test's rule in atlas/Makefile). The
// production object file is BYTE-IDENTICAL with and without the seam source present, so the seam
// cannot change production behaviour: it is a free function, never a member, so ExecutionRuntime's
// layout is the same in every TU.
//
// From inside that seam the fixture calls `rt.publish_command_inputs(...)` -- which is not a
// stand-in for the planner's write, it IS the planner's write: framework_bridge_entry.cpp calls
// exactly this function, on the planner thread, at the end of every planning window.
//
// ============================== WHAT B3'S FIX CHANGED IN THIS FILE, AND WHY ===================
// TWO things, and they are stated here rather than buried, because a fixture edited by the person
// making it pass is exactly where a forged receipt would live.
//
// (1) THE PLANNER'S WRITE IS A DIFFERENT CALL NOW. It was `set_assignment_generation(robot, gen)`,
//     a per-robot store straight into a live vector. That function is GONE -- deleted, not
//     deprecated -- and the accepted generations travel as a whole-fleet value inside an immutable
//     CommandInputs snapshot. So the seam publishes a snapshot. This is not a weakening: it is the
//     same event, made through the same API production uses.
//
// (2) C(G2) IS NOW ESTABLISHED BY A PUBLISH *BEFORE* THE TICK, NOT AT ROBOT 0.
//     The old fixture built "the complete new generation" by firing the publish at robot 0 --
//     before any robot had READ its generation. That was only ever a PROXY for "the whole fleet
//     sees it", and the proxy is valid only in a program that re-reads the generation per robot.
//     Against a program that acquires ONCE AT THE TOP OF THE TICK, robot 0's iteration is already
//     *after* the acquire, so a publish there lands in the NEXT tick -- and C(G2) would come back
//     equal to C(G1), the vacuity guard would fire, and this test would report NO-VERDICT (exit 2,
//     not a pass). The definition had to be repaired in the direction of the property actually
//     under test: "the tick observed the new generation from its top".
//
//     THE INTERLEAVING ASSERTION IS UNTOUCHED. C(obs) is still produced by a publish that lands
//     strictly between robot 2 and robot 3 of one tick, and the fixture still refuses to return a
//     verdict unless it can prove that happened. That is the part that could be forged, and it was
//     not.
//
// (3) AND ONE GUARD WAS ADDED, because the fix opened a way to cheat that did not exist before.
//     "C(obs) is a complete old generation" is ALSO what you would see if `publish_command_inputs`
//     silently DROPPED a publish that arrived mid-tick. That would pass the oracle and lose every
//     planning window the planner ever produced. So the fixture now also demands that the very next
//     tick -- with no further publish -- executes G2: the mid-loop publish must have been DEFERRED
//     to the next acquire, NOT DISCARDED. Linearizing is not the same as losing, and only this
//     check tells them apart.
//
// ============================== HOW IT PROVES IT ENTERED THE INTERLEAVING =====================
// The reverted attempt shipped a green test that never entered the gap it claimed to cover. Every
// verdict below is therefore guarded by hard evidence that the interleaving HAPPENED:
//
//   * the seam must fire once for EVERY robot, in index order (we are inside the loop the property
//     is about, and we saw all of it);
//   * the publish must fire EXACTLY ONCE, at robot k, with EXACTLY k robots already judged behind
//     it -- i.e. it provably landed strictly between robot k-1 and robot k;
//   * a repeated tick on the frozen state must reproduce C(G1) bit for bit, and the rewind lever
//     must provably restore S -- otherwise "the same state S" is a fiction and the comparison is
//     meaningless;
//   * C(G1) != C(G2), or the oracle is VACUOUS and proves nothing -- and this is also what proves
//     the publish path WORKS AT ALL, so a no-op publish cannot buy a green run;
//   * the deferred publish must be observable on the NEXT tick, or it was dropped rather than
//     linearized.
//
// If ANY of those fails, this test reports NO-VERDICT and exits non-zero. It never reports PASS on
// a run that missed the window.
//
// ============================== AND THE SAME ORACLE IN REVERSE ================================
// The first fix closed planner->executor and left executor->planner open, on the argument that the
// reverse direction "corrupts the evidence, not the commands". That argument is false twice over,
// and PART TWO of this fixture is the deterministic gate for it:
//
//   * IT IS THE COMMAND PATH. controller_schedule builds the reassignment transaction's
//     RobotSuffixIdentity from the executor's per-robot residual digest. That decides whether the
//     transaction applies; that decides whether the accepted assignment generation moves; that is
//     the branch in next_command whose fall-through is `out[ri] = STOP`.
//   * IT IS A USE-AFTER-FREE. Reading that digest WALKED residual_[r].entries() from the planner
//     thread while MAIN, inside reconcile_executed, ran `residual_[ri] = protected_staged[ri]` --
//     a vector copy-assign that frees the buffer being walked. TSan named the heap block. A
//     SIGSEGV is not a std::exception, and a dead process publishes no commands at all.
//
// The property is the mirror image: THE PLANNER OBSERVES A COMPLETE EXECUTOR STATE FROM ONE
// INSTANT, or a complete state from an earlier instant -- never a half-reconciled one. Part two
// drives a REAL front-action consumption through the REAL bridge and demands that a planner
// reading mid-tick sees the COMPLETE previous state: the queues and the counters cannot disagree
// about what time it is. A ledger read across two instants is exactly how eq2 fails with a
// NEGATIVE residue while not one motion has been lost.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <list>
#include <memory>
#include <string>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)
#include "Plan.h"         // PRISTINE (vendored v3.1.0; single ActionModel.h)
#include "SharedEnv.h"

#include "exec/execution_runtime.h"
#include "integration/framework_bridge_entry.h"

// ---- no-op Logger sink (I/O double; the SUT is the command plane, not the log) ----------------
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

using atlas::ExecutionRuntime;
using atlas::integration::controller_initialize;
using atlas::integration::controller_next_command;
using atlas::integration::controller_plan;
using atlas::integration::controller_process_new_plan;
using atlas::integration::controller_schedule;

namespace {

// One robot per ROW, each with a clear straight run east to its own goal. Independent lanes: no
// robot can certify-block another, so every GO in the baseline is the executor's own decision and
// every STOP that appears later is attributable to the barrier and to nothing else.
constexpr int kAgents = 6;
constexpr int kRows = 6;
constexpr int kCols = 8;
constexpr int kStartCol = 0;
constexpr int kGoalCol = 5;

// The publish lands here: strictly inside the fleet, so a hybrid is possible and a complete
// generation is also possible. 0 or kAgents would make the test unable to tell them apart.
constexpr int kPublishAtRobot = 3;
static_assert(kPublishAtRobot > 0 && kPublishAtRobot < kAgents,
              "the publish must land INSIDE the fleet loop, not at either end of it");

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "command_linearization: FAIL: %s\n", what);
    }
}

// A NO-VERDICT is not a failure of the SUT -- it is a failure of the FIXTURE to enter the
// interleaving it claims to test. It must never be green, and it must never be reported as a race.
[[noreturn]] void no_verdict(const std::string& why) {
    std::fprintf(stderr,
                 "\ncommand_linearization: NO-VERDICT -- the fixture did not enter the "
                 "interleaving it exists to test.\n  %s\n"
                 "This is NOT a pass and NOT a race report. The oracle did not run.\n",
                 why.c_str());
    std::exit(2);
}

const char* name(ExecutionCommand c) { return c == GO ? "GO" : "STOP"; }

std::string vec_str(const std::vector<ExecutionCommand>& v) {
    std::string s = "[";
    for (std::size_t i = 0; i < v.size(); ++i) {
        if (i != 0) s += " ";
        s += name(v[i]);
    }
    return s + "]";
}

// ---- the seam's state: what the fixture asks of the fleet loop, and what it saw ---------------
struct SeamState {
    // request
    int publish_at = -1;          // fire the publish at the TOP of this robot's iteration
    long long publish_gen = 0;    // the value written into accepted_asg_gen_ for EVERY robot

    // REVERSE DIRECTION (part two): capture what a PLANNER acquiring the executor's state MID-TICK
    // would see -- after MAIN has already reconciled the queues and commanded the fleet, and
    // before it has published. This is the instant at which the old code's planner walked
    // residual_ while MAIN was freeing it.
    bool capture_status = false;
    std::shared_ptr<const atlas::ExecStatus> mid_status;
    int status_captured_at = -1;

    // observation
    std::vector<int> visits;                // robot indices, in the order the fleet loop took them
    bool publish_fired = false;
    int publish_fired_at = -1;
    int robots_judged_before_publish = -1;  // how many robots had already read their generation
    ExecutionRuntime* rt = nullptr;         // the bridge's OWN runtime, captured for read-back

    void arm(int at, long long gen) {
        publish_at = at;
        publish_gen = gen;
        visits.clear();
        publish_fired = false;
        publish_fired_at = -1;
        robots_judged_before_publish = -1;
        mid_status.reset();
        status_captured_at = -1;
    }
};

SeamState g_seam;

// THE PLANNER'S WRITE, VERBATIM. framework_bridge_entry.cpp builds exactly this value and hands it
// over through exactly this call, on the planner thread, at the end of every planning window.
// Nothing here is a stand-in. The whole fleet's accepted generations go over in ONE immutable
// value, which is the property the oracle below is about: a snapshot cannot be half-observed.
void planner_publish(ExecutionRuntime& rt, long long generation) {
    auto in = std::make_shared<atlas::CommandInputs>();
    in->snapshot_id = generation;
    in->robot_count = kAgents;
    in->accepted_asg_gen.assign(static_cast<std::size_t>(kAgents), generation);
    rt.publish_command_inputs(std::move(in));
}

// Called by ExecutionRuntime::next_command, once per robot, at the top of the barrier iteration.
void fleet_loop_seam(ExecutionRuntime& rt, int robot) {
    g_seam.rt = &rt;
    g_seam.visits.push_back(robot);

    // PART TWO. THE PLANNER, READING THE EXECUTOR, FROM INSIDE THE EXECUTOR'S TICK. By the time
    // the fleet loop runs, MAIN has already executed reconcile_executed -- it has counted the
    // consumed fronts as completed AND reassigned residual_[r], freeing the old buffer. This is
    // the exact instant at which the planner used to be walking those queues. What it may see is a
    // COMPLETE state; what it may not see is THIS half-done one.
    if (g_seam.capture_status && robot == kPublishAtRobot) {
        g_seam.mid_status = rt.acquire_exec_status();
        g_seam.status_captured_at = robot;
    }

    if (g_seam.publish_at < 0 || robot != g_seam.publish_at) return;

    planner_publish(rt, g_seam.publish_gen);
    g_seam.publish_fired = true;
    g_seam.publish_fired_at = robot;
    // Every robot the loop has already visited read its generation BEFORE this publish. The count
    // is the loop's own witness that the publish landed between two robots and not outside the
    // loop.
    g_seam.robots_judged_before_publish = static_cast<int>(g_seam.visits.size()) - 1;
}

// ---- PART TWO's independent witnesses ---------------------------------------------------------

// THE SUFFIX DIGEST, RE-DERIVED HERE, FROM THE PROTECTED TRUTH. Deliberately a second
// implementation: if the fixture called the runtime's own digest it would be asking the accused to
// certify itself, and a publish that snapshotted the WRONG ROBOT's queue would agree with itself
// perfectly. FNV-1a over the row's MOTION codes (+1), which is the algorithm the transaction's
// identity check is specified in (exec/execution_runtime.h robot_residual_digest).
std::uint64_t independent_digest(const std::vector<Action>& protected_row) {
    std::uint64_t h = 1469598103934665603ull;
    const std::uint64_t prime = 1099511628211ull;
    for (Action a : protected_row) {
        const int code = static_cast<int>(a);
        if (code < 0 || code > 2) continue;   // FW/CR/CCR are the motions; W/NA are not
        h ^= static_cast<std::uint64_t>(code) + 1u;
        h *= prime;
    }
    return h == 0 ? 1u : h;
}

// Field-by-field equality of two executor snapshots. A snapshot is a VALUE; two observations of
// the same publication must be indistinguishable, or something is mutating under a reader.
bool same_status(const atlas::ExecStatus& a, const atlas::ExecStatus& b) {
    return a.snapshot_id == b.snapshot_id && a.robot_count == b.robot_count &&
           a.published_visits == b.published_visits &&
           a.rejected_at_adoption == b.rejected_at_adoption &&
           a.newly_staged == b.newly_staged && a.completed == b.completed &&
           a.superseded_unstarted == b.superseded_unstarted && a.in_queue == b.in_queue &&
           a.order_truncated == b.order_truncated && a.order_stops == b.order_stops &&
           a.cut_sum() == b.cut_sum() && a.retainable_motions == b.retainable_motions &&
           a.barrier_stops == b.barrier_stops && a.residual_digest == b.residual_digest &&
           a.staged_plan_gen == b.staged_plan_gen;
}

std::string status_str(const atlas::ExecStatus& s) {
    return "snapshot=" + std::to_string(s.snapshot_id) +
           " completed=" + std::to_string(s.completed) +
           " in_queue=" + std::to_string(s.in_queue) +
           " newly_staged=" + std::to_string(s.newly_staged) +
           " digest0=" + std::to_string(s.digest_of(0));
}

// One production executor tick, with the seam armed as requested.
std::vector<ExecutionCommand> tick(SharedEnvironment& env, int publish_at, long long publish_gen) {
    g_seam.arm(publish_at, publish_gen);
    std::vector<ExecutionCommand> cmd(static_cast<std::size_t>(kAgents), STOP);
    controller_next_command(&env, /*exec_limit=*/1000, cmd);
    return cmd;
}

// The fleet loop must have been walked in full, once per robot, in index order. If it was not, the
// oracle was never inside the loop whose linearization it is judging.
void require_full_fleet_walk(const char* phase) {
    if (static_cast<int>(g_seam.visits.size()) != kAgents) {
        no_verdict(std::string(phase) + ": the barrier fleet loop visited " +
                   std::to_string(g_seam.visits.size()) + " robots, expected " +
                   std::to_string(kAgents) +
                   ". The tick did not reach the loop (a degraded bridge, a thrown exception, or an "
                   "early return), so nothing was linearized and nothing may be concluded.");
    }
    for (int r = 0; r < kAgents; ++r) {
        if (g_seam.visits[static_cast<std::size_t>(r)] != r) {
            no_verdict(std::string(phase) + ": the fleet loop did not walk robots in index order.");
        }
    }
}

}  // namespace

int main() {
    // ---- state S: a fabricated SharedEnvironment the bridge will actually plan for -------------
    SharedEnvironment env;
    env.num_of_agents = kAgents;
    env.rows = kRows;
    env.cols = kCols;
    env.map.assign(static_cast<std::size_t>(kRows * kCols), 0);
    env.max_counter = 3;
    env.action_time = 250;
    env.min_planner_communication_time = 250;
    env.curr_timestep = 0;
    env.system_timestep = 0;

    env.system_states.clear();
    for (int r = 0; r < kAgents; ++r) {
        // Robot r at (row r, col 0), facing east (orientation 0), at an action boundary.
        env.system_states.push_back(State(r * kCols + kStartCol, 0, 0, env.max_counter));
    }
    env.curr_states = env.system_states;
    env.start_states = env.system_states;

    for (int r = 0; r < kAgents; ++r) {
        Task t(r, std::list<int>{r * kCols + kGoalCol}, /*t_revealed=*/0);
        t.agent_assigned = -1;
        t.idx_next_loc = 0;
        t.t_completed = -1;
        env.task_pool.emplace(r, t);
    }
    env.curr_task_schedule.assign(static_cast<std::size_t>(kAgents), -1);
    env.staged_actions.assign(static_cast<std::size_t>(kAgents), {});
    env.plan_start_time = std::chrono::steady_clock::now();

    atlas::testing::set_command_fleet_seam(&fleet_loop_seam);

    // ---- bring the LITERAL production bridge to state S ----------------------------------------
    controller_initialize(&env, /*preprocess_limit=*/1000);

    std::vector<int> live(static_cast<std::size_t>(kAgents), -1);
    controller_schedule(&env, /*time_limit=*/1000, live);
    for (int r = 0; r < kAgents; ++r) {
        if (live[static_cast<std::size_t>(r)] < 0) {
            no_verdict("controller_schedule left a robot unassigned; with one free errand per row "
                       "there is nothing for the command plane to command.");
        }
    }
    env.curr_task_schedule = live;
    for (int r = 0; r < kAgents; ++r) {
        env.task_pool.at(live[static_cast<std::size_t>(r)]).agent_assigned = r;
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    Plan plan;
    controller_plan(&env, /*time_limit=*/1000, plan);

    std::vector<std::vector<Action>> staged(static_cast<std::size_t>(kAgents));
    std::vector<State> predicted;
    controller_process_new_plan(&env, /*sync_limit=*/1000, plan, staged, predicted);
    // Mirror the writeback into the protected truth, exactly as the framework does. From here the
    // simulation is FROZEN: nothing advances, so a repeated tick is a faithful rewind to S.
    env.staged_actions = staged;
    for (int r = 0; r < kAgents; ++r) {
        if (env.staged_actions[static_cast<std::size_t>(r)].empty()) {
            no_verdict("a robot has an EMPTY staged queue after ingress, so it can only ever be "
                       "STOPped and the barrier has no GO to take away. The oracle would be "
                       "vacuous.");
        }
    }

    // ============================ C(G1): the COMPLETE OLD generation =========================
    const std::vector<ExecutionCommand> c_g1 = tick(env, /*publish_at=*/-1, /*gen=*/0);
    require_full_fleet_walk("C(G1)");
    if (g_seam.rt == nullptr) {
        no_verdict("the seam never ran, so the fixture never reached the fleet loop.");
    }
    ExecutionRuntime& rt = *g_seam.rt;

    bool any_go = false;
    for (ExecutionCommand c : c_g1) {
        if (c == GO) any_go = true;
    }
    if (!any_go) {
        no_verdict("C(G1) is all-STOP: the baseline tick commands no motion at all, so the barrier "
                   "cannot be observed taking one away. The oracle would be vacuous. C(G1)=" +
                   vec_str(c_g1));
    }

    // The generation the staged plans were built against. The barrier releases while
    // accepted <= staged; a NEWER accepted generation is exactly what holds it.
    const long long staged_gen = rt.staged_plan_generation(0);
    for (int r = 1; r < kAgents; ++r) {
        if (rt.staged_plan_generation(r) != staged_gen) {
            no_verdict("ingress stamped different staged-plan generations across the fleet; the "
                       "fixture cannot then speak of one old generation.");
        }
    }
    const long long kOldGen = 0;             // accepted <= staged: the barrier is released
    const long long kNewGen = staged_gen + 1;  // accepted >  staged: the barrier holds

    // ---- the rewind is REAL: a repeated tick on the frozen state reproduces C(G1) --------------
    // The publish here is the rewind LEVER: it re-establishes the OLD generation ahead of the tick.
    // On this first use it must be a faithful no-op (the runtime seeds its slot with the same
    // all-zero snapshot). That is worth pinning on its own: if publishing G1 changed anything, then
    // the "rewind" used below would be MOVING the state, not restoring it, and every comparison
    // that depends on starting from S would be worthless.
    planner_publish(rt, kOldGen);
    const std::vector<ExecutionCommand> c_g1_again = tick(env, /*publish_at=*/-1, /*gen=*/0);
    require_full_fleet_walk("C(G1) repeat");
    if (c_g1_again != c_g1) {
        no_verdict("a repeated tick on the FROZEN state did not reproduce C(G1), so \"the same "
                   "state S\" is a fiction and every comparison below would be meaningless. "
                   "first=" + vec_str(c_g1) + " second=" + vec_str(c_g1_again));
    }

    // ============================ C(G2): the COMPLETE NEW generation =========================
    // Published BEFORE the tick, so the tick observes it from its top however the executor chooses
    // to acquire it. See "(2)" in the header for why this is no longer fired at robot 0: against an
    // executor that acquires once at the top, robot 0's iteration is already PAST the acquire, so
    // that publish would land in the next tick, C(G2) would come back equal to C(G1), and the
    // vacuity guard below would (correctly) refuse a verdict.
    planner_publish(rt, kNewGen);
    const std::vector<ExecutionCommand> c_g2 = tick(env, /*publish_at=*/-1, /*gen=*/0);
    require_full_fleet_walk("C(G2)");

    // THE ORACLE MUST NOT BE VACUOUS. If the two generations command the same thing, then every
    // possible interleaving trivially "linearizes" and this test proves exactly nothing.
    //
    // This is ALSO what stops a NO-OP PUBLISH from buying a green run. If publish_command_inputs
    // did nothing, the barrier would never rise, C(G2) would equal C(G1), and the fixture would
    // stop here -- rather than "proving" linearizability over a channel that carries nothing.
    if (c_g2 == c_g1) {
        no_verdict("C(G1) == C(G2) == " + vec_str(c_g1) +
                   ": the two generations command the same fleet, so a hybrid is unobservable and "
                   "the oracle is VACUOUS. The test proves nothing and refuses to pass. (A publish "
                   "path that silently does nothing shows up HERE.)");
    }
    std::fprintf(stderr, "command_linearization: C(G1) = %s\n", vec_str(c_g1).c_str());
    std::fprintf(stderr, "command_linearization: C(G2) = %s\n", vec_str(c_g2).c_str());

    // ---- rewind to S, and PROVE the rewind lever restored it -----------------------------------
    planner_publish(rt, kOldGen);
    const std::vector<ExecutionCommand> c_rewound = tick(env, /*publish_at=*/-1, /*gen=*/0);
    require_full_fleet_walk("rewind");
    if (c_rewound != c_g1) {
        no_verdict("the rewind lever did not restore state S (got " + vec_str(c_rewound) +
                   ", expected C(G1)=" + vec_str(c_g1) +
                   "), so the interleaved tick below would not start from S.");
    }

    // ============================ THE TEST: the publish lands MID-FLEET ======================
    // The tick BEGINS in G1 -- the rewind above left the published generation there -- and the
    // planner publishes G2 from INSIDE the fleet loop, strictly between robot 2 and robot 3.
    const std::vector<ExecutionCommand> c_obs = tick(env, kPublishAtRobot, kNewGen);
    require_full_fleet_walk("interleaved");

    // ---- THE INTERLEAVING ASSERTION. Without this, a green run means nothing. -------------------
    if (!g_seam.publish_fired) {
        no_verdict("the concurrent publish never fired: the fixture missed the window entirely.");
    }
    if (g_seam.publish_fired_at != kPublishAtRobot ||
        g_seam.robots_judged_before_publish != kPublishAtRobot) {
        no_verdict("the publish did not land strictly between two robots of one tick (fired at " +
                   std::to_string(g_seam.publish_fired_at) + " with " +
                   std::to_string(g_seam.robots_judged_before_publish) +
                   " robots already judged; wanted robot " + std::to_string(kPublishAtRobot) +
                   " with exactly " + std::to_string(kPublishAtRobot) + " judged).");
    }
    std::fprintf(stderr,
                 "command_linearization: INTERLEAVING ENTERED -- generation %lld published between "
                 "robot %d and robot %d of one executor tick; %d robots had already read their "
                 "generation.\n",
                 kNewGen, kPublishAtRobot - 1, kPublishAtRobot,
                 g_seam.robots_judged_before_publish);
    std::fprintf(stderr, "command_linearization: C(obs) = %s\n", vec_str(c_obs).c_str());

    // ---- THE ORACLE ----------------------------------------------------------------------------
    const bool complete_old = (c_obs == c_g1);
    const bool complete_new = (c_obs == c_g2);
    check(complete_old || complete_new,
          "LINEARIZABLE: the published command vector is a COMPLETE old generation or a COMPLETE "
          "new generation -- never a mixture of the two");

    // ---- DEFERRED, NOT DROPPED -----------------------------------------------------------------
    // A tick that answers "complete OLD generation" has TWO possible explanations, and only one of
    // them is a fix:
    //   * the publish was LINEARIZED to the next acquire -- correct; or
    //   * the publish was THROWN AWAY -- which would also produce a complete old generation, would
    //     pass the oracle above, and would silently lose every planning window the planner ever
    //     produced.
    // So the next tick, with NO further publish, must execute G2. This check did not exist before
    // the fix because before the fix it could not fail; it exists now because the fix created the
    // way to cheat.
    if (complete_old) {
        const std::vector<ExecutionCommand> c_next = tick(env, /*publish_at=*/-1, /*gen=*/0);
        require_full_fleet_walk("deferred");
        std::fprintf(stderr, "command_linearization: C(next) = %s\n", vec_str(c_next).c_str());
        check(c_next == c_g2,
              "DEFERRED, NOT DROPPED: the publish that landed mid-tick was withheld from THAT "
              "tick and is executed by the NEXT one. A snapshot that is discarded rather than "
              "linearized would also look like a 'complete old generation' here, and it would "
              "lose every window the planner ever published");
    }

    if (!complete_old && !complete_new) {
        std::fprintf(stderr,
                     "\ncommand_linearization: HYBRID GENERATION OBSERVED. One executor tick "
                     "published commands drawn from TWO generations:\n");
        for (int r = 0; r < kAgents; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const bool from_old = c_obs[ri] == c_g1[ri];
            const bool from_new = c_obs[ri] == c_g2[ri];
            const char* src = (from_old && from_new) ? "either (the generations agree here)"
                              : from_old             ? "G1  (the OLD generation)"
                              : from_new             ? "G2  (the NEW generation)"
                                                     : "NEITHER (torn)";
            std::fprintf(stderr,
                         "    robot %d: commanded %-4s   C(G1)=%-4s  C(G2)=%-4s   <- from %s\n", r,
                         name(c_obs[ri]), name(c_g1[ri]), name(c_g2[ri]), src);
        }
        std::fprintf(stderr,
                     "  The fleet did not agree on which generation it was executing. The executor "
                     "does not acquire the\n  planner's state once at the top of the tick: it "
                     "re-reads it per robot, so a publish that lands mid-loop\n  splits one "
                     "published command vector across two generations. Robots [0,%d) were commanded "
                     "from G1\n  and robots [%d,%d) from G2 -- and in production that split is "
                     "decided by a data race, not by a seam.\n",
                     kPublishAtRobot, kPublishAtRobot, kAgents);
    }

    // ========================================================================================
    // PART TWO: THE REVERSE DIRECTION -- the PLANNER reading the EXECUTOR.
    //
    // The property: the planner observes a COMPLETE executor state from ONE instant. Mid-tick --
    // after MAIN has reconciled the queues (counting completions and FREEING the residual buffers)
    // and before it has published -- a planner may see the COMPLETE PREVIOUS state, and nothing
    // else. It may not see the half-reconciled live one, because:
    //   * the per-robot digest it reads there is the input to the reassignment transaction, whose
    //     application decides whether the ingress barrier turns a GO into a STOP; and
    //   * reading it walked a heap buffer MAIN had already freed.
    // ========================================================================================

    // THE STATE MUST ACTUALLY MOVE, or this oracle is vacuous in the same way the forward one
    // would be if the two generations agreed. So drive a REAL front-action consumption through the
    // REAL reconcile path: drop robot 0's front action from the PROTECTED queue, exactly as
    // Simulator::move does when the action completes. The next tick's reconcile_executed will
    // count it as completed and REASSIGN residual_[0] -- the free that the planner used to be
    // walking.
    if (env.staged_actions[0].empty()) {
        no_verdict("robot 0 has no staged action to consume, so the reverse oracle cannot make the "
                   "executor's state move and would be vacuous.");
    }
    env.staged_actions[0].erase(env.staged_actions[0].begin());

    const std::shared_ptr<const atlas::ExecStatus> s_before = rt.acquire_exec_status();
    if (!s_before) {
        no_verdict("the executor published no status at all: the reverse channel does not exist.");
    }
    // A VALUE copy, taken now. It is the witness for "MAIN cannot mutate a snapshot the planner is
    // holding" -- the property that a raw reference into residual_ did not have.
    const atlas::ExecStatus before_copy = *s_before;

    g_seam.capture_status = true;
    tick(env, /*publish_at=*/-1, /*gen=*/0);
    g_seam.capture_status = false;
    require_full_fleet_walk("reverse");

    if (!g_seam.mid_status || g_seam.status_captured_at != kPublishAtRobot) {
        no_verdict("the reverse seam never captured the executor's state from INSIDE the tick, so "
                   "the fixture never entered the interleaving it exists to test.");
    }
    const atlas::ExecStatus& mid = *g_seam.mid_status;
    const std::shared_ptr<const atlas::ExecStatus> s_after = rt.acquire_exec_status();

    std::fprintf(stderr, "command_linearization: S(before) = %s\n", status_str(before_copy).c_str());
    std::fprintf(stderr, "command_linearization: S(mid)    = %s\n", status_str(mid).c_str());
    std::fprintf(stderr, "command_linearization: S(after)  = %s\n", status_str(*s_after).c_str());

    // ---- NOT VACUOUS: the tick really did move the executor's state -----------------------------
    if (s_after->completed == before_copy.completed ||
        s_after->in_queue == before_copy.in_queue ||
        s_after->digest_of(0) == before_copy.digest_of(0)) {
        no_verdict("the consumed front did not change the executor's state (completed=" +
                   std::to_string(s_after->completed) + " in_queue=" +
                   std::to_string(s_after->in_queue) +
                   "): 'the planner saw the complete previous state' then cannot be told apart from "
                   "'the planner saw the live state', and this oracle would prove nothing.");
    }

    // ---- THE ORACLE, REVERSED -------------------------------------------------------------------
    check(same_status(mid, before_copy),
          "REVERSE LINEARIZABLE: a planner reading the executor from INSIDE the tick -- after "
          "reconcile_executed has counted the completion and freed the old residual buffer -- sees "
          "the COMPLETE PREVIOUS state, never the half-reconciled one. Counters and queues cannot "
          "disagree about what time it is: that disagreement IS an eq2 failure with a negative "
          "residue");

    check(same_status(*s_before, before_copy),
          "IMMUTABLE UNDER THE OWNER: the handle the planner acquired BEFORE the tick is unchanged "
          "AFTER it. MAIN reconciled, freed and reassigned every residual buffer in between. A raw "
          "reference into residual_ -- which is what the planner used to hold -- would have "
          "followed the free");

    check(s_after->snapshot_id == before_copy.snapshot_id + 1 &&
              s_after->completed == before_copy.completed + 1 &&
              s_after->in_queue == before_copy.in_queue - 1,
          "PUBLISHED, NOT DROPPED: exactly one new status per tick, and it carries the completion "
          "(a channel that linearizes by silently discarding would also make the check above pass, "
          "and would starve the planner of every window)");

    check(before_copy.eq1() && before_copy.eq2() && mid.eq1() && mid.eq2() && s_after->eq1() &&
              s_after->eq2() && s_after->eq3(),
          "THE LEDGER CLOSES ON EVERY SNAPSHOT: eq1/eq2/eq3 are identities ACROSS six counters and "
          "one queue walk, and they are only assertable at all because all seven are sampled at "
          "ONE instant, by the thread that owns them");

    // ---- AND IT IS THE RIGHT QUEUE. An INDEPENDENT digest, from the protected truth -------------
    bool digests_agree = true;
    for (int r = 0; r < kAgents; ++r) {
        const std::uint64_t want = independent_digest(env.staged_actions[static_cast<std::size_t>(r)]);
        if (s_after->digest_of(r) != want) {
            digests_agree = false;
            std::fprintf(stderr,
                         "command_linearization: robot %d digest published=%llu expected=%llu\n", r,
                         static_cast<unsigned long long>(s_after->digest_of(r)),
                         static_cast<unsigned long long>(want));
        }
    }
    check(digests_agree,
          "THE SUFFIX IDENTITY IS THE REAL ONE: every per-robot digest the planner would build a "
          "reassignment transaction from equals a digest computed independently, in this fixture, "
          "from the protected staged queues the simulator actually holds");

    // ========================================================================================
    // PART THREE: THE BARRIER SURVIVES A WINDOW THE PLANNER NEVER GOT.
    //
    // The publish was described as "THE ONE COMMAND-PLANE PUBLISH, AND IT IS UNCONDITIONAL", and it
    // was not: it sat at the BOTTOM of controller_plan, and two `return`s above it skipped it --
    // including the LATE WINDOW path, where the scheduler has eaten the shared budget before the
    // planner entry is reached. That path is not hypothetical (late_windows=1 was observed on a
    // 299-cycle maze run), and it is exactly the hazard the comment feared: controller_schedule
    // runs FIRST, has NO deadline guard on its reassignment block, and can apply a transaction --
    // and then the plan bails and the accepted generation carrying the BARRIER is never published.
    // The framework applies the new schedule anyway, and the released robot drains an unstarted
    // queue toward an errand it no longer owns.
    //
    // The guard is a SCOPE guard now, so no exit path can skip it. This proves it, on the exact
    // path that skipped it before -- and it proves the LATE path was really taken, because a test
    // that quietly took the NORMAL path would pass this vacuously.
    // PLANT A SENTINEL IN THE MAILBOX. It could only have come from this fixture, so if it is still
    // there afterwards, controller_plan published NOTHING on the late path -- which is the defect.
    // (The snapshot_id counters cannot serve as the witness here: this fixture's planner_publish
    // stamps the id with a GENERATION number, while the bridge stamps it from its own monotonic
    // counter, so the two publishers do not share an id space. A sentinel is not ambiguous.)
    constexpr long long kSentinel = 777777;
    {
        auto sentinel = std::make_shared<atlas::CommandInputs>();
        sentinel->snapshot_id = kSentinel;
        sentinel->robot_count = kAgents;
        sentinel->accepted_asg_gen.assign(static_cast<std::size_t>(kAgents), kSentinel);
        rt.publish_command_inputs(std::move(sentinel));
    }
    if (rt.acquire_command_inputs()->snapshot_id != kSentinel) {
        no_verdict("the sentinel did not reach the mailbox, so its disappearance below would prove "
                   "nothing.");
    }
    const long long gen_before = rt.last_adopted_generation();

    // Make the window PROVABLY spent: the framework stamps plan_start_time once per window, and
    // planner_deadline_now() resolves the deadline from it. Ten seconds in the past against a
    // 1000 ms budget cannot be anything but expired.
    env.plan_start_time = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    Plan late_plan;
    controller_plan(&env, /*time_limit=*/1000, late_plan);

    // The planner really did bail: it started NO work, so it published NO PlanGeneration, so
    // ingress has nothing new to adopt and the adopted generation cannot move.
    std::vector<std::vector<Action>> late_staged = env.staged_actions;
    std::vector<State> late_predicted;
    controller_process_new_plan(&env, /*sync_limit=*/1000, late_plan, late_staged, late_predicted);
    const long long gen_after = rt.last_adopted_generation();
    if (gen_after != gen_before) {
        no_verdict("the LATE-WINDOW path was not taken: the planner published a new generation "
                   "(adopted " + std::to_string(gen_before) + " -> " + std::to_string(gen_after) +
                   "), so this check would pass on the NORMAL path and prove nothing about the one "
                   "that used to skip the publish.");
    }

    const std::shared_ptr<const atlas::CommandInputs> late_cin = rt.acquire_command_inputs();
    const bool sentinel_gone = late_cin->snapshot_id != kSentinel &&
                               late_cin->accepted_generation(0) != kSentinel;
    std::fprintf(stderr,
                 "command_linearization: LATE WINDOW -- planner bailed (adopted generation still "
                 "%lld); sentinel %lld %s (snapshot now %lld, accepted[0]=%lld)\n",
                 gen_after, kSentinel, sentinel_gone ? "OVERWRITTEN by a real publish" : "STILL THERE",
                 late_cin->snapshot_id, late_cin->accepted_generation(0));
    check(sentinel_gone,
          "THE BARRIER IS PUBLISHED EVEN WHEN THE PLANNER NEVER RAN: a window the planner bails on "
          "(late window / degraded / a throw) still publishes the accepted assignment generations "
          "the SCHEDULER already applied. The barrier is a SAFETY device; withholding it for a "
          "whole window sends two robots to one errand, and the racy predecessor -- which wrote the "
          "generation straight into execution state from controller_schedule -- did NOT have this "
          "hole. Fixing a race by dropping the datum it carried is not a fix");

    std::fprintf(stderr, "command_linearization: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
