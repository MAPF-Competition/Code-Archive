// atlas::integration framework bridge -- the ONLY atlas translation unit that
// includes the protected framework headers (A0_VERTICAL_SLICE nodes I1b + I2). It
// reads plain scalars/vectors out of SharedEnvironment, deep-copies them across the
// snapshot_adapter seam into the immutable Atlas value types, drives the process-local
// ControllerRuntime (schedule + plan) and a bridge-owned ExecutorCore (per-tick
// certification), and converts the results back into the framework's Plan /
// staged_actions / ExecutionCommand outputs.
//
// It NEVER references an incumbent/legacy planner symbol: on any Atlas failure it
// degrades to Atlas wait/STOP, never to the other arm. The file name matches the
// standalone/dependency-scan exemption glob integration/framework_*_entry.cpp.
//
// Concurrency (see CompetitionSystem::simulate): controller_schedule/controller_plan run on the
// PLANNER thread; controller_next_command runs CONCURRENTLY on the MAIN thread, once per tick,
// for the whole of that window (CompetitionSystem.cpp:226 launches the planner, :236 immediately
// drives simulator.move). controller_process_new_plan runs on the MAIN thread AFTER the planner
// thread joins (:195 precedes :218), which is why the plan ingress is not in the window.
//
// THIS COMMENT USED TO END: "The two arms share only the const-after-init map/geometry, so there
// is no data race." THAT SENTENCE WAS FALSE, and it is the root of B3. It was not a harmless
// inaccuracy: it is the licence under which four separate cross-thread writes into live execution
// state were added, one at a time, each looking safe against a header that promised the arms did
// not share anything. ThreadSanitizer, on the real lifelong binary and the registry maze instance,
// caught the planner writing `accepted_asg_gen_` while main read it inside its fleet loop -- and
// the fall-through of that load is `out[ri] = STOP`, a PUBLISHED COMMAND.
//
// The arms share the process-local BridgeState and the ExecutionRuntime / FleetUtilization it
// owns. What is true now, and what the rest of this file must keep true:
//
//   * The PLANNER writes NO execution state. Everything it produces that MAIN reads on the
//     command path travels in ONE immutable, generation-tagged CommandInputs snapshot
//     (runtime/command_inputs.h), published ONCE per window at the END of controller_plan --
//     after the schedule+plan pair, so the Entry::compute gap between scheduler->plan() and
//     planner->plan() is not a publish point and cannot leak a half-window.
//   * MAIN acquires that snapshot EXACTLY ONCE, at the top of controller_next_command, and the
//     WHOLE FLEET is commanded from that one generation for the whole tick.
//   * The PLANNER READS NO EXECUTION STATE EITHER. Everything the executor owns that the planner
//     needs -- the per-robot residual suffix digest the reassignment transaction is built from,
//     the conservation counters, the order's cut ledger, the barrier count -- travels back in ONE
//     immutable ExecStatus snapshot (runtime/exec_status.h), published by MAIN at its quiescent
//     commit points and acquired ONCE per window by the planner. The accessors that used to let
//     the planner walk `residual_` from another thread are PRIVATE now, so this is enforced by the
//     compiler and not by this comment. That direction was NOT telemetry: the digest decides
//     whether a reassignment transaction applies, which decides whether the accepted generation
//     moves, which is the branch above whose fall-through is a STOP -- and the walk itself was a
//     heap use-after-free, because MAIN reassigns those very vectors in reconcile_executed.
//   * Fields written only on the planner thread across windows (the ControllerRuntime, the
//     schedule counters, the accepted-assignment accumulator) are safe WITHOUT a lock only
//     because the framework joins each planner thread before launching the next
//     (CompetitionSystem.cpp:142/171/195 then :226); that join is the happens-before, and it is
//     the one this file is entitled to rely on.
//
// WHAT IS STILL NOT TRUE, stated here rather than discovered again later: print_plan_summary()
// runs on the PLANNER thread and still reads the BRIDGE'S OWN telemetry ledgers, which MAIN writes
// from controller_next_command -- the M0 buckets (b.m0, b.starve_*), the FleetUtilization counters
// (b.fleet), the errand-leg accumulators. Those are bridge-local scalars and counters, not
// execution state, and no published command derives from any of them: reader and writer are both
// prints and accumulators. They corrupt the evidence, not the commands, and they are owned by the
// summary thread-ownership node, not by this one. They are also the reason a TSan run on this
// binary is still LOUD, which is what proves the instrument did not simply go quiet.

// ---- protected framework headers (allowed ONLY in this file) -----------------
#include "SharedEnv.h"   // SharedEnvironment, State, Task, TaskPool
#include "Plan.h"        // Plan
#include "States.h"      // State, Counter, Delay
#include "Tasks.h"       // Task
#include "common.h"      // Action, ExecutionCommand
#include "ProfTimer.h"   // LorrProf::on_process_exit -- the driver _exit(0)s, so this is the
                         // ONLY hook that fires after the last tick (src/driver.cpp:237,241)

// ---- this bridge's framework-free declarations -------------------------------
#include "integration/framework_bridge_entry.h"

// ---- Atlas controller headers (framework-free) -------------------------------
#include "core/action.h"
#include "core/agent_size.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "core/loss_class.h"            // M0: the seven exclusive loss classes
#include "telemetry/m0_line.h"          // M0: the summary LINE, so a test can assert what it says
#include "telemetry/shadow_crosstab.h"  // A-lite: the DEFAULT-OFF decision/observation cross-tab
#include "telemetry/quiesce.h"          // COUNTS the planner in/out; it cannot (and does not) barrier
#include "telemetry/fleet_line.h"       // the liveness line, with INTEGER counts a test can assert
#include "telemetry/sched_line.h"       // the scheduler line, with each build-time skip NAMED
#include "telemetry/starve_line.h"      // ONE fprintf per starvation ledger -- 16 could be spliced
#include "exec/fleet_utilization.h"  // P8: the gate a stopped fleet cannot pass
#include "exec/executor_core.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "runtime/knobs.h"     // S6 four-point knob resolvers + gate env names
#include "runtime/deadline.h"
#include "runtime/rolling_horizon.h"
#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"
#include "telemetry/ledger_closure_audit.h"
#include "telemetry/percentile_digest.h"
#include "telemetry/trace_gate.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <functional>
#include <cstdio>
#include <exception>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace atlas {
namespace integration {
namespace {

// R6: a monotone wall clock in MICROSECONDS for the per-call latency percentiles.
// Microseconds (not the millisecond deadline clock) give the resolution a sub-ms
// executor tick needs. Reads steady_clock directly; it feeds telemetry only and
// never a decision, so it does not disturb the deterministic deadline arithmetic.
long long now_micros() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// Process-local controller state. Built once (call_once) from the first initialize()
// caller; the map is copied into `map` so the GridView the runtime/executor hold stays
// valid for the whole process. Non-owning GridViews point into `map`, which is a member
// of this function-local static and is never reallocated after init.
struct BridgeState {
    std::once_flag init_flag;
    bool initialized = false;
    bool degraded = false;

    int rows = 0;
    int cols = 0;
    int robot_count = 0;
    std::vector<int> map;  // stable storage the GridViews point at

    std::unique_ptr<ControllerRuntime> runtime;  // slow loop: schedule + plan
    // Fast loop: the SINGLE Atlas owner of execution-side queue/cursor state (D3).
    // The bridge keeps its residual in sync with the protected staged_actions (the
    // physical truth the simulator advances) via reconcile_executed at each entry.
    std::unique_ptr<ExecutionRuntime> exec_runtime;

    // Reused per-tick command buffer for controller_next_command.
    std::vector<TickCommand> cmd_buf;

    // P8: FLEET UTILISATION. all_wait_streak_max <= 2 PASSED on every map while
    // fulfill's fleet stood still 80% of every agent-tick -- a streak only trips when
    // NOT ONE robot in the whole fleet moves, so a trickle hides a freeze. This ledger
    // measures what that gate could not: of the ticks a robot HAD an errand, how many
    // it spent MOVING, BLOCKED (work staged, certificate said no -- congestion, and
    // legitimate) or STARVED (empty queue -- the planner gave it nothing, and there is
    // no innocent reading of that).
    std::unique_ptr<FleetUtilization> fleet;
    bool order_on = false;
    bool unsafe_combo = false;
    bool policy_split = false;
    bool guide_all = false;
    bool route_lanes = false;
    bool cheap_price = false;
    int turn_cost = 0;
    int lane_penalty = 0;
    int price_max = 0;
    bool price_shadow = false;
    // S0e telemetry. `proposed` is NOT an effect: a proposal the transaction rejects is planner work
    // spent on nothing, and a proposal the framework rejects is a schedule error. Only `moved` ever
    // changed a task's owner, and only `tasks` ever changed the score.
    long long reassign_tx = 0;
    long long reassign_applied = 0;
    long long reassign_moved = 0;
    std::array<long long, 8> reassign_rejected{};
    bool price_crowd = false;
    bool price_publish = true;
    int reassign_pct = 0;
    bool reassign_pin = false;
    int price_period = 8;
    int window_actions = 4;
    FleetGateBars fleet_bars;

    // M0: the EXCLUSIVE headroom ledger. Every non-productive robot-tick is attributed to
    // exactly one owner, because a waterfall whose buckets overlap can show a 3x
    // opportunity that is really the same 1.5x counted twice -- and then every node it
    // authorises is built against a number that was never there.
    // M0 IS DEFERRED BY ONE TICK, AND RULES.md SECTION 7 IS WHY: "a ... GO-commanded action is not
    // called executed until the NEXT PROTECTED OBSERVATION confirms counter, cell, or orientation
    // progress." So the facts known at tick t are parked here, and tick t+1's protected state is
    // what classifies them. Fleet-sized, allocated once at init, written only on the main thread.
    struct PendingTick {
        PlanDisposition disposition = PlanDisposition::kNoErrand;
        bool queue_empty = true;
        bool stopped_by_order = false;
        ExecShape shape = ExecShape::kQueueEmpty;   // A-lite only
        int cell = -1;
        int orientation = -1;
        int counter = -1;
        std::uint8_t starve_origin = 0;             // captured at t: the runtime overwrites it
        std::uint8_t starve_opportunity = 0;
    };
    std::vector<PendingTick> m0_pending;
    bool m0_have_prev = false;

    M0Ledger m0;
    // THE FINAL SNAPSHOT MUST NOT RACE THE PLANNER. BaseSystem::simulate has NO join after
    // its main loop: on maze it returns with a 301st planner call still running against the
    // 300 it joined, and src/driver.cpp:237 then calls log_process_summary() -- where this
    // bridge emits its end-of-run summary -- while that thread is still inside
    // controller_plan writing to this struct. The framework is protected, so Atlas waits.
    Quiesce quiesce;
    // A-lite. DEFAULT-OFF. Nothing below is read by any decision.
    bool shadow_on = false;
    ShadowCrossTab shadow;
    bool shadow_have_prev = false;
    // Which summary is being printed. The ledger block is emitted on a heartbeat AND once at
    // process exit; a reader that cannot tell them apart files a mid-run snapshot as an episode
    // total, which is what every evidence row in this repository did. Set once, at exit.
    bool m0_final = false;
    // WHY the starved robots were starved. M0 books an empty queue whose planner DID produce a
    // motion as STARVED and hands the bill to PUBLICATION -- and starved is the largest loss class
    // on three of six maps. But three different owners hide under that one name, and the biggest
    // suspect is the ORDER'S OWN CUT, which destroys 19-41% of every motion published. These
    // buckets must sum to m0's starved count exactly (eq4).
    long long starve_origin[static_cast<std::size_t>(StarveOrigin::kCount)] = {0};
    long long starve_opportunity[static_cast<std::size_t>(StarveOpportunity::kCount)] = {0};
    bool starve_probe_on = false;
    bool multistep_claim = false;   // P4c: the PIBT rollout carries its cell claims
    bool errand_prio = false;       // P4d: the errand age fills the dead priority field
    bool dead_end_bump = false;     // P4e: +10 while corking a dead end
    bool supply_only = false;       // the route loop refreshes nobody
    bool fill_only = false;         // the greedy sees only what the publisher can publish
    int route_price = 0;            // the PER-ROBOT priced route (the reference's mechanism)
    int price_gate_bar = 0;         // latch the field price open at this measured starved %
    bool price_from_routes = false; // the field price reduces over FULL routes, not staged motions
    bool route_price_gs = false;    // the route price is a LIVE Gauss-Seidel flow, not a snapshot
    int starvation_bar = 8;         // P4d: yields before jumping the queue past all seniority

    // ---- THE COMMAND-PLANE SNAPSHOT: the planner's side of it (B3) -----------------------
    // PLANNER-OWNED, and safe without a lock only because the framework joins each planner
    // thread before launching the next. Nothing here is read by MAIN; MAIN reads the immutable
    // CommandInputs these are folded into, once per window, at the end of controller_plan.
    //
    // The accepted-assignment generation is an ACCUMULATOR, not a per-window delta: a robot
    // reassigned in window 5 stays barriered until a plan built against generation 5 reaches it,
    // which may be several windows later. So the planner keeps the whole fleet vector and
    // publishes it whole -- the unit of publication is THE FLEET x THE GENERATION, because that
    // is the unit the reassignment transaction and the ingress barrier both reason about.
    std::vector<long long> asg_accepted;
    long long cmd_snapshot_id = 0;   // one per publish; lets a reader NAME the generation it ran

    // M0 ROUTE EFFICIENCY -- the term the seven TIME classes are structurally blind to.
    // A robot sprinting down a path twice as long as it needs to be is 100% "productive"
    // and 50% wasted, and no share of agent-ticks can see that. So: the planner records the
    // SHORTEST distance to each robot's errand, MAIN counts the forwards actually spent, and
    // when the errand changes the pair is banked. sum(forwards) / sum(shortest) is the DETOUR
    // FACTOR, and closing it multiplies throughput directly.
    //
    // MAIN-OWNED, ALL SIX (B3). The planner used to increment nothing here but it DID reset
    // eff_forwards[ri] and, worse, reallocate the whole vector with .assign(n, 0) -- while MAIN
    // was doing ++eff_forwards[ri] into it. A use-after-free, and underneath it a plain
    // correctness bug: a forward MAIN executed on the OLD leg but booked after the planner's
    // unsynchronised zero was credited against the NEW leg's shortest distance, so the detour
    // factor measured a quantity no leg ever had. Now the planner's reset travels in the snapshot
    // as a REQUEST (CommandInputs::errand_cell / errand_shortest) and MAIN applies it itself, at
    // the top of a tick -- between two increments, never in the middle of one.
    std::vector<int> eff_errand;      // the errand each robot was chasing when we last looked
    std::vector<int> eff_shortest;    // ... and the shortest distance to it, at handover
    std::vector<long long> eff_forwards;   // forwards it has spent on THAT errand
    long long eff_sum_shortest = 0;   // banked, over completed errand legs
    long long eff_sum_forwards = 0;
    long long eff_legs = 0;

    // R1 SchedulePatch headline telemetry (recovery §6.2). Cumulative, bridge-local
    // (the formal C2 conservation ledger folds these in at R6); a std::atexit prints
    // one summary line, so the counters are always available with zero per-tick noise.
    // Written only on the planner thread inside controller_schedule; read at exit
    // after the planner thread has joined (CompetitionSystem::simulate joins before
    // returning), so no lock is needed.
    // ONE struct, not six scalars: `skipped_build` used to be its own counter, incremented
    // from patch.skips().size(), and it therefore said only HOW MANY free robots the builder
    // dropped -- never WHICH of the four failures dropped them. SchedCounters derives
    // skipped_build() from its four named parts, so the sum cannot drift from them, and it
    // carries the assignment-ledger latch (§6.4 eq4). See telemetry/sched_line.h.
    SchedCounters sched;
    long long exec_cycles = 0;           // ExecutionRuntime adoptions (D3 ledger headline)
    // R3 (finding 4): adoptions rejected because the RECEIVED framework Plan's rows
    // did not match the pending generation's public-plan claim. MUST stay 0 on a
    // correct run; any increment is an identity alarm (always printed).
    long long identity_rejects = 0;
    // S5 (finding 1): the resolved executor-stall release threshold (ticks).
    int stall_release_ticks = 0;

    // R2 planner-deadline + route-supply headline telemetry (recovery §6.1). All
    // bridge-local, cumulative, written only on the planner thread inside
    // controller_plan; a bounded [ATLAS:PLAN] line is emitted (first cycle, a
    // heartbeat, and ALWAYS if busy_after_deadline fires -- a correctness alarm).
    long long plan_cycles = 0;
    long long busy_after_deadline = 0;   // real work CROSSED the hard deadline (MUST be 0)
    // Planning windows already spent (by the SHARED-window scheduler entry) before
    // this entry began: the fail-closed guard started NO work. A diagnostic, not
    // the busy gate -- it measures scheduler pressure on heavy maps, not overrun.
    long long late_windows = 0;
    long long plan_latency_ms_max = 0;   // worst observed planner-call wall latency

    // THE SHARED ONE-SECOND WINDOW, AND HOW MUCH OF IT WE ACTUALLY SPEND.
    //
    // Only the PLANNER was ever timed. The SCHEDULER runs in the SAME window, against the SAME
    // plan_start_time stamp, and takes up to half of it -- and it was never measured. So the true
    // utilisation of the budget was unknown: busy_after_deadline=0 proves only that we did not
    // OVERRUN, which is exactly what a planner that uses 0.1% of its second also proves.
    //
    // Without this, "we have spare time" and "we spent the time on something useful" cannot be
    // told apart -- and neither can "the planner is deep enough" from "the planner had no room to
    // go deeper".
    long long budget_ms = 0;             // what the framework granted for the window
    long long sched_us_max = 0;
    long long sched_us_sum = 0;
    long long sched_calls = 0;
    long long sched_us_this_window = 0;  // paired with the planner call that follows it
    long long plan_us_sum = 0;
    long long window_us_max = 0;         // scheduler + planner, in ONE window
    long long window_us_sum = 0;
    long long window_count = 0;
    long long exec_us_max = 0;           // per-tick executor cost
    long long exec_us_sum = 0;
    long long exec_ticks = 0;
    // WHAT DEPTH ACTUALLY RAN. A banner that says atlas_horizon=12 while every window resolves to 4
    // is the exact shape of a null that is really a no-op, and this campaign has now measured one.
    long long depth_sum = 0;
    long long depth_max = 0;
    long long empty_permille_sum = 0;
    int last_tier = -1;                  // deadline tier the last plan() reached (0/1)
    long long cand_evaluated = 0;        // candidate robot-task pairs exact-routed (cumulative)
    long long astar_expansions = 0;      // total A* expansions (cumulative)
    long long cache_hits = 0;            // route-cache hits (cumulative)
    long long cache_misses = 0;          // route-cache misses == real searches (cumulative)

    // R4 rolling-horizon policy + headline telemetry (recovery §4.7/§7-R4). The policy
    // is resolved ONCE at init from the per-map default hook (default_horizon_policy);
    // the adaptive-drain ramp is DEFAULT-OFF. The counters are bridge-local, cumulative,
    // written only on the planner thread inside controller_plan.
    HorizonPolicy horizon;               // per-map default; adaptive default-OFF
    long long horizon_cycles = 0;        // plan cycles that computed prefixes
    long long horizon_robots = 0;        // cumulative robots given a >=1-action prefix
    long long horizon_depth_sum = 0;     // cumulative advertised prefix motions (avg = /robots)
    int horizon_last = 0;                // the depth the last cycle requested

    // R5 joint-liveness repair (recovery §4.8 deliverable 5 / §6.3). `repair_on` is the
    // per-map enable decided at init; the counters are cumulative over the run and
    // all_wait_streak_max is the R5 EXIT metric (the longest run of consecutive planning
    // windows that were all-wait WHILE reachable work existed -- must stay small, never a
    // persistent fixed point). Written only on the planner thread inside controller_plan.
    bool repair_on = false;
    int obstacle_permille = 0;
    long long repair_exact_inv = 0;      // exact searches entered (greedy dead-ended)
    long long repair_repaired = 0;       // components broken by the bounded exact search
    long long repair_unresolved = 0;     // components the deadline/budget could not repair
    long long repair_inheritance = 0;    // a blocker inherited priority and moved to clear
    long long all_wait_streak_max = 0;   // R5 exit: max consecutive all-wait-with-work windows
    // R5 GLOBAL REROUTE engagement (recovery §4.8 D5). Cumulative: how many persistently
    // blocked robots were routed around the jam and how many got a real alternate prefix.
    // Nonzero here is the direct evidence the reroute broke the persistent all-W collapse.
    // P6: the JOINT LAYER was a black box. The fleet-level symptom (79% of agent-ticks
    // in W, and only ~1,000 of 2,500 robots given any motion in a window) can be caused
    // by PIBT never proposing a motion, or by the certificate vetoing what it proposed,
    // or by moveCheck demoting a forward whose lane-mate is not itself moving. Those are
    // three different bugs with three different fixes, and nothing in the log told them
    // apart. These counters do.
    long long pibt_pushes = 0;
    long long pibt_push_failures = 0;
    long long pibt_nodes = 0;
    long long pibt_max_depth = 0;
    long long pibt_certified_motions = 0;
    long long pibt_demoted = 0;
    long long pibt_budget_hits = 0;
    long long pibt_deadline_hits = 0;
    // Rotations, split by OWNER (see PibtTelemetry): geometry / route shape / contention.
    long long rot_geometry = 0;
    long long rot_shape = 0;
    long long rot_contention = 0;
    long long pibt_moved = 0;
    long long pibt_held_no_errand = 0;
    long long pibt_held_at_errand = 0;
    long long pibt_held_contended = 0;
    long long pibt_held_no_better = 0;
    // W0: the counterfactual owner of every contended hold, summed over the run. Recoverable vs
    // structural vs unknown; see telemetry/contended_ledger.h. Folded on the planner thread.
    ContendLedger pibt_contend;
    long long pibt_fallback = 0;
    long long pibt_guide = 0;
    long long pibt_fb_no_route = 0;
    long long pibt_fb_budget = 0;
    long long reroute_attempts = 0;
    long long reroutes_engaged = 0;

    // R6 TELEMETRY CLOSURE (recovery §7-R6). All bridge-local; no lock is needed
    // because each field has a single writer thread (see the concurrency note at
    // the top of this file):
    //   * plan_latency_us  -- written ONLY on the planner thread (controller_plan);
    //   * exec_latency_us  -- written ONLY on the main thread (controller_next_command);
    //   * closure_audit / perf_cycles -- written ONLY on the main thread
    //     (controller_process_new_plan, which runs AFTER the planner thread joins,
    //     so it may also READ the planner-written plan_latency_us / busy counters
    //     with a happens-before from the join).
    // The digests are bounded, O(1)-memory streaming percentile histograms (no
    // unbounded per-call sample vector). The trace gate is resolved ONCE at init.
    telemetry::LatencyDigest plan_latency_us;   // controller_plan wall-time (p50/p95/p99)
    telemetry::LatencyDigest exec_latency_us;   // controller_next_command wall-time
    telemetry::LedgerClosureAudit closure_audit;  // run-end eq1/eq2 closure (§6.4)
    // R6 (recovery §6.4 finding-6 / R6 deliverable "published==independent"): latch whether
    // the INDEPENDENT published-visit witness ever diverged from the self-derived ledger,
    // so the run-end closure summary reports the external witness, not just eq1/eq2.
    bool ind_ok_all = true;  // main-thread; false if published() != published_visits() ever
    telemetry::TraceGate trace_gate;            // DEFAULT-OFF sampled detailed trace
    long long perf_cycles = 0;                  // process_new_plan cycles (PERF cadence)
};

BridgeState& bridge() {
    static BridgeState state;
    return state;
}

// Framework State -> plain RobotObservation (the snapshot_adapter seam input).
RobotObservation obs_from_state(const State& s) {
    RobotObservation o;
    o.cell = s.location;
    o.orientation = s.orientation;
    o.current_action = static_cast<int>(s.current_action);  // Action code 0..4
    o.counter_count = s.counter.count;
    o.counter_max = s.counter.maxCount;
    o.delay_min = s.delay.minDelay;
    o.delay_max = s.delay.maxDelay;
    o.in_delay = s.delay.inDelay;
    return o;
}

// The forward-move target cell for (loc, orientation), honouring row-boundary wrap
// (east from the last column / west from the first column are illegal). Returns -1 for
// an off-grid or wrapping move. Mirrors atlas::orientation forward_legal/forward_delta.
int forward_target(int loc, int orientation, int rows, int cols) {
    if (cols <= 0) return -1;
    const int row = loc / cols;
    const int col = loc % cols;
    switch (orientation) {
        case 0: return (col + 1 < cols) ? loc + 1 : -1;      // east
        case 1: return (row + 1 < rows) ? loc + cols : -1;   // south
        case 2: return (col - 1 >= 0) ? loc - 1 : -1;        // west
        case 3: return (row - 1 >= 0) ? loc - cols : -1;     // north
        default: return -1;
    }
}

// Optimistic predicted next planning-start state: advance the actual state by
// completing every motion in the newly staged queue (EXECUTOR 5.4 optimistic
// no-future-delay assumption). A blocked motion that does not actually complete leaves
// the residual non-empty next cycle, so this optimism never causes a re-stage of a
// wrong action -- it is self-correcting.
State predict_after_queue(const SharedEnvironment* env, int r,
                          const std::vector<Action>& staged) {
    State p = env->system_states[static_cast<std::size_t>(r)];
    int loc = p.location;
    int ori = p.orientation;
    for (Action a : staged) {
        if (a == Action::FW) {
            const int nloc = forward_target(loc, ori, env->rows, env->cols);
            if (nloc >= 0 && nloc < static_cast<int>(env->map.size()) &&
                env->map[static_cast<std::size_t>(nloc)] != 1) {
                loc = nloc;  // optimistic completion into a free cell
            }
        } else if (a == Action::CR) {
            ori = (ori + 1) % 4;
        } else if (a == Action::CCR) {
            ori = (ori + 3) % 4;
        }
        // W / NA: no spatial effect
    }
    p.location = loc;
    p.orientation = ori;
    p.current_action = Action::NA;
    p.counter = Counter(std::max(1, env->max_counter));  // at a boundary (count 0)
    p.timestep = env->system_timestep;
    return p;
}

// Deep-copy the framework SharedEnvironment into an immutable EpisodeSnapshot through
// the snapshot_adapter seam. `actual` <- system_states, `planning_start` <- curr_states
// (executor-predicted). Throws (via build_snapshot / a size guard) on an inconsistent
// shape; the caller catches and degrades.
EpisodeSnapshot build_snapshot_from_env(const SharedEnvironment* env) {
    const int n = env->num_of_agents;
    if (static_cast<int>(env->system_states.size()) < n ||
        static_cast<int>(env->curr_states.size()) < n) {
        throw std::runtime_error("atlas bridge: state vectors smaller than agent count");
    }

    SnapshotInputs in;
    in.rows = env->rows;
    in.cols = env->cols;
    in.map = env->map;
    in.simulation_tick = env->system_timestep;
    in.action_duration = std::max(1, env->max_counter);  // d
    in.actual.reserve(static_cast<std::size_t>(n));
    in.planning_start.reserve(static_cast<std::size_t>(n));
    for (int r = 0; r < n; ++r) {
        in.actual.push_back(obs_from_state(env->system_states[static_cast<std::size_t>(r)]));
        in.planning_start.push_back(
            obs_from_state(env->curr_states[static_cast<std::size_t>(r)]));
    }

    // Revealed tasks: every task in the pool with a well-formed errand chain.
    in.tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool) {
        const Task& t = kv.second;
        const int nloc = static_cast<int>(t.locations.size());
        if (t.locations.empty()) continue;  // corrupt / unrevealed shape: skip
        if (t.idx_next_loc < 0 || t.idx_next_loc > nloc) {
            continue;  // out-of-range errand cursor: skip rather than throw
        }
        // A FINISHED task (cursor past the last errand, or a completion stamp) is
        // not assignable. The protected TaskManager normally drops it from the pool
        // on completion, but the async planning window can still observe one whose
        // completion landed after this snapshot was taken; presenting it to the
        // scheduler would make Atlas re-propose a finished task and lean on the
        // framework to reject it (forbidden by SCHEDULER.md 2). Filter it here so
        // the owning robot reads as free and the task never re-enters the ledger.
        if (t.idx_next_loc >= nloc || t.t_completed >= 0) {
            continue;
        }
        TaskObservation to;
        to.task_id = t.task_id;
        to.reveal_tick = t.t_revealed;
        to.assigned_robot = t.agent_assigned;
        to.next_errand_index = t.idx_next_loc;
        to.ordered_locations = t.locations;
        in.tasks.push_back(std::move(to));
    }

    // Accepted assignment (the framework's current locks). Keep only ids still present
    // in the pool so a just-finished task cannot dangle into the ownership ledger.
    in.accepted_assignments.assign(static_cast<std::size_t>(n), -1);
    for (int r = 0; r < n && r < static_cast<int>(env->curr_task_schedule.size()); ++r) {
        const int tid = env->curr_task_schedule[static_cast<std::size_t>(r)];
        if (tid < 0) continue;
        const auto it = env->task_pool.find(tid);
        // Keep the lock only for a task still present AND not finished, so a
        // just-completed task cannot dangle into the ownership ledger as a lock.
        // is_finished() is inlined from data members because the framework Task
        // method is non-const and `env` is const here.
        if (it != env->task_pool.end() &&
            it->second.idx_next_loc <
                static_cast<int>(it->second.locations.size()) &&
            it->second.t_completed < 0) {
            in.accepted_assignments[static_cast<std::size_t>(r)] = tid;
        }
    }

    // Residual staged-queue fronts (FW/CR/CCR/W -> code; empty or NA -> -1).
    in.staged_head_actions.assign(static_cast<std::size_t>(n), -1);
    for (int r = 0; r < n && r < static_cast<int>(env->staged_actions.size()); ++r) {
        const std::vector<Action>& q = env->staged_actions[static_cast<std::size_t>(r)];
        if (!q.empty()) {
            const int code = static_cast<int>(q.front());
            if (code >= 0 && code <= 3) {  // FW/CR/CCR/W; NA(4) -> leave -1
                in.staged_head_actions[static_cast<std::size_t>(r)] = code;
            }
        }
    }

    return build_snapshot(in);
}

// One framework Action -> an Atlas StagedEntry, or std::nullopt for NA (never a queue
// entry). W becomes a staged wait; FW/CR/CCR a staged motion.
bool push_staged_entry(std::vector<StagedEntry>& out, Action a) {
    if (a == Action::FW || a == Action::CR || a == Action::CCR) {
        out.push_back(StagedEntry::motion(from_int(static_cast<int>(a))));
        return true;
    }
    if (a == Action::W) {
        out.push_back(StagedEntry::wait());
        return true;
    }
    return false;  // NA: skip
}

// Build the planning deadline for THIS planning call (recovery §2.5/§4.5). It is
// anchored at the framework's planner-thread start (env->plan_start_time, a
// steady_clock time point) with the framework-supplied `time_limit` as the budget, so
// the scheduler and planner -- called in sequence on the planner thread with the SAME
// nominal time_limit (Entry::compute) -- share ONE absolute deadline and the planner
// sees the time the scheduler already consumed.
//
// R2 finding 5 (REAL time_limit): the budget is the `time_limit` ARG the framework
// passes to controller_schedule / controller_plan, NOT env->min_planner_communication_time.
// The two differ: the framework grants the INITIAL planning call a larger
// initial_plan_time_limit and later calls min_comm_time; min_planner_communication_time
// is only the advertised minimum, so using it gave the initial call the wrong (too
// small) budget. `time_limit` is in milliseconds (Entry::compute contract).
//
// Fail-CLOSED: a genuinely absent/degenerate budget (<= 1) clamps to a conservative
// bounded window -- NEVER unlimited -- so the deadline always caps work; a construction
// error also stays bounded. The injected clock is steady_clock (same epoch as
// plan_start_time), so the tick arithmetic is consistent.
// THE SHAPE OF THE WINDOW, resolved ONCE and cached, so every Deadline in a run is partitioned the
// same way and the banner can name the shape the binary actually RESOLVED -- not the one we asked
// for. Garbage, a wrong arity, or a non-positive weight all fall back to the shipped shape rather
// than throwing: a malformed knob must degrade to the default, never to an unbounded window.
PhaseWeights resolved_phase_weights() {
    static const PhaseWeights w = [] {
        const char* raw = std::getenv(kPhaseWeightsGateEnv);
        if (raw == nullptr || *raw == '\0') return PhaseWeights::defaults();
        long long v[5] = {0, 0, 0, 0, 0};
        int n = 0;
        const char* p = raw;
        while (n < 5 && *p != '\0') {
            char* end = nullptr;
            const long long x = std::strtoll(p, &end, 10);
            if (end == p || x <= 0 || x > 1000) return PhaseWeights::defaults();
            v[n++] = x;
            p = end;
            if (*p == ',') ++p;
            else if (*p != '\0') return PhaseWeights::defaults();
        }
        if (n != 5 || *p != '\0') return PhaseWeights::defaults();
        return PhaseWeights::of(v[0], v[1], v[2], v[3], v[4]);
    }();
    return w;
}

// ONE DOOR. Every Deadline this bridge builds goes through here, and it ALWAYS carries the
// resolved shape. The alternative -- calling Deadline::create directly and remembering to pass the
// weights -- was tried, and the second call site forgot: LORR_ATLAS_PHASES reached the binary,
// printed itself in the banner, and changed nothing, because the deadline the planner actually
// reads was built without it. A knob that can be half-wired will eventually be half-wired.
Deadline make_deadline(long long start, long long budget, long long margin) {
    return Deadline::create(start, budget, margin, default_steady_clock(),
                            resolved_phase_weights());
}

Deadline plan_deadline(const SharedEnvironment* env, int time_limit) {
    constexpr long long kFallbackBudgetMs = 100;  // bounded, never unlimited
    long long budget = static_cast<long long>(time_limit);
    if (budget <= 1) budget = kFallbackBudgetMs;   // absent/degenerate -> fail closed
    const long long start_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            env->plan_start_time.time_since_epoch())
            .count();
    const long long margin = std::max<long long>(1, budget / 20);  // 5% for handoff
    try {
        return make_deadline(start_ms, budget, margin);
    } catch (const std::exception&) {
        // Even construction failure stays bounded: a fixed small budget from now.
        return make_deadline(steady_clock_millis(), kFallbackBudgetMs, 5);
    }
}

// The PLANNER's deadline, RE-ANCHORED at its own entry (P3). The framework stamps
// plan_start_time ONCE per window and runs the SCHEDULER entry and then this entry
// against that one stamp. Anchoring the planner's TIER PARTITION at the window start
// therefore charged the scheduler's time against the planner's OPTIONAL tiers: on
// fulfill-2500 the scheduler's share consumed the whole RefreshHeads slice, so the
// planner refreshed ZERO heads and the fleet waited every window.
//
// Re-anchoring at `now` with the budget that ACTUALLY REMAINS to the same hard
// deadline keeps the hard limit identical (never later than the framework's) while
// giving the planner a tier partition over the time it really owns. Fail-closed: a
// window with nothing left returns an already-expired deadline, and the caller's
// entry guard turns that into a late_window with zero work started.
Deadline planner_deadline_now(const SharedEnvironment* env, int time_limit) {
    const Deadline window = plan_deadline(env, time_limit);
    const long long hard = window.hard_deadline_tick();
    const long long now = steady_clock_millis();
    const long long remaining = hard - now;
    if (remaining <= 2) {
        return window;  // already spent: expired(), and the entry guard fails closed
    }
    const long long margin = std::max<long long>(1, remaining / 20);  // same 5% shape
    try {
        // THIS is the deadline the planner actually reads -- every may_start(Tier::RefreshHeads)
        // in the route loops is answered by THIS object, not by the window one above. It was built
        // without the resolved weights, so LORR_ATLAS_PHASES reached the binary, printed itself in
        // the banner, and changed NOTHING: served_pct 3.51% -> 3.50% on orz with the shape set to
        // 1,8,1,1,1. The FOURTH no-op knob in this campaign -- and the fourth time what caught it
        // was asserting the QUANTITY THE MECHANISM MOVES rather than the knob's arrival.
        return make_deadline(now, remaining, margin);
    } catch (const std::exception&) {
        return window;  // any construction failure keeps the conservative window
    }
}

// Per-robot RobotState vector from the framework's ACTUAL (system) states -- the
// physics mirror the ExecutionRuntime reconciles and certifies against.
std::vector<RobotState> states_from_env(const SharedEnvironment* env, int n) {
    std::vector<RobotState> out;
    out.reserve(static_cast<std::size_t>(n));
    for (int r = 0; r < n; ++r) {
        const State& s = env->system_states[static_cast<std::size_t>(r)];
        out.emplace_back(r, s.location, s.orientation,
                         from_int(static_cast<int>(s.current_action)), s.counter.count,
                         s.counter.maxCount, s.delay.minDelay, s.delay.maxDelay,
                         s.delay.inDelay, env->system_timestep);
    }
    return out;
}

// The Atlas StagedQueue view of the protected staged actions (the physical truth the
// simulator advances). This is what the ExecutionRuntime reconciles its residual to.
std::vector<StagedQueue> staged_from_protected(
    const std::vector<std::vector<Action>>& staged, int n) {
    std::vector<StagedQueue> out;
    out.reserve(static_cast<std::size_t>(n));
    for (int r = 0; r < n; ++r) {
        std::vector<StagedEntry> ents;
        if (r < static_cast<int>(staged.size())) {
            const std::vector<Action>& q = staged[static_cast<std::size_t>(r)];
            ents.reserve(q.size());
            for (Action a : q) push_staged_entry(ents, a);
        }
        out.emplace_back(std::move(ents));
    }
    return out;
}

}  // namespace

// -----------------------------------------------------------------------------
// Defined below, next to the ledgers they print. Declared here because the FINAL summary is
// registered at init -- the one moment we are certain to reach exactly once.
//
// N2 -- ONE RECORD, ONE OWNER. There are now TWO summaries, because there are two owners:
//
//   print_exec_summary   MAIN's. Every counter on every record it prints is written by MAIN inside
//                        controller_next_command: b.m0, b.starve_origin[], b.starve_opportunity[],
//                        b.fleet, b.exec_us_*, b.eff_*, and the executor's own ExecStatus. It is
//                        called FROM MAIN, on MAIN's TICK cadence, and from the exit hook.
//   print_plan_summary   the PLANNER's. It prints planner counters and NOTHING ELSE. It no longer
//                        acquires an ExecStatus, no longer reads b.m0/b.fleet/b.exec_*/b.eff_*,
//                        and therefore no longer has a reverse-direction telemetry channel to race
//                        on. The channel is not synchronised -- it is GONE. It is called ONLY from
//                        controller_plan, on the planner thread. The exit hook (MAIN) does not call
//                        it: main cannot read these counters without a join it does not have, and
//                        the planner's FINAL record therefore belongs to a node that can produce one
//                        (R2). See register_final_summary.
//
// The split is not tidiness. ~50 TSan reports per run were the planner thread reading counters MAIN
// mutates every tick, and their measured product is 25 committed evidence logs whose conservation
// identities do not close -- eq2=0 x3, eq5=0 x21 with a NEGATIVE residue (fewer starved ticks than
// the buckets that explain them, with nothing lost), and two [ATLAS:M0] lines where sum(_n) != ticks
// while the SAME LINE printed exclusive=1. exclusive() is evaluated inside the ledger at ONE
// instant, so it is blind to a torn READ of a perfectly consistent ledger. The owner reading its own
// counters is the only thing that closes those identities, and it needs no lock to do it.
void print_exec_summary(const BridgeState& b);
void print_plan_summary(const BridgeState& b);
void print_sched_summary(const BridgeState& b);

// THE LAST HEARTBEAT IS NOT THE END OF THE RUN, AND THE EVIDENCE FILED IT AS ONE.
//
// print_plan_summary fires on `(plan_cycles % 32) == 0`. A 3000-tick episode is 300 planning
// windows, so its LAST snapshot is taken at window 288 -- and the final ~12 windows are never
// reported. Measured on the committed six-map evidence (evidence/m0cut_v2/): `[ATLAS:M0] ticks`
// divided by the fleet is 2870 on ALL SIX MAPS, 130 robot-ticks per robot short of the episode,
// identically from a 40-robot maze to a 3600-robot orz -- because the cadence counts WINDOWS, not
// wall time. Nothing is lost inside the binary; the counters run on to 3000. They are simply never
// printed again, and `sweep.sh` greps the last line. Every M0 share in that evidence therefore
// describes 95.67% of the fleet-episode, and nothing said so. M0Ledger::exclusive() cannot catch
// it: it checks that the buckets sum to the number of add() calls, never that the add() calls are
// the episode.
//
// The driver terminates with POSIX _exit(0) (src/driver.cpp:241), which skips std::atexit and
// every static destructor, so there is exactly one place left to stand: the
// LorrProf::log_process_summary() call immediately before it (:237), after saveResults() has
// written the run JSON. Nothing here is on a hot path and nothing here changes a published action.
//
// AND simulate() HAS **NOT** JOINED THE PLANNER THREAD, WHICH IS WHY THIS HOOK PRINTS ONLY MAIN'S
// COUNTERS. An earlier version of this comment said it had. That was an assertion nobody checked and
// it is false: BaseSystem::simulate has no join after its loop, launches a planner thread on its
// last iteration, and RETURNS with that thread running. The hook therefore stands next to a live
// planner, and the ONLY records it may print are the ones whose every counter MAIN wrote.
void register_final_summary() {
    LorrProf::on_process_exit([] {
        BridgeState& b = bridge();

        // ==================== MAIN'S FINAL RECORD. NO JOIN. NO SNAPSHOT. ======================
        // THE EXIT HOOK RUNS ON MAIN (src/driver.cpp:237, immediately before _exit(0)), AND MAIN
        // OWNS EVERY COUNTER print_exec_summary PRINTS. So it is emitted HERE -- BEFORE the quiesce
        // wait, deliberately, and the placement is the assertion:
        //
        //   * it needs no happens-before edge, because there is no other writer. The planner does
        //     not touch b.m0, b.starve_*, b.fleet, b.exec_us_*, b.eff_* or the ExecutionRuntime's
        //     ledger. If that ever stops being true, this line becomes a race and TSan will say so
        //     on the real lifelong binary -- which is a far better alarm than a comment.
        //   * a planner that will NOT quiesce inside the budget therefore costs us nothing. The
        //     old code emitted every ledger from print_plan_summary, so a hung planner took the M0
        //     ledger, the conservation ledger and the fleet gate down with it. It cannot now.
        //
        // AND THIS IS THE LINE THAT KILLS THE 95.67%. b.m0.expect() is stamped from the simulator's
        // own clock on MAIN's LAST tick, and MAIN counts every robot-tick it was called on. The
        // heartbeat cadence below is MAIN's too -- but a heartbeat is a heartbeat; only the exit
        // hook knows which tick was the last one. So THIS record, and only this record, is the
        // episode: residue == 0 and ticks + unobserved_final == expected == robots * ticks.
        //
        // It is emitted under the tag `[ATLAS:M0]`, the exact literal sweep.sh greps, so `tail -1`
        // now returns the episode instead of the window-288 heartbeat it has returned all campaign.
        // THE RECEIPT COMES FIRST, AND IT NO LONGER CLAIMS A QUIESCE, BECAUSE THERE ISN'T ONE.
        //
        // What this hook USED to do: b.quiesce.wait(5s), print `quiesced=1`, then print the
        // PLANNER's summary. Every part of that was wrong, and TSan said so on the real lifelong
        // binary -- 33 data races per run on maze, 33 on room, 31 on maze_ra, all of them this hook
        // reading planner-owned counters, with MAIN's access the "Previous" one in 97 of 97 blocks:
        // main read FIRST and the planner wrote AFTER.
        //
        // THE BUG IN THE BARRIER IS A TOCTOU, and it is not fixable from inside Atlas.
        // `in_flight()==0` is satisfied identically by "the planner has LEFT" and by "the planner
        // has NOT YET ARRIVED". The framework launches a planner thread on simulate()'s LAST
        // iteration and returns without joining it; that thread has not reached QuiesceScope when
        // this hook runs, so in_flight_ is 0 VACUOUSLY, wait() returned true, and the summary
        // printed `quiesced=1` while the race was in progress. A release/acquire pair cannot build
        // a happens-before edge with a thread that has not performed its first atomic operation.
        // The corroboration needs no sanitizer: the framework reported 30 joined planner returns
        // and the summary printed cycles=30, i.e. main read b.plan_cycles before the 31st,
        // never-joined call incremented it.
        //
        // SO THE PLANNER'S FINAL RECORD IS NOT PRINTED HERE AT ALL. It belongs to whoever can
        // produce a REAL edge -- a bounded framework quiesce/join (R2) or a planner-published
        // immutable snapshot. MAIN's own final record needs neither: main owns every counter on it,
        // main wrote them on this thread, and main is the thread reading them back.
        //
        // The three counters below are OBSERVATIONS, not a claim. planner_arrivals/departures are
        // printed precisely so that nobody can read in_flight=0 as proof of anything: with
        // arrivals == departures it says the planner left; with arrivals < the framework's launch
        // count it says nothing at all, and Atlas cannot see that count.
        std::fprintf(stderr,
                     "[ATLAS:QUIESCE] owner=main summary=final scope=main_owned planner_records=0 "
                     "planner_in_flight=%d planner_arrivals=%lld planner_departures=%lld\n",
                     b.quiesce.in_flight(), b.quiesce.arrivals(), b.quiesce.departures());

        b.m0_final = true;
        // THE FINAL TICK HAS NO NEXT OBSERVATION. Stated at exactly n, and `expected` STAYS the
        // fleet-episode: shrinking it to n*(T-1) would make the tick vanish rather than account
        // for it, which is the one thing this ledger exists to stop.
        b.m0.set_unobserved_final(b.robot_count);
        // A-lite: the decisions taken on the LAST tick were never judged by a next observation.
        // They are STATED as pending, and no verdict is invented for them.
        if (b.shadow_on) b.shadow.set_pending_final(b.robot_count);
        if (b.exec_ticks > 0) print_exec_summary(b);

        // ==================== AND NOTHING ELSE. THIS IS THE R2 BOUNDARY. =======================
        // No print_plan_summary. No print_sched_summary. Not because those records do not matter --
        // the planner's last heartbeat still lands at window 288 and its final ~12 windows are still
        // unreported -- but because THIS thread cannot read them without a race, and a number read
        // through a race is not a weaker number, it is not a number. The planner's final record
        // requires an edge only a bounded framework quiesce/join can supply, and it is R2's to emit.
        //
        // What a reader loses by that refusal, stated so nobody has to discover it: the planner's
        // cumulative [ATLAS:PLAN] / [ATLAS:WALL] / [ATLAS:SCHED] counters stop at the last heartbeat
        // (window 288 of 300), so R1's reporter will hold the deadline UNPROVEN for the final cohort
        // until R2 lands. UNPROVEN is the correct verdict for evidence that does not exist. What a
        // reader GAINS is the line above it: [ATLAS:M0] summary=final, counted by its owner to the
        // LAST tick -- residue=0, ticks+unobserved_final == expected == robots x ticks -- which is
        // the record every committed evidence row was actually read from, and which described 95.67%
        // of its episode for the whole campaign.
    });
}

void controller_initialize(SharedEnvironment* env, int /*preprocess_limit*/) {
    BridgeState& b = bridge();
    std::call_once(b.init_flag, [&] {
        register_final_summary();
        try {
            b.rows = env->rows;
            b.cols = env->cols;
            b.robot_count = env->num_of_agents;
            b.map = env->map;  // stable copy the GridViews point at
            const GridView grid{b.rows, b.cols, &b.map};
            const AgentSize agent_size{1.0f};  // owner-pinned (runtime/config.h, 2026-07-11)
            // R2/D2 bound: candidate_cap caps the greedy scheduler's exact route
            // queries at the nearest tasks per free robot. Its previous value 0
            // exact-routed EVERY available task for EVERY free robot on every call,
            // which is why random-400 spent ~150s over 1500 ticks. The cap is resolved
            // through the per-map hook (point 7) rather than a hardcoded literal; the
            // component filter now also protects the budget so a walled-off near task
            // no longer crowds out a reachable one (cap=8 used to drop maze 5->4
            // through walls). max_expansions stays 0 (unbounded per A* call); the
            // Deadline gives the wall-clock guarantee.
            RuntimeParams params;
            // F1: rank against the robot's OWN ROUTE on EVERY map. Resolved here so the
            // controller is constructed with it.
            // M0 defers by one tick, so every tick's facts must survive until the next one.
            b.m0_pending.assign(static_cast<std::size_t>(b.robot_count),
                                BridgeState::PendingTick{});
            // B3. Sized ONCE, here, under call_once -- which supplies the happens-before to every
            // later caller on either thread. Nothing resizes them again, and that is the point:
            // the defect these replace was a vector being REALLOCATED by one thread while the
            // other indexed it, so a fleet-sized buffer that is grown or reassigned mid-run is
            // exactly the shape being eliminated. asg_accepted is PLANNER-owned (accumulated in
            // controller_schedule, published at the end of controller_plan); the three eff_ vectors
            // are MAIN-owned (read and written only in controller_next_command).
            b.asg_accepted.assign(static_cast<std::size_t>(b.robot_count), 0);
            b.eff_errand.assign(static_cast<std::size_t>(b.robot_count), -1);
            b.eff_shortest.assign(static_cast<std::size_t>(b.robot_count), -1);
            b.eff_forwards.assign(static_cast<std::size_t>(b.robot_count), 0);
            // A-lite: DEFAULT-OFF. When off, not one byte of the cross-tab is written.
            b.shadow_on = resolve_onoff_knob(std::getenv(kShadowGateEnv), false);
            b.guide_all = resolve_onoff_knob(std::getenv(kGuideAllGateEnv), false);
            params.guide_everywhere = b.guide_all;
            b.route_lanes = resolve_onoff_knob(std::getenv(kRouteLanesGateEnv), false);
            params.route_lanes = b.route_lanes;
            // S1: the per-map pin lives in the controller (it needs the map size). The knob
            // only FORCES it on; the banner reports what the map resolved to.
            params.cheap_candidate_price =
                resolve_onoff_knob(std::getenv(kCheapPriceGateEnv), false);
            b.cheap_price = params.cheap_candidate_price ||
                            (static_cast<long long>(b.rows) * b.cols >
                             GoalDistance::kLargeMapCells);
            // P4a: DEFAULT-OFF, and the ON comes from a MAP-CLASS PIN inside the controller
            // (which is where the map is). It was briefly shipped as a GLOBAL DEFAULT ON, on
            // the argument that the mechanism gates itself -- and that argument was wrong on
            // its own evidence, because with the arm finally named in the banner it turns out
            // the mechanism only ever PROVED on one map class, and the gains claimed for room,
            // random and orz all came from a fallback orientation measured at -60%.
            //
            // -1 means "no knob: let the pin decide". 0 is OFF, forced. >0 is the penalty,
            // forced. The RESOLVED value is read back out of the controller for the banner --
            // printing what we ASKED for rather than what the map RESOLVED to is how an arm
            // gets claimed for a mechanism that never ran.
            params.lane_penalty_request =
                std::getenv(kLanePenaltyGateEnv) != nullptr
                    ? resolve_int_knob(std::getenv(kLanePenaltyGateEnv), 0, /*minimum=*/0)
                    : -1;
            params.pibt.turn_cost =
                resolve_int_knob(std::getenv(kTurnCostGateEnv), 0, /*minimum=*/0);
            b.turn_cost = params.pibt.turn_cost;
            // P4c: the rollout carries its cell claims. DEFAULT-OFF until a remote A/B says
            // otherwise -- the default is the thing that ships.
            params.pibt.multistep_claim =
                resolve_onoff_knob(std::getenv(kMultistepClaimGateEnv), false);
            b.multistep_claim = params.pibt.multistep_claim;
            // P4d: the errand age fills the dead priority field. DEFAULT-OFF.
            params.errand_age_priority =
                resolve_onoff_knob(std::getenv(kErrandAgePrioGateEnv), false);
            b.errand_prio = params.errand_age_priority;
            params.starvation_bar =
                resolve_int_knob(std::getenv(kStarvationBarGateEnv), params.starvation_bar,
                                 /*minimum=*/0);
            b.starvation_bar = params.starvation_bar;
            // P4e: aimed squarely at the maps P4d did NOTHING on -- fulfill (71% one-wide aisle)
            // and maze. Requires the age (it feeds the same field).
            params.dead_end_bump =
                params.errand_age_priority &&
                resolve_onoff_knob(std::getenv(kDeadEndBumpGateEnv), false);
            b.dead_end_bump = params.dead_end_bump;
            // THE CHURN ARM. DEFAULT-OFF, so unset the planner behaves exactly as it ships.
            params.supply_only =
                resolve_onoff_knob(std::getenv(kSupplyOnlyGateEnv), false);
            b.supply_only = params.supply_only;
            // THE FILL-ONLY ARM. DEFAULT-OFF, so unset the scheduler behaves exactly as it ships
            // and every committed evidence row stays comparable. ON, the greedy's feasible set
            // equals SchedulePatch's, which makes skip_task_unavailable_n structurally zero --
            // that counter IS the engagement assert, and it discriminates: the default arm's maze
            // run printed 935.
            params.fill_only = resolve_onoff_knob(std::getenv(kFillOnlyGateEnv), false);
            b.fill_only = params.fill_only;
            // THE PRICED ROUTE. DEFAULT-OFF (0), which is byte-identical to the shipped search.
            params.route_price_max =
                resolve_int_knob(std::getenv(kRoutePriceGateEnv), 0, /*minimum=*/0);
            b.route_price = params.route_price_max;
            // THE STARVATION GATE on the field price. 0 == no gate (the price is simply on).
            params.price_gate_bar_pct =
                resolve_int_knob(std::getenv(kPriceStarveGateEnv), 0, /*minimum=*/0);
            b.price_gate_bar = params.price_gate_bar_pct;
            // The field price from FULL ROUTES rather than a twelve-tick peek. DEFAULT-OFF.
            params.price_from_routes =
                resolve_onoff_knob(std::getenv(kPriceFromRoutesGateEnv), false);
            b.price_from_routes = params.price_from_routes;
            // GAUSS-SEIDEL the route price -- the reference's Frank-Wolfe. DEFAULT-OFF.
            params.route_price_gs =
                resolve_onoff_knob(std::getenv(kRoutePriceGsGateEnv), false);
            b.route_price_gs = params.route_price_gs;
            params.price_max =
                resolve_int_knob(std::getenv(kPriceLambdaGateEnv), 0, /*minimum=*/0);
            params.price_period =
                resolve_int_knob(std::getenv(kPricePeriodGateEnv), 8, /*minimum=*/1);
            b.price_max = params.price_max;
            params.price_shadow = resolve_onoff_knob(std::getenv(kPriceShadowGateEnv), false);
            b.price_shadow = params.price_shadow;
            // THE PRICE MODE IS AN ARM, NOT A TUNING. head-on alone, or head-on plus the crowd
            // term -- and the crowd term is under a refutation in this repo (random 486 -> 173),
            // so it is measured ALONE or not at all. Bundling them means neither can be blamed.
            params.price_crowd = resolve_onoff_knob(std::getenv(kPriceCrowdGateEnv), false);
            b.price_crowd = params.price_crowd;
            params.price_publish = resolve_onoff_knob(std::getenv(kPricePublishGateEnv), true);
            b.price_publish = params.price_publish;

            // S0e. -1 == "no knob: let the MAP-CLASS PIN decide"; 0 == OFF forced; >0 == the
            // hysteresis, forced. The pin lives in the controller, which is where the map is.
            params.reassign_request =
                std::getenv(kReassignGateEnv) != nullptr
                    ? resolve_int_knob(std::getenv(kReassignGateEnv), 0, /*minimum=*/0)
                    : -1;
            b.price_period = params.price_period;
            params.candidate_cap =
                default_candidate_cap(b.rows, b.cols, b.robot_count);
            // S6 four-point gate (finding 8): the env override, resolved ONCE here
            // through the pure config.h resolvers (unset keeps the per-map value).
            params.candidate_cap = resolve_int_knob(
                std::getenv(kCandCapGateEnv), params.candidate_cap, 0);
            // R5 joint-liveness repair PER-MAP enable (recovery §4.8; map-conditional
            // discipline). MEASURED: the repair fixes the maze liveness deadlock (5->6, no
            // persistent all-W) but regresses the open random map (16->11); it engages only
            // on dense/corridor maps via the per-map hook, never a global on-switch. The
            // obstacle density is counted once from the stable map copy.
            {
                long long obst = 0;
                for (int c : b.map) {
                    if (c != 0) ++obst;
                }
                const int cells = b.rows * b.cols;
                const int obstacle_permille =
                    cells > 0 ? static_cast<int>((obst * 1000) / cells) : 0;
                params.enable_liveness_repair = default_liveness_repair_enabled(
                    b.rows, b.cols, b.robot_count, obstacle_permille);
                // S6 four-point gates (finding 8): on/off override of the per-map
                // repair default; integer override of the reroute wait-age.
                params.enable_liveness_repair = resolve_onoff_knob(
                    std::getenv(kRepairGateEnv), params.enable_liveness_repair);
                params.reroute_wait_age = resolve_int_knob(
                    std::getenv(kRerouteGateEnv), params.reroute_wait_age,
                    /*minimum=*/0);
                b.repair_on = params.enable_liveness_repair;
                b.obstacle_permille = obstacle_permille;
            }
            // P8 + S3b PIN: LLLG small-map windowed LaCAM gate. An UNSET (or unparseable)
            // knob resolves to the PER-SIGNATURE PIN -- maze-32-32-2 is pinned ON by the
            // S3b registry verdict (+9.70%, CI [+17.87,+34.63], 8/8, p=.0078); room and
            // every other map resolve OFF. This is the same map-conditional fallback shape
            // the lanes use: a pin is a measured conclusion, the env knob still overrides
            // in both directions, and eligibility is STILL re-resolved inside the
            // controller from the registered signature (never a dimension) -- the pin can
            // only ask, exactly like the knob.
            params.small_lllg = resolve_onoff_knob(
                std::getenv(kSmallLllgGateEnv),
                lllg_pinned_on(map_signature(grid)));
            b.runtime = std::make_unique<ControllerRuntime>(grid, agent_size,
                                                            b.robot_count, params);
            // R3/D3: the SINGLE execution owner the bridge delegates to (adoption,
            // reconciliation, GO/STOP) -- replaces the previous bridge-owned
            // ExecutorCore + ad-hoc StagedQueue reconstruction.
            b.exec_runtime = std::make_unique<ExecutionRuntime>(
                grid, agent_size, b.robot_count, /*certify_max_rounds=*/0);
            // M0-cut v2, AXIS 2: the controller prices each robot's route lookup, and needs to
            // know which robots the ORDER CUT last window to bill them separately. A non-owning
            // read of the exec runtime's flag vector -- both objects live for the whole run and
            // the vector is never resized after construction.
            b.runtime->set_prior_cut(&b.exec_runtime->cut_last_window());
            // R4 rolling-horizon policy resolved from the per-map default hook (recovery
            // §4.7). The adaptive-drain ramp ships DEFAULT-OFF; only the derived minimum
            // prefix depth (clamped to [1, cap]) is used unless a per-map default enables
            // the ramp -- never a hardcoded global on-switch.
            b.horizon = default_horizon_policy(b.rows, b.cols, b.robot_count);
            // The env override is resolved LAST, once the derived default exists (see
            // below). Applying it here and then max()-ing the derived value over it -- as
            // this did -- makes a DOWNWARD override silently impossible: LORR_ATLAS_HORIZON=2
            // became max(2, 4) = 4, so every A/B arm that tried to pin a shallower depth was
            // secretly running the deep one. The knob test did not catch it because it only
            // ever checked the UNSET value.
            b.cmd_buf.reserve(static_cast<std::size_t>(b.robot_count));
            // R6 (recovery §7-R6 deliverable 3): resolve the DEFAULT-OFF sampled
            // detailed-trace gate ONCE here (the getenv happens exactly at init, never
            // on a hot path -- the guard against the 24-thread hot-path getenv). Unset
            // => OFF, so a normal run adds zero trace overhead.
            b.trace_gate = telemetry::resolve_trace_gate_from_environment();
            // S5 EXECUTOR-STALL RELEASE knob (finding 1). Resolved ONCE at init
            // (never a hot-path getenv). Unset => the measured default 24
            // (random1500 sweep: 8/16 => 13 tasks, 24/48 => 16); 0 disables.
            const int stall_release = resolve_int_knob(
                std::getenv(kStallReleaseGateEnv), 24, /*minimum=*/0);
            b.exec_runtime->set_stall_release_ticks(stall_release);
            b.stall_release_ticks = stall_release;
            // THE window budget, from the ONE definition of it (rolling_horizon.h). The
            // planner's depth, the executor's window simulation and the banner all read
            // this same number, because an executor simulating a different window than the
            // planner planned is an executor simulating a different plan.
            const int window_actions = framework_window_actions(
                env->min_planner_communication_time, env->action_time, env->max_counter);
            b.exec_runtime->set_window_size(window_actions);
            b.window_actions = window_actions;

            // THE DERIVED DEFAULT DEPTH -- provisional, and still DEFAULT-OFF at the
            // policy level (see below). It is derived, never hardcoded: if the instance
            // changes its cadence, this follows it.
            const int derived_cap = std::max(b.horizon.cap, window_actions);

            // G1: THE DEEP-PREFIX POLICY, default ON.
            //
            // What P11 left OFF was a knob whose evidence was a 3-seed SSH script over a
            // bundle. That is now closed: A (off,h2) / B (on,h2) / C (on,derived) all ran
            // through the sanctioned harness, 6 registered seeds, both arms banner-
            // verified, and the archive re-derives itself (evidence/p11_abc/verify.sh).
            // The decomposition is what settles the DESIGN, not just the number:
            //
            //     the order ALONE, at depth 2     NULL       (CI includes zero)
            //     depth 2 -> 4, with the order    +27.8%     significant
            //     depth WITHOUT the order         DESTRUCTIVE (fulfill 1212 -> 27)
            //
            // so this is ONE mechanism with two halves, not two levers. It wins on every
            // registered map (+27.5% to +80.2%, every CI excluding zero), which is why it
            // is a default and not a per-map pin: the pin rule exists for MAP-CONDITIONAL
            // levers, and a structural repair that is uniformly positive across every
            // regime is not one.
            b.order_on = resolve_onoff_knob(std::getenv(kOrderGateEnv), true);
            b.exec_runtime->set_order_enabled(b.order_on);
            b.starve_probe_on = resolve_onoff_knob(std::getenv(kStarveProbeGateEnv), false);
            b.exec_runtime->set_starve_probe(b.starve_probe_on);

            // THE OVERRIDE IS LAST, and it is the ONLY thing after it. Unset takes the
            // derived depth when the order is ON (a deep plan is only enforceable with
            // one) and the conservative 2 when it is OFF -- because a deep plan WITHOUT
            // the order is the known-destructive configuration (fulfill 1212 -> 27), and a
            // default must never be able to land there by accident.
            const int default_cap = b.order_on ? derived_cap : b.horizon.cap;
            b.horizon.cap = resolve_int_knob(std::getenv(kHorizonGateEnv), default_cap,
                                             /*minimum=*/1);

            // The known-destructive pairing is still REACHABLE on purpose (a diagnostic
            // arm must be able to ask for it), so it is NAMED in the banner rather than
            // silently taken.
            // A SPLIT POLICY IS A DIAGNOSTIC, NEVER A DEFAULT. Either half alone is at
            // best worthless and at worst destructive, so any run that has taken them apart
            // says so in its own banner -- and the two halves can only come apart when
            // someone explicitly asks.
            // Engage the DRAIN RAMP. Without this, depth == minimum_actions in every window of
            // every run, and the cap is decoration.
            b.horizon.adaptive =
                resolve_onoff_knob(std::getenv(kAdaptiveHorizonGateEnv), b.horizon.adaptive);
            const bool deep = b.horizon.cap >= window_actions;
            b.unsafe_combo = (!b.order_on && b.horizon.cap > 2);   // deep, unenforceable
            b.policy_split = (b.order_on != deep);                 // the halves disagree
            b.fleet = std::make_unique<FleetUtilization>(b.robot_count);
            b.initialized = true;
            // The four-point BANNER (finding 8): every resolved knob value in ONE
            // line; verify_knobs.py reads these tokens (atlas_* names are unique
            // against the legacy [Knobs] banner) and bench.sh forwards the gates.
            //
            // `controller=atlas` STAYS ADJACENT TO THE TAG. N2 first wrote this as
            // `[ATLAS:CONFIG] owner=main controller=atlas ...`, and that one inserted token broke
            // the ENGAGEMENT ASSERTION a named shipping gate greps: deletion_build_gate.sh:190 is
            // `grep -q '\[ATLAS:CONFIG\] controller=atlas'`, a literal adjacency, and it failed
            // closed on every atlas build. A telemetry rule that silently disarms an engagement gate
            // buys ownership with the one thing this campaign cannot spend -- proof that the arm ran.
            // owner= is second; every reader that matches the tag+controller literal still matches.
            std::fprintf(stderr,
                         "[ATLAS:CONFIG] controller=atlas owner=main agent_size=1.000 "
                         "src=owner_pinned:2026-07-11 robots=%d map=%dx%d "
                         "trace=%d trace_sample=%lld atlas_cand_cap=%d "
                         "atlas_repair=%s atlas_reroute=%d atlas_horizon=%d "
                         "atlas_stall_release=%d atlas_order=%s atlas_starve_probe=%s atlas_adaptive=%s atlas_claim=%s atlas_prio=%s atlas_starve_bar=%d atlas_deadend=%s atlas_window=%d unsafe_combo=%d atlas_policy=%s atlas_guide_all=%s atlas_route_lanes=%s atlas_route_lanes_eff=%d atlas_reassign=%d reassign_pin=%d atlas_price=%d atlas_price_mode=%s atlas_price_shadow=%s atlas_price_publish=%s atlas_price_period=%d atlas_turn_cost=%d atlas_cheap_price=%s atlas_shadow=%s atlas_lanes=%d lanes_pin=%d lane_cells=%lld/%lld lane_ok=%d lane_alt=%d lane_runs=%lld free_cells=%lld atlas_phases=%lld,%lld,%lld,%lld,%lld atlas_supply_only=%s atlas_fill_only=%s atlas_route_price=%d atlas_price_gate=%d atlas_price_routes=%s atlas_route_gs=%s %s\n",
                         b.robot_count, b.rows, b.cols,
                         b.trace_gate.enabled() ? 1 : 0,
                         b.trace_gate.sample_period(), params.candidate_cap,
                         params.enable_liveness_repair ? "on" : "off",
                         params.reroute_wait_age, b.horizon.cap, stall_release,
                         b.order_on ? "on" : "off",
                         b.starve_probe_on ? "on" : "off",
                         b.horizon.adaptive ? "on" : "off",
                         b.multistep_claim ? "on" : "off",
                         b.errand_prio ? "on" : "off", b.starvation_bar,
                         b.dead_end_bump ? "on" : "off", window_actions,
                         b.unsafe_combo ? 1 : 0,
                         b.policy_split ? "split" : "joint",
                         b.guide_all ? "on" : "off",
                         b.route_lanes ? "on" : "off",
                         b.runtime && b.runtime->route_lanes_effective() ? 1 : 0,
                         b.runtime ? b.runtime->reassign_pct() : 0,
                         b.runtime && b.runtime->reassign_pinned() ? 1 : 0,
                         b.price_max,
                         b.price_crowd ? "head+crowd" : "head",
                         b.price_shadow ? "on" : "off",
                         b.price_publish ? "on" : "off", b.price_period,
                         b.turn_cost, b.cheap_price ? "on" : "off",
                         b.shadow_on ? "on" : "off",
                         b.runtime ? b.runtime->lane_penalty() : 0,
                         b.runtime && b.runtime->lanes_pinned() ? 1 : 0,
                         b.runtime ? b.runtime->lane_cells() : 0,
                         b.runtime ? b.runtime->map_cells() : 0,
                         b.runtime && b.runtime->lanes_connected() ? 1 : 0,
                         b.runtime && b.runtime->lanes_alternating() ? 1 : 0,
                         b.runtime ? b.runtime->lane_runs() : 0,
                         b.runtime ? b.runtime->free_cells() : 0,
                         resolved_phase_weights().weight(Tier::Preserve),
                         resolved_phase_weights().weight(Tier::RefreshHeads),
                         resolved_phase_weights().weight(Tier::ExtendHorizon),
                         resolved_phase_weights().weight(Tier::Repair),
                         resolved_phase_weights().weight(Tier::Improve),
                         b.supply_only ? "on" : "off",
                         b.fill_only ? "on" : "off",
                         b.route_price,
                         b.price_gate_bar,
                         b.price_from_routes ? "on" : "off",
                         b.route_price_gs ? "on" : "off",
                         // P8: the LLLG eligibility receipt, sourced from the controller so it
                         // prints what the MAP resolved (active/reason), not merely what was
                         // asked. The temporary string lives to the end of this fprintf call.
                         b.runtime ? b.runtime->small_lllg_banner().c_str()
                                   : "atlas_small_lllg=off atlas_small_lllg_active=0 "
                                     "atlas_small_lllg_reason=disabled "
                                     "atlas_small_lllg_profile=h5_phi8_m1_mg");
        } catch (const std::exception& e) {
            b.degraded = true;
            std::fprintf(stderr,
                         "[ATLAS:CONFIG] controller=atlas owner=main INIT FAILED: %s -- "
                         "degrading to Atlas all-STOP\n",
                         e.what());
        }
    });
}

// Emit the cumulative SchedulePatch headline to stderr (recovery §6.2). The driver
// terminates with POSIX _exit(), which skips std::atexit, so the summary is emitted
// on a BOUNDED cadence inside the schedule call instead: the first cycle (confirms
// engagement + the initial assignment batch), every cycle in which a D1-prevention
// skip actually fired (stale or live-duplicate -- rare and the whole point), and a
// periodic heartbeat. Over a full maze/random run this is a handful of lines.
void print_sched_summary(const BridgeState& b) {
    char line[1024];
    if (format_sched_line(line, sizeof(line), b.sched) < 0) return;  // never print a truncated ledger
    std::fprintf(stderr, "%s\n", line);
}

// -----------------------------------------------------------------------------
// D1 FIX (recovery §4.4): publish a GUARDED SchedulePatch onto the LIVE shared
// schedule instead of clobbering it with the planner's stale full vector. The
// protected main thread owns task completion/opening in the async planning window;
// the previous `schedule.assign(-1)` + full overwrite reintroduced a just-finished
// task or moved a just-opened one, which the protected TaskManager recorded as the
// frozen R0 scheduleErrors. The patch only ever writes a slot for a robot that was
// FREE and unassigned in the observation, to an Available task, and only while the
// live slot still matches -- so a completion the main thread cleared is left as -1
// and a kept lock is never rewritten.
// Stop the clock on EVERY path out -- early return, exception, anything. A hand-placed t1 before
// each `return` is how a timer comes to measure only the fast paths.
namespace {
struct ScopeTimer {
    long long start;
    std::function<void(long long)> commit;
    explicit ScopeTimer(std::function<void(long long)> f)
        : start(now_micros()), commit(std::move(f)) {}
    ~ScopeTimer() { commit(now_micros() - start); }
};
}  // namespace

void controller_schedule(SharedEnvironment* env, int time_limit,
                         std::vector<int>& schedule) {
    // PLANNER THREAD. The scope COUNTS this call in and out (telemetry/quiesce.h) -- it does not
    // hold anything off. The exit hook does not wait on it and MUST NOT: in_flight()==0 is the same
    // integer for "left" and for "not yet arrived", so no barrier here can be sound. What the count
    // buys is that the exit hook can PRINT the framework's un-joined planner thread instead of
    // asserting it away. RAII: a throw must not leave the count armed.
    QuiesceScope _quiesce_guard(bridge().quiesce);
    BridgeState& b = bridge();
    const int n = env->num_of_agents;
    b.budget_ms = time_limit;
    const ScopeTimer _sched_timer([&b](long long us) {
        b.sched_us_max = std::max(b.sched_us_max, us);
        b.sched_us_sum += us;
        b.sched_calls += 1;
        b.sched_us_this_window = us;   // the planner call that follows shares this window
    });
    // Do NOT wipe the live vector. Only guarantee the framework's shape contract
    // (one entry per robot); an already-correctly-sized vector is left untouched so
    // the main thread's completion resets and kept locks survive.
    if (static_cast<int>(schedule.size()) != n) {
        schedule.assign(static_cast<std::size_t>(n), -1);
    }
    if (!b.initialized || b.degraded || !b.runtime) return;
    try {
        const EpisodeSnapshot snap = build_snapshot_from_env(env);
        // R2 + owner finding 1 (iron-mini): the framework stamps plan_start_time
        // ONCE per planning window and runs this SCHEDULER entry and the PLANNER
        // entry against that single stamp -- the window is SHARED. Giving the
        // scheduler the full window let a heavy-map assignment pass (iron: big-map
        // A* candidate routing) spend everything, so the planner entry began every
        // window already past its deadline (Tier-0 forever, zero route supply).
        // The scheduler therefore gets HALF the window; unused scheduler time still
        // flows to the planner because both deadlines are anchored at the same
        // absolute stamp. (The 5% publication margin stays inside each share, like
        // plan_deadline's own margin = budget/20.)
        const AssignmentGeneration asg =
            b.runtime->schedule(snap, plan_deadline(env, time_limit / 2));

        // Reconstruct the observation ledger and build the guarded patch from the
        // SAME snapshot the assignment was computed over, then apply it to the live
        // vector. build() is pure; apply() enforces the two live-vector clauses.
        const OwnershipLedger ledger = OwnershipLedger::reconstruct(
            snap.robot_count(), snap.accepted_assignments(), snap.tasks());
        const SchedulePatch patch = SchedulePatch::build(
            asg.assignment(), ledger, snap.tasks(), snap.accepted_assignments(),
            asg.generation_id());
        // (1) LIVE write-back. apply() writes ONLY free+unassigned slots (see
        // build()), a set DISJOINT from the finishing (assigned) slots the main
        // thread clears to -1 -- so this touches no slot the main thread writes and
        // never scans the whole vector. This is the only write to the shared vector.
        const PatchApplyResult r = patch.apply(schedule);

        // (2) PUBLISH THE PATCH ITSELF (owner 2nd review finding 2). Publishing ANY
        // vector frozen at schedule time -- even the race-free snapshot+patch copy --
        // reintroduces staleness one window wide: a LOCKED robot completing after
        // this snapshot leaves its old task in the frozen copy while the framework's
        // live truth goes to -1, so the planner would route a task the framework no
        // longer accepts. The patch (free-robot changes with expected-slot guards)
        // is composed onto the planner's OWN fresh snapshot at plan time
        // (ControllerRuntime::compose_assignment + SchedulePatch::apply_guarded), so
        // completed/opened slots are read from the fresh observation, never a copy.
        b.runtime->publish_patch(std::make_shared<const SchedulePatch>(patch));

        // ---------------------------------------------------------------------------- S0e --
        // PUBLISH THE REASSIGNMENT TRANSACTION, or publish nothing.
        //
        // The patch above can only ever FILL a slot that was -1. Moving a tentative task from one
        // robot to another is a different act, and it cannot be done as a sequence of slot writes:
        // a swap passes through a state in which one task is in two robots' hands, the protected
        // validator records that as a schedule error, and a schedule error invalidates every number
        // this run produces. So it is one transaction, validated against ONE FRESH snapshot -- not
        // the one the scheduler reasoned over, which is by now a window old -- and applied to the
        // live vector whole or not at all.
        const std::vector<ReassignProposal>& props = b.runtime->reassignment_proposals();
        if (!props.empty() && b.exec_runtime) {
            const EpisodeSnapshot fresh = build_snapshot_from_env(env);

            // ================== THE ONE ACQUIRE OF THE EXECUTOR'S STATE (B3) ==================
            // The transaction's suffix identity comes from HERE and from nowhere else. It used to
            // call b.exec_runtime->robot_residual_digest(r) directly, on this thread, which WALKS
            // residual_[r] -- while MAIN, in reconcile_executed, executes
            // `residual_[ri] = protected_staged[ri]`, a copy-assign that FREES that buffer.
            // ThreadSanitizer named it on the real lifelong binary and told us whose memory it
            // was: "heap block of size 960 allocated by main thread in ExecutionRuntime::adopt".
            //
            // IT IS NOT TELEMETRY. This digest is what UnopenedReassignmentTransaction::build is
            // given; the transaction's application is what writes b.asg_accepted below; that is
            // what rides the CommandInputs snapshot into next_command's barrier, whose
            // fall-through is `out[ri] = STOP`. A freed read decides a published command.
            //
            // ONE snapshot for the WHOLE transaction, so every robot in it is described at the
            // same instant. Reading each robot's digest at its own instant is the mixed-generation
            // defect wearing the other thread's clothes: a pair-exchange whose giver is described
            // at tick t and whose taker is described at tick t+1 was never a state of the fleet.
            const std::shared_ptr<const ExecStatus> est = b.exec_runtime->acquire_exec_status();

            std::vector<ReassignRelease> releases;
            std::vector<ReassignClaim> claims;
            std::vector<ReassignTaskExpectation> expected;
            std::vector<RobotSuffixIdentity> suffixes;
            std::vector<RobotSuffixIdentity> fresh_suffixes;
            for (const ReassignProposal& p : props) {
                releases.push_back(ReassignRelease{p.from_robot, p.task, p.task});
                expected.push_back(ReassignTaskExpectation{p.task, 0, p.from_robot});
                if (p.swap_task >= 0) {
                    // A PAIR EXCHANGE. BOTH robots release, and BOTH claim -- which is the only way
                    // to express it: any per-slot ordering puts one task in two robots' hands, and
                    // the protected validator records that as a schedule error.
                    releases.push_back(
                        ReassignRelease{p.to_robot, p.swap_task, p.swap_task});
                    expected.push_back(
                        ReassignTaskExpectation{p.swap_task, 0, p.to_robot});
                    claims.push_back(ReassignClaim{p.to_robot, p.task, p.swap_task});
                    claims.push_back(ReassignClaim{p.from_robot, p.swap_task, p.task});
                } else {
                    claims.push_back(ReassignClaim{p.to_robot, p.task, -1});
                }
                // THE SUFFIX IDENTITY, PER ROBOT. The released robot's unstarted queue is work for
                // a task it is about to lose; the transaction may only replace the suffix it was
                // reasoning about, so it records which one that was and re-checks it at
                // publication. (6.4.2: if the replacement cannot be proven for EVERY affected
                // robot, reassignment is ineligible for this window.)
                //
                // THE PAIR TRAVELS TOGETHER. digest and staged_plan_gen are published in one value
                // because they are only meaningful beside each other: a digest from tick t with a
                // plan generation from tick t+1 describes a robot that never existed. A snapshot
                // at most one tick old is not a weakening -- adoption re-verifies the source
                // residual digest against the LIVE residual, on MAIN, on the thread that owns it,
                // so a stale identity can only make the composition REJECT. It can never make an
                // unsafe one accept.
                const auto id = [&](int r) {
                    return RobotSuffixIdentity{r, est->digest_of(r),
                                               est->staged_plan_generation_of(r)};
                };
                suffixes.push_back(id(p.from_robot));
                suffixes.push_back(id(p.to_robot));
            }
            fresh_suffixes = suffixes;   // ONE snapshot, read twice: they must agree

            const UnopenedReassignmentTransaction tx =
                UnopenedReassignmentTransaction::build(asg.generation_id(), releases, claims,
                                                       expected, suffixes);
            const ReassignResult rr =
                tx.apply(schedule, asg.generation_id(), fresh.tasks(), schedule, fresh_suffixes);

            b.reassign_tx += 1;
            if (rr.applied) {
                b.reassign_applied += 1;
                b.reassign_moved += rr.moved;
                // THE BARRIER. Every affected robot now holds a plan for a task it may no longer
                // have. It STOPs at the first unstarted boundary until the planner delivers a plan
                // built against THIS assignment generation. The framework applies the schedule and
                // THEN attempts ingress -- those are adjacent boundaries, and this is the window.
                //
                // THESE WRITES ARE PLANNER-LOCAL AND ARE NOT PUBLISHED HERE (B3). They used to go
                // straight into the ExecutionRuntime's live vector, through
                // set_assignment_generation, while MAIN was reading that vector inside its fleet
                // loop -- the ThreadSanitizer finding, whose raced load is the branch that turns a
                // GO into a STOP. Note the shape of the bug, because it is the argument against
                // per-field atomics: the reassignment is ONE transaction (this file says so, ten
                // lines up), but it was published as a LOOP OF INDEPENDENT SCALAR STORES. Main's
                // barrier loop could run between the from_robot store and the to_robot store and
                // barrier the GIVER while the TAKER ran free -- in a tick whose framework schedule
                // had already been swapped. Two robots, one errand. An atomic per element would
                // have made each store indivisible and fixed exactly none of that.
                //
                // So the whole fleet vector is accumulated here and published ONCE, complete, at
                // the end of controller_plan. It costs no latency: the framework does not apply
                // this schedule now. It joins the planner, THEN applies it
                // (task_manager.set_task_assignment), THEN runs ingress -- so the schedule and the
                // plan of this window both become real on MAIN at the same boundary, after the
                // snapshot carrying them is already in MAIN's hands.
                for (const ReassignProposal& p : props) {
                    if (p.from_robot >= 0 &&
                        p.from_robot < static_cast<int>(b.asg_accepted.size())) {
                        b.asg_accepted[static_cast<std::size_t>(p.from_robot)] =
                            asg.generation_id();
                    }
                    if (p.to_robot >= 0 &&
                        p.to_robot < static_cast<int>(b.asg_accepted.size())) {
                        b.asg_accepted[static_cast<std::size_t>(p.to_robot)] =
                            asg.generation_id();
                    }
                    b.runtime->reassignment_cooldown().record_move(p.task, asg.generation_id());
                    if (p.swap_task >= 0) {
                        b.runtime->reassignment_cooldown().record_move(p.swap_task,
                                                                       asg.generation_id());
                    }
                }
            } else {
                b.reassign_rejected[static_cast<int>(rr.reject)] += 1;
            }
        }

        // One fold: the cycle, the patch's entries, what apply() did with them, EACH of the four
        // build-time skips by name, and whether this window's observation ledger resolved
        // ownership at all. It also carries the §6.4 eq4 assignment-ledger latch (entries ==
        // applied + apply-skips; build-skips are candidates filtered BEFORE they became entries
        // and are not in that equation). telemetry/sched_line.h says why each part is separate.
        b.sched.fold(patch, r.applied, r.skipped_stale, r.skipped_live_dup,
                     ledger.consistent());

        // Bounded headline emission (see print_sched_summary): first cycle, any cycle a
        // D1-prevention skip fired, a conservation break (alarm), and a periodic heartbeat.
        const bool prevented = (r.skipped_stale + r.skipped_live_dup) > 0;
        if (b.sched.cycles == 1 || prevented || !b.sched.conserved ||
            (b.sched.cycles % 256) == 0) {
            print_sched_summary(b);
        }
    } catch (const std::exception& e) {
        // Produced nothing this cycle. Leave the live vector as-is (the previous
        // accepted schedule / main-thread resets) -- reintroducing all -1 would drop
        // valid kept locks. Never restore a stale full vector on the error path.
        std::fprintf(stderr, "[ATLAS] schedule failed: %s (live schedule kept)\n",
                     e.what());
    }
}

// Emit the cumulative R2 planner-deadline headline (recovery §6.1). Bounded cadence:
// first cycle (confirms engagement), a periodic heartbeat, and ALWAYS on a
// busy-after-deadline overrun (a correctness alarm that MUST stay at 0).
void print_plan_summary(const BridgeState& b) {
    // THE PLANNER'S RECORD, AND ONLY THE PLANNER'S. This function runs on the PLANNER thread, and
    // ONLY on the planner thread: controller_plan calls it on a cadence and on either alarm. Every
    // counter it reads below is written on THIS thread.
    //
    // THE EXIT HOOK DOES NOT CALL IT ANY MORE, AND MUST NOT. It did, after a `quiesce.wait()` that
    // could not work (in_flight()==0 means "left" OR "not yet arrived", and the framework's last
    // planner launch is always the second), and TSan counted the price on the real binary: 33/33/31
    // races per run on maze/room/maze_ra, every one of them main reading a counter this function
    // prints. So the planner's LAST heartbeat is now its last record -- window 288 of 300 -- and the
    // final window's planner counters are simply NOT REPORTED until a node that can produce a real
    // join (R2) emits them. A missing record is a gap in the evidence; a raced record is a lie in it.
    //
    // MAIN's final record is unaffected and is EXACT: main owns b.m0 and main runs the hook.
    //
    // THERE IS NO `acquire_exec_status()` HERE ANY MORE, AND THAT IS THE POINT. B3 gave the reverse
    // direction an immutable snapshot so the planner could read the executor's ledger without
    // walking a vector MAIN was freeing. It worked, and it was still a channel: the planner was
    // still PRINTING numbers it did not own, on lines that also carried numbers it did. Now the
    // owner prints them (print_exec_summary, on MAIN) and the planner does not read them at all.
    // The remaining acquire in the tree is in controller_schedule -- that one feeds the reassignment
    // transaction's suffix identity, which is a DECISION, not telemetry, and it stays.
    //
    // Nothing below may reach for b.m0, b.starve_*, b.fleet, b.shadow, b.exec_us_*, b.exec_ticks,
    // b.eff_* or an ExecStatus. Every one of those is MAIN's, mutated every tick, and reading them
    // from here is the ~50-report TSan set this node exists to delete.

    // R4: horizon_depth is the last requested rolling-horizon depth; horizon_avg is the
    // mean advertised prefix motions per prefixed robot (> 1 proves the depth-1 cap is
    // lifted where routes exist); adaptive shows whether the drain ramp is engaged.
    const double horizon_avg =
        b.horizon_robots > 0
            ? static_cast<double>(b.horizon_depth_sum) /
                  static_cast<double>(b.horizon_robots)
            : 0.0;
    std::fprintf(stderr,
                 "[ATLAS:PLAN] owner=planner cycles=%lld busy_after_deadline=%lld "
                 "late_windows=%lld "
                 "tier=%d latency_ms_max=%lld candidates=%lld astar_expansions=%lld "
                 "cache_hit=%lld cache_miss=%lld horizon_depth=%d horizon_avg=%.2f "
                 "horizon_robots=%lld adaptive=%d cap=%d\n",
                 b.plan_cycles, b.busy_after_deadline, b.late_windows, b.last_tier,
                 b.plan_latency_ms_max, b.cand_evaluated, b.astar_expansions,
                 b.cache_hits, b.cache_misses, b.horizon_last, horizon_avg,
                 b.horizon_robots, b.horizon.adaptive ? 1 : 0, b.horizon.cap);
    // R5 (recovery §4.8 deliverable 5 / §6.3): the per-map repair enable, the repair
    // engagement, and the all-W fixed-point EXIT metric. all_wait_streak_max MUST stay
    // small (no persistent all-W while reachable work exists); unresolved components are
    // reported EXPLICITLY here instead of silently emitting endless W.
    std::fprintf(stderr,
                 "[ATLAS:LIVE] owner=planner repair=%d obstacle_permille=%d exact_inv=%lld "
                 "repaired=%lld unresolved=%lld inheritance=%lld all_wait_streak_max=%lld "
                 "reroute_attempts=%lld reroutes_engaged=%lld\n",
                 b.repair_on ? 1 : 0, b.obstacle_permille, b.repair_exact_inv,
                 b.repair_repaired, b.repair_unresolved, b.repair_inheritance,
                 b.all_wait_streak_max, b.reroute_attempts, b.reroutes_engaged);
    // P6: the JOINT LAYER's own account. certified_motions is what PIBT actually got
    // past the certificate; demoted is what the certificate took back. push_failures is
    // a blocker that could not vacate. Read together with horizon_robots these separate
    // "PIBT never proposed a move" from "the certificate vetoed the move it proposed".
    std::fprintf(stderr,
                 "[ATLAS:PIBT] owner=planner pushes=%lld push_failures=%lld nodes=%lld "
                 "max_depth=%lld "
                 "certified_motions=%lld demoted_by_certificate=%lld budget_hits=%lld "
                 "deadline_hits=%lld rot_geometry=%lld rot_shape=%lld rot_contention=%lld\n",
                 b.pibt_pushes, b.pibt_push_failures, b.pibt_nodes, b.pibt_max_depth,
                 b.pibt_certified_motions, b.pibt_demoted, b.pibt_budget_hits,
                 b.pibt_deadline_hits, b.rot_geometry, b.rot_shape, b.rot_contention);
    // WHY the fleet held. moved + the four held_* buckets == every robot-step PIBT
    // decided. no_errand/at_errand are the SCHEDULER's account; contended is the joint
    // layer's; no_better_cell is the ROUTE's (a ranking that sees no way forward).
    // N0d (S3b): hold_src names WHO WROTE the last window's ledger -- `solver` (pibt.cpp
    // record_outcome, classified in-decision) or `derived` (lllg derive_hold_ledger,
    // re-derived field-based from the published plan). The two held_contended rules are
    // NOT the same quantity, and an A/B that mixes them is invalid; the token makes a
    // mixed read refusable at grep time. Trailing and additive: no parser field moves.
    std::fprintf(stderr,
                 "[ATLAS:HOLD] owner=planner moved=%lld held_no_errand=%lld held_at_errand=%lld "
                 "held_contended=%lld held_no_better_cell=%lld fallback_rankings=%lld "
                 "guide_rankings=%lld hold_src=%s\n",
                 b.pibt_moved, b.pibt_held_no_errand, b.pibt_held_at_errand,
                 b.pibt_held_contended, b.pibt_held_no_better, b.pibt_fallback,
                 b.pibt_guide,
                 hold_src_token(b.runtime != nullptr &&
                                b.runtime->last_pibt_telemetry().derived));
    // W0: the COUNTERFACTUAL owner of those contended holds. Quoted against the actionable
    // fleet-episode (errand_ticks) so recoverable headroom is comparable to the fleet gate's
    // shares directly. Safe cross-read: this summary is emitted after the planner has quiesced.
    {
        char contend_line[1024];
        const long long errand = b.fleet != nullptr ? b.fleet->errand_ticks() : 0;
        if (format_contend_line(contend_line, sizeof(contend_line), b.pibt_contend, errand) > 0) {
            std::fprintf(stderr, "%s\n", contend_line);
        }
    }
    // N0c (S3b GAP3): the LLLG engagement account of the LAST planned window, next to the
    // PIBT/HOLD lines it explains. ONE window's counters per line (last_lllg_telemetry is
    // per-window, assigned fresh in every plan()), emitted on this summary's cadence, and
    // ONLY when the map resolved the knob ACTIVE: the OFF path gains no line, so the OFF
    // golden and every existing log parser stay untouched. gfc_req is the field the N1
    // engagement gate reads (it must FALL from the 196-200/200 baseline into the
    // motion-only band BEFORE any score is read). Same-thread read: last_lllg_tel_ is
    // written in controller_plan on this thread, exactly like last_pibt_telemetry above.
    if (b.runtime != nullptr) {
        char lllg_line[512];
        if (format_lllg_line(lllg_line, sizeof(lllg_line), b.runtime->small_lllg_active(),
                             b.runtime->last_lllg_outcome(),
                             b.runtime->last_lllg_telemetry()) > 0) {
            std::fprintf(stderr, "%s\n", lllg_line);
        }
    }
    // WHY A ROBOT HAD NO ROUTE -- the two causes that demand OPPOSITE fixes, kept apart.
    // `fallback_rankings` above says a ranking was made against the wall-blind Manhattan bound;
    // this says WHY there was nothing better to rank against. cut = the deadline never reached
    // the robot (fix the BUDGET). failed = the search ran and did not come back (fix the SEARCH).
    // Printed next to the bound it explains, because a counter nobody reads is not a measurement --
    // this campaign has now shipped four verdicts derived from logs whose own gates went ungrepped.
    {
        const long long demand = b.runtime ? b.runtime->route_demand() : 0;
        const long long searched = b.runtime ? b.runtime->route_searched() : 0;
        const long long found = b.runtime ? b.runtime->route_found() : 0;
        // THE LEDGER MUST CLOSE, and it must say so OUT LOUD. searched <= demand and found <=
        // searched are not hopes, they are the arithmetic that makes cut/failed mean anything: if
        // searched ever exceeds demand, `cut` is negative and the split is fiction. Clamping it
        // silently is how a broken decomposition survives -- so the violation is PRINTED, and
        // run_instance.sh fails the run on it, rather than being rounded away to zero.
        const bool closes = searched <= demand && found <= searched;
        const long long cut = demand - searched;
        const long long failed = searched - found;
        const auto share = [demand](long long x) {
            return demand > 0 ? 100.0 * static_cast<double>(x) / static_cast<double>(demand) : 0.0;
        };
        // AND THE SECOND LEDGER, on the same line: of the rankings that ended up on the
        // wall-blind Manhattan bound, how many were blind because the robot had NO ROUTE, and
        // how many because it HAD one and the window's shared d2p budget was already spent.
        // fallback = fb_no_route + fb_budget, exactly, or the split is fiction.
        const long long fb = b.pibt_fallback;
        const long long fb_nr = b.pibt_fb_no_route;
        const long long fb_bg = b.pibt_fb_budget;
        const long long ranks = fb + b.pibt_guide;
        const auto rshare = [ranks](long long x) {
            return ranks > 0 ? 100.0 * static_cast<double>(x) / static_cast<double>(ranks) : 0.0;
        };
        const bool fb_closes = (fb_nr + fb_bg) == fb;
        const long long gw = b.runtime ? b.runtime->guide_windows() : 0;
        const long long gdry = b.runtime ? b.runtime->guide_budget_dry_windows() : 0;
        std::fprintf(stderr,
                     "[ATLAS:ROUTESUPPLY] owner=planner demand=%lld searched=%lld found=%lld "
                     "cut=%lld failed=%lld cut_pct=%.2f failed_pct=%.2f served_pct=%.2f "
                     "route_books=%s fb_no_route=%lld fb_budget=%lld "
                     "fb_no_route_pct=%.2f fb_budget_pct=%.2f fb_books=%s "
                     "d2p_windows=%lld d2p_dry_windows=%lld d2p_dry_pct=%.2f "
                     "d2p_expansions=%lld route_price_builds=%lld route_priced_searches=%lld "
                     "price_route_epochs=%lld gs_sweeps=%lld\n",
                     demand, searched, found, cut, failed, share(cut), share(failed),
                     share(found), closes ? "CLOSED" : "BROKEN", fb_nr, fb_bg,
                     rshare(fb_nr), rshare(fb_bg), fb_closes ? "CLOSED" : "BROKEN",
                     gw, gdry, gw > 0 ? 100.0 * static_cast<double>(gdry) /
                                            static_cast<double>(gw) : 0.0,
                     b.runtime ? b.runtime->guide_expansions() : 0,
                     b.runtime ? b.runtime->route_price_builds() : 0,
                     b.runtime ? b.runtime->route_priced_searches() : 0,
                     b.runtime ? b.runtime->price_route_epochs() : 0,
                     b.runtime ? b.runtime->gs_sweeps() : 0);
    }
    // [ATLAS:LEDGER] AND [ATLAS:CUT] USED TO BE PRINTED HERE, AND THEY ARE GONE FROM THIS FUNCTION.
    // Every field on both is MAIN's -- the conservation ledger, the order's cut decomposition, the
    // barrier count -- and they are now printed by their owner, from MAIN, in print_exec_summary.
    // B3's ExecStatus made the planner's read SAFE; it did not make it the planner's. Deleting the
    // read is what makes the identities eq1/eq2/eq3 assertions about ONE state of ONE owner rather
    // than about whatever the executor happened to be doing while another thread printed it.

    // THE BUDGET WE WERE GIVEN, AND THE BUDGET WE SPENT.
    //
    // busy_after_deadline=0 says only that we did not OVERRUN. It says exactly the same thing about
    // a planner that uses 0.1% of its second as it does about one that uses 99%. And the SCHEDULER
    // shares this window -- same stamp, same budget, up to half the time -- and was never timed at
    // all, so no honest utilisation figure existed. This is that figure.
    //
    // headroom is what a deeper search, more candidates, or a second path could have been paid for
    // with. Atlas is single-threaded end to end, so wall == core-seconds: on a 32-vCPU host the
    // CPU utilisation is `util` divided by 32.
    if (b.window_count > 0) {
        const double budget_us = static_cast<double>(b.budget_ms) * 1000.0;
        const double win_max = static_cast<double>(b.window_us_max);
        const double win_mean = static_cast<double>(b.window_us_sum) /
                                static_cast<double>(b.window_count);
        // THE EXECUTOR'S WALL TIMES ARE NOT ON THIS LINE ANY MORE, AND THAT IS THE HEADLINE.
        // exec_ms_max / exec_ms_mean / exec_ticks are b.exec_us_max / b.exec_us_sum / b.exec_ticks,
        // written by MAIN in the ScopeTimer at the top of controller_next_command and read LIVE from
        // this thread -- a mixed record AND a race, on the one line R1's reporter reads to prove the
        // executor is a DIFFERENT CLOCK from the planning budget. They are on [ATLAS:EXECWALL] now,
        // emitted by MAIN. `threads=1` STAYS: it is a string literal about the CONTROLLER's own
        // parallelism, it is the planner's to state, and R1 anchors `threads=` to this record on
        // purpose so a host's `nproc=32` in the same log can never be read as Atlas engagement.
        std::fprintf(stderr,
                     "[ATLAS:WALL] owner=planner budget_ms=%lld windows=%lld "
                     "sched_ms_max=%.1f sched_ms_mean=%.1f "
                     "plan_ms_mean=%.1f "
                     "window_ms_max=%.1f window_ms_mean=%.1f "
                     "util_max=%.3f util_mean=%.3f headroom_ms_mean=%.1f threads=1 "
                     "depth_mean=%.2f depth_max=%lld drain_permille_mean=%.0f "
                     "prio_urgency_mean=%.1f prio_urgency_max=%lld dead_end_bumps=%lld "
                     "prio_escalations=%lld prio_escalation_rate=%.4f\n",
                     b.budget_ms, b.window_count,
                     static_cast<double>(b.sched_us_max) / 1000.0,
                     b.sched_calls > 0 ? static_cast<double>(b.sched_us_sum) /
                                             static_cast<double>(b.sched_calls) / 1000.0
                                       : 0.0,
                     static_cast<double>(b.plan_us_sum) /
                         static_cast<double>(b.window_count) / 1000.0,
                     win_max / 1000.0, win_mean / 1000.0,
                     budget_us > 0 ? win_max / budget_us : 0.0,
                     budget_us > 0 ? win_mean / budget_us : 0.0,
                     (budget_us - win_mean) / 1000.0,
                     static_cast<double>(b.depth_sum) / static_cast<double>(b.window_count),
                     b.depth_max,
                     static_cast<double>(b.empty_permille_sum) /
                         static_cast<double>(b.window_count),
                     b.runtime != nullptr ? b.runtime->prio_urgency_mean() : 0.0,
                     b.runtime != nullptr ? b.runtime->prio_urgency_max() : 0LL,
                     b.runtime != nullptr ? b.runtime->dead_end_bumps() : 0LL,
                     b.runtime != nullptr ? b.runtime->prio_escalations() : 0LL,
                     (b.runtime != nullptr && b.runtime->prio_urgency_n() > 0)
                         ? static_cast<double>(b.runtime->prio_escalations()) /
                               static_cast<double>(b.runtime->prio_urgency_n())
                         : 0.0);
    }

    // [ATLAS:STARVE_ORIGIN] AND [ATLAS:STARVE_OPP] ARE GONE FROM THIS FUNCTION -- see
    // print_exec_summary. THE eq5 NEGATIVE RESIDUE WAS BUILT HERE, AND IT IS ARITHMETIC, NOT A
    // HYPOTHESIS. MAIN increments b.m0 (b.m0.add) and b.starve_opportunity[] in the SAME block on
    // the SAME robot-tick, inside controller_next_command. This function latched
    // `starved = b.m0.count(kStarved)` FIRST and summed the buckets AFTER, so every kStarved MAIN
    // landed BETWEEN THE TWO READS raised the bucket sum without raising the `starved` already in
    // hand -- and `residue = starved - qsum` went NEGATIVE with not one robot-tick lost. 21 committed
    // logs carry it. Two reads of one owner's ledger from a thread that is not the owner is the
    // whole mechanism, and the only fix is that the owner does the reading.

    // AXIS 2, THE OTHER HALF -- and the actual ceiling on P1. `retainable` says the cut suffix
    // was still legal next window; it does NOT say that keeping it would save anything. What P1
    // saves is the SEARCH. So here is what that search really costs the robots the order cut --
    // beside the same figure for the robots it did not, because a number with no control group
    // cannot be wrong.
    if (b.runtime != nullptr) {
        const long long cl = b.runtime->research_cut_lookups();
        const long long ol = b.runtime->research_other_lookups();
        std::fprintf(stderr,
                     "[ATLAS:RESEARCH] owner=planner cut_lookups=%lld cut_misses=%lld "
                     "cut_expansions=%lld "
                     "cut_us=%lld other_lookups=%lld other_misses=%lld other_expansions=%lld "
                     "other_us=%lld cut_miss_rate=%.4f other_miss_rate=%.4f\n",
                     cl, b.runtime->research_cut_misses(), b.runtime->research_cut_expansions(),
                     b.runtime->research_cut_us(), ol, b.runtime->research_other_misses(),
                     b.runtime->research_other_expansions(), b.runtime->research_other_us(),
                     cl > 0 ? static_cast<double>(b.runtime->research_cut_misses()) /
                                  static_cast<double>(cl)
                            : 0.0,
                     ol > 0 ? static_cast<double>(b.runtime->research_other_misses()) /
                                  static_cast<double>(ol)
                            : 0.0);
    }
    // [ATLAS:M0], [ATLAS:SHADOW] and [ATLAS:FLEET] ARE GONE FROM THIS FUNCTION. All three are
    // MAIN's, and print_exec_summary prints them. FLEET is the one worth naming twice: its mixing
    // was a WRITE, not a read. sample_no_progress() was called from controller_plan, so the PLANNER
    // wrote no_progress_share_max_ into a FleetUtilization whose other seven counters MAIN was
    // incrementing every tick -- and to compute it, it READ MAIN's live ticks_since_motion_[]. One
    // line, one owner per gate. sample_no_progress() is MAIN's now.

    // THE ROUTE PRICE. `legs`, `shortest`, `forwards` and `detour` HAVE LEFT THIS LINE: they are
    // b.eff_legs / b.eff_sum_shortest / b.eff_sum_forwards, MAIN-owned errand-leg accumulators
    // written in apply_errand_legs and in the fleet loop, and they now ride [ATLAS:ROUTELEG]. What
    // is left is the planner's own ControllerRuntime pricing state, and every field of it is
    // written on this thread.
    std::fprintf(stderr,
                 "[ATLAS:ROUTE] owner=planner "
                 "price_eligible=%d price_epochs_started=%lld price_epochs_published=%lld "
                 "price_goals_ready=%lld price_goals_swapped=%lld "
                 "price_robot_coverage=%.3f price_goal_coverage=%.3f "
                 "price_epoch_age=%lld price_abandoned=%lld price_total=%lld "
                 "field_bytes_peak=%lld prewarm_expansions=%lld unpriced_paths=%lld "
                 "active_goals=%lld demand_per_goal=%.1f settle_rate=%.0f "
                 "goal_lifetime_w=%.1f epoch_work=%lld windows_to_coverage=%.0f\n",
                 b.runtime && b.runtime->price_eligible() ? 1 : 0,
                 b.runtime ? b.runtime->price_epochs_started() : 0,
                 b.runtime ? b.runtime->price_epochs_published() : 0,
                 b.runtime ? b.runtime->price_goals_ready() : 0,
                 b.runtime ? b.runtime->price_goals_swapped() : 0,
                 b.runtime ? b.runtime->price_robot_coverage() : 0.0,
                 b.runtime ? b.runtime->price_coverage() : 0.0,
                 b.runtime ? b.runtime->price_epoch_age() : 0,
                 b.runtime ? b.runtime->price_epochs_abandoned() : 0,
                 b.runtime ? b.runtime->price_total() : 0,
                 b.runtime ? b.runtime->price_field_bytes_peak() : 0,
                 b.runtime ? b.runtime->prewarm_expansions() : 0,
                 b.runtime ? b.runtime->unpriced_paths() : 0,
                 b.runtime ? b.runtime->active_goals() : 0,
                 b.runtime ? b.runtime->demand_per_goal() : 0.0,
                 b.runtime ? b.runtime->settle_rate_per_window() : 0.0,
                 b.runtime ? b.runtime->goal_lifetime_windows() : 0.0,
                 b.runtime ? b.runtime->epoch_work() : 0,
                 b.runtime ? b.runtime->windows_to_coverage() : 0.0);
    // S0e. A PROPOSAL IS NOT AN EFFECT. `proposed` is what the scheduler wanted; `applied` is what
    // the transaction let through; `moved` is how many tasks actually changed hands. A proposal the
    // transaction rejects is planner work spent on nothing, and only `moved` ever changed anything
    // a robot does. Every rejection is named, because "it did not fire" and "it fired and was
    // refused six thousand times" are different mechanisms wearing the same number.
    //
    // `barrier_stops` HAS LEFT THIS LINE. It is MAIN's (incremented inside next_command) and it
    // travelled here on the ExecStatus snapshot, so it was never a race -- it was simply the wrong
    // owner's number on the planner's line, and "safe" is not the bar. It is on [ATLAS:LEDGER] now,
    // beside the other counters MAIN keeps about what the barrier did.
    if (b.runtime && b.runtime->reassign_pct() > 0) {
        std::fprintf(stderr,
                     "[ATLAS:REASSIGN] owner=planner eligible=%lld proposed=%lld tx=%lld "
                     "applied=%lld moved=%lld rej_stale=%lld rej_opened=%lld "
                     "rej_slot=%lld rej_dup=%lld rej_owner=%lld rej_suffix=%lld\n",
                     b.runtime->reassign_eligible(), b.runtime->reassign_proposed(),
                     b.reassign_tx, b.reassign_applied, b.reassign_moved,
                     b.reassign_rejected[1], b.reassign_rejected[2], b.reassign_rejected[3],
                     b.reassign_rejected[4], b.reassign_rejected[5], b.reassign_rejected[6]);
    }
}

// ============================ MAIN'S RECORD (N2) ==============================================
// EVERY COUNTER READ BELOW IS WRITTEN BY THE THREAD THAT IS READING IT. That is the entire design,
// and it is the reason there is not one lock, atomic, or snapshot-for-safety in this function.
//
// CALLED FROM: controller_next_command (MAIN, on MAIN's TICK cadence) and the exit hook (MAIN,
// after simulate() has returned). Never from controller_plan. Never from the planner thread.
//
// AND IT IS CALLED FROM OUTSIDE THE ScopeTimer THAT TIMES THE TICK. controller_next_command's
// _exec_timer wraps the whole call and commits into b.exec_us_sum / b.exec_us_max / b.exec_ticks --
// the counters [ATLAS:EXECWALL] below REPORTS. Emitting from inside that scope would bill the print
// into the number the print is about: the instrument would be measuring itself.
//
// "ZERO ADDED SYNCHRONISATION" IS NOT "ZERO COST", AND THE COST IS MEASURED -- AGAINST THE FILE*
// THIS FUNCTION ACTUALLY WRITES TO, WHICH THE FIRST MEASUREMENT WAS NOT.
//
// The number that used to stand here was 5.9 us/block, and it was benchmarked against a BUFFERED
// fopen'd FILE*. Every fprintf below goes to `stderr`, and stderr is UNBUFFERED: each one is a
// write(2). The benchmark never entered the path it was costing -- the same failure this whole node
// exists to delete, in miniature. Re-measured on the SAME byte stream, the real renderers, and a
// real on-disk file (tools/../scratch observer_effect2.cpp; 2000 blocks per arm):
//
//     UNBUFFERED stderr (the real path)   37.8 us/block @40 robots   40.2 us/block @3600
//     BUFFERED FILE*    (the old number)   6.6 us/block               6.5 us/block     -> 5.7-6.1x
//
// THE CONCLUSION SURVIVES AND THE FIGURE DOES NOT. MAIN emits on a 256-tick cadence, so a 3000-tick
// maze run emits 13 blocks = 0.49 ms of wall across an episode that takes tens of seconds (0.6% of
// the executor's ~86 ms of measured tick wall on maze). Negligible -- but negligible as a MEASURED
// quantity, not as an assumed one, and 6x is the distance between the two.
//
// AND exec_ms_* CANNOT SEE THIS COST, so it must never be used to audit it. This function is called
// from controller_next_command AFTER next_command_timed returns -- i.e. after the ScopeTimer has
// destructed and already committed b.exec_us_sum / b.exec_us_max / b.exec_ticks. That is the correct
// engineering choice (an instrument that bills its own printing into the number it prints is
// measuring itself) and it has an audit consequence: a before/after comparison of exec_ms_mean /
// exec_ms_max shows ~zero change NOT because the print is free but because the counters are
// STRUCTURALLY BLIND to it. Anyone who "verifies" this cost through exec_ms_* has measured nothing
// and will report a false zero. The cost is out-of-band, and the figure above is the out-of-band
// measurement.
//
// The cost that CAN move exec_ms_* is the other one, and it is stated where it is paid: see the
// sample_no_progress() call in next_command_timed.
//
// THE ONE THING THAT LOOKS LIKE SYNCHRONISATION AND IS NOT: acquire_exec_status(). MAIN PUBLISHED
// that snapshot itself, at the bottom of the tick that just ended -- it is MAIN reading back its own
// last quiescent commit, on MAIN, through a handle that already existed. No edge is added; the
// alternative would be re-opening the private live accessors B3 closed, which is the defect.
void print_exec_summary(const BridgeState& b) {
    // THE EXECUTOR'S CLOCK, ON ITS OWN LINE. It was on [ATLAS:WALL], next to the planner's window
    // times, which is a category error twice over: MAIN writes these three inside the ScopeTimer at
    // the top of controller_next_command (so the planner was reading them live -- a race), and the
    // executor tick is NOT a term in the planning budget (so a reader who summed the line got
    // arithmetic about nothing). R1's reporter has always insisted on that second point by
    // convention; the split makes it structural. `final=` says which record this is, so a reader
    // never has to find the end of a run by position.
    std::fprintf(stderr,
                 "[ATLAS:EXECWALL] owner=main clock=execution_tick final=%d "
                 "exec_ms_max=%.3f exec_ms_mean=%.4f exec_ticks=%lld\n",
                 b.m0_final ? 1 : 0,
                 static_cast<double>(b.exec_us_max) / 1000.0,
                 b.exec_ticks > 0 ? static_cast<double>(b.exec_us_sum) /
                                        static_cast<double>(b.exec_ticks) / 1000.0
                                  : 0.0,
                 b.exec_ticks);

    // P10: THE ACCOUNTING MUST CLOSE before any lever is named. Every motion the planner PUBLISHED
    // ends in exactly one place. Without this, "the fleet is starved" names a symptom, not a defect.
    //
    // eq1: every published motion is rejected (which now INCLUDES the order's cut) or staged.
    // eq2: every staged motion completed, was superseded, or is still resident. If either fails, a
    //      motion vanished and no conclusion drawn from these numbers is worth anything.
    //
    // ONE ExecStatus, from MAIN's own last quiescent commit. Five of these are cumulative counters
    // and `in_queue` is an instantaneous WALK of the staged queues; sampled at six different instants
    // of a live tick they describe a state that never existed, and eq2 can fail -- NEGATIVELY -- with
    // no motion lost at all. 25 committed logs carry that failure.
    const std::shared_ptr<const ExecStatus> es =
        b.exec_runtime ? b.exec_runtime->acquire_exec_status()
                       : std::shared_ptr<const ExecStatus>();
    if (es != nullptr) {
        std::fprintf(stderr,
                     "[ATLAS:LEDGER] owner=main published=%lld rejected=%lld (order_cut=%lld) "
                     "staged=%lld completed=%lld superseded=%lld in_queue=%lld "
                     "eq1=%d eq2=%d order_stops=%lld barrier_stops=%lld build_us=%lld gate_us=%lld "
                     "exec_snapshot=%lld\n",
                     es->published_visits, es->rejected_at_adoption, es->order_truncated,
                     es->newly_staged, es->completed, es->superseded_unstarted, es->in_queue,
                     es->eq1() ? 1 : 0, es->eq2() ? 1 : 0, es->order_stops, es->barrier_stops,
                     es->order_build_us, es->order_gate_us, es->snapshot_id);

        // M0-cut v2 -- THE CAUSAL LEDGER. Every cut motion, attributed to the ROOT of the chain that
        // took it, in the SAME UNIT as order_cut, after the committed floor.
        //
        // eq3 IS THE WHOLE POINT. v1 counted cut ROBOT-WINDOWS against an order_cut denominated in
        // MOTIONS and closed to 52-74%; a third to a half of every cut went unattributed and every
        // share quoted was a share of the wrong denominator. A decomposition that does not close
        // cannot refuse a node -- and one was refused on it. If eq3=0, nothing on this line means
        // anything. `cut` is the SAME order_truncated printed above, from the SAME snapshot, or eq3
        // would be an identity between two different states of the executor.
        const long long cut = es->order_truncated;
        std::fprintf(stderr,
                     "[ATLAS:CUT] owner=main cut_motions=%lld eq3=%d residue=%lld oversupply=%lld "
                     "contended=%lld no_supply=%lld turning_root=%lld held_root=%lld "
                     "unknown=%lld retainable=%lld\n",
                     cut, es->eq3() ? 1 : 0, cut - es->cut_sum(), es->cut_oversupply,
                     es->cut_contended, es->cut_no_supply, es->cut_turning_root, es->cut_held_root,
                     es->cut_unknown, es->retainable_motions);
    }

    // WHY THE FLEET STARVED. STARVED is the largest loss class on three of six maps, and its
    // definition is exact: the planner PRODUCED a motion and nothing was staged -- supply destroyed
    // in transit. eq4/eq5 close these against M0's own starved count; without them, "starved is 26%"
    // names a symptom and no owner.
    //
    // THE ONE READ OF b.m0.count(kStarved), SHARED BY BOTH LEDGERS. MAIN increments b.m0 and
    // b.starve_opportunity[] in the same block on the same robot-tick, so a reader that latches
    // `starved` and then sums the buckets is comparing two instants -- and gets a NEGATIVE residue
    // with nothing lost. On this thread there is no second instant: nothing can increment either
    // counter between these lines, because the only thing that increments them is the thread
    // executing them.
    //
    // AND EACH LEDGER IS ONE STRING, EMITTED WITH ONE fprintf. It used to be 16 fprintf calls with
    // the newline only on the last one -- and the FILE lock is held per CALL, not per LINE. MAIN
    // prints these from the tick path while the PLANNER prints its heartbeat from controller_plan,
    // both to unbuffered stderr, so the planner's whole record landed INSIDE main's, mid-bucket:
    //
    //   [ATLAS:STARVE_ORIGIN] owner=main starved=0 eq4=1 ... superseded=0[ATLAS:PLAN] owner=planner
    //   cycles=960 busy_after_deadline=0 ...
    //
    // ONE LINE, TWO OWNERS, with main's ledger truncated on the wire -- the very thing this node
    // exists to delete, arriving through the I/O layer rather than through a shared counter. The
    // telemetry-ownership gate caught it on the real bridge TU. telemetry/starve_line.h renders each
    // record whole, in a stack buffer, and a unit test can call it -- the same discipline m0_line.h
    // and fleet_line.h already keep, and now for a demonstrated reason.
    {
        const long long starved = b.m0.count(LossClass::kStarved);

        // LEDGER 1 -- THE ORIGIN. What emptied the queue. eq4 closes it against M0's own count.
        char sbuf[telemetry::kStarveLineCap];
        const int ow = telemetry::format_starve_origin_line(sbuf, sizeof(sbuf), starved,
                                                            b.starve_origin);
        if (ow > 0) {
            std::fprintf(stderr, "%s\n", sbuf);
        } else {
            // A truncated starvation ledger is not a shorter one, it is a wrong one.
            std::fprintf(stderr,
                         "[ATLAS:STARVE_ORIGIN] owner=main TRUNCATED -- line did not fit; no origin "
                         "buckets were emitted for this summary\n");
        }

        // LEDGER 2 -- THE OPPORTUNITY, and it is the ONLY headroom. Every starved tick's RETAINED
        // FRONT was run through the exact certificate and the order gate; `would_go` is the count
        // that would ACTUALLY have reached the executor. A cause is not a recoverable amount --
        // the permanent-blocker fixture proves the two come apart -- and `probe=0` means the
        // probe never ran, so a zero here is NOTHING, not a null.
        const int qw = telemetry::format_starve_opp_line(sbuf, sizeof(sbuf), b.starve_probe_on,
                                                         starved, b.starve_opportunity);
        if (qw > 0) {
            std::fprintf(stderr, "%s\n", sbuf);
        } else {
            std::fprintf(stderr,
                         "[ATLAS:STARVE_OPP] owner=main TRUNCATED -- line did not fit; no "
                         "opportunity buckets were emitted for this summary\n");
        }
    }

    // M0: THE EXCLUSIVE HEADROOM WATERFALL. Every non-delay robot-tick, attributed to exactly one
    // owner. `exclusive=1` is not decoration -- if the classes do not sum to the total then none of
    // these shares mean anything and no node may be opened on them.
    //
    // AND exclusive() IS THE WEAKEST DETECTOR IN THE TREE, so its passing here means something it
    // never meant before. It compares the buckets to total_ INSIDE the ledger, at one instant, and a
    // TORN READ of a perfectly consistent ledger passes it: two committed [ATLAS:M0] lines print
    // sum(_n) != ticks WITH exclusive=1, and the delta is exactly the number of m0.add() calls MAIN
    // landed between the planner's read of total_ and its read of the buckets. On this thread the
    // reads cannot be torn, because the writer is the reader.
    {
        // The line is built by atlas/telemetry/m0_line.h, which a unit test can call and does: it
        // names itself final/heartbeat, carries its own coverage gate, and prints an INTEGER count
        // per class alongside the (unchanged) shares. An fprintf here would be a line no test can
        // see -- which is how the window-288 heartbeat became an episode total.
        char m0_line[2048];
        const int written = format_m0_line(m0_line, sizeof(m0_line), b.m0, b.m0_final);
        if (written > 0) {
            std::fprintf(stderr, "%s\n", m0_line);
        } else {
            // A truncated ledger line is not a short ledger line, it is a wrong one. Say so
            // instead of publishing half of it for a parser to read as the whole.
            std::fprintf(stderr,
                         "[ATLAS:M0] owner=main summary=%s TRUNCATED -- line did not fit; no M0 "
                         "numbers were emitted for this summary\n",
                         b.m0_final ? "final" : "heartbeat");
        }

        // A-LITE, DEFAULT-OFF. One EXCLUSIVE AGGREGATE, never a per-tick log: for each robot-tick,
        // which of the executor's six decisions produced its command, what M0 booked it as, and
        // what the NEXT protected observation actually confirmed. The final tick's decisions have
        // no next observation and are reported as `pending_final`, not guessed. `unclassified` must
        // be 0: a cross-tab that lost robot-ticks is not a cross-tab that found nothing there.
        if (b.shadow_on) {
            const long long episode = b.m0.expected_ticks();
            std::fprintf(stderr,
                         "[ATLAS:SHADOW] owner=main summary=%s total=%lld pending_final=%lld "
                         "unclassified=%lld closes=%d go_motion_protected_empty=%lld "
                         "go_motion_protected_present=%lld motion_booked_not_executed_delayed=%lld "
                         "motion_booked_not_executed_stopped=%lld\n",
                         b.m0_final ? "final" : "heartbeat", b.shadow.total(),
                         b.shadow.pending_final(), b.shadow.unclassified(episode),
                         b.shadow.closes(episode) ? 1 : 0,
                         b.shadow.go_motion_protected_empty(),
                         b.shadow.go_motion_protected_present(),
                         b.shadow.motion_not_executed_delayed(),
                         b.shadow.motion_not_executed_not_delayed());
            for (int si = 0; si < static_cast<int>(ExecShape::kCount); ++si) {
                for (int mi = 0; mi < static_cast<int>(LossClass::kCount); ++mi) {
                    for (int oi = 0; oi < static_cast<int>(Observed::kCount); ++oi) {
                        const ExecShape sh = static_cast<ExecShape>(si);
                        const LossClass m0c = static_cast<LossClass>(mi);
                        const Observed ob = static_cast<Observed>(oi);
                        const long long v = b.shadow.cell(sh, m0c, ob);
                        if (v == 0) continue;   // only the cells that exist
                        std::fprintf(stderr,
                                     "[ATLAS:SHADOW:CELL] owner=main decision=%s m0=%s observed=%s "
                                     "n=%lld\n",
                                     exec_shape_name(sh), loss_class_name(m0c),
                                     observed_name(ob), v);
                    }
                }
            }
        }
    }

    // THE DETOUR FACTOR, ON ITS OWN LINE. A forward move is "productive" even when it is the 800th
    // on a journey that needed 350, so the seven time classes cannot see route quality at all. This
    // can: it is the ratio of forwards actually spent to the shortest distance that was available,
    // over completed errand legs. Every term is MAIN's -- b.eff_sum_forwards is incremented in the
    // fleet loop, b.eff_legs and b.eff_sum_shortest are banked in apply_errand_legs -- and it used
    // to be printed on [ATLAS:ROUTE] beside the planner's pricing counters.
    {
        const double detour =
            b.eff_sum_shortest > 0
                ? static_cast<double>(b.eff_sum_forwards) /
                      static_cast<double>(b.eff_sum_shortest)
                : 0.0;
        std::fprintf(stderr,
                     "[ATLAS:ROUTELEG] owner=main legs=%lld shortest=%lld forwards=%lld "
                     "detour=%.3f\n",
                     b.eff_legs, b.eff_sum_shortest, b.eff_sum_forwards, detour);
    }

    // THE FLEET LIVENESS GATE. Built by atlas/telemetry/fleet_line.h, which a unit test can call and
    // does. BOTH gates on this line are MAIN's now: GATE_starved always was, and GATE_no_progress
    // became MAIN's when sample_no_progress() moved into controller_next_command. Before that the
    // planner WROTE no_progress_share_max_ from its own thread while reading MAIN's live
    // ticks_since_motion_[] -- a race in both directions, printing two owners' verdicts side by side.
    if (b.fleet != nullptr) {
        char fleet_line[1024];
        const int fw = format_fleet_line(fleet_line, sizeof(fleet_line), *b.fleet, b.fleet_bars);
        if (fw > 0) {
            std::fprintf(stderr, "%s\n", fleet_line);
        } else {
            std::fprintf(stderr,
                         "[ATLAS:FLEET] owner=main TRUNCATED -- no fleet numbers were emitted\n");
        }
    }
}

// ============================ THE COMMAND-PLANE PUBLISH (B3) ==================================
// PLANNER THREAD. Build the window's CommandInputs COMPLETE, then hand it over in one release.
//
// Every field is a VALUE, deep-copied out of planner-owned storage: the snapshot must not alias
// anything the planner can later free or rewrite, or it would be the same defect wearing a
// different type. (b.runtime->errand_flags() &c. return const refs into ControllerRuntime state
// the NEXT window will overwrite; copying is the point, not an inefficiency.)
//
// Called from exactly one place -- controller_plan -- and called there unconditionally, ON EVERY
// EXIT PATH, by the scope guard below.
namespace {

void publish_command_inputs(BridgeState& b, int n) {
    if (!b.exec_runtime) return;
    const std::size_t nn = static_cast<std::size_t>(n < 0 ? 0 : n);

    auto in = std::make_shared<CommandInputs>();
    in->snapshot_id = ++b.cmd_snapshot_id;
    in->robot_count = n;

    // THE COMMAND DATUM: the whole fleet's accepted assignment generations, as one value.
    in->accepted_asg_gen = b.asg_accepted;
    in->accepted_asg_gen.resize(nn, 0);

    if (b.runtime) {
        in->disposition = b.runtime->plan_disposition();
        in->errand_flags = b.runtime->errand_flags();
        in->errand_cell = b.runtime->errand_cells();
        in->errand_shortest = b.runtime->errand_shortest();
    }
    in->disposition.resize(nn, PlanDisposition::kNoErrand);
    in->errand_flags.resize(nn, 0);
    in->errand_cell.resize(nn, -1);
    in->errand_shortest.resize(nn, -1);

    b.exec_runtime->publish_command_inputs(std::move(in));
}

// ============================ AND IT IS PUBLISHED ON EVERY EXIT PATH ==========================
// A SCOPE GUARD, not a call at the bottom of the function, because a call at the bottom of the
// function is not unconditional and the file said it was.
//
// The publish sat after controller_plan's try/catch, with a comment explaining that a planning
// FAILURE must never strand a barrier the SCHEDULE raised. Being outside the try/catch defends
// against a THROW. It does not defend against a `return`, and controller_plan has two of them
// above that point: the not-initialized/degraded guard, and -- the one that fires in practice --
// the LATE WINDOW path, where the scheduler has eaten the shared budget before the planner entry
// is even reached (observed: late_windows=1 in a 299-cycle maze run).
//
// That is precisely the hazard the comment feared. controller_schedule runs FIRST in the window
// and has NO deadline guard on its reassignment block: it can apply the transaction, write
// b.asg_accepted, and then controller_plan can bail late -- leaving the accepted generation
// unpublished while the framework goes ahead and applies the new schedule
// (task_manager.set_task_assignment). The barrier would not rise, and the released robot would
// drain its unstarted queue toward an errand it no longer owns. It is also a REGRESSION against
// the racy predecessor, which wrote the generation straight into execution state from
// controller_schedule and therefore raised the barrier even when the plan bailed. Fixing a race by
// dropping the safety datum it carried is not a fix.
//
// So the publish is bound to the SCOPE, and no future early return can skip it.
struct CommandInputsPublishGuard {
    BridgeState& b;
    int n;
    ~CommandInputsPublishGuard() noexcept {
        // A destructor that throws during unwinding calls std::terminate. Nothing in
        // publish_command_inputs is expected to throw except a bad_alloc from the snapshot's
        // vectors, and a dead process publishes no commands at all -- so it is contained here.
        try {
            publish_command_inputs(b, n);
        } catch (...) {
            std::fprintf(stderr,
                         "[ATLAS] command-input publish failed; the executor keeps the previous "
                         "complete snapshot (no barrier is invented, none is dropped)\n");
        }
    }
};

}  // namespace

// -----------------------------------------------------------------------------
void controller_plan(SharedEnvironment* env, int time_limit, Plan& plan) {
    // PLANNER THREAD -- and the one that is STILL RUNNING when simulate() returns.
    QuiesceScope _quiesce_guard(bridge().quiesce);
    BridgeState& b = bridge();
    const int n = env->num_of_agents;
    plan.actions.assign(static_cast<std::size_t>(n), {});  // Atlas-safe default: all wait
    // THE COMMAND-PLANE PUBLISH. Here, and nowhere else -- but on EVERY exit path, including the
    // two early returns below and the late-window bail. Declared BEFORE the first return, so the
    // guard's destructor is the last thing that happens in this function whatever the function
    // decides to do. See the type above for why a call at the bottom was not enough.
    //
    // Entry::compute calls scheduler->plan() and THEN planner->plan() on this one thread
    // (src/Entry.cpp:22-31), so publishing anywhere EARLIER -- in controller_schedule, or in the
    // gap between the two -- would let MAIN observe a HALF WINDOW: a schedule from window N+1 with
    // a plan from window N. That hybrid is exactly what sank the reverted R2 lock attempt, and the
    // test written alongside it could not catch it because it never entered the gap. The window's
    // one publish therefore happens at its END, and it happens.
    CommandInputsPublishGuard _publish_guard{b, n};
    if (!b.initialized || b.degraded || !b.runtime) return;
    try {
        // R2: the ONE absolute deadline from the real time_limit ARG, resolved
        // BEFORE any planner-side work. The framework stamps plan_start_time ONCE
        // per planning WINDOW (CompetitionSystem :225) and runs the SCHEDULER entry
        // then this entry against that one stamp, so on a heavy-scheduler map the
        // window can already be spent here. FAIL CLOSED (owner finding 1, iron-mini):
        // starting NO work -- not even the snapshot deep copy -- is the §8.1-correct
        // response; the window is counted as late_windows (an honest diagnostic,
        // distinct from busy_after_deadline = real work crossing the hard line).
        const Deadline dl = planner_deadline_now(env, time_limit);
        if (dl.expired()) {
            b.late_windows += 1;
            if (b.late_windows == 1 || (b.late_windows % 256) == 0) {
                // owner=planner. THIS RECORD HAD NO OWNER TOKEN AT ALL, and the gate did not see it:
                // it fires only when a window is ALREADY SPENT at the planner entry, which never
                // happens under a production budget, so it never appeared in the phase A1 judges. A
                // record that only exists under load is exactly the one nobody checks -- so A1 now
                // scans EVERY captured record, including the concurrent phase, for the owner token.
                std::fprintf(stderr,
                             "[ATLAS:PLAN] owner=planner late_window=%lld (shared window spent "
                             "before the planner entry; no work started)\n",
                             b.late_windows);
            }
            return;  // plan.actions is already the all-wait shape
        }

        const long long us0 = now_micros();
        const long long t0 = steady_clock_millis();
        const EpisodeSnapshot snap = build_snapshot_from_env(env);
        // R1 (finding 2): compose the routed assignment AT PLAN TIME from THIS fresh
        // snapshot + the published patch (each entry re-qualified against the fresh
        // observation). A locked robot that completed after the schedule-time
        // snapshot is -1 here, exactly as the framework will accept it. Before the
        // first schedule() the composition is the fresh accepted schedule (locks
        // only; all -1 at episode start -> all wait, unchanged behaviour).
        const AssignmentGeneration asg = b.runtime->compose_assignment(snap);

        // R4 ROLLING HORIZON (recovery §4.7). The prefix depth is DERIVED from the
        // communication cadence -- how many d-tick actions span one planning window --
        // never hardcoded, so a robot's staged queue does not run dry before the next
        // plan is adopted. The adaptive-drain ramp on top of the derived minimum is the
        // per-map DEFAULT-OFF knob (b.horizon, set at init from the per-map default hook);
        // the drain-pressure input is the share of robots whose staged queue is currently
        // empty (the planner observes it directly on env->staged_actions -- same thread,
        // no race). When adaptive is OFF the depth is exactly the derived minimum clamped
        // to [1, cap].
        const int min_actions = framework_window_actions(
            env->min_planner_communication_time, env->action_time,
            std::max(1, env->max_counter));
        int empty_robots = 0;
        for (int r = 0; r < n && r < static_cast<int>(env->staged_actions.size()); ++r) {
            if (env->staged_actions[static_cast<std::size_t>(r)].empty()) ++empty_robots;
        }
        const int empty_permille = n > 0 ? (empty_robots * 1000) / n : 0;
        const int horizon = b.horizon.resolve(min_actions, empty_permille);
        b.depth_sum += horizon;
        b.depth_max = std::max<long long>(b.depth_max, horizon);
        b.empty_permille_sum += empty_permille;

        // FEED THE GATE, from the fleet's OWN measured starvation -- the same number the named
        // GATE_starved liveness gate is judged on, not a proxy for it. Handed in BEFORE plan(), so
        // the window that opens the gate is the first window that is priced. A gate nobody feeds is
        // a gate that never opens, and this campaign has shipped four knobs that reached the binary
        // and moved nothing.
        //
        // FROM THE SNAPSHOT, NOT FROM MAIN'S LIVE LEDGER (N2). This used to be
        // `b.fleet->starved_share()` -- a call from THIS thread that divides starved_ticks_ by
        // errand_ticks_, two counters MAIN increments on every robot on every tick. ThreadSanitizer
        // named both loads on the real bridge, and it is the ONE main-owned read in this file that
        // could not simply be deleted: it does not print a number, it opens a gate. So MAIN computes
        // it and publishes it (controller_next_command -> publish_exec_status), and the planner reads
        // the value from the same immutable snapshot it already trusts for the executor's ledger.
        //
        // This is the ONE acquire in the planner's window, and it is a DECISION, not telemetry --
        // the same standing as controller_schedule's. print_plan_summary has none.
        if (b.exec_runtime) {
            const std::shared_ptr<const ExecStatus> es = b.exec_runtime->acquire_exec_status();
            if (es) b.runtime->observe_fleet_starvation(es->fleet_starved_share);
        }
        const PlanGeneration pg = b.runtime->plan(snap, asg, dl, horizon);
        const long long t1 = steady_clock_millis();
        const long long us1 = now_micros();
        b.plan_cycles += 1;
        // busy_after_deadline counts REAL WORK CROSSING the hard line: the call
        // began before it (the entry guard above already fail-closed an
        // already-spent window) and returned past it. The measured span now also
        // covers the snapshot deep copy + assignment compose -- planner-side work
        // that used to run unmeasured before t0.
        if (t0 < dl.hard_deadline_tick() && t1 >= dl.hard_deadline_tick()) {
            b.busy_after_deadline += 1;
        }
        b.plan_latency_ms_max = std::max(b.plan_latency_ms_max, t1 - t0);
        // THE WINDOW, WHOLE. The scheduler and the planner are anchored to ONE stamp and share ONE
        // budget, so the only honest utilisation figure is their SUM.
        b.plan_us_sum += (us1 - us0);
        const long long window_us = b.sched_us_this_window + (us1 - us0);
        b.window_us_max = std::max(b.window_us_max, window_us);
        b.window_us_sum += window_us;
        b.window_count += 1;
        b.sched_us_this_window = 0;
        // R6 deliverable 2: the per-call planner wall-time streaming percentiles
        // (p50/p95/p99). O(1)-memory histogram; planner-thread-only writer.
        b.plan_latency_us.record(us1 - us0);
        b.last_tier = b.runtime->last_plan_tier();
        b.cand_evaluated = b.runtime->candidates_evaluated();
        b.astar_expansions = b.runtime->astar_expansions();
        b.cache_hits = b.runtime->route_cache_hits();
        b.cache_misses = b.runtime->route_cache_misses();

        // R5: joint-liveness repair engagement + the all-W fixed-point EXIT metric
        // (recovery §4.8 deliverable 5). all_wait_streak() is the consecutive count of
        // all-wait-with-work planning windows; its running MAX is the R5 exit signal.
        {
            const RepairTelemetry& rt = b.runtime->last_repair_telemetry();
            b.repair_exact_inv += rt.exact_invocations;
            b.repair_repaired += rt.components_repaired_exact;
            b.repair_unresolved += rt.components_unresolved;
            b.repair_inheritance += rt.inheritance_events;
            b.all_wait_streak_max =
                std::max(b.all_wait_streak_max, b.runtime->all_wait_streak());
            // R5 global-reroute engagement (cumulative counters on the runtime).
            b.reroute_attempts = b.runtime->reroute_attempts();
            b.reroutes_engaged = b.runtime->reroutes_engaged();
        }

        // P6: the joint layer's own account of this window.
        {
            const PibtTelemetry& pt = b.runtime->last_pibt_telemetry();
            b.pibt_pushes += pt.pushes;
            b.pibt_push_failures += pt.push_failures;
            b.pibt_nodes += pt.nodes;
            b.pibt_max_depth = std::max(b.pibt_max_depth, pt.max_depth);
            b.pibt_certified_motions += pt.certified_motions;
            b.pibt_demoted += pt.demoted_by_certificate;
            b.rot_geometry += pt.rot_geometry;
            b.rot_shape += pt.rot_shape;
            b.rot_contention += pt.rot_contention;
            if (pt.budget_hit) ++b.pibt_budget_hits;
            if (pt.deadline_hit) ++b.pibt_deadline_hits;
            b.pibt_moved += pt.moved;
            b.pibt_held_no_errand += pt.held_no_errand;
            b.pibt_held_at_errand += pt.held_at_errand;
            b.pibt_held_contended += pt.held_contended;
            b.pibt_contend.merge(pt.contend);  // W0: recoverable/structural split of those holds
            b.pibt_held_no_better += pt.held_no_better_cell;
            b.pibt_fallback += pt.fallback_rankings;
            b.pibt_fb_no_route += pt.fb_no_route;
            b.pibt_fb_budget += pt.fb_budget;
            b.pibt_guide += pt.guide_rankings;
        }

        // The per-robot ROUTE PREFIXES the plan computed (recovery §4.7): a bounded
        // motion-only sequence per robot, empty for a committed / at-goal / unreachable /
        // deadline-cut robot.
        const std::vector<std::vector<Act>>& prefixes = b.runtime->route_prefixes();
        const std::vector<std::vector<Act>>& schedules = b.runtime->order_schedules();
        static const std::vector<Act> kNoSchedule;
        long long horizon_depth_sum = 0;
        int horizon_robots = 0;
        // R3 (owner 2nd review finding 4): capture the EXACT rows written into the
        // public Plan; their digest is the public-plan claim stamped on the
        // published generation, which process_new_plan verifies against the Plan&
        // the framework hands back.
        std::vector<std::vector<Act>> public_rows(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) {
            // plan.actions MUST advertise the full multi-action prefix: the framework
            // validate_staged_actions_prefix checks the written-back staged queue against
            // normalize(previous_staged) ++ normalize(plan.actions), and the execution
            // owner appends exactly this prefix behind the residual. Advertising only the
            // head would make a deeper writeback fail that check.
            std::vector<Action>& row = plan.actions[static_cast<std::size_t>(r)];
            row.clear();
            // P10c (finding 1): the PUBLIC Plan carries the planner's FULL SCHEDULE --
            // the waits included, at their true slots. That is the framework's own
            // contract: the reference planner emits W in plan.actions and its executor
            // strips it only when APPENDING to the staged queue
            // (default_executor.cpp:90). A W is a TEMPORAL HINT the executor is entitled
            // to use, and validate_staged_actions_prefix normalises it away before it
            // checks the spatial writeback, so publishing it is free and losing it is
            // not: strip the waits and the plan's ORDER becomes unrecoverable from the
            // public artefact. Handing the schedule to our own executor down a private
            // mailbox while the public Plan says something else is not fidelity.
            const std::vector<Act>& sched =
                (r < static_cast<int>(schedules.size()))
                    ? schedules[static_cast<std::size_t>(r)]
                    : kNoSchedule;
            if (!sched.empty()) {
                for (Act a : sched) {
                    row.push_back(static_cast<Action>(to_int(a)));
                    public_rows[static_cast<std::size_t>(r)].push_back(a);
                }
            } else if (r < static_cast<int>(prefixes.size())) {
                for (Act a : prefixes[static_cast<std::size_t>(r)]) {
                    if (is_motion(a)) {
                        row.push_back(static_cast<Action>(to_int(a)));
                        public_rows[static_cast<std::size_t>(r)].push_back(a);
                    }
                }
            }
            // Count MOTIONS, not row length: the public row now carries the planner's
            // waits, and a robot whose whole schedule is W has been given no work at all.
            long long row_motions = 0;
            for (Action a : row) {
                if (is_motion(from_int(static_cast<int>(a)))) ++row_motions;
            }
            if (row_motions > 0) {
                ++horizon_robots;
                horizon_depth_sum += row_motions;
            }
        }
        // THE PLANNER NO LONGER TOUCHES b.fleet AT ALL, AND THAT IS THE LAST OF IT.
        //
        // THE ERRAND FLAGS, THE DISPOSITIONS AND THE ERRAND-LEG RESET went first (B3). All three
        // were the planner reaching into live execution state:
        //   * b.fleet->set_errands(...) wrote element-wise into a vector MAIN reads every tick;
        //   * b.m0_disposition = ... was a vector::operator= that FREED the buffer MAIN was
        //     indexing -- a heap use-after-free whose raced eight bytes are the vector CONTROL
        //     BLOCK, so MAIN could take size() from the new vector and data() from the old one;
        //   * the errand-leg loop RESET eff_forwards[ri] and reallocated the vector with
        //     .assign(n, 0) while MAIN was incrementing into it.
        // They ride in the CommandInputs snapshot published at the end of this function and are
        // APPLIED BY MAIN, from the one handle it acquires at the top of its tick.
        //
        // sample_no_progress() WENT SECOND, AND IT IS THIS NODE. The comment that stood here said it
        // "STAYS, and it is not clean" -- it read MAIN's live ticks_since_motion_[] from this thread
        // AND WROTE no_progress_share_max_ into a ledger MAIN owns. It is not a snapshot problem: a
        // snapshot cannot fix a datum whose owner is the other thread. It is an OWNERSHIP MOVE, the
        // same shape as set_errands, and MAIN calls it now, in controller_next_command, right after
        // the fleet loop that produced the counters it reads. Nothing arrives here in its place;
        // there is no new mailbox, because there was nothing for the planner to say.
        b.horizon_cycles += 1;
        b.horizon_robots += horizon_robots;
        b.horizon_depth_sum += horizon_depth_sum;
        b.horizon_last = horizon;
        // Bounded cadence + two ALARMS that must never fire on a correct run: a
        // busy-after-deadline overrun, and an all-wait streak past the R5 exit bound (2
        // planning windows) -- a forming persistent all-W fixed point. Either alarm forces
        // a summary so a regression is always visible in the log, never sampled away.
        if (b.plan_cycles == 1 || b.busy_after_deadline > 0 ||
            b.runtime->all_wait_streak() > 2 || (b.plan_cycles % 32) == 0) {
            print_plan_summary(b);
        }

        // Publish a PER-ROBOT ROLLING-HORIZON generation to the ExecutionRuntime mailbox
        // (adopted on the main thread in process_new_plan). For each robot it carries:
        //   * assumed_residual -- the motion sequence the planner assumed was staged for
        //     THIS robot (env->staged_actions), so the owner composes only when the live
        //     residual is a front-suffix of it (stayed put or drained as expected);
        //   * prefix -- the fresh multi-action route prefix to append behind the residual.
        // A COMMITTED robot contributes an EMPTY prefix: its committed front is the
        // residual and is preserved (never restaged, never trimmed). The compose is
        // per-robot, so one robot advancing never rejects the others. The certified head
        // vector `norm` (committed robots normalized to W) is carried only for the adopt
        // digest check; the multi-action coverage rides in the continuation prefixes.
        if (b.exec_runtime) {
            const std::vector<RobotState>& starts = snap.planning_start_states();
            const std::vector<Act>& cert = pg.certified_actions();
            std::vector<Act> norm = cert;
            for (int r = 0; r < n && r < static_cast<int>(norm.size()); ++r) {
                if (starts[static_cast<std::size_t>(r)].is_committed()) {
                    norm[static_cast<std::size_t>(r)] = Act::W;
                }
            }
            std::vector<RobotContinuation> conts(static_cast<std::size_t>(n));
            for (int r = 0; r < n; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                RobotContinuation& c = conts[ri];
                // assumed residual = the MOTIONS currently staged for r (what will drain
                // before the fresh prefix runs).
                if (r < static_cast<int>(env->staged_actions.size())) {
                    for (Action a : env->staged_actions[ri]) {
                        const Act act = from_int(static_cast<int>(a));
                        if (is_motion(act)) c.assumed_residual.push_back(act);
                    }
                }
                // The fresh multi-action prefix (empty for a committed robot).
                if (!starts[ri].is_committed() &&
                    r < static_cast<int>(prefixes.size())) {
                    for (Act a : prefixes[ri]) {
                        if (is_motion(a)) c.prefix.push_back(a);
                    }
                }
                // P10c: the planner's TEMPORAL schedule -- the same actions WITH the
                // planned waits still at their true slots. The executor stages c.prefix
                // and ORDERS by c.schedule. Without this the order is derived from
                // motion INDEX, so a robot that planned to wait first is ordered as if
                // it moved first: the exact opposite of what the joint layer solved.
                if (!starts[ri].is_committed() &&
                    r < static_cast<int>(schedules.size())) {
                    c.schedule = schedules[ri];
                }
            }
            // R3 (finding 4): stamp the full source identity in PRODUCTION -- the
            // snapshot tick this plan was computed from, the assignment generation
            // it routed, and the public-plan claim over the rows written above.
            b.exec_runtime->publish(std::make_shared<const PlanGeneration>(
                pg.generation_id(), norm, norm, pg.predicted_states(),
                plan_digest(pg.generation_id(), norm), std::move(conts),
                /*source_tick=*/env->system_timestep,
                /*source_assignment_generation=*/asg.generation_id(),
                /*public_plan_digest=*/
                plan_public_digest(pg.generation_id(), public_rows)));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[ATLAS] plan failed: %s (all wait)\n", e.what());
        plan.actions.assign(static_cast<std::size_t>(n), {});
    }
    // ... and _publish_guard fires HERE, on this path and on every other one. A planning failure
    // must not strand a barrier the SCHEDULE raised: controller_schedule may already have applied a
    // reassignment transaction, and if the accepted generation carrying it were never published,
    // the released robot would keep running an unstarted queue toward an errand that now belongs to
    // someone else. The barrier is a SAFETY device, so its publication is not conditional on the
    // planner having succeeded -- nor on the planner having RUN. On a throw or a late bail the
    // snapshot carries the previous window's dispositions and errands, which is what the old code
    // left in place anyway -- but it carries THIS window's assignments.
}

// -----------------------------------------------------------------------------
void controller_process_new_plan(SharedEnvironment* env, int /*sync_limit*/,
                                 Plan& plan,
                                 std::vector<std::vector<Action>>& staged_actions,
                                 std::vector<State>& predicted_out) {
    BridgeState& b = bridge();
    const int n = env->num_of_agents;
    if (static_cast<int>(staged_actions.size()) != n) {
        staged_actions.assign(static_cast<std::size_t>(n), {});
    }
    predicted_out = env->system_states;  // Atlas-safe default: predict = actual
    if (!b.initialized || b.degraded || !b.exec_runtime) return;
    if (static_cast<int>(env->system_states.size()) < n) return;

    try {
        // D3 single owner: the protected staged_actions are the physical truth the
        // simulator advanced since the last cycle. Reconcile the runtime's residual
        // to that truth (counting consumed fronts as completed), adopt the published
        // generation (extend/trim), then write the runtime's residual back as the new
        // staged prefix. Every residual the runtime produces is a valid
        // validate_staged_actions_prefix of old ++ new.
        const std::vector<RobotState> states = states_from_env(env, n);
        b.exec_runtime->reconcile_executed(staged_from_protected(staged_actions, n));
        // EXECUTOR-STALL RELEASE (finding 1): a robot the certificate has STOPped
        // for stall_release_ticks consecutive ticks at an action boundary drops its
        // unstarted residual (SUPERSEDED; eq1 closes), so the writeback below
        // shrinks the framework queue to a valid prefix and the planner replans the
        // robot from its PHYSICAL cell instead of the poisoned post-residual
        // prediction -- the random end-gridlock breaker.
        b.exec_runtime->release_stalled(states);
        // R3 (owner 2nd review finding 4): the received Plan& is no longer ignored.
        // Its per-robot motion rows are the OBSERVED public rows; adoption verifies
        // the pending generation's public-plan claim against them, so a Plan the
        // framework hands back that is not the one the bridge published (swapped,
        // trimmed, stale pairing) rejects fail-safe instead of being staged.
        // P10c: read the row VERBATIM -- waits included. The published claim is the
        // digest of the full SCHEDULE, so filtering motions out here would compare a
        // motion-only row against a schedule digest, every generation would fail its own
        // identity check, and NOTHING would ever be staged. (It did exactly that: random
        // went to ZERO tasks the moment the public Plan started carrying waits.) The
        // digest authenticates what was published; this must reconstruct what was
        // published.
        std::vector<std::vector<Act>> received_rows(static_cast<std::size_t>(n));
        for (int r = 0; r < n && r < static_cast<int>(plan.actions.size()); ++r) {
            for (Action a : plan.actions[static_cast<std::size_t>(r)]) {
                received_rows[static_cast<std::size_t>(r)].push_back(
                    from_int(static_cast<int>(a)));
            }
        }
        const AdoptOutcome adopted =
            b.exec_runtime->adopt_pending(states, &received_rows);
        if (adopted.status == AdoptStatus::DigestMismatch) {
            b.identity_rejects += 1;  // alarm: published Plan != received Plan
        }
        // S0e: INGRESS. Stamp every robot with the ASSIGNMENT GENERATION this plan was planned
        // against -- not the PlanGeneration's own id, which counts plans, not assignments. The
        // barrier compares the two, and comparing different counters is how a barrier lifts on the
        // wrong plan. Without this stamp a reassigned robot would STOP for ever.
        if (adopted.status == AdoptStatus::Accepted && b.runtime) {
            const long long planned = b.runtime->planned_against_assignment();
            for (int r = 0; r < n; ++r) {
                b.exec_runtime->set_staged_plan_generation(r, planned);
            }
        }

        const std::vector<StagedQueue>& res = b.exec_runtime->staged_queues();
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            std::vector<Action> out;
            out.reserve(res[ri].size());
            for (const StagedEntry& e : res[ri].entries()) {
                out.push_back(static_cast<Action>(to_int(e.action())));
            }
            staged_actions[ri] = std::move(out);
            predicted_out[ri] = predict_after_queue(env, r, staged_actions[ri]);
        }

        // P3: THE PRICE IS PAID FOR TRAFFIC THAT EXISTS. This is the one place in the system that
        // knows what the executor is ACTUALLY HOLDING -- after the order has cut what it will cut,
        // after the certificate has vetoed what it will veto, after adoption has rejected what it
        // will reject. On fulfill 28.6% of everything the planner publishes never survives that,
        // and pricing the fleet's INTENT would charge every robot for traffic that never happens.
        if (b.runtime) {
            std::vector<std::vector<Act>> staged_motions(static_cast<std::size_t>(n));
            for (int r = 0; r < n; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                for (const StagedEntry& e : res[ri].entries()) {
                    if (e.is_motion()) staged_motions[ri].push_back(e.action());
                }
            }
            b.runtime->observe_staged(states, staged_motions);
        }

        // D3 conservation headline (recovery §6.4). Bounded emission: first cycle, a
        // periodic heartbeat, and ALWAYS on a correctness alarm. closes=1 is the
        // production evidence that the queue ledger closes; ind_ok=1 is the R3
        // finding-6 INDEPENDENT proof that published() equals the published-visit
        // count counted from the generations offered (not a self-derivation from
        // rejected+newly_staged). degraded>0 means a robot fail-closed on a reconcile
        // anomaly (finding 5). Any of {!closes, mismatch, published!=independent} is
        // an alarm that always prints.
        b.exec_cycles += 1;
        // MAIN, AT A QUIESCENT POINT: reconcile, release, adopt and the ingress stamp are all done,
        // so the executor's state is coherent and the conservation identities hold. Publish it, and
        // let the planner read THAT instead of walking these vectors from its own thread while this
        // one frees them. This is the mirror of the command-input publish above.
        //
        // starved_share() is read HERE, on MAIN, because MAIN owns the counters it divides.
        b.exec_runtime->publish_exec_status(b.fleet ? b.fleet->starved_share() : 0.0);
        const ExecutionLedger led = b.exec_runtime->conservation_ledger(states);
        const long long mismatch = b.exec_runtime->reconcile_mismatches();
        const long long published_ind = b.exec_runtime->published_visits();
        const long long degraded = b.exec_runtime->degraded_count();
        const bool ind_ok = led.published() == published_ind;
        if (!ind_ok) b.ind_ok_all = false;  // R6: latch the external-witness divergence
        if (b.exec_cycles == 1 || !led.closes() || !ind_ok || mismatch != 0 ||
            degraded != 0 || b.identity_rejects != 0 ||
            (b.exec_cycles % 256) == 0) {
            std::fprintf(stderr,
                         "[ATLAS:EXEC] owner=main cycle=%lld staged=%lld completed=%lld "
                         "in_queue=%lld superseded=%lld rejected=%lld published=%lld "
                         "independent=%lld ind_ok=%d closes=%d mismatch=%lld "
                         "degraded=%lld identity_rejects=%lld stall_releases=%lld order_cut=%lld order_stops=%lld\n",
                         b.exec_cycles, led.staged(), led.completed, led.in_queue,
                         led.superseded_unstarted, led.rejected_at_adoption,
                         led.published(), published_ind, ind_ok ? 1 : 0,
                         led.closes() ? 1 : 0, mismatch, degraded,
                         b.identity_rejects, b.exec_runtime->stall_releases(), b.exec_runtime->order_truncated(),
                 b.exec_runtime->order_stops());
        }

        // R6 deliverable 1: fold THIS cycle's two conservation-equation verdicts into
        // the run-level closure audit (recovery §6.4). eq1 == published_closes();
        // eq2 == staged_closes() AND split_consistent(). all_closed() is then a true
        // RUN-END statement -- every observed cycle closed both equations -- and
        // ever_open() latches the first violation. This runs on the main thread AFTER
        // the planner thread joins, so the planner-written counters read below (tier /
        // repair / reroute / busy_after_deadline / cache invalidations) are safe.
        b.perf_cycles += 1;
        b.closure_audit.observe(led.published_closes(),
                                led.staged_closes() && led.split_consistent());

        // R6 deliverable 2 headline: planner + executor per-call latency percentiles
        // plus the run-end closure summary and the busy-after-deadline gate (§8.1).
        // Bounded cadence + ALWAYS on an alarm (a non-closing ledger or any
        // busy-after-deadline overrun) so a regression is never sampled away.
        const long long cache_inval = b.runtime ? b.runtime->route_cache_invalidations() : 0;
        // R6 run-end closure summary covers ALL THREE §8.1 ledgers: assignment
        // (sched_conserved), action+queue (execution all_closed via eq1/eq2), plus the R3
        // finding-6 external witness (ind_ok_all). Any break is an ALARM that always fires.
        if (b.perf_cycles == 1 || b.closure_audit.ever_open() || !b.sched.conserved ||
            !b.ind_ok_all || b.busy_after_deadline > 0 || (b.perf_cycles % 256) == 0) {
            // ONE RECORD PER OWNER, AND THE CROSS-CHECK SURVIVES IT. This WAS one line carrying
            // both owners' numbers under `owner=main join=post`, and the second token was a
            // confession dressed as an exemption: b.exec_latency_us / b.closure_audit /
            // b.ind_ok_all are MAIN's, while b.plan_latency_us / b.busy_after_deadline /
            // route_cache_invalidations() / b.sched.conserved are the PLANNER's. It was never a
            // race -- controller_process_new_plan runs on MAIN after CompetitionSystem joins the
            // planner thread, and that join IS the happens-before -- but the owner's rule admits no
            // exception for records that merely happen to be safe: NEVER MIX VALUES OF DIFFERENT
            // OWNERS IN ONE LINE. A mechanical reader that trusts `owner=` would have attributed
            // the planner's latency percentiles and its busy_after_deadline to main.
            //
            // AND SPLITTING IT COSTS THE DETECTOR NOTHING, which was the stated reason for keeping
            // it mixed and was wrong. R1's reporter uses [ATLAS:PERF] as an INDEPENDENT SECOND COPY
            // of the planner's busy_after_deadline and raises `deadline_disagreement` when it
            // disagrees with [ATLAS:PLAN] (runtime_budget_report.py, _cohort_reasons). That detector
            // needs two EMISSION SITES matched by COHORT, not two owners on one line -- and the
            // cohort of a PERF record is `ledger_cycles (else plan_calls)` (_cohort, line 335), a
            // fallback the reporter already implements. So the planner's half carries plan_calls and
            // resolves to the same cohort the mixed line did: b.plan_latency_us.count() and
            // b.plan_cycles are incremented on the same statement sequence of the same call, and
            // [ATLAS:PLAN] prints b.plan_cycles as `cycles`. Not one line of R1's reporter changes.
            //
            // `join=post` stays on the PLANNER's half, and now it says something exact: this record
            // is the planner's, and it was PRINTED by main after the framework's join, which is the
            // only reason main may read it at all. (MAIN's half needs no such token: it reads only
            // what main wrote.)
            std::fprintf(stderr,
                         "[ATLAS:PERF] owner=main exec_calls=%lld "
                         "exec_p50_us=%lld exec_p95_us=%lld exec_p99_us=%lld exec_max_us=%lld "
                         "ledger_cycles=%lld ledger_closed=%lld all_closed=%d ever_open=%d "
                         "ind_ok_all=%d\n",
                         b.exec_latency_us.count(), b.exec_latency_us.percentile(50),
                         b.exec_latency_us.percentile(95), b.exec_latency_us.percentile(99),
                         b.exec_latency_us.max(), b.closure_audit.cycles(),
                         b.closure_audit.cycles_closed(),
                         b.closure_audit.all_closed() ? 1 : 0,
                         b.closure_audit.ever_open() ? 1 : 0,
                         b.ind_ok_all ? 1 : 0);
            std::fprintf(stderr,
                         "[ATLAS:PERF] owner=planner join=post plan_calls=%lld "
                         "plan_p50_us=%lld plan_p95_us=%lld plan_p99_us=%lld plan_max_us=%lld "
                         "busy_after_deadline=%lld cache_invalidations=%lld sched_conserved=%d\n",
                         b.plan_latency_us.count(), b.plan_latency_us.percentile(50),
                         b.plan_latency_us.percentile(95), b.plan_latency_us.percentile(99),
                         b.plan_latency_us.max(), b.busy_after_deadline, cache_inval,
                         b.sched.conserved ? 1 : 0);
        }

        // R6 deliverable 3/4: the DEFAULT-OFF sampled detailed trace. When the gate is
        // OFF (the normal run) active() is a single short-circuit branch -- no format,
        // no allocation, no I/O -- so the decisions above are byte-identical to a build
        // without this block (the observer-effect A/A the unit test proves). When ON it
        // emits TWO bounded [ATLAS:TRACE] lines every Nth planning cycle, formatted into a
        // stack buffer (no heap). Every value is READ from state already computed on this
        // thread (go/stop from the last cmd_buf; tier/repair/reroute from the joined
        // planner); nothing here feeds back into a decision.
        //
        // TWO LINES, ONE OWNER EACH. It was one line, `owner=main join=post`, carrying main's
        // tick/robots/go/stop beside the planner's tier/repaired/reroutes/all_w_streak -- and a
        // dev-only record is still a record: the owner's rule has no dev exemption, and this is the
        // line that took one. They are emitted adjacently, so nothing is lost but the mix.
        const long long tick = env->system_timestep;
        if (b.trace_gate.active(tick)) {
            int n_go = 0;
            int n_stop = 0;
            for (const TickCommand c : b.cmd_buf) {
                if (c == TickCommand::GO) ++n_go; else ++n_stop;
            }
            char buf[telemetry::kTraceLineCap];
            std::fprintf(stderr, "%s\n",
                         telemetry::format_trace_main(buf, sizeof(buf), tick, n, n_go, n_stop));
            std::fprintf(stderr, "%s\n",
                         telemetry::format_trace_planner(
                             buf, sizeof(buf), b.plan_cycles, b.last_tier, b.repair_repaired,
                             b.reroutes_engaged, b.all_wait_streak_max));
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[ATLAS] process_new_plan failed: %s (keep residual)\n",
                     e.what());
        predicted_out = env->system_states;  // conservative
    }
}

// ==================== M0 ROUTE EFFICIENCY: MAIN APPLIES THE PLANNER'S RESET (B3) ==============
// MAIN THREAD, at the top of the tick, from the ONE snapshot it acquired.
//
// WHY THIS IS AN OWNERSHIP MOVE AND NOT A SNAPSHOT. eff_forwards is a MAIN-OWNED ACCUMULATOR that
// the planner wanted to read AND zero. A snapshot linearizes planner->main; it cannot fix a datum
// main owns, because handing main an immutable copy of its OWN counter would simply lose the
// increments. So the planner's reset became a REQUEST -- the errand cell it now believes each
// robot is chasing, and the shortest distance to it -- and main applies it.
//
// IT ALSO FIXES A BUG THAT WAS HIDING UNDER THE RACE. The planner's zero (`eff_forwards[ri] = 0`)
// was not synchronised with main's increment (`++eff_forwards[ri]`), so a forward main executed on
// the OLD leg but booked AFTER the zero was credited against the NEW leg's shortest distance: the
// detour factor was measuring a quantity that no leg ever had. Applying the reset HERE puts the leg
// boundary between two ticks -- strictly after the previous tick's increments and strictly before
// this one's -- so every forward is banked against the leg it was actually spent on.
//
// IDEMPOTENT BY CONSTRUCTION, which is what lets it run every tick rather than once per window: the
// guard is `same errand cell => nothing to do`, so a leg is banked exactly once, on the first tick
// after the snapshot that changed it, and never re-banked while that snapshot stands.
namespace {

void apply_errand_legs(BridgeState& b, const CommandInputs& cin, int n) {
    const int m = std::min(
        n, std::min(static_cast<int>(b.eff_errand.size()),
                    static_cast<int>(b.eff_forwards.size())));
    for (int r = 0; r < m; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const int cell = cin.errand_cell_of(r);
        if (cell == b.eff_errand[ri]) continue;   // same leg, still running
        // The previous leg ENDED. Bank it, if we knew what it was supposed to cost. A leg still in
        // flight is never banked -- counting its partial forwards against a full shortest distance
        // would flatter the planner for work it has not done.
        if (b.eff_shortest[ri] > 0 && b.eff_forwards[ri] > 0) {
            b.eff_sum_shortest += b.eff_shortest[ri];
            b.eff_sum_forwards += b.eff_forwards[ri];
            ++b.eff_legs;
        }
        b.eff_errand[ri] = cell;
        b.eff_shortest[ri] = cin.errand_shortest_of(r);
        b.eff_forwards[ri] = 0;
    }
}

// MAIN'S TELEMETRY CADENCE, IN TICKS -- AND THE UNIT IS THE POINT.
//
// [ATLAS:M0] used to fire on the PLANNER's cadence, `(plan_cycles % 32) == 0`. A 3000-tick episode
// is 300 planning windows, so its LAST M0 line was taken at WINDOW 288 and the final 12 windows were
// never reported. Measured on the committed six-map evidence: `exec_ticks=2870` and `windows=288` on
// ALL SIX MAPS -- 2870/3000 = 95.67%, identical from a 40-robot maze to a 3600-robot orz, because
// the cadence counted WINDOWS and the ledger counts ROBOT-TICKS. Every M0 share this campaign has
// filed is a share of 95.67% of the fleet-episode, and nothing said so.
//
// The cadence is MAIN's now, in MAIN's unit, because MAIN owns every counter on these records. That
// alone does not close the ledger -- only the exit hook knows which tick was the last one, so only
// the exit hook's record is EXACT (residue == 0). What the tick cadence buys is that a heartbeat is
// honestly a heartbeat of the EXECUTION clock, and that the FINAL record sits under the same
// `[ATLAS:M0]` token every reader already greps, so `tail -1` returns the episode.
//
// 256: the cadence [ATLAS:EXEC] and [ATLAS:PERF] already use on this thread. It puts ~11 heartbeats
// in a 3000-tick run -- the same order as the 10 the planner's %32 produced -- so the split does not
// pay for itself in log volume.
constexpr long long kExecSummaryEveryTicks = 256;

// THE TIMED BODY OF THE TICK, and it is a separate function for exactly ONE reason: the ScopeTimer
// must be DESTROYED -- and this tick's cost committed into b.exec_us_sum / b.exec_us_max /
// b.exec_ticks -- BEFORE print_exec_summary runs. print_exec_summary REPORTS those three counters.
// Emitting from inside the scope that feeds them would bill the print into the number the print is
// about: the instrument would be measuring itself, and `exec_ms_mean` would carry a cost that no
// robot ever paid for. That is not a hypothetical; the previous ScopeTimer wrapped the whole entry.
//
// Returns true when the tick actually RAN (initialised, not degraded, runtime present). A degraded
// run must not print a summary of zeros that a reader could mistake for a measured fleet.
bool next_command_timed(BridgeState& b, SharedEnvironment* env,
                        std::vector<ExecutionCommand>& agent_command) {
    const int n = env->num_of_agents;
    const ScopeTimer _exec_timer([&b](long long us) {
        b.exec_us_max = std::max(b.exec_us_max, us);
        b.exec_us_sum += us;
        b.exec_ticks += 1;
    });
    if (static_cast<int>(agent_command.size()) != n) {
        agent_command.resize(static_cast<std::size_t>(n));
    }
    for (int r = 0; r < n; ++r) {
        agent_command[static_cast<std::size_t>(r)] = STOP;  // Atlas-safe default
    }
    if (!b.initialized || b.degraded || !b.exec_runtime) return false;
    if (static_cast<int>(env->system_states.size()) < n) return false;

    // WHAT THE EPISODE ACTUALLY WAS, FROM THE ONLY THING THAT KNOWS. M0 counts the ticks it is
    // called on; whether that is every tick is the whole question, and it cannot answer it about
    // itself. `SharedEnvironment` never exposes a horizon (a lifelong problem has none), but
    // `env->system_timestep` IS the simulator's global clock: `Simulator::sync_shared_env` writes
    // it (src/Simulator.cpp:611) and `BaseSystem::sync_shared_env_executor` runs immediately
    // before every `Simulator::move` (src/CompetitionSystem.cpp:234). So the last tick we are
    // called on names the episode -- and if the simulator ever burned a tick WITHOUT calling us
    // (`move_all_wait`, from a plan-ingress or executor overrun), the clock JUMPS past our count
    // and the residue goes nonzero. That is exactly the tick M0 could never see, and can now
    // refuse.
    //
    // It stays honest about its one blind spot: a burn AFTER our final call raises no residue,
    // because a clock we are never shown cannot be read. The common tick ledger catches that one
    // from the run JSON instead (`ticks_recorded != makespan` => REFUSE).
    b.m0.expect(static_cast<long long>(n) *
                (static_cast<long long>(env->system_timestep) + 1));

    try {
        // ==================== THE ONE ACQUIRE. TOP OF THE TICK. ============================
        // Everything the planner produced for this fleet arrives here, in one immutable value,
        // once. The handle is held for the whole tick, so the buffer cannot be freed or rewritten
        // under this loop even though the planner is running concurrently and may publish the next
        // window mid-tick. NOTHING BELOW MAY RE-READ THE MAILBOX -- and nothing below can, because
        // no code below is given a way to: the snapshot is passed down as a value, and the
        // accepted-assignment vector it carries is no longer reachable from the ExecutionRuntime
        // at all. That is a structural guarantee, not a comment asking for good behaviour. The
        // difference matters: a mid-loop re-read is precisely how one command vector came to be
        // drawn from two generations, with the split decided by a data race.
        const std::shared_ptr<const CommandInputs> cin = b.exec_runtime->acquire_command_inputs();

        // The planner's pushes into live execution state are now REQUESTS that MAIN applies, here,
        // before the fleet loop, from the ONE snapshot it just acquired.
        if (b.fleet) b.fleet->set_errands(cin->errand_flags);
        apply_errand_legs(b, *cin, n);

        // Sync the single-owner residual to the protected truth the simulator has
        // advanced (consumed fronts counted as completed), then emit GO/STOP from it.
        const std::vector<RobotState> states = states_from_env(env, n);
        b.exec_runtime->reconcile_executed(staged_from_protected(env->staged_actions, n));
        b.cmd_buf.clear();
        // R6 deliverable 2: measure the per-tick executor wall-time (microseconds)
        // and fold it into the O(1)-memory streaming percentile digest. record() is
        // O(1) and allocation-free, so it is safe on this every-tick hot path. This
        // field is written ONLY on this (main) thread, so no lock is needed; the
        // detailed [ATLAS:TRACE] line is emitted from process_new_plan (post-join)
        // instead, where the planner-written tier/repair/reroute fields it reports are
        // safe to read.
        const long long us0 = now_micros();
        // THE ONE GENERATION, passed down. The reassignment barrier inside reads its accepted
        // generations from `*cin` and from nowhere else.
        b.exec_runtime->next_command(states, b.cmd_buf, *cin);
        // THE COUNTERFACTUAL, immediately after the real decision and never before it: the order it
        // consults must be the one the real tick just used. It reads the answer and throws it away.
        b.exec_runtime->probe_starve_opportunity(states);
        b.exec_latency_us.record(now_micros() - us0);

        const std::vector<StagedQueue>& queues = b.exec_runtime->staged_queues();
        for (int r = 0; r < n && r < static_cast<int>(b.cmd_buf.size()); ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const bool go = b.cmd_buf[ri] == TickCommand::GO;
            agent_command[ri] = go ? GO : STOP;
            if (b.fleet) {
                const bool queue_empty =
                    ri < queues.size() ? queues[ri].empty() : true;
                const std::vector<std::uint8_t>& shapes = b.exec_runtime->decision_shapes();
                const ExecShape shape = ri < shapes.size()
                                            ? static_cast<ExecShape>(shapes[ri])
                                            : ExecShape::kQueueEmpty;
                const std::vector<char>& ord = b.exec_runtime->order_stopped_this_tick();
                const bool by_order = ri < ord.size() && ord[ri] != 0;

                // COMMANDED, NOT EXECUTED. `GO && motion_front`: the executor asked for a motion and
                // the certificate, the reassignment barrier and the temporal order all let it
                // through. Whether the robot MOVED is a different question, and only the next
                // protected observation answers it -- so this bool does not pretend to.
                const bool commanded_motion =
                    go && (shape == ExecShape::kCommittedFrontMatch ||
                           shape == ExecShape::kBoundaryMotionFront);

                // The delay flag THE EXECUTOR SAW. env->system_states is synced before this tick's
                // simulate_delay() runs, so it is D(t-1). That is the right flag for a same-tick
                // liveness alarm about what the executor did with what it knew -- and the WRONG one
                // for M0, which is why M0 below does not use it.
                const bool delayed_as_the_executor_saw_it =
                    ri < env->system_states.size() &&
                    env->system_states[ri].delay.inDelay;

                // FLEET LIVENESS: command and eligibility, same tick. HELD SEPARATE from M0's
                // throughput classification. One bool cannot honestly answer both questions, and
                // for the whole campaign one bool was asked to.
                b.fleet->tick(r, queue_empty, commanded_motion, delayed_as_the_executor_saw_it,
                              by_order);

                // ---- M0 THROUGHPUT: judge the PREVIOUS tick, now that the observation is in ----
                if (b.m0_have_prev && ri < b.m0_pending.size()) {
                    const BridgeState::PendingTick& p = b.m0_pending[ri];
                    const Observed x = observe(p.cell, p.orientation, p.counter,
                                               states[ri].cell(), states[ri].orientation(),
                                               states[ri].counter_count(),
                                               states[ri].current_action());
                    TickFacts tf;
                    tf.disposition = p.disposition;
                    tf.queue_empty = p.queue_empty;
                    tf.stopped_by_order = p.stopped_by_order;
                    // THE TRUE DELAY OF THAT TICK. `in_delay()` HERE is D(t) -- the state the
                    // SIMULATOR applied, which the executor could not see when it decided (it read
                    // D(t-1)). Measured cost of the old flag: 28 robot-ticks on maze and 1805 on
                    // room booked as motion for robots the simulator had just frozen.
                    tf.delayed = states[ri].in_delay();
                    tf.executed = (x != Observed::kNone);
                    tf.executed_forward = (x == Observed::kForward);
                    b.m0.add(tf);

                    const LossClass cls = atlas::classify(tf);
                    if (tf.executed_forward && ri < b.eff_forwards.size()) ++b.eff_forwards[ri];

                    // THE TWO STARVE LEDGERS. A tick that lands in STARVED names WHAT EMPTIED THE
                    // QUEUE and, separately, WHETHER KEEPING IT WOULD HAVE HELPED. The first is
                    // history; only the second is headroom, and conflating them is what produced an
                    // invalid gate for P1. Both were captured at t: the runtime overwrites them.
                    if (cls == LossClass::kStarved) {
                        if (p.starve_origin < static_cast<std::uint8_t>(StarveOrigin::kCount)) {
                            ++b.starve_origin[p.starve_origin];
                        }
                        if (p.starve_opportunity <
                            static_cast<std::uint8_t>(StarveOpportunity::kCount)) {
                            ++b.starve_opportunity[p.starve_opportunity];
                        }
                    }

                    // A-LITE, DEFAULT-OFF. Now that M0 classifies from the observation, this is no
                    // longer hunting a gap -- it is the gate that says the gap stayed shut.
                    if (b.shadow_on) {
                        b.shadow.add(p.shape, cls, x);
                        if ((cls == LossClass::kProductive || cls == LossClass::kTurning) &&
                            x == Observed::kNone) {
                            b.shadow.note_motion_not_executed(tf.delayed);
                        }
                    }
                }

                // ---- park THIS tick's facts, to be judged on the next one ----
                if (ri < b.m0_pending.size()) {
                    BridgeState::PendingTick p;
                    // From the SNAPSHOT, not from a live vector the planner is free to reassign.
                    // The old read was `b.m0_disposition[ri]` guarded by `ri < .size()` -- and that
                    // bounds check WAS the tearing load: the planner's vector::operator= frees the
                    // old buffer, so main could read size() from the new vector and data() from the
                    // freed one. A bounds check does not protect against the control block it is
                    // reading being replaced underneath it.
                    p.disposition = cin->disposition_of(r);
                    p.queue_empty = queue_empty;
                    p.stopped_by_order = by_order;
                    p.shape = shape;
                    p.cell = states[ri].cell();
                    p.orientation = states[ri].orientation();
                    p.counter = states[ri].counter_count();
                    p.starve_origin =
                        static_cast<std::uint8_t>(b.exec_runtime->starve_origin(r));
                    p.starve_opportunity =
                        static_cast<std::uint8_t>(b.exec_runtime->starve_opportunity(r));
                    b.m0_pending[ri] = p;
                }

                // A GO on a MOTION front that the protected queue does not carry is executed as a
                // W: src/Simulator.cpp:392-401 reads `staged_actions[i]`, not Atlas's residual.
                // Measured 0 of 27,439 on maze and 0 of 48,572 on room -- the fronts agree, and
                // this counter is what proved it rather than an argument that they must.
                if (b.shadow_on && commanded_motion &&
                    shape == ExecShape::kBoundaryMotionFront) {
                    const bool protected_empty =
                        ri >= env->staged_actions.size() ||
                        env->staged_actions[ri].empty();
                    b.shadow.note_go_on_motion_front(protected_empty);
                }
            }
        }
        // THE NO-PROGRESS SAMPLE, ON THE THREAD THAT OWNS THE COUNTERS IT READS (N2).
        //
        // It used to be called from controller_plan, once per planning window, on the PLANNER
        // thread -- where it read MAIN's live ticks_since_motion_[] and errand_[] (incremented in
        // b.fleet->tick(), a few lines above this one, every tick) and WROTE no_progress_share_max_
        // back into the same ledger. A race in both directions, and it put a planner-written verdict
        // (GATE_no_progress) on the same printed line as a main-written one (GATE_starved).
        //
        // HERE, AFTER THE FLEET LOOP, is the only place it can stand: ticks_since_motion_[] has just
        // been advanced for every robot, so the sample describes THIS tick and no interleaving of
        // two. It is O(robots), the same order as the loop above it, and it runs every tick rather
        // than every window -- which can only make the running MAXIMUM it records STRICTER, never
        // looser, because it samples a superset of the instants it used to.
        //
        // THIS IS THE ONE COST N2 ADDS INSIDE THE TIMER, so it is the only one that can move
        // exec_ms_*. MEASURED against the real FleetUtilization: 30 ns/call at 40 robots, 1.64
        // us at 3600. Over a 3000-tick episode that is 0.09 ms on maze (against 0.01 ms for the 301
        // per-window calls it replaces) and 4.9 ms on a 3600-robot orz (against 0.5 ms) -- set
        // beside a maze tick whose measured mean is 28.6 us, it is a tenth of a percent. It is
        // charged to the executor's clock because the executor really does pay it, which is the
        // whole reason that clock is now a record of its own.
        if (b.fleet) b.fleet->sample_no_progress(b.fleet_bars);

        // A-lite: only from the SECOND tick on does a snapshot have an observation waiting for it.
        // Set AFTER the loop that reads it -- set before, and tick 0 judges a DEFAULT-CONSTRUCTED
        // snapshot whose cell is -1, reads a cell change, and books a forward move that never
        // happened. The cross-tab caught that itself: one bogus `observed=forward` per robot,
        // exactly 40 of them on a 40-robot map, and `unclassified=-40`.
        b.m0_have_prev = true;
        if (b.shadow_on) b.shadow_have_prev = true;

        // ==================== THE ONE PUBLISH. BOTTOM OF THE TICK. =========================
        // The mirror of the acquire at the top. The tick is over: the queues have been
        // reconciled to the protected truth, the fleet has been commanded, the counters are
        // settled. THIS is a state the executor really was in, and it is the only state the
        // planner may see -- it runs concurrently with the whole of the next window and used to
        // read these vectors LIVE, walking residual_ while this thread reassigned it (a heap
        // use-after-free) and summing an identity across counters this thread was incrementing
        // (an eq2 that can fail, negatively, with nothing lost).
        //
        // ONE pass over the queues, on the thread that owns them. It replaces the walk
        // counter_in_queue was already doing on the planner's thread, so it is not new work --
        // it is the same work, moved to the only thread entitled to do it.
        //
        // starved_share() rides along, and it is read HERE because MAIN owns the two counters it
        // divides (starved_ticks_ / errand_ticks_, both incremented in the fleet loop above). The
        // planner used to call it directly, from its own thread, to feed the route-price gate --
        // TSan named both loads. It is a DECISION, not a record, so it is published rather than
        // deleted. See ExecStatus::fleet_starved_share.
        b.exec_runtime->publish_exec_status(b.fleet ? b.fleet->starved_share() : 0.0);
    } catch (const std::exception&) {
        for (int r = 0; r < n; ++r) {
            agent_command[static_cast<std::size_t>(r)] = STOP;
        }
    }
    return true;
}

}  // namespace

// -----------------------------------------------------------------------------
// MAIN THREAD. The tick, then MAIN's own record of it.
void controller_next_command(SharedEnvironment* env, int /*exec_limit*/,
                             std::vector<ExecutionCommand>& agent_command) {
    BridgeState& b = bridge();
    const bool ran = next_command_timed(b, env, agent_command);

    // ==================== MAIN PRINTS WHAT MAIN OWNS. OUTSIDE THE TIMER. ======================
    // The ScopeTimer inside next_command_timed has been destroyed by now, so this tick's cost is
    // already committed and the print below cannot inflate the exec_ms_* it is about to report.
    //
    // NO LOCK. NO ATOMIC. NO SNAPSHOT TAKEN FOR SAFETY. Every counter print_exec_summary reads is
    // written by THIS thread, in the call that just returned. The planner is running concurrently
    // and that is fine: it does not read one of them any more. If a lock ever looks necessary here,
    // the ownership is wrong -- go back to the census, do not guard the read.
    if (ran && b.exec_ticks > 0 &&
        (b.exec_ticks == 1 || (b.exec_ticks % kExecSummaryEveryTicks) == 0)) {
        // The first tick confirms ENGAGEMENT (a controller that never printed a record and a
        // controller that never ran look identical in a log), then the heartbeat.
        print_exec_summary(b);
    }
}

}  // namespace integration
}  // namespace atlas
