// R4 unit test -- the MULTI-ACTION ROLLING HORIZON (A4_A5_CORRECTNESS_RECOVERY §4.7,
// §7-R4). Framework-FREE: compiles with -I<atlas> only. No ../inc, no boost, no
// ../src -- Atlas-owned RobotState/PlanGeneration/StagedQueue/Route fixtures only.
//
// R3 lifted the depth-1 cap for the WHOLE generation behind ONE global source-residual
// digest: any single robot that advanced invalidated the entire generation (a global
// reject). R4 makes the source identity + composition PER ROBOT and multi-action:
//
//   1. PER-ROBOT COMPOSE -- each robot carries the residual the planner assumed for IT
//      and a bounded multi-action route prefix. adopt composes robot-by-robot: a robot
//      whose live residual is a valid continuation base (a FRONT-SUFFIX of the assumed
//      residual -- it stayed put OR drained fronts as expected) gets its fresh prefix
//      APPENDED; a robot whose residual DIVERGED (not a front-suffix) is left UNCHANGED
//      (rejected for that robot ONLY). One robot advancing never rejects the others.
//   2. MULTI-ACTION PREFIX -- the appended suffix is K route actions, not a single head,
//      so one adopt grows a robot's queue by K (depth > 1 where routes exist).
//   3. RETAINED-SUFFIX EXTENSION -- when the residual already holds unstarted motions
//      the fresh prefix appends only the NEW tail behind them (no restaging).
//   4. COMMITTED-AWARE -- a committed robot carries an empty prefix; its committed front
//      is the residual and is preserved (never restaged, never trimmed).
//   5. DEPENDENCY-W -- the route->prefix conversion keeps only spatial motions; a
//      planner wait hint is dropped (STOP handles waiting) and an empty route yields an
//      EMPTY prefix, so repeated W can never conceal a dead route.
//   6. DERIVED / ADAPTIVE DEPTH -- the horizon depth is derived from the communication
//      cadence (never hardcoded) and the adaptive-drain ramp is a DEFAULT-OFF knob.
//
// Every step keeps the conservation ledger closed and published() equal to the
// INDEPENDENT published-visit count, and every residual is a valid protected staged
// prefix (is_normalized_prefix, the byte-mirror of validate_staged_actions_prefix).
#include <cstdio>
#include <memory>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "map/oriented_topology.h"
#include "map/map_view.h"
#include "route/route.h"
#include "route/route_prefix.h"
#include "runtime/rolling_horizon.h"
#include "schedule/greedy_scheduler.h"

namespace {

using atlas::Act;
using atlas::AdoptOutcome;
using atlas::AdoptStatus;
using atlas::AgentSize;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::HorizonPolicy;
using atlas::PlanGeneration;
using atlas::RobotContinuation;
using atlas::RobotState;
using atlas::Route;
using atlas::RouteAction;
using atlas::StagedEntry;
using atlas::StagedQueue;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "rolling_horizon: FAIL: %s\n", what);
    }
}

// ---- fixtures ----------------------------------------------------------------
constexpr int kRows = 1;
constexpr int kCols = 12;
constexpr int kD = 3;

std::vector<int> corridor() { return std::vector<int>(kRows * kCols, 0); }

RobotState boundary(int id, int cell, int ori) {
    return RobotState(id, cell, ori, Act::NA, 0, kD, 0, 0, false, 0);
}
RobotState committed(int id, int cell, int ori, Act a, int count) {
    return RobotState(id, cell, ori, a, count, kD, 0, 0, false, 0);
}

int motions_in(const StagedQueue& q) {
    int c = 0;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

// A per-robot rolling-horizon generation: certified is the one-tick head vector (for
// the digest), and each robot carries its assumed residual + fresh multi-action prefix.
std::shared_ptr<const PlanGeneration> make_rolling_gen(
    long long id, std::vector<Act> certified, const std::vector<RobotState>& states,
    std::vector<RobotContinuation> conts) {
    std::vector<Act> proposed = certified;
    std::vector<RobotState> predicted = states;
    const std::uint64_t d = atlas::plan_digest(id, certified);
    return std::make_shared<const PlanGeneration>(
        id, std::move(proposed), std::move(certified), std::move(predicted), d,
        std::move(conts));
}

RobotContinuation cont(std::vector<Act> assumed, std::vector<Act> prefix) {
    RobotContinuation c;
    c.assumed_residual = std::move(assumed);
    c.prefix = std::move(prefix);
    return c;
}

void check_ledger(const ExecutionRuntime& rt, const std::vector<RobotState>& s,
                  const char* where) {
    const ExecutionLedger led = rt.conservation_ledger(s);
    check(led.closes(), where);
    check(led.published() == rt.published_visits(), where);
}

// Every residual is a valid protected staged prefix of (pre-adopt residual) ++ prefix.
void check_staged_prefix(const std::vector<StagedEntry>& before,
                         const std::vector<Act>& prefix,
                         const std::vector<StagedEntry>& after, const char* where) {
    std::vector<RouteAction> np;
    for (Act a : prefix) {
        if (atlas::is_motion(a)) np.push_back(RouteAction::motion(a));
    }
    check(atlas::is_normalized_prefix(before, np, after), where);
}

// ---- (2) MULTI-ACTION PREFIX: one adopt grows a queue past depth 1 -----------
void multi_action_prefix_grows_depth() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    std::vector<RobotState> s = {boundary(0, 0, atlas::kEast)};

    // Residual empty; the planner assumed empty and routed a THREE-action prefix.
    std::vector<RobotContinuation> conts;
    conts.push_back(cont({}, {Act::FW, Act::CR, Act::FW}));
    const std::vector<StagedEntry> before = rt.staged_queues()[0].entries();

    const AdoptOutcome o = rt.adopt(make_rolling_gen(1, {Act::FW}, s, conts), s);
    check(o.accepted(), "multi: rolling generation accepted");
    check(o.newly_staged == 3, "multi: three prefix motions appended in ONE adopt");
    check(o.rejected == 0 && o.superseded == 0, "multi: nothing rejected/superseded");
    check(motions_in(rt.staged_queues()[0]) == 3,
          "multi: queue depth grew to 3 (past the depth-1 cap)");
    check(rt.staged_queues()[0].front().action() == Act::FW, "multi: FW at front");
    check(rt.staged_queues()[0].entries().back().action() == Act::FW,
          "multi: FW at tail (prefix order preserved)");
    check_staged_prefix(before, {Act::FW, Act::CR, Act::FW},
                        rt.staged_queues()[0].entries(),
                        "multi: residual is a valid protected staged prefix");
    check_ledger(rt, s, "multi: ledger closes / published == independent");
}

// ---- (1) PER-ROBOT INDEPENDENCE: one robot drained, the other unchanged ------
// Both compose their fresh prefixes; one advancing does NOT reject the other.
void per_robot_independent_compose() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 2);
    std::vector<RobotState> s = {boundary(0, 0, atlas::kEast),
                                 boundary(1, 6, atlas::kEast)};

    // Cycle 1: both empty; stage r0=[FW,CR], r1=[CR,FW].
    std::vector<RobotContinuation> c1;
    c1.push_back(cont({}, {Act::FW, Act::CR}));
    c1.push_back(cont({}, {Act::CR, Act::FW}));
    check(rt.adopt(make_rolling_gen(1, {Act::FW, Act::CR}, s, c1), s).accepted(),
          "indep: cycle1 composed both robots");
    check(motions_in(rt.staged_queues()[0]) == 2 &&
              motions_in(rt.staged_queues()[1]) == 2,
          "indep: both queues depth 2");

    // r0 DRAINS its FW front (a front-suffix of its assumed [FW,CR]); r1 stays put.
    std::vector<StagedQueue> drained(2);
    drained[0] = StagedQueue(std::vector<StagedEntry>{StagedEntry::motion(Act::CR)});
    drained[1] = rt.staged_queues()[1];  // r1 unchanged
    rt.reconcile_executed(drained);
    check(motions_in(rt.staged_queues()[0]) == 1, "indep: r0 drained to [CR]");
    check(rt.reconcile_mismatches() == 0 && rt.degraded_count() == 0,
          "indep: clean front-suffix drain, no anomaly");

    // Cycle 2: r0 assumed [FW,CR] (planner saw it BEFORE the drain), r1 assumed [CR,FW].
    // r0 live=[CR] is a front-suffix of [FW,CR] -> compose [FW] behind -> [CR,FW].
    // r1 live=[CR,FW] == assumed -> compose [CR] behind -> [CR,FW,CR]. BOTH accept.
    std::vector<RobotContinuation> c2;
    c2.push_back(cont({Act::FW, Act::CR}, {Act::FW}));
    c2.push_back(cont({Act::CR, Act::FW}, {Act::CR}));
    const AdoptOutcome o2 = rt.adopt(make_rolling_gen(2, {Act::FW, Act::CR}, s, c2), s);
    check(o2.accepted(), "indep: cycle2 accepted");
    check(o2.rejected == 0, "indep: neither robot rejected (advance did not reject)");
    check(o2.newly_staged == 2, "indep: one fresh motion appended per robot");
    check(motions_in(rt.staged_queues()[0]) == 2, "indep: r0 -> [CR,FW]");
    check(motions_in(rt.staged_queues()[1]) == 3, "indep: r1 -> [CR,FW,CR]");
    check(rt.staged_queues()[0].entries().back().action() == Act::FW,
          "indep: r0 tail is the new FW");
    check_ledger(rt, s, "indep: ledger closes / published == independent");
}

// ---- (1) DIVERGENCE rejects ONE robot, leaves it UNCHANGED, composes the other
void divergent_robot_rejected_unchanged() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 2);
    std::vector<RobotState> s = {boundary(0, 0, atlas::kEast),
                                 boundary(1, 6, atlas::kEast)};

    // Seed residuals: r0=[FW], r1=[CR].
    std::vector<RobotContinuation> c0;
    c0.push_back(cont({}, {Act::FW}));
    c0.push_back(cont({}, {Act::CR}));
    check(rt.adopt(make_rolling_gen(1, {Act::FW, Act::CR}, s, c0), s).accepted(),
          "diverge: seeded [FW] and [CR]");

    const std::vector<Act> r1_before = rt.staged_queues()[1].normalized();

    // Cycle 2: r0 assumed [FW] (matches) -> compose [CR] -> [FW,CR].
    // r1 assumed [FW] but LIVE is [CR] -> [CR] is NOT a front-suffix of [FW] ->
    // DIVERGED -> rejected, r1 UNCHANGED.
    std::vector<RobotContinuation> c2;
    c2.push_back(cont({Act::FW}, {Act::CR}));
    c2.push_back(cont({Act::FW}, {Act::FW}));
    const AdoptOutcome o2 = rt.adopt(make_rolling_gen(2, {Act::CR, Act::FW}, s, c2), s);
    check(o2.accepted(), "diverge: adopt accepted (per-robot, not global reject)");
    check(o2.newly_staged == 1, "diverge: exactly r0's fresh CR staged");
    check(o2.rejected == 1, "diverge: exactly r1's diverged prefix rejected");
    check(motions_in(rt.staged_queues()[0]) == 2, "diverge: r0 grew to [FW,CR]");
    check(rt.staged_queues()[1].normalized() == r1_before,
          "diverge: r1 left byte-identical (UNCHANGED) -- one reject does not touch it");
    check_ledger(rt, s, "diverge: ledger closes / published == independent");
}

// ---- (3) RETAINED-SUFFIX EXTENSION + (4) committed front preserved ------------
void committed_front_preserved_and_extended() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    // Boundary robot, stage [FW,CR].
    std::vector<RobotState> s0 = {boundary(0, 0, atlas::kEast)};
    std::vector<RobotContinuation> c0;
    c0.push_back(cont({}, {Act::FW, Act::CR}));
    check(rt.adopt(make_rolling_gen(1, {Act::FW}, s0, c0), s0).accepted(),
          "commit: staged [FW,CR]");

    // The robot STARTS FW (mid-action, committed). A committed robot carries an EMPTY
    // prefix; its committed front must be preserved and never restaged.
    std::vector<RobotState> s1 = {committed(0, 0, atlas::kEast, Act::FW, 1)};
    std::vector<RobotContinuation> c1;
    c1.push_back(cont({Act::FW, Act::CR}, {}));  // committed -> no fresh prefix
    const AdoptOutcome o1 = rt.adopt(make_rolling_gen(2, {Act::W}, s1, c1), s1);
    check(o1.accepted(), "commit: committed-robot generation accepted");
    check(o1.newly_staged == 0 && o1.rejected == 0,
          "commit: committed robot stages nothing fresh");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "commit: committed FW preserved at front");
    check(motions_in(rt.staged_queues()[0]) == 2, "commit: [FW,CR] intact");
    check_ledger(rt, s1, "commit: ledger closes after committed no-op");

    // The robot completes FW (front-suffix drain to [CR]); it is a boundary robot again
    // and the planner extends the RETAINED [CR] with a fresh [FW] tail (append only new).
    std::vector<StagedQueue> drained(1);
    drained[0] = StagedQueue(std::vector<StagedEntry>{StagedEntry::motion(Act::CR)});
    rt.reconcile_executed(drained);
    std::vector<RobotState> s2 = {boundary(0, 1, atlas::kEast)};
    std::vector<RobotContinuation> c2;
    c2.push_back(cont({Act::FW, Act::CR}, {Act::FW}));  // assumed still [FW,CR]; live=[CR]
    const AdoptOutcome o2 = rt.adopt(make_rolling_gen(3, {Act::FW}, s2, c2), s2);
    check(o2.accepted() && o2.newly_staged == 1 && o2.rejected == 0,
          "commit: retained [CR] extended by the new FW tail only");
    check(motions_in(rt.staged_queues()[0]) == 2, "commit: retained [CR] + new [FW]");
    check(rt.staged_queues()[0].front().action() == Act::CR,
          "commit: retained CR still at front (not restaged)");
    check_ledger(rt, s2, "commit: ledger closes after retained-suffix extension");
}

// ---- (5) DEPENDENCY-W: route->prefix keeps motions only, drops wait hints -----
void route_prefix_drops_wait_hints() {
    // A route whose action list interleaves motions and a wait hint. The prefix must
    // keep ONLY the spatial motions, in order; the hint is order metadata, not a step.
    std::vector<RouteAction> acts;
    acts.push_back(RouteAction::motion(Act::FW));
    acts.push_back(RouteAction::wait_hint());
    acts.push_back(RouteAction::motion(Act::CR));
    acts.push_back(RouteAction::motion(Act::FW));
    Route r(/*start_cell=*/0, /*start_orientation=*/0, /*goal_cell=*/3,
            /*action_tick_cost=*/9, /*committed=*/std::nullopt, std::move(acts));

    const std::vector<Act> p3 = atlas::route_prefix_motions(r, 3);
    check(p3 == (std::vector<Act>{Act::FW, Act::CR, Act::FW}),
          "depW: prefix keeps 3 motions, drops the wait hint (no W staged)");
    const std::vector<Act> p2 = atlas::route_prefix_motions(r, 2);
    check(p2 == (std::vector<Act>{Act::FW, Act::CR}), "depW: bounded to K=2 motions");
    for (Act a : p3) check(atlas::is_motion(a), "depW: every prefix action is a motion");

    // An EMPTY route yields an EMPTY prefix -- repeated W can never conceal a dead
    // route (recovery §4.7): no work is staged, honestly, rather than a masking W.
    Route empty_route(0, 0, 0, 0, std::nullopt, std::vector<RouteAction>{});
    check(atlas::route_prefix_motions(empty_route, 5).empty(),
          "depW: an empty route yields an EMPTY prefix (no masking W)");
}

// ---- (5) a real oriented route -> multi-action prefix via the scheduler --------
void scheduler_first_leg_prefix_is_multi_action() {
    // 1x12 open corridor: a robot at cell 0 facing east routes to cell 5 -> five FW.
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    const atlas::OrientedTopology topo =
        atlas::OrientedTopology::build(atlas::MapView::validated(grid));
    atlas::GreedyScheduler sched(topo);

    RobotState r = boundary(0, 0, atlas::kEast);
    const std::vector<Act> pfx = sched.first_leg_prefix(r, /*errand_cell=*/5,
                                                        /*max_actions=*/3);
    check(pfx.size() == 3, "sched-prefix: bounded to K=3 route actions");
    for (Act a : pfx) check(atlas::is_motion(a), "sched-prefix: motion-only");
    check(pfx[0] == Act::FW, "sched-prefix: first leg is FW toward the goal");

    // The single head still equals the prefix's first action (backward-compatible).
    const std::optional<Act> head = sched.first_leg_head(r, 5);
    check(head.has_value() && *head == pfx[0],
          "sched-prefix: head == prefix front (head is the K=1 case)");

    // An UNREACHABLE / walled target yields an EMPTY prefix, never a fabricated W.
    const std::vector<Act> none = sched.first_leg_prefix(r, /*off-map*/ -1, 4);
    check(none.empty(), "sched-prefix: unreachable target -> empty prefix");
}

// ---- (6) DERIVED depth + DEFAULT-OFF adaptive ramp ----------------------------
void horizon_depth_derived_and_adaptive_off_by_default() {
    // recovery §4.7: ticks_per_plan = ceil(min_comm/tick); actions = ceil(ticks/d).
    // P11: ONE formula, and it is the FRAMEWORK'S -- min_comm / (tick * d) + 1. Both
    // reference planners compute their commit depth and their executor window with it
    // (src/MAPFPlanner.cpp:970, and the reference executor's own init). atlas carried a
    // SECOND definition, ceil(ceil(comm/tick)/d), and the two silently disagreed: at
    // (900,100,3) the framework says 4 and that said 3; at d=1 they differ at every
    // cadence. An executor simulating a different window than the planner planned is an
    // executor simulating a different plan.
    check(atlas::framework_window_actions(1000, 100, 3) == 4, "the shipped cadence: 4");
    check(atlas::framework_window_actions(900, 100, 3) == 4,
          "(900,100,3) == 4 -- the OLD ceil-ceil formula said 3, and disagreed with the "
          "framework the executor has to agree with");
    check(atlas::framework_window_actions(300, 100, 1) == 4, "(300,100,1) == 4");

    // The official range moves this from about 1 to about 17. Every step of it is pinned,
    // because a formula that is only ever exercised at one cadence is a constant wearing a
    // formula's clothes.
    check(atlas::framework_window_actions(100, 100, 3) == 1, "cadence -> depth 1");
    check(atlas::framework_window_actions(600, 100, 3) == 3, "cadence -> depth 3");
    check(atlas::framework_window_actions(1500, 100, 3) == 6, "cadence -> depth 6");
    check(atlas::framework_window_actions(1000, 100, 2) == 6, "d=2 -> depth 6");
    check(atlas::framework_window_actions(1600, 100, 1) == 17, "cadence -> depth 17");
    check(atlas::framework_window_actions(5000, 100, 3) == 17, "long window -> depth 17");
    check(atlas::framework_window_actions(0, 0, 0) == 1,
          "horizon: degenerate inputs clamp to a safe minimum of 1");

    // DEFAULT policy: adaptive OFF -> the derived minimum, clamped to [1, cap].
    HorizonPolicy def;
    check(!def.adaptive, "horizon: adaptive drain is DEFAULT-OFF");
    check(def.resolve(/*min_actions=*/4, /*empty_permille=*/1000) == 4,
          "horizon: off -> derived minimum regardless of drain pressure");
    check(def.resolve(/*min_actions=*/50, 0) == def.cap,
          "horizon: off -> still clamped to the deadline-bounded cap");

    // ADAPTIVE ON: empty-queue pressure ramps the depth within [min, cap].
    HorizonPolicy ad;
    ad.adaptive = true;
    ad.cap = 8;
    check(ad.resolve(/*min=*/2, /*permille=*/0) == 2,
          "horizon: adaptive, zero drain -> the minimum");
    check(ad.resolve(2, 1000) == 8, "horizon: adaptive, full drain -> the cap");
    check(ad.resolve(2, 500) == 5, "horizon: adaptive, half drain -> midpoint ramp");
    check(ad.resolve(10, 500) == 8, "horizon: adaptive result never exceeds the cap");
    check(ad.resolve(1, 2000) == 8, "horizon: over-range pressure saturates at the cap");
}

// ---- empty-queue robot-ticks FALL vs the depth-1 shape ------------------------
// Two runtimes drive the SAME drain schedule: one staged depth-1 (a single head per
// adopt, the old shape) and one staged the derived multi-action prefix. The
// multi-action runtime empties far less often -- the R4 coverage win, measured.
void empty_queue_ticks_fall_vs_depth_one() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};

    // A window drains up to `window_drain` fronts before the next plan is adopted; the
    // robot has plenty of forward route (an open corridor), so the ONLY thing that makes
    // it run dry is a shallow staged horizon. Each cycle the planner re-appends `depth`
    // fresh route actions behind whatever residual survived, exactly as production does.
    const int window_drain = 3;
    const int windows = 8;

    auto run = [&](int depth) -> long long {
        ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
        std::vector<RobotState> s = {boundary(0, 0, atlas::kEast)};
        long long empty_cycles = 0;
        for (int w = 0; w < windows; ++w) {
            // The residual the planner assumed == what is live now (motion sequence);
            // the fresh prefix is `depth` route actions planned beyond it.
            const std::vector<Act> assumed = rt.staged_queues()[0].normalized();
            const std::vector<Act> prefix(static_cast<std::size_t>(depth), Act::FW);
            std::vector<RobotContinuation> conts;
            conts.push_back(cont(assumed, prefix));
            rt.adopt(make_rolling_gen(w + 1, {Act::FW}, s, conts), s);

            // Execute the window: the simulator consumes up to `window_drain` fronts.
            std::vector<StagedEntry> ents = rt.staged_queues()[0].entries();
            int drop = 0;
            while (drop < window_drain && !ents.empty()) {
                ents.erase(ents.begin());
                ++drop;
            }
            std::vector<StagedQueue> truth(1);
            truth[0] = StagedQueue(std::move(ents));
            rt.reconcile_executed(truth);
            // Count a window in which the robot ran DRY before the next plan arrived.
            if (rt.staged_queues()[0].empty()) ++empty_cycles;
            check(rt.reconcile_mismatches() == 0, "emptyq: no reconcile anomaly");
        }
        check(rt.conservation_ledger(s).closes(), "emptyq: ledger closes at run end");
        return empty_cycles;
    };

    // Depth-1 is the OLD shape (a single head per adopt); the derived R4 horizon spans
    // the communication window so the queue does not run dry (recovery §4.7).
    const int derived = atlas::framework_window_actions(/*min_comm=*/1000, /*tick=*/100, kD);
    check(derived > 1, "emptyq: the derived horizon is deeper than one action");
    const long long depth1_empty = run(1);
    const long long multi_empty = run(derived);
    check(depth1_empty > 0, "emptyq: the depth-1 shape DOES run dry (the problem)");
    check(multi_empty < depth1_empty,
          "emptyq: the multi-action rolling horizon runs dry LESS OFTEN (the R4 win)");
}

}  // namespace

int main() {
    multi_action_prefix_grows_depth();
    per_robot_independent_compose();
    divergent_robot_rejected_unchanged();
    committed_front_preserved_and_extended();
    route_prefix_drops_wait_hints();
    scheduler_first_leg_prefix_is_multi_action();
    horizon_depth_derived_and_adaptive_off_by_default();
    empty_queue_ticks_fall_vs_depth_one();

    if (g_fail != 0) {
        std::fprintf(stderr, "rolling_horizon: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("rolling_horizon: OK (%d checks)\n", g_checks);
    return 0;
}
