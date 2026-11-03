#pragma once
// atlas::ControllerRuntime -- the process-local Atlas PLANNING runtime. After R3 it
// owns ONLY the slow planning domain (recovery 4.1 "PlanningRuntime"): the S1 greedy
// schedule, the guarded post-patch assignment the planner routes, and the R1 oriented
// route per assigned robot feeding the J1 one-action certified PlanGeneration. It has
// NO execution state.
//
// R3 SINGLE EXECUTION OWNER (recovery defect D3; 4.2/7-R3). Execution-side state --
// the residual staged queues, their cursors, GO/STOP command production, generation
// adoption, and the conservation ledger -- moved OUT of this class into the one
// atlas::ExecutionRuntime that the integration bridge delegates to. Previously this
// class ALSO owned an ExecutorCore + residual queue (process_and_tick /
// observe_transition / emergency_all_stop / staged_queues), but the production bridge
// used a DIFFERENT executor, so those tested methods proved nothing about production
// (the D3 split). They are gone: there is exactly one execution-state owner now, and
// it is ExecutionRuntime. This class publishes an immutable PlanGeneration into the
// mailbox; ExecutionRuntime -- alone -- decides whether to adopt it.
//
// Two planning operations mirror the framework call order (Entry::compute runs the
// scheduler then the planner):
//   * schedule(snapshot)          -> AssignmentGeneration  (S1 greedy, validated);
//   * plan(snapshot, assignment)  -> PlanGeneration        (R1 route head -> J1 seed,
//                                                            published atomically).
// Publication is an atomic immutable handle swap (shared_ptr): a stale/failed plan
// leaves the previous generation active (continuity, NEVER a legacy fallback).
//
// Framework-FREE: standard library + atlas headers only. Non-copyable and
// non-movable: the internal route/scheduler hold references to the owned topology.
#include <chrono>
#include <memory>
#include <vector>

#include "core/action.h"           // Act, RouteAction
#include "core/agent_size.h"       // AgentSize
#include "core/episode_snapshot.h"
#include "core/plan_generation.h"  // PlanGeneration
#include "core/robot_state.h"
#include "geom/box_motion.h"       // GridView
#include "joint/fairness_ledger.h"  // FairnessLedger (R5 wait-age)
#include "joint/liveness_repair.h"  // RepairCaps, RepairTelemetry (R5)
#include "core/loss_class.h"       // PlanDisposition (M0)
#include "joint/pibt.h"            // PibtCaps, PibtTelemetry (P4 joint layer)
#include "joint/lllg/planner.h"    // P7/P8: small-map windowed LaCAM entry, seed, banner
#include "joint/route_guide.h"     // RouteGuide (P7: the big-map cell ranking)
#include "route/edge_price.h"       // EdgePriceSnapshot (P3: the quantized price)
#include "route/lane_field.h"       // LaneField (N5b: one-way corridor bias)
#include "joint/priority_seed.h"   // FairnessConfig, SeedConfig
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "runtime/deadline.h"      // Deadline
#include "schedule/greedy_scheduler.h"
#include "schedule/schedule_patch.h"
#include "schedule/reassignment_policy.h"
#include "schedule/reassignment_transaction.h"  // SchedulePatch (R1 patch publication)

namespace atlas {

// Deterministic effort/behaviour knobs for the slice. Defaults keep small maps
// effectively unbounded while staying explicit for larger fleets.
struct RuntimeParams {
    // P4d: FILL THE DEAD PRIORITY FIELD. `priority_key` has read `starvation_urgency` since R4 and
    // NOTHING in this codebase has ever written it -- nor `next_errand_completes_within_prefix`.
    // With `blocked_age` resetting to 0 on every move (fairness_ledger.h:47), a FLOWING fleet
    // resolves every contested cell with `(id + tick/period) % n`: a round robin that knows nothing
    // about who is closest to finishing. This feeds the field the ERRAND AGE -- how long the robot
    // has held THIS task, reset only when it is given a NEW one, and NOT when it moves. DEFAULT-OFF.
    bool errand_age_priority = false;
    // P4d: consecutive YIELDS before a robot is escalated above ALL seniority. Measured, not
    // argued: at 3 the escalation fires on 20-27% of ranked robot-windows on room and orz and
    // swamps the mechanism it protects; the fleet's own no_progress gate (300 ticks stuck, ~30
    // windows) says a TRUE livelock lives past 30. 0 disables the backstop entirely.
    // MEASURED. The bar is decided by the LIVENESS GATE, not by the task count:
    //
    //   bar   maze tasks / no_progress      room    orz     fulfill   escalation (room/orz/maze)
    //     3         (livelock fixed)         224    ...      ...        .201 / .270 / .038  <- SWAMPED
    //     8      260 / 0.057  PASS           260    1118     3039       .040 / .197 / .0008
    //    16      235 / 0.118  FAIL           232    1101     3048       .011 / .135 / .0003
    //    24      234 / 0.111  FAIL           257    1085     3013       .005 / .111 / .0001
    //    48      231 / 0.250  FAIL           253    1131     3013       .000 / .060 / .0001
    //   base     262 / 0.027  PASS           247    1023     2972            (prio off)
    //
    // Above 8 the escalation stops firing on maze (0.03% of ranked robot-windows) and the LIVELOCK
    // COMES BACK: no_progress 0.111-0.250 against a named bar of 0.10. Below it -- at 3 -- the
    // escalation fires on a fifth of room and a quarter of orz and IS the order, which is what
    // erased room's +14.45%.
    //
    // 8 is the only value that keeps the backstop rare enough not to swamp the order and frequent
    // enough to break the livelock it exists for.
    int starvation_bar = 8;
    // P4e: THE DEAD-END BUMP. +10 to the same counter, EVERY window, while the robot stands on a
    // DEGREE-1 cell. A robot in a dead end is not merely unlucky -- it is the CORK: nothing behind
    // it moves until it does. The incumbent escalates it cumulatively until it is gone
    // (planner.cpp:405, :731). Requires errand_age_priority (it feeds the same field). DEFAULT-OFF.
    bool dead_end_bump = false;
    // THE CHURN ARM. The route-refresh loop serves two populations out of one budget: robots with
    // NO path (supply) and robots that already have one (refresh). With this set it refreshes
    // nobody -- only the routeless are searched. It exists to separate the two, because giving the
    // loop more time buys MORE OF BOTH and the measured result was a monotone LOSS on both big
    // maps. DEFAULT-OFF: unset, the planner behaves exactly as it ships.
    bool supply_only = false;
    // FILL-ONLY (LORR_ATLAS_FILL_ONLY, DEFAULT-OFF): run the greedy over the robots and tasks
    // SchedulePatch can actually publish -- unassigned free robots, Available tasks -- instead of
    // over every unlocked robot and every unlocked task. See schedule/ownership_ledger.h.
    bool fill_only = false;
    // THE PRICED ROUTE. lambda for the per-robot route search -- the reference's actual mechanism.
    // 0 (the default) reduces the search EXACTLY to the unpriced shortest path, byte for byte, so
    // the A/B is one number. This is a DIFFERENT knob from price_max: that one prices the shared
    // goal FIELD (which cannot subtract the querying robot); this one prices the per-robot ROUTE
    // (which can, and does).
    int route_price_max = 0;
    // BUILD THE FIELD PRICE FROM FULL ROUTES, not from the four staged actions the executor holds.
    // The reference's flow reduces over whole trajectories (flow.cpp:46-53); atlas's reduces over
    // ~12 ticks of lookahead, and twelve ticks cannot see a jam form. On a map with an exact field
    // a full route is FREE -- descend the field, no search. DEFAULT-OFF.
    bool price_from_routes = false;
    // GAUSS-SEIDEL the route price: each robot's search reads a LIVE flow from which its own route has
    // just been removed, and its NEW route is added back before the next robot searches. That is the
    // reference's Frank-Wolfe (flow.cpp:117-132), and it is what atlas's immutable snapshot cannot do.
    // MEASURED: pricing routes off a shared snapshot made the fleet MORE concentrated, not less.
    // DEFAULT-OFF.
    bool route_price_gs = false;

    // candidate_cap: exact-routed nearest tasks per free robot in the greedy scheduler
    // (<= 0 == all). Bounding this is the R2/D2 fix: candidate_cap=0 exact-routed EVERY
    // available task for EVERY free robot every call. FOUR-POINT WIRED (owner 2nd
    // review finding 8; AGENTS.md hard rule -- no local weakening): (a) env gate
    // LORR_ATLAS_CAND_CAP + the [ATLAS:CONFIG] banner token atlas_cand_cap,
    // (b) scripts/verify_knobs.py VALUE_KNOB_MAP entry, (c) scripts/bench.sh
    // docker -e passthrough, (d) unset/value/garbage arms in config_gate_test.
    // The bridge resolves per-map via default_candidate_cap() then applies the
    // env override through the pure resolve_int_knob() (runtime/config.h).
    int candidate_cap = 8;
    int max_expansions = 0;      // OrientedAStar expansion cap (0 unbounded)
    int certify_max_rounds = 0;  // certificate fixed-point cap (0 unbounded)
    FairnessConfig fairness = {};
    // R5 JOINT LIVENESS REPAIR (recovery §4.8, defect D5). On by default: the seed routes its
    // proposed vector through the priority-correct greedy admission + bounded exact repair
    // instead of the naive priority-blind demotion, so a corridor cannot enter a persistent
    // all-W fixed point. `repair` bounds the exact search (component-local, deadline-bounded).
    bool enable_liveness_repair = true;
    RepairCaps repair = {};
    // R5 GLOBAL REROUTE (recovery §4.8 defect D5 note). The component-local liveness
    // repair cannot break a no-vacancy jam / rotation cycle: no certified action changes
    // any location, and the robot-BLIND single-agent route head re-proposes the SAME
    // blocked forward move every window, so the deadlock re-forms and the fleet enters a
    // PERSISTENT all-W fixed point. This knob is the missing global layer: a robot whose
    // FairnessLedger wait age (consecutive windows it wanted to move but did not) reaches
    // `reroute_wait_age` recomputes its route to its errand AVOIDING the cell it is blocked
    // on, so it takes an alternate path out of the jam and the vacancy the others need
    // appears. A small deterministic threshold keeps the all-W streak bounded (a robot
    // reroutes after at most this many yields) while not churning a merely momentary pass.
    // <= 0 disables the reroute (the pre-reroute local-only behaviour). It engages ONLY
    // when enable_liveness_repair is set (dense/corridor maps), so an open map (repair OFF)
    // is never rerouted. MEASURED why it stays coupled: enabling reroute on the open random
    // map churned catastrophically (47k reroute attempts, throughput 16->10) WITHOUT clearing
    // its end-of-run all-W tail -- on an open map with 400 agents many robots transiently
    // block, so map-agnostic reroute is a net loss. random's open-map gridlock is a distinct
    // CONGESTION problem (lanes/flow), not the D5 corridor-liveness this reroute targets.
    int reroute_wait_age = 2;
    // P4 JOINT DECISION LAYER. The old layer proposed each robot's route head
    // INDEPENDENTLY and let the exact resolver VETO the collisions -- a robot blocked
    // by a stationary robot simply lost its motion, and one action per 10-tick window
    // left 77% of all agent-ticks in W (measured). PIBT pushes the blocker (priority
    // inheritance) and rolls the whole window out as jointly-certified actions. ON by
    // default; the pre-PIBT seed stays reachable for A/B via LORR_ATLAS_PIBT=off.
    bool use_pibt = true;
    // F1: rank against the robot's OWN ROUTE on EVERY map, not only where no per-errand
    // field can exist. Measured: the fleet walks 3.3x-4.3x the shortest distance, and the
    // seven time classes are blind to it. Knob-gated, default OFF until the sanctioned A/B.
    bool guide_everywhere = false;
    // LANE-AWARE ROUTE (LORR_ATLAS_ROUTE_LANES). Bake the one-way lane bias into the RouteGuide
    // d2p and the OrientedAStar route, so ranking a robot against its route no longer freezes it
    // (held_no_better_cell). Inert unless the map pinned lanes (penalty>0); default OFF.
    bool route_lanes = false;
    // P3: lambda on the route's congestion price. 0 == a plain shortest path (the control
    // arm). `price_period` is the cadence in planning windows between snapshots.
    // P4a: THE LANE REQUEST, TRI-STATE. -1 = no knob was set, let the MAP-CLASS PIN decide
    // (default); 0 = OFF forced; >0 = the penalty forced. AGENTS.md: a new mechanism ships
    // default-OFF, and a map-conditional lever is PINNED PER MAP CLASS, never a global default.
    int lane_penalty_request = -1;

    int price_max = 0;
    // THE STARVATION GATE, and it is a GATE, not a predictor. MEASURED, paired ABBA, 8 instances:
    // the congestion price is a large WIN on room (+26.1% at lambda 2, +37.9% at 8) and random_hi
    // (+7.5%), and a real HARM on random (-6.5% at 2, -21.0% at 8). It is not the map and it is not
    // the density -- random and random_hi are the SAME MAP on opposite sides, and room WINS at a
    // LOWER density than random HARMS at.
    //
    // A predicate on `starved` was PRE-REGISTERED and FAILED its own held-out test 2 of 2: it
    // predicted WIN for maze_hi and fulfill_hi and both came back NULL. So it is refuted as a
    // PREDICTOR -- it cannot say where the price will win.
    //
    // But a gate does not have to. A predictor must be right about the SIGN; a gate must only never
    // be ON where the mechanism HARMS. And on all 8 measured instances this one is not:
    //
    //   starved  gate      measured        instance
    //   0.611    ON        WIN   +7.5%     random_hi     <- captured
    //   0.658    ON        null            maze_hi          harmless
    //   0.465    ON        null            fulfill_hi       harmless
    //   0.434    ON        WIN  +26.1%     room          <- captured
    //   0.309    off       (HARM at 8)     fulfill       <- AVOIDED
    //   0.218    off       HARM  -6.5%     random        <- AVOIDED
    //   0.181    off       null            bos
    //   0.172    off       null            maze
    //
    // LATCHED, and never released: the price CHANGES `starved`, so a gate that could close again
    // would oscillate against its own effect and the fleet would plan in two different worlds on
    // alternate windows. Once the fleet has proved it is congestion-bound, it stays priced.
    //
    // Percent. 0 == no gate (the price is simply on, which is what every A/B so far measured).
    int price_gate_bar_pct = 0;
    int price_period = 8;

    // ARM B, and it is not a nicety. `price_shadow` runs the ENTIRE epoch machinery -- observe the
    // staged traffic, seal a snapshot, prewarm a whole second bank of fields, hit the coverage
    // gate, switch -- and then seals at Pmax=0, so every price is zero and every decision is
    // BIT-IDENTICAL to arm A. It costs exactly what arm C costs and changes exactly nothing.
    //
    // If B differs from A by so much as one task, the machinery is perturbing the fleet through
    // some channel other than the price (a stolen budget, a evicted field, a moved cursor) and
    // NOTHING that C measures can be attributed to congestion. It is the arm that makes the other
    // three mean something.
    bool price_shadow = false;

    // WHICH PRICE. The head-on term and the crowd term are SEPARATE ARMS, not one bundle.
    // Bundling them means that if the arm wins we cannot say which half won, and if it loses we
    // cannot say which half lost -- and one of the two halves (charging raw volume) is already
    // under a refutation in this repo (random 486 -> 173). They are separated BEFORE the
    // measurement. `crowd` selects kHeadOnAndCrowd; the default is head-on only.
    bool price_crowd = false;

    // S0e: TRANSACTIONAL UNOPENED-TASK REASSIGNMENT. `reassign_min_improvement_pct` is the gate:
    // 0 means OFF, and OFF is the default. Everything else is a REGISTERED bound, not a magic
    // number -- see SCHEDULER.md 6.4.3 and schedule/reassignment_policy.h.
    ReassignPolicy reassign;
    bool reassign_enabled = false;
    // -1 == no knob: let the MAP-CLASS PIN decide. 0 == OFF forced. >0 == the hysteresis, forced.
    int reassign_request = -1;

    // ARM SEPARATION, and it is not optional. Arm B mixed TWO channels: the CPU and wall clock the
    // prewarm burns, and the CACHE the swap throws away when it replaces a grown field with a
    // barely-warm one. A single shadow arm cannot tell them apart, so a failure could not be
    // attributed and a worker pool could not be justified.
    //
    //   price_publish = false  ->  BUILD the epoch and NEVER publish it. Pure shadow: the cost of
    //                              the computation, and nothing else. (arm B)
    //   price_publish = true   ->  and swap the ready goals in. (arm B2 at Pmax=0; arm C above it)
    bool price_publish = true;
    // S1: price scheduler candidates with a lookup instead of a route search.
    bool cheap_candidate_price = false;
    // P8: the SMALL-MAP windowed LaCAM + Local Guidance planner (LORR_ATLAS_SMALL_LLLG).
    // DEFAULT-OFF everywhere. When set, the controller resolves eligibility ONCE from the map
    // SIGNATURE (never a dimension) and dispatches the LLLG planner on the two registered maps;
    // an incomplete search falls back to the existing pibt_rollout as continuity.
    bool small_lllg = false;
    PibtCaps pibt = {};
};

// Per-map default candidate cap (recovery §4.6 "bounded candidate count per free
// robot"). This is the per-map override HOOK point 7 requires: a caller resolves the
// map-appropriate cap here instead of hardcoding a literal. It stays bounded and
// positive; the component filter protects the budget, so 32 remains the reviewed
// conservative default on the maps it was measured on.
//
// BIG-MAP PIN (P3, map-conditional-lever discipline -- a measured per-map value,
// never a global change). The scheduler exact-routes up to `cap` candidates per FREE
// robot, so one window costs robot_count x cap searches. With the owned A* scratch
// (route/oriented_astar.h) one search MEASURED at:
//     fulfill 140x500   : 3.9 us   -> 2500 robots x 32 = 80k searches ~ 312 ms
//     orz     656x1491  : 7.5 us   -> 1800 robots x 32 = 58k searches ~ 432 ms
//     iron    1912x1800 : 16.4 us  -> 2000 robots x 32 = 64k searches ~ 1050 ms  (!)
// The scheduler's share is HALF the planning window (framework_bridge_entry.cpp: the
// window is shared with the planner entry), so on the two HUGE maps the full cap
// cannot fit and the deadline would cut most robots off unassigned -- the fleet then
// idles. A cap of 4 there costs 8k searches ~ 128 ms on iron and 54 ms on orz, which
// fits with room to spare, while the component-filtered Manhattan pre-ranking still
// offers the four NEAREST REACHABLE tasks. Maps at or below the 250k-cell threshold
// (maze 1k, random 4k, room 9k, fulfill 70k cells) keep the reviewed 32 unchanged.
inline int default_candidate_cap(int rows, int cols, int /*robot_count*/) {
    const long long cells = static_cast<long long>(rows) * cols;
    return cells > 250000 ? 4 : 32;
}

// The immutable published assignment (IMPLEMENTATION_PLAN 3.1 "AssignmentGeneration").
// The one-action slice publishes the complete robot -> task-id vector, its generation
// id, and the legality verdict; the richer ownership-proof/objective fields are A10.
// It lives here (not core/) for the slice so it stays inside this worker's ownership;
// a later node may promote it to core/assignment_generation.h.
class AssignmentGeneration {
public:
    AssignmentGeneration(long long generation_id, std::vector<int> assignment,
                         bool legal)
        : generation_id_(generation_id),
          assignment_(std::move(assignment)),
          legal_(legal) {}

    long long generation_id() const { return generation_id_; }
    // Per robot: the assigned revealed unfinished task id, or -1.
    const std::vector<int>& assignment() const { return assignment_; }
    // The scheduler's self-validated legality verdict (SCHEDULER.md 2). Always true
    // for a published generation; carried so the caller can assert it.
    bool legal() const { return legal_; }
    int robot_count() const { return static_cast<int>(assignment_.size()); }

private:
    long long generation_id_;
    std::vector<int> assignment_;
    bool legal_;
};

// ---- N2 (S3b): the acceptance guard's decision rule, pure and testable --------------
// The S3 HARM shipped through an UNCONDITIONAL acceptance: the controller adopted any
// `complete` LLLG plan, so an 87%-wait plan drained the executor window after window.
// This is the mechanism-independent defense: adopt the LLLG plan ONLY when its per-slot
// motion supply (motions across all robots and slots, normalised per slot because LLLG
// rows may be LONGER than the rollout's) is >= what the continuity rollout would supply.
// Ties adopt: the guard exists to stop under-supply, not to strip LLLG's authority.
// Integer cross-multiplication only -- no float ever reaches the decision. The two
// zero-slot edges are pinned by lllg_guard_test: a rollout with no slots supplies
// nothing (adopt); an LLLG plan with no slots never outranks a rollout that moves.
inline bool lllg_guard_adopts(const PibtPlan& lllg, const PibtPlan& rollout) {
    // TOTAL motion supply, not a per-slot share. The staged queue carries motions ONLY
    // (waits are skipped, exec/stage_prefix.h), so every planned motion is real supply
    // and a per-slot normalisation is not an executor quantity. The first shipped form
    // WAS the per-slot cross-multiplication, and the diag harness measured it rejecting
    // 53 of 60 healthy windows: LLLG's 5-slot rows carry terminal-hold padding, so they
    // lost the share comparison to 4-slot rollout rows while supplying no fewer motions
    // (last-20 proxy fell 53 -> 47 of OFF's 61). Padding is not a shortfall; only a
    // lower motion COUNT is. Ties adopt: LLLG keeps authority at equal supply.
    long long lllg_motions = 0;
    long long lllg_slots = 0;
    for (const std::vector<Act>& r : lllg.actions) {
        lllg_slots += static_cast<long long>(r.size());
        for (const Act a : r) {
            if (is_motion(a)) ++lllg_motions;
        }
    }
    long long roll_motions = 0;
    for (const std::vector<Act>& r : rollout.actions) {
        for (const Act a : r) {
            if (is_motion(a)) ++roll_motions;
        }
    }
    // A complete plan with zero slots supplies nothing: adopt only against a rollout
    // that also supplies nothing (defensive; the planner never returns depth 0 as
    // complete).
    if (lllg_slots == 0) return roll_motions == 0;
    return lllg_motions >= roll_motions;
}

// N2 (S3b): the per-robot HOLD-STREAK update, pure and testable. A robot's streak is
// the count of consecutive PUBLISHED windows in which it had an errand and its row
// carried no motion (FW/CR/CCR); any published motion -- or losing the errand --
// resets it, and an errand robot whose row is EMPTY was supplied nothing, which is a
// hold. Returns the fleet max, the value the [ATLAS:LLLG] line surfaces. Visibility
// only: nothing reads it back into a decision. It exists because the all-wait detector
// is structurally blind to a partial hold (all_wait_streak_max stayed 0 through the
// entire S3 collapse -- a few robots always move).
inline long long lllg_hold_streak_update(const std::vector<std::vector<Act>>& rows,
                                         const std::vector<int>& goal_cell,
                                         std::vector<int>& streaks) {
    long long fleet_max = 0;
    const std::size_t n = streaks.size();
    for (std::size_t i = 0; i < n; ++i) {
        bool moved = false;
        if (i < rows.size()) {
            for (const Act a : rows[i]) {
                if (is_motion(a)) {
                    moved = true;
                    break;
                }
            }
        }
        const bool errand = i < goal_cell.size() && goal_cell[i] >= 0;
        streaks[i] = (errand && !moved) ? streaks[i] + 1 : 0;
        if (streaks[i] > fleet_max) fleet_max = streaks[i];
    }
    return fleet_max;
}

class ControllerRuntime {
public:
    // The penalty the map-class pin applies. A BIAS, not a ban: a robot whose only route is
    // against the flow must still be able to take it (a penalty large enough to act as a wall
    // cut 31 cells out of maze and the fleet could not reach them).
    static constexpr int kLanePinPenalty = 2;

    // P3: how much of the fleet's ACTIVE GOALS must be warm before the price epoch may switch.
    // The gate is over the goals that matter, not over the map -- a field nobody asks for is not
    // coverage. Below the gate the OLD epoch continues, which is always correct.
    static constexpr double kPriceCoverageGate = 0.90;

    // The prewarm's allowance for ONE window, and the most it may spend on ONE goal before moving
    // on. Both are small on purpose: the prewarm is preparing a window it is not in, and the fleet
    // in front of it comes first. The per-goal slice is what makes it interruptible -- a field that
    // does not finish resumes next window rather than being abandoned, which is what let a
    // half-built field stay uncounted forever and made the coverage gate unpassable.
    static constexpr long long kPrewarmWindowBudget = 60000;
    static constexpr long long kPrewarmGoalSlice = 4000;

    // Settling ONE demanded cell means growing the field out to it -- so the cost is not one
    // expansion but the whole ball of cells nearer than it. This is the crude multiplier that turns
    // "cells the fleet asked about" into "expansions the prewarm must pay", and it is deliberately
    // conservative: the point of the estimate is to find out whether the design is off by 2x or by
    // 200x, and at 200x no constant matters.
    static constexpr double kSettleCostPerDemandCell = 50.0;

    // `grid` is the fixed map; its map pointer must outlive the runtime (the scheduler
    // references the owned topology built from it). `agent_size` is the resolved
    // geometry box side (tests pass AgentSize{1.0f}). `robot_count` sizes all
    // per-robot planning state. Throws std::invalid_argument on a malformed grid or a
    // negative robot_count.
    ControllerRuntime(GridView grid, AgentSize agent_size, int robot_count,
                      RuntimeParams params = RuntimeParams{});

    ControllerRuntime(const ControllerRuntime&) = delete;
    ControllerRuntime& operator=(const ControllerRuntime&) = delete;
    ControllerRuntime(ControllerRuntime&&) = delete;
    ControllerRuntime& operator=(ControllerRuntime&&) = delete;

    // scheduler->plan: the S1 greedy assignment from the executor-predicted
    // planning-start states, validated for legality before publication. Publishes the
    // AssignmentGeneration atomically and returns a copy. Throws on a robot-count
    // mismatch between the snapshot and this runtime. The no-deadline overload applies
    // no wall-clock bound; the deadline overload stops assigning free robots once the
    // deadline expires (recovery §2.5/§4.5), still publishing a legal generation.
    AssignmentGeneration schedule(const EpisodeSnapshot& snap);
    AssignmentGeneration schedule(const EpisodeSnapshot& snap,
                                  const Deadline& deadline);

    // R1 (owner 2nd review finding 2): publish the guarded SchedulePatch ITSELF --
    // never a full assignment vector frozen at schedule time. The schedule-time copy
    // was the finding-2 defect: a locked robot completing AFTER the bridge snapshot
    // left the old task in the published copy while the framework's live truth went
    // to -1, so the planner routed a task the framework no longer accepts. The patch
    // (free-robot changes only, with expected-slot guards) is composed onto the
    // PLANNER'S OWN fresh snapshot at plan time via compose_assignment(), so every
    // slot the main thread changed since schedule time is read from the fresh
    // observation, not the frozen copy. Atomic immutable handle swap.
    void publish_patch(std::shared_ptr<const SchedulePatch> patch);
    std::shared_ptr<const SchedulePatch> front_patch() const { return front_patch_; }

    // Compose the assignment the planner ROUTES for THIS plan call: the FRESH
    // snapshot's accepted_assignments() (which reflects every completion/opening the
    // main thread performed up to plan entry) plus the published patch's free-robot
    // changes, each entry re-qualified against the fresh observation (slot still
    // matches AND the proposed task is still Available -- see
    // SchedulePatch::apply_guarded). With no published patch the composed assignment
    // is the fresh accepted schedule (locks only). Publishes the composed generation
    // atomically (front_assignment()/accepted_assignment() views) and returns a copy.
    AssignmentGeneration compose_assignment(const EpisodeSnapshot& snap);

    // planner->plan: per assigned robot, an R1 oriented route from its planning-start
    // state to its next errand; the route HEAD feeds the J1 priority_seed, which
    // produces the one-action certified PlanGeneration. Published as ONE atomic
    // immutable handle. On a build failure the previous generation stays active
    // (continuity); the returned copy is whatever generation is now front. The
    // deadline overload stops computing route heads once the deadline expires
    // (remaining robots get no head and wait); the no-deadline overload is unbounded.
    PlanGeneration plan(const EpisodeSnapshot& snap, const AssignmentGeneration& asg);
    PlanGeneration plan(const EpisodeSnapshot& snap, const AssignmentGeneration& asg,
                        const Deadline& deadline);

    // R4 rolling-horizon overload (recovery §4.7, §7-R4). In addition to the J1 one-tick
    // certified generation (the certified head vector), it computes a per-robot bounded
    // ROUTE PREFIX of up to `horizon_depth` motions -- the multi-action rolling-horizon
    // supply the bridge appends to each robot's residual so the queue does not run dry
    // between plans. A committed robot gets an EMPTY prefix (its committed front is the
    // residual, preserved). The prefixes are exposed via route_prefixes() for the bridge
    // to stamp as per-robot continuations. `horizon_depth <= 1` reproduces the depth-1
    // head-only shape. The certified generation returned is unchanged from the deadline
    // overload; the prefixes are the ONLY addition.
    PlanGeneration plan(const EpisodeSnapshot& snap, const AssignmentGeneration& asg,
                        const Deadline& deadline, int horizon_depth);

    // ---- read-only views of the owned planning state ------------------------
    int robot_count() const { return robot_count_; }
    // The last published accepted assignment (robot -> task id or -1).
    const std::vector<int>& accepted_assignment() const {
        return accepted_assignment_;
    }
    // The current front generations (nullptr before the first publication).
    std::shared_ptr<const AssignmentGeneration> front_assignment() const {
        return front_assignment_;
    }
    std::shared_ptr<const PlanGeneration> front_plan() const { return front_plan_; }

    // The per-robot ROUTE PREFIXES computed by the most recent plan() call (recovery
    // §4.7): each entry is a bounded motion-only sequence (empty for a committed robot,
    // an at-goal/unreachable robot, or a robot the deadline cut before its route was
    // built). The bridge reads these on the SAME (planner) thread that called plan().
    // Sized to robot_count() after any plan(); empty vectors before the first plan().
    // P10c: the planner's TEMPORAL schedule per robot -- the same actions as the staged
    // prefix, but with the planned WAITS still at their true slots. The executor's order
    // structure must be built from THIS, not from the motion-only queue: strip the waits
    // and a robot that planned to yield first looks like it moves first.
    const std::vector<std::vector<Act>>& order_schedules() const {
        return last_order_schedules_;
    }

    const std::vector<std::vector<Act>>& route_prefixes() const {
        return last_route_prefixes_;
    }

    // ---- deadline / route-supply telemetry (recovery §6.1) ------------------
    // The deadline TIER the last plan() reached: 0 == Tier 0 continuity (the
    // certificate did NOT begin because the deadline had expired -- the last plan or a
    // safe all-wait floor was returned); 1 == the heads were refreshed and the fleet
    // certificate ran (a fresh certified generation). -1 before the first plan().
    int last_plan_tier() const { return last_plan_tier_; }
    // Persistent route-cache counts, delegated to the owned scheduler.
    long long route_cache_hits() const { return scheduler_.route_cache_hits(); }
    long long route_cache_misses() const { return scheduler_.route_cache_misses(); }
    long long route_cache_invalidations() const {
        return scheduler_.route_cache_invalidations();
    }
    long long candidates_evaluated() const {
        return scheduler_.candidates_evaluated();
    }
    long long astar_expansions() const { return scheduler_.astar_expansions(); }

    // ---- R5 joint-liveness telemetry (recovery §6.1/§6.3) -------------------
    // The joint-repair telemetry from the LAST plan() call (components repaired/unresolved,
    // inheritance events, exact-search effort). Zeroed before the first plan() and on any
    // plan that did not run the repair (e.g. deadline Tier 0 continuity).
    const RepairTelemetry& last_repair_telemetry() const { return last_repair_; }
    // P4: the joint layer's engagement for the last plan (pushes, demotions, budget).
    const PibtTelemetry& last_pibt_telemetry() const { return last_pibt_; }

    // ---- P7/P8 LLLG eligibility receipt + last-window verdict ----------------
    // Resolved ONCE at construction from the map SIGNATURE. `active` is what the MAP
    // resolved, not what the knob asked -- a request with active=0 is not engagement.
    bool small_lllg_active() const { return lllg_active_; }
    const char* small_lllg_reason() const { return lllg_reason_; }
    const char* small_lllg_profile() const { return profile_.name(); }
    // The four eligibility tokens the verifier greps, printing BOTH the request and what
    // the map resolved. Qualified so it names the free function, not this member.
    std::string small_lllg_banner() const {
        return atlas::small_lllg_banner(params_.small_lllg, lllg_active_, lllg_reason_,
                                        profile_.name());
    }
    // The last window's LLLG telemetry/outcome (kDisabled when the knob is off; reset to
    // kContinuity at the top of every plan() so an expired window is never left wearing the
    // previous window's kSelected).
    LllgTelemetry last_lllg_telemetry() const { return last_lllg_tel_; }
    LllgOutcome last_lllg_outcome() const { return last_lllg_outcome_; }
    // The accepted LLLG generation. Set ONLY by a publication (a complete plan); a
    // continuity or an expired window leaves the previous accepted generation untouched.
    long long accepted_lllg_generation() const { return accepted_lllg_generation_; }
    // N2 (S3b): the acceptance-guard rejection RUNNING TOTAL (complete LLLG plans
    // refused for under-supplying motion against the continuity rollout) and the
    // fleet-max hold streak (consecutive published windows with an errand and no
    // motion). Both are stamped into last_lllg_telemetry() every LLLG window, so the
    // [ATLAS:LLLG] line carries them; the OFF path never touches either.
    long long lllg_guard_rejections() const { return lllg_guard_rejections_; }
    long long lllg_hold_streak_max() const { return lllg_hold_streak_max_; }
    // Whether the last plan() published an ALL-WAIT certified generation while reachable work
    // existed (a robot had a route head). This is the all-W fixed-point signal the R5 exit
    // gate watches.
    bool last_plan_all_wait_with_work() const { return last_all_wait_with_work_; }
    // Consecutive plan() calls that were all-wait WHILE reachable work existed. The R5 exit
    // requires this never grow beyond two planning windows. Reset to 0 whenever any robot
    // moves or no reachable work remains.
    long long all_wait_streak() const { return all_wait_streak_; }

    // P8: WHO IS TRYING TO GET SOMEWHERE. The fleet-utilisation gate must separate a
    // robot the PLANNER starved (errand, empty queue) from one the SCHEDULER never gave
    // work to. Only the planner knows which is which, and only it sees the task pool.
    // Published once per window and read on the main thread after the planner joins.
    const std::vector<char>& errand_flags() const { return errand_flags_; }

    // M0: the joint layer's per-robot verdict for the window just planned. The executor
    // cannot derive it -- "the planner held it" and "the plan was lost on the way to the
    // queue" both look like an empty queue, and they have different owners.
    const std::vector<PlanDisposition>& plan_disposition() const {
        return plan_disposition_;
    }

    // M0 (route efficiency): per robot, the errand it is chasing and the SHORTEST distance
    // to it, measured once at the moment the errand was handed over. The seven loss classes
    // attribute TIME; they cannot see that a robot sprinting down a path twice as long as
    // necessary is 100% "productive" and 50% wasted. Forwards-spent / this = the detour
    // factor, and on the measured evidence it is the biggest single term in the 2x gap.
    const std::vector<int>& errand_cells() const { return errand_cell_; }
    const std::vector<int>& errand_shortest() const { return errand_shortest_; }
    long long guide_refreshes() const { return guide_refreshes_; }
    long long price_builds() const { return price_builds_; }
    long long unpriced_paths() const { return unpriced_paths_; }

    // ------------------------------------------------------------- THE ROUTE-SUPPLY LEDGER --
    // WHY A ROBOT HAS NO ROUTE, split into the two causes that demand OPPOSITE fixes. Above the
    // large-map switch the exact field is gone and a robot's ONLY wall-aware distance is its own
    // route; without one, PIBT ranks its five candidate cells by the MANHATTAN bound, which cannot
    // see a wall. Measured on the shipped baseline: 46.7% of every ranking on ironmini and 24.2% on
    // orz is made that way, and those are exactly the instances whose named liveness gate FAILS.
    //
    // But "no route" is not a cause, it is an outcome, and cached_route() collapses THREE causes
    // into one nullptr. These four counters separate the only two that can be acted on:
    //
    //   demand   - robot-windows that entered needing a path (errand, uncommitted, no valid path)
    //   searched - of those, a search that actually RAN
    //   found    - of those, a search that came back with cells
    //
    //   demand - searched = NEVER SEARCHED. The deadline cut the loop before reaching the robot.
    //                       The fix is the BUDGET's allocation -- who gets searched, and how often.
    //   searched - found  = SEARCHED AND FAILED. The A* ran and could not reach the goal in time.
    //                       The fix is the SEARCH -- no ordering policy can rescue it.
    //
    // These are different nodes, and guessing which one is live is how three counters in this
    // campaign came to measure the wrong quantity. So it is measured, not reasoned about.
    long long route_demand() const { return route_demand_; }
    long long route_searched() const { return route_searched_; }
    long long route_found() const { return route_found_; }

    // DID THE d2p CEILING BIND? route_guide_ shares ONE expansion budget across the whole fleet
    // per window (min(1e6, robots*200 + 20000)). When it runs out mid-window every robot still to
    // be ranked gets kUnknown -- the wall-blind bound -- in PRIORITY ORDER, so the starvation is
    // not even uniform. Whether that happens is a fact about the ceiling and is read off the
    // ceiling, never inferred from the fallback count.
    long long guide_windows() const { return guide_windows_; }
    long long guide_budget_dry_windows() const { return guide_budget_dry_windows_; }
    long long guide_expansions() const { return guide_expansions_; }

    // ------------------------------------------------------------------------------- P3 --
    // THE TRAFFIC THAT ACTUALLY REACHED THE EXECUTOR. Called once per window, after adoption,
    // with what each robot is now HOLDING -- never with what the planner merely proposed. On
    // fulfill 28.6% of everything published is cut by the order before it runs; charging for
    // that intent would charge for traffic that never happens.
    void observe_staged(const std::vector<RobotState>& states,
                        const std::vector<std::vector<Act>>& staged_motions);

    // WHAT ACTUALLY REACHED A DECISION. `epochs_started` counts snapshots sealed; `epochs_published`
    // counts the ones whose fields were swapped in, and ONLY those touched the planner. Reporting
    // one number for both is how a mechanism that never landed gets reported as having run 199
    // times.
    long long price_epochs_started() const { return epochs_started_; }
    long long price_epochs_published() const { return goal_distance_.epochs_committed(); }
    long long price_goals_swapped() const { return goal_distance_.goals_switched(); }
    long long price_goals_ready() const { return goals_ready_; }
    double price_robot_coverage() const { return robot_coverage_; }
    long long price_field_bytes_peak() const { return field_bytes_peak_; }

    // ------------------------------------------------------- THE SCALING QUESTION, MEASURED --
    // Can a per-goal price field EVER reach the fleet on this map, at any thread count?
    //
    // A goal's field must settle the cells the fleet ASKS of it. That costs work. The goal only
    // EXISTS for as long as the errand does. If the work takes longer than the errand lasts, the
    // field is warm exactly when nobody needs it any more -- and no number of workers fixes that,
    // because it is not a throughput problem, it is a LIFETIME problem. Parallelism would only get
    // us to the wrong answer sooner.
    //
    //     windows_to_coverage  >=  goal_lifetime_windows   =>  the design is unfit for this map
    //
    // and the answer is then a different design (a hot-goal subset, a long-period price, a
    // hierarchical field), not a bigger machine.
    long long active_goals() const { return active_goals_seen_; }
    double demand_per_goal() const { return demand_per_goal_; }
    double settle_rate_per_window() const { return settle_rate_; }
    double goal_lifetime_windows() const { return goal_lifetime_; }
    double windows_to_coverage() const { return windows_to_coverage_; }
    long long epoch_work() const { return epoch_work_; }
    // Whether P3 CAN reach a decision on this map at all. On a map over kLargeMapCells the distance
    // oracle is not exact, PIBT never reads the field, and a priced field is a priced field nobody
    // looks at. That is a NO-OP by construction, and it must not be confused with a coverage of 0.
    bool price_eligible() const { return goal_distance_.exact(); }

    // The fleet's measured starvation, handed in once per window by the bridge (which owns the
    // FleetUtilization). Latches the price open; never closes it. Before the gate opens the price
    // is 0, so the planner is byte-identical to the unpriced one -- which is what makes an A/B
    // against a gated arm mean something.
    void observe_fleet_starvation(double starved_share) {
        if (params_.price_gate_bar_pct <= 0) return;   // no gate: the price is simply on
        if (price_gate_open_) return;                  // latched
        // WARM UP FIRST. `starved_share` is a CUMULATIVE ratio, and in the opening windows its
        // denominator is tiny: one stuck robot out of a handful of errand-ticks reads as a starving
        // fleet. A latch fired by that noise never re-closes.
        //
        // MEASURED, and it is why this guard exists: with no warm-up the gate opened on maze in 8 of
        // 8 seeds -- a 40-robot fleet whose starved share NEVER EXCEEDS 0.194 in any heartbeat of any
        // run. It opened on nothing but the first two windows' arithmetic. It happened to be harmless
        // there, and that is luck, not a property: the whole safety argument for this gate is that an
        // UNSEEN map behaves like the shipped planner until the fleet itself proves otherwise, and a
        // latch that trips on startup noise does not have that property.
        //
        // The real signal is slow: room does not cross the bar until roughly a fifth of the way in.
        // Waiting 20 windows (200 ticks) costs that signal nothing and costs the noise everything.
        if (plan_gen_id_ < kGateWarmupWindows) return;
        if (starved_share * 100.0 > static_cast<double>(params_.price_gate_bar_pct)) {
            price_gate_open_ = true;
            price_gate_opened_gen_ = plan_gen_id_;
        }
    }
    static constexpr long long kGateWarmupWindows = 20;
    bool price_gate_open() const { return price_gate_open_; }
    long long price_gate_opened_gen() const { return price_gate_opened_gen_; }
    // THE PRICE THIS WINDOW ACTUALLY CHARGES. Zero until the gate opens.
    int effective_price_max() const {
        if (params_.price_gate_bar_pct <= 0) return params_.price_max;
        return price_gate_open_ ? params_.price_max : 0;
    }
    // S0e. The proposals the LAST schedule() produced -- the bridge turns them into a transaction,
    // because only the bridge has the executor (and therefore the suffix identities) and the live
    // vector. The scheduler proposes; it does not publish.
    const std::vector<ReassignProposal>& reassignment_proposals() const { return reassign_props_; }
    ReassignCooldown& reassignment_cooldown() { return reassign_cooldown_; }
    long long reassign_eligible() const { return reassign_eligible_; }
    long long reassign_proposed() const { return reassign_proposed_; }
    int reassign_pct() const {
        return params_.reassign_enabled ? params_.reassign.min_improvement_pct : 0;
    }
    bool reassign_pinned() const { return reassign_pinned_; }
    // THE ASSIGNMENT GENERATION THIS PLAN WAS PLANNED AGAINST. The bridge stamps it onto every
    // robot at ingress, and the S0e barrier compares it with the ACCEPTED assignment generation.
    // The PlanGeneration's own id counts PLANS, not assignments: comparing two different counters
    // is how a barrier lifts on the wrong plan.
    long long planned_against_assignment() const { return assignment_gen_id_; }

    long long price_epochs() const { return goal_distance_.epochs_committed(); }
    long long price_epochs_abandoned() const { return goal_distance_.epochs_abandoned(); }
    long long price_epoch_age() const { return plan_gen_id_ - epoch_started_gen_; }
    double price_coverage() const { return last_coverage_; }
    long long price_total() const { return active_price_ ? active_price_->total() : 0; }
    long long field_bytes() const { return goal_distance_.field_bytes(); }
    long long prewarm_expansions() const { return prewarm_expansions_; }

    // M0-cut v2, AXIS 2 -- THE RE-SEARCH BILL, and it is the ceiling on P1.
    //
    // The order cuts a robot's staged motions; the ledger says WHY, and `retainable_motions`
    // says the suffix was still legal. Neither says what KEEPING it would have SAVED. A
    // persistent route store saves exactly one thing: the search the next window would
    // otherwise run for that robot. So price that search, on the robots that were cut and on
    // the robots that were not -- and note that a cut robot which STOOD STILL presents the same
    // route-cache key it did last window and is served for nothing. If the misses are already
    // ~0, P1 has nothing to give back, and no amount of retainable suffix changes that.
    void set_prior_cut(const std::vector<char>* flags) { prior_cut_ = flags; }
    long long research_cut_lookups() const { return research_cut_lookups_; }
    long long research_cut_misses() const { return research_cut_misses_; }
    long long research_cut_expansions() const { return research_cut_expansions_; }
    long long research_cut_us() const { return research_cut_us_; }
    long long research_other_lookups() const { return research_other_lookups_; }
    long long research_other_misses() const { return research_other_misses_; }
    long long research_other_expansions() const { return research_other_expansions_; }
    long long research_other_us() const { return research_other_us_; }
    double prio_urgency_mean() const {
        return prio_urgency_n_ > 0 ? static_cast<double>(prio_urgency_sum_) /
                                         static_cast<double>(prio_urgency_n_)
                                   : 0.0;
    }
    long long prio_urgency_max() const { return prio_urgency_max_; }
    // THE BAR'S CROSSING RATE. If this is a large share of prio_urgency_n(), the escalation is not
    // a backstop -- it IS the order, and the errand age it was meant to protect has been swamped.
    long long prio_escalations() const { return prio_escalations_; }
    long long prio_urgency_n() const { return prio_urgency_n_; }
    long long dead_end_bumps() const { return dead_end_bumps_; }
    long long lane_cells() const { return lanes_.corridor_cells(); }
    long long map_cells() const { return lanes_.cells(); }
    bool lanes_connected() const { return lanes_.connected(); }
    // WHICH ORIENTATION ACTUALLY SHIPPED. `connected` is not enough to identify the arm:
    // Robbins' DFS orientation is ALSO strongly connected, and it was measured at fulfill
    // 470 -> 186. It no longer exists as a fallback, so this must now always be true wherever
    // there are lanes at all -- and the banner says so, because an arm you cannot name in the
    // log is an arm you cannot claim a number for.
    bool lanes_alternating() const { return lanes_.alternating(); }
    // The RESOLVED penalty -- after the map-class pin has had its say. This is what the banner
    // must print: an arm you cannot name in the log is an arm you cannot claim a number for.
    int lane_penalty() const { return params_.pibt.lane_penalty; }
    bool lanes_pinned() const { return lane_pinned_; }
    long long lane_runs() const { return lanes_.runs(); }
    long long free_cells() const { return free_cells_; }
    // The persistent wait age accrued for a fleet position (fairness, recovery §4.8
    // deliverable 4). Exposed for telemetry / test.
    long long wait_age(int robot) const { return fairness_ledger_.wait_age(robot); }
    // R5 GLOBAL REROUTE telemetry (recovery §4.8 D5). Cumulative over the runtime's life
    // (monotone, like the route-cache counters). `reroute_attempts()` counts every
    // persistently blocked robot a plan() cycle tried to reroute; `reroutes_engaged()`
    // counts those that got a non-empty ALTERNATE prefix (the jam had a bypass). A reroute
    // that finds no alternate (a true dead-end) counts as an attempt but not an engagement.
    long long reroute_attempts() const { return reroute_attempts_; }
    long long reroutes_engaged() const { return reroutes_engaged_; }
    // D5 ESCALATION (owner 2nd review finding 1): true when the all-W streak has
    // reached the §8.1 two-window bar, so the NEXT plan() force-engages the joint
    // repair + reroute regardless of the per-map gate. Clears when any robot moves.
    bool liveness_escalated() const { return escalate_liveness_; }

private:
    // Build an all-wait PlanGeneration (a safe fixed point) for the continuity path
    // when no front plan exists yet and a candidate build failed.
    PlanGeneration all_wait_generation(long long generation_id,
                                       const std::vector<RobotState>& states) const;

    GridView grid_;
    AgentSize agent_size_;
    int robot_count_;
    RuntimeParams params_;
    OrientedTopology topology_;   // owned; the scheduler references it
    GreedyScheduler scheduler_;   // owns the persistent route supply (its A* + cache)

    std::vector<int> accepted_assignment_;      // last published assignment
    long long assignment_gen_id_ = 0;
    // R1 (finding 2): the published guarded patch the planner composes onto its own
    // fresh snapshot (atomic immutable handle; nullptr before the first schedule).
    std::shared_ptr<const SchedulePatch> front_patch_;
    long long plan_gen_id_ = 0;
    int last_plan_tier_ = -1;                   // deadline tier reached by last plan()
    std::shared_ptr<const AssignmentGeneration> front_assignment_;
    std::shared_ptr<const PlanGeneration> front_plan_;
    // R4 (recovery §4.7): the per-robot route prefixes from the last plan() call.
    std::vector<std::vector<Act>> last_route_prefixes_;
    std::vector<std::vector<Act>> last_order_schedules_;
    // R5 (recovery §4.8): persistent wait-age fairness fed into the priority key, and the
    // joint-liveness telemetry / all-W streak of the last plan().
    // P4b: the CELL distance-to-goal oracle PIBT ranks with (lazy backward BFS per
    // goal, LRU-bounded). Owned here so its cache survives across planning windows.
    GoalDistance goal_distance_;
    RouteGuide route_guide_;
    FairnessLedger fairness_ledger_;
    RepairTelemetry last_repair_;
    PibtTelemetry last_pibt_;
    // P7/P8 LLLG state. `lllg_active_`/`lllg_reason_` are resolved once in the ctor from the
    // map signature; `profile_` is the pre-registered h5_phi8_m1. `accepted_lllg_seed_` is the
    // immutable snapshot the next window warm-starts from -- replaced only on a publication.
    bool lllg_active_ = false;
    const char* lllg_reason_ = "disabled";
    SmallLllgProfile profile_;
    LllgTelemetry last_lllg_tel_;
    LllgOutcome last_lllg_outcome_ = LllgOutcome::kDisabled;
    long long accepted_lllg_generation_ = -1;
    AcceptedLllgSeed accepted_lllg_seed_;
    // N2 guard + streak state (cross-window; LLLG windows only). The streak vector is
    // sized lazily on the first LLLG window so construction stays untouched.
    long long lllg_guard_rejections_ = 0;
    std::vector<int> lllg_hold_streaks_;
    long long lllg_hold_streak_max_ = 0;
    bool last_all_wait_with_work_ = false;
    long long all_wait_streak_ = 0;
    std::vector<char> errand_flags_;
    std::vector<PlanDisposition> plan_disposition_;
    std::vector<int> errand_cell_;
    std::vector<int> errand_shortest_;
    long long refresh_cursor_ = 0;   // F1: where the rotating route refresh resumes
    long long guide_refreshes_ = 0;
    // THE THREE OBJECTS, and they are three for a reason the type now enforces.
    //   usage_        -- MUTABLE. The traffic being accumulated for the NEXT epoch.
    //   active_price_ -- IMMUTABLE, OWNED. What the fields the fleet is being scored against were
    //                    BUILT with. It dies when the last of those fields does.
    //   (the warming snapshot lives inside GoalDistance, owned the same way.)
    // The previous version had ONE object and overwrote it at each epoch, while the active fields
    // still pointed into it -- so epoch N's fields were read against epoch N+1's prices. That is
    // precisely the torn world the two banks exist to prevent, reintroduced one line under the
    // comment saying so. EdgePriceSnapshot now has no method that can change it.
    EdgePriceBuilder usage_;
    std::shared_ptr<const EdgePriceSnapshot> active_price_;
    long long price_builds_ = 0;
    long long unpriced_paths_ = 0;
    long long guide_windows_ = 0;
    long long guide_budget_dry_windows_ = 0;
    long long guide_expansions_ = 0;
    long long route_demand_ = 0;
    long long route_searched_ = 0;
    long long route_found_ = 0;
    // ONE ROBOT, ONE ENTRY. Both route loops can reach the same robot in the same window: the
    // first searches it because its errand changed, and if that search comes back empty the
    // second sees a routeless robot and searches it AGAIN. Counted twice, `searched` can exceed
    // `demand` and `cut` goes negative -- an unclosed ledger, which is exactly the failure this
    // campaign has now made three times. So the attempt is stamped, per window, per robot.
    std::vector<unsigned char> route_attempted_;

    // P3. `price_` is the SEALED snapshot the ACTIVE fields were built against. `epoch_usage_` is
    // the one being accumulated for the NEXT epoch -- they are two objects on purpose, because a
    // snapshot that is still being written to is not a snapshot.
    long long epoch_started_gen_ = 0;
    double last_coverage_ = 0.0;
    long long prewarm_expansions_ = 0;
    // AXIS 2: the re-search bill, split by whether the ORDER CUT the robot last window.
    // One sample brackets ONE per-robot route call. Every route-producing site is bracketed:
    // which one is live depends on whether PIBT is on (it is, in every shipped arm) and on
    // whether the map has an exact field -- and a probe placed in only one of them measured a
    // clean 0.00% on all six maps because the planner never took that branch.
    struct RouteBillSample {
        long long misses = 0;
        long long expansions = 0;
        std::chrono::steady_clock::time_point started{};
    };
    RouteBillSample begin_route_bill() const;
    void end_route_bill(int robot, const RouteBillSample& sample);

    const std::vector<char>* prior_cut_ = nullptr;   // non-owning; the exec runtime's flags
    long long research_cut_lookups_ = 0;
    long long research_cut_misses_ = 0;
    long long research_cut_expansions_ = 0;
    long long research_cut_us_ = 0;
    long long research_other_lookups_ = 0;
    long long research_other_misses_ = 0;
    long long research_other_expansions_ = 0;
    long long research_other_us_ = 0;
    // P4d: the errand age, per robot. Grows while the robot KEEPS its task; reset only when it is
    // given a different one. It does NOT reset when the robot moves -- that is `blocked_age`, a
    // different quantity for a different purpose, and confusing the two is why the priority order
    // carried no information at all.
    std::vector<long long> errand_age_;
    std::vector<int> errand_task_;
    std::vector<std::uint8_t> cell_degree_;   // free neighbours of each cell; computed ONCE at init
    long long dead_end_bumps_ = 0;            // ENGAGEMENT: how often the cork was actually escalated
    long long prio_urgency_sum_ = 0;   // ENGAGEMENT: a knob that reaches the binary and moves
    long long prio_urgency_max_ = 0;   // nothing is a NO-OP, and this session has measured three.
    long long prio_urgency_n_ = 0;
    long long prio_escalations_ = 0;   // robot-windows that JUMPED THE QUEUE past all seniority
    long long epochs_started_ = 0;
    long long goals_ready_ = 0;
    double robot_coverage_ = 0.0;
    long long field_bytes_peak_ = 0;
    long long active_goals_seen_ = 0;
    double demand_per_goal_ = 0.0;
    double settle_rate_ = 0.0;
    double goal_lifetime_ = 0.0;
    double windows_to_coverage_ = 0.0;
    long long epoch_work_ = 0;
    std::size_t prewarm_cursor_ = 0;
    // S0e
    std::vector<ReassignProposal> reassign_props_;
    ReassignCooldown reassign_cooldown_;
    long long reassign_eligible_ = 0;
    long long reassign_proposed_ = 0;
    bool reassign_pinned_ = false;
    std::unordered_map<int, long long> goal_first_seen_;
    long long lifetime_sum_ = 0;
    long long lifetime_n_ = 0;
    std::vector<int> active_goals_;
    std::vector<std::vector<int>> live_routes_;

    // ------------------------------------------------ THE PRICED ROUTE (the reference's) --
    // A SECOND price, over a different object, feeding a different consumer -- and that is the
    // whole point, not an accident of naming.
    //
    //   usage_ / price_       reduce over the STAGED motions the executor holds (~4 actions) and
    //                         feed the GOAL FIELD, which every robot heading to that goal shares.
    //                         A shared field has no "robot that is asking", so it cannot subtract
    //                         the searcher -- and the +1 in the head-on term then charges a robot
    //                         TWICE for its own traffic. That is structural, not a bug to patch.
    //
    //   route_usage_ / route_price_  reduce over the FULL ROUTES in flight (live_routes_, which
    //                         until now was written every window and read by NOTHING) and feed the
    //                         PER-ROBOT route search. A per-robot search CAN subtract the searcher,
    //                         and self_flow_[r] is how: the reference removes the robot's trajectory
    //                         from the field before its own A* and adds it back after
    //                         (default_planner/planner.cpp:175); atlas carries the subtraction on
    //                         the side so the snapshot can stay immutable and shareable.
    //
    // The reference's flow is a LONG-HORIZON prediction (the whole trajectory, start to goal), not
    // a 4-action peek. That is why this reduces over routes and not over staged motions.
    //
    // MAP-SIZED, SO ALLOCATED ONCE. EdgePriceBuilder holds 4 ints per cell -- 55 MB on iron. It is
    // a MEMBER, built at construction and only reset(); nothing here allocates a map-sized
    // structure per window. That mistake has been made three times in this campaign and it does not
    // show up locally (-0.9%) while costing -68.3% on the remote.
    EdgePriceBuilder route_usage_;
    LiveFlow live_flow_;
    bool live_flow_seeded_ = false;
    long long gs_sweeps_ = 0;
    std::shared_ptr<const EdgePriceSnapshot> route_price_;
    std::vector<SelfFlow> self_flow_;
    long long route_price_epoch_ = -1;
    long long route_price_builds_ = 0;
    long long route_priced_searches_ = 0;
    long long price_route_epochs_ = 0;
    bool price_gate_open_ = false;
    long long price_gate_opened_gen_ = -1;

    // THE PRICE THIS ROBOT'S SEARCH PAYS, with its OWN traffic subtracted. Returns an inert price
    // (lambda 0) whenever the knob is off or the epoch has not been built -- and an inert price
    // makes the search byte-identical to the one that ships, which is the property that makes an
    // A/B against it a single number rather than a comparison of two planners.
    OrientedAStar::RoutePrice route_price_for(int r) const {
        // The static one-way lane bias is INDEPENDENT of the congestion price (route_price_max),
        // so it must ride on EVERY return path -- an empty price, a GS price, a snapshot price --
        // or a followed route goes lane-blind on the robots those early returns cover while its
        // d2p is lane-weighted. attach() carries it onto whatever congestion price we built.
        const auto attach = [this](OrientedAStar::RoutePrice p) {
            if (route_lanes_effective_) {
                p.lanes = &lanes_;
                p.lane_penalty = params_.pibt.lane_penalty;
            }
            return p;
        };
        OrientedAStar::RoutePrice rp;
        if (params_.route_price_max <= 0) return attach(rp);
        rp.lambda = 1;   // the reference weights both terms at 1; route_price_max is the CLAMP
        rp.pmax = params_.route_price_max;
        rp.mode = params_.price_crowd ? PriceMode::kHeadOnAndCrowd : PriceMode::kHeadOn;
        if (params_.route_price_gs) {
            // GAUSS-SEIDEL: the caller has already removed THIS robot's route from the live flow, so
            // there is nothing to subtract -- out_flow() is everyone else, exactly as the reference
            // arranges it. No SelfFlow, and no stale snapshot.
            if (!live_flow_seeded_) return attach(OrientedAStar::RoutePrice{});  // nothing deposited yet
            rp.live = &live_flow_;
            return attach(rp);
        }
        if (route_price_ == nullptr) return attach(OrientedAStar::RoutePrice{});
        rp.snapshot = route_price_.get();
        if (r >= 0 && static_cast<std::size_t>(r) < self_flow_.size()) {
            rp.self = &self_flow_[static_cast<std::size_t>(r)];
        }
        return attach(rp);
    }

public:
    long long route_price_builds() const { return route_price_builds_; }
    long long price_route_epochs() const { return price_route_epochs_; }
    long long gs_sweeps() const { return gs_sweeps_; }
    long long route_priced_searches() const { return route_priced_searches_; }
    // LORR_ATLAS_ROUTE_LANES engagement: whether the arm actually took effect, and how many edges
    // a lane surcharged across BOTH subsystems (the OrientedAStar route and the RouteGuide d2p).
    // A configured-but-inert arm reads route_lanes=1 with charged=0; a real one has charged>0.
    bool route_lanes_effective() const { return route_lanes_effective_; }
    long long route_lane_charged() const {
        return scheduler_.route_lane_charged() + route_guide_.lane_charged_edges();
    }

private:
    LaneField lanes_;
    long long free_cells_ = 0;   // traversable cells: the denominator for the corridor fraction
    bool lane_pinned_ = false;   // the map class turned lanes on (no knob was set)
    // LORR_ATLAS_ROUTE_LANES resolved to actually effective: the knob asked AND the map pinned
    // lanes (penalty>0). Resolved once in the ctor; drives route_price_for and route_guide_.
    bool route_lanes_effective_ = false;
    // D5 escalation flag: the previous window's streak verdict (>= 2 windows).
    bool escalate_liveness_ = false;
    // R5 global-reroute engagement counters (cumulative, planner-thread only).
    long long reroute_attempts_ = 0;
    long long reroutes_engaged_ = 0;
};

}  // namespace atlas
