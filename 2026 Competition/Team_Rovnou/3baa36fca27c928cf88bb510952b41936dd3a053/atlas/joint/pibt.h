#pragma once
// atlas::pibt -- the JOINT DECISION LAYER: priority inheritance with backtracking
// over the ORIENTED action space, rolled out over a multi-action window.
// Framework-FREE: standard library + atlas headers only.
//
// WHY (measured, P4). With route supply healthy, atlas still scored 16 tasks on
// random-400 against the incumbent planner's 1,163 -- a 73x gap on a map where every
// robot had a route. Two mechanisms, both structural, explain all of it:
//
//   1. NO PUSHING. The old joint layer proposed each robot's route head
//      INDEPENDENTLY and then let the exact resolver VETO whatever collided. A robot
//      whose forward cell held a stationary robot simply lost its motion: nothing in
//      the layer could ask the blocker to move out of the way. In a crowded fleet
//      that vetoes almost everything.
//   2. FORCED IDLING. One planning window spans min_comm_time / simulator_time_limit
//      = 10 simulator ticks, while one action takes d = 3 ticks. Publishing a single
//      action per window therefore left every robot idle 7 ticks in 10 -- MEASURED:
//      77.3% of all agent-ticks on random were W. Simply deepening the old
//      single-action layer made things WORSE (random 16 -> 11), because appending a
//      STALE independently-planned suffix behind the residual just commits a robot to
//      a plan the world has already invalidated.
//
// So the fix must supply MORE actions and make them JOINTLY VALID: a rollout of K
// PIBT steps, each step a certified resolver fixed point on the state the previous
// step predicts. Robots then execute continuously for the whole window along a plan
// that was collision-free by construction.
//
// THE ORIENTED TWIST. Classic PIBT pushes a blocker to any free neighbour. Here a
// robot occupies a CELL but can only LEAVE it by FW in the direction it currently
// faces (CR/CCR/W keep the cell). So a push succeeds only when the blocker can
// itself move forward -- possibly by pushing the robot in front of IT, recursively.
// That recursion is exactly priority inheritance, and it is what turns a jammed
// column into a flowing one.
//
// DETERMINISM (a hard contract). Candidates are ranked by (heuristic, action code)
// and robots are visited in the caller's priority order: a strict total order with no
// randomness anywhere, so the same fleet always produces the same joint action.
//
// SAFETY (unchanged). PIBT reasons over cell occupancy and swaps; it is NOT the
// safety authority. The caller re-certifies every step with exec/certificate.h
// (the exact swept-box resolver mirror), so no uncertified action can ever escape.
#include <vector>

#include "../core/action.h"       // Act
#include "../core/loss_class.h"   // PlanDisposition (M0)
#include "../core/agent_size.h"   // AgentSize
#include "../core/robot_state.h"  // RobotState
#include "../geom/box_motion.h"   // GridView
#include "../route/lane_field.h"  // LaneField (one-way corridor bias)
#include "../runtime/deadline.h"  // Deadline
#include "goal_distance.h"        // GoalDistance (the CELL distance oracle PIBT ranks with)
#include "pibt_views.h"           // GuidedPreferenceView / ForcedClaimView / ClaimWitness
#include "../telemetry/contended_ledger.h"  // W0: is a contended hold recoverable or a queue?
#include "route_guide.h"          // RouteGuide (the per-robot route ranking on big maps)

namespace atlas {

// One robot's demand for the rollout.
// P4c: a cell a robot has claimed and is on its way to. `arrived` becomes true the moment the robot
// is physically standing in it -- and only then may it be re-decided.
struct RobotClaim {
    int cell = -1;
    bool arrived = true;
};

struct PibtRobot {
    // The cell the robot is trying to reach (its next errand). -1 == no demand: the
    // robot prefers to stay, but may still be PUSHED out of the way (that is the
    // whole point -- an idle robot must not be able to jam a working one forever).
    int goal_cell = -1;
};

// Deterministic bounds. The recursion is a push CHAIN, so its depth is bounded by the
// fleet; both bounds keep one step's cost provably finite regardless of the map.
struct PibtCaps {
    int max_push_depth = 64;          // longest push chain followed in one step
    long long node_budget = 400000;   // pibt() invocations per step (all robots)

    // F2: what a SIDEWAYS candidate costs, in units of cell distance. A rotation is three
    // ticks that move the robot nowhere, and the forward move after it is three more -- so a
    // sidestep buys one cell for six ticks where going straight buys one for three. PIBT
    // prefers the cell ahead only as a TIE-BREAK, so it will turn the moment a side cell is
    // ONE step closer, which is a trade it should almost never take. 0 == the old behaviour.
    int turn_cost = 0;

    // P4c: THE MULTI-STEP CELL CLAIM. DEFAULT-OFF.
    //
    // Atlas's rollout rebuilds the solver from nothing every step, so a robot that wins a cell it
    // must ROTATE to enter loses that cell the instant the next step begins: it has to win the same
    // contest again, facing the wrong way, and it usually loses. Its action becomes a W -- and a W
    // is NEVER STAGED (stage_prefix.h:33). That is why the planner supplies 1.9-2.8 motions per
    // robot per window where 3.3 would fill it, and why 44.5% of atlas's robot-ticks are a PLANNED
    // robot standing still against the incumbent's 18.2% -- on a map where the two walk the same
    // distance per task (FW/task 365 vs 354).
    //
    // With this on, a robot that has claimed a cell it has not yet reached is skipped by the solver,
    // holds an exclusive reservation on that cell which is re-asserted every step, and cannot be
    // pushed off it -- so it turns toward a cell that is still THERE when it arrives.
    //
    // NOT the killed ghost-claim: that was the EXECUTOR's TPG, where revoking and rebuilding a
    // cell's visit ORDER collapsed the fleet. This claim is created and destroyed inside ONE plan()
    // call and never survives it.
    bool multistep_claim = false;

    // N5b: what it costs to move AGAINST a corridor's lane. A BIAS, never a ban: a robot
    // whose only route is against the flow must still be able to take it, or the lane has
    // become a wall (measured, in this repo: a penalty large enough to act as one cut 31
    // cells out of maze and the fleet could not reach them).
    int lane_penalty = 0;

    // N6 IS GONE. It put the congestion price in a LEXICOGRAPHIC TIE-BREAK among these five
    // candidates, so it could only ever speak when h and forward were EXACTLY equal -- 1.9% of
    // decisions on fulfill -- and its weight was inert, because scaling a lexicographic key cannot
    // change an ordering. It measured NULL, and its premise (that the reference confines congestion
    // to a focal comparator) was false: the reference's OPEN heap sorts on
    // op_flow + all_vertex_flow + f. It prices distance.
    //
    // So the price went where the LANES had to go, for the same reason: a local cost that does not
    // live in the GLOBAL OBJECTIVE does not work. It is now an addend of the goal-distance field's
    // edge cost, which is the field this ranking reads -- see GoalDistance. PIBT is unchanged.
};

struct PibtTelemetry {
    long long steps = 0;              // rollout steps actually produced
    long long pushes = 0;             // successful priority-inheritance pushes
    long long push_failures = 0;      // a blocker could not vacate; the pusher waited
    long long max_depth = 0;          // deepest push chain seen
    long long nodes = 0;              // pibt() invocations
    bool budget_hit = false;          // a step stopped on the node budget (still safe)
    bool deadline_hit = false;        // the rollout stopped on the deadline (still safe)
    long long certified_motions = 0;  // motions surviving the certificate, all steps
    long long demoted_by_certificate = 0;  // PIBT motions the certificate still vetoed

    // N0d (S3b): WHO WROTE THE HOLD LEDGER BELOW. false == the solver itself
    // (pibt.cpp record_outcome, classified IN the decision, against the candidates the
    // robot actually ranked); true == re-DERIVED post hoc from the published plan
    // (lllg/planner.cpp derive_hold_ledger, classified against the goal field). The two
    // held_contended definitions are NOT the same quantity -- "another robot took the
    // cell I ranked" vs "a strictly closer free neighbour existed" -- and an A/B that
    // compares them across arms is invalid. The [ATLAS:HOLD] line prints this as
    // hold_src=solver|derived so no log reader can mix them silently.
    bool derived = false;

    // WHY a robot HELD (claimed its own cell). Measured because "PIBT emitted W" has
    // four different causes with four different fixes, and the fleet-level W fraction
    // (79% of agent-ticks against the reference planner's 22%) cannot tell them apart:
    //   * no errand      -- nothing to do; correct, and the scheduler's problem;
    //   * at the errand  -- arrived, awaiting reassignment; also the scheduler's problem;
    //   * contended      -- a strictly better cell EXISTED but another robot claimed it
    //                       or a chain root blocked it. This is congestion, and it is the
    //                       joint layer's problem;
    //   * no better cell -- every neighbour is at least as far from the errand as the
    //                       robot already is. On a true graph distance that means walled
    //                       in; under the Manhattan FALLBACK it means the bound is lying
    //                       (a wall between robot and errand), and the robot is stuck in
    //                       a local minimum it can never leave. That is a ROUTING bug.
    long long held_no_errand = 0;
    long long held_at_errand = 0;
    long long held_contended = 0;
    long long held_no_better_cell = 0;
    long long moved = 0;

    // W0: the COUNTERFACTUAL owner of each contended hold. `held_contended` counts the holds;
    // this splits them into "a different assignment of the same fleet could have said GO"
    // (recoverable) versus "a queue or a shared bottleneck no permutation dissolves" (structural),
    // with the opposite-edge subset the A2 mechanism could act on reported apart. See
    // telemetry/contended_ledger.h. Behaviour-free: it classifies a hold already decided.
    ContendLedger contend;

    // How many robot-steps ranked their five candidates with the MANHATTAN BOUND
    // because the distance oracle could not answer (large map, or the window's
    // expansion budget spent). A bound has local minima that a true graph distance
    // does not: against a wall, every neighbour scores no better than standing still,
    // and the robot holds forever. If this tracks held_no_better_cell, the oracle --
    // not the joint layer -- is what is stopping the fleet.
    long long fallback_rankings = 0;

    // Rankings served by the robot's own ROUTE (RouteGuide) instead of a per-errand
    // field. This is the big-map path: it is what a fallback_rankings of 99% on orz
    // was supposed to be.
    long long guide_rankings = 0;

    // WHY the ranking fell back to the wall-blind Manhattan bound -- two causes, and they are
    // NOT the same size. `fallback_rankings` on the shipped baseline is 24.2% of every ranking
    // on orz and 46.7% on ironmini, and it has been read as "these robots have no route". But
    // no_route is only 11.7% and 18.9%. So MOST of the wall-blind rankings happen to robots
    // that DO have a route -- and the only other way to get kUnknown out of the guide is the
    // window's SHARED d2p expansion budget running dry (route_guide.h: budget_ <= 0), after
    // which every robot still to be ranked this window is blind, in priority order.
    //
    //   fb_no_route = the robot has no path installed at all      -> fix route SUPPLY
    //   fb_budget   = it has one, but the guide could not reach it -> fix the BUDGET
    //
    // Different owners, different fixes. Guessing which one is live is how this campaign has
    // twice measured a bug and called it a law.
    long long fb_no_route = 0;
    long long fb_budget = 0;

    // WHERE THE ROTATIONS COME FROM -- three exclusive owners. Atlas rotates once every 3
    // forward moves against the reference planner's once every 12, and that 4x is one of the
    // two factors whose product IS the throughput gap. But "turns too much" is not a lever:
    // a turn away from the cell the robot is facing has three causes, and they belong to
    // three different parts of the system.
    long long rot_geometry = 0;    // the cell ahead is a WALL. The path really does turn.
    long long rot_shape = 0;       // ahead is open but a strictly better neighbour existed:
                                   // the ROUTE turns. Owner: the field/route (a greedily
                                   // descended field staircases where an A* line runs straight).
    long long rot_contention = 0;  // ahead was AS GOOD as the best neighbour and the robot
                                   // did not get it: a DETOUR around traffic. Owner: the
                                   // joint layer. No route change would move this one.
};

// The rollout: per robot, up to `steps` actions, jointly collision-free by
// construction and each step a CERTIFIED resolver fixed point.
struct PibtPlan {
    // actions[r] is robot r's action sequence (length <= steps; shorter only when the
    // deadline cut the rollout). A trailing W is never fabricated: a step that
    // certifies W for a robot records W, because the executor must know the robot
    // holds its cell for that action slot -- that IS the joint plan.
    std::vector<std::vector<Act>> actions;
    // The predicted state of each robot after the LAST produced step.
    std::vector<RobotState> predicted;
    PibtTelemetry telemetry;

    // M0: the joint layer's PER-ROBOT verdict at step 0. The executor structurally cannot
    // derive this: by the time it looks, a robot the planner HELD and a robot whose motion
    // was LOST on the way to the queue both present an empty queue -- and they have
    // completely different owners (the joint layer vs publication). So the planner has to
    // say which, and the headroom ledger has to take its word for it.
    std::vector<PlanDisposition> disposition;
};

// ONE certified PIBT step. `states` are the physical starts (a COMMITTED robot's
// current action is forced -- it cannot be re-decided or pushed, only its cell is
// reserved). `priority_order` lists fleet positions HIGHEST PRIORITY FIRST.
// `preferred` (optional, one entry per robot) is the action this robot would take if
// nothing were in the way -- the next unconsumed route action; Act::NA means none.
// Returns the certified action per robot; the vector is a resolver fixed point.
std::vector<Act> pibt_step(const std::vector<RobotState>& states,
                           const std::vector<PibtRobot>& robots,
                           const std::vector<int>& priority_order,
                           const GridView& grid, AgentSize agent_size,
                           const PibtCaps& caps, PibtTelemetry& telemetry,
                           GoalDistance& dist, int step_id = 0,
                           RouteGuide* guide = nullptr,
                           std::vector<PlanDisposition>* disposition = nullptr,
                           bool guide_everywhere = false,
                           const LaneField* lanes = nullptr,
                           // THE STEP MUST BE INTERRUPTIBLE. The rollout checks the deadline
                           // BETWEEN steps -- which bounds when a step STARTS, not when it ENDS.
                           // One step over 2,500 robots, with priority-inheritance push chains, runs
                           // for hundreds of milliseconds; started just inside the window it finishes
                           // well outside it. Measured on fulfill seed 4, on BOTH arms: a single
                           // planner call at 782ms against a ~524ms share, window_ms_max=1093.9
                           // against a 1000ms budget, busy_after_deadline=2 -- while late_windows=0
                           // and deadline_hits=2 said the START rule and the ROLLOUT bound were both
                           // being honoured. They were. The step itself was not.
                           const Deadline* deadline = nullptr,
                           // P4c: the cell each robot has CLAIMED but not yet reached, carried
                           // across rollout steps. IN/OUT, owned by pibt_rollout, and never allowed
                           // to outlive one plan() call. nullptr (or caps.multistep_claim == false)
                           // reproduces the old step-independent behaviour exactly.
                           std::vector<RobotClaim>* claims = nullptr,
                           // ---- THE THREE LLLG VIEWS (pibt_views.h). ALL ABSENT BY DEFAULT ----
                           // They are TRAILING and OPTIONAL because the contract is that every
                           // existing call site keeps compiling AND keeps producing the same bytes:
                           // with all three null the candidate ordering is bit-identical to today
                           // (the guidance key is 0 for every candidate) and nothing is allocated.
                           //
                           // `guided` is a RANK KEY -- the top lexicographic term -- so an
                           // infeasible guidance cell simply never matches and the ranking falls
                           // through to the existing Atlas order. Guidance cannot bypass
                           // feasibility, priority inheritance, move_check, a committed claim, or
                           // the certificate.
                           //
                           // `forced` is a HARD low-level constraint (the LaCAM node): the robot is
                           // PRE-CLAIMED before the solve loop, exactly as a COMMITTED robot is, and
                           // the loop then skips it. An invalid constraint is REJECTED and counted
                           // in the witness -- never silently converted into a W.
                           //
                           // `witness` reports what each robot CLAIMED and, in ranked order, what it
                           // CONSIDERED. It is the only input a constraint tree needs to build its
                           // siblings, so it never has to re-derive the ranking rule.
                           const GuidedPreferenceView* guided = nullptr,
                           const ForcedClaimView* forced = nullptr,
                           ClaimWitness* witness = nullptr);

// The multi-action rollout: `steps` certified PIBT steps, each planned on the state
// the previous step predicts. Stops early (returning the shorter, still-valid prefix)
// when the deadline expires -- a work unit never BEGINS past it.
PibtPlan pibt_rollout(const std::vector<RobotState>& states,
                      const std::vector<PibtRobot>& robots,
                      const std::vector<int>& priority_order, const GridView& grid,
                      AgentSize agent_size, int steps, GoalDistance& dist,
                      const PibtCaps& caps = PibtCaps{},
                      const Deadline* deadline = nullptr,
                      RouteGuide* guide = nullptr, bool guide_everywhere = false,
                      const LaneField* lanes = nullptr);

}  // namespace atlas
