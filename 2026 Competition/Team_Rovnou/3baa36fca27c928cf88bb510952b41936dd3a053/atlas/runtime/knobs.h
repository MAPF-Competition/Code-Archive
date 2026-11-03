#pragma once
// atlas S6 four-point knob resolvers (owner 2nd review finding 8).
// Framework-free: standard library only. Split from runtime/config.h because
// config.h defines the provenance-rich AgentSize gate type, which cannot be
// included next to core/agent_size.h's geometry AgentSize in one TU; these
// resolvers have no such dependency and are what the bridge needs.
//
// Each resolver takes the RAW env string (nullptr == unset) plus the
// per-map/default fallback and returns the resolved value. PURE functions, so
// the mandated two-arm (unset/value) tests run framework-free without
// process-env games; the bridge calls them exactly once at init (never a
// hot-path getenv) and prints every resolved value in the [ATLAS:CONFIG]
// banner (verify_knobs.py reads that banner too; bench.sh forwards every gate
// var into the docker child).
//
// Gate env vars:
//   LORR_ATLAS_CAND_CAP      int  >= 0 overrides the per-map candidate cap
//   LORR_ATLAS_REPAIR        on/off overrides the per-map liveness-repair gate
//   LORR_ATLAS_REROUTE       int  overrides reroute_wait_age (0 disables)
//   LORR_ATLAS_HORIZON       int  >= 1 overrides the rolling-horizon cap
//   LORR_ATLAS_STALL_RELEASE int  overrides the executor-stall release ticks
//   LORR_ATLAS_ORDER      on/off  the execution-time TPG (default ON)
//                                 (0 disables the release)
#include <cstdlib>
#include <string>

namespace atlas {

inline constexpr const char* kCandCapGateEnv = "LORR_ATLAS_CAND_CAP";
inline constexpr const char* kRepairGateEnv = "LORR_ATLAS_REPAIR";
inline constexpr const char* kRerouteGateEnv = "LORR_ATLAS_REROUTE";
inline constexpr const char* kHorizonGateEnv = "LORR_ATLAS_HORIZON";
// THE ADAPTIVE-DRAIN RAMP. DEFAULT-OFF, and until now unreachable from any A/B: HorizonPolicy has
// carried it since R4 but only a per-map hook could set it, so `adaptive` was false in every run
// ever measured.
//
// WHY THAT MATTERS. HorizonPolicy::resolve() sets depth = minimum_actions (the framework-derived 4)
// and uses `cap` ONLY to clamp from above. So LORR_ATLAS_HORIZON is a CEILING, not a DEPTH: raising
// it from 4 to 8 or 12 changes NOTHING, and the arms measured that -- maze published byte-identical
// 32,724 motions at horizon 4, 8 and 12, while the banner dutifully printed atlas_horizon=12. The
// knob reached the binary, resolved into config, and moved nothing. knobs.h has always said "cap".
//
// The ramp deepens the horizon with DRAIN PRESSURE -- the share of robots whose queue ran dry --
// which is precisely the failure the starve ledger measures (staged_then_drained is 21-40% of every
// starved tick). It is the mechanism this codebase already has for exactly this, and it has never
// been switched on.
inline constexpr const char* kAdaptiveHorizonGateEnv = "LORR_ATLAS_ADAPTIVE";
// P4c: THE MULTI-STEP CELL CLAIM in the PIBT rollout. DEFAULT-OFF.
inline constexpr const char* kMultistepClaimGateEnv = "LORR_ATLAS_CLAIM";
// P4d: the ERRAND AGE fills the dead `starvation_urgency` priority field. DEFAULT-OFF.
inline constexpr const char* kErrandAgePrioGateEnv = "LORR_ATLAS_PRIO";
// P4e: the DEAD-END BUMP (+10/window while on a degree-1 cell). Requires LORR_ATLAS_PRIO.
inline constexpr const char* kDeadEndBumpGateEnv = "LORR_ATLAS_DEADEND";
// P4d: consecutive yields before a robot jumps the queue past ALL seniority. 0 = no backstop.
inline constexpr const char* kStarvationBarGateEnv = "LORR_ATLAS_STARVE_BAR";
// THE SHAPE OF THE WINDOW. Five comma-separated integer weights partitioning the usable planning
// budget across the deadline's tiers: preserve,refresh_heads,extend_horizon,repair,improve.
// Unset == the shipped shape (1,3,3,2,3), under which RefreshHeads -- the ONLY tier that supplies
// a robot with a route -- is cut at cumulative 4/12, ONE THIRD of the budget.
//
// MEASURED, and it is the reason this knob exists: on orz, 96.5% of every robot-window that needs
// a route is NEVER SEARCHED (the tier ends first), every search that DOES run succeeds (failed =
// 0.00%), and the window then finishes at 394ms of a 1000ms budget -- 605ms that nobody spends.
// The route supply is not starved of TIME. It is starved of PERMISSION.
inline constexpr const char* kPhaseWeightsGateEnv = "LORR_ATLAS_PHASES";
// THE CHURN ARM: the route loop refreshes NOBODY, and searches only robots with no path at all.
// Separates "more routes supplied" from "more routes churned" -- more window time buys both.
inline constexpr const char* kSupplyOnlyGateEnv = "LORR_ATLAS_SUPPLY_ONLY";
// FILL-ONLY: the greedy runs over the robots and tasks SchedulePatch can ACTUALLY publish --
// unassigned free robots, and Available tasks -- instead of over every unlocked robot and every
// unlocked task. Both of those sets are strictly wider than the publisher's, so the greedy has
// been optimising over candidates that die at the boundary with no fallback to the next-best.
//
// MEASURED, and it is the reason this knob exists: a 3000-tick remote maze run dropped 3,931 of
// 4,227 free robot-windows -- 93% -- at that boundary, with skip_no_proposal_n=0 (the greedy never
// dead-ended), ledger_inconsistent_n=0, and not one rejection from the protected validator. 935 of
// them were an unassigned robot handed a task another robot holds; one robot sat unassigned for 178
// consecutive ticks six cells from a task nobody held, in a maze whose 666 free cells are ONE
// connected component. It was freed only when other robots PUSHED it to a new cell and its ETA
// table changed. The scheduler never rescued it.
//
// Moving a task off its tentative owner is REASSIGNMENT -- a transactional path that exists, with
// its own gates. This is not that: it preserves every existing owner.
inline constexpr const char* kFillOnlyGateEnv = "LORR_ATLAS_FILL_ONLY";
// THE PRICED ROUTE -- the reference planner's actual mechanism, and the other end of the one defect.
//
// LORR_ATLAS_PRICE prices the shared goal FIELD. A field answers every robot heading to that goal,
// so it has no "robot that is asking" and cannot subtract the searcher -- and the +1 in the head-on
// term then charges a robot TWICE for its own traffic, on the very edges it has already chosen.
// It is also unavailable above the large-map switch, where there IS no field: atlas hands every
// robot a plain shortest path, and evidence/route_supply_kill/ measured what that costs -- more of
// those routes, monotonically FEWER tasks, because 3,600 robots all given the shortest path all
// take the same corridor.
//
// This knob prices the PER-ROBOT ROUTE instead: the cheapest path GIVEN THE TRAFFIC, reduced over
// the FULL routes in flight (the reference's flow, default_planner/flow.cpp:46-53), with the
// searcher's own traffic SUBTRACTED (default_planner/planner.cpp:175). A per-robot search is the
// only structure that can hold that invariant. The value is the CLAMP on a single edge's price;
// 0 (the default) reduces the search byte-for-byte to the unpriced shortest path.
inline constexpr const char* kRoutePriceGateEnv = "LORR_ATLAS_ROUTE_PRICE";
// THE STARVATION GATE on the FIELD price: latch it open once the fleet's own measured `starved`
// share crosses this percentage, and never close it. The price is a large WIN where the fleet is
// congestion-bound (room +26%, random_hi +7.5%) and a real HARM where it is not (random -6.5%), and
// no static property of the map or the fleet separates those -- random and random_hi are the SAME
// MAP on opposite sides. A predicate on `starved` was pre-registered and REFUTED as a predictor
// (0 of 2 on held-out). It survives as a GATE, which is a weaker and sufficient claim: a predictor
// must be right about the sign; a gate must only never be ON where the mechanism harms.
// 0 == no gate. Percent.
inline constexpr const char* kPriceStarveGateEnv = "LORR_ATLAS_PRICE_GATE";
// THE FIELD PRICE, BUILT FROM FULL ROUTES INSTEAD OF A TWELVE-TICK PEEK.
//
// MEASURED, and it is why this exists: atlas's fleet piles onto the busiest 1% of cells 2.36x harder
// than the reference's, and waits 2.33x more for it. Those are the same number -- the fleet blocks
// itself in exact proportion to how much it clumps (evidence/fleet_clumps/). Both fleets stand on
// 99% as many distinct cells, so it is not confinement; it is congestion the fleet CREATES.
//
// The mechanism against that is the congestion price -- and atlas builds it from the STAGED MOTIONS
// the executor holds, about four actions, TWELVE TICKS. Twelve ticks cannot see a jam FORM: a price
// from a twelve-tick peek can only charge for congestion that already exists. The reference reduces
// over every robot's FULL TRAJECTORY (default_planner/flow.cpp:46-53) and charges for the congestion
// its fleet is about to create.
//
// On a map with an exact field a full route is FREE -- descend the field, no search. DEFAULT-OFF.
inline constexpr const char* kPriceFromRoutesGateEnv = "LORR_ATLAS_PRICE_ROUTES";
// GAUSS-SEIDEL the route price: each robot's search reads a LIVE flow with its own route removed, and
// its new route is added back before the next robot searches -- the reference's Frank-Wolfe
// (default_planner/flow.cpp:117-132). Atlas's immutable snapshot cannot do this, and MEASURED it does
// not: pricing routes off a shared snapshot made the fleet MORE concentrated, not less (busiest 1% of
// cells 10.87% -> 12.60%, against dp_fork's 4.61%), because it told every robot the same lie at the
// same time. DEFAULT-OFF.
inline constexpr const char* kRoutePriceGsGateEnv = "LORR_ATLAS_ROUTE_GS";
inline constexpr const char* kStallReleaseGateEnv = "LORR_ATLAS_STALL_RELEASE";
// G1: THE DEEP-PREFIX POLICY. One gate, because the measurement says it is ONE mechanism.
//
// This switch does NOT turn on "a TPG". It turns on a COUPLED policy: the planner commits
// the framework's own window depth (min_comm / (tick * d) + 1) AND the executor enforces
// the planner's temporal order so that a prefix that deep is still executable when it
// finally runs. Measured through the sanctioned harness (6 seeds, both arms banner-
// verified, atlas/plans/evidence/p11_abc):
//
//     the order ALONE, at depth 2          mean +0.17, sd 8.38      NULL -- CI includes 0
//     depth 2 -> 4, with the order         +27.8%                   significant
//     depth WITHOUT the order              fulfill 1212 -> 27       DESTRUCTIVE
//
// Half of this policy is worth nothing and the other half is worth less than nothing. They
// are not two levers that happen to compose; they are one lever with two halves, and
// shipping them behind two independent knobs would invite exactly the split that destroys
// the fleet. The halves remain separately settable for DIAGNOSTIC arms -- that is how the
// decomposition above was measured -- but any split is NAMED in the banner
// (atlas_policy=split) so it can never be taken by accident.
inline constexpr const char* kOrderGateEnv = "LORR_ATLAS_ORDER";
// M0-starve, AXIS 2: the counterfactual probe. DEFAULT-OFF. It runs a SECOND full certificate pass
// per tick to ask whether a starved robot's RETAINED FRONT would have reached the executor. It is a
// MEASUREMENT arm and must never be the reason a window misses its deadline, so it never ships on.
inline constexpr const char* kStarveProbeGateEnv = "LORR_ATLAS_STARVE_PROBE";

// F1: rank PIBT's candidate cells against the robot's OWN ROUTE on EVERY map, not only
// where the map is too big for a per-errand field.
//
// WHY. The routes are shortest paths -- OrientedAStar computes them -- and the fleet walks
// 3.3x to 4.3x the shortest distance anyway (MEASURED, every map, [ATLAS:ROUTE] detour).
// That term is invisible to a time ledger: a robot on a 3.4x-too-long path is 100%
// "productive". The mechanism is that PIBT does not FOLLOW the route. On a small map it
// ranks cells by greedy descent of a goal-distance FIELD, so every time congestion pushes
// it off it simply re-descends from wherever it landed -- and it wanders. The reference
// planner ranks by distance to the agent's OWN trajectory, which pulls it BACK. That is
// exactly what RouteGuide already does; it was only ever wired to the big maps.
inline constexpr const char* kGuideAllGateEnv = "LORR_ATLAS_GUIDE_ALL";

// LANE-AWARE ROUTE (LORR_ATLAS_ROUTE_LANES). When guide_all ranks a robot against its own
// route, that route -- and the d2p the ranker descends -- must respect the one-way lanes, or a
// robot on its route sees a wrong-way forward cell score better than waiting only until PIBT
// adds its local +penalty, and then WAITING wins: held_no_better_cell, the measured guide_all
// freeze (fulfill 1,097,726). This gate bakes the lane bias into BOTH the RouteGuide d2p (cell
// units, 1+penalty per wrong-way step) and the OrientedAStar route (tick units, penalty*d), so
// "descend the route" and "respect the lane" become one instruction. DEFAULT-OFF; inert unless
// the map already pinned lanes (penalty>0), so orz/iron are byte-identical either way.
inline constexpr const char* kRouteLanesGateEnv = "LORR_ATLAS_ROUTE_LANES";

// P3: the CONGESTION PRICE on the route. lambda = 0 reduces the priced search EXACTLY to a
// shortest path, so the A/B against the unpriced route is one number. This is what F1 was
// missing: route-following beats field-descent only when the route knows where the traffic
// is. Cadence: how many planning windows between price snapshots (a full rebuild every
// window is not affordable). THE CADENCE IS ATLAS'S OWN CHOICE: an earlier version of this
// comment attributed it to "the reference's own period", and the reference has no such period --
// it refreshes its flow EVERY planning episode inside a computed budget
// (the reference planner's planner.cpp: flow_budget_ms / flow_end_time, then update_traj + frank_wolfe).
// P3: Pmax -- the CLAMP on the congestion price, and 0 means OFF. Not a lambda: every price the
// snapshot returns is an integer in [0, Pmax], because it is an addend of the DISTANCE FIELD's
// edge cost and that field is a Dial whose bucket ring is one wider than the largest edge cost.
inline constexpr const char* kPriceLambdaGateEnv = "LORR_ATLAS_PRICE";
// ARM B: run the whole epoch machinery and seal at Pmax=0. Same work, zero effect, decisions
// bit-identical to price-off. If B differs from A, the machinery is perturbing the fleet through
// some channel other than the price, and nothing arm C measures can be attributed to congestion.
inline constexpr const char* kPriceShadowGateEnv = "LORR_ATLAS_PRICE_SHADOW";
// THE PRICE MODE, and it is an ARM rather than a tuning. OFF: head-on only -- how many robots are
// coming AT me, zero on a one-way lane however busy. ON: plus the CROWD term, which charges raw
// volume. The crowd term is the only thing that can speak on an open map, and it is also the exact
// thing this repo once measured as a fleet collapse (random 486 -> 173). It is measured ALONE.
inline constexpr const char* kPriceCrowdGateEnv = "LORR_ATLAS_PRICE_CROWD";
// S0e: TRANSACTIONAL UNOPENED-TASK REASSIGNMENT. The value is the HYSTERESIS -- the percentage by
// which a move must beat the current owner's completion estimate -- and 0 means OFF. Default-OFF,
// and the ON comes from a MAP-CLASS PIN, because reassignment is a map-conditional lever: it pays
// where a robot can be badly matched to a task (a maze, where the wrong side of a wall is a long
// way round) and costs planner work everywhere else.
inline constexpr const char* kReassignGateEnv = "LORR_ATLAS_REASSIGN";
// ARM SEPARATION. OFF: build the epoch and NEVER publish it -- pure shadow, the cost of the
// computation and nothing else (arm B). ON: swap the ready goals in (arm B2 at Pmax=0, arm C above
// it). Without this, one shadow arm mixes the CPU the prewarm burns with the cache the swap throws
// away, and a failure cannot be attributed to either.
inline constexpr const char* kPricePublishGateEnv = "LORR_ATLAS_PRICE_PUBLISH";
inline constexpr const char* kPricePeriodGateEnv = "LORR_ATLAS_PRICE_PERIOD";

// F2: the TURN COST inside the joint layer's cell ranking.
//
// atlas turns once every 3 forward moves; the incumbent turns once every 12 (measured:
// 15.7% of actionable agent-ticks against 5.6%). A rotation costs THREE ticks and moves the
// robot nowhere, and then the forward move costs three more -- so stepping SIDEWAYS costs
// 6 ticks for one cell where going straight costs 3.
//
// PIBT already prefers the cell it is facing, but only as a TIE-BREAK: the moment a side
// cell is even one step closer, it turns. That trade is usually bad, and the ranking cannot
// see it because it scores CELLS and a rotation is a property of the ACTION. This knob puts
// the cost where the decision is: a candidate that is not straight ahead is charged, so the
// robot goes straight, or waits, rather than paying six ticks to sidestep one cell.
//
// Replacing the field with a route was the other way to attack this, and it LOST six times
// out of six -- the route is worse information than the field. This attacks it INSIDE the
// field ranking, which is the only hypothesis left standing.
inline constexpr const char* kTurnCostGateEnv = "LORR_ATLAS_TURN_COST";

// S1: price a scheduler candidate with a LOOKUP, not a route search.
//
// MEASURED, iron-mini: with a full oriented A* per candidate, the scheduler built candidates
// for 91 robots of 2000 before the deadline cut it -- so 86% of the fleet had NO TASK, and
// no_errand was 48% of every actionable agent-tick, the largest single loss class anywhere
// in this campaign. The reference planner prices with get_h (a cached field lookup, or
// Manhattan above its large-map switch) and spends its A* only on the assignment it chose.
inline constexpr const char* kCheapPriceGateEnv = "LORR_ATLAS_CHEAP_PRICE";

// A-lite: the DEFAULT-OFF shadow cross-tab. Observability only -- it records the executor's
// decision, M0's class, and what the NEXT protected observation confirmed, and changes no
// classification, no fleet gate, no GO/STOP, and no published action.
inline constexpr const char* kShadowGateEnv = "LORR_ATLAS_SHADOW";

// P8: the SMALL-MAP windowed LaCAM + Local Guidance planner. DEFAULT-OFF everywhere,
// including the two registered maps, until their own ABBA gates pass. Eligibility is a
// registered map SIGNATURE resolved inside the controller, never a dimension: the knob only
// ASKS, the map RESOLVES, and the banner prints both so a request is never read as engagement.
inline constexpr const char* kSmallLllgGateEnv = "LORR_ATLAS_SMALL_LLLG";

// N5b: the ONE-WAY LANE bias on corridor cells.
//
// On fulfill the largest single loss class is CONTENDED -- 18.8% of every actionable
// agent-tick is a robot that could not move because another wanted the same cell. In a
// one-wide aisle carrying traffic both ways that is not congestion, it is a HEAD-ON, and
// PIBT cannot fix it: it can push a blocker forward, but it cannot push a robot coming AT
// it. Making the aisles one-way removes the opposition entirely.
//
// A BIAS, never a ban -- a penalty large enough to act as a wall cut 31 cells out of maze in
// this repository's history and the fleet could not reach them.
inline constexpr const char* kLanePenaltyGateEnv = "LORR_ATLAS_LANES";

// An integer knob: unset/garbage/below-minimum resolves to the fallback.
inline int resolve_int_knob(const char* raw, int fallback, int minimum) {
    if (raw == nullptr || *raw == '\0') return fallback;
    char* end = nullptr;
    const long v = std::strtol(raw, &end, 10);
    if (end == raw || (end != nullptr && *end != '\0')) return fallback;
    if (v < static_cast<long>(minimum)) return fallback;
    return static_cast<int>(v);
}

// An on/off override of a per-map default: "on"/"1" true, "off"/"0" false,
// unset/anything-else keeps the fallback (the per-map resolution).
inline bool resolve_onoff_knob(const char* raw, bool fallback) {
    if (raw == nullptr) return fallback;
    const std::string v(raw);
    if (v == "on" || v == "1") return true;
    if (v == "off" || v == "0") return false;
    return fallback;
}

}  // namespace atlas
