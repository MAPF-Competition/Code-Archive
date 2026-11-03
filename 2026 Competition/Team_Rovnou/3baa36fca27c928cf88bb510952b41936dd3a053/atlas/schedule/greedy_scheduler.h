#pragma once
// atlas::GreedyScheduler -- the A4 minimal legal scheduler (SCHEDULER.md 5; A0
// slice node S1). It returns exactly one task id or -1 per robot: a DETERMINISTIC,
// VALID greedy assignment produced from the executor-predicted planning-start
// states. It does not minimise pickup distance and it is not a matching solver;
// sparse min-cost matching, admission/parking, reassignment hysteresis, and
// chain-cost congestion terms are later A10 mechanisms and are explicitly OUT of
// this slice.
//
// The algorithm (SCHEDULER.md 5):
//   1. preserve every LOCKED opened assignment (from the ownership ledger);
//   2. collect free robots and Available/unopened tasks;
//   3. for each free robot in a rotating stable order, rank the assignable tasks
//      by an Atlas lower bound (Manhattan cell distance * d to the task's NEXT
//      errand cell) and inspect a bounded nearest candidate set;
//   4. confirm reachability with an EXACT oriented first-leg route (OrientedAStar)
//      for that candidate set; Unreachable tasks are skipped;
//   5. claim the lowest completion-estimate task not already taken; -1 when no
//      legal reachable task exists;
//   6. VALIDATE the whole vector before returning (SCHEDULER.md 2). Atlas checks
//      legality itself; it never relies on the protected manager to repair it. On
//      a self-check failure it falls back to the conservative locks-only schedule.
//
// If the ledger is INCONSISTENT the greedy step is skipped entirely and the
// conservative schedule (provable locks + -1) is returned.
//
// The completion estimate is the exact first-leg route cost plus the remaining
// ordered errand legs as Manhattan * d lower bounds. It is a suffix (post-commit)
// cost: it excludes the robot's already-committed remaining ticks, which are a
// per-robot constant and do not change a single robot's arg-min choice (the A10
// scheduler refines this into a true completion-time model).
//
// Framework-free: standard library plus atlas headers only. The non-trivial
// algorithm lives in greedy_scheduler.cpp (IMPLEMENTATION_PLAN 3.2).
#include <optional>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "joint/goal_distance.h"
#include "route/route.h"
#include "route/route_cache.h"
#include "runtime/deadline.h"
#include "schedule/ownership_ledger.h"

namespace atlas {

// Deterministic search-effort knobs. Defaults keep the slice small maps effectively
// unbounded while remaining explicit for larger fleets.
struct SchedulerParams {
    int candidate_cap = 8;    // exact-routed nearest tasks per free robot (<=0 == all)
    int rotation_offset = 0;  // deterministic fairness rotation over free robots
    int max_expansions = 0;   // OrientedAStar expansion cap (0 == unlimited)

    // FILL-ONLY (LORR_ATLAS_FILL_ONLY, DEFAULT-OFF): run the greedy over the robots and tasks
    // SchedulePatch can actually publish -- unassigned free robots, and Available tasks -- rather
    // than over every unlocked robot and every unlocked task. See ownership_ledger.h. The default
    // arm is unchanged, byte for byte, because every committed evidence row was measured on it.
    bool fill_only = false;
};

// A route-cost estimate. `reachable` is false when the target errand is in another
// component / walled off / off-map; `cost` is then meaningless.
struct LegEstimate {
    bool reachable = false;
    long long cost = 0;  // action-tick cost (successful ticks)
};

class GreedyScheduler {
public:
    // The topology is an immutable artifact that must outlive the scheduler.
    explicit GreedyScheduler(const OrientedTopology& topology,
                             SchedulerParams params = SchedulerParams{});

    // Return an assignment vector of length robots.size(): each entry a revealed
    // unfinished task id or -1. Always legal (SCHEDULER.md 2). `current_assignment`
    // is the accepted schedule (robot -> task id or -1) from the previous episode.
    // This overload applies no wall-clock bound (delegates with Deadline::unlimited()).
    std::vector<int> assign(const std::vector<RobotState>& robots,
                            const std::vector<int>& current_assignment,
                            const std::vector<TaskSnapshot>& tasks) const;

    // Deadline-bounded overload (recovery §2.5/§4.5). Locked opened assignments are
    // always preserved; free robots are assigned in the rotating order until the
    // deadline expires, at which point remaining free robots stay -1. The returned
    // vector is always legal regardless of where the deadline cut the loop.
    std::vector<int> assign(const std::vector<RobotState>& robots,
                            const std::vector<int>& current_assignment,
                            const std::vector<TaskSnapshot>& tasks,
                            const Deadline& deadline) const;

    // The EXACT first-leg cost from a robot's planning-start state to `errand_cell`
    // (an oriented A* route cost). reachable=false on an unreachable/off-map/corrupt
    // target. Depends on the robot's orientation AND committed action (both are
    // encoded in the RobotState and change the post-commit boundary the route
    // departs from). The route is served from the persistent RouteCache (recovery
    // §4.6): a repeated query for the same (oriented start, committed state, goal) is
    // a cache HIT and runs no second search.
    // THE CANDIDATE PRICE. A scheduler prices (robot, task) pairs by the THOUSAND; it must
    // not pay for a route to do it.
    //
    // MEASURED, iron-mini (3.4M cells, 2000 robots): pricing each candidate with a full
    // oriented A* let the scheduler build candidates for NINETY-ONE robots before the
    // deadline cut it off. The other 1,909 were skipped -- so 86% of the fleet stood there
    // with NO TASK AT ALL, and no_errand was 48% of every actionable agent-tick, the single
    // largest loss class on any map in the campaign. The reference planner prices a
    // candidate with get_h -- a cached lazy-BFS lookup on a small map, Manhattan on a large
    // one -- and spends its A* only on the assignment it actually chose.
    //
    // `oracle` is that lookup. Null (or inexact) falls back to Manhattan, which is exactly
    // what the reference does above its own large-map switch.
    void set_distance_oracle(GoalDistance* oracle) { distance_oracle_ = oracle; }
    void set_cheap_candidate_price(bool on) { cheap_candidate_price_ = on; }

    LegEstimate first_leg_cost(const RobotState& robot, int errand_cell,
                               const Deadline* deadline = nullptr) const;

    // The first-leg ROUTE HEAD action for `robot` routing to `errand_cell`: the first
    // suffix action of the cached-or-computed oriented route, or nullopt when the
    // robot is already at the goal / the target is unreachable / the deadline expired.
    // Shares the RouteCache with first_leg_cost, so the planner's head lookup reuses
    // the route the scheduler already computed for the same key (recovery §4.6).
    std::optional<Act> first_leg_head(const RobotState& robot, int errand_cell,
                                      const Deadline* deadline = nullptr) const;

    // The first-leg ROUTE PREFIX for `robot` routing to `errand_cell`: the first
    // `max_actions` SPATIAL motions of the cached-or-computed oriented route (fewer if
    // the route is shorter), or an EMPTY vector when the robot is already at the goal /
    // the target is unreachable / the deadline expired. This is the R4 multi-action
    // rolling-horizon supply (recovery §4.7): a bounded prefix, motion-only, so a robot
    // stages more than one action per plan and its queue does not run dry before the
    // next plan. It reuses the SAME persistent RouteCache route as first_leg_head /
    // first_leg_cost -- the head is exactly this prefix with max_actions == 1. Wait
    // hints are dropped and an empty route yields an empty prefix (never a fabricated W),
    // so repeated W can never conceal a dead route.
    std::vector<Act> first_leg_prefix(const RobotState& robot, int errand_cell,
                                      int max_actions,
                                      const Deadline* deadline = nullptr) const;

    // The first leg's CELL PATH (post-commit start .. errand). Serves the SAME cached
    // route as first_leg_prefix, so a robot whose head was just refreshed costs a hash
    // lookup here. The joint layer's RouteGuide ranks candidate cells against this on a
    // map too large for a per-errand distance field -- which is every map where the
    // Manhattan bound was trapping the fleet against walls.
    // `price`, when given, makes this the REFERENCE'S ROUTE: the cheapest path GIVEN THE TRAFFIC
    // rather than the shortest path full stop. A shortest path handed to every robot in a 3,600-
    // robot fleet sends them all down the same corridor -- measured, and it is why supplying MORE
    // of atlas's big-map routes LOWERED throughput monotonically (evidence/route_supply_kill/).
    // lambda == 0 (or a null price) is byte-identical to the unpriced search.
    //
    // A PRICED ROUTE IS NOT CACHEABLE BY POSE ALONE. The route now depends on the price EPOCH as
    // well as the (robot, errand), so a cache keyed by pose would serve a route computed against
    // traffic that has since moved. The cache is therefore BYPASSED while a price is active --
    // which costs a search, and is the honest price of a route that knows where the traffic is.
    std::vector<int> first_leg_cells(const RobotState& robot, int errand_cell,
                                     const Deadline* deadline = nullptr,
                                     const OrientedAStar::RoutePrice* price = nullptr) const;

    // The REROUTED first-leg PREFIX for a persistently-blocked robot (recovery §4.8 D5
    // global reroute): the first `max_actions` spatial motions of an oriented route to
    // `errand_cell` that does NOT pass through `avoid_cell` (its blocked forward cell),
    // so the robot routes AROUND the jam if any alternate path exists. Empty when the
    // target is unreachable while avoiding that cell (a true dead-end -- the robot then
    // waits; the reroute is best-effort), or on the same guards as first_leg_prefix.
    //
    // Two deliberate differences from first_leg_prefix (both required by the D5 note):
    //   * the avoiding search is NOT cached -- the avoided cell reflects TRANSIENT
    //     occupancy, so a cached "route around" would poison later cycles once the jam
    //     clears; every call is a fresh bounded oriented search;
    //   * it INVALIDATES the robot's normal cached route for this (state, goal) key, so
    //     the stale straight-line route that keeps re-serving the blocked head is
    //     dropped and never re-served (the invalidation counter records it).
    // `avoid_cell < 0` (no known blocked cell) degenerates to an uncached normal
    // search. Deterministic and deadline-bounded (the same expansion cap / injected
    // Deadline as the normal search); framework-free.
    std::vector<Act> first_leg_prefix_avoiding(const RobotState& robot, int errand_cell,
                                               int avoid_cell, int max_actions,
                                               const Deadline* deadline = nullptr) const;

    // The full ordered-chain completion estimate: the exact first leg to
    // task.next_errand_cell() plus each remaining ordered errand leg as a
    // Manhattan * d lower bound. reachable=false when the first leg is unreachable.
    LegEstimate chain_eta(const RobotState& robot, const TaskSnapshot& task,
                          const Deadline* deadline = nullptr) const;

    // The legality validator (SCHEDULER.md 2), exposed for adversarial tests and
    // used internally as a self-check: exactly one entry per robot; every non -1
    // entry a revealed unfinished task; no task twice; every Locked opened task
    // still assigned to its owner and nobody else.
    bool validate_schedule(const std::vector<int>& assignment,
                           const std::vector<TaskSnapshot>& tasks,
                           const OwnershipLedger& ledger) const;

    // ---- bounded route-supply telemetry (recovery §6.1) ---------------------
    // Exact, monotone counts over the persistent route cache and the search effort.
    // A miss is one real oriented A* search; a hit reused a cached route.
    long long route_cache_hits() const { return route_cache_.hit_count(); }
    long long route_cache_misses() const { return route_cache_.miss_count(); }
    long long route_cache_invalidations() const {
        return route_cache_.invalidation_count();
    }
    // Candidate robot-task pairs exact-routed (cumulative), and total A* expansions.
    long long candidates_evaluated() const { return candidates_evaluated_; }
    long long astar_expansions() const { return astar_expansions_; }
    // Forward edges a one-way lane actually surcharged inside a route search (cumulative).
    // The engagement receipt for LORR_ATLAS_ROUTE_LANES: positive only when lanes reached and
    // re-shaped a followed route, so a configured-but-inert arm is distinguishable from a null.
    long long route_lane_charged() const { return route_lane_charged_; }
    // Candidate-BUILD scan iterations (owner 2nd review finding 3): available tasks
    // touched while building candidate vectors, cumulative. The deadline must bound
    // this scan (in-loop poll); this counter makes the bound observable.
    long long candidates_scanned() const { return candidates_scanned_; }

    // Drop every cached route. The cache is per-run, per-map: routes depend only on
    // the immutable topology, so within one run no invalidation is needed; this exists
    // for a map-identity change (a new run/map reusing a scheduler must reset it).
    void invalidate_route_cache() const { route_cache_.invalidate_all(); }

private:
    long long manhattan(int cell_a, int cell_b) const;

    // Guarded cache lookup: apply every reachability precondition (on-map, free,
    // orientation, committed-motion, same connected component), then serve the route
    // from the persistent cache (miss => one A* search, cached only on Found/
    // AlreadyAtGoal). Returns nullptr for unreachable / deadline-cut / corrupt. The
    // returned pointer is valid until the next mutating cache call; callers read it
    // immediately (before the next lookup).
    GoalDistance* distance_oracle_ = nullptr;
    bool cheap_candidate_price_ = false;

    const Route* cached_route(const RobotState& robot, int errand_cell,
                              const Deadline* deadline,
                              const OrientedAStar::RoutePrice* price = nullptr) const;
    // The priced search's result, which is NOT cached (see first_leg_cells). Held by optional so
    // there is no pointer into a cache that does not hold it, and no default-constructed Route to
    // mistake for a real one.
    mutable std::optional<Route> priced_scratch_;

    const OrientedTopology& topology_;
    OrientedAStar planner_;
    SchedulerParams params_;

    // The persistent route supply (recovery §4.6) and search-effort telemetry. All are
    // mutable so a const scheduler can memoize/count without exposing route state.
    mutable RouteCache route_cache_;
    mutable long long candidates_evaluated_ = 0;
    mutable long long astar_expansions_ = 0;
    mutable long long route_lane_charged_ = 0;
    mutable long long candidates_scanned_ = 0;
};

}  // namespace atlas
