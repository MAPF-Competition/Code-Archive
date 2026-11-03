#pragma once
// atlas::repair_seed -- the R5 JOINT LIVENESS REPAIR layer (A4_A5_CORRECTNESS_RECOVERY
// §4.8, defect D5, §7-R5). It fixes the D5 defect: build_priority_seed ranks robots by
// a PriorityKey but then resolves in the frozen ASCENDING-id resolver order and silently
// demotes every vetoed non-committed mover to a planned W. The computed priority is thus
// TELEMETRY ONLY -- a low-id/low-priority robot sitting in a corridor mouth can freeze a
// high-priority queue indefinitely, so a narrow corridor enters a repeatable all-W fixed
// point (the maze collapse ~tick 473 that R4 established is a LIVENESS deadlock, not a
// route-supply gap).
//
// The repair operates on connected interaction COMPONENTS built from action-tube
// (swept-box) conflicts over the proposed one-tick horizon (recovery §4.8 step 2), and
// runs the §4.8 processing order:
//   1. accept independent (conflict-free) prefixes in parallel  (singletons pass through);
//   2. build the conflict/dependency component graph            (build_interaction_components);
//   3. priority inheritance + bounded backtracking on conflicted components (greedy_admit);
//   4. bounded local EXACT repair for small pathological components (exact_repair);
//   5. return the best certified prefix before the deadline;
//   6. expose unrepaired components EXPLICITLY instead of endless silent W (RepairTelemetry).
//
// SAFETY (do NOT weaken the per-tick certificate; recovery §4.8 + task constraints). The
// repair only ever CHOOSES A BETTER SAFE joint action: every per-component decision is a
// resolver fixed point (built through atlas::resolve / atlas::certify -- the exact,
// parity-locked geometry and safety authority in exec/), and build_priority_seed
// RE-CERTIFIES the assembled vector globally. The repair never emits an uncertified move;
// an unrepaired component still emits safe (certified) actions -- W where needed, never an
// unsafe move.
//
// DETERMINISTIC: no RNG, no wall clock read inside the algorithm (an injected Deadline
// gates the exact search). Agent id / fleet position is only the FINAL tie-break (the
// primary policy is the PriorityKey ranking -- reversing the D5 bug). DEADLINE-BOUNDED:
// the exact search is gated by Deadline::may_start(Tier::Repair) and a hard node budget,
// and yields the best-so-far certified proposal before the deadline.
//
// Framework-FREE: standard library + atlas core/geom/exec/runtime headers only.
#include <cstdint>
#include <optional>
#include <vector>

#include "../core/action.h"       // Act
#include "../core/agent_size.h"   // AgentSize
#include "../core/robot_state.h"  // RobotState
#include "../geom/box_motion.h"   // GridView, BoxMotion
#include "../runtime/deadline.h"  // Deadline, Tier

namespace atlas {

// Deterministic caps bounding the repair. All positive; the exact search is strictly
// component-local and bounded by BOTH the depth and the node budget (global joint search
// over 10,000 agents is NOT a target, recovery §4.8).
struct RepairCaps {
    int exact_max_component = 6;         // only components <= this size get exact repair
    int exact_depth = 6;                 // exact search look-ahead horizon (ticks)
    long long exact_node_budget = 4000;  // max joint states expanded per component
    // The REAL cost bound (recovery §4.8 "yield the best-so-far before the deadline"; #0
    // rule "time is score"). Per popped node the search resolves the full cartesian product
    // of per-robot candidates (~4^m), so a node budget alone leaves work EXPONENTIAL in the
    // component size m (a size-6 component measured ~20 s). This caps the TOTAL resolve()
    // calls of one exact search, so a large/branchy component stops early and yields the
    // best-so-far instead of overrunning the planner deadline. It naturally scales the
    // reachable depth with m: small components (m<=3) still search hundreds of nodes; a big
    // one degrades to a fast no-op and falls back to priority-greedy.
    long long exact_resolve_budget = 8000;
    int greedy_max_component = 256;      // above this, use the fast naive resolve+demote
    int certify_max_rounds = 0;          // passed through to certify (0 == unbounded)
};

// The connected interaction component graph over action tubes (recovery §4.8 step 2). Two
// robots share a component iff either's proposed swept box conflicts with the other's
// proposed OR wait box (a direct collision or a stationary-blocker dependency). A robot
// that conflicts with nobody is a SINGLETON -- its proposed prefix is accepted in
// parallel (step 1).
struct ComponentGraph {
    std::vector<int> component_of;             // per fleet position: its component index
    std::vector<std::vector<int>> components;  // component index -> sorted fleet positions
    int singleton_count = 0;
    int conflicted_count = 0;  // components with size > 1
};

// Build the interaction component graph. Uses the SAME swept-box geometry the resolver
// uses (geom/box_motion.h moving_boxes_collide over action_tube next_state motions); it
// does not reinvent collision. Near-linear via a cell spatial hash (only nearby robots
// are tested), so it is safe to run over a large fleet before the deadline gate.
ComponentGraph build_interaction_components(const std::vector<RobotState>& states,
                                            const std::vector<Act>& proposed,
                                            const GridView& grid, AgentSize agent_size);

// Repair telemetry (recovery §6.1 "components repaired, unresolved, or skipped by
// deadline"; §6.3 "per-component and global all-W streaks"). Exposed so the bridge can
// publish a headline counter and a per-component record instead of silently converting an
// unrepaired component to endless W (§4.8 step 6, deliverable 5).
struct RepairTelemetry {
    long long components_total = 0;
    long long components_singleton = 0;
    long long components_conflicted = 0;
    long long components_greedy = 0;          // resolved by priority-greedy admission
    long long components_repaired_exact = 0;  // broken by the bounded exact search
    long long components_unresolved = 0;      // deadline/budget could not repair
    long long inheritance_events = 0;         // a blocker inherited priority and moved to clear
    long long exact_invocations = 0;          // exact search entered (greedy dead-ended)
    long long exact_nodes_expanded = 0;       // bounded-backtracking search effort
    // Fleet positions of each component the repair could NOT break within the deadline.
    // These robots still emit safe certified actions (W); reporting is EXPLICIT, never
    // silent (deliverable 5). A component here is a genuine local deadlock (e.g. a
    // pocketless head-on) that only a global reroute -- the planner's next generation --
    // can resolve.
    std::vector<std::vector<int>> unresolved;
};

// The repaired proposal plus the telemetry. `proposed` is per fleet position and is a
// certified fixed point per component (committed actions preserved). build_priority_seed
// re-certifies it globally; the safety authority is unchanged.
struct RepairResult {
    std::vector<Act> proposed;
    RepairTelemetry telemetry;
};

// Repair the seed proposal for joint liveness (the §4.8 layer). Inputs:
//   * states          the ACTUAL physical states (counters/delay), fleet-position indexed;
//   * proposed        the seed's per-robot request (committed action / route head / W);
//   * goal_cells      per robot: the ONE-STEP goal cell the demanding robot wants to reach
//                     (its forward cell for an FW head), or -1 for "no demand" (a rotation
//                     head, an at-goal/idle robot, or a pure blocker). It gives the exact
//                     search a priority potential (BFS grid distance) so it advances the
//                     highest-priority BLOCKED robot; greedy admission needs no goal;
//   * priority_order  fleet positions ranked HIGHEST priority first (compute_priority_order);
//   * grid/agent_size the exact resolver/certifier geometry;
//   * caps            the deterministic bounds;
//   * deadline        (nullable) gates the Tier::Repair exact search; null == unlimited.
// Returns a repaired proposal (priority-correct, per-component certified) and telemetry.
// Throws std::invalid_argument on a size mismatch between the per-robot vectors.
RepairResult repair_seed(const std::vector<RobotState>& states,
                         const std::vector<Act>& proposed,
                         const std::vector<int>& goal_cells,
                         const std::vector<int>& priority_order, const GridView& grid,
                         AgentSize agent_size, const RepairCaps& caps = RepairCaps{},
                         const Deadline* deadline = nullptr);

// Per-map default: whether the R5 joint-liveness repair ENGAGES for a map (recovery §4.8;
// the map-conditional-lever discipline -- a new lever is per-map pinned, never a global
// on-switch). MEASURED on the local ladder (real lifelong, deterministic): the repair's
// priority-order admission + exact repair FIXES the maze liveness deadlock (5->6 tasks, the
// persistent all-W fixed point cleared) but REGRESSES the open random map (16->11, -31%) --
// an open map's throughput is reactivity-driven and priority-reordering churns it, while a
// dense/corridor map deadlocks WITHOUT the repair. So it engages only on DENSE/corridor
// maps (obstacle density >= threshold), where liveness deadlocks form; open maps keep the
// cheaper priority-blind resolution and R4's throughput. `obstacle_permille` is the share
// (0..1000) of map cells that are blocked. The 200 threshold separates the local maps
// (maze 350 vs random 100) with margin; the R7 remote ladder refines the per-map decision
// against measured throughput, not a local guess. Changing the policy changes ONLY this
// function, never a hardcoded literal at the call site.
inline bool default_liveness_repair_enabled(int /*rows*/, int /*cols*/,
                                            int /*robot_count*/, int obstacle_permille) {
    return obstacle_permille >= 200;  // >= 20% obstacles == dense/corridor
}

}  // namespace atlas
