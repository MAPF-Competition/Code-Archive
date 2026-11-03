#pragma once
// atlas::build_priority_seed -- the A3 one-action certified joint seed
// (PLANNER_JOINT_SEARCH 5; A0_VERTICAL_SLICE node J1). It turns independent
// single-agent route heads into ONE jointly executable, exactly certified action
// per robot for the current tick. It MAY wait; it may NEVER reroute -- it never
// emits a spatial action absent from a robot's route head or committed action.
//
// Deliberately minimal (A3). Multi-action horizons, conflict-component repair,
// order constraints, speculative suffixes, and parallel replicas are LATER nodes
// (A5/A6); this seed certifies exactly one spatial action per robot and stops.
//
// ROUTE INPUT SHAPE (open risk, see the J1 node report). The plan text names the
// input as "one oriented Route per assigned robot (from R1)". The one-action slice
// reads only the route HEAD -- the first suffix action -- so the seed's public
// signature takes that head as an owned, framework-free `std::optional<Act>` rather
// than a route/route.h `Route`. This is not a shortcut of convenience: taking a
// full Route here would pull route/route.h (root-relative includes) into the
// differential/contract build, whose include path has no atlas root, and break that
// suite (route.h is unit-only today). The R1 -> J1 bridge is proven in the unit
// test, which builds a real OrientedAStar Route and passes its actions()[0] as the
// head. A5, when it needs full suffixes, is the node that resolves the include
// boundary (route.h relative includes, or a contract include-path change).
//
// The nontrivial seed procedure lives in priority_seed.cpp (IMPLEMENTATION_PLAN
// 3.2 / rule 6); this header declares the value types and the entry points.
// Framework-FREE: stdlib + atlas core/geom headers only.
#include <optional>
#include <vector>

#include "../core/action.h"        // Act
#include "../core/agent_size.h"    // AgentSize
#include "../core/plan_generation.h"
#include "../core/robot_state.h"   // RobotState
#include "../geom/box_motion.h"    // GridView
#include "../runtime/deadline.h"   // Deadline (R5 repair gate)
#include "liveness_repair.h"       // RepairCaps, RepairTelemetry, repair_seed (R5)

namespace atlas {

// The simplified middle priority terms (PLANNER_JOINT_SEARCH 5.2). The A3 slice may
// pass defaults for every field; the KEY is still deterministic and total because
// the committed flag, the fairness epoch, and the robot id are derived elsewhere.
// THE ANTI-STARVATION BAR. `starvation_urgency` carries the ERRAND AGE (P4d), and that age is
// EQUAL-RATE MONOTONE: every task-holder gains +1 per window, so two robots' ages differ by a
// constant fixed at pickup and the gap NEVER CLOSES. starvation_rank therefore essentially never
// ties -- and the two terms BELOW it in the key, blocked_age_rank (the only term that can close a
// gap) and fairness_rank (the rotating epoch that exists to stop a robot being permanently
// outranked), become STRUCTURALLY UNREACHABLE for essentially every contention.
//
// In a corridor the same robot then wins every step, for ever. It livelocked maze seed 5:
// no_progress_max=0.441 against a bar of 0.10, on an arm whose control read 0.000.
//
// So the backstop is lifted INTO the field that dominates it. A robot that has YIELDED past
// kStarvationBar consecutive windows -- a robot that is genuinely stuck, not one briefly giving way
// in traffic -- is escalated above ANY seniority, and among the stuck the longest-stuck goes first.
//
// A BAR, NOT A GRADIENT. If any transient yield beat seniority the errand-age order would be gone
// (robots yield constantly in a busy fleet, and that order won room +14.45%). Below the bar,
// nothing changes; above it, seniority stops mattering. kStarvationEscalation is chosen larger than
// any errand age a 3000-tick episode can produce (measured max: 287) so the jump is unconditional.
// THE BAR IS MEASURED, NOT ARGUED. At 3 consecutive yields the escalation fired on 20.1% of ranked
// robot-windows on room and 27.0% on orz -- a fifth to a quarter of the fleet jumping the queue past
// all seniority. That is not a backstop; it IS the order, and it swamped the errand age exactly
// where the errand age was winning (room fell from +14.45% to a null the moment the bar went in).
//
// On maze -- where the livelock was -- the same bar fired on only 3.8%. That is the backstop
// behaving: rare, and aimed.
//
// So the bar must separate TRANSIENT CONGESTION from a TRUE LIVELOCK, and the fleet gate already
// tells us where that line is: no_progress counts a robot stuck for 300 TICKS, which at ~10 ticks
// per planning window is ~30 WINDOWS of yielding. A livelocked robot's blocked_age therefore runs
// past 30; a robot merely queueing in traffic does not.
inline constexpr long long kStarvationEscalation = 1000000;  // dominates any seniority, by construction

inline long long escalated_urgency(long long errand_age, long long blocked_age, long long bar) {
    if (bar <= 0 || blocked_age < bar) return errand_age;
    // Above the bar: seniority is irrelevant, and the longest-stuck robot leads.
    return kStarvationEscalation + blocked_age;
}

struct PriorityInputs {
    bool opened_task = false;                          // opened before unopened
    long long starvation_urgency = 0;                  // higher = more urgent
    bool next_errand_completes_within_prefix = false;  // yes before no
    long long blocked_age = 0;                         // higher = waited longer
};

// The deterministic rotating fairness epoch config (PLANNER_JOINT_SEARCH 5.2). The
// epoch is derived from the simulation tick and this FIXED config, never a global
// RNG, so replays are byte-identical while low-id robots are not permanently
// starved. `period` ticks pass per rotation step; `modulus <= 0` derives the
// rotation base from the robot count.
struct FairnessConfig {
    int period = 8;
    int modulus = 0;
};

// The per-robot route-derived input. `route_head` is the first action of the
// robot's assigned R1 route (nullopt when the robot is unassigned, its route is
// missing, or its route is empty/AlreadyAtGoal -- all of which request W). For a
// committed robot the head is IGNORED: the seed progresses the committed action.
struct SeedRobotInput {
    std::optional<Act> route_head;
    PriorityInputs priority;
};

// The lexicographic priority key (PLANNER_JOINT_SEARCH 5.2). Every field is encoded
// so SMALLER means HIGHER priority, and operator< compares the fields in order, so
// std::sort with operator< ranks robots highest-priority-first. The robot id is the
// final field; with distinct ids the key is a strict total order (no unbroken tie).
struct PriorityKey {
    int committed_rank;          // 0 committed, 1 not
    int opened_rank;             // 0 opened task, 1 not
    long long starvation_rank;   // -urgency (more urgent sorts first)
    int errand_soon_rank;        // 0 completes within prefix, 1 not
    long long blocked_age_rank;  // -blocked_age (older sorts first)
    long long fairness_rank;     // rotating epoch rank
    int robot_id;                // final deterministic tiebreak

    bool operator==(const PriorityKey& o) const {
        return committed_rank == o.committed_rank && opened_rank == o.opened_rank &&
               starvation_rank == o.starvation_rank &&
               errand_soon_rank == o.errand_soon_rank &&
               blocked_age_rank == o.blocked_age_rank &&
               fairness_rank == o.fairness_rank && robot_id == o.robot_id;
    }
    bool operator<(const PriorityKey& o) const {
        if (committed_rank != o.committed_rank) return committed_rank < o.committed_rank;
        if (opened_rank != o.opened_rank) return opened_rank < o.opened_rank;
        if (starvation_rank != o.starvation_rank) return starvation_rank < o.starvation_rank;
        if (errand_soon_rank != o.errand_soon_rank) return errand_soon_rank < o.errand_soon_rank;
        if (blocked_age_rank != o.blocked_age_rank) return blocked_age_rank < o.blocked_age_rank;
        if (fairness_rank != o.fairness_rank) return fairness_rank < o.fairness_rank;
        return robot_id < o.robot_id;
    }
};

// Build one robot's priority key. `robot_count` sizes the default fairness rotation
// base when FairnessConfig::modulus <= 0.
PriorityKey priority_key(const RobotState& state, const PriorityInputs& in,
                         const FairnessConfig& fairness, int robot_count);

// Rank all robots highest-priority-first. Returns a permutation of fleet POSITIONS
// [0, states.size()). The order is deterministic and total: ties in the key are
// broken by the fleet position, so no ordering flips run-to-run. Throws
// std::invalid_argument when states.size() != inputs.size().
std::vector<int> compute_priority_order(const std::vector<RobotState>& states,
                                        const std::vector<SeedRobotInput>& inputs,
                                        const FairnessConfig& fairness);

// R5 seed configuration (recovery §4.8, §7-R5). Default keeps the pre-R5 A3 behaviour
// (naive resolve + demote vetoed non-committed movers to W), so every existing caller
// compiles and behaves unchanged. When enable_liveness_repair is set the seed routes the
// proposed vector through the JOINT LIVENESS REPAIR layer (priority-correct greedy
// admission + bounded exact repair of small deadlocked components) instead of the naive
// demotion -- the D5 fix.
struct SeedConfig {
    bool enable_liveness_repair = false;
    RepairCaps repair = {};
};

// The seed result: the immutable adopted plan, the priority ranking used, and (when the
// liveness repair ran) its telemetry -- components repaired/unresolved, inheritance events,
// exact-search effort (recovery §6.1/§6.3). The telemetry is all-zero on the A3 path.
struct SeedResult {
    PlanGeneration generation;
    std::vector<int> priority_order;  // fleet positions, highest priority first
    RepairTelemetry repair;           // R5: zeroed unless liveness repair ran
};

// Build the one-action certified joint seed (PLANNER_JOINT_SEARCH 5.3):
//   1. rank robots by the stable priority key (published in priority_order);
//   2. assemble one request per robot: known-delayed -> W; committed -> progress on
//      the committed action; assigned-at-boundary -> route head; else -> W;
//   3. resolve the whole vector; demote vetoed NON-committed requests to a planned
//      wait (committed requests keep their spatial intent -- never rerouted);
//   4. certify so the surviving command vector is accepted verbatim (zero forced
//      waits); certify returns a verified resolver fixed point;
//   5. publish proposed + certified actions, predicted one-tick states, and digest.
//
// `states` are the ACTUAL physical states (with counters/delay). `inputs[i]` is the
// route head + priority terms for robot i. `grid` and `agent_size` feed the exact
// resolver/certifier. `certify_max_rounds` (0 == unbounded) caps the fixed-point
// loop. Throws std::invalid_argument on a size mismatch.
//
// R5 (recovery §4.8): when `cfg.enable_liveness_repair` is set, step (3) is replaced by the
// joint liveness repair layer (repair_seed) -- priority (NOT id) decides contested cells, a
// blocker may inherit priority and step aside, and a small deadlocked component gets bounded
// exact repair; an unrepairable component is reported in the result telemetry and still
// emits safe certified W. `deadline` (nullable) gates the Tier::Repair exact search.
SeedResult build_priority_seed(long long generation_id,
                               const std::vector<RobotState>& states,
                               const std::vector<SeedRobotInput>& inputs,
                               const GridView& grid, AgentSize agent_size,
                               const FairnessConfig& fairness = FairnessConfig{},
                               int certify_max_rounds = 0,
                               const SeedConfig& cfg = SeedConfig{},
                               const Deadline* deadline = nullptr);

}  // namespace atlas
