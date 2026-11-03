#pragma once
// ONE CERTIFIED JOINT SUCCESSOR of one configuration, under (a) the local guidance bank and
// (b) one low-level constraint node. Framework-FREE: stdlib + atlas headers only.
//
// IT IS AN ADAPTER, NOT A SECOND PIBT. The measured failure of the previous port attempt was
// a second, divergent joint solver whose corridor behaviour was broken -- and a divergent
// solver is worse than no solver, because every A/B it runs afterwards measures the bug. So
// this file OWNS no ranking, no push chain, no move_check and no certificate. It builds the
// three plain value views of joint/pibt_views.h, calls the ONE atlas::pibt_step, and reads
// what came back. Guidance and forced claims choose CANDIDATES; atlas::certify remains the
// only safety authority, and it is the last word here as everywhere.
//
// WHY A CUT STEP IS NOT A SUCCESSOR. pibt_step is interruptible: past the deadline it stops
// visiting robots, and the ones it never reached simply hold. The vector that comes back is
// therefore COMPLETE-LOOKING and NOBODY PLANNED IT -- half a joint decision plus a row of
// waits nothing chose. A search that stored it would branch on a configuration its own
// mechanism never produced, and a controller that published it would publish a plan no
// certificate was ever asked about at full fleet. So a cut produces NO successor. The refusal
// is typed and counted; it is never a fleet vector.
//
// WHY THE RECEIPT IS CHECKED AND NOT ASSERTED. pibt_step already certifies, but it returns
// only the surviving actions -- a caller cannot tell a certified vector from an uncertified
// one by looking at it. "Any candidate bypasses Atlas certification" is an IMMEDIATE STOP in
// the plan, and a stop condition nobody can detect is not a stop condition. So every edge is
// re-certified here and the receipt records the answer: certify(certified) == certified, a
// verified resolver fixed point. It is idempotent by construction, which is exactly why the
// check is cheap -- and exactly why a failure would mean something is deeply wrong.
//
// WHY ARRIVAL IS MONOTONE. Section 5.3: reaching the current errand marks the robot arrived
// for the REMAINDER of this search, and the search may not invent a future task. So `arrived`
// only ever gains bits, an arrived robot keeps its errand (it prefers to hold on it, and it
// stays pushable), and nothing here can hand a robot a goal the planning snapshot did not.
#include <cstddef>
#include <vector>

#include "../../core/action.h"       // Act
#include "../../core/agent_size.h"   // AgentSize
#include "../../core/robot_state.h"  // RobotState
#include "../../geom/box_motion.h"   // GridView
#include "../../runtime/deadline.h"  // Deadline
#include "../goal_distance.h"        // GoalDistance
#include "../pibt.h"                 // pibt_step, PibtCaps, PibtTelemetry, ClaimWitness
#include "constraint_tree.h"         // valid_forced_claim
#include "telemetry.h"               // LllgTelemetry, LllgStage
#include "types.h"                   // GuidancePath

namespace atlas {

// WHY a generator returned nothing. A CLOSED enum: there is no `other`, because a successor
// that failed to appear for a reason nobody enumerated is how a search that has silently
// stopped branching reports itself as healthy.
enum class SuccessorRefusal {
    kNone,
    kInvalidConstraint,  // the node pinned a claim this configuration cannot execute
    kDeadline,           // the step would not have been a joint decision, only a truncated one
    kUncertified,        // certify() did not return a fixed point. This must never happen.
};
inline constexpr int kSuccessorRefusalCount = 4;

inline const char* to_string(SuccessorRefusal r) {
    switch (r) {
        case SuccessorRefusal::kNone: return "none";
        case SuccessorRefusal::kInvalidConstraint: return "invalid_constraint";
        case SuccessorRefusal::kDeadline: return "deadline";
        case SuccessorRefusal::kUncertified: return "uncertified";
    }
    return "?";
}

// The safety receipt of ONE search edge. An edge without one is not an edge: the search stores
// it with the transition and the reconstruction hands it back, so "was this published action
// certified?" is answerable AFTER the fact, from the result, by someone who did not run it.
struct CertificateReceipt {
    bool verified = false;   // certify(certified) == certified: a verified resolver fixed point
    int rounds = 0;          // kernel passes the re-certification needed (1 == idempotent)
    int dropped = 0;         // agents the re-certification still had to demote (must be 0)
    long long motions = 0;   // [motions] surviving on this edge
    long long demotions = 0; // [motions] PIBT proposed that the certificate vetoed
};

// Section 9.1, in ONE unit at a time. `requested` is every generate() call; every call ends in
// exactly one of `certified` or one refusal class, and closes() says so.
struct SuccessorTelemetry {
    long long requested = 0;  // [nodes]
    long long certified = 0;  // [nodes]
    long long refused_invalid_constraint = 0;
    long long refused_deadline = 0;
    long long refused_uncertified = 0;

    long long forced_honoured = 0;  // [claims]
    long long forced_rejected = 0;  // [claims]

    long long guided_first_choices_requested = 0;  // [claims]
    long long guided_first_choices_certified = 0;  // [claims]
    long long rankings_changed_by_guidance = 0;    // [rankings]

    long long certificate_demotions = 0;  // [motions]
    long long pibt_calls = 0;             // [nodes]
    long long pibt_nodes = 0;             // [nodes]
    long long pibt_pushes = 0;            // [pushes]

    bool closes() const {
        return requested == certified + refused_invalid_constraint + refused_deadline +
                                refused_uncertified &&
               guided_first_choices_requested >= guided_first_choices_certified;
    }

    void merge_into(LllgTelemetry& out) const;
};

struct Successor {
    bool produced = false;
    SuccessorRefusal refusal = SuccessorRefusal::kNone;

    // ALL FIVE ARE EMPTY unless `produced`. A refusal that left a half-filled configuration
    // behind would be a partial fleet vector wearing a false flag.
    std::vector<Act> actions;       // certified, one per robot
    std::vector<RobotState> child;  // the configuration ONE FULL ACTION SLOT later
    std::vector<char> arrived;      // the parent's bits, plus whoever reached its errand
    int arrived_count = 0;
    ClaimWitness witness;  // what each robot CLAIMED and, ranked, what it CONSIDERED

    CertificateReceipt receipt;
    int waits = 0;      // [action_slots] certified W on this edge -- a fallback ordering key
    int rotations = 0;  // [action_slots] certified CR/CCR on this edge
};

class SuccessorGenerator {
public:
    // `motion_only_guidance` is SmallLllgProfile::motion_only_guidance (N1/S3b): when set,
    // build_guided_view_ hands PIBT a preference only for a guidance first step that claims
    // a REAL cell differing from the path root -- stay-advice becomes silence, never a
    // claim. The default is tied to the registered profile so the two cannot drift apart.
    SuccessorGenerator(GridView grid, AgentSize agent_size, PibtCaps caps,
                       bool motion_only_guidance = SmallLllgProfile{}.motion_only_guidance);

    // `guidance` is indexed by robot (LocalGuidanceResult::paths) or EMPTY for none.
    // `forced_cell` is ConstraintArena::forced_cells() (-1 == unconstrained) or EMPTY for the
    // root constraint. `step_id` is the parent's DEPTH: it seeds pibt_step's deterministic
    // tie-break, so it must be a function of the node and never of a call counter.
    //
    // THROWS std::invalid_argument on a ragged fleet (a vector that does not cover it, an
    // action duration the tube model cannot advance). That is a caller bug, not a refusal:
    // guessing a robot's errand or its counter is how a stale snapshot survives.
    Successor generate(const std::vector<RobotState>& states, const std::vector<char>& arrived,
                       const std::vector<int>& goal_cell,
                       const std::vector<int>& priority_order,
                       const std::vector<GuidancePath>& guidance,
                       const std::vector<int>& forced_cell, GoalDistance& dist,
                       const Deadline& deadline, int step_id, SuccessorTelemetry& telemetry);

private:
    Successor refuse_(SuccessorRefusal why, SuccessorTelemetry& telemetry) const;

    // THROWS std::invalid_argument. A ragged fleet is a caller bug, never a refusal.
    void validate_(const std::vector<RobotState>& states, const std::vector<char>& arrived,
                   const std::vector<int>& goal_cell, const std::vector<int>& priority_order,
                   const std::vector<GuidancePath>& guidance,
                   const std::vector<int>& forced_cell) const;

    // Every pinned claim this configuration could actually execute. One `false` drops the WHOLE
    // node: a partially honoured constraint is a node the search believes it explored and did not.
    bool constraint_is_executable_(const std::vector<RobotState>& states,
                                   const std::vector<int>& forced_cell) const;

    // The guidance view: preferred[i] is robot i's first claimed cell (-1 == unguided), and
    // guided_action[i] is the ACTION guidance asked for, kept so the certified half can be scored
    // against what was requested rather than against what merely survived.
    void build_guided_view_(const std::vector<GuidancePath>& guidance,
                            std::vector<int>& preferred, std::vector<int>& guided_action,
                            SuccessorTelemetry& telemetry) const;

    // Re-ask the ONE safety authority so its answer can be STORED. certify is idempotent on its
    // own output, so this is a fixed-point CHECK and not a second veto -- and it is the only way
    // an edge can carry PROOF of its safety instead of a promise of it. False == the vector is
    // not a resolver fixed point, which must never happen and is therefore a typed refusal.
    bool certify_edge_(const std::vector<RobotState>& states, const std::vector<Act>& certified,
                       CertificateReceipt& receipt) const;

    // Advance the fleet ONE FULL ACTION SLOT, book the arrivals, and score the guided choices.
    void advance_fleet_(const std::vector<RobotState>& states, const std::vector<char>& arrived,
                        const std::vector<int>& goal_cell, const std::vector<int>& preferred,
                        const std::vector<int>& guided_action, Successor& out,
                        SuccessorTelemetry& telemetry) const;

    GridView grid_;
    AgentSize agent_size_;
    PibtCaps caps_;
    bool motion_only_guidance_;
};

}  // namespace atlas
