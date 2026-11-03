#pragma once
// atlas::PlanGeneration -- the immutable published output of one planner call
// (IMPLEMENTATION_PLAN 3.1 "PlanGeneration"; PLANNER_JOINT_SEARCH 2.1). For the A3
// one-action vertical slice it carries, per robot:
//
//   * proposed_actions    the seed's one-tick request AFTER resolve demotes vetoed
//                         non-committed movers to a planned wait (the plan intent);
//   * certified_actions   the resolver-certified command actually safe to execute
//                         this tick -- a verified fixed point of atlas::certify, so
//                         the protected simulator accepts every entry verbatim;
//   * predicted_states    next_state applied to certified_actions; an ESTIMATE, not
//                         a promise (the executor confirms it against the next
//                         observed system_states);
//   * digest              a deterministic hash over (generation id, certified
//                         actions), the stable fingerprint of the adopted plan;
//   * generation_id       the monotone id that separates replans.
//
// R3 GENERATION IDENTITY (A4_A5_CORRECTNESS_RECOVERY 4.3 immutable handoff types).
// On top of the five slice fields the generation carries an optional SOURCE IDENTITY
// so the single-owner ExecutionRuntime can decide -- alone -- whether a fresh
// generation is a valid CONTINUATION of the residual it is about to compose onto:
//
//   * source_tick                  the observed tick the planner planned from;
//   * source_assignment_generation the AssignmentGeneration id it routed;
//   * public_plan_digest           the digest of the PUBLIC framework Plan (the
//                                  motion-only actions written to Plan::actions);
//   * source_residual_digest       the digest of the residual staged queue the
//                                  planner assumed would drain before this fresh
//                                  suffix runs (residual_digest, see execution_runtime.h).
//
// These default to sentinels meaning "NO IDENTITY CLAIM": a generation built with
// the five-arg constructor makes no claim, and ExecutionRuntime::adopt falls back to
// its documented safe behaviour. When a source_residual_digest IS claimed
// (has_source_identity()), adoption composes old-residual ++ fresh-suffix as one
// transaction iff the claimed digest matches the CURRENT residual digest, and
// rejects the whole generation UNCHANGED otherwise (recovery 4.2/7-R3). The sentinel
// for source_residual_digest is 0, which residual_digest() never produces (it forces
// a nonzero result), so "0" unambiguously means "no claim".
//
// The three per-robot vectors have equal length (robot count), checked at
// construction. The object is immutable after construction: accessors only, no
// setters, data written once (the RobotState / Route convention). It is
// framework-FREE: stdlib + atlas core/joint headers only.
//
// R4 MULTI-ACTION ROLLING HORIZON (A4_A5_CORRECTNESS_RECOVERY §4.7, §7-R4). On top of
// the R3 GLOBAL source identity, a generation may carry a PER-ROBOT continuation: for
// each robot, the residual motion sequence the planner ASSUMED was staged (the
// per-robot analogue of R3's single global source_residual_digest) plus a bounded
// multi-action route PREFIX to append. Carrying the assumed residual as a verifiable
// motion SEQUENCE (not a lossy scalar digest) is deliberate: R4 composition must admit
// a robot that DRAINED some fronts since planning -- its live residual is a FRONT-SUFFIX
// of the assumed residual -- which a scalar-equality digest cannot express. The
// composition is PER ROBOT, so one robot advancing never rejects the others (the R3
// global-digest limitation this closes). A committed robot carries an EMPTY prefix: its
// committed front is the residual and is preserved, never restaged. These are Act
// vectors only (no Route), so route/route.h is NOT dragged into the differential build.
// The five-arg / R3 constructors leave the continuation empty (no per-robot claim), so
// every existing caller compiles unchanged and adoption falls back to its prior path.
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "action.h"       // Act, to_int, is_motion
#include "robot_state.h"  // RobotState
#include "../joint/action_visit.h"

namespace atlas {

// FNV-1a 64-bit over (generation_id, action count, each action code). Deterministic
// and total: two plans that differ in ANY robot's action -- including which robots
// wait -- produce different digests, because every per-robot code (waits included)
// is mixed in. "Normalized" here means the canonical Act integer codes from
// core/action.h (the single numeric mirror of the action enum), not a W-stripped
// sequence: a per-robot plan fingerprint must distinguish waits, so stripping them
// would collide distinct plans. The action count is mixed first so a shorter plan
// never hashes to a prefix of a longer one.
inline std::uint64_t plan_digest(long long generation_id,
                                 const std::vector<Act>& actions) {
    std::uint64_t h = 1469598103934665603ull;  // FNV offset basis
    const std::uint64_t prime = 1099511628211ull;
    auto mix64 = [&](std::uint64_t v) {
        for (int b = 0; b < 8; ++b) {
            h ^= (v & 0xffu);
            h *= prime;
            v >>= 8;
        }
    };
    mix64(static_cast<std::uint64_t>(generation_id));
    mix64(static_cast<std::uint64_t>(actions.size()));
    for (Act a : actions) {
        // +1 so a leading FW (code 0) never mixes as a run of zero bytes that a
        // shorter/padded vector could imitate.
        mix64(static_cast<std::uint64_t>(to_int(a)) + 1u);
    }
    return h;
}

// The digest of the PUBLIC framework Plan: the EXACT per-robot motion rows written
// into Plan::actions (owner 2nd review finding 4). Row boundaries and row lengths
// are load-bearing: a wait is an EMPTY row, so [[FW],[]] must never alias
// [[],[FW]] (the old motion-only flatten collided them), and a multi-action
// rolling-horizon row hashes every motion in order. This is the claim the bridge
// stamps at publish and the execution owner verifies against the Plan& the
// framework actually hands back. Forced NONZERO so 0 stays the "no public-plan
// claim" sentinel.
inline std::uint64_t plan_public_digest(long long generation_id,
                                        const std::vector<std::vector<Act>>& rows) {
    std::uint64_t h = 1469598103934665603ull;  // FNV offset basis
    const std::uint64_t prime = 1099511628211ull;
    auto mix64 = [&](std::uint64_t v) {
        for (int b = 0; b < 8; ++b) {
            h ^= (v & 0xffu);
            h *= prime;
            v >>= 8;
        }
    };
    mix64(static_cast<std::uint64_t>(generation_id));
    mix64(static_cast<std::uint64_t>(rows.size()));
    for (const std::vector<Act>& row : rows) {
        mix64(static_cast<std::uint64_t>(row.size()));
        for (Act a : row) {
            mix64(static_cast<std::uint64_t>(to_int(a)) + 1u);
        }
        mix64(0xFFu);  // row separator (defence in depth beyond the length prefix)
    }
    return h == 0 ? 1u : h;
}

// The depth-1 helper: the public rows of a one-action-per-robot certified vector
// (a motion becomes a one-motion row; anything else -- W/NA -- an EMPTY row,
// exactly how the bridge writes Plan::actions).
inline std::vector<std::vector<Act>> public_rows_of(
    const std::vector<Act>& certified) {
    std::vector<std::vector<Act>> rows(certified.size());
    for (std::size_t r = 0; r < certified.size(); ++r) {
        if (is_motion(certified[r])) rows[r].push_back(certified[r]);
    }
    return rows;
}

// R4 per-robot rolling-horizon continuation (recovery §4.7, §7-R4). One entry per
// robot. Adoption composes for this robot iff its LIVE residual is a FRONT-SUFFIX of
// `assumed_residual` -- the robot either stayed put (live == assumed) or drained fronts
// as expected (live == a tail of assumed), which is a valid base to append onto. A robot
// whose residual DIVERGED (not a front-suffix -- e.g. a reassignment replaced its
// actions) is left UNCHANGED (rejected for THAT robot only). `prefix` is the fresh
// multi-action motion suffix to append behind the live residual; it is motion-only and
// EMPTY for a committed robot or one with no route (a wait is never fabricated).
struct RobotContinuation {
    std::vector<Act> assumed_residual;  // motion sequence the planner assumed was staged
    std::vector<Act> prefix;            // fresh motion prefix to append (K route actions)

    // THE PLANNER'S TEMPORAL SCHEDULE -- the SAME actions as `prefix`, but with the
    // planned WAITS still in them, at their true slots.
    //
    // WHY BOTH. The staged queue is motion-only: the framework normalises W away, so a
    // wait occupies no room in it and `prefix` cannot carry one. That is fine for
    // EXECUTION -- the executor re-certifies every tick, so a robot that must yield is
    // STOPped anyway. It is NOT fine for ORDERING. A joint plan is a sentence about
    // TIME: "B enters this cell at slot 0; A, which waits first, enters it at slot 1."
    // Strip the waits and A's single motion looks like slot 0 too -- so an order derived
    // from the motion queue puts A first, which is the OPPOSITE of what the planner
    // solved. The error grows with every planned wait, which is exactly what a crowded
    // fleet is made of.
    //
    // So the executor stages `prefix` and ORDERS by `schedule`. Empty means the planner
    // published no temporal claim and the order falls back to the motion sequence.
    std::vector<Act> schedule;
};

class PlanGeneration {
public:
    // Sentinels: a generation makes NO source-identity claim by default.
    static constexpr long long kNoSourceTick = -1;
    static constexpr long long kNoAssignmentGeneration = 0;
    static constexpr std::uint64_t kNoPublicPlanDigest = 0;
    static constexpr std::uint64_t kNoResidualDigest = 0;

    // The five one-action-slice fields plus the OPTIONAL source-identity fields
    // (defaulted to sentinels so every existing five-arg caller/test compiles
    // unchanged and adoption falls back to its safe behaviour). The three vectors
    // must be the same length (the robot count); a mismatch is a construction bug,
    // not a runtime outcome.
    PlanGeneration(long long generation_id, std::vector<Act> proposed_actions,
                   std::vector<Act> certified_actions,
                   std::vector<RobotState> predicted_states, std::uint64_t digest,
                   long long source_tick = kNoSourceTick,
                   long long source_assignment_generation = kNoAssignmentGeneration,
                   std::uint64_t public_plan_digest = kNoPublicPlanDigest,
                   std::uint64_t source_residual_digest = kNoResidualDigest)
        : generation_id_(generation_id),
          proposed_actions_(std::move(proposed_actions)),
          certified_actions_(std::move(certified_actions)),
          predicted_states_(std::move(predicted_states)),
          digest_(digest),
          source_tick_(source_tick),
          source_assignment_generation_(source_assignment_generation),
          public_plan_digest_(public_plan_digest),
          source_residual_digest_(source_residual_digest) {
        if (proposed_actions_.size() != certified_actions_.size() ||
            certified_actions_.size() != predicted_states_.size()) {
            throw std::invalid_argument(
                "PlanGeneration: proposed/certified/predicted length mismatch");
        }
    }

    // R4 PER-ROBOT rolling-horizon constructor. Carries a per-robot continuation
    // (assumed residual + multi-action prefix) in addition to the five slice fields.
    // The `continuations` parameter type disambiguates this overload from the R3
    // constructor (whose sixth parameter is a long long). `continuations` MUST have one
    // entry per robot (== certified_actions.size()). The R3 source-identity scalars stay
    // at their sentinels here: R4 keys off the per-robot continuation, not the global
    // digest.
    PlanGeneration(long long generation_id, std::vector<Act> proposed_actions,
                   std::vector<Act> certified_actions,
                   std::vector<RobotState> predicted_states, std::uint64_t digest,
                   std::vector<RobotContinuation> continuations,
                   long long source_tick = kNoSourceTick,
                   long long source_assignment_generation = kNoAssignmentGeneration,
                   std::uint64_t public_plan_digest = kNoPublicPlanDigest)
        : generation_id_(generation_id),
          proposed_actions_(std::move(proposed_actions)),
          certified_actions_(std::move(certified_actions)),
          predicted_states_(std::move(predicted_states)),
          digest_(digest),
          source_tick_(source_tick),
          source_assignment_generation_(source_assignment_generation),
          public_plan_digest_(public_plan_digest),
          source_residual_digest_(kNoResidualDigest),
          continuations_(std::move(continuations)) {
        if (proposed_actions_.size() != certified_actions_.size() ||
            certified_actions_.size() != predicted_states_.size()) {
            throw std::invalid_argument(
                "PlanGeneration: proposed/certified/predicted length mismatch");
        }
        if (!continuations_.empty() &&
            continuations_.size() != certified_actions_.size()) {
            throw std::invalid_argument(
                "PlanGeneration: continuations length != robot count");
        }
    }

    long long generation_id() const { return generation_id_; }
    const std::vector<Act>& proposed_actions() const { return proposed_actions_; }
    const std::vector<Act>& certified_actions() const { return certified_actions_; }
    const std::vector<RobotState>& predicted_states() const {
        return predicted_states_;
    }
    std::uint64_t digest() const { return digest_; }
    int robot_count() const { return static_cast<int>(certified_actions_.size()); }

    // ---- R3 source identity --------------------------------------------------
    long long source_tick() const { return source_tick_; }
    long long source_assignment_generation() const {
        return source_assignment_generation_;
    }
    std::uint64_t public_plan_digest() const { return public_plan_digest_; }
    std::uint64_t source_residual_digest() const { return source_residual_digest_; }

    // A generation claims source identity when it carries a real (nonzero) residual
    // digest. Only then does adoption take the transactional compose/reject path;
    // otherwise it falls back to its safe behaviour.
    bool has_source_identity() const {
        return source_residual_digest_ != kNoResidualDigest;
    }
    // A generation claims a public-plan digest when it carries a nonzero value.
    bool has_public_plan_claim() const {
        return public_plan_digest_ != kNoPublicPlanDigest;
    }

    // ---- R4 per-robot rolling-horizon continuation ---------------------------
    // A generation carries a per-robot continuation when the vector is non-empty. Only
    // then does adoption take the R4 per-robot compose/reject path; a generation with an
    // empty continuation falls back to the R3 global / sentinel behaviour.
    bool has_per_robot_continuation() const { return !continuations_.empty(); }
    const std::vector<RobotContinuation>& continuations() const {
        return continuations_;
    }

    // The stable identity of robot `robot`'s single adopted spatial action this
    // generation. A3 adopts exactly one action per robot, so route_action_index is
    // always 0; this is where the conservation ledger's spatial-visit id originates.
    // A5+ extends route_action_index to 0..k-1 over a multi-action suffix.
    ActionVisit visit_of(int robot) const {
        return ActionVisit(generation_id_, robot, 0);
    }

private:
    long long generation_id_;
    std::vector<Act> proposed_actions_;
    std::vector<Act> certified_actions_;
    std::vector<RobotState> predicted_states_;
    std::uint64_t digest_;
    long long source_tick_;
    long long source_assignment_generation_;
    std::uint64_t public_plan_digest_;
    std::uint64_t source_residual_digest_;
    std::vector<RobotContinuation> continuations_;  // R4: empty == no per-robot claim
};

}  // namespace atlas
