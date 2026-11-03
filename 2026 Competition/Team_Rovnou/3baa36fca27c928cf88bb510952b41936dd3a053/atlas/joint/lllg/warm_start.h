#pragma once
// The LIFELONG WARM START (plan section 5.6, the paper's LLLG_Pi scheme): the next
// planning window is seeded from the UNCONSUMED SUFFIX of the previously ACCEPTED plan,
// per robot, reconciled against what the executor actually did. Framework-FREE: stdlib +
// atlas headers only.
//
// WHY A REPLAY AND NOT A COUNTER. How much of a plan the fleet consumed is not a number
// the planner may assume; it is a fact about the executor. A robot can be DELAYED (its
// action takes more ticks than the plan budgeted), so counting elapsed ticks and dividing
// by counter_max would hand a delayed robot somebody else's suffix. So the seed schedule
// is REPLAYED through the same tube physics the executor runs -- one action = counter_max
// applications of next_state, exactly as pibt.cpp advance_action -- and the suffix begins
// at the first replayed boundary state that equals the robot's OBSERVED (cell,
// orientation). If no replayed state matches, the robot is not executing this plan and
// none of it may be reused.
//
// WHY IDENTITY IS A CONJUNCT AND NOT A HINT. Geometry alone is the most dangerous warm
// start available: a robot standing on the right cell for an errand that no longer exists
// looks perfectly reusable and drives the fleet at a goal that is gone. So a suffix is
// reused only when the errand, the residual digest, the profile, and the accepted
// generation ALL still hold. Each failure has its own NAMED cause from the closed
// WarmStartCause enum -- there is no `other` bucket, and an unrecognized condition is a
// REFUSE (kUnsupported, reuse nothing), because a bucket named `other` is where a
// mechanism that has quietly stopped reusing anything hides while its totals look fine.
//
// WHY ONLY AN ACCEPTED GENERATION. A plan the fleet never adopted is not evidence about
// where the fleet is. A seed whose generation_id is negative was proposed, or rejected at
// ingress; it is refused with kNoAcceptedSource however complete its schedule looks.
#include <cstddef>
#include <cstdint>
#include <vector>

#include "../../core/action.h"       // Act
#include "../../core/robot_state.h"  // RobotState
#include "../../geom/box_motion.h"   // GridView
#include "types.h"                   // SmallLllgProfile, WarmStartCause

namespace atlas {

// An IMMUTABLE snapshot of the plan generation the fleet is actually executing. Only an
// ACCEPTED generation may become one: the controller mints it at publication and never
// edits it afterwards, so a search reading it cannot race the executor that is consuming
// it.
struct AcceptedLllgSeed {
    // The accepted PlanGeneration's id. NEGATIVE means "no accepted source" -- the
    // sentinel is the whole point of the type, so it is the default.
    long long generation_id = -1;
    std::uint64_t profile_hash = 0;

    // Per robot, the selected action-slot schedule. A W is a REAL slot: dropping waits
    // would silently re-time every slot behind them.
    std::vector<std::vector<Act>> schedule;
    // Per robot, the state the schedule was planned FROM. The replay roots here.
    std::vector<RobotState> root;
    // Per robot, the errand it was routed to at publication (-1 = none, a value).
    std::vector<int> goal_cell;
    // Per robot, the residual-queue digest at publication.
    std::vector<std::uint64_t> residual_digest;

    // ACCEPTED, and internally consistent: every per-robot array describes the same
    // fleet. A ragged snapshot cannot be reconciled robot by robot, so it is refused
    // whole (kGenerationMismatch) rather than reconciled for the robots that happen to
    // have all four fields.
    bool valid() const;

    // Total seed slots, all robots. The denominator of the section 9 conservation law.
    long long slot_count() const;
};

struct WarmStartResult {
    // Per robot, the reusable suffix, terminal-padded with Act::W to the profile's
    // guidance horizon. EMPTY means "no seed": the robot is replanned from scratch. An
    // invalidated robot is never handed a pad of waits -- a hold is a real instruction,
    // and a robot whose errand changed must move, not wait.
    std::vector<std::vector<Act>> seed;
    // Per robot, why. kReused when the suffix survived (possibly an empty suffix: a plan
    // the fleet ran to completion is a terminal hold, not a deviation).
    std::vector<WarmStartCause> cause;

    // [action_slots] Section 9: every seed slot has exactly ONE fate. `considered` is
    // every slot in the seed; `reused` is every slot that reached the emitted seed;
    // `invalidated` is every other slot -- consumed by the executor, dropped by an
    // identity change, or falling outside the guidance window. There is no third bucket
    // and no slot may be counted twice.
    long long slots_considered = 0;
    long long slots_reused = 0;
    long long slots_invalidated = 0;

    bool closes() const {
        return slots_considered == slots_reused + slots_invalidated;
    }
};

// Reconcile the accepted seed against the fleet as it stands NOW.
//
// goal_now / residual_now are the CURRENT fleet's per-robot identity and must cover it
// exactly: a short vector throws std::invalid_argument. That is a caller bug, not a
// warm-start cause -- padding it with a guessed errand is precisely how a suffix survives
// a goal change. The SEED, by contrast, may legitimately be stale, so a seed that
// describes a different fleet is a typed cause (kGenerationMismatch), not a throw.
WarmStartResult warm_start(const AcceptedLllgSeed& seed,
                           const std::vector<RobotState>& now,
                           const std::vector<int>& goal_now,
                           const std::vector<std::uint64_t>& residual_now,
                           const SmallLllgProfile& profile, const GridView& grid);

}  // namespace atlas
