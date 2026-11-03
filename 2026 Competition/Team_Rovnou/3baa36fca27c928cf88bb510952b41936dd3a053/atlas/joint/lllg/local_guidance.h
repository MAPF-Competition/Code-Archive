#pragma once
// The LOCAL GUIDANCE BANK (plan section 5.5, reference `LocalGuide::construct`): seed every
// robot's guidance, then refine them one at a time against everybody else's. Framework-FREE:
// stdlib + atlas headers only.
//
// THE ONE INVARIANT THAT MAKES REFINEMENT MEAN ANYTHING. Before robot i replans, the table
// it plans against is rebuilt WITHOUT i. If i's old path were still in there, i would price
// a detour around the route it is in the middle of abandoning -- a GHOST -- and the more
// refinement rounds you ran the more firmly every robot would be pinned to its first guess.
// The reference does this by clearing i's path out of a mutable table and re-enrolling it
// afterwards; a missed clear is a silent ghost. Here the table is a VALUE rebuilt from the
// bank, so there is nothing to miss.
//
// WHY THE BANK VALIDATES ITS OWN SEEDS. The seeds come from two places and only one of them
// is the warm start: the LaCAM high-level search seeds a successor node's guidance from its
// PARENT node's, which never passes through warm_start.h at all. So a seed arrives here with
// its own identity -- the errand it was planned toward and the boundary it was rooted at --
// and the bank checks BOTH before enrolling it. A seed that survives a goal change is the
// most dangerous input this module can be handed: it looks perfectly reusable and it drives
// the fleet at an errand that no longer exists.
//
// WHAT THE BANK DOES NOT DO. It never calls GoalDistance::begin_window. The expansion budget
// belongs to the planner; spending it from inside an optional improvement is how a mechanism
// starves the fleet it was built to help, and this repo has the SHADOW-arm receipt for it.
#include <array>
#include <cstdint>
#include <vector>

#include "../../core/action.h"
#include "../../core/robot_state.h"
#include "../../geom/box_motion.h"
#include "../../runtime/deadline.h"
#include "../goal_distance.h"
#include "guidance_search.h"
#include "soft_reservations.h"
#include "telemetry.h"
#include "types.h"

namespace atlas {

// A warm-start seed for ONE robot, WITH the identity that makes it checkable. The action
// vector alone is not a seed -- it is a shape, and a shape cannot tell you whether it still
// leads anywhere the robot is going.
struct GuidanceSeed {
    int robot = -1;
    int goal_cell = -1;         // the errand the seed was planned TOWARD
    BoundaryState root{-1, 0};  // the boundary it was rooted AT
    std::vector<Act> actions;   // the unconsumed action-slot suffix
};

struct LocalGuidanceInput {
    // Per robot, the boundary the search roots at. The CALLER reconciles committed actions
    // (see guidance_root); the bank does not guess at a robot's residual.
    std::vector<BoundaryState> roots;
    // Per robot, the CURRENT errand. -1 (no errand) is a value, not a hole.
    std::vector<int> goal_cell;
    // The refinement order: a permutation of 0..N-1. Not a hint -- the robot refined first
    // plans against everybody's seeds, and the one refined last plans against everybody's
    // refined paths, so the order IS part of the result and it may never be an accident.
    std::vector<int> order;
    // At most one seed per robot; a robot with no seed is planned from scratch.
    std::vector<GuidanceSeed> seeds;
    std::uint64_t task_generation = 0;
};

// Section 9.2. Every quantity names its unit, and the two closures are asserted, not hoped:
// a seed slot has exactly one fate, and a guidance path has exactly one provenance.
struct GuidanceStats {
    long long astar_expansions = 0;  // [nodes]
    long long deadline_cuts = 0;     // [cuts]
    long long node_cap_cuts = 0;     // [cuts]

    long long seed_slots_considered = 0;   // [action_slots]
    long long seed_slots_reused = 0;       // [action_slots]
    long long seed_slots_invalidated = 0;  // [action_slots]
    std::array<long long, kWarmStartCauseCount> warm_start_causes{};

    long long guidance_paths = 0;      // [paths]
    long long reused_paths = 0;        // [paths]
    long long replanned_paths = 0;     // [paths]
    long long terminal_hold_paths = 0; // [paths]

    bool closes() const {
        return seed_slots_considered == seed_slots_reused + seed_slots_invalidated &&
               guidance_paths == reused_paths + replanned_paths + terminal_hold_paths;
    }

    void merge_into(LllgTelemetry& out) const;
};

struct LocalGuidanceResult {
    // Indexed by robot id, exactly one per robot, each EXACTLY profile.guidance_horizon
    // steps long. A short path is a robot that vanishes as far as the reservation table is
    // concerned, so this mechanism does not produce one.
    std::vector<GuidancePath> paths;
    GuidanceStats stats;
};

class LocalGuidanceBank {
public:
    LocalGuidanceBank(GridView grid, SmallLllgProfile profile);

    // Throws std::invalid_argument on a ragged fleet or an order that is not a permutation.
    // That is a CALLER bug, not a warm-start cause: padding a short vector with a guessed
    // errand is exactly how a stale suffix survives a goal change.
    LocalGuidanceResult build(const LocalGuidanceInput& input, GoalDistance& dist,
                              const Deadline& deadline);

private:
    GridView grid_;
    SmallLllgProfile profile_;
    int cells_ = 0;
    GuidanceSearch search_;
};

}  // namespace atlas
