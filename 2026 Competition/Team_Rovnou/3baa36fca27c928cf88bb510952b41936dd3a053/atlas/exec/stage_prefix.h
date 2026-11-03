#pragma once
// atlas::staged_motion_prefix -- what a robot actually gets to DO this window.
//
// The staged queue carries MOTIONS ONLY. That is the framework's own semantics, not
// a simplification: the simulator normalises W and NA out of a plan before it checks
// the queue writeback (normalize_plan_actions), so a planned wait occupies no room in
// the queue, and the executor re-certifies EVERY robot's queue-front on EVERY tick --
// a robot whose next motion is unsafe is STOPped and waits. The yield is produced by
// the certificate at execution time; it does not have to be carried in the plan.
//
// WHY THIS FUNCTION EXISTS. The staging rule used to stop at the first planned W:
//
//     for (Act a : rollout) { if (!is_motion(a)) break; prefix.push_back(a); }
//
// so a robot that had to yield ONCE was staged NOTHING, and an empty queue does not
// mean "wait one action" -- it means "stand still until the next plan arrives", i.e.
// the whole 10-tick window. In a crowded fleet most robots yield at least once, so
// most robots stood still. MEASURED on fulfill-2500: 865 of 2500 robots got any
// motion in a window, and the fleet was staged 0.65 motions per robot per window
// against the ~3.3 a 10-tick window can execute with 3-tick actions.
//
// Dropping the W instead of stopping at it is EXACTLY equivalent geometrically: W
// changes neither location nor orientation, so the motion subsequence, executed from
// the same start, visits the same states in the same order. The rollout's predicted
// end state is unchanged. Only the timing moves, and timing is the executor's job.
#include <vector>

#include "core/action.h"

namespace atlas {

// The motions of `rollout`, in order, up to `max_motions` (<= 0 means all of them).
// A planned W/NA is SKIPPED, never a truncation point.
inline std::vector<Act> staged_motion_prefix(const std::vector<Act>& rollout,
                                             int max_motions) {
    std::vector<Act> prefix;
    for (const Act a : rollout) {
        if (!is_motion(a)) continue;
        if (max_motions > 0 && static_cast<int>(prefix.size()) >= max_motions) break;
        prefix.push_back(a);
    }
    return prefix;
}

}  // namespace atlas
