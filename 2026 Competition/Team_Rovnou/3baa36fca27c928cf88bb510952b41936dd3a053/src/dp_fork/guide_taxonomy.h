#pragma once

// Framework-free classifier for the serial guide-path build loop in
// planner.cpp (update_guide_paths_once_for_multistep). The shipped [GUIDELOG]
// line collapses that loop's two early-exit reasons into one deadline= flag:
// the loop breaks BOTH when the wall deadline is reached AND when a single
// update_traj() returns false, and both paths set gp_deadline=true. That hides
// which mechanism owns a supply gap (orz 90.28% / fulfill 87.46% guide supply):
//   - deadline break  => the fleet ran out of time; a guide-budget re-split can
//                        recover the untried tail.
//   - search failure   => one agent's A* failed and the loop dropped the rest;
//                        more time cannot fix a search that structurally fails,
//                        so the fix is a break-style change, not a re-split.
// This header carries the distinct reason plus the untried-agent count so the
// FWRB26 C5 consumer gate can pick the correct repair without guessing.

#include <algorithm>

namespace DPFork {
namespace GuideTaxonomy {

enum class BreakReason : int {
    kCompleted = 0,      // the loop reached every required agent
    kDeadline = 1,       // the wall deadline fired before the next agent
    kSearchFailure = 2,  // an update_traj() returned false; the tail was dropped
};

struct AttemptStats {
    int required = 0;    // agents in guide_order needing a fresh guide path
    int attempted = 0;   // update_traj() calls actually issued
    int succeeded = 0;   // update_traj() calls that returned true
    BreakReason reason = BreakReason::kCompleted;
};

// Agents that never received an attempt because the loop broke early. Under a
// search-failure break a large dropped count is the signature that a budget
// re-split cannot help, because the tail was abandoned rather than timed out.
inline int dropped(const AttemptStats& stats) {
    return std::max(0, stats.required - stats.attempted);
}

// update_traj() calls that were issued but returned false. In the serial loop
// this is at most one, because the loop breaks on the first failure.
inline int failed(const AttemptStats& stats) {
    return std::max(0, stats.attempted - stats.succeeded);
}

inline const char* reason_name(BreakReason reason) {
    switch (reason) {
        case BreakReason::kDeadline:
            return "deadline";
        case BreakReason::kSearchFailure:
            return "search_failure";
        case BreakReason::kCompleted:
            return "completed";
    }
    return "completed";
}

}  // namespace GuideTaxonomy
}  // namespace DPFork
