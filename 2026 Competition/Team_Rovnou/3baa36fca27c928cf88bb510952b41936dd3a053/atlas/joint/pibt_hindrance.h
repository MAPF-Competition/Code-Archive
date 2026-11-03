#pragma once
// atlas::hindrance -- the pure reference next-step Hindrance H(i, u) arithmetic for the
// small-map PIBT tie-breaking port. Framework-FREE: standard library + atlas headers.
//
// PROVENANCE. Reproduced from the frozen reference (Okumura & Nagai, SoCS 2025;
// repository HirokiNagai-39/pibt-tiebreaking, MIT, commit
// 36b2c28b3f0fcdcbb9824b6556207c7552a5e461, src/pibt.cpp lines 116-142). This module is
// the arithmetic ONLY: it changes no ranking that ships. It computes H against an
// immutable SmallGoalDistanceSnapshot and never touches a live/mutable distance cache.
#include <vector>

#include "joint/small_goal_distance_snapshot.h"

namespace atlas {

// A neighbour agent exactly as the Hindrance formula reads it: the cell it currently
// occupies and the goal it is heading to. `goal_cell < 0` means it has no goal.
//
// The CALLER identifies these -- the reference charges only agents standing on a cell
// orthogonally ADJACENT to agent i's current cell (max four). This module does the
// arithmetic over whatever ordered list the caller supplies and enforces no adjacency
// itself, keeping it a pure function of its inputs.
struct HindranceNeighbor {
    int current_cell = -1;
    int goal_cell = -1;
};

// H(i, u): the reference next-step Hindrance for candidate cell `u`.
//
// FROZEN CONTRACT (the OFFICIAL CODE expression, reference pibt.cpp:137):
//
//   H = count over neighbour agents j of:
//         ( current_cell(j) != u )                              // Q_from[j] != u
//       AND ( dist(goal_j, u) < dist(goal_j, current_cell(j)) ) // strict improvement
//
//   This is the LITERAL official code expression. The reference DistTable returns a finite
//   sentinel K=|V| for an unreachable cell, and the port's snapshot mirrors that with a large
//   positive kUnreachable/kNoGoal, so the bare `<` reproduces the reference exactly: a step to
//   an unreachable cell (K < finite) is never charged, both-unreachable / no-goal (K < K) is
//   never charged, but a reachable step while the neighbour's OWN cell is unreachable
//   (finite < K) IS charged. Equal distance is NOT charged (strict <). No both-reachable guard
//   is applied -- that would suppress the finite<K case and diverge from the pinned expression
//   (it cannot occur on a connected grid; see pibt_hindrance.cpp). `current_cell(j) != u`
//   means: if the candidate IS the neighbour's own current cell, do not charge a failed dodge.
//
// `self_current_cell` is agent i's own current cell. The typeset paper (Algorithm 2)
// anchors the comparison on THIS cell -- dist(goal_j, u) < dist(goal_j, self_current_cell)
// -- but the OFFICIAL CODE, and therefore this function, anchors on each neighbour's OWN
// current cell and does NOT read self_current_cell. The paper/code discrepancy is pinned
// in pibt_hindrance_test; see port plan section 3.2. The parameter is kept in the
// signature so the discrepancy is legible at every call site.
//
// No allocation on this path: it iterates the supplied list and indexes the snapshot.
int hindrance(int self_current_cell,
              const std::vector<HindranceNeighbor>& neighbors,
              int candidate_u,
              const SmallGoalDistanceSnapshot& snapshot);

// The ported Hindrance ranking key: (primary, H, tie), compared lexicographically, with
// NO regret term.
//   primary -- the robot's own primary distance to its goal (lower is better);
//   h       -- this module's H for the candidate cell (lower is better: fewer dodges);
//   tie     -- the existing deterministic (robot, step, cell) tie value.
//
// BYTE-EQUIVALENCE WITH THE REFERENCE BINARY'S HINDRANCE ARM IS NOT CLAIMED. That arm
// (SWITCH_ORDER=2 with num_regret_sampling=0) sorts by (distance, H, stale_R, random):
// its third key still carries a cross-tick regret value that is reset only when regret
// sampling is on (port plan section 3.2). This key has no R term at all, by design.
struct HindranceRankKey {
    int primary = 0;
    int h = 0;
    long long tie = 0;
};

// Strict weak ordering for HindranceRankKey: lexicographic (primary, h, tie).
bool hindrance_key_less(const HindranceRankKey& a, const HindranceRankKey& b);

}  // namespace atlas
