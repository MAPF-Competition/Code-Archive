// atlas::hindrance -- the pure reference next-step Hindrance H(i, u) arithmetic. See
// pibt_hindrance.h for the frozen contract and provenance (reference pibt.cpp:116-142,
// pibt-tiebreaking @ 36b2c28, MIT). Framework-FREE: stdlib + atlas headers only.
#include "joint/pibt_hindrance.h"

#include <vector>

#include "joint/small_goal_distance_snapshot.h"

namespace atlas {

int hindrance(int self_current_cell,
              const std::vector<HindranceNeighbor>& neighbors,
              int candidate_u,
              const SmallGoalDistanceSnapshot& snapshot) {
    // The OFFICIAL CODE expression anchors on each neighbour's OWN current cell and does
    // NOT read agent i's cell. The parameter stays in the signature so the paper/code
    // discrepancy (plan 3.2) is legible at the call site; it is deliberately unused here.
    (void)self_current_cell;

    int h = 0;
    for (const HindranceNeighbor& j : neighbors) {
        if (j.current_cell == candidate_u) continue;  // Q_from[j] != u: no self-dodge charge
        const int dj_u = snapshot.distance(j.goal_cell, candidate_u);
        const int dj_now = snapshot.distance(j.goal_cell, j.current_cell);
        // THE LITERAL OFFICIAL CODE EXPRESSION (plan 3.2): D->get(j,u) < D->get(j,Q_from[j]).
        // The frozen reference's DistTable returns a finite sentinel K=|V| for an unreachable
        // cell, so the raw `<` reproduces the reference in every case WITHOUT a reachability
        // guard, because kUnreachable and kNoGoal are large positive sentinels far above any
        // real distance:
        //   * candidate unreachable  (dj_u == K):    K < finite is false -> not charged;
        //   * neighbour cell unreach. (dj_now == K):  finite < K is TRUE -> charged;
        //   * both unreachable / no-goal:             K < K is false     -> not charged.
        // A both-reachable guard (dp_fork lacam_pibt.h's dj_c>=0 && dj_now>=0) would SUPPRESS
        // the second case and so diverge from the literal reference; it is deliberately absent.
        // The case cannot occur on a connected grid, but the golden contract pins the exact
        // expression, so the pathological case is charged, not silently dropped. STRICT `<`:
        // an equal distance is not a dodge.
        if (dj_u < dj_now) ++h;
    }
    return h;
}

bool hindrance_key_less(const HindranceRankKey& a, const HindranceRankKey& b) {
    // Lexicographic (primary, H, tie). No regret term, by design (see the header).
    if (a.primary != b.primary) return a.primary < b.primary;
    if (a.h != b.h) return a.h < b.h;
    return a.tie < b.tie;
}

}  // namespace atlas
