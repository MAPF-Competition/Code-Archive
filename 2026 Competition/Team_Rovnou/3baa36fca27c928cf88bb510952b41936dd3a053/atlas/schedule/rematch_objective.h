#pragma once
// THE FIXED-CARDINALITY REMATCH OBJECTIVE (A2). Framework-FREE: stdlib + atlas headers only.
//
// A2 rematches UNOPENED tasks over the SAME robots to dissolve the head-on holds A0/A1 measured (W0:
// 2.14% of every actionable robot-tick on room). This header owns two things and nothing else: the
// exact integer objective J the search minimizes, and the eligibility gate that decides a candidate
// permutation is a genuine congestion win rather than the already-NULL global-distance axis.
//
//   * J is INTEGER TICKS end to end (plan's B.2 rule): sum of pickup ETAs + total opposite-edge
//     overlap (A0's exact per-pair term) + a switch tax per robot that abandoned a real old task. No
//     float appears in any sum, comparison, or tax, and no order-dependent tie-break exists -- every
//     quantity is a commutative integer add.
//   * the gate's load-bearing rule is STRICT overlap descent. A move that only shortens pickup ETA at
//     unchanged head-on overlap IS the global-distance axis, which is NULL; folding it in here would
//     let A2 relabel a dead lever as a win. So overlap must strictly fall, J must strictly fall, and
//     a tie keeps the incumbent. Cardinality, task multiset, and every opened task are held fixed --
//     a rematch permutes the same tasks over the same robots and never touches a committed pickup.
//
// The gate deliberately excludes the switch tax from its J comparison: its job is to prove the swap
// reduces congestion at non-worsening ETA. The churn penalty is a generator-side knob (it shapes
// which candidates are proposed), not a correctness gate, and no switch_tax is in scope here.
#include <cstddef>
#include <map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "schedule/assignment_route_profile.h"

namespace atlas {

// Total head-on overlap of an assignment: A0's per-pair opposite-edge overlap summed over every
// unordered pair. EDGE-KEYED -- intervals bucket by their undirected edge and only intervals that
// share an edge are ever compared. Complexity O(E + sum_e k_e^2), k_e = intervals on edge e; when no
// two profiles share an edge this is linear, never the all-pairs full-interval double loop. (A
// std::map keeps bucket iteration order-stable; integer addition is commutative so the total is
// deterministic regardless.) This equals sum_{i<j} opposite_edge_overlap_ticks(p_i, p_j) exactly:
// every cross-profile interval pair on a shared edge is visited once, same-profile pairs never.
inline long long total_opposite_overlap(const std::vector<AssignmentRouteProfile>& profiles) {
    std::map<long long, std::vector<std::pair<int, DirectedEdgeInterval>>> by_edge;
    for (std::size_t pi = 0; pi < profiles.size(); ++pi) {
        for (const DirectedEdgeInterval& e : profiles[pi].intervals) {
            by_edge[e.undirected_edge].emplace_back(static_cast<int>(pi), e);
        }
    }
    long long total = 0;
    for (const auto& kv : by_edge) {
        const std::vector<std::pair<int, DirectedEdgeInterval>>& v = kv.second;
        for (std::size_t a = 0; a < v.size(); ++a) {
            for (std::size_t b = a + 1; b < v.size(); ++b) {
                if (v[a].first == v[b].first) continue;                        // same profile: no pair
                if (v[a].second.direction == v[b].second.direction) continue;  // same way: a queue
                const long long lo = std::max(v[a].second.enter_tick, v[b].second.enter_tick);
                const long long hi = std::min(v[a].second.leave_tick, v[b].second.leave_tick);
                if (hi > lo) total += hi - lo;                                  // exact integer overlap
            }
        }
    }
    return total;
}

// J(A) = sum pickup ETA + total opposite overlap + switch tax. `old_task[i]` is robot i's previous
// task (< 0 == it held none, so assigning it now is NOT a switch); a switch is a real old task that
// differs from the profile's task_id. old_task shorter than profiles simply taxes fewer robots.
inline long long rematch_objective_ticks(const std::vector<AssignmentRouteProfile>& profiles,
                                         const std::vector<int>& old_task, long long switch_tax) {
    long long j = 0;
    for (const AssignmentRouteProfile& p : profiles) j += p.pickup_eta_ticks;
    j += total_opposite_overlap(profiles);
    for (std::size_t i = 0; i < profiles.size() && i < old_task.size(); ++i) {
        if (old_task[i] >= 0 && profiles[i].task_id != old_task[i]) j += switch_tax;
    }
    return j;
}

// One assignment state the gate compares. `assigned_task` is parallel to `profiles`: robot i holds
// task assigned_task[i], or < 0 if it holds none. It is the authority for cardinality/multiset/opened
// (the profiles carry geometry; this carries the decision), so the two are checked, never conflated.
struct RematchState {
    std::vector<AssignmentRouteProfile> profiles;
    std::vector<int> assigned_task;
};

// Number of robots holding a real task (the assignment's cardinality).
inline int assigned_count(const std::vector<int>& assigned_task) {
    int n = 0;
    for (const int t : assigned_task) {
        if (t >= 0) ++n;
    }
    return n;
}

// Multiset of held tasks as task -> count; the unassigned sentinel (< 0) is excluded.
inline std::map<int, int> task_multiset(const std::vector<int>& assigned_task) {
    std::map<int, int> m;
    for (const int t : assigned_task) {
        if (t >= 0) ++m[t];
    }
    return m;
}

// The eligibility gate (plan 7.2). Eligible ONLY when ALL hold; a tie in either strict test keeps the
// incumbent. See the file header for WHY the switch tax is excluded from the J comparison here.
inline bool rematch_eligible(const RematchState& before, const RematchState& after,
                             const std::unordered_set<int>& opened_tasks) {
    // A rematch permutes tasks over a FIXED robot set; a different length is a different problem.
    if (before.assigned_task.size() != after.assigned_task.size()) return false;

    // Fixed cardinality and fixed task multiset: the swap may neither drop/add an assignment nor
    // substitute one task for another (that is scheduling, not a congestion rematch).
    if (assigned_count(before.assigned_task) != assigned_count(after.assigned_task)) return false;
    if (task_multiset(before.assigned_task) != task_multiset(after.assigned_task)) return false;

    // No opened task moved: an opened task is committed to its robot. Pin it in BOTH directions --
    // it may neither leave its robot nor arrive on another.
    for (std::size_t i = 0; i < before.assigned_task.size(); ++i) {
        const int b = before.assigned_task[i];
        const int a = after.assigned_task[i];
        if (b >= 0 && opened_tasks.count(b) != 0 && a != b) return false;
        if (a >= 0 && opened_tasks.count(a) != 0 && b != a) return false;
    }

    // STRICT overlap descent is the load-bearing rule: unchanged overlap == the NULL distance axis.
    if (!(total_opposite_overlap(after.profiles) < total_opposite_overlap(before.profiles)))
        return false;

    // And the objective must strictly improve (switch tax excluded, see header). A tie keeps the
    // incumbent -- a permutation that does not strictly beat J is not worth the churn.
    if (!(rematch_objective_ticks(after.profiles, {}, 0) <
          rematch_objective_ticks(before.profiles, {}, 0)))
        return false;

    return true;
}

}  // namespace atlas
