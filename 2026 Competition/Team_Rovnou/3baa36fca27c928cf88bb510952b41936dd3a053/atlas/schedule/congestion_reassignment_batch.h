#pragma once
// THE CONGESTION REASSIGNMENT BATCH (A2, closure check). Framework-FREE: stdlib + atlas headers only.
//
// A2 proposes a WHOLE-VECTOR rematch: over a permutation of UNOPENED tasks it moves task ownership
// between robots to dissolve the predicted head-on overlap A0/A1 measure. The scheduler may publish
// such a proposal only if it is a LEGAL transition of the current assignment; otherwise the rematch
// would leak, duplicate, or steal a task. This node owns that legality test and NOTHING else. It
// changes no assignment -- it decides whether one MAY be published as a single atomic batch.
//
// A cycle of length >= 3 (A gives to B, B to C, C to A) is ONE transition, not a chain of pairwise
// swaps: there is no intermediate legal state, so the batch is validated and applied whole. That is
// why releases and claims are declared as multisets over the batch, and every task that changed
// owner must appear once in each -- a pairwise view would double-book the middle of the cycle.
//
// Legality (batch_closes), comparing old_assignment[r] to proposed_assignment[r] per robot r:
//   * robots align 1:1 (same vector length);
//   * cardinality fixed: an identical number of assigned (non -1) slots;
//   * multiset preserved: the assigned task ids are a permutation of the old ones -- a
//     fixed-cardinality rematch can only REDISTRIBUTE the tasks it already holds, inventing none and
//     dropping none;
//   * opened tasks are immovable: a task the executor has begun keeps its EXACT robot;
//   * releases/claims balance: the declared releases and claims each equal, as a multiset, the set
//     of tasks that actually changed owner -- once released, once claimed, nothing spurious.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace atlas {

// A proposed fixed-cardinality reassignment, computed against one assignment snapshot. It carries the
// A0 head-on overlap before and after so a caller can reject a rematch that does not actually help.
struct CongestionReassignmentBatch {
    long long source_snapshot_id = 0;         // the assignment snapshot this batch was computed against
    std::uint64_t old_assignment_digest = 0;  // identity of that snapshot; a stale batch is rejected upstream
    std::vector<int> proposed_assignment;     // per robot: task id or -1
    std::vector<int> releases;                // task ids released this batch (each left a robot)
    std::vector<int> claims;                  // task ids claimed this batch (each arrived at a robot)
    long long objective_before = 0, objective_after = 0;  // A0 opposite-edge overlap, before vs after
    bool complete = false;                    // the search finished within budget (else best-effort)
};

// Two int vectors hold the same MULTISET. Sorted copies compared elementwise: deterministic, integer,
// no RNG. Copies (by value) so the caller's vectors are untouched.
inline bool same_multiset(std::vector<int> x, std::vector<int> y) {
    if (x.size() != y.size()) return false;
    std::sort(x.begin(), x.end());
    std::sort(y.begin(), y.end());
    return x == y;
}

// The assigned (non -1) task ids of an assignment, in slot order. Its size is the cardinality.
inline std::vector<int> assigned_tasks(const std::vector<int>& assignment) {
    std::vector<int> out;
    for (const int t : assignment) {
        if (t != -1) out.push_back(t);
    }
    return out;
}

// No opened task moved: a task the executor has begun (in `opened_tasks`) must keep its exact robot.
// The multiset check guarantees the task set is preserved, so pinning each opened task to its old
// robot is enough -- it cannot then reappear elsewhere.
inline bool opened_tasks_pinned(const std::vector<int>& old_assignment,
                                const std::vector<int>& proposed,
                                const std::unordered_set<int>& opened_tasks) {
    for (std::size_t r = 0; r < old_assignment.size(); ++r) {
        const int was = old_assignment[r];
        if (was != -1 && opened_tasks.count(was) != 0 && proposed[r] != was) return false;
    }
    return true;
}

// Task ids that LEFT a robot: old[r] is assigned and the robot's task changed. With the multiset
// preserved this multiset equals tasks_claimed; the declared releases/claims must both match it.
inline std::vector<int> tasks_released(const std::vector<int>& old_assignment,
                                       const std::vector<int>& proposed) {
    std::vector<int> out;
    for (std::size_t r = 0; r < old_assignment.size(); ++r) {
        if (old_assignment[r] != -1 && proposed[r] != old_assignment[r]) out.push_back(old_assignment[r]);
    }
    return out;
}

// Task ids that ARRIVED at a robot: proposed[r] is assigned and the robot's task changed.
inline std::vector<int> tasks_claimed(const std::vector<int>& old_assignment,
                                      const std::vector<int>& proposed) {
    std::vector<int> out;
    for (std::size_t r = 0; r < old_assignment.size(); ++r) {
        if (proposed[r] != -1 && proposed[r] != old_assignment[r]) out.push_back(proposed[r]);
    }
    return out;
}

// True iff the batch is a legal whole-vector transition of `old_assignment` given the opened set.
inline bool batch_closes(const std::vector<int>& old_assignment,
                         const CongestionReassignmentBatch& batch,
                         const std::unordered_set<int>& opened_tasks) {
    const std::vector<int>& proposed = batch.proposed_assignment;
    if (old_assignment.size() != proposed.size()) return false;  // robots must align 1:1

    const std::vector<int> old_tasks = assigned_tasks(old_assignment);
    const std::vector<int> new_tasks = assigned_tasks(proposed);
    if (old_tasks.size() != new_tasks.size()) return false;      // cardinality fixed
    if (!same_multiset(old_tasks, new_tasks)) return false;      // multiset preserved (a permutation)

    if (!opened_tasks_pinned(old_assignment, proposed, opened_tasks)) return false;

    // Every task that changed owner is released once and claimed once; nothing spurious in either.
    if (!same_multiset(batch.releases, tasks_released(old_assignment, proposed))) return false;
    if (!same_multiset(batch.claims, tasks_claimed(old_assignment, proposed))) return false;
    return true;
}

}  // namespace atlas
