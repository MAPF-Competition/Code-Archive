#pragma once
// THE REMATCH CANDIDATE GRAPH (A2). Framework-FREE: stdlib + atlas headers only.
//
// The fixed-cardinality congestion rematch optimizes an assignment over a SPARSE bipartite graph of
// (robot, task) edges -- not the dense robots x tasks product, which no bounded per-window solve
// could touch. This node builds that graph and NOTHING else. It is PURE: pickup_eta is an INPUT the
// caller already measured (A0/A1 own the route replay and its exact-integer ETA); reproducing route
// costs here would be a second, drifting copy of the motion rule the codebase forbids.
//
// Two invariants shape the edge set:
//   * the incumbent is NEVER pruned. A robot's own current task is always an edge, however far or
//     frozen, so the rematch can only IMPROVE on the scheduler's commitment, never silently drop it.
//     Its pickup_eta is sourced from the incumbent's own candidate entry -- the caller offers it like
//     any other candidate, keeping this node route-free.
//   * frozen tasks (opened + cooldown) may not be NEWLY assigned, so they are dropped as challengers
//     -- but a frozen task that IS a robot's incumbent is that robot's commitment and stays.
//
// Determinism is not decorative: the rematch must be reproducible, so the edge list is emitted in one
// stable total order (robot, then pickup_eta, then task) and challengers are pruned by that same key.
// No RNG, no hash-iteration order leaks into the output.
#include <algorithm>
#include <cstddef>
#include <map>
#include <unordered_set>
#include <vector>

namespace atlas {

// One (robot, task) candidate the caller offers, with the ETA it already measured. `reachable` false
// means no route exists; such a candidate is never an edge unless it is the robot's incumbent.
struct RematchCandidate {
    int robot = -1;
    int task = -1;
    long long pickup_eta = 0;
    bool reachable = false;
};

// One edge kept in the sparse graph the rematch solves over.
struct CandidateEdge {
    int robot = -1;
    int task = -1;
    long long pickup_eta = 0;
};

// The stable total order the graph is emitted in and challengers are pruned by: nearer ETA first,
// ties broken by ascending task id. Same key used for BOTH so "the keep_k nearest" and "the output
// order" cannot disagree.
inline bool candidate_edge_less(const CandidateEdge& a, const CandidateEdge& b) {
    if (a.robot != b.robot) return a.robot < b.robot;
    if (a.pickup_eta != b.pickup_eta) return a.pickup_eta < b.pickup_eta;
    return a.task < b.task;
}

// Append one robot `r`'s edges: its incumbent (always, if offered) plus its keep_k nearest reachable,
// non-frozen challengers. `rows` are the candidate indices belonging to r; `inc` is r's incumbent (or
// -1). Kept small and separate so build_candidate_graph reads as pure grouping + ordering.
inline void select_robot_edges(int r, int inc, const std::vector<RematchCandidate>& candidates,
                               const std::vector<std::size_t>& rows,
                               const std::unordered_set<int>& frozen_tasks, int keep_k,
                               std::vector<CandidateEdge>& out) {
    bool have_incumbent = false;
    CandidateEdge incumbent_edge;
    std::vector<CandidateEdge> challengers;
    for (const std::size_t idx : rows) {
        const RematchCandidate& c = candidates[idx];
        if (inc != -1 && c.task == inc) {
            // The incumbent is always kept; on a duplicate offer keep the first for stability.
            if (!have_incumbent) {
                incumbent_edge = CandidateEdge{r, c.task, c.pickup_eta};
                have_incumbent = true;
            }
            continue;
        }
        if (!c.reachable) continue;                     // no route: never a challenger edge
        if (frozen_tasks.count(c.task) != 0) continue;  // frozen: may not be newly assigned
        challengers.push_back(CandidateEdge{r, c.task, c.pickup_eta});
    }
    std::sort(challengers.begin(), challengers.end(), candidate_edge_less);
    const std::size_t cap = keep_k > 0 ? static_cast<std::size_t>(keep_k) : 0;
    const std::size_t keep = std::min(challengers.size(), cap);
    if (have_incumbent) out.push_back(incumbent_edge);
    for (std::size_t k = 0; k < keep; ++k) out.push_back(challengers[k]);
}

// Build the sparse candidate edge list. For each ELIGIBLE robot: its incumbent (if offered as a
// candidate) is always an edge, plus up to keep_k nearest REACHABLE, non-frozen challengers by
// pickup_eta. Unreachable and frozen challengers are dropped. Output is sorted deterministically by
// (robot, pickup_eta, task). `incumbent_task` and `eligible` are per-robot, indexed by robot id.
inline std::vector<CandidateEdge> build_candidate_graph(
    const std::vector<RematchCandidate>& candidates,
    const std::vector<int>& incumbent_task,
    const std::vector<char>& eligible,
    const std::unordered_set<int>& frozen_tasks,
    int keep_k) {
    const auto eligible_of = [&](int r) {
        return r >= 0 && static_cast<std::size_t>(r) < eligible.size() && eligible[r] != 0;
    };
    const auto incumbent_of = [&](int r) {
        return (r >= 0 && static_cast<std::size_t>(r) < incumbent_task.size()) ? incumbent_task[r] : -1;
    };

    // Group eligible robots' candidate indices. std::map keeps robots in ascending id order so the
    // per-robot work -- and thus the whole result -- is deterministic before the final sort.
    std::map<int, std::vector<std::size_t>> by_robot;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const int r = candidates[i].robot;
        if (eligible_of(r)) by_robot[r].push_back(i);
    }

    std::vector<CandidateEdge> out;
    for (const auto& kv : by_robot)
        select_robot_edges(kv.first, incumbent_of(kv.first), candidates, kv.second, frozen_tasks, keep_k, out);

    std::sort(out.begin(), out.end(), candidate_edge_less);
    return out;
}

}  // namespace atlas
