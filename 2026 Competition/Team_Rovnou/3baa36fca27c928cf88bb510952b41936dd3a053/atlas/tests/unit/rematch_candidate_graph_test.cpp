// RED -- A2 candidate graph. The SPARSE (robot,task) edge set the fixed-cardinality rematch solves
// over. Framework-FREE: stdlib + atlas headers only.
//
// The rematch does not re-derive routes: pickup_eta is an INPUT the caller already measured (A0/A1
// own route replay). This node only PRUNES the dense product of robots x tasks down to the edges
// worth optimizing: for each eligible robot, its own incumbent (always -- dropping it would let the
// rematch abandon a commitment) plus the keep_k nearest reachable, non-frozen challengers. Frozen
// tasks (opened + cooldown) may not be newly assigned, so they are dropped -- EXCEPT a robot's own
// incumbent, which is never taken away from it. The output is a stable total order so two runs on
// the same inputs emit byte-identical edge lists.
#include <cstdio>
#include <unordered_set>
#include <vector>

#include "schedule/rematch_candidate_graph.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::build_candidate_graph;
using atlas::CandidateEdge;
using atlas::RematchCandidate;

RematchCandidate cand(int robot, int task, long long eta, bool reachable) {
    return RematchCandidate{robot, task, eta, reachable};
}

// Does the edge list carry an edge for (robot, task)?
bool has_edge(const std::vector<CandidateEdge>& edges, int robot, int task) {
    for (const CandidateEdge& e : edges)
        if (e.robot == robot && e.task == task) return true;
    return false;
}

int edges_for_robot(const std::vector<CandidateEdge>& edges, int robot) {
    int n = 0;
    for (const CandidateEdge& e : edges)
        if (e.robot == robot) ++n;
    return n;
}

void test_incumbent_is_always_an_edge_even_when_far() {
    // Robot 0's incumbent (task 100) has a FAR pickup_eta (1000), larger than three near challengers.
    // With keep_k=2 the two nearest challengers are kept -- but the incumbent must survive regardless
    // of distance, or the rematch could silently strip the commitment the scheduler already made.
    const std::vector<RematchCandidate> candidates{
        cand(0, 100, 1000, true),  // incumbent, far
        cand(0, 10, 5, true), cand(0, 11, 6, true), cand(0, 12, 7, true)};
    const std::vector<int> incumbent{100};
    const std::vector<char> eligible{1};
    const std::unordered_set<int> frozen;

    const std::vector<CandidateEdge> edges = build_candidate_graph(candidates, incumbent, eligible, frozen, 2);
    check(has_edge(edges, 0, 100), "the incumbent is an edge even though its ETA dwarfs the challengers'");
    check(has_edge(edges, 0, 10) && has_edge(edges, 0, 11), "the two NEAREST challengers are kept");
    check(!has_edge(edges, 0, 12), "the third-nearest challenger is beyond keep_k and dropped");
    check(edges_for_robot(edges, 0) == 3, "incumbent + keep_k=2 challengers = 3 edges");
}

void test_keep_k_bounds_the_non_incumbent_edges() {
    // No incumbent (-1). Five reachable challengers, keep_k=2: at most two non-incumbent edges.
    const std::vector<RematchCandidate> candidates{
        cand(0, 20, 1, true), cand(0, 21, 2, true), cand(0, 22, 3, true),
        cand(0, 23, 4, true), cand(0, 24, 5, true)};
    const std::vector<int> incumbent{-1};
    const std::vector<char> eligible{1};
    const std::unordered_set<int> frozen;

    const std::vector<CandidateEdge> edges = build_candidate_graph(candidates, incumbent, eligible, frozen, 2);
    check(edges_for_robot(edges, 0) == 2, "keep_k=2 caps a robot with no incumbent at two edges");
    check(has_edge(edges, 0, 20) && has_edge(edges, 0, 21), "the two smallest-ETA challengers win");
    check(!has_edge(edges, 0, 22) && !has_edge(edges, 0, 23) && !has_edge(edges, 0, 24),
          "the three larger-ETA challengers are pruned");
}

void test_frozen_excludes_challengers_but_keeps_the_incumbent() {
    // Task 100 is BOTH the incumbent AND frozen (it was just opened this window). Task 30 is a frozen
    // challenger. Task 31 is free. Frozen means "may not be NEWLY assigned" -- so 30 is out, but 100
    // is the robot's own commitment and stays.
    const std::vector<RematchCandidate> candidates{
        cand(0, 100, 50, true), cand(0, 30, 5, true), cand(0, 31, 6, true)};
    const std::vector<int> incumbent{100};
    const std::vector<char> eligible{1};
    const std::unordered_set<int> frozen{100, 30};

    const std::vector<CandidateEdge> edges = build_candidate_graph(candidates, incumbent, eligible, frozen, 5);
    check(has_edge(edges, 0, 100), "a frozen task that IS the incumbent is still an edge");
    check(!has_edge(edges, 0, 30), "a frozen NON-incumbent challenger is excluded");
    check(has_edge(edges, 0, 31), "a non-frozen challenger passes");
}

void test_unreachable_candidate_never_becomes_an_edge() {
    const std::vector<RematchCandidate> candidates{
        cand(0, 40, 5, false),  // nearer, but no route
        cand(0, 41, 6, true)};
    const std::vector<int> incumbent{-1};
    const std::vector<char> eligible{1};
    const std::unordered_set<int> frozen;

    const std::vector<CandidateEdge> edges = build_candidate_graph(candidates, incumbent, eligible, frozen, 5);
    check(!has_edge(edges, 0, 40), "an unreachable candidate is dropped even though it is nearer");
    check(has_edge(edges, 0, 41), "the reachable candidate is the only edge");
    check(edges_for_robot(edges, 0) == 1, "exactly one edge survives");
}

void test_ineligible_robot_contributes_no_edges() {
    // Robot 0 eligible, robot 1 NOT. Robot 1's candidates -- including its incumbent -- yield nothing.
    const std::vector<RematchCandidate> candidates{
        cand(0, 60, 5, true), cand(1, 61, 4, true), cand(1, 70, 1, true)};
    const std::vector<int> incumbent{-1, 70};   // robot 1's incumbent is 70
    const std::vector<char> eligible{1, 0};     // robot 1 is ineligible
    const std::unordered_set<int> frozen;

    const std::vector<CandidateEdge> edges = build_candidate_graph(candidates, incumbent, eligible, frozen, 5);
    check(edges_for_robot(edges, 1) == 0, "an ineligible robot contributes no edges, not even its incumbent");
    check(has_edge(edges, 0, 60), "the eligible robot still contributes");
}

void test_output_order_is_deterministic_and_byte_identical() {
    // Deliberately unsorted, interleaved robots. Output must sort by (robot, pickup_eta, task).
    const std::vector<RematchCandidate> candidates{
        cand(1, 15, 9, true), cand(0, 12, 7, true), cand(1, 16, 3, true),
        cand(0, 13, 7, true),  // tie on eta with an earlier-robot edge -> broken by task
        cand(0, 11, 2, true)};
    const std::vector<int> incumbent{-1, -1};
    const std::vector<char> eligible{1, 1};
    const std::unordered_set<int> frozen;

    const std::vector<CandidateEdge> a = build_candidate_graph(candidates, incumbent, eligible, frozen, 5);
    const std::vector<CandidateEdge> b = build_candidate_graph(candidates, incumbent, eligible, frozen, 5);

    check(a.size() == b.size(), "two calls emit the same number of edges");
    bool identical = a.size() == b.size();
    for (std::size_t i = 0; identical && i < a.size(); ++i)
        identical = a[i].robot == b[i].robot && a[i].task == b[i].task && a[i].pickup_eta == b[i].pickup_eta;
    check(identical, "repeated calls are byte-identical -- no RNG, no hash-order leak");

    // Verify the exact total order: robot asc, then pickup_eta asc, then task asc.
    bool sorted = true;
    for (std::size_t i = 1; i < a.size(); ++i) {
        const CandidateEdge& p = a[i - 1];
        const CandidateEdge& q = a[i];
        const bool ok = p.robot < q.robot ||
                        (p.robot == q.robot && (p.pickup_eta < q.pickup_eta ||
                                                (p.pickup_eta == q.pickup_eta && p.task <= q.task)));
        if (!ok) sorted = false;
    }
    check(sorted, "edges are ordered by (robot, pickup_eta, task)");
    // Concretely: robot 0's edges come first, and within robot 0 the eta=7 tie breaks 12 before 13.
    check(a.size() == 5, "all five reachable candidates fit under keep_k=5");
    check(a[0].robot == 0 && a[0].task == 11, "robot 0, smallest eta first");
    check(a[1].task == 12 && a[2].task == 13, "the eta=7 tie breaks by ascending task id (12 before 13)");
    check(a[3].robot == 1 && a[3].task == 16, "robot 1's smaller-eta edge precedes its larger one");
    check(a[4].robot == 1 && a[4].task == 15, "and robot 1's eta=9 edge is last");
}

}  // namespace

int main() {
    test_incumbent_is_always_an_edge_even_when_far();
    test_keep_k_bounds_the_non_incumbent_edges();
    test_frozen_excludes_challengers_but_keeps_the_incumbent();
    test_unreachable_candidate_never_becomes_an_edge();
    test_ineligible_robot_contributes_no_edges();
    test_output_order_is_deterministic_and_byte_identical();

    if (failures != 0) {
        std::printf("rematch_candidate_graph_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("rematch_candidate_graph_test: OK\n");
    return 0;
}
