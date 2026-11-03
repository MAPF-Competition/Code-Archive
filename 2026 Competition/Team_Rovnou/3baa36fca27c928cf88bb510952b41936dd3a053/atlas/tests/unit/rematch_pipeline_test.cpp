// A2 INTEGRATION -- the WHOLE fixed-cardinality congestion rematch pipeline on one deterministic
// room-like head-on. Framework-FREE: stdlib + atlas headers only. This TU builds nothing new: it
// COMPOSES the four independently-authored A2 components end to end and proves they fit without API
// drift. The fixture is constructed so the eligible winning permutation STRICTLY reduces total
// opposite-edge overlap (plan 7.2) -- the entire point of A2 -- not merely shortens ETA (the NULL
// global-distance axis the objective gate is built to reject).
//
// The head-on: a 1-wide corridor, cells 0..5. Robot 0 sits at cell 0, its incumbent errand at cell 5;
// robot 1 sits at cell 5, its incumbent errand at cell 0. The incumbent assignment drives them the
// full length of the corridor in OPPOSITE directions; starting from opposite ends they cross at the
// MIDDLE edge {2,3} during the same [6,9) window -> exactly d=3 ticks of head-on overlap (A0's exact
// integer term). Swapping the two errands parks each robot on its own doorstep: zero moves, zero
// overlap. Robot 2 runs an off-corridor errand (cells 100..102) that never shares an edge and is held
// fixed, so cardinality and the task multiset are preserved through the rematch.
#include <cstdio>
#include <unordered_set>
#include <vector>

#include "schedule/assignment_route_profile.h"
#include "schedule/congestion_reassignment_batch.h"
#include "schedule/integer_hungarian.h"
#include "schedule/rematch_candidate_graph.h"
#include "schedule/rematch_objective.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::AssignmentRouteProfile;
using atlas::build_candidate_graph;
using atlas::CandidateEdge;
using atlas::CongestionReassignmentBatch;
using atlas::ProfileStep;
using atlas::RematchCandidate;
using atlas::RematchState;

ProfileStep mstep(int from, int to) { return ProfileStep{/*is_move=*/true, from, to}; }

const int kD = 3;                 // every robot's action duration (contract B.2 allows {3,10})
const int kRobots = 3;
const int kBlocked = 1000000000;  // cost sentinel for an absent (robot,task) edge; > any real cost

// The fixture's ground-truth routes, keyed by (robot, task). Hand-made ProfileSteps: A0/A1 own the
// real replay, so an integration test hand-writes the geometry it wants to exercise. An empty route
// means the robot is already standing on the errand (zero moves, zero edges, zero overlap).
std::vector<ProfileStep> route_steps(int robot, int task) {
    if (robot == 0 && task == 100) return {mstep(0, 1), mstep(1, 2), mstep(2, 3), mstep(3, 4), mstep(4, 5)};
    if (robot == 1 && task == 200) return {mstep(5, 4), mstep(4, 3), mstep(3, 2), mstep(2, 1), mstep(1, 0)};
    if (robot == 2 && task == 300) return {mstep(100, 101), mstep(101, 102)};
    if (robot == 0 && task == 200) return {};  // robot 0 already at cell 0
    if (robot == 1 && task == 100) return {};  // robot 1 already at cell 5
    return {};
}

AssignmentRouteProfile profile(int robot, int task) {
    return atlas::build_route_profile(robot, task, /*reachable=*/true, /*boundary_offset=*/0, kD,
                                      route_steps(robot, task));
}

// The sealed incumbent background: robot r -> its committed task. Used both as the "before" state and
// as the background the cost's linearized overlap term is measured against.
std::vector<AssignmentRouteProfile> incumbent_profiles() {
    return {profile(0, 100), profile(1, 200), profile(2, 300)};
}

// The linearized opposite-overlap term of giving robot `task`: A0's exact head-on overlap of that
// candidate route against every OTHER robot's frozen incumbent. This is the sealed-background
// approximation the plan permits -- the candidate is priced against the assignment it would join.
long long background_overlap(int robot, int task, const std::vector<AssignmentRouteProfile>& inc) {
    const AssignmentRouteProfile cand = profile(robot, task);
    long long bg = 0;
    for (int r2 = 0; r2 < kRobots; ++r2)
        if (r2 != robot) bg += atlas::opposite_edge_overlap_ticks(cand, inc[r2]);
    return bg;
}

// Index of `value` in the sorted-unique key vector (dense row/col index for the cost matrix). The
// candidate graph speaks raw robot/task ids; the Hungarian speaks dense 0..k indices. Nothing in
// either component bridges the two, so the integration layer builds this map -- see the report.
int index_of(const std::vector<int>& keys, int value) {
    for (std::size_t i = 0; i < keys.size(); ++i)
        if (keys[i] == value) return static_cast<int>(i);
    return -1;
}

void collect_sorted_unique(std::vector<int>& keys, int value) {
    for (const int k : keys)
        if (k == value) return;
    keys.push_back(value);
    std::sort(keys.begin(), keys.end());
}

void test_pipeline_swaps_the_head_on_and_the_batch_closes() {
    const std::vector<AssignmentRouteProfile> inc = incumbent_profiles();
    const std::vector<int> old_assignment{100, 200, 300};  // per robot; all UNOPENED

    // 1. CANDIDATE GRAPH. Each robot offers its incumbent plus the swap challenger; robot 2 offers
    //    only its incumbent. All reachable, nothing frozen. keep_k large enough to keep every edge.
    const std::vector<RematchCandidate> candidates{
        {0, 100, 15, true}, {0, 200, 0, true},   // robot 0: far incumbent + doorstep challenger
        {1, 200, 15, true}, {1, 100, 0, true},   // robot 1: far incumbent + doorstep challenger
        {2, 300, 6, true},                        // robot 2: off-corridor incumbent, no challenger
    };
    const std::vector<int> incumbent_task{100, 200, 300};
    const std::vector<char> eligible{1, 1, 1};
    const std::unordered_set<int> frozen_tasks;
    const std::vector<CandidateEdge> edges =
        build_candidate_graph(candidates, incumbent_task, eligible, frozen_tasks, /*keep_k=*/4);
    check(edges.size() == 5, "the candidate graph keeps all five offered (robot,task) edges");

    // 2. INTEGER COST MATRIX over the candidate edges. cost = pickup_eta + linearized overlap; absent
    //    (robot,task) cells are BLOCKED. Rows/cols are dense indices derived from the edge id space.
    std::vector<int> row_robot, col_task;
    for (const CandidateEdge& e : edges) {
        collect_sorted_unique(row_robot, e.robot);
        collect_sorted_unique(col_task, e.task);
    }
    check(row_robot.size() == 3 && col_task.size() == 3, "3 robots x 3 candidate tasks -> a 3x3 solve");

    std::vector<std::vector<long long>> cost(row_robot.size(),
                                             std::vector<long long>(col_task.size(), kBlocked));
    for (const CandidateEdge& e : edges) {
        const int r = index_of(row_robot, e.robot);
        const int c = index_of(col_task, e.task);
        cost[r][c] = e.pickup_eta + background_overlap(e.robot, e.task, inc);
    }
    // The swap columns cost 0 (doorstep, no head-on); the incumbent head-on columns cost 18 (eta 15 +
    // 3 overlap at the middle crossing). The solver must pick the swap, not the incumbent it started from.
    check(cost[index_of(row_robot, 0)][index_of(col_task, 100)] == 18, "robot0->task100 = 15 eta + 3 overlap");
    check(cost[index_of(row_robot, 0)][index_of(col_task, 200)] == 0, "robot0->task200 doorstep is free");

    const std::vector<int> assign = atlas::integer_hungarian_min_assignment(cost, kBlocked);
    check(assign.size() == 3, "one column decision per robot row");

    // Map the Hungarian's dense COLUMN answer back to raw TASK ids per robot -- the objective and the
    // batch both speak task ids, the solver speaks columns. That translation is the integration seam.
    std::vector<int> winning_task(kRobots, -1);
    for (std::size_t row = 0; row < assign.size(); ++row) {
        if (assign[row] < 0) continue;
        winning_task[row_robot[row]] = col_task[assign[row]];
    }
    check(winning_task == (std::vector<int>{200, 100, 300}),
          "the min-cost permutation is the SWAP: robot0<-task200, robot1<-task100, robot2 unchanged");
    check(winning_task != old_assignment, "the pipeline chose a permutation that differs from the incumbent");

    // 3. WINNING-PERMUTATION PROFILES, then the objective + eligibility gate.
    std::vector<AssignmentRouteProfile> after_profiles;
    for (int robot = 0; robot < kRobots; ++robot)
        after_profiles.push_back(profile(robot, winning_task[robot]));

    const RematchState before{inc, old_assignment};
    const RematchState after{after_profiles, winning_task};
    const std::unordered_set<int> opened_tasks;  // every task is unopened -> all are movable

    const long long before_overlap = atlas::total_opposite_overlap(before.profiles);
    const long long after_overlap = atlas::total_opposite_overlap(after.profiles);
    check(before_overlap == 3, "the incumbent head-on is 3 ticks of opposite-edge overlap (middle crossing)");
    check(after_overlap == 0, "the swap dissolves it entirely");
    check(after_overlap < before_overlap, "STRICT overlap descent -- the load-bearing A2 rule");

    check(atlas::rematch_objective_ticks(after.profiles, {}, 0) <
              atlas::rematch_objective_ticks(before.profiles, {}, 0),
          "J strictly falls: the swap wins on ETA AND overlap together");
    check(atlas::rematch_eligible(before, after, opened_tasks),
          "the gate ratifies the swap: fixed cardinality, same multiset, no opened task moved, "
          "strict overlap and J descent");

    // 4. THE BATCH -- assert it is a legal whole-vector transition the scheduler MAY publish.
    CongestionReassignmentBatch batch;
    batch.proposed_assignment = winning_task;
    batch.releases = atlas::tasks_released(old_assignment, winning_task);
    batch.claims = atlas::tasks_claimed(old_assignment, winning_task);
    batch.objective_before = before_overlap;
    batch.objective_after = after_overlap;
    batch.complete = true;
    check(batch_closes(old_assignment, batch, opened_tasks),
          "the batch closes: releases/claims balance, multiset preserved, opened tasks pinned");
    check(batch.objective_after < batch.objective_before,
          "and the closed batch REDUCES overlap -- the pipeline's whole reason to exist");
}

}  // namespace

int main() {
    test_pipeline_swaps_the_head_on_and_the_batch_closes();
    if (failures != 0) {
        std::printf("rematch_pipeline_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("rematch_pipeline_test: OK\n");
    return 0;
}
