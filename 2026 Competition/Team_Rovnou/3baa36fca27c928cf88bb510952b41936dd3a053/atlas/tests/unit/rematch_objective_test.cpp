// RED -- A2. The exact integer objective J(A) and the fixed-cardinality eligibility gate (plan 7.2).
// Framework-FREE: stdlib + atlas headers only.
//
// A2 rematches unopened tasks over the SAME robots to dissolve predicted head-on holds (W0: 2.14% of
// every actionable robot-tick on room). This node owns the objective it minimizes and the gate that
// decides a candidate is a genuine win, not the already-NULL global-distance axis wearing a new name.
//
// The objective is exact integers only (no float anywhere): J = sum of pickup ETAs + total
// opposite-edge overlap (A0) + a switch tax per robot that left its old task. The gate is the
// load-bearing part: a swap is eligible ONLY when total head-on overlap STRICTLY falls AND J strictly
// falls, at identical cardinality and task multiset, with no opened task moved. A pure pickup-ETA
// improvement (overlap unchanged) is REJECTED -- that is the distance axis, and it is NULL.
#include <cstdio>
#include <unordered_set>
#include <vector>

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
using atlas::build_route_profile;
using atlas::ProfileStep;
using atlas::RematchState;
using atlas::rematch_eligible;
using atlas::rematch_objective_ticks;
using atlas::total_opposite_overlap;

ProfileStep move(int from, int to) { return ProfileStep{/*is_move=*/true, from, to}; }

AssignmentRouteProfile prof(int robot, int task, long long offset, int d,
                            const std::vector<ProfileStep>& steps) {
    return build_route_profile(robot, task, /*reachable=*/true, offset, d, steps);
}

// The shared 3-robot fixture. A: 0->1->2->3 (+), B: 3->2->1->0 (-), C: 0->1 (+). All d=3.
// A and B are exactly head-on on edge {1,2} for [3,6): overlap 3. A and C share {0,1} SAME
// direction (0). B and C share {0,1} but disjoint in time (0). Total opposite overlap = 3.
std::vector<AssignmentRouteProfile> three_robot_fixture() {
    return {prof(1, 100, 0, 3, {move(0, 1), move(1, 2), move(2, 3)}),
            prof(2, 200, 0, 3, {move(3, 2), move(2, 1), move(1, 0)}),
            prof(3, 300, 0, 3, {move(0, 1)})};
}

void test_total_opposite_overlap_is_the_exact_pair_sum() {
    const std::vector<AssignmentRouteProfile> p = three_robot_fixture();
    check(total_opposite_overlap(p) == 3,
          "only A vs B on edge {1,2} is head-on and overlapping ([3,6)=3); same-direction A/C and "
          "time-disjoint B/C add nothing -- the edge-keyed sum equals the A0 per-pair sum exactly");
}

void test_objective_is_pickup_plus_overlap_plus_switch_tax() {
    const std::vector<AssignmentRouteProfile> p = three_robot_fixture();
    // pickup = 9 + 9 + 3 = 21; overlap = 3. Base (no switches) = 24.
    check(rematch_objective_ticks(p, /*old_task=*/{}, /*switch_tax=*/50) == 24,
          "with no old_task the objective is pickup(21) + overlap(3) = 24, no switch tax applied");
    // One robot (task 200) differs from its old task 999; the other two are unchanged. tax = 50.
    check(rematch_objective_ticks(p, {100, 999, 300}, 50) == 24 + 50,
          "exactly one robot switched from a real old task (>=0), so one switch tax of 50 is added");
    // A robot whose old task is the sentinel -1 (it had none) is NOT a switch even if its task set.
    check(rematch_objective_ticks(p, {100, -1, 300}, 50) == 24,
          "old task -1 means the robot held nothing before: assigning it now is not a switch");
    // All three differ and all olds are real: three taxes.
    check(rematch_objective_ticks(p, {1, 2, 3}, 10) == 24 + 30,
          "three robots each left a real old task, so three switch taxes of 10 are added");
}

// Eligibility fixtures. Head-on pair: robot0 0->1 (+, [0,3)) and robot1 1->0 (-, offset 1 => [1,4))
// share edge {0,1} opposite for [1,3) = 2 ticks. A disjoint swap dissolves it to 0.
void test_eligibility_accepts_a_genuine_overlap_reduction() {
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1)}), prof(1, 200, 1, 3, {move(1, 0)})};
    before.assigned_task = {100, 200};  // overlap 2, pickup 3+4=7, J=9
    RematchState after;
    after.profiles = {prof(0, 200, 0, 3, {move(5, 6)}), prof(1, 100, 0, 3, {move(7, 8)})};
    after.assigned_task = {200, 100};   // overlap 0, pickup 3+3=6, J=6
    check(rematch_eligible(before, after, /*opened=*/{}),
          "overlap strictly falls 2->0, J strictly falls 9->6, cardinality and multiset fixed, no "
          "opened task -- this is the win A2 exists to make");
}

void test_eligibility_rejects_a_pure_pickup_improvement() {
    // Both states have ZERO overlap (disjoint edges). J falls only because pickup shrinks.
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1), move(1, 2)}),
                       prof(1, 200, 0, 3, {move(10, 11), move(11, 12)})};
    before.assigned_task = {100, 200};  // overlap 0, pickup 12
    RematchState after;
    after.profiles = {prof(0, 200, 0, 3, {move(0, 1)}), prof(1, 100, 0, 3, {move(10, 11)})};
    after.assigned_task = {200, 100};   // overlap 0, pickup 6
    check(!rematch_eligible(before, after, {}),
          "overlap is unchanged (0->0) so this is the global-distance axis, already NULL; the gate "
          "REJECTS a pickup-only improvement even though J fell 12->6 -- the load-bearing test");
}

void test_eligibility_rejects_a_tie_in_the_objective() {
    // Overlap strictly falls 2->0, but pickup rises to compensate exactly, so J ties 9->9.
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1)}), prof(1, 200, 1, 3, {move(1, 0)})};
    before.assigned_task = {100, 200};  // overlap 2, pickup 7, J=9
    RematchState after;
    after.profiles = {prof(0, 200, 0, 3, {move(5, 6), move(6, 7)}),
                      prof(1, 100, 0, 3, {move(7, 8)})};
    after.assigned_task = {200, 100};   // overlap 0, pickup 9, J=9
    check(!rematch_eligible(before, after, {}),
          "even with the overlap strictly gone, an objective TIE (9==9) keeps the incumbent: J must "
          "STRICTLY improve, and a tie is not an improvement");
}

void test_eligibility_rejects_a_cardinality_change() {
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1)}), prof(1, 200, 1, 3, {move(1, 0)}),
                       prof(2, 300, 0, 3, {move(20, 21)})};
    before.assigned_task = {100, 200, 300};  // 3 assigned, overlap 2
    RematchState after;
    after.profiles = {prof(0, 100, 0, 3, {move(5, 6)}), prof(1, 200, 0, 3, {move(7, 8)}),
                      build_route_profile(2, -1, /*reachable=*/false, 0, 3, {})};
    after.assigned_task = {100, 200, -1};    // only 2 assigned, overlap 0
    check(!rematch_eligible(before, after, {}),
          "the after-state dropped an assignment (3 -> 2). A rematch is a permutation of the SAME "
          "tasks over the SAME robots; a cardinality change is rejected even though overlap fell");
}

void test_eligibility_rejects_a_task_multiset_change() {
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1)}), prof(1, 200, 1, 3, {move(1, 0)}),
                       prof(2, 300, 0, 3, {move(20, 21)})};
    before.assigned_task = {100, 200, 300};  // overlap 2
    RematchState after;
    after.profiles = {prof(0, 100, 0, 3, {move(5, 6)}), prof(1, 200, 0, 3, {move(7, 8)}),
                      prof(2, 400, 0, 3, {move(20, 21)})};
    after.assigned_task = {100, 200, 400};   // task 300 replaced by 400, overlap 0
    check(!rematch_eligible(before, after, {}),
          "task 300 became 400: the multiset changed. Substituting one task for another is a "
          "scheduling decision, not a congestion rematch -- rejected despite the overlap drop");
}

void test_eligibility_rejects_moving_an_opened_task() {
    RematchState before;
    before.profiles = {prof(0, 100, 0, 3, {move(0, 1)}), prof(1, 200, 1, 3, {move(1, 0)}),
                       prof(2, 300, 0, 3, {move(20, 21)})};
    before.assigned_task = {100, 200, 300};  // robot0 holds opened task 100, overlap 2
    RematchState after;
    after.profiles = {prof(0, 200, 0, 3, {move(5, 6)}), prof(1, 100, 0, 3, {move(7, 8)}),
                      prof(2, 300, 0, 3, {move(20, 21)})};
    after.assigned_task = {200, 100, 300};   // task 100 moved robot0 -> robot1, overlap 0
    std::unordered_set<int> opened{100};
    check(!rematch_eligible(before, after, opened),
          "task 100 is opened (committed to its robot) yet the swap moved it robot0 -> robot1. An "
          "opened task is pinned; the move is rejected even though overlap and J both improve");
}

}  // namespace

int main() {
    test_total_opposite_overlap_is_the_exact_pair_sum();
    test_objective_is_pickup_plus_overlap_plus_switch_tax();
    test_eligibility_accepts_a_genuine_overlap_reduction();
    test_eligibility_rejects_a_pure_pickup_improvement();
    test_eligibility_rejects_a_tie_in_the_objective();
    test_eligibility_rejects_a_cardinality_change();
    test_eligibility_rejects_a_task_multiset_change();
    test_eligibility_rejects_moving_an_opened_task();

    if (failures != 0) {
        std::printf("rematch_objective_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("rematch_objective_test: OK\n");
    return 0;
}
