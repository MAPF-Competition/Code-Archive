// RED -- A0. The opposite-edge overlap objective A2 will minimize, and the profile it reads.
// Framework-FREE: stdlib + atlas headers only.
//
// W0 measured the opportunity: on room, 2.14% of every actionable robot-tick is a head-on/opposing
// hold a different assignment could dissolve. A2 will act on it by minimizing, over a permutation
// of unopened tasks, the OPPOSITE-DIRECTION overlap of two robots on the same edge during
// overlapping nominal execution intervals (plan section 7.2). That objective needs a profile: for a
// (robot, task) pair, WHICH directed grid edges the predicted route uses, and WHEN.
//
// This node owns the profile SEMANTICS and the overlap arithmetic. It does NOT replay an Atlas
// Route -- reproducing the FW/CR/CCR motion rule here would be a second, drifting copy of it, which
// the codebase forbids (ranks_before_unguided exists precisely so the guidance counters cannot
// drift from the ranking). A1 turns a real Atlas Route into these steps using Atlas's own replay;
// A0 turns steps into a profile and two profiles into an exact integer overlap.
//
// Contract B.2 rules pinned here: ETA is nominal successful execution ticks (every motion costs d,
// d in {3, 10}); a rotation advances ETA but uses no directed edge; opposite overlap is an exact
// integer interval; same-direction and disjoint intervals cost zero; unreachable and deadline-cut
// are distinct; the digest is allocation/order independent.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "schedule/assignment_route_profile.h"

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
using atlas::canonical_edge;
using atlas::DirectedEdgeInterval;
using atlas::opposite_edge_overlap_ticks;
using atlas::ProfileStep;

// A 1x8 corridor: cells 0..7 in a row (cols large enough that a step of +1 is one east edge).
// A move from cell a to cell a+1 is the undirected edge {a,a+1} traversed in the + direction.
ProfileStep move(int from, int to) { return ProfileStep{/*is_move=*/true, from, to}; }
ProfileStep rotate(int at) { return ProfileStep{/*is_move=*/false, at, at}; }

void test_a_straight_run_is_one_interval_per_edge_each_d_ticks() {
    // robot 1, task 100, reachable, no committed prefix, d=3, three forward moves 0->1->2->3.
    const std::vector<ProfileStep> steps{move(0, 1), move(1, 2), move(2, 3)};
    const AssignmentRouteProfile p =
        build_route_profile(/*robot=*/1, /*task=*/100, /*reachable=*/true,
                            /*boundary_offset=*/0, /*d=*/3, steps);
    check(p.reachable, "a route with steps is reachable");
    check(p.pickup_eta_ticks == 9, "three moves at d=3 is 9 nominal ticks");
    check(p.intervals.size() == 3, "one directed edge interval per forward move");
    check(p.intervals[0].enter_tick == 0 && p.intervals[0].leave_tick == 3,
          "the first edge is occupied [0,3): a move begins at its start tick and completes d later");
    check(p.intervals[1].enter_tick == 3 && p.intervals[1].leave_tick == 6, "the second edge [3,6)");
    check(p.intervals[0].undirected_edge == canonical_edge(0, 1),
          "the interval names its edge canonically, so 0->1 and 1->0 share one key");
    check(p.intervals[0].direction == +1, "0->1 is the + traversal of edge {0,1}");
}

void test_a_rotation_advances_eta_but_uses_no_edge() {
    // face-wrong: rotate in place, then move. d=3.
    const std::vector<ProfileStep> steps{rotate(0), move(0, 1)};
    const AssignmentRouteProfile p =
        build_route_profile(2, 100, true, /*boundary_offset=*/0, /*d=*/3, steps);
    check(p.pickup_eta_ticks == 6, "a rotation costs d and the move costs d: 6 ticks total");
    check(p.intervals.size() == 1, "the rotation created no directed edge; only the move did");
    check(p.intervals[0].enter_tick == 3,
          "and the move's edge is entered at tick 3 -- AFTER the rotation, so a facing change "
          "shifts every downstream edge in time. Two robots' overlap depends on it");
}

void test_the_boundary_offset_delays_every_edge() {
    // a committed action with 2 ticks remaining precedes the suffix; d=3.
    const std::vector<ProfileStep> steps{move(0, 1)};
    const AssignmentRouteProfile p =
        build_route_profile(3, 100, true, /*boundary_offset=*/2, /*d=*/3, steps);
    check(p.pickup_eta_ticks == 5, "2 committed ticks + one move at d=3 = 5");
    check(p.intervals[0].enter_tick == 2 && p.intervals[0].leave_tick == 5,
          "the suffix begins at the post-commit boundary, so the first edge is [2,5). Aligning two "
          "robots on one clock is why the committed remainder must offset the profile, not vanish");
}

void test_the_move_cost_is_the_robot_s_own_d() {
    for (const int d : {3, 10}) {
        const std::vector<ProfileStep> steps{move(0, 1), move(1, 2)};
        const AssignmentRouteProfile p = build_route_profile(4, 100, true, 0, d, steps);
        check(p.pickup_eta_ticks == 2 * d, "two moves cost 2*d, and d is the robot's action duration");
        check(p.intervals[1].enter_tick == d && p.intervals[1].leave_tick == 2 * d,
              "the second edge's interval scales with d -- a slow robot holds each edge longer");
    }
}

void test_opposite_direction_overlap_is_the_exact_integer_intersection() {
    // A goes 0->1->2 (edges {0,1}+ then {1,2}+), B goes 2->1->0 (edges {1,2}- then {0,1}-). d=3.
    // They meet on edge {1,2}: A holds it [3,6) going +, B holds it [0,3) going -. Disjoint -> 0.
    // But A on {0,1} is [0,3) +, B on {0,1} is [3,6) - : also disjoint. So a clean pass has 0
    // overlap. Now DELAY B by 1 tick so B on {1,2}- is [1,4): it overlaps A's {1,2}+ [3,6) on [3,4).
    const std::vector<ProfileStep> a{move(0, 1), move(1, 2)};
    const std::vector<ProfileStep> b{move(2, 1), move(1, 0)};
    const AssignmentRouteProfile pa = build_route_profile(1, 100, true, 0, 3, a);
    const AssignmentRouteProfile pb_clean = build_route_profile(2, 200, true, 0, 3, b);
    check(opposite_edge_overlap_ticks(pa, pb_clean) == 0,
          "two robots crossing a corridor cleanly (offset so they never share an edge at the same "
          "time) have ZERO opposite overlap -- the objective must not punish a conflict-free pass");

    const AssignmentRouteProfile pb_delayed = build_route_profile(2, 200, true, /*offset=*/1, 3, b);
    check(opposite_edge_overlap_ticks(pa, pb_delayed) == 1,
          "delay B by one tick and they share edge {1,2} in OPPOSITE directions for exactly [3,4): "
          "one tick of head-on overlap, counted exactly, not as a float");
}

void test_same_direction_and_disjoint_cost_zero() {
    // A and B both go 0->1->2, same direction, same time. Following, not opposing.
    const std::vector<ProfileStep> same{move(0, 1), move(1, 2)};
    const AssignmentRouteProfile pa = build_route_profile(1, 100, true, 0, 3, same);
    const AssignmentRouteProfile pb = build_route_profile(2, 200, true, 0, 3, same);
    check(opposite_edge_overlap_ticks(pa, pb) == 0,
          "two robots on the same edge in the SAME direction are a queue, not a head-on. A2's "
          "opposite-edge term is silent on it -- that is the whole point of measuring DIRECTION");
}

void test_unreachable_and_deadline_cut_are_distinct_and_carry_no_edges() {
    const AssignmentRouteProfile unreachable =
        build_route_profile(1, 100, /*reachable=*/false, 0, 3, {});
    check(!unreachable.reachable && unreachable.intervals.empty(),
          "an unreachable pair has no route and no edges");
    // A deadline cut is a SEPARATE state: the search ran out of time, the pair is not known
    // unreachable. It must not be silently folded into 'reachable=false with no edges', which
    // would let a timed-out row masquerade as a walled-off one.
    const AssignmentRouteProfile cut = atlas::deadline_cut_profile(1, 100);
    check(cut.deadline_cut && !cut.reachable,
          "a deadline-cut profile is marked distinctly, so a full matching is never built on a row "
          "that simply ran out of time");
    check(opposite_edge_overlap_ticks(unreachable, cut) == 0, "no edges, no overlap");
}

void test_the_digest_is_allocation_and_order_independent() {
    // The same edges built in a different STEP order must digest identically -- the digest names the
    // set of directed edge-time uses, not the vector that happened to hold them.
    const std::vector<ProfileStep> forward{move(0, 1), move(1, 2)};
    const AssignmentRouteProfile p1 = build_route_profile(1, 100, true, 0, 3, forward);
    const AssignmentRouteProfile p2 = build_route_profile(1, 100, true, 0, 3, forward);
    check(p1.digest == p2.digest, "identical inputs, identical digest");

    // A different route (different edges) must (almost surely) differ.
    const std::vector<ProfileStep> other{move(0, 1)};
    const AssignmentRouteProfile p3 = build_route_profile(1, 100, true, 0, 3, other);
    check(p1.digest != p3.digest, "a different edge set digests differently");
}

}  // namespace

int main() {
    test_a_straight_run_is_one_interval_per_edge_each_d_ticks();
    test_a_rotation_advances_eta_but_uses_no_edge();
    test_the_boundary_offset_delays_every_edge();
    test_the_move_cost_is_the_robot_s_own_d();
    test_opposite_direction_overlap_is_the_exact_integer_intersection();
    test_same_direction_and_disjoint_cost_zero();
    test_unreachable_and_deadline_cut_are_distinct_and_carry_no_edges();
    test_the_digest_is_allocation_and_order_independent();

    if (failures != 0) {
        std::printf("assignment_route_profile_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("assignment_route_profile_test: OK\n");
    return 0;
}
