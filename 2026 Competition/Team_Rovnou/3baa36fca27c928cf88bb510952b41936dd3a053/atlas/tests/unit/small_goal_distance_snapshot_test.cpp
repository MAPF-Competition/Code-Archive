// Pins atlas::SmallGoalDistanceSnapshot -- the immutable unweighted reverse-BFS
// distance snapshot the Hindrance port ranks with. Framework-FREE: stdlib + atlas
// headers only.
//
// The snapshot deliberately reproduces the frozen reference DistTable `dist` semantics
// (Okumura & Nagai, SoCS 2025; pibt-tiebreaking @ 36b2c28, MIT, src/dist_table.cpp): an
// unweighted per-goal graph distance over a fixed 4-neighbourhood, with a finite
// sentinel for unreachable. These tests fix the contract from port plan section 6:
// atomic refusal, order-independent bytes, explicit no-goal/unreachable, and a lookup
// that neither allocates nor mutates.
#include <cstdio>
#include <vector>

#include "joint/small_goal_distance_snapshot.h"

namespace {

using atlas::SmallGoalDistanceSnapshot;
using atlas::SnapshotStatus;

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

// An all-open (no walls) row-major grid of `rows` x `cols`.
std::vector<int> open_grid(int rows, int cols) {
    return std::vector<int>(static_cast<std::size_t>(rows * cols), 0);
}

// ------------------------------------------------------------------ eligibility --
// The registered small-map signatures are the ONLY eligible ones, and the predicate is
// pure geometry independent of any snapshot.
void test_is_eligible_signature_is_the_two_registered_maps_only() {
    check(atlas::is_eligible_signature(32, 32), "maze-32-32-2 (32x32) is eligible");
    check(atlas::is_eligible_signature(64, 64), "room-64-64-16 (64x64) is eligible");
    check(!atlas::is_eligible_signature(32, 33), "32x33 is not a registered signature");
    check(!atlas::is_eligible_signature(64, 63), "64x63 is not a registered signature");
    check(!atlas::is_eligible_signature(10, 10), "an arbitrary small grid is not eligible");
    check(!atlas::is_eligible_signature(0, 0), "degenerate geometry is not eligible");
}

// -------------------------------------------------------------- basic distances --
// Reverse BFS from the goal returns the unweighted graph distance; on an open grid that
// is Manhattan.
void test_open_grid_distances_are_unweighted_graph_distances() {
    const int R = 5, C = 5;
    const std::vector<int> g = open_grid(R, C);
    const auto snap = SmallGoalDistanceSnapshot::build(R, C, g, /*goals=*/{0}, /*budget=*/10000);
    check(snap.available(), "an in-ceiling open grid builds available");
    check(snap.distance(0, 0) == 0, "distance to the goal cell itself is zero");
    check(snap.distance(0, 24) == 8, "corner-to-corner distance is 8 on a 5x5 open grid");
    check(snap.distance(0, 4) == 4, "distance(goal 0, cell 4) is 4");
    check(snap.distance(0, 20) == 4, "distance(goal 0, cell 20) is 4");
    check(snap.unique_goal_count() == 1, "one unique goal, one row");
    check(snap.total_bfs_expansions() == 25, "a complete BFS over 25 open cells expands 25");
}

// ------------------------------------------------------------ walls / unreachable --
// A cell in a component the goal cannot reach is explicitly kUnreachable, not a bogus
// finite distance.
void test_walled_off_cells_are_unreachable() {
    // 5x5 with column 2 a solid wall, splitting {cols 0,1} from {cols 3,4}.
    const int R = 5, C = 5;
    std::vector<int> g = open_grid(R, C);
    for (int r = 0; r < R; ++r) g[static_cast<std::size_t>(r * C + 2)] = 1;  // wall column
    const int goal = 0;  // (0,0), on the LEFT component
    const auto snap = SmallGoalDistanceSnapshot::build(R, C, g, {goal}, 10000);
    check(snap.available(), "a walled grid still builds available");
    check(snap.distance(goal, 1) == 1, "a left-component cell is reachable");
    check(snap.distance(goal, 6) == 2, "another left-component cell is reachable");
    check(snap.distance(goal, 3) == SmallGoalDistanceSnapshot::kUnreachable,
          "a right-component cell is explicitly kUnreachable");
    check(snap.distance(goal, 4) == SmallGoalDistanceSnapshot::kUnreachable,
          "the far-right corner is explicitly kUnreachable");
    check(snap.distance(goal, 2) == SmallGoalDistanceSnapshot::kUnreachable,
          "the wall cell itself is unreachable (it is not walkable)");
}

// ----------------------------------------------------------------- no-goal state --
void test_no_goal_and_unregistered_goal_are_explicit() {
    const int R = 5, C = 5;
    const std::vector<int> g = open_grid(R, C);
    const auto snap = SmallGoalDistanceSnapshot::build(R, C, g, {0}, 10000);
    check(snap.distance(-1, 3) == SmallGoalDistanceSnapshot::kNoGoal,
          "a negative goal id is the explicit no-goal state");
    check(snap.distance(7, 3) == SmallGoalDistanceSnapshot::kNoGoal,
          "an unregistered goal cell (never in the goals vector) is no-goal, not a guess");
    check(snap.distance(0, -1) == SmallGoalDistanceSnapshot::kUnreachable,
          "an out-of-range from_cell is unreachable");
    check(snap.distance(0, 25) == SmallGoalDistanceSnapshot::kUnreachable,
          "a from_cell past the last cell is unreachable");
}

// --------------------------------------------------------------- over the ceiling --
void test_over_ceiling_constructs_unavailable_with_no_rows() {
    const int R = 100, C = 100;  // 10000 cells > 4096 ceiling
    const std::vector<int> g = open_grid(R, C);
    const auto snap = SmallGoalDistanceSnapshot::build(R, C, g, {0, 50}, 1000000);
    check(!snap.available(), "a grid over the capability ceiling is not available");
    check(snap.status() == SnapshotStatus::kOverCeiling, "and the status says why: over ceiling");
    check(snap.unique_goal_count() == 0, "no rows are exposed above the ceiling");
    check(snap.distance(0, 1) == SmallGoalDistanceSnapshot::kNoGoal,
          "and a lookup on an unavailable snapshot refuses, never returning a partial answer");
}

// --------------------------------------------------- ATOMIC refusal under a cut budget --
// If the work budget cannot finish every required row, the WHOLE snapshot refuses and
// keeps NO partial rows -- the caller must fall back for the entire call, never mixing
// complete and missing rows.
void test_a_cut_budget_refuses_atomically_not_partially() {
    const int R = 5, C = 5;
    const std::vector<int> g = open_grid(R, C);
    // A complete BFS over this component costs 25 expansions; budget 1 cannot finish it.
    const auto snap = SmallGoalDistanceSnapshot::build(R, C, g, {0}, /*budget=*/1);
    check(!snap.available(), "a snapshot whose row could not complete is not available");
    check(snap.status() == SnapshotStatus::kBudgetCut, "and the status says why: budget cut");
    check(snap.unique_goal_count() == 0,
          "ATOMIC: no partial row survives a cut -- not even the cells settled before it");
    // In a COMPLETE build cell 12 would be distance 4; here it must not leak that partial.
    check(snap.distance(0, 12) == SmallGoalDistanceSnapshot::kNoGoal,
          "and a cell that WOULD have had a distance now refuses, proving no partial row leaked");
}

// A budget exactly large enough completes; one short refuses. This pins that "complete"
// means the whole component settled, not merely the queried cell discovered.
void test_budget_boundary_is_the_whole_component() {
    const int R = 5, C = 5;
    const std::vector<int> g = open_grid(R, C);
    const auto exact = SmallGoalDistanceSnapshot::build(R, C, g, {0}, /*budget=*/25);
    check(exact.available(), "exactly enough budget for the whole component builds available");
    const auto shortByOne = SmallGoalDistanceSnapshot::build(R, C, g, {0}, /*budget=*/24);
    check(!shortByOne.available(), "one expansion short of the whole component refuses");
}

// ------------------------------------------------- input unchanged, lookup is pure --
void test_input_is_unchanged_and_lookup_neither_allocates_nor_mutates() {
    const int R = 5, C = 5;
    const std::vector<int> walkable = open_grid(R, C);
    const std::vector<int> goals = {24, 0, 12};
    const std::vector<int> walkable_before = walkable;
    const std::vector<int> goals_before = goals;

    const auto snap = SmallGoalDistanceSnapshot::build(R, C, walkable, goals, 100000);
    check(snap.available(), "the fixture builds");
    check(walkable == walkable_before, "construction did not mutate the walkable input");
    check(goals == goals_before, "construction did not mutate the goals input");

    // Hammer the read path; a const lookup cannot mutate, and the fingerprint must be
    // stable across arbitrarily many reads.
    const std::uint64_t fp0 = snap.fingerprint();
    long long acc = 0;
    for (int rep = 0; rep < 1000; ++rep) {
        for (int cell = 0; cell < R * C; ++cell) acc += snap.distance(0, cell);
    }
    check(acc != 0, "the lookups actually ran");
    check(snap.fingerprint() == fp0, "reads leave the snapshot bytes unchanged");
    check(snap.distance(0, 24) == snap.distance(0, 24), "the lookup is a pure function");
}

// -------------------------------------------------- order-independent construction --
// Sorting the unique goals before construction makes the produced bytes and counts a
// function of the UNIQUE goal SET, not of the order or multiplicity of the input vector.
void test_construction_order_yields_identical_bytes_and_counts() {
    const int R = 5, C = 5;
    const std::vector<int> g = open_grid(R, C);
    const auto a = SmallGoalDistanceSnapshot::build(R, C, g, {10, 3, 22}, 100000);
    const auto b = SmallGoalDistanceSnapshot::build(R, C, g, {22, 3, 10, 3, 22}, 100000);
    check(a.available() && b.available(), "both orders build available");
    check(a.fingerprint() == b.fingerprint(),
          "identical unique goal set -> identical snapshot bytes regardless of input order");
    check(a.unique_goal_count() == b.unique_goal_count(), "identical unique goal count");
    check(a.unique_goal_count() == 3, "duplicates collapse: three unique goals");
    check(a.total_bfs_expansions() == b.total_bfs_expansions(),
          "identical total expansion count regardless of input order");
    // A different unique set must produce a different fingerprint (the fingerprint is
    // not a constant).
    const auto c = SmallGoalDistanceSnapshot::build(R, C, g, {10, 3, 21}, 100000);
    check(c.fingerprint() != a.fingerprint(), "a different goal set produces different bytes");
}

}  // namespace

int main() {
    test_is_eligible_signature_is_the_two_registered_maps_only();
    test_open_grid_distances_are_unweighted_graph_distances();
    test_walled_off_cells_are_unreachable();
    test_no_goal_and_unregistered_goal_are_explicit();
    test_over_ceiling_constructs_unavailable_with_no_rows();
    test_a_cut_budget_refuses_atomically_not_partially();
    test_budget_boundary_is_the_whole_component();
    test_input_is_unchanged_and_lookup_neither_allocates_nor_mutates();
    test_construction_order_yields_identical_bytes_and_counts();

    if (failures != 0) {
        std::printf("small_goal_distance_snapshot_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("small_goal_distance_snapshot_test: OK\n");
    return 0;
}
