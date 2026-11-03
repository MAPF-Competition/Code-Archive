// RED -- A2's deterministic integer min-cost assignment solver. Framework-FREE: stdlib + atlas only.
//
// A2's fixed-cardinality congestion rematch reassigns a bounded set of robots to a bounded set of
// unopened tasks to minimize A0's opposite-edge overlap. The rematch itself is an integer min-cost
// assignment: rows are robots, cols are candidate tasks, cost[r][c] is the objective delta of giving
// robot r task c, and BLOCKED marks a (robot, task) that must never be chosen (unreachable, or a
// task already claimed). This node owns ONLY that solver -- a real O(n^3) Kuhn-Munkres over integer
// costs -- and NOTHING about the objective or the routes.
//
// Contract pinned here: the result minimizes total real cost; a BLOCKED edge is NEVER selected; a
// row with no reachable column returns -1 while every other row is still assigned; among equal-cost
// optima the LOWEST column index wins, so ten identical calls return one identical assignment; the
// arithmetic is integer end to end (no float, no RNG). The oracle is brute force over permutations;
// the implementation must NOT brute-force.
#include <algorithm>
#include <cstdio>
#include <numeric>
#include <vector>

#include "schedule/integer_hungarian.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::integer_hungarian_min_assignment;

using Matrix = std::vector<std::vector<long long>>;

// A blocked sentinel far outside the small test cost range [0..3], so no real cost ever equals it.
constexpr long long BLK = 1000000000LL;

// Total real cost of an assignment: sum of the chosen cells, skipping unassigned (-1) rows.
long long total_of(const Matrix& cost, const std::vector<int>& asg) {
    long long s = 0;
    for (std::size_t r = 0; r < asg.size(); ++r)
        if (asg[r] >= 0) s += cost[r][static_cast<std::size_t>(asg[r])];
    return s;
}

// Brute-force min-cost of a FULL assignment (every row assigned a distinct column) over all
// permutations. The test oracle only -- never how the solver works.
long long brute_min_full(const Matrix& cost, int n) {
    std::vector<int> perm(n);
    std::iota(perm.begin(), perm.end(), 0);
    long long best = BLK;  // no cell reaches this in the enumerated range
    do {
        long long s = 0;
        for (int r = 0; r < n; ++r) s += cost[r][static_cast<std::size_t>(perm[r])];
        best = std::min(best, s);
    } while (std::next_permutation(perm.begin(), perm.end()));
    return best;
}

bool columns_distinct_and_in_range(const std::vector<int>& asg, int m) {
    std::vector<bool> seen(m, false);
    for (int c : asg) {
        if (c < 0 || c >= m) return false;
        if (seen[c]) return false;
        seen[c] = true;
    }
    return true;
}

// Enumerate EVERY n x n matrix with entries in {0,1,2,3}; the solver's total cost must equal the
// brute-force minimum on all of them (sizes 1x1, 2x2, 3x3). No cell is blocked here (BLK != 0..3).
void test_matches_brute_force_on_every_small_matrix() {
    for (int n : {1, 2, 3}) {
        const int cells = n * n;
        long long combos = 1;
        for (int i = 0; i < cells; ++i) combos *= 4;
        for (long long code = 0; code < combos; ++code) {
            Matrix cost(n, std::vector<long long>(n));
            long long x = code;
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c) {
                    cost[r][c] = x % 4;
                    x /= 4;
                }
            const std::vector<int> asg = integer_hungarian_min_assignment(cost, BLK);
            if (!(static_cast<int>(asg.size()) == n)) {
                check(false, "assignment has one entry per row");
                return;
            }
            if (!columns_distinct_and_in_range(asg, n)) {
                check(false, "a full square assignment uses distinct in-range columns");
                return;
            }
            if (total_of(cost, asg) != brute_min_full(cost, n)) {
                check(false, "solver total cost equals brute-force minimum on every small matrix");
                return;
            }
        }
    }
    check(true, "matches brute force for all 1x1, 2x2, 3x3 matrices over {0,1,2,3}");
}

// The greedy pick for row 0 is blocked, so the solver must detour. A blocked cell must never appear.
void test_a_blocked_edge_is_never_selected() {
    // Row 0's only legal column is 1 (col 0 is blocked though it would be the cheap greedy pick).
    // Row 1 would greedily take col 0, but the sole conflict-free legal matching is {0->1, 1->0}.
    const Matrix cost{
        {BLK, 10},
        {1, 2},
    };
    const std::vector<int> asg = integer_hungarian_min_assignment(cost, BLK);
    check(asg == std::vector<int>({1, 0}),
          "the blocked greedy cell forces the only legal matching {row0->col1, row1->col0}");
    check(cost[0][static_cast<std::size_t>(asg[0])] != BLK && cost[1][static_cast<std::size_t>(asg[1])] != BLK,
          "no selected cell is a blocked edge");
}

// Two columns of equal cost: the LOWER index must win, and the result must be byte-identical across
// repeated calls (no RNG, no iteration-order drift).
void test_ties_break_by_lowest_column_deterministically() {
    const Matrix single{{5, 5}};  // one agent, two equal-cost tasks
    const std::vector<int> a1 = integer_hungarian_min_assignment(single, BLK);
    check(a1 == std::vector<int>({0}), "equal-cost columns -> the lowest column index is chosen");

    // Ten identical calls on a matrix riddled with ties must all return the same vector.
    const Matrix tied{
        {2, 2, 2},
        {2, 2, 2},
        {2, 2, 2},
    };
    const std::vector<int> first = integer_hungarian_min_assignment(tied, BLK);
    bool stable = true;
    for (int i = 0; i < 10; ++i)
        stable = stable && (integer_hungarian_min_assignment(tied, BLK) == first);
    check(stable, "ten identical calls return one identical assignment");
    check(columns_distinct_and_in_range(first, 3), "the tie-broken assignment is still a valid matching");
}

// 2 agents x 4 tasks: the solver must pick the two min-cost non-conflicting tasks.
void test_rectangular_picks_two_min_cost_tasks() {
    const Matrix cost{
        {1, 8, 8, 8},  // row 0 cheapest at col 0
        {8, 8, 2, 8},  // row 1 cheapest at col 2
    };
    const std::vector<int> asg = integer_hungarian_min_assignment(cost, BLK);
    check(asg == std::vector<int>({0, 2}), "2x4 picks the two cheapest non-conflicting columns");
    check(total_of(cost, asg) == 3, "their total cost is 1 + 2 = 3");

    // A version where both rows want the same cheapest column, so one must detour.
    const Matrix contend{
        {1, 2, 8, 8},
        {1, 8, 3, 8},
    };
    const std::vector<int> asg2 = integer_hungarian_min_assignment(contend, BLK);
    check(total_of(contend, asg2) == 3,
          "when both want col 0, min total is {row0->col1(2), row1->col0(1)} = 3");
    check(columns_distinct_and_in_range(asg2, 4), "the contended assignment uses distinct columns");
}

// An all-blocked row returns -1 for that agent, while the others are still assigned.
void test_all_blocked_row_returns_minus_one() {
    const Matrix cost{
        {BLK, BLK, BLK},  // row 0 has no reachable task
        {5, BLK, BLK},    // row 1 only col 0
        {BLK, 7, BLK},    // row 2 only col 1
    };
    const std::vector<int> asg = integer_hungarian_min_assignment(cost, BLK);
    check(asg == std::vector<int>({-1, 0, 1}),
          "the walled-off row is -1, the other two get their sole reachable task");
    // The -1 row must not consume col 0 or col 1 that a reachable row needs.
    check(total_of(cost, asg) == 12, "only the two real edges 5 + 7 count toward the total");
}

// A single row whose only cell is blocked returns -1: no phantom assignment to a forbidden task.
void test_lone_blocked_cell_is_minus_one() {
    const Matrix cost{{BLK}};
    const std::vector<int> asg = integer_hungarian_min_assignment(cost, BLK);
    check(asg == std::vector<int>({-1}), "a 1x1 blocked matrix assigns nothing");
}

}  // namespace

int main() {
    test_matches_brute_force_on_every_small_matrix();
    test_a_blocked_edge_is_never_selected();
    test_ties_break_by_lowest_column_deterministically();
    test_rectangular_picks_two_min_cost_tasks();
    test_all_blocked_row_returns_minus_one();
    test_lone_blocked_cell_is_minus_one();

    if (failures != 0) {
        std::printf("integer_hungarian_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("integer_hungarian_test: OK\n");
    return 0;
}
