// Pins atlas::hindrance -- the pure reference next-step Hindrance H(i, u) arithmetic.
// Framework-FREE: stdlib + atlas headers only.
//
// PROVENANCE. The formula is reproduced from the frozen reference (Okumura & Nagai,
// SoCS 2025; pibt-tiebreaking @ 36b2c28, MIT, src/pibt.cpp:116-142). These tests pin the
// OFFICIAL CODE expression as the production contract, and pin the paper/code
// discrepancy (plan section 3.2) so it can never be silently swapped.
//
// All fixtures use a 5x5 grid, cell = r*5 + c:
//     r\c  0  1  2  3  4
//     0    0  1  2  3  4
//     1    5  6  7  8  9
//     2   10 11 12 13 14
//     3   15 16 17 18 19
//     4   20 21 22 23 24
#include <cstdio>
#include <vector>

#include "joint/pibt_hindrance.h"
#include "joint/small_goal_distance_snapshot.h"

namespace {

using atlas::hindrance;
using atlas::HindranceNeighbor;
using atlas::HindranceRankKey;
using atlas::SmallGoalDistanceSnapshot;

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

std::vector<int> open_grid(int rows, int cols) {
    return std::vector<int>(static_cast<std::size_t>(rows * cols), 0);
}

SmallGoalDistanceSnapshot build_open(const std::vector<int>& goals) {
    return SmallGoalDistanceSnapshot::build(5, 5, open_grid(5, 5), goals, /*budget=*/100000);
}

// The TYPESET-PAPER expression: it anchors the comparison on agent i's OWN current cell.
// This exists ONLY here, to demonstrate the discrepancy. It is deliberately NOT a
// production path -- the paper variant may never be silently substituted (plan 3.2).
int hindrance_paper_typeset(int self_current_cell,
                            const std::vector<HindranceNeighbor>& neighbors,
                            int candidate_u,
                            const SmallGoalDistanceSnapshot& snap) {
    int h = 0;
    for (const auto& j : neighbors) {
        if (j.current_cell == candidate_u) continue;
        const int dj_u = snap.distance(j.goal_cell, candidate_u);
        const int dj_self = snap.distance(j.goal_cell, self_current_cell);
        // Same literal K-sentinel semantics as the production function, only anchored on agent
        // i's own cell (the typeset-paper variant). No reachability guard.
        if (dj_u < dj_self) ++h;
    }
    return h;
}

// -------------------------------------------------- (1) reference dodge fixture --
// Agent i at 12 heads to goal 2. Two candidate cells 11 (west) and 13 (east) are EQUAL
// primary distance to that goal, so only a tie-break can separate them. Neighbour j sits
// at 7 heading to goal 24 (far SE): stepping to 13 gets closer to 24 (charged), stepping
// to 11 does not. Hindrance therefore distinguishes the two equal-distance cells, and the
// dodge picks the one that does not get in j's way (lower H).
void test_reference_dodge_distinguishes_the_two_equal_distance_cells() {
    const auto snap = build_open({2, 24});
    const std::vector<HindranceNeighbor> nbrs = {{/*current*/ 7, /*goal*/ 24}};
    const int self = 12;

    check(snap.distance(2, 11) == snap.distance(2, 13),
          "the two candidate cells are EQUAL primary distance to i's goal -- a genuine tie");
    check(snap.distance(2, 11) == 3, "and that primary distance is 3");

    const int h_east = hindrance(self, nbrs, /*u=*/13, snap);
    const int h_west = hindrance(self, nbrs, /*u=*/11, snap);
    check(h_east == 1, "stepping east (13) hinders j -- charged once");
    check(h_west == 0, "stepping west (11) does not hinder j -- not charged");
    check(h_west < h_east, "so H breaks the tie: the dodge is to step west, out of j's way");
}

// ------------------------------------------- (2) u == current_cell(j) not charged --
void test_candidate_equal_to_a_neighbours_own_cell_is_not_charged() {
    const auto snap = build_open({10});
    const std::vector<HindranceNeighbor> nbrs = {{/*current*/ 12, /*goal*/ 10}};
    const int self = 7;
    check(hindrance(self, nbrs, /*u=*/12, snap) == 0,
          "a candidate that IS the neighbour's own current cell charges no failed dodge");
    // The SAME neighbour DOES charge a different cell that is nearer its goal, so the
    // exclusion is about u == current_cell(j) specifically, not a dead neighbour.
    check(hindrance(self, nbrs, /*u=*/11, snap) == 1,
          "the same neighbour charges a genuinely nearer cell (11), confirming it is live");
}

// ---------------------------------------- (3) strict improvement charged, equal not --
void test_strict_improvement_is_charged_equality_is_not() {
    const auto snap = build_open({10});
    const std::vector<HindranceNeighbor> nbrs = {{/*current*/ 12, /*goal*/ 10}};
    const int self = 17;
    // dist(10,11)=1 < dist(10,12)=2 : strict improvement.
    check(hindrance(self, nbrs, /*u=*/11, snap) == 1, "a strictly closer cell is charged");
    // dist(10,6)=2 == dist(10,12)=2 : equal, NOT charged (strict <).
    check(hindrance(self, nbrs, /*u=*/6, snap) == 0, "an EQUAL-distance cell is not charged");
    // dist(10,7)=3 > dist(10,12)=2 : farther, not charged.
    check(hindrance(self, nbrs, /*u=*/7, snap) == 0, "a farther cell is not charged");
}

// ------------------------------------------------------ (4) wait is a candidate --
void test_wait_is_a_valid_candidate() {
    const auto snap = build_open({2, 24});
    const std::vector<HindranceNeighbor> nbrs = {{/*current*/ 7, /*goal*/ 24}};
    const int self = 12;
    // The wait candidate is the robot's OWN current cell (12). It is a real candidate and
    // H is computed for it: dist(24,12)=4 < dist(24,7)=5, so j is charged.
    check(hindrance(self, nbrs, /*u=*/12, snap) == 1,
          "wait (candidate == i's own cell) is a valid candidate, and H is computed for it");
}

// ------------------------------------ (5) no-goal and unreachable rows not charged --
void test_no_goal_and_unreachable_neighbour_rows_are_not_charged() {
    // No goal: the neighbour has goal_cell < 0.
    const auto open = build_open({10});
    const std::vector<HindranceNeighbor> no_goal = {{/*current*/ 12, /*goal*/ -1}};
    check(hindrance(/*self*/ 7, no_goal, /*u=*/11, open) == 0,
          "a neighbour with no goal is never charged");

    // Unreachable: column 2 is a solid wall; goal 0 (left) cannot reach the right side.
    const int R = 5, C = 5;
    std::vector<int> g = open_grid(R, C);
    for (int r = 0; r < R; ++r) g[static_cast<std::size_t>(r * C + 2)] = 1;
    const auto walled = SmallGoalDistanceSnapshot::build(R, C, g, {0}, 100000);
    check(walled.available(), "the walled fixture builds");
    check(walled.distance(0, 3) == SmallGoalDistanceSnapshot::kUnreachable,
          "the candidate cell is genuinely unreachable from the neighbour's goal");
    check(walled.distance(0, 4) == SmallGoalDistanceSnapshot::kUnreachable,
          "and so is the neighbour's own cell");
    check(walled.distance(0, 1) == 1, "while the goal's own component is reachable");
    // BOTH the candidate (3) and the neighbour's own cell (4) are unreachable from goal 0
    // (case 4): the reference sentinel K compares K < K == false, so nothing is charged.
    const std::vector<HindranceNeighbor> both_unreachable = {{/*current*/ 4, /*goal*/ 0}};
    check(hindrance(/*self*/ 3, both_unreachable, /*u=*/3, walled) == 0,
          "both cells unreachable -> not charged (K < K is false)");
    // Candidate unreachable, neighbour's own cell reachable (case 2): K < finite == false,
    // so a step to an unreachable cell is never a dodge.
    const std::vector<HindranceNeighbor> cand_unreachable = {{/*current*/ 1, /*goal*/ 0}};
    check(hindrance(/*self*/ 0, cand_unreachable, /*u=*/3, walled) == 0,
          "candidate unreachable, neighbour cell reachable -> not charged (K < finite false)");
}

// --------- (5b) LITERAL fidelity: neighbour cell unreachable, candidate reachable -------
// The frozen reference computes D->get(j,u) < D->get(j,Q_from[j]) with the unreachable value
// being the finite sentinel K=|V|. So when the candidate u is REACHABLE (finite) and the
// neighbour's OWN current cell is UNREACHABLE from its goal (== K), finite < K is TRUE and the
// reference CHARGES. This is the one case where the literal code expression and a both-reachable
// guard diverge; it cannot occur on a connected grid, but the port pins the LITERAL official
// code expression (plan section 3.2), so this pathological case is charged, not suppressed.
void test_neighbour_cell_unreachable_but_candidate_reachable_is_charged() {
    const int R = 5, C = 5;
    std::vector<int> g = open_grid(R, C);
    for (int r = 0; r < R; ++r) g[static_cast<std::size_t>(r * C + 2)] = 1;  // wall column 2
    const auto walled = SmallGoalDistanceSnapshot::build(R, C, g, {0}, 100000);
    check(walled.available(), "the walled fixture builds");
    check(walled.distance(0, 1) == 1, "candidate cell 1 is reachable from goal 0 (dist 1)");
    check(walled.distance(0, 3) == SmallGoalDistanceSnapshot::kUnreachable,
          "the neighbour's own cell 3 is unreachable from goal 0");
    // Neighbour j at cell 3 (unreachable from its goal 0); candidate u = cell 1 (reachable).
    const std::vector<HindranceNeighbor> nbr = {{/*current*/ 3, /*goal*/ 0}};
    check(hindrance(/*self*/ 8, nbr, /*u=*/1, walled) == 1,
          "literal reference: finite < K charges when only the neighbour's own cell is unreachable");
}

// ------------------------ (6)(7) official-source vs typeset-paper: disagree + pin --
// Agent i at 12; neighbour j at 7 heads to goal 0 (NW corner); candidate u = 11.
//   dist(0,11)=3, dist(0,7)=3 (neighbour's own cell), dist(0,12)=4 (agent i's cell).
//   OFFICIAL CODE anchors on the neighbour: 3 < 3 is false -> H = 0.
//   TYPESET PAPER anchors on agent i:       3 < 4 is true  -> H = 1.
// The two expressions DISAGREE on this fixture, and the production function must be the
// CODE one.
void test_official_source_and_typeset_paper_disagree_and_code_is_pinned() {
    const auto snap = build_open({0});
    const std::vector<HindranceNeighbor> nbrs = {{/*current*/ 7, /*goal*/ 0}};
    const int self = 12;

    // Establish the fixture arithmetic explicitly so the disagreement is not incidental.
    check(snap.distance(0, 11) == 3, "dist(goal 0, candidate 11) is 3");
    check(snap.distance(0, 7) == 3, "dist(goal 0, neighbour's own cell 7) is 3");
    check(snap.distance(0, 12) == 4, "dist(goal 0, agent i's cell 12) is 4");

    const int code_val = hindrance(self, nbrs, /*u=*/11, snap);
    const int paper_val = hindrance_paper_typeset(self, nbrs, /*u=*/11, snap);
    check(code_val == 0, "the official-code expression yields 0 (anchor on the neighbour's cell)");
    check(paper_val == 1, "the typeset-paper expression yields 1 (anchor on agent i's cell)");
    check(code_val != paper_val, "the two expressions DISAGREE on this constructed fixture");
    check(hindrance(self, nbrs, /*u=*/11, snap) == code_val,
          "PINNED: the production hindrance() implements the official CODE expression");
}

// ------------------------------------ (8) inputs unchanged, arithmetic is pure --
void test_inputs_are_unchanged_and_the_arithmetic_is_pure() {
    const auto snap = build_open({2, 24});
    const std::vector<HindranceNeighbor> nbrs = {{7, 24}, {11, 2}};
    const std::vector<HindranceNeighbor> nbrs_before = nbrs;
    const int first = hindrance(12, nbrs, 13, snap);
    for (int rep = 0; rep < 100; ++rep) {
        check(hindrance(12, nbrs, 13, snap) == first, "hindrance is a pure function of its inputs");
    }
    bool unchanged = nbrs.size() == nbrs_before.size();
    for (std::size_t k = 0; unchanged && k < nbrs.size(); ++k) {
        unchanged = nbrs[k].current_cell == nbrs_before[k].current_cell &&
                    nbrs[k].goal_cell == nbrs_before[k].goal_cell;
    }
    check(unchanged, "hindrance did not mutate its neighbour list");
}

// -------------------------------- (11) golden order (primary, H, tie), no regret --
// The ported ranking key is lexicographic (primary, H, tie) with NO regret term. This
// fixes the order and documents why byte-equivalence with the reference binary's
// Hindrance ARM is not claimed (that arm carries a stale cross-tick R in its third key;
// plan section 3.2). This key has no R at all.
void test_hindrance_golden_order_is_primary_then_H_then_tie_with_no_regret() {
    const HindranceRankKey k_primary_best{/*primary*/ 2, /*h*/ 5, /*tie*/ 0};   // wins on primary
    const HindranceRankKey k_h_high{/*primary*/ 3, /*h*/ 1, /*tie*/ 100};
    const HindranceRankKey k_h_low_tie_hi{/*primary*/ 3, /*h*/ 0, /*tie*/ 200};
    const HindranceRankKey k_h_low_tie_lo{/*primary*/ 3, /*h*/ 0, /*tie*/ 50};

    // Primary dominates H: a WORSE H (5) still wins with a better primary (2 < 3).
    check(atlas::hindrance_key_less(k_primary_best, k_h_high),
          "primary distance dominates: a better primary wins even with a worse H");
    check(!atlas::hindrance_key_less(k_h_high, k_primary_best),
          "and the ordering is strict/antisymmetric on that pair");

    // Within an equal primary, lower H wins.
    check(atlas::hindrance_key_less(k_h_low_tie_hi, k_h_high),
          "within equal primary, lower H wins (fewer dodges) -- H sits before the tie");

    // Within equal primary AND equal H, the deterministic tie decides.
    check(atlas::hindrance_key_less(k_h_low_tie_lo, k_h_low_tie_hi),
          "within equal primary and equal H, the deterministic (robot,step,cell) tie decides");

    // The full expected order, sorted: primary_best, low_tie_lo, low_tie_hi, h_high.
    HindranceRankKey keys[4] = {k_h_high, k_h_low_tie_hi, k_primary_best, k_h_low_tie_lo};
    // Simple deterministic selection sort using the comparator under test.
    for (int a = 0; a < 4; ++a) {
        for (int b = a + 1; b < 4; ++b) {
            if (atlas::hindrance_key_less(keys[b], keys[a])) {
                const HindranceRankKey t = keys[a];
                keys[a] = keys[b];
                keys[b] = t;
            }
        }
    }
    check(keys[0].primary == 2, "sorted head is the best-primary key");
    check(keys[1].primary == 3 && keys[1].h == 0 && keys[1].tie == 50, "then equal-primary lowest H, lowest tie");
    check(keys[2].primary == 3 && keys[2].h == 0 && keys[2].tie == 200, "then equal-primary lowest H, higher tie");
    check(keys[3].primary == 3 && keys[3].h == 1, "then the higher H last");
}

}  // namespace

int main() {
    test_reference_dodge_distinguishes_the_two_equal_distance_cells();
    test_candidate_equal_to_a_neighbours_own_cell_is_not_charged();
    test_strict_improvement_is_charged_equality_is_not();
    test_wait_is_a_valid_candidate();
    test_no_goal_and_unreachable_neighbour_rows_are_not_charged();
    test_neighbour_cell_unreachable_but_candidate_reachable_is_charged();
    test_official_source_and_typeset_paper_disagree_and_code_is_pinned();
    test_inputs_are_unchanged_and_the_arithmetic_is_pure();
    test_hindrance_golden_order_is_primary_then_H_then_tie_with_no_regret();

    if (failures != 0) {
        std::printf("pibt_hindrance_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("pibt_hindrance_test: OK\n");
    return 0;
}
