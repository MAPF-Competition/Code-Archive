// Unit tests for src/dp_fork/pibt_hindrance.h -- node D0: the pure
// distance/read boundary for the SoCS-2025 "next-step hindrance" tie-break
// (Okumura & Nagai). This module is FRAMEWORK-FREE and OFF-by-nature: it
// changes no ranking that ships. It implements the FROZEN hindrance formula
// against an IMMUTABLE unweighted goal-distance snapshot (reverse BFS, fixed
// E/S/W/N order), independent of the live mutable distance caches.
//
// The frozen formula (reference pibt.cpp:116-142, mirrored in the production
// oracle lacam_pibt.h:348-358):
//   H(i,u) = count over agents j adjacent to i's CURRENT cell of:
//              current_cell(j) != u  AND  D(j,u) < D(j, current_cell(j))
//   with D(j,x) the unweighted graph distance from cell x to agent j's goal.
//   Comparison is STRICT (equal distance is not charged); an unreachable /
//   no-goal row is explicit and never charged; the exclusion is on the
//   NEIGHBOUR's current cell (u == current_cell(j)).
//
// Source/paper discrepancy pinned here (RED cases 6-7): Algorithm 2 as TYPESET
// compares D(j,u) < D(j, current_cell(i)) (agent i's cell); the official CODE
// compares D(j,u) < D(j, current_cell(j)) (neighbour j's cell). The CODE
// expression is the production contract; a fixture below makes the two DISAGREE
// and asserts the code expression is implemented.
//
// Byte-equivalence with the reference binary's Hindrance arm is NOT claimed:
// that arm carries stale cross-tick R values in its third key (plan sec 3.2).
//
// Build (standalone, matches repo-root Makefile dp_fork test pattern):
//   g++ -std=c++17 -O2 -I src/dp_fork -I inc
//       tests/pibt_hindrance_test.cpp -o /tmp/pibt_h_test && /tmp/pibt_h_test

#include "pibt_hindrance.h"

#include <cstdio>
#include <cstdlib>
#include <vector>

using DPFork::Hindrance::Budget;
using DPFork::Hindrance::build_snapshot;
using DPFork::Hindrance::BuildOutcome;
using DPFork::Hindrance::BuildResult;
using DPFork::Hindrance::GoalDistanceSnapshot;
using DPFork::Hindrance::GridView;
using DPFork::Hindrance::HindKey;
using DPFork::Hindrance::hindrance;
using DPFork::Hindrance::kNoGoal;
using DPFork::Hindrance::kUnreachable;
using DPFork::Hindrance::stable_order;

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,     \
                         msg);                                               \
            std::exit(1);                                                    \
        }                                                                    \
    } while (0)

// A fully-open r x c grid.
static GridView open_grid(int r, int c) {
    GridView g;
    g.rows = r;
    g.cols = c;
    g.walk.assign(static_cast<std::size_t>(r) * c, 1);
    return g;
}
static int rc(const GridView& g, int r, int c) { return r * g.cols + c; }

// Build a complete snapshot or die (used where completeness is a precondition).
static GoalDistanceSnapshot must_build(const GridView& g,
                                       const std::vector<int>& goals) {
    BuildResult res = build_snapshot(g, goals);
    CHECK(res.snapshot.has_value(), "expected a complete snapshot");
    CHECK(res.stats.complete(), "stats disagree with snapshot presence");
    return *res.snapshot;
}

int main() {
    // Shared open 5x5 grid, cell id = r*5 + c.
    const GridView g5 = open_grid(5, 5);
    const int I = 0, J = 1;  // agent indices used across fixtures

    // ---- RED 1: the reference dodge fixture distinguishes the two
    //             equal-distance cells via H. -----------------------------
    // i at (2,2)=12, goal (0,4)=4 -> E=(2,3)=13 and N=(1,2)=7 tie at primary 3.
    // j at (3,2)=17 (S neighbour of i), goal (0,2)=2. Stepping onto N progresses
    // j (H=1); stepping onto E does not (H=0). Hindrance must prefer E.
    {
        const int e = rc(g5, 2, 3), n = rc(g5, 1, 2), ci = rc(g5, 2, 2),
                  cj = rc(g5, 3, 2);
        std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 0, 2)};
        GoalDistanceSnapshot snap = must_build(g5, goals);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {ci, cj};

        CHECK(snap.distance(I, e) == 3, "primary(E) must be 3");
        CHECK(snap.distance(I, n) == 3, "primary(N) must be 3 (equal to E)");
        const int he = hindrance(snap, e, nbr, cur);
        const int hn = hindrance(snap, n, nbr, cur);
        CHECK(he == 0, "H(E) must be 0 (E does not block j)");
        CHECK(hn == 1, "H(N) must be 1 (N is a strict-progress cell for j)");

        // (primary, H, tie=cell) ordering must select E over the tied N.
        std::vector<HindKey> keys = {
            {static_cast<float>(snap.distance(I, e)), he,
             static_cast<std::uint64_t>(e)},
            {static_cast<float>(snap.distance(I, n)), hn,
             static_cast<std::uint64_t>(n)}};
        std::vector<int> order = stable_order(keys);
        CHECK(order[0] == 0, "hindrance must pick E (lower H) over N");
    }

    // ---- RED 2: u == current_cell(j) is not charged (the exclusion). -----
    // With `<=` and NO exclusion, u == current(j) WOULD be charged (equal dist);
    // production returns 0, so the exclusion clause is what removes it.
    {
        const int cj = rc(g5, 2, 3);  // j sits on i's E candidate cell
        std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 2, 4)};
        GoalDistanceSnapshot snap = must_build(g5, goals);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {rc(g5, 2, 2), cj};

        const int u = cj;  // candidate equals j's current cell
        const int prod = hindrance(snap, u, nbr, cur);
        const int dj_u = snap.distance(J, u);
        const int dj_now = snap.distance(J, cur[J]);
        const bool naive_no_exclusion = (dj_u >= 0 && dj_now >= 0 && dj_u <= dj_now);
        CHECK(prod == 0, "u == current(j) must not be charged (exclusion)");
        CHECK(naive_no_exclusion, "without the exclusion the <= form would charge");
    }

    // ---- RED 3: strict improvement is charged, equality is NOT. ----------
    // j at (2,1)=11, goal (0,1)=1. Candidate N=(1,2)=7 has D(j,7)=2 == D(j,11)=2.
    // Strict `<` -> not charged; `<=` -> would charge. Pins strict-less-than.
    {
        const int u = rc(g5, 1, 2);   // N of i, != current(j)
        const int cj = rc(g5, 2, 1);
        std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 0, 1)};
        GoalDistanceSnapshot snap = must_build(g5, goals);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {rc(g5, 2, 2), cj};

        const int dj_u = snap.distance(J, u);
        const int dj_now = snap.distance(J, cj);
        CHECK(dj_u == 2 && dj_now == 2, "fixture must make D(j,u)==D(j,cur)==2");
        CHECK(hindrance(snap, u, nbr, cur) == 0, "equal distance must not charge");
        const bool le_would_charge = (dj_u <= dj_now);
        CHECK(le_would_charge, "a <= comparator would (wrongly) charge equality");
    }

    // ---- RED 4: wait is a candidate and can be charged. ------------------
    // Candidate u = i's own cell (12). j at (3,2)=17 goal (0,2)=2:
    // D(j,12)=2 < D(j,17)=3 -> the wait candidate is charged (H=1).
    {
        const int ci = rc(g5, 2, 2), cj = rc(g5, 3, 2);
        std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 0, 2)};
        GoalDistanceSnapshot snap = must_build(g5, goals);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {ci, cj};
        CHECK(hindrance(snap, ci, nbr, cur) == 1,
              "wait candidate must be evaluated and charged (H=1)");
    }

    // ---- RED 5a: a no-goal neighbour row is explicit and never charged. --
    // Same config as RED 1 but j has NO goal (-1). With a goal j charges N (=1);
    // with no goal the row is kNoGoal and the charge disappears.
    {
        const int n = rc(g5, 1, 2), ci = rc(g5, 2, 2), cj = rc(g5, 3, 2);
        std::vector<int> cur = {ci, cj};
        std::vector<int> nbr = {J};

        GoalDistanceSnapshot with_goal =
            must_build(g5, {rc(g5, 0, 4), rc(g5, 0, 2)});
        CHECK(hindrance(with_goal, n, nbr, cur) == 1, "control: goal -> charged");

        GoalDistanceSnapshot no_goal = must_build(g5, {rc(g5, 0, 4), -1});
        CHECK(no_goal.distance(J, n) == kNoGoal, "no-goal row must be explicit");
        CHECK(hindrance(no_goal, n, nbr, cur) == 0, "no-goal neighbour not charged");
    }

    // ---- RED 5b: an unreachable neighbour row is explicit and not charged.-
    // 3x4 grid; column 2 walled isolates column 3. j's goal (0,3) sits in the
    // isolated strip, unreachable from j's cell in the main component.
    {
        GridView walled = open_grid(3, 4);
        walled.walk[rc(walled, 0, 2)] = 0;
        walled.walk[rc(walled, 1, 2)] = 0;
        walled.walk[rc(walled, 2, 2)] = 0;
        const int ci = rc(walled, 1, 1), cj = rc(walled, 2, 1),
                  goal_iso = rc(walled, 0, 3), u = rc(walled, 0, 1);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {ci, cj};

        GoalDistanceSnapshot snap = must_build(walled, {rc(walled, 0, 0), goal_iso});
        CHECK(snap.distance(J, u) == kUnreachable,
              "candidate unreachable from j's goal must be explicit");
        CHECK(snap.distance(J, cj) == kUnreachable,
              "j's own cell is also unreachable from the isolated goal");
        CHECK(hindrance(snap, u, nbr, cur) == 0, "unreachable row not charged");

        // Control: OPEN the wall -> the goal is reachable and j now charges u.
        GridView opened = open_grid(3, 4);
        GoalDistanceSnapshot snap2 =
            must_build(opened, {rc(opened, 0, 0), goal_iso});
        CHECK(snap2.distance(J, u) == 2 && snap2.distance(J, cj) == 4,
              "control distances on the open grid");
        CHECK(hindrance(snap2, u, nbr, cur) == 1, "reachable -> charged");
    }

    // ---- RED 5c: LITERAL fidelity -- neighbour's OWN cell unreachable, candidate
    //             REACHABLE, is CHARGED. The frozen reference compares D->get(j,u) <
    //             D->get(j,Q_from[j]) with the unreachable value being the finite
    //             sentinel K=|V|, so finite < K is TRUE. A both-reachable guard would
    //             suppress this and diverge from the pinned official code expression
    //             (plan sec 3.2). It cannot occur on a connected grid, but the contract
    //             is exact, so the pathological case is charged, not dropped. --------
    {
        GridView walled = open_grid(3, 4);
        walled.walk[rc(walled, 0, 2)] = 0;
        walled.walk[rc(walled, 1, 2)] = 0;
        walled.walk[rc(walled, 2, 2)] = 0;
        // j's goal is in the MAIN component; j sits in the ISOLATED column-3 strip.
        const int goal_main = rc(walled, 0, 0), cj = rc(walled, 0, 3),
                  u = rc(walled, 0, 1), ci = rc(walled, 1, 1);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {ci, cj};
        GoalDistanceSnapshot snap = must_build(walled, {goal_main, goal_main});
        CHECK(snap.distance(J, u) == 1,
              "candidate cell is reachable from j's goal (dist 1)");
        CHECK(snap.distance(J, cj) == kUnreachable,
              "j's own cell is unreachable from its goal (isolated strip)");
        CHECK(hindrance(snap, u, nbr, cur) == 1,
              "literal reference: finite < K charges when only j's own cell is unreachable");
    }

    // ---- RED 6/7: official-source formula and typeset-paper formula differ,
    //               and the SOURCE (compare vs current_cell(j)) is implemented.
    // i at 12, j at (2,1)=11, goal (0,2)=2. Candidate u = wait = 12.
    //   code : D(j,12)=2 < D(j, current(j)=11)=3  -> TRUE  (charged)
    //   paper: D(j,12)=2 < D(j, current(i)=12)=2  -> FALSE (not charged)
    {
        const int ci = rc(g5, 2, 2), cj = rc(g5, 2, 1), u = ci;  // wait
        std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 0, 2)};
        GoalDistanceSnapshot snap = must_build(g5, goals);
        std::vector<int> nbr = {J};
        std::vector<int> cur = {ci, cj};

        const int code_h = hindrance(snap, u, nbr, cur);  // production contract

        // Typeset-paper variant, computed here only (never in production):
        //   compare vs D(j, current_cell(i)) instead of D(j, current_cell(j)).
        int paper_h = 0;
        for (int j : nbr) {
            if (cur[j] == u) continue;
            const int dj_u = snap.distance(j, u);
            const int dj_i = snap.distance(j, ci);  // agent i's current cell
            if (dj_u >= 0 && dj_i >= 0 && dj_u < dj_i) ++paper_h;
        }

        CHECK(code_h == 1, "source formula (vs current(j)) charges the wait cell");
        CHECK(paper_h == 0, "paper formula (vs current(i)) does not");
        CHECK(code_h != paper_h, "the fixture must make the two formulas disagree");
    }

    // ---- RED 8: snapshot input unchanged; lookup performs no mutation. ----
    {
        const std::vector<int> goals = {rc(g5, 0, 4), rc(g5, 0, 2)};
        const std::vector<int> goals_before = goals;
        const GridView grid_before = g5;
        GoalDistanceSnapshot snap = must_build(g5, goals);

        // Repeated const lookups are stable and do not disturb the inputs.
        const int a = snap.distance(J, rc(g5, 1, 2));
        const int b = snap.distance(J, rc(g5, 1, 2));
        CHECK(a == b, "repeated lookup must be stable");
        CHECK(goals == goals_before, "goal vector must be untouched by build");
        CHECK(g5.walk == grid_before.walk, "grid must be untouched by build");
    }

    // ---- RED 9a: a budget-cut snapshot refuses ATOMICALLY (no partial rows).
    {
        Budget tiny;
        tiny.max_expansions = 1;  // far below what a 5x5 BFS needs
        BuildResult res = build_snapshot(g5, {rc(g5, 0, 4), rc(g5, 0, 2)}, tiny);
        CHECK(!res.snapshot.has_value(), "over-budget build must yield no snapshot");
        CHECK(res.stats.outcome == BuildOutcome::DeadlineRefused,
              "outcome must be DeadlineRefused");
        CHECK(!res.stats.complete(), "refused stats must not report complete");
    }

    // ---- RED 9b: the 4096-cell capability ceiling refuses. ----------------
    {
        GridView big = open_grid(65, 64);  // 4160 > 4096
        BuildResult res = build_snapshot(big, {0, 1});
        CHECK(!res.snapshot.has_value(), "over-capacity build must yield no snapshot");
        CHECK(res.stats.outcome == BuildOutcome::CapacityRefused,
              "outcome must be CapacityRefused");
    }

    // ---- RED 9c: a malformed grid refuses (third refusal branch). ---------
    {
        GridView bad;
        bad.rows = 3;
        bad.cols = 3;  // walk vector left empty -> size mismatch
        BuildResult res = build_snapshot(bad, {0});
        CHECK(!res.snapshot.has_value(), "malformed grid must yield no snapshot");
        CHECK(res.stats.outcome == BuildOutcome::InvalidGrid,
              "outcome must be InvalidGrid");
    }

    // ---- RED 9d: distance_to_goal on a non-goal / out-of-range cell is an
    //             explicit kUnreachable (guarded read boundary). ------------
    {
        GoalDistanceSnapshot snap = must_build(g5, {rc(g5, 0, 4), -1});
        CHECK(snap.distance_to_goal(rc(g5, 2, 2), 0) == kUnreachable,
              "a cell that is not a built goal reads as kUnreachable");
        CHECK(snap.distance_to_goal(-1, 0) == kUnreachable,
              "an out-of-range goal cell reads as kUnreachable");
        CHECK(snap.distance(I, rc(g5, 0, 4)) == 0,
              "the one real goal still resolves to 0 at its own cell");
    }

    // ---- RED 10: identical bytes and counts across construction orders. ---
    // Same UNIQUE goal set presented in different agent orders must produce a
    // byte-identical deduped-row buffer and identical expansion counts.
    {
        const int ga = rc(g5, 0, 4), gb = rc(g5, 0, 2), gc = rc(g5, 4, 4);
        BuildResult r1 = build_snapshot(g5, {ga, gb, gc, gb});  // dup gb
        BuildResult r2 = build_snapshot(g5, {gc, gb, ga, ga});  // permuted, dup ga
        CHECK(r1.snapshot && r2.snapshot, "both builds must complete");
        CHECK(r1.snapshot->sorted_goals() == r2.snapshot->sorted_goals(),
              "sorted unique goals must match across orders");
        CHECK(r1.snapshot->raw_rows() == r2.snapshot->raw_rows(),
              "deduped distance buffer must be byte-identical across orders");
        CHECK(r1.stats.expansions == r2.stats.expansions,
              "BFS expansion counts must match across orders");
        CHECK(r1.stats.goals == 3 && r2.stats.goals == 3, "3 unique goals");
    }

    // ---- RED 11: golden (primary, H, tie) order, NO regret term. ----------
    // Deterministic key = (primary cost, integer H, stable tie key). There is
    // NO regret component here; and this order is deliberately NOT claimed to be
    // byte-equivalent to the reference binary's Hindrance arm (which carries a
    // stale cross-tick R in its third key, plan sec 3.2).
    {
        std::vector<HindKey> keys = {
            {3.0f, 1, 10},  // idx 0
            {3.0f, 0, 20},  // idx 1
            {3.0f, 0, 5},   // idx 2
            {2.0f, 5, 99},  // idx 3 (lowest primary -> first)
        };
        std::vector<int> order = stable_order(keys);
        const std::vector<int> golden = {3, 2, 1, 0};
        CHECK(order == golden, "golden (primary,H,tie) lexicographic order");
    }

    // ---- D0 extra: speculative/racing rollouts receive PRIVATE read-only
    //                snapshots -- the snapshot is a copyable value with no
    //                shared mutable state. -------------------------------
    {
        GoalDistanceSnapshot a = must_build(g5, {rc(g5, 0, 4), rc(g5, 0, 2)});
        GoalDistanceSnapshot b = must_build(g5, {rc(g5, 4, 4), rc(g5, 0, 0)});
        GoalDistanceSnapshot a_copy = a;  // value copy: a private per-rollout view
        CHECK(a_copy.raw_rows() == a.raw_rows(), "copy is an independent equal value");
        CHECK(a.sorted_goals() != b.sorted_goals(),
              "distinct snapshots hold distinct private data (no shared state)");
        // const-only surface: both can be read concurrently by racing rollouts.
        CHECK(a.distance(0, rc(g5, 0, 4)) == 0, "goal cell has distance 0 to itself");
    }

    std::printf("pibt_hindrance: ALL OK\n");
    return 0;
}
