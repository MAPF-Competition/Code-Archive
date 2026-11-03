#pragma once
// DETERMINISTIC INTEGER MIN-COST ASSIGNMENT (A2). Framework-FREE: stdlib only.
//
// A2's fixed-cardinality congestion rematch is an integer min-cost assignment: rows are robots, cols
// are candidate unopened tasks, cost[r][c] is the objective delta of giving robot r task c, and a
// BLOCKED cell marks a (robot, task) that must NEVER be chosen (unreachable, or a task another robot
// already holds). This header owns ONLY that solver and nothing about the objective or the routes.
//
// It is a real O(n^3) Kuhn-Munkres (Jonker-Volgenant potentials form), not a brute force. Two facts
// the scheduler needs are folded into the SINGLE integer cost the solver minimizes, so one pass gives
// both lexicographically:
//   1. MAX CARDINALITY first. A blocked cell is replaced by a sentinel so large that dropping one
//      blocked edge always beats any real-cost difference. The solver therefore assigns as many
//      robots to real tasks as possible before it minimizes cost; rows left on a sentinel edge (an
//      all-blocked row, or the loser of a contended column) are reported as -1.
//   2. LOWEST-COLUMN tie-break. Each real cost is scaled by a weight larger than any column-index
//      sum, then the column index is added. Equal-real-cost optima are thus broken toward smaller
//      column indices, deterministically -- no float, no RNG, ten identical calls agree byte for byte.
//
// The sentinel scales with n, m, and the largest |cost|; the rematch is fixed-cardinality (n, m, and
// the objective deltas are all bounded well inside long long), so it never overflows in that use.
#include <algorithm>
#include <cstddef>
#include <limits>
#include <vector>

namespace atlas {
namespace hungarian_detail {

// The two integer scales that fold cardinality + tie-break into one cost (see the header note).
struct CostScales {
    long long real_scale;  // K: multiplies real cost so the column tie-break stays sub-unit
    long long sentinel;    // stands in for a blocked cell; dominates any real-cost difference
};

// K > any column-index sum over a matching (which is < n*m), and sentinel > twice the largest real
// assignment magnitude, so dropping one blocked edge always wins over any real-cost difference.
inline CostScales make_scales(const std::vector<std::vector<long long>>& cost, long long blocked,
                              int n, int m) {
    long long max_abs = 0;
    for (const std::vector<long long>& row : cost)
        for (long long c : row)
            if (c != blocked) max_abs = std::max(max_abs, c < 0 ? -c : c);
    const long long K = static_cast<long long>(n) * m + 1;
    const long long row_span = max_abs * K + m;  // bound on |one transformed real cell|
    return {K, 2 * static_cast<long long>(n) * row_span + 1};
}

// Grow the alternating tree from row i until it reaches a free column, then flip the augmenting path.
// Mutates the shared potentials/matching in place; strict-< with ascending j keeps ties deterministic
// and biased to the lowest column. a is 1-indexed, a[1..n][1..m].
inline void augment_row(const std::vector<std::vector<long long>>& a, int i, int m, long long INF,
                        std::vector<long long>& u, std::vector<long long>& v, std::vector<int>& p,
                        std::vector<int>& way) {
    p[0] = i;
    int j0 = 0;
    std::vector<long long> minv(m + 1, INF);
    std::vector<char> used(m + 1, 0);
    do {
        used[j0] = 1;
        const int i0 = p[j0];
        int j1 = -1;
        long long delta = INF;
        for (int j = 1; j <= m; ++j) {
            if (used[j]) continue;
            const long long cur = a[i0][j] - u[i0] - v[j];
            if (cur < minv[j]) {  // strict <, ascending j: stable, lowest column on ties
                minv[j] = cur;
                way[j] = j0;
            }
            if (minv[j] < delta) {
                delta = minv[j];
                j1 = j;
            }
        }
        for (int j = 0; j <= m; ++j) {  // reweight so the tree stays tight
            if (used[j]) {
                u[p[j]] += delta;
                v[j] -= delta;
            } else {
                minv[j] -= delta;
            }
        }
        j0 = j1;
    } while (p[j0] != 0);
    do {
        const int j1 = way[j0];
        p[j0] = p[j1];
        j0 = j1;
    } while (j0 != 0);
}

// Kuhn-Munkres with potentials over 1-indexed a[1..n][1..m]. Returns p, where p[j] is the row matched
// to column j (0 = free). rows <= cols, so every row is matched.
inline std::vector<int> min_cost_matching(const std::vector<std::vector<long long>>& a, int n, int m) {
    const long long INF = std::numeric_limits<long long>::max() / 4;
    std::vector<long long> u(n + 1, 0), v(m + 1, 0);
    std::vector<int> p(m + 1, 0), way(m + 1, 0);
    for (int i = 1; i <= n; ++i) augment_row(a, i, m, INF, u, v, p, way);
    return p;
}

}  // namespace hungarian_detail

// Solve min-cost assignment of `cost.size()` rows (agents) to columns (tasks), rows <= cols. A cell
// equal to `blocked` is forbidden. Returns a vector of length rows: assignment[r] is the chosen
// column, or -1 if row r has no reachable (non-blocked) task. Deterministic; ties break to the
// lowest column index.
inline std::vector<int> integer_hungarian_min_assignment(
    const std::vector<std::vector<long long>>& cost, long long blocked) {
    const int n = static_cast<int>(cost.size());
    if (n == 0) return {};
    const int m = static_cast<int>(cost[0].size());  // rows <= cols is the caller's contract

    const hungarian_detail::CostScales s = hungarian_detail::make_scales(cost, blocked, n, m);
    std::vector<std::vector<long long>> a(n + 1, std::vector<long long>(m + 1, 0));  // 1-indexed
    for (int r = 0; r < n; ++r)
        for (int c = 0; c < m; ++c)
            a[r + 1][c + 1] = (cost[r][c] == blocked) ? s.sentinel : cost[r][c] * s.real_scale + c;

    const std::vector<int> p = hungarian_detail::min_cost_matching(a, n, m);

    // Read out: column j (1-indexed) is held by row p[j]. A row landing on a sentinel cell had no
    // reachable task (all-blocked, or it lost a contended column) -> report -1, do not consume it.
    std::vector<int> assignment(n, -1);
    for (int j = 1; j <= m; ++j) {
        if (p[j] == 0) continue;
        const int r = p[j] - 1;
        const int c = j - 1;
        if (cost[r][c] != blocked) assignment[r] = c;
    }
    return assignment;
}

}  // namespace atlas
