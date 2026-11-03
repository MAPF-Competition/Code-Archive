#include "JVMatch.h"
#include <algorithm>
#include <climits>

namespace JVMatch {

namespace {

constexpr long long INF = LLONG_MAX / 4;

// core solver, requires nr <= nc. `shift` is subtracted from every entry so
// all effective costs are >= 0 (every complete matching pays exactly nr
// entries, so a constant shift moves every matching total by nr*shift and
// the argmin is unchanged). Dual feasibility (reduced costs >= 0) is then
// maintained by the standard JV dual updates, which keeps each row's
// augmentation a plain Dijkstra.
bool solve_rect(int nr, int nc, const std::vector<int>& cost, long long shift,
                std::vector<int>& col4row,
                std::chrono::steady_clock::time_point deadline)
{
    std::vector<long long> u(nr, 0), v(nc, 0), spc(nc); // duals + path costs
    std::vector<int> path(nc, -1);     // predecessor row of each column
    std::vector<int> row4col(nc, -1);  // current matching, column side
    std::vector<int> remaining(nc);    // columns not yet finalized (Dijkstra)
    std::vector<char> scanned_row(nr), settled_col(nc);
    col4row.assign(nr, -1);

    for (int cur = 0; cur < nr; cur++)
    {
        // one deadline check per augmentation, plus one every 8 Dijkstra
        // settles below — an abort leaves col4row holding a partial
        // matching, which is why solve() only publishes to the caller's
        // vector on success (the header promises it stays untouched)
        if (std::chrono::steady_clock::now() > deadline)
            return false;
        std::fill(scanned_row.begin(), scanned_row.end(), 0);
        std::fill(settled_col.begin(), settled_col.end(), 0);
        std::fill(spc.begin(), spc.end(), INF);
        for (int j = 0; j < nc; j++)
            remaining[j] = j;
        int num_remaining = nc;
        long long min_val = 0; // path cost of the last settled column
        int i = cur, sink = -1, settles = 0;

        while (sink == -1)
        {
            if ((++settles & 7) == 0
                && std::chrono::steady_clock::now() > deadline)
                return false;
            scanned_row[i] = 1;
            const int* crow = &cost[(size_t)i * nc];
            // relax every unsettled column through row i, then settle the
            // cheapest; ties break by lower column index IN THE ORIENTATION
            // ACTUALLY SOLVED (caller columns = task ids in the direct case,
            // caller rows = agent ids under solve()'s transpose) — best_j
            // strictly decreases on ties, so the pick is independent of the
            // remaining[] compaction order
            long long lowest = INF;
            int best_it = -1, best_j = -1;
            for (int it = 0; it < num_remaining; it++)
            {
                const int j = remaining[it];
                const long long r = min_val + (crow[j] - shift) - u[i] - v[j];
                if (r < spc[j])
                {
                    path[j] = i;
                    spc[j] = r;
                }
                if (spc[j] < lowest || (spc[j] == lowest && j < best_j))
                {
                    lowest = spc[j];
                    best_it = it;
                    best_j = j;
                }
            }
            if (lowest >= INF)
                return false; // infeasible — unreachable with a dense matrix
            min_val = lowest;
            if (row4col[best_j] == -1)
                sink = best_j;
            else
                i = row4col[best_j];
            settled_col[best_j] = 1;
            remaining[best_it] = remaining[--num_remaining];
        }

        // dual update over the settled region keeps reduced costs >= 0
        u[cur] += min_val;
        for (int r = 0; r < nr; r++)
            if (scanned_row[r] && r != cur)
                u[r] += min_val - spc[col4row[r]];
        for (int j = 0; j < nc; j++)
            if (settled_col[j])
                v[j] -= min_val - spc[j];

        // augment: flip the alternating path back from the sink
        int j = sink;
        while (true)
        {
            const int r = path[j];
            row4col[j] = r;
            std::swap(col4row[r], j);
            if (r == cur)
                break;
        }
    }
    return true;
}

} // namespace

bool solve(int n_rows, int n_cols, const std::vector<int>& cost,
           std::vector<int>& row_to_col,
           std::chrono::steady_clock::time_point deadline)
{
    if (n_rows <= 0 || n_cols <= 0)
    {
        row_to_col.assign(std::max(n_rows, 0), -1);
        return true;
    }
    const long long shift = *std::min_element(cost.begin(), cost.end());

    if (n_rows <= n_cols)
    {
        // solve into a local and publish only on success: a deadline abort
        // leaves solve_rect's working vector holding a partial matching,
        // and the header promises row_to_col stays untouched on false
        std::vector<int> tmp;
        if (!solve_rect(n_rows, n_cols, cost, shift, tmp, deadline))
            return false;
        row_to_col = std::move(tmp);
        return true;
    }

    // more rows than columns: solve the transpose (all columns matched),
    // then invert the mapping; unmatched rows report -1
    std::vector<int> tcost((size_t)n_rows * n_cols);
    for (int r = 0; r < n_rows; r++)
        for (int c = 0; c < n_cols; c++)
            tcost[(size_t)c * n_rows + r] = cost[(size_t)r * n_cols + c];
    std::vector<int> col_to_row;
    if (!solve_rect(n_cols, n_rows, tcost, shift, col_to_row, deadline))
        return false;
    row_to_col.assign(n_rows, -1);
    for (int c = 0; c < n_cols; c++)
        row_to_col[col_to_row[c]] = c;
    return true;
}

}
