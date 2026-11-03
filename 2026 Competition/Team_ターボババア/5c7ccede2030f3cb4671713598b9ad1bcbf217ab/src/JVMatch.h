#pragma once
// S4: exact rectangular assignment for the scheduler (SCHED_JV=1).
//
// Jonker-Volgenant shortest-augmenting-path solver over a dense integer cost
// matrix (the scheme scipy's linear_sum_assignment uses, Crouse 2016): one
// Dijkstra pass per row over dual-reduced costs, so the returned matching
// minimizes the total cost exactly. SchedCore's global min-heap greedy is a
// 2-approximation of this optimum; on small saturated pools the gap is real
// (team JS +34% on room with the same stock planner; Team_wonder ran
// Hungarian on random whenever free agents < 110).
//
// Deterministic: rows and columns are scanned in index order and Dijkstra
// ties break by (path cost, column index) in the orientation actually
// solved — for n_rows <= n_cols the per-settle bias runs toward lower
// caller-column (task) ids, for n_rows > n_cols the internal transpose
// makes it run toward lower caller-row (agent) ids. The bias is per
// Dijkstra settle only; it does NOT select a lexicographically minimal
// optimum among equal-cost matchings, so only reproducibility (same input,
// same output) is guaranteed, not cross-orientation stability.
// Negative entries are allowed (aging rebates / hysteresis discounts push
// costs below zero): a constant per-matrix shift restores the non-negative
// reduced costs Dijkstra needs without changing the argmin. Duals and path
// costs are 64-bit, so int-range entries cannot overflow.
//
// Env knobs (read in SchedCore::initialize):
//   SCHED_JV             activation, default 0 = off (current heap path)
//   SCHED_JV_MAX_AGENTS  team-size cap, default 800
//   SCHED_JV_VERBOSE     per-call build/solve timing on stderr, default 0
// (activation also requires rows*cols <= 90000 and the caller's
// agents*tasks <= 2,000,000 matrix guard)

#include <chrono>
#include <vector>

namespace JVMatch {

// Minimizes total cost over an n_rows x n_cols row-major integer matrix.
// All rows are matched when n_rows <= n_cols, otherwise all columns (the
// solver transposes internally). On success returns true and fills
// row_to_col[i] with the matched column of row i, or -1 for unmatched rows.
// Returns false — with row_to_col untouched — when `deadline` passes
// mid-solve, so the caller can fall back to its approximate path safely.
bool solve(int n_rows, int n_cols, const std::vector<int>& cost,
           std::vector<int>& row_to_col,
           std::chrono::steady_clock::time_point deadline);

}
