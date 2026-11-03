// atlas::SmallGoalDistanceSnapshot -- the immutable unweighted reverse-BFS distance
// snapshot for the small-map PIBT tie-breaking (Hindrance) port. See
// small_goal_distance_snapshot.h for the contract and provenance (frozen reference
// pibt-tiebreaking @ 36b2c28, MIT, src/dist_table.cpp semantics). This file owns the
// nontrivial construction procedure (IMPLEMENTATION_PLAN 3.2). Framework-FREE: stdlib
// + atlas headers only.
#include "joint/small_goal_distance_snapshot.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

namespace atlas {

namespace {

// The non-negative, in-range goal cells, deduplicated and sorted ascending by cell id.
// Sorting before construction is what makes the produced bytes a function of the UNIQUE
// goal SET rather than of the input vector's order or multiplicity.
std::vector<int> sorted_unique_goals(const std::vector<int>& goals, int cells) {
    std::vector<int> unique;
    unique.reserve(goals.size());
    for (const int g : goals) {
        if (g >= 0 && g < cells) unique.push_back(g);
    }
    std::sort(unique.begin(), unique.end());
    unique.erase(std::unique(unique.begin(), unique.end()), unique.end());
    return unique;
}

// A COMPLETE reverse BFS from `goal` over the walkable grid into `row` (pre-filled with
// kUnreachable, size == rows*cols), using the fixed E, S, W, N neighbour order. Distances
// live far below kUnreachable, so the sentinel doubles as the "undiscovered" marker.
// Returns the number of cells expanded, or -1 if the shared `budget` was exhausted before
// the whole component settled -- the atomic-cut signal the caller must honour.
long long bfs_row(int rows, int cols, const std::vector<int>& walkable, int goal,
                  std::vector<int>& row, long long& budget) {
    const int cells = rows * cols;
    // A walled or out-of-range goal reaches nothing: a complete, zero-work all-unreachable row.
    if (goal < 0 || goal >= cells || walkable[static_cast<std::size_t>(goal)] == 1) return 0;

    std::deque<int> open;
    row[static_cast<std::size_t>(goal)] = 0;
    open.push_back(goal);
    long long expansions = 0;
    while (!open.empty()) {
        if (budget <= 0) return -1;  // cut mid-component: the whole snapshot must refuse
        const int c = open.front();
        open.pop_front();
        --budget;
        ++expansions;
        const int r = c / cols;
        const int col = c % cols;
        const int dc = row[static_cast<std::size_t>(c)];
        int nb[4];
        int n = 0;
        if (col + 1 < cols) nb[n++] = c + 1;       // east
        if (r + 1 < rows) nb[n++] = c + cols;      // south
        if (col - 1 >= 0) nb[n++] = c - 1;         // west
        if (r - 1 >= 0) nb[n++] = c - cols;        // north
        for (int k = 0; k < n; ++k) {
            const int m = nb[k];
            if (walkable[static_cast<std::size_t>(m)] == 1) continue;                          // wall
            if (row[static_cast<std::size_t>(m)] != SmallGoalDistanceSnapshot::kUnreachable) continue;  // seen
            row[static_cast<std::size_t>(m)] = dc + 1;
            open.push_back(m);
        }
    }
    return expansions;
}

std::uint64_t fnv1a(std::uint64_t h, std::uint64_t x) {
    for (int b = 0; b < 8; ++b) {
        h ^= (x & 0xffULL);
        h *= 1099511628211ULL;
        x >>= 8;
    }
    return h;
}

// A deterministic fingerprint over the geometry and the settled rows in sorted-goal order.
std::uint64_t compute_fingerprint(int rows, int cols, const std::vector<int>& unique_goals,
                                  const std::vector<std::vector<int>>& rows_dist) {
    std::uint64_t h = 1469598103934665603ULL;  // FNV-1a offset basis
    h = fnv1a(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(rows)));
    h = fnv1a(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(cols)));
    h = fnv1a(h, static_cast<std::uint64_t>(rows_dist.size()));
    for (std::size_t r = 0; r < rows_dist.size(); ++r) {
        h = fnv1a(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(unique_goals[r])));
        for (const int d : rows_dist[r]) {
            h = fnv1a(h, static_cast<std::uint64_t>(static_cast<std::uint32_t>(d)));
        }
    }
    return h;
}

}  // namespace

SmallGoalDistanceSnapshot SmallGoalDistanceSnapshot::build(int rows, int cols,
                                                           const std::vector<int>& walkable,
                                                           const std::vector<int>& goals,
                                                           long long budget) {
    SmallGoalDistanceSnapshot s;
    s.rows_ = rows;
    s.cols_ = cols;
    const long long cells = static_cast<long long>(rows) * static_cast<long long>(cols);
    // Over the ceiling, degenerate geometry, or a mask that does not match the grid: no
    // rows are ever exposed, and the status says which world we are in.
    if (rows <= 0 || cols <= 0 || cells > kCapabilityCeilingCells ||
        static_cast<long long>(walkable.size()) != cells) {
        s.status_ = SnapshotStatus::kOverCeiling;
        return s;
    }
    s.cells_ = static_cast<int>(cells);

    const std::vector<int> unique_goals = sorted_unique_goals(goals, s.cells_);
    std::vector<int> goal_to_row(static_cast<std::size_t>(s.cells_), -1);
    std::vector<std::vector<int>> rows_dist;
    rows_dist.reserve(unique_goals.size());
    long long remaining = budget;
    long long expansions = 0;
    for (const int goal : unique_goals) {
        std::vector<int> row(static_cast<std::size_t>(s.cells_), kUnreachable);
        const long long did = bfs_row(rows, cols, walkable, goal, row, remaining);
        if (did < 0) {
            // ATOMIC refusal: a required row could not complete under the budget. Retain
            // NO partial rows -- the caller falls back to incumbent ranking for the whole
            // call rather than mix complete and missing rows.
            s.status_ = SnapshotStatus::kBudgetCut;
            s.expansions_ = expansions;
            return s;
        }
        expansions += did;
        goal_to_row[static_cast<std::size_t>(goal)] = static_cast<int>(rows_dist.size());
        rows_dist.push_back(std::move(row));
    }

    s.goal_to_row_ = std::move(goal_to_row);
    s.rows_dist_ = std::move(rows_dist);
    s.expansions_ = expansions;
    s.fingerprint_ = compute_fingerprint(s.rows_, s.cols_, unique_goals, s.rows_dist_);
    s.status_ = SnapshotStatus::kAvailable;
    return s;
}

int SmallGoalDistanceSnapshot::distance(int goal_cell, int from_cell) const {
    if (status_ != SnapshotStatus::kAvailable) return kNoGoal;
    if (goal_cell < 0 || goal_cell >= cells_) return kNoGoal;
    const int row = goal_to_row_[static_cast<std::size_t>(goal_cell)];
    if (row < 0) return kNoGoal;
    if (from_cell < 0 || from_cell >= cells_) return kUnreachable;
    return rows_dist_[static_cast<std::size_t>(row)][static_cast<std::size_t>(from_cell)];
}

long long SmallGoalDistanceSnapshot::field_bytes() const {
    long long bytes = 0;
    for (const auto& row : rows_dist_) {
        bytes += static_cast<long long>(row.size()) * static_cast<long long>(sizeof(int));
    }
    return bytes;
}

bool is_eligible_signature(int rows, int cols) {
    // The registered small-map signatures: maze-32-32-2 (32x32) and room-64-64-16 (64x64).
    return (rows == 32 && cols == 32) || (rows == 64 && cols == 64);
}

}  // namespace atlas
