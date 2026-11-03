#pragma once
// ============================================================================
// src/dp_fork/pibt_hindrance.h -- node D0: the pure distance/read boundary for
// the SoCS-2025 "next-step hindrance" tie-break (Okumura & Nagai, "Lightweight
// and Effective Preference Construction in PIBT").
//
// This module is FRAMEWORK-FREE and OFF-by-nature. It adds no env gate and
// changes no ranking that ships. It exists so a later shadow/behavior node can
// evaluate hindrance from an IMMUTABLE, private, read-only distance snapshot
// without touching the live mutable distance caches (get_gp_h / trajLNS /
// GoalDistance) or any persistent EWMA regret state.
//
// It provides two pure pieces:
//   1. GoalDistanceSnapshot -- an immutable unweighted goal-distance snapshot
//      built by reverse BFS over the walkable grid, with a fixed E/S/W/N
//      expansion order, an injected work budget, an atomic all-or-nothing
//      refusal, and explicit kUnreachable / kNoGoal states. This follows the
//      reference `dist` semantics (see better_pibt/src/dist_table.cpp).
//   2. hindrance() -- the FROZEN formula (reference pibt.cpp:116-142):
//        H(i,u) = count over agents j adjacent to i's current cell of:
//                   current_cell(j) != u  AND  D(j,u) < D(j, current_cell(j))
//      This is the LITERAL official code expression: D uses the reference's
//      finite K=|V| unreachable sentinel, so a step to an unreachable cell and a
//      both-unreachable/no-goal pair are not charged, but a reachable step while
//      the neighbour's OWN cell is unreachable IS (finite < K). STRICT less-than
//      (equality is not charged); the exclusion is on the NEIGHBOUR's current
//      cell. dp_fork's lacam_pibt.h carries an OLDER both-reachable variant of
//      this formula; this module deliberately pins the literal reference instead.
//
// Source/paper discrepancy: Algorithm 2 as TYPESET compares against
// D(j, current_cell(i)); the official CODE compares against
// D(j, current_cell(j)). This module implements the CODE expression. The
// alternative may be reported in shadow diagnostics but is never substituted.
//
// Determinism: no rand(), no mutable static/global state, no pointer/address or
// unordered-container ordering affects output bytes. Any tie is a pure function
// of a caller-supplied stable key.
//
// NOTE: byte-equivalence with the reference binary's Hindrance arm is NOT
// claimed -- that arm carries stale cross-tick R values in its third sort key
// (plan sec 3.2). Golden tests pin the H arithmetic only.
// ============================================================================

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <queue>
#include <vector>

namespace DPFork {
namespace Hindrance {

// Explicit distance sentinels (both negative so the >=0 guard rejects them).
inline constexpr int kUnreachable = -1;  // cell cannot reach the goal
inline constexpr int kNoGoal = -2;       // agent has no assigned/usable goal
// Capability ceiling for the first implementation (shared contract, plan sec 6).
inline constexpr int kMaxCells = 4096;

// ---------------------------------------------------------------------------
// Immutable walkable-cell grid view. Fixed E/S/W/N neighbour order matches
// lacam_grid.h::cell_neighbors. This is a self-contained value with no live or
// mutable cache dependency.
// ---------------------------------------------------------------------------
struct GridView {
    int rows = 0;
    int cols = 0;
    std::vector<std::uint8_t> walk;  // rows*cols, 1 = walkable, 0 = wall

    int cells() const { return rows * cols; }
    bool in_grid(int loc) const { return loc >= 0 && loc < rows * cols; }
    bool is_free(int loc) const {
        return in_grid(loc) && walk[static_cast<std::size_t>(loc)] != 0;
    }
};

enum class BuildOutcome {
    Complete,         // snapshot present, every required row is complete
    DeadlineRefused,  // work budget exhausted -> atomic refusal, no rows kept
    CapacityRefused,  // grid exceeds the cell ceiling
    InvalidGrid,      // malformed grid dimensions
};

// Telemetry only -- no score claim. Reports goals, cells, bytes, expansions and
// completion regardless of the outcome.
struct BuildStats {
    int goals = 0;             // unique goals actually built
    int cells = 0;             // grid cells
    long expansions = 0;       // BFS edge relaxations performed
    std::size_t bytes = 0;     // distance buffer size in bytes
    BuildOutcome outcome = BuildOutcome::InvalidGrid;
    bool complete() const { return outcome == BuildOutcome::Complete; }
};

// Injected work/deadline budget for snapshot construction.
struct Budget {
    long max_expansions = -1;  // < 0 == unlimited
};

// ---------------------------------------------------------------------------
// The immutable snapshot. Constructed complete; there are no mutators, so once
// built it is a read-only value safe to copy privately into speculative /
// racing rollouts. Lookups are O(1) and allocation-free.
// ---------------------------------------------------------------------------
class GoalDistanceSnapshot {
   public:
    GoalDistanceSnapshot(int cells, std::vector<int> agent_goals,
                         std::vector<int> sorted_goals,
                         std::vector<int> goal_row, std::vector<int> rows)
        : cells_(cells),
          agent_goals_(std::move(agent_goals)),
          sorted_goals_(std::move(sorted_goals)),
          goal_row_(std::move(goal_row)),
          rows_(std::move(rows)) {}

    int cells() const { return cells_; }
    int num_agents() const { return static_cast<int>(agent_goals_.size()); }
    int agent_goal(int agent) const { return agent_goals_[agent]; }
    const std::vector<int>& sorted_goals() const { return sorted_goals_; }
    // Deduped distance buffer in sorted-unique-goal row order -- stable bytes.
    const std::vector<int>& raw_rows() const { return rows_; }

    // Unweighted distance from `cell` to `goal_cell` (kUnreachable if unreached
    // or if `goal_cell` is not a built goal). O(1), read-only, no allocation.
    int distance_to_goal(int goal_cell, int cell) const {
        if (goal_cell < 0 || goal_cell >= static_cast<int>(goal_row_.size()))
            return kUnreachable;
        if (cell < 0 || cell >= cells_) return kUnreachable;  // guarded read boundary
        const int row = goal_row_[static_cast<std::size_t>(goal_cell)];
        if (row < 0) return kUnreachable;
        return rows_[static_cast<std::size_t>(row) * cells_ + cell];
    }

    // Unweighted distance from `cell` to agent's goal (kNoGoal if the agent has
    // no usable goal). O(1), read-only, no allocation.
    int distance(int agent, int cell) const {
        const int g = agent_goals_[agent];
        if (g == kNoGoal) return kNoGoal;
        return distance_to_goal(g, cell);
    }

   private:
    int cells_;
    std::vector<int> agent_goals_;   // per agent: goal cell or kNoGoal
    std::vector<int> sorted_goals_;  // unique goal cells, ascending
    std::vector<int> goal_row_;      // cell -> row index, -1 if not a goal
    std::vector<int> rows_;          // [num_goals * cells] flat distances
};

// Result of a build: `snapshot` is present iff `stats.complete()`.
struct BuildResult {
    std::optional<GoalDistanceSnapshot> snapshot;
    BuildStats stats;
};

// ---------------------------------------------------------------------------
// Reverse BFS from `goal` over walkable cells (fixed E/S/W/N expansion). Fills
// `row` (size = cells) with unweighted distances, kUnreachable where unreached.
// Returns expansions performed, or -1 if `budget_remaining` (>= 0) is exceeded,
// in which case the caller must discard the whole snapshot (atomic refusal).
// ---------------------------------------------------------------------------
inline long reverse_bfs_row(const GridView& g, int goal, std::vector<int>& row,
                            long budget_remaining) {
    const int cells = g.cells();
    row.assign(static_cast<std::size_t>(cells), kUnreachable);
    if (!g.is_free(goal)) return 0;
    const int cols = g.cols, rows = g.rows;
    std::queue<int> open;
    row[static_cast<std::size_t>(goal)] = 0;
    open.push(goal);
    long exp = 0;
    while (!open.empty()) {
        const int n = open.front();
        open.pop();
        const int d = row[static_cast<std::size_t>(n)];
        const int r = n / cols, c = n % cols;
        const int nb[4] = {c + 1 < cols ? n + 1 : -1, r + 1 < rows ? n + cols : -1,
                           c - 1 >= 0 ? n - 1 : -1, r - 1 >= 0 ? n - cols : -1};
        for (int k = 0; k < 4; ++k) {
            const int m = nb[k];
            if (m < 0 || g.walk[static_cast<std::size_t>(m)] == 0) continue;
            if (row[static_cast<std::size_t>(m)] != kUnreachable) continue;
            if (budget_remaining >= 0 && exp >= budget_remaining) return -1;
            row[static_cast<std::size_t>(m)] = d + 1;
            ++exp;
            open.push(m);
        }
    }
    return exp;
}

// ---------------------------------------------------------------------------
// Build an immutable snapshot from the grid and a per-agent goal vector (a goal
// < 0, off-grid, or on a wall is treated as "no goal"). Unique goals are sorted
// by cell id before BFS so the deduped row buffer is byte-identical regardless
// of input agent order. On any refusal, NO partial rows are exposed.
// ---------------------------------------------------------------------------
inline BuildResult build_snapshot(const GridView& grid,
                                  const std::vector<int>& agent_goals,
                                  const Budget& budget = Budget{}) {
    BuildResult res;
    BuildStats& st = res.stats;
    const int cells = grid.cells();
    st.cells = cells;
    if (cells <= 0 || static_cast<int>(grid.walk.size()) != cells) {
        st.outcome = BuildOutcome::InvalidGrid;
        return res;
    }
    if (cells > kMaxCells) {
        st.outcome = BuildOutcome::CapacityRefused;
        return res;
    }

    const int n = static_cast<int>(agent_goals.size());
    std::vector<int> norm(static_cast<std::size_t>(n), kNoGoal);
    std::vector<int> uniq;
    for (int a = 0; a < n; ++a) {
        const int gcell = agent_goals[static_cast<std::size_t>(a)];
        if (gcell >= 0 && grid.is_free(gcell)) {
            norm[static_cast<std::size_t>(a)] = gcell;
            uniq.push_back(gcell);
        }
    }
    std::sort(uniq.begin(), uniq.end());
    uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());
    st.goals = static_cast<int>(uniq.size());

    std::vector<int> goal_row(static_cast<std::size_t>(cells), -1);
    std::vector<int> flat;
    flat.reserve(uniq.size() * static_cast<std::size_t>(cells));
    std::vector<int> row;
    long remaining = budget.max_expansions;
    for (std::size_t gi = 0; gi < uniq.size(); ++gi) {
        const long used = reverse_bfs_row(grid, uniq[gi], row, remaining);
        if (used < 0) {  // atomic refusal: discard everything built so far
            st.outcome = BuildOutcome::DeadlineRefused;
            return res;
        }
        if (remaining >= 0) remaining -= used;
        st.expansions += used;
        goal_row[static_cast<std::size_t>(uniq[gi])] = static_cast<int>(gi);
        flat.insert(flat.end(), row.begin(), row.end());
    }
    st.bytes = flat.size() * sizeof(int);
    st.outcome = BuildOutcome::Complete;
    res.snapshot.emplace(cells, std::move(norm), std::move(uniq),
                         std::move(goal_row), std::move(flat));
    return res;
}

// ---------------------------------------------------------------------------
// The FROZEN hindrance formula for candidate cell `candidate_cell` (agent i's
// prospective next cell). `neighbor_agents` are the agents standing on cells
// orthogonally adjacent to i's current cell; `current_cell[j]` is agent j's
// current cell.
//
// This is the LITERAL official code expression D->get(j,u) < D->get(j,Q_from[j])
// (plan sec 3.2). The frozen reference's DistTable returns a finite sentinel
// K=|V| for an unreachable cell, so the negative kUnreachable/kNoGoal sentinels
// are mapped to K == snap.cells() (real distances are always < cells) and the
// bare strict `<` then reproduces the reference in every case: a step to an
// unreachable cell (K < finite) is not charged; both-unreachable / no-goal
// (K < K) is not charged; but a reachable step while the neighbour's OWN cell is
// unreachable (finite < K) IS charged. A both-reachable guard would suppress
// that last case and diverge from the pinned expression (it cannot occur on a
// connected grid). STRICT `<`: equal distance is not a dodge. The exclusion is
// on the neighbour's own current cell (u == current_cell(j)).
// ---------------------------------------------------------------------------
inline int hindrance(const GoalDistanceSnapshot& snap, int candidate_cell,
                     const std::vector<int>& neighbor_agents,
                     const std::vector<int>& current_cell) {
    const int K = snap.cells();  // the reference DistTable's unreachable sentinel |V|
    const auto as_ref = [K](int d) { return d < 0 ? K : d; };
    int h = 0;
    for (int j : neighbor_agents) {
        if (current_cell[static_cast<std::size_t>(j)] == candidate_cell)
            continue;  // u == current_cell(j): staying on j's cell is not a dodge
        const int dj_c = as_ref(snap.distance(j, candidate_cell));
        const int dj_now =
            as_ref(snap.distance(j, current_cell[static_cast<std::size_t>(j)]));
        if (dj_c < dj_now) ++h;  // strict progress; finite < K charges, K < finite does not
    }
    return h;
}

// ---------------------------------------------------------------------------
// Deterministic ported sort key: (primary cost, integer hindrance H, stable
// tie). There is deliberately NO regret term (plan sec 3.2). `tie` is a
// caller-supplied stable key (e.g. cell id / step) -- NEVER a random draw.
// ---------------------------------------------------------------------------
struct HindKey {
    float primary;
    int h;
    std::uint64_t tie;
    bool operator<(const HindKey& o) const {
        if (primary != o.primary) return primary < o.primary;
        if (h != o.h) return h < o.h;
        return tie < o.tie;
    }
};

// Return candidate indices ordered by (primary, H, tie), ascending. Pure and
// deterministic: equal keys keep their original relative order (stable sort).
inline std::vector<int> stable_order(const std::vector<HindKey>& keys) {
    std::vector<int> idx(keys.size());
    for (std::size_t i = 0; i < keys.size(); ++i) idx[i] = static_cast<int>(i);
    std::stable_sort(idx.begin(), idx.end(),
                     [&](int a, int b) { return keys[a] < keys[b]; });
    return idx;
}

}  // namespace Hindrance
}  // namespace DPFork
