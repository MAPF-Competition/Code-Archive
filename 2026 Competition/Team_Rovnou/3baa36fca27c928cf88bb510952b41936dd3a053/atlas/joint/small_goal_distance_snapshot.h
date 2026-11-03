#pragma once
// atlas::SmallGoalDistanceSnapshot -- an IMMUTABLE, unweighted reverse-BFS distance
// snapshot for the small-map PIBT tie-breaking (Hindrance) port. Framework-FREE:
// standard library + atlas headers only.
//
// PROVENANCE. This deliberately reproduces the `dist` semantics of the frozen
// reference DistTable (Okumura & Nagai, "Lightweight and Effective Preference
// Construction in PIBT", SoCS 2025; repository HirokiNagai-39/pibt-tiebreaking, MIT,
// commit 36b2c28b3f0fcdcbb9824b6556207c7552a5e461, src/dist_table.cpp): a per-goal
// unweighted graph distance over a fixed 4-neighbourhood. The reference returns a
// finite sentinel K=|V| for an unreachable cell; here that is the explicit kUnreachable
// sentinel below, so the Hindrance arithmetic that reads this snapshot can mirror the
// reference "K < finite is false" behaviour without a magic large number.
//
// WHY A SEPARATE SNAPSHOT AND NOT GoalDistance. GoalDistance is lazy and mutable: a
// query grows a field and spends the window's expansion budget, so calling it for the
// extra Hindrance lookups would change what later incumbent rankings observe (the
// observer effect the port plan calls out, section 6). This snapshot is built once,
// immutable thereafter, and answers in O(1) with no allocation and no shared cache.
//
// REFUSAL IS ATOMIC. Construction takes an injected work budget (reverse-BFS cell
// expansions -- a deterministic stand-in for a deadline, never a wall clock). If the
// budget runs out before EVERY required row has settled its whole component, the WHOLE
// snapshot is kBudgetCut and retains NO partial rows: the caller must fall back to
// incumbent ranking for the entire PIBT call rather than mix complete and missing rows.
#include <cstdint>
#include <vector>

namespace atlas {

// The outcome of a construction attempt. `available()` is true only for kAvailable.
enum class SnapshotStatus {
    kAvailable,    // every required reverse-BFS row settled its whole component
    kOverCeiling,  // rows*cols exceeded the capability ceiling (or malformed geometry)
    kBudgetCut,    // the work budget ran out before a required row completed
};

class SmallGoalDistanceSnapshot {
public:
    // Distances live far below these, so the sentinels are unambiguous.
    static constexpr int kUnreachable = 1 << 29;        // no path from cell to goal
    static constexpr int kNoGoal = (1 << 29) + 1;       // goal < 0, out of range, or unregistered
    // First-implementation capability ceiling. maze-32-32-2 (1024 cells) and
    // room-64-64-16 (4096 cells) both fit; anything larger constructs Unavailable.
    static constexpr int kCapabilityCeilingCells = 4096;

    // Build an immutable snapshot.
    //   walkable: row-major, `cell == 1` is a WALL (blocked); anything else is walkable.
    //             This is the exact convention of atlas::GridView and src/Grid.cpp, and
    //             the free-cell test the frozen reference uses.
    //   goals:    one goal cell per robot; a negative or out-of-range entry means "no
    //             goal" and is skipped. Unique goals are sorted by cell id before
    //             construction, so the produced bytes are independent of goal order.
    //   budget:   maximum total reverse-BFS cell expansions the construction may spend.
    // Returns kOverCeiling when rows*cols exceeds the ceiling (or geometry is malformed),
    // kBudgetCut when the budget is exhausted before a required row completes, and
    // kAvailable otherwise. A non-available snapshot exposes no distance rows.
    static SmallGoalDistanceSnapshot build(int rows, int cols,
                                           const std::vector<int>& walkable,
                                           const std::vector<int>& goals,
                                           long long budget);

    SnapshotStatus status() const { return status_; }
    bool available() const { return status_ == SnapshotStatus::kAvailable; }

    // O(1) read-only distance from `from_cell` to `goal_cell` over the unweighted
    // 4-connected walkable grid. The row is a reverse BFS rooted at the goal, so this is
    // the value the reference DistTable::get(agent_whose_goal_is_goal_cell, from_cell)
    // returns.
    //   snapshot not available            -> kNoGoal (caller must have checked available())
    //   goal_cell < 0 / out of range / not registered -> kNoGoal
    //   from_cell out of range / wall / no path       -> kUnreachable
    // Never allocates, never mutates: it indexes pre-sized vectors and returns an int.
    int distance(int goal_cell, int from_cell) const;

    // Telemetry (counts only -- no score claim).
    long long unique_goal_count() const { return static_cast<long long>(rows_dist_.size()); }
    long long total_bfs_expansions() const { return expansions_; }
    long long field_bytes() const;
    int rows() const { return rows_; }
    int cols() const { return cols_; }

    // A deterministic fingerprint of the settled distance rows in sorted-goal order.
    // Two constructions from the same grid and the same UNIQUE goal set produce the same
    // fingerprint regardless of the order or multiplicity of the input goals vector.
    std::uint64_t fingerprint() const { return fingerprint_; }

private:
    SmallGoalDistanceSnapshot() = default;

    int rows_ = 0;
    int cols_ = 0;
    int cells_ = 0;
    SnapshotStatus status_ = SnapshotStatus::kOverCeiling;
    // goal_to_row_[cell] = index into rows_dist_, or -1 when `cell` is not a goal.
    // Empty when the snapshot is not available (no partial rows are ever exposed).
    std::vector<int> goal_to_row_;
    // rows_dist_[r][cell] = distance from cell to the r-th unique goal (sorted ascending
    // by cell id), or kUnreachable.
    std::vector<std::vector<int>> rows_dist_;
    long long expansions_ = 0;
    std::uint64_t fingerprint_ = 0;
};

// SEPARATE small eligibility predicate, kept OUT of the pure BFS geometry so the
// snapshot can be built and tested on any grid within the ceiling. The registered
// small-map signatures are maze-32-32-2 (32x32) and room-64-64-16 (64x64).
bool is_eligible_signature(int rows, int cols);

}  // namespace atlas
