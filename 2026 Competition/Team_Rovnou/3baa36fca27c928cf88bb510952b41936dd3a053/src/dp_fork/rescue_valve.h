#pragma once
// ============================================================================
// src/dp_fork/rescue_valve.h -- stall-triggered LaCAM deadlock rescue valve.
// NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.1.
//
// The shipped planner is greedy (guide-A* + causalPIBT); on a dense map a small
// set of agents can enter a *live cyclic mutual block* (a head-on swap or a
// rotational k-cycle) that the per-tick priority scheme keeps re-deriving --
// each agent waits for a cell held by the next agent in the cycle, forever.
// LaCAM's systematic configuration-space search is exactly the backtracking
// primitive that resolves those, but running it over the whole fleet every
// tick is prohibitively expensive (and is why lacam_*.h ships gate-OFF).
//
// This module is the OTHER use of the same LaCAM core: a *rescue valve*. It
// (1) detects, with pure integer bookkeeping, the small deadlocked subset, and
// (2) runs a HARD-budget windowed LaCAM on that subset ALONE, with every other
// agent's occupied cell walled off, then commits only the first step. If the
// budget is exhausted or no progress is found, the subset simply keeps waiting
// (a STOP is always collision-safe), so the valve can never make things worse
// than the deadlock it was called on.
//
// Collision-safety has two independent guarantees:
//   * By construction: the rescued agents were all going to WAIT this tick, so
//     the rest of the fleet's committed plan assumes they stay put; the valve
//     walls off every non-subset current AND committed-next cell, so a rescued
//     first move cannot enter a cell another agent occupies now or moves into.
//   * As a net: the executor (default_executor.cpp) reserves vertex/edge/swap
//     on a per-tick board and downgrades any conflicting move to STOP, so even
//     an imperfect override can only cost throughput, never validity.
//
// The pure core (gates + detect_cycle + solve_subset + StreakTracker) is
// framework-independent -- it depends only on the header-only LaCAM(loc,ori)
// core -- so it is unit-testable in isolation (tests/rescue_valve_test.cpp),
// per the layer-bench doctrine. The SharedEnvironment-facing driver lives in
// planner.cpp, which already owns the env, the guide heuristic, and `actions`.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "lacam_grid.h"
#include "lacam_pibt.h"
#include "lacam_search.h"
#include "lacam_state.h"

namespace DPFork {
namespace Rescue {

namespace L = ::DPFork::Lacam;

// ---------------------------------------------------------------------------
// Env gates. All default OFF / conservative so an unset environment is
// byte-identical to the historical planner (the valve never runs).
// ---------------------------------------------------------------------------

// LORR_RESCUE=on|1 arms the valve. Read once (a decision knob may not flip
// mid-run without a fresh binary, matching every other fork gate).
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_RESCUE");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// LORR_RESCUE_BUDGET: hard cap on LaCAM node expansions per rescue solve.
// The whole point of the valve is bounded cost even at maximum density, where
// complete search is most expensive; a non-positive value falls back to the
// default rather than "unbounded" (0 means unbounded to LacamSearch).
inline long long budget() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_RESCUE_BUDGET");
        if (p == nullptr || *p == '\0') return 2000LL;
        const long long n = std::atoll(p);
        return n > 0 ? n : 2000LL;
    }();
    return v;
}

// LORR_RESCUE_MAXN: largest deadlocked subset the valve will try to solve.
// Larger subsets make the sub-search combinatorially harder for little extra
// throughput, so the detector rejects any cycle above this size.
inline int max_subset() {
    static const int v = [] {
        const char* p = std::getenv("LORR_RESCUE_MAXN");
        if (p == nullptr || *p == '\0') return 8;
        const int n = std::atoi(p);
        return n >= 2 ? n : 8;
    }();
    return v;
}

// LORR_RESCUE_MIN: consecutive same-cell ticks before an agent is considered
// stuck. Below this the ordinary planner is presumed to still be making
// progress, so the valve stays out of its way.
inline int min_stuck() {
    static const int v = [] {
        const char* p = std::getenv("LORR_RESCUE_MIN");
        if (p == nullptr || *p == '\0') return 5;
        const int n = std::atoi(p);
        return n >= 1 ? n : 5;
    }();
    return v;
}

// LORR_RESCUE_WINDOW: receding-horizon depth of the sub-solve. The valve only
// commits the first step, so a short window is enough to break the cycle.
inline int window() {
    static const int v = [] {
        const char* p = std::getenv("LORR_RESCUE_WINDOW");
        if (p == nullptr || *p == '\0') return 8;
        const int n = std::atoi(p);
        return n >= 1 ? n : 8;
    }();
    return v;
}

// ---------------------------------------------------------------------------
// Pure deadlock detection.
// ---------------------------------------------------------------------------

// The free orthogonal neighbour of `loc` that most reduces the cell-level
// cost-to-go toward `goal`, or -1 if no neighbour improves on staying put.
// This is the cell the agent *wants* to step into next; if another stuck agent
// sits there, that is a blocking dependency edge.
inline int desired_next_cell(const L::Grid& grid, int loc, int goal,
                             const L::CostToGo& h) {
    if (loc < 0 || goal < 0) return -1;
    auto cell_h = [&](int cell) {
        int best = -1;
        for (int o = 0; o < 4; ++o) {
            const int d = h(goal, cell, o);
            if (d >= 0 && (best < 0 || d < best)) best = d;
        }
        return best;
    };
    const int here = cell_h(loc);
    std::vector<int> nbrs;
    grid.cell_neighbors(loc, nbrs);
    int best_cell = -1;
    int best_cost = here;  // must strictly improve on staying at `loc`
    for (const int nb : nbrs) {
        const int c = cell_h(nb);
        if (c < 0) continue;
        if (best_cost < 0 || c < best_cost) {
            best_cost = c;
            best_cell = nb;
        }
    }
    return best_cell;
}

// Detect a wait-blocked dependency cycle among the stuck fleet.
//
// A candidate agent is one that (a) has somewhere to go (goal != current cell),
// (b) has been stuck >= min_stuck ticks, and (c) is committed to WAIT this
// tick. Each candidate has at most one out-edge: to the candidate occupying
// its desired-next cell. That makes the candidate sub-graph *functional* (out-
// degree <= 1), so a cycle is found by walking the chain until it repeats.
//
// Returns the agent ids of the first cycle whose length is in [2, max_n], or
// an empty vector (no rescuable deadlock). A single agent stuck behind a wall
// has no out-edge and is correctly ignored.
inline std::vector<int> detect_cycle(
    const L::Grid& grid, const std::vector<L::State>& poses,
    const std::vector<int>& goal, const std::vector<int>& streak,
    const std::vector<std::uint8_t>& wait_committed, int min_stuck, int max_n,
    const L::CostToGo& h) {
    const int n = static_cast<int>(poses.size());
    if (n == 0) return {};

    // occupant[cell] = the agent currently on it (-1 if empty).
    std::vector<int> occupant(grid.cells(), -1);
    for (int a = 0; a < n; ++a) {
        const int loc = poses[a].loc;
        if (loc >= 0 && loc < grid.cells()) occupant[loc] = a;
    }

    // is_candidate[a] and the single out-edge to another candidate (-1 = none).
    std::vector<std::uint8_t> is_cand(n, 0);
    std::vector<int> out(n, -1);
    for (int a = 0; a < n; ++a) {
        if (a >= static_cast<int>(streak.size()) ||
            a >= static_cast<int>(wait_committed.size()) ||
            a >= static_cast<int>(goal.size()))
            continue;
        const int loc = poses[a].loc;
        if (loc < 0 || goal[a] < 0 || goal[a] == loc) continue;  // nowhere to go
        if (streak[a] < min_stuck || !wait_committed[a]) continue;
        is_cand[a] = 1;
    }
    for (int a = 0; a < n; ++a) {
        if (!is_cand[a]) continue;
        const int nb = desired_next_cell(grid, poses[a].loc, goal[a], h);
        if (nb < 0) continue;
        const int occ = occupant[nb];
        if (occ >= 0 && occ != a && is_cand[occ]) out[a] = occ;
    }

    // Functional-graph cycle extraction. color: 0=unseen, 1=on current path,
    // 2=fully explored (cannot be on a fresh cycle).
    std::vector<std::uint8_t> color(n, 0);
    for (int s = 0; s < n; ++s) {
        if (!is_cand[s] || color[s] != 0) continue;
        std::vector<int> path;
        int u = s;
        while (u != -1 && is_cand[u] && color[u] == 0) {
            color[u] = 1;
            path.push_back(u);
            u = out[u];
        }
        if (u != -1 && is_cand[u] && color[u] == 1) {
            // Found a cycle: it is the suffix of `path` starting at `u`.
            const auto it = std::find(path.begin(), path.end(), u);
            std::vector<int> cycle(it, path.end());
            if (static_cast<int>(cycle.size()) >= 2 &&
                static_cast<int>(cycle.size()) <= max_n) {
                std::sort(cycle.begin(), cycle.end());
                // Mark the walked path explored before returning.
                for (const int v : path) color[v] = 2;
                return cycle;
            }
        }
        for (const int v : path) color[v] = 2;
    }
    return {};
}

// ---------------------------------------------------------------------------
// Pure subset solve.
// ---------------------------------------------------------------------------

struct Moves {
    std::vector<int> agents;         // subset agent ids (parallel to actions)
    std::vector<L::Action> actions;  // first-step action per subset agent
    bool solved = false;             // true only if a safe, progressing step
    long long expansions = 0;        // LaCAM node expansions consumed
};

// Solve the deadlocked subset `S` in isolation and return each subset agent's
// first step, iff that step strictly improves total cost-to-go AND is provably
// collision-free. Every non-subset current/committed-next cell is passed in
// `obstacle_cells` and walled off on a private grid copy, so the sub-search
// cannot route a rescued agent through the frozen rest of the fleet.
//
// `h` (optional) is the caller's map-wide heuristic; when empty the grid's own
// backward-BFS self-heuristic (which respects the temporary walls) is used --
// correct but O(cells) per goal, so production passes the env heuristic.
inline Moves solve_subset(const L::Grid& base_grid, const std::vector<int>& S,
                          const std::vector<L::State>& poses,
                          const std::vector<int>& goal,
                          const std::vector<int>& obstacle_cells,
                          long long budget, int window, std::uint32_t seed,
                          const L::CostToGo& h = {}) {
    Moves out;
    const int m = static_cast<int>(S.size());
    if (m < 2) return out;

    // Private grid: wall every frozen non-subset cell, then re-open the subset's
    // own start cells defensively (a start must never be a wall).
    L::Grid sub = base_grid;
    for (const int c : obstacle_cells) sub.set_wall(c);
    for (const int a : S) {
        if (a >= 0 && a < static_cast<int>(poses.size())) sub.set_free(poses[a].loc);
    }

    L::Config starts(m);
    std::vector<int> goals_S(m);
    for (int k = 0; k < m; ++k) {
        starts[k] = poses[S[k]];
        goals_S[k] = goal[S[k]];
    }

    L::LacamSearch search(sub, goals_S, seed, L::PibtConfig{}, {}, h);
    const L::WindowedResult res =
        search.solve_windowed(starts, window, budget, /*budget_us=*/0);
    out.expansions = res.expansions;

    // Need at least one step of plan and a strict progress improvement, else the
    // subset is better off waiting (no churn on an unbreakable jam).
    if (res.plan.size() < 2 || res.init_h < 0 || res.best_h < 0 ||
        res.best_h >= res.init_h)
        return out;

    const L::Config& next = res.plan[1];
    if (static_cast<int>(next.size()) != m) return out;

    // Defensive collision re-check: no two subset agents share a next cell, and
    // no subset next cell lands on a frozen obstacle cell (walls should already
    // forbid this; assert it so a core regression can never leak a bad move).
    std::vector<int> next_locs(m);
    for (int k = 0; k < m; ++k) next_locs[k] = next[k].loc;
    for (int k = 0; k < m; ++k) {
        for (int j = k + 1; j < m; ++j)
            if (next_locs[k] == next_locs[j]) return out;
    }
    for (int k = 0; k < m; ++k) {
        for (const int c : obstacle_cells)
            if (next_locs[k] == c) return out;
    }

    out.agents = S;
    out.actions.resize(m);
    bool any_act = false;
    for (int k = 0; k < m; ++k) {
        out.actions[k] = L::action_of(starts[k], next[k]);
        // A rotation to face the escape direction is a legitimate first step of
        // a (loc,ori) deadlock break -- the agent must turn before it can move
        // out -- so any non-WAIT action counts as the valve doing real work.
        if (out.actions[k] != L::W) any_act = true;
    }
    // A rescue that leaves the whole subset waiting breaks no cycle -- wait.
    if (!any_act) return out;
    out.solved = true;
    return out;
}

// ---------------------------------------------------------------------------
// Per-agent same-cell streak tracker (framework-independent). The driver feeds
// it the raw location vector each tick; it maintains the consecutive-stall
// count the detector reads. Deterministic, no wall clock.
// ---------------------------------------------------------------------------
struct StreakTracker {
    std::vector<int> last_loc;
    std::vector<int> streak;

    // Update streaks from this tick's locations; returns the streak vector.
    const std::vector<int>& update(const std::vector<int>& locs) {
        const int n = static_cast<int>(locs.size());
        if (static_cast<int>(last_loc.size()) != n) {
            last_loc.assign(n, -1);
            streak.assign(n, 0);
        }
        for (int i = 0; i < n; ++i) {
            streak[i] = (locs[i] == last_loc[i]) ? streak[i] + 1 : 0;
            last_loc[i] = locs[i];
        }
        return streak;
    }
};

}  // namespace Rescue
}  // namespace DPFork
