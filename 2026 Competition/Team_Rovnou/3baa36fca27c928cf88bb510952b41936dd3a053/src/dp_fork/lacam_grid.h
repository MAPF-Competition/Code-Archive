#pragma once
// ============================================================================
// src/dp_fork/lacam_grid.h -- the (loc,ori) successor model + rotation-aware
// cost-to-go heuristic for the LaCAM(loc,ori) search core.
//
// A `Grid` is a framework-independent 4-orientation grid: walkable cells plus
// the per-timestep action model {FW, CR, CCR, W}. It provides
//   * successors(State)  -- the legal one-timestep moves out of a state, and
//   * goal_dist(goal)    -- the exact rotation-aware cost-to-go table (in
//                           timesteps/actions) from every (loc,ori) to a goal
//                           cell, computed by a single backward BFS.
//
// The heuristic is rotation-aware BY CONSTRUCTION: a turn is a 1-timestep edge
// in the same graph the search expands, so an agent that must rotate to leave a
// dead-end is charged for it -- the exact information the orientation-free
// academic LaCAM throws away. In production the same h is served by the shipped
// orient_h.h / dist_oracle.h; this self-contained version is for unit tests and
// the arena. Header-only, no SharedEnvironment dependency.
// ============================================================================

#include <cstdint>
#include <functional>
#include <queue>
#include <unordered_map>
#include <vector>

#include "lacam_state.h"

namespace DPFork {
namespace Lacam {

// One legal successor of a state: the resulting (loc,ori) and the action taken.
struct Succ {
    State to;
    Action act;
};

// Rotation-aware cost-to-go provider: timesteps for an agent at (loc,ori) to
// reach `goal_loc` (any arrival heading), or < 0 if unreachable. Injected into
// the search so the framework-independent core can be backed either by the
// self-contained Grid heuristic (unit tests / arena) or, in production, by the
// shipped OrientH / DistOracle tables over a real SharedEnvironment -- the
// latter served on demand (no full (loc,ori) table, which is infeasible at iron
// scale: 3.44M cells x 4).
using CostToGo = std::function<int(int goal_loc, int loc, int ori)>;

// Cell-level cost-to-go = the minimum over arrival orientations (an agent only
// needs to occupy the cell; its heading there is free to choose).
inline int cell_cost_to_go(const CostToGo& h, int goal_loc, int loc) {
    int best = -1;
    for (int o = 0; o < 4; ++o) {
        const int d = h(goal_loc, loc, o);
        if (d >= 0 && (best < 0 || d < best)) best = d;
    }
    return best;
}

class Grid {
   public:
    int rows = 0;
    int cols = 0;
    std::vector<uint8_t> walk;  // rows*cols, 1 = walkable, 0 = wall

    Grid() = default;
    Grid(int r, int c) : rows(r), cols(c), walk(r * c, 1) {}

    // A fully-open r x c grid (every cell walkable).
    static Grid open(int r, int c) { return Grid(r, c); }

    int cells() const { return rows * cols; }
    bool in_grid(int loc) const { return loc >= 0 && loc < rows * cols; }
    bool is_free(int loc) const { return in_grid(loc) && walk[loc] != 0; }
    void set_wall(int loc) {
        if (in_grid(loc)) walk[loc] = 0;
        goal_cache_.clear();  // invalidate cached heuristics
    }
    void set_free(int loc) {
        if (in_grid(loc)) walk[loc] = 1;
        goal_cache_.clear();
    }

    // The cell one step forward of `loc` in heading `ori`, or -1 if that step
    // leaves the grid or hits a wall. Computed via (row,col) so a move never
    // wraps across a row boundary.
    int forward_cell(int loc, int ori) const {
        const int r = loc / cols, c = loc % cols;
        int nr = r, nc = c;
        switch (ori) {
            case 0: nc = c + 1; break;  // East
            case 1: nr = r + 1; break;  // South
            case 2: nc = c - 1; break;  // West
            case 3: nr = r - 1; break;  // North
            default: return -1;
        }
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) return -1;
        const int nloc = nr * cols + nc;
        return walk[nloc] ? nloc : -1;
    }

    // The cell one step BEHIND `loc` in heading `ori` (i.e. the cell from which
    // a forward move in heading `ori` arrives at `loc`); -1 if off-grid/wall.
    int behind_cell(int loc, int ori) const {
        return forward_cell(loc, (ori + 2) & 3);
    }

    // The free orthogonally-adjacent cells of `loc` (up to 4), regardless of
    // orientation. Used by the hindrance tie-break to find neighbouring agents.
    void cell_neighbors(int loc, std::vector<int>& out) const {
        out.clear();
        const int r = loc / cols, c = loc % cols;
        if (c + 1 < cols && walk[loc + 1]) out.push_back(loc + 1);
        if (r + 1 < rows && walk[loc + cols]) out.push_back(loc + cols);
        if (c - 1 >= 0 && walk[loc - 1]) out.push_back(loc - 1);
        if (r - 1 >= 0 && walk[loc - cols]) out.push_back(loc - cols);
    }

    // Cell-level cost-to-go for an agent with the given goal table: the minimum
    // over arrival orientations of the rotation-aware cost-to-go to reach `loc`.
    // (An agent only needs to occupy the cell; its heading there is free to pick.)
    int cell_cost_to_go(const std::vector<int>& gd, int loc) const {
        int best = -1;
        for (int o = 0; o < 4; ++o) {
            const int d = gd[loc * 4 + o];
            if (d >= 0 && (best < 0 || d < best)) best = d;
        }
        return best;
    }

    // The legal one-timestep successors of `s`: forward (only when the cell
    // ahead is free), clockwise rotation, counter-clockwise rotation, and wait.
    // Each is a unit-cost edge. `out` is cleared first.
    void successors(const State& s, std::vector<Succ>& out) const {
        out.clear();
        const int fwd = forward_cell(s.loc, s.ori);
        if (fwd >= 0) out.push_back({State{fwd, s.ori}, FW});
        out.push_back({State{s.loc, rotate_cw(s.ori)}, CR});
        out.push_back({State{s.loc, rotate_ccw(s.ori)}, CCR});
        out.push_back({State{s.loc, s.ori}, W});
    }

    // Exact rotation-aware cost-to-go (in timesteps) from every (loc,ori) to the
    // goal CELL (any arrival orientation), indexed [loc*4 + ori]. Unreachable
    // states are -1. Computed once per goal by a backward BFS over reversed
    // action edges and cached.
    const std::vector<int>& goal_dist(int goal_loc) const {
        auto it = goal_cache_.find(goal_loc);
        if (it != goal_cache_.end()) {
            it->second.stamp = ++goal_tick_;
            return it->second.dist;
        }
        // Bound the lazy cache: each table is cells()*4 ints, so unbounded
        // growth OOMs at iron scale (audit HIGH). Evict the least-recently-used
        // table when at capacity (deterministic: unique stamps).
        if (goal_cache_.size() >= kGoalCacheCap) {
            auto victim = goal_cache_.begin();
            for (auto jt = goal_cache_.begin(); jt != goal_cache_.end(); ++jt)
                if (jt->second.stamp < victim->second.stamp) victim = jt;
            goal_cache_.erase(victim);
        }

        const int N = cells() * 4;
        std::vector<int> dist(N, -1);
        std::queue<int> q;
        // arriving at the goal cell with any heading costs 0.
        for (int o = 0; o < 4; ++o) {
            if (is_free(goal_loc)) {
                dist[goal_loc * 4 + o] = 0;
                q.push(goal_loc * 4 + o);
            }
        }
        while (!q.empty()) {
            const int v = q.front();
            q.pop();
            const int vloc = v / 4, vori = v % 4;
            // predecessors u with a forward action u -> v:
            //   FW : u = (cell behind v in heading vori, vori)
            const int back = behind_cell(vloc, vori);
            if (back >= 0) relax(dist, q, back * 4 + vori, dist[v] + 1);
            //   CR : u = (vloc, vori-1)  (since (u.ori+1)&3 == vori)
            relax(dist, q, vloc * 4 + ((vori + 3) & 3), dist[v] + 1);
            //   CCR: u = (vloc, vori+1)  (since (u.ori+3)&3 == vori)
            relax(dist, q, vloc * 4 + ((vori + 1) & 3), dist[v] + 1);
            // W is a self-loop; it never improves a shortest path.
        }
        Entry e;
        e.dist = std::move(dist);
        e.stamp = ++goal_tick_;
        return goal_cache_.emplace(goal_loc, std::move(e)).first->second.dist;
    }

    // A CostToGo backed by this grid's self-contained backward-BFS tables, for
    // unit tests and the arena (production injects an OrientH-backed one).
    CostToGo make_self_heuristic() const {
        return [this](int goal_loc, int loc, int ori) -> int {
            return goal_dist(goal_loc)[loc * 4 + ori];
        };
    }

   private:
    static void relax(std::vector<int>& dist, std::queue<int>& q, int u, int d) {
        if (dist[u] == -1) {
            dist[u] = d;
            q.push(u);
        }
    }

    // Lazy per-goal cost-to-go cache (mutable so the heuristic can be queried
    // through a const Grid, mirroring orient_h.h's lazy table). LRU-bounded to
    // kGoalCacheCap tables so it cannot grow without bound at iron scale.
    struct Entry {
        std::vector<int> dist;
        std::uint64_t stamp = 0;
    };
    static constexpr std::size_t kGoalCacheCap = 1024;
    mutable std::unordered_map<int, Entry> goal_cache_;
    mutable std::uint64_t goal_tick_ = 0;
};

}  // namespace Lacam
}  // namespace DPFork
