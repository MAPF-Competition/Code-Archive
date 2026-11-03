#pragma once
// ============================================================================
// arena_grid.h -- map parsing + distance oracles for the planner arena.
//
// Owns:
//   * parse_grid()          : ASCII string literal -> arena::Grid
//                             ('.' = walkable, anything else = wall; the
//                             framework's map[loc]!=0 obstacle convention is
//                             inverted here per arena_types.h Grid contract).
//   * bfs_dists()           : plain 4-neighbor BFS cell-distance oracle.
//   * rot_lb_steps()        : EXACT rotation-aware lower bound from
//                             (loc, ori) to a destination cell -- 4-layer BFS
//                             over (cell, orientation) states where FW, CR and
//                             CCR each cost 1 step (unit costs => plain BFS is
//                             exact). Used by Metrics stretch (arena_types.h
//                             Metrics comment) and by reference planners.
//   * RotLbTable            : the same bound for ALL (loc, ori) states to one
//                             goal cell (backward BFS), for planners/metrics
//                             that query one goal many times.
//
// House rules: C++17, standard library only, deterministic (no randomness in
// this file at all), English comments.
// ============================================================================

#include <cassert>
#include <cstdint>
#include <string>
#include <vector>

#include "arena_types.h"

namespace arena {

// ----------------------------------------------------------------------------
// Map parsing
// ----------------------------------------------------------------------------
// Input format: rows separated by '\n'. Leading/trailing empty lines are
// ignored (so raw literals may start with a newline). All non-empty rows must
// have the same length. '.' is walkable; every other character is a wall
// ('@', '#', 'T', ... -- matches common MAPF benchmark conventions).
inline Grid parse_grid(const std::string& text) {
    std::vector<std::string> rows;
    std::string cur;
    for (char ch : text) {
        if (ch == '\n') {
            if (!cur.empty()) rows.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(ch);
        }
    }
    if (!cur.empty()) rows.push_back(cur);

    Grid g;
    g.rows = static_cast<int>(rows.size());
    g.cols = rows.empty() ? 0 : static_cast<int>(rows[0].size());
    assert(g.rows > 0 && g.cols > 0 && "parse_grid: empty map");
    g.walk.assign(static_cast<size_t>(g.rows) * static_cast<size_t>(g.cols), 0);
    for (int r = 0; r < g.rows; ++r) {
        assert(static_cast<int>(rows[static_cast<size_t>(r)].size()) == g.cols &&
               "parse_grid: ragged rows");
        for (int c = 0; c < g.cols; ++c) {
            const char ch = rows[static_cast<size_t>(r)][static_cast<size_t>(c)];
            g.walk[static_cast<size_t>(g.index(r, c))] = (ch == '.') ? 1 : 0;
        }
    }
    return g;
}

// ----------------------------------------------------------------------------
// Plain BFS cell-distance oracle (orientation-blind)
// ----------------------------------------------------------------------------
// dists[loc] = minimum number of cell moves from src to loc over walkable
// cells (4-neighborhood), or -1 if unreachable / not walkable. This is the
// classic distance oracle planners precompute in init(); it is NOT the
// stretch lower bound (that one is rotation-aware, below).
inline std::vector<int> bfs_dists(const Grid& g, int src) {
    std::vector<int> dist(static_cast<size_t>(g.size()), -1);
    if (!g.walkable(src)) return dist;
    std::vector<int> queue;  // vector-as-FIFO: deterministic, cache-friendly
    queue.reserve(static_cast<size_t>(g.size()));
    dist[static_cast<size_t>(src)] = 0;
    queue.push_back(src);
    for (size_t head = 0; head < queue.size(); ++head) {
        const int loc = queue[head];
        const int d = dist[static_cast<size_t>(loc)];
        for (int ori = 0; ori < 4; ++ori) {  // fixed E,S,W,N order: deterministic
            const int nxt = g.neighbor(loc, ori);
            if (nxt >= 0 && dist[static_cast<size_t>(nxt)] < 0) {
                dist[static_cast<size_t>(nxt)] = d + 1;
                queue.push_back(nxt);
            }
        }
    }
    return dist;
}

// ----------------------------------------------------------------------------
// Rotation-aware (loc, ori) lower bound
// ----------------------------------------------------------------------------
// State space: (cell, orientation), 4 layers over the grid. Transitions, each
// costing exactly 1 planner step (== max_counter sim ticks when converted):
//   FW  : (loc, o) -> (neighbor(loc,o), o)
//   CR  : (loc, o) -> (loc, (o+1)&3)
//   CCR : (loc, o) -> (loc, (o+3)&3)
// All edges have unit cost, so breadth-first search returns the EXACT minimum
// number of steps "cells + minimal turns along some shortest action sequence".
// W never helps in a static single-agent relaxation, so it is excluded; the
// result is therefore a true lower bound on actual_ticks / max_counter for
// the real multi-agent run (delays and conflicts only add ticks).

inline int rot_state(int loc, int ori) { return loc * 4 + (ori & 3); }

// Forward single query with early exit: minimum steps from (src_loc, src_ori)
// to ANY orientation at cell dst. Returns -1 if unreachable, 0 if already
// standing on dst (Metrics excludes lb == 0 segments per arena_types.h).
inline int rot_lb_steps(const Grid& g, int src_loc, int src_ori, int dst) {
    if (!g.walkable(src_loc) || !g.walkable(dst)) return -1;
    if (src_loc == dst) return 0;
    std::vector<int> dist(static_cast<size_t>(g.size()) * 4, -1);
    std::vector<int> queue;
    queue.reserve(static_cast<size_t>(g.size()) * 4);
    const int s0 = rot_state(src_loc, src_ori);
    dist[static_cast<size_t>(s0)] = 0;
    queue.push_back(s0);
    for (size_t head = 0; head < queue.size(); ++head) {
        const int st = queue[head];
        const int loc = st / 4, ori = st & 3;
        const int d = dist[static_cast<size_t>(st)];
        // Successor order FW, CR, CCR is fixed (determinism; result invariant).
        const int fw = g.neighbor(loc, ori);
        const int succ[3] = {fw >= 0 ? rot_state(fw, ori) : -1,
                             rot_state(loc, (ori + 1) & 3),
                             rot_state(loc, (ori + 3) & 3)};
        for (int k = 0; k < 3; ++k) {
            const int ns = succ[k];
            if (ns < 0 || dist[static_cast<size_t>(ns)] >= 0) continue;
            if (ns / 4 == dst) return d + 1;  // early exit: BFS depth is exact
            dist[static_cast<size_t>(ns)] = d + 1;
            queue.push_back(ns);
        }
    }
    return -1;
}

// Backward table: steps[rot_state(loc, ori)] = exact minimum steps from
// (loc, ori) to the goal CELL (any arrival orientation), or -1 unreachable.
// Built with one backward BFS seeded at all four (goal, ori) states; useful
// when one goal is queried from many states (planner heuristics, batched
// metrics). Predecessor edges of (l, o):
//   via FW : (p, o) with neighbor(p, o) == l  (p = l - move_delta(o), guarded
//            against east/west row wrap exactly like Grid::neighbor)
//   via CR : (l, (o+3)&3)      via CCR : (l, (o+1)&3)
struct RotLbTable {
    int goal = -1;
    std::vector<int> steps;  // size grid.size()*4, -1 = unreachable

    int at(int loc, int ori) const {
        const size_t i = static_cast<size_t>(rot_state(loc, ori));
        return i < steps.size() ? steps[i] : -1;
    }
};

inline RotLbTable rot_lb_table_to_goal(const Grid& g, int goal) {
    RotLbTable t;
    t.goal = goal;
    t.steps.assign(static_cast<size_t>(g.size()) * 4, -1);
    if (!g.walkable(goal)) return t;
    std::vector<int> queue;
    queue.reserve(static_cast<size_t>(g.size()) * 4);
    for (int o = 0; o < 4; ++o) {
        t.steps[static_cast<size_t>(rot_state(goal, o))] = 0;
        queue.push_back(rot_state(goal, o));
    }
    for (size_t head = 0; head < queue.size(); ++head) {
        const int st = queue[head];
        const int loc = st / 4, ori = st & 3;
        const int d = t.steps[static_cast<size_t>(st)];
        // FW predecessor: the cell whose forward neighbor along `ori` is loc.
        int p = -1;
        switch (ori) {
            case 0: p = (g.col_of(loc) > 0) ? loc - 1 : -1; break;            // E
            case 1: p = (g.row_of(loc) > 0) ? loc - g.cols : -1; break;       // S
            case 2: p = (g.col_of(loc) < g.cols - 1) ? loc + 1 : -1; break;   // W
            default: p = (g.row_of(loc) < g.rows - 1) ? loc + g.cols : -1;    // N
        }
        const int pred[3] = {
            (p >= 0 && g.walkable(p)) ? rot_state(p, ori) : -1,  // undo FW
            rot_state(loc, (ori + 3) & 3),                       // undo CR
            rot_state(loc, (ori + 1) & 3)};                      // undo CCR
        for (int k = 0; k < 3; ++k) {
            const int ps = pred[k];
            if (ps < 0 || t.steps[static_cast<size_t>(ps)] >= 0) continue;
            t.steps[static_cast<size_t>(ps)] = d + 1;
            queue.push_back(ps);
        }
    }
    return t;
}

// ----------------------------------------------------------------------------
// Sanity helper
// ----------------------------------------------------------------------------
// True iff every walkable cell is reachable from every other (single
// connected component). Task generators draw uniform walkable goals, so all
// arena maps MUST satisfy this; the harness should assert it once per map.
inline bool grid_connected(const Grid& g) {
    int first = -1, walkable_count = 0;
    for (int loc = 0; loc < g.size(); ++loc) {
        if (g.walkable(loc)) {
            ++walkable_count;
            if (first < 0) first = loc;
        }
    }
    if (first < 0) return false;
    const std::vector<int> d = bfs_dists(g, first);
    int reached = 0;
    for (int loc = 0; loc < g.size(); ++loc) {
        if (g.walkable(loc) && d[static_cast<size_t>(loc)] >= 0) ++reached;
    }
    return reached == walkable_count;
}

}  // namespace arena
