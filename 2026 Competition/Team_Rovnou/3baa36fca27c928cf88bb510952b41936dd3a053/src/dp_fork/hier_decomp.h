#pragma once
// ============================================================================
// src/dp_fork/hier_decomp.h -- biconnected / articulation-point hierarchical
// map decomposition. NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.3 (maze).
//
// A single-width corridor or door is an ARTICULATION POINT of the map graph:
// deleting it disconnects the free space. Removing all articulation points
// splits the map into REGIONS (biconnected chunks) joined by PORTALS (the
// articulation cells). This is the HPA*-style abstraction the proposal points
// at for maze (the 2-wide-split corridor class): plan a coarse region->portal
// route first, then let the low-level planner refine inside each region.
//
// This header builds that decomposition and a region-level route oracle. It is
// framework-independent (a plain walkability vector) and iterative -- the
// articulation-point DFS uses an explicit stack, never recursion, so it is
// safe on million-cell maps (iron) where a recursive Tarjan would overflow.
//
// Per the doc's own gate ("paper-EV first; heavy hot-path integration only
// after the abstraction proves out"), the LORR_HIER knob wires a once-at-init
// DIAGNOSTIC ([HIER] region/portal summary) rather than steering the planner:
// the articulation cells it finds ARE the junctions room/maze care about, so
// this is the primitive a future junction-focus / lane pass would consume. It
// changes no planner decision, so OFF is byte-identical.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <vector>

namespace DPFork {
namespace Hier {

// LORR_HIER=on|1: arm the runtime decomposition diagnostic. Default OFF.
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_HIER");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Region-code sentinels stored in Decomp.region[cell].
enum : int {
    kWall = -1,      // not a free cell
    kPortal = -2,    // free cell that is an articulation point (a portal)
};

struct Decomp {
    int rows = 0;
    int cols = 0;
    std::vector<std::uint8_t> is_articulation;  // per cell: 1 = cut vertex
    std::vector<int> region;                    // per cell: id>=0, kWall, kPortal
    std::vector<int> portal_ordinal;            // per cell: portal index, else -1
    int num_regions = 0;
    int num_articulation = 0;
    // Combined block-cut graph. Node ids: [0, num_regions) are regions;
    // [num_regions, num_regions+num_articulation) are portals (portal cell c ->
    // node num_regions + portal_ordinal[c]). Edges: portal<->neighbouring
    // region, and portal<->adjacent portal (so a CHAIN of one-wide cells still
    // links the regions at its two ends). Sorted, deduped.
    std::vector<std::vector<int>> adj;

    int portal_node(int cell) const {
        return num_regions + portal_ordinal[cell];
    }
};

// The up-to-four free orthogonal neighbours of `cell`.
inline void free_neighbors(int rows, int cols, const std::vector<std::uint8_t>& walk,
                           int cell, int out[4], int& cnt) {
    cnt = 0;
    const int r = cell / cols, c = cell % cols;
    if (c + 1 < cols && walk[cell + 1]) out[cnt++] = cell + 1;
    if (c - 1 >= 0 && walk[cell - 1]) out[cnt++] = cell - 1;
    if (r + 1 < rows && walk[cell + cols]) out[cnt++] = cell + cols;
    if (r - 1 >= 0 && walk[cell - cols]) out[cnt++] = cell - cols;
}

// Iterative Tarjan articulation-point detection over the 4-connected free-cell
// graph. Returns a per-cell flag (1 = articulation). Explicit-stack DFS so it
// is recursion-depth-safe on huge maps.
inline std::vector<std::uint8_t> articulation_points(
    int rows, int cols, const std::vector<std::uint8_t>& walk) {
    const int n = rows * cols;
    std::vector<std::uint8_t> art(n, 0);
    if (n <= 0 || static_cast<int>(walk.size()) != n) return art;
    std::vector<int> disc(n, -1), low(n, 0), parent(n, -1), it(n, 0);
    int timer = 0;

    struct Frame { int u; };
    for (int s = 0; s < n; ++s) {
        if (!walk[s] || disc[s] != -1) continue;
        // Iterative DFS from the root s.
        int root_children = 0;
        std::vector<int> stack;
        stack.push_back(s);
        disc[s] = low[s] = timer++;
        parent[s] = -1;
        it[s] = 0;
        while (!stack.empty()) {
            const int u = stack.back();
            int nb[4], cnt;
            free_neighbors(rows, cols, walk, u, nb, cnt);
            if (it[u] < cnt) {
                const int v = nb[it[u]++];
                if (v == parent[u]) continue;  // skip the edge back to parent
                if (disc[v] == -1) {
                    parent[v] = u;
                    disc[v] = low[v] = timer++;
                    it[v] = 0;
                    if (u == s) ++root_children;
                    stack.push_back(v);
                } else {
                    low[u] = std::min(low[u], disc[v]);  // back edge
                }
            } else {
                // Finished u: fold its low into the parent and test the parent.
                stack.pop_back();
                const int p = parent[u];
                if (p != -1) {
                    low[p] = std::min(low[p], low[u]);
                    if (p != s && low[u] >= disc[p]) art[p] = 1;
                }
            }
        }
        if (root_children > 1) art[s] = 1;
    }
    return art;
}

// Full decomposition: articulation points, regions (free non-portal connected
// components), and the abstract region adjacency graph via shared portals.
inline Decomp decompose(int rows, int cols, const std::vector<std::uint8_t>& walk) {
    Decomp d;
    d.rows = rows;
    d.cols = cols;
    const int n = rows * cols;
    if (n <= 0 || static_cast<int>(walk.size()) != n) return d;
    d.is_articulation = articulation_points(rows, cols, walk);
    d.region.assign(n, kWall);
    d.portal_ordinal.assign(n, -1);
    for (int cell = 0; cell < n; ++cell) {
        if (!walk[cell]) continue;
        if (d.is_articulation[cell]) {
            d.region[cell] = kPortal;
            d.portal_ordinal[cell] = d.num_articulation++;
        } else {
            d.region[cell] = -3;  // unlabeled free
        }
    }
    // Flood-fill regions over free, non-portal cells.
    int rid = 0;
    std::queue<int> q;
    for (int cell = 0; cell < n; ++cell) {
        if (d.region[cell] != -3) continue;  // wall / portal / already labeled
        d.region[cell] = rid;
        q.push(cell);
        while (!q.empty()) {
            const int u = q.front();
            q.pop();
            int nb[4], cnt;
            free_neighbors(rows, cols, walk, u, nb, cnt);
            for (int i = 0; i < cnt; ++i) {
                if (d.region[nb[i]] == -3) {
                    d.region[nb[i]] = rid;
                    q.push(nb[i]);
                }
            }
        }
        ++rid;
    }
    d.num_regions = rid;
    d.adj.assign(rid + d.num_articulation, {});
    // Wire each portal to its neighbouring regions AND to adjacent portals, so a
    // chain of one-wide cells still connects the regions at its two ends.
    for (int cell = 0; cell < n; ++cell) {
        if (d.region[cell] != kPortal) continue;
        const int pnode = d.portal_node(cell);
        int nb[4], cnt;
        free_neighbors(rows, cols, walk, cell, nb, cnt);
        for (int i = 0; i < cnt; ++i) {
            const int rr = d.region[nb[i]];
            int other = -1;
            if (rr >= 0)
                other = rr;                     // portal <-> region
            else if (rr == kPortal)
                other = d.portal_node(nb[i]);   // portal <-> portal
            if (other < 0) continue;
            d.adj[pnode].push_back(other);
            d.adj[other].push_back(pnode);
        }
    }
    for (auto& v : d.adj) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    }
    return d;
}

// Combined-graph node a cell maps to: its region node if it is a plain free
// cell, its portal node if it is an articulation cell, or -- for a wall -- the
// node of an adjacent free cell. Returns -1 if none.
inline int node_of_cell(const Decomp& d, const std::vector<std::uint8_t>& walk,
                        int cell) {
    if (cell < 0 || cell >= static_cast<int>(d.region.size())) return -1;
    if (d.region[cell] >= 0) return d.region[cell];
    if (d.region[cell] == kPortal) return d.portal_node(cell);
    int nb[4], cnt;
    free_neighbors(d.rows, d.cols, walk, cell, nb, cnt);
    for (int i = 0; i < cnt; ++i) {
        if (d.region[nb[i]] >= 0) return d.region[nb[i]];
        if (d.region[nb[i]] == kPortal) return d.portal_node(nb[i]);
    }
    return -1;
}

// Region id of a cell for reporting (its own region, or an adjacent region if
// the cell is a portal/wall). -1 if none.
inline int route_region_of(const Decomp& d,
                           const std::vector<std::uint8_t>& walk, int cell) {
    if (cell < 0 || cell >= static_cast<int>(d.region.size())) return -1;
    if (d.region[cell] >= 0) return d.region[cell];
    int nb[4], cnt;
    free_neighbors(d.rows, d.cols, walk, cell, nb, cnt);
    for (int i = 0; i < cnt; ++i)
        if (d.region[nb[i]] >= 0) return d.region[nb[i]];
    return -1;
}

// Coarse route from `start_cell` to `goal_cell`: a BFS on the combined block-cut
// graph, returning the sequence of REGION ids visited (portal nodes on the path
// are dropped), inclusive of both endpoints' regions. Empty if either endpoint
// has no node or no route exists. The low-level planner would refine a real
// path inside each listed region.
inline std::vector<int> abstract_route(const Decomp& d,
                                       const std::vector<std::uint8_t>& walk,
                                       int start_cell, int goal_cell) {
    const int s = node_of_cell(d, walk, start_cell);
    const int g = node_of_cell(d, walk, goal_cell);
    const int total = d.num_regions + d.num_articulation;
    if (s < 0 || g < 0 || total == 0) return {};
    std::vector<int> prev(total, -1);
    std::vector<std::uint8_t> seen(total, 0);
    std::queue<int> q;
    q.push(s);
    seen[s] = 1;
    while (!q.empty()) {
        const int u = q.front();
        q.pop();
        if (u == g) break;
        for (const int v : d.adj[u]) {
            if (!seen[v]) {
                seen[v] = 1;
                prev[v] = u;
                q.push(v);
            }
        }
    }
    if (!seen[g]) return {};
    std::vector<int> nodes;
    for (int u = g; u != -1; u = prev[u]) nodes.push_back(u);
    std::reverse(nodes.begin(), nodes.end());
    std::vector<int> regions;
    for (const int nd : nodes)
        if (nd < d.num_regions) regions.push_back(nd);  // drop portal nodes
    return regions;
}

}  // namespace Hier
}  // namespace DPFork
