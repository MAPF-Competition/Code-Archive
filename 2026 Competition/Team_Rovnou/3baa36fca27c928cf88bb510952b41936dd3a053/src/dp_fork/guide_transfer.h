#pragma once
// ============================================================================
// src/dp_fork/guide_transfer.h -- coordinate-free structural features for
// cross-map guidance transfer. NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.5.
//
// The shipped static-guidance field (static_guidance.h + scripts/ggo) is a
// per-cell / per-tile multiplier indexed by ABSOLUTE coordinates: tile (ty,tx)
// on map A has no relation to tile (ty,tx) on map B, so a field learned on one
// map cannot seed another. The transfer idea is to re-index the field by LOCAL
// STRUCTURE instead of coordinates -- corridor width, free-degree, distance to
// the nearest chokepoint -- so a tile's learned multiplier can be carried to a
// same-structure tile on a different map. That transferred field is used ONLY
// as a CMA warm-start (each map's own CMA overwrites it), never as a fixed
// bias, because "accurate guidance hurts at high density" is a proven fork law.
//
// This header is the CANONICAL feature definition shared by the offline
// transfer pipeline (scripts/ggo/transfer.py mirrors these exactly) and the
// runtime. It is framework-independent (operates on a plain walkability
// vector, no SharedEnvironment) so it is unit-testable in isolation. The
// LORR_GUIDE_TRANSFER gate turns on a once-at-init feature-field DIAGNOSTIC
// (a [GTRANSFER] summary), so the features that drive the offline warm-start
// can be validated against the real eval maps; it changes no planner decision.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <queue>
#include <vector>

namespace DPFork {
namespace GuideTransfer {

// LORR_GUIDE_TRANSFER=on|1: arm the runtime feature-field diagnostic. Default
// OFF => no feature field is built and nothing is logged (byte-identical).
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GUIDE_TRANSFER");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Per-cell structural features. All are coordinate-free: they depend only on
// the local free/wall pattern, so they carry across maps.
struct CellFeatures {
    int corridor_width = 0;  // min of the horizontal/vertical free run through
                             // the cell (1 = one-wide chokepoint; large = open)
    int free_degree = 0;     // count of free orthogonal neighbours (0..4)
    int choke_dist = -1;     // BFS hops to the nearest chokepoint (degree<=2)
                             // free cell; 0 on a chokepoint, -1 if unreachable
};

// The free orthogonal degree of `cell` (0..4). Walls and off-grid count as 0.
inline int free_degree_at(int rows, int cols, const std::vector<std::uint8_t>& walk,
                          int cell) {
    const int r = cell / cols, c = cell % cols;
    int deg = 0;
    if (c + 1 < cols && walk[cell + 1]) ++deg;
    if (c - 1 >= 0 && walk[cell - 1]) ++deg;
    if (r + 1 < rows && walk[cell + cols]) ++deg;
    if (r - 1 >= 0 && walk[cell - cols]) ++deg;
    return deg;
}

// Extract per-cell features for the whole grid. Wall cells get zeroed features
// (corridor_width 0, degree 0, choke_dist -1) so aggregates ignore them.
inline std::vector<CellFeatures> extract(int rows, int cols,
                                         const std::vector<std::uint8_t>& walk) {
    const int n = rows * cols;
    std::vector<CellFeatures> f(n);
    if (n <= 0 || static_cast<int>(walk.size()) != n) return f;

    // Horizontal free-run length through each cell (contiguous free cells in
    // its row segment). One left-to-right pass fills the run start length, one
    // right-to-left pass broadcasts the total segment length to every member.
    std::vector<int> hrun(n, 0), vrun(n, 0);
    for (int r = 0; r < rows; ++r) {
        int c = 0;
        while (c < cols) {
            if (!walk[r * cols + c]) { ++c; continue; }
            int start = c;
            while (c < cols && walk[r * cols + c]) ++c;
            const int len = c - start;
            for (int cc = start; cc < c; ++cc) hrun[r * cols + cc] = len;
        }
    }
    for (int c = 0; c < cols; ++c) {
        int r = 0;
        while (r < rows) {
            if (!walk[r * cols + c]) { ++r; continue; }
            int start = r;
            while (r < rows && walk[r * cols + c]) ++r;
            const int len = r - start;
            for (int rr = start; rr < r; ++rr) vrun[rr * cols + c] = len;
        }
    }

    // Corridor width + degree, and gather chokepoint BFS sources.
    std::queue<int> q;
    std::vector<int> dist(n, -1);
    for (int cell = 0; cell < n; ++cell) {
        if (!walk[cell]) continue;
        f[cell].corridor_width = std::min(hrun[cell], vrun[cell]);
        f[cell].free_degree = free_degree_at(rows, cols, walk, cell);
        if (f[cell].free_degree <= 2) {  // a chokepoint (corridor / junction pinch)
            dist[cell] = 0;
            q.push(cell);
        }
    }
    // Multi-source BFS: hops from the nearest chokepoint over free cells.
    while (!q.empty()) {
        const int u = q.front();
        q.pop();
        const int r = u / cols, c = u % cols;
        const int nbr[4] = {c + 1 < cols ? u + 1 : -1, c - 1 >= 0 ? u - 1 : -1,
                            r + 1 < rows ? u + cols : -1,
                            r - 1 >= 0 ? u - cols : -1};
        for (const int v : nbr) {
            if (v < 0 || !walk[v] || dist[v] >= 0) continue;
            dist[v] = dist[u] + 1;
            q.push(v);
        }
    }
    for (int cell = 0; cell < n; ++cell)
        if (walk[cell]) f[cell].choke_dist = dist[cell];
    return f;
}

// A tile's mean structural features (the transfer unit -- an 8x8 grid mirrors
// the GGO theta tiling). Means are over the tile's FREE cells only.
struct TileFeature {
    double corridor_width = 0.0;
    double free_degree = 0.0;
    double choke_dist = 0.0;
    double obstacle_frac = 1.0;  // fraction of the tile's cells that are walls
    int free_cells = 0;
};

// Aggregate per-cell features into a `tiles`x`tiles` grid (row-major), the same
// tiling scripts/ggo/expand_field.py uses (8x8). A tile with no free cell keeps
// the neutral defaults (obstacle_frac 1, others 0).
inline std::vector<TileFeature> tile_features(
    int rows, int cols, const std::vector<std::uint8_t>& walk, int tiles = 8) {
    std::vector<TileFeature> out(static_cast<std::size_t>(tiles) * tiles);
    if (rows <= 0 || cols <= 0 || tiles <= 0 ||
        static_cast<int>(walk.size()) != rows * cols)
        return out;
    const std::vector<CellFeatures> f = extract(rows, cols, walk);
    std::vector<int> total(static_cast<std::size_t>(tiles) * tiles, 0);
    for (int cell = 0; cell < rows * cols; ++cell) {
        const int r = cell / cols, c = cell % cols;
        int ty = r * tiles / rows;
        int tx = c * tiles / cols;
        if (ty >= tiles) ty = tiles - 1;
        if (tx >= tiles) tx = tiles - 1;
        const int t = ty * tiles + tx;
        ++total[t];
        if (!walk[cell]) continue;
        TileFeature& tf = out[t];
        tf.corridor_width += f[cell].corridor_width;
        tf.free_degree += f[cell].free_degree;
        tf.choke_dist += (f[cell].choke_dist < 0 ? 0 : f[cell].choke_dist);
        ++tf.free_cells;
    }
    for (std::size_t t = 0; t < out.size(); ++t) {
        TileFeature& tf = out[t];
        if (tf.free_cells > 0) {
            tf.corridor_width /= tf.free_cells;
            tf.free_degree /= tf.free_cells;
            tf.choke_dist /= tf.free_cells;
        }
        tf.obstacle_frac =
            total[t] > 0
                ? 1.0 - static_cast<double>(tf.free_cells) / total[t]
                : 1.0;
    }
    return out;
}

}  // namespace GuideTransfer
}  // namespace DPFork
