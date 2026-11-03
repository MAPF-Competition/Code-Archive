#include "regions.h"

#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

namespace DefaultPlanner {
namespace regions {

namespace {

constexpr uint16_t INF16 = 0xFFFF;

// Loaded state, per-map.
std::string             g_loaded_for;
int                     g_region_side = 0;
int                     g_b_rows = 0;        // region-grid rows
int                     g_b_cols = 0;        // region-grid cols
int                     g_num_regions = 0;
std::vector<uint16_t>   g_region_of_cell;    // size = map.size(); UINT16_MAX if wall
std::vector<uint16_t>   g_dist_to_centroid;  // size = map.size(); BFS dist to centroid of own region
std::vector<uint16_t>   g_region_dists;      // size = num_regions^2, flat row-major

// Map cell to region id by simple grid partition. Returns -1 for walls.
inline int region_id_of(int cell, int cols) {
    int r = cell / cols;
    int c = cell % cols;
    return (r / g_region_side) * g_b_cols + (c / g_region_side);
}

// BFS from a source cell, fills `dist[]` with hop counts. Source must be
// free. Out-array sized to map.size() and initialised to INF16.
void bfs_from(const SharedEnvironment* env, int source,
              std::vector<uint16_t>& dist)
{
    const int N = (int)env->map.size();
    const int cols = env->cols;
    const int rows = N / cols;
    dist.assign(N, INF16);
    if (source < 0 || source >= N || env->map[source] != 0) return;
    dist[source] = 0;

    std::deque<int> q;
    q.push_back(source);
    while (!q.empty()) {
        int u = q.front(); q.pop_front();
        uint16_t du = dist[u];
        if (du >= INF16 - 1) continue;
        int ur = u / cols, uc = u % cols;
        int neigh[4];
        neigh[0] = (uc + 1 < cols) ? (u + 1) : -1;
        neigh[1] = (uc - 1 >= 0)   ? (u - 1) : -1;
        neigh[2] = (ur + 1 < rows) ? (u + cols) : -1;
        neigh[3] = (ur - 1 >= 0)   ? (u - cols) : -1;
        for (int k = 0; k < 4; ++k) {
            int v = neigh[k];
            if (v < 0) continue;
            if (env->map[v] != 0) continue;
            if (dist[v] != INF16) continue;
            dist[v] = du + 1;
            q.push_back(v);
        }
    }
}

// For region (br, bc), find the free cell closest to the geometric
// centre of the region. If the centre cell is free, pick it; else BFS
// from any free cell in the region until we hit the closest-to-centre.
// Returns -1 if region has no free cells.
int pick_centroid(const SharedEnvironment* env, int br, int bc) {
    const int cols = env->cols;
    const int rows = (int)env->map.size() / cols;
    const int r0 = br * g_region_side;
    const int c0 = bc * g_region_side;
    const int r1 = std::min(r0 + g_region_side, rows) - 1;
    const int c1 = std::min(c0 + g_region_side, cols) - 1;
    const int rc = (r0 + r1) / 2;
    const int cc = (c0 + c1) / 2;

    // Centre cell is the obvious pick.
    if (rc >= 0 && rc < rows && cc >= 0 && cc < cols) {
        int idx = rc * cols + cc;
        if (env->map[idx] == 0) return idx;
    }

    // Else: scan the region for the free cell with smallest L1 distance
    // to centre. Region is bounded (~side * side cells), so this is cheap.
    int best = -1;
    int best_d = INT32_MAX;
    for (int r = r0; r <= r1; ++r) {
        for (int c = c0; c <= c1; ++c) {
            int idx = r * cols + c;
            if (env->map[idx] != 0) continue;
            int d = std::abs(r - rc) + std::abs(c - cc);
            if (d < best_d) {
                best_d = d;
                best = idx;
            }
        }
    }
    return best;
}

}  // namespace

void init(const SharedEnvironment* env, int region_side) {
    if (g_loaded_for == env->map_name && g_region_side == region_side) return;
    g_loaded_for = env->map_name;
    g_region_side = region_side;
    g_region_of_cell.clear();
    g_dist_to_centroid.clear();
    g_region_dists.clear();

    if (region_side <= 0) return;

    const int N = (int)env->map.size();
    const int cols = env->cols;
    const int rows = N / cols;
    g_b_rows = (rows + region_side - 1) / region_side;
    g_b_cols = (cols + region_side - 1) / region_side;
    g_num_regions = g_b_rows * g_b_cols;

    // Build region_of_cell.
    g_region_of_cell.assign(N, INF16);
    for (int i = 0; i < N; ++i) {
        if (env->map[i] != 0) continue;
        g_region_of_cell[i] = (uint16_t)region_id_of(i, cols);
    }

    // Pick centroids.
    std::vector<int> centroids(g_num_regions, -1);
    int placed = 0;
    for (int br = 0; br < g_b_rows; ++br) {
        for (int bc = 0; bc < g_b_cols; ++bc) {
            int rid = br * g_b_cols + bc;
            centroids[rid] = pick_centroid(env, br, bc);
            if (centroids[rid] >= 0) placed++;
        }
    }

    // BFS from each centroid; record (a) dist to all other centroids,
    // (b) dist to all cells in this centroid's own region.
    g_region_dists.assign((size_t)g_num_regions * g_num_regions, INF16);
    g_dist_to_centroid.assign(N, INF16);

    std::vector<uint16_t> bfs_dist;
    int bfs_count = 0;
    for (int rid = 0; rid < g_num_regions; ++rid) {
        int c = centroids[rid];
        if (c < 0) continue;
        bfs_from(env, c, bfs_dist);
        bfs_count++;

        // Region distances.
        for (int oid = 0; oid < g_num_regions; ++oid) {
            int oc = centroids[oid];
            if (oc < 0) continue;
            uint16_t d = bfs_dist[oc];
            g_region_dists[(size_t)rid * g_num_regions + oid] = d;
        }

        // dist_to_centroid for cells in this region.
        for (int i = 0; i < N; ++i) {
            if (g_region_of_cell[i] != (uint16_t)rid) continue;
            uint16_t d = bfs_dist[i];
            if (d != INF16) g_dist_to_centroid[i] = d;
        }
    }

    std::fprintf(stderr,
                 "[regions] %s: side=%d, grid=%dx%d=%d regions, %d centroids placed, %d BFS\n",
                 g_loaded_for.c_str(), region_side, g_b_rows, g_b_cols,
                 g_num_regions, placed, bfs_count);
}

int h(int src, int tgt) {
    if (g_region_dists.empty()) return 0;
    if (src < 0 || tgt < 0) return 0;
    if (src >= (int)g_region_of_cell.size() || tgt >= (int)g_region_of_cell.size()) return 0;
    uint16_t r_src = g_region_of_cell[src];
    uint16_t r_tgt = g_region_of_cell[tgt];
    if (r_src == INF16 || r_tgt == INF16) return 0;
    if (r_src == r_tgt) return 0;  // same region — caller falls back

    uint16_t d_inter = g_region_dists[(size_t)r_src * g_num_regions + r_tgt];
    if (d_inter == INF16) return 0;

    uint16_t d_src = g_dist_to_centroid[src];
    uint16_t d_tgt = g_dist_to_centroid[tgt];
    int lb = (int)d_inter - (int)d_src - (int)d_tgt;
    return (lb > 0) ? lb : 0;
}

bool available() { return !g_region_dists.empty(); }

}  // namespace regions
}  // namespace DefaultPlanner
