#include "landmarks.h"

#include <cstdint>
#include <cstdio>
#include <deque>
#include <random>
#include <string>
#include <vector>

namespace DefaultPlanner {
namespace landmarks {

namespace {

constexpr uint16_t INF16 = 0xFFFF;

// One distance vector per landmark; size = env->map.size().
std::vector<std::vector<uint16_t>> g_dists;
std::string g_loaded_for;
int g_cols = 0;

// 4-neighbour BFS over free cells from source. Output sized to map.size().
// '0' in env->map is free, '1' is wall (per the kit convention).
void bfs_from(const SharedEnvironment* env, int source,
              std::vector<uint16_t>& out)
{
    const int N = (int)env->map.size();
    const int cols = env->cols;
    const int rows = N / cols;
    out.assign(N, INF16);
    if (source < 0 || source >= N || env->map[source] != 0) return;
    out[source] = 0;

    std::deque<int> q;
    q.push_back(source);
    while (!q.empty()) {
        int u = q.front(); q.pop_front();
        uint16_t du = out[u];
        if (du >= INF16 - 1) continue;  // saturated

        int ur = u / cols, uc = u % cols;
        // E, W, S, N
        int neigh[4];
        neigh[0] = (uc + 1 < cols) ? (u + 1) : -1;
        neigh[1] = (uc - 1 >= 0)   ? (u - 1) : -1;
        neigh[2] = (ur + 1 < rows) ? (u + cols) : -1;
        neigh[3] = (ur - 1 >= 0)   ? (u - cols) : -1;
        for (int k = 0; k < 4; ++k) {
            int v = neigh[k];
            if (v < 0) continue;
            if (env->map[v] != 0) continue;
            if (out[v] != INF16) continue;
            out[v] = du + 1;
            q.push_back(v);
        }
    }
}

}  // namespace

void init(const SharedEnvironment* env, int num_landmarks) {
    if (g_loaded_for == env->map_name) return;  // already done
    g_loaded_for = env->map_name;
    g_dists.clear();
    g_cols = env->cols;

    if (num_landmarks <= 0) return;
    const int N = (int)env->map.size();

    // Collect free cells.
    std::vector<int> free_cells;
    free_cells.reserve(N / 2);
    for (int i = 0; i < N; ++i) {
        if (env->map[i] == 0) free_cells.push_back(i);
    }
    if (free_cells.empty()) return;

    // First landmark: deterministic random pick.
    std::mt19937 rng(0xA17BEEF);
    int first = free_cells[rng() % free_cells.size()];
    g_dists.emplace_back();
    bfs_from(env, first, g_dists.back());

    // Subsequent: farthest-first. Each next landmark maximizes
    // min_L d(L, cell) over already-placed landmarks. Yields good
    // spatial coverage so the triangle-inequality bound stays informative
    // across the whole map.
    std::vector<int> min_d(N, INF16);
    for (int i : free_cells) min_d[i] = g_dists[0][i];

    while ((int)g_dists.size() < num_landmarks) {
        int best_cell = -1;
        int best_d = -1;
        for (int i : free_cells) {
            if (min_d[i] == INF16) continue;
            if ((int)min_d[i] > best_d) {
                best_d = min_d[i];
                best_cell = i;
            }
        }
        if (best_cell < 0 || best_d <= 0) break;

        g_dists.emplace_back();
        bfs_from(env, best_cell, g_dists.back());

        // Update min_d.
        const auto& new_dl = g_dists.back();
        for (int i : free_cells) {
            uint16_t d = new_dl[i];
            if (d < min_d[i]) min_d[i] = d;
        }
    }

    std::fprintf(stderr, "[landmarks] %zu landmarks for %s (%d free cells)\n",
                 g_dists.size(), g_loaded_for.c_str(), (int)free_cells.size());
}

int h(int src, int tgt) {
    if (g_dists.empty()) return 0;
    if (src < 0 || tgt < 0) return 0;
    int best = 0;
    for (const auto& dl : g_dists) {
        if (src >= (int)dl.size() || tgt >= (int)dl.size()) continue;
        uint16_t ds = dl[src], dt = dl[tgt];
        if (ds == INF16 || dt == INF16) continue;
        int diff = (ds > dt) ? (int)(ds - dt) : (int)(dt - ds);
        if (diff > best) best = diff;
    }
    return best;
}

bool available() { return !g_dists.empty(); }

}  // namespace landmarks
}  // namespace DefaultPlanner
