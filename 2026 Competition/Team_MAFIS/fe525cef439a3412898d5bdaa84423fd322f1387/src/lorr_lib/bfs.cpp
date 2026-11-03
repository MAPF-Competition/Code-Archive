#include "lorr_lib/Preprocess.h"

#include <climits>
#include <queue>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lorr::preprocess {

static constexpr int DX[4] = { 0, 0, 1, -1 };
static constexpr int DY[4] = { 1, -1, 0, 0 };

static void bfs_single(
    const std::vector<int>& grid, int rows, int cols,
    int source, std::vector<int>& dist) {

    dist.assign(rows * cols, INT_MAX);
    if (grid[source] != 0) return;   // source on obstacle
    dist[source] = 0;
    std::queue<int> q;
    q.push(source);
    while (!q.empty()) {
        int c = q.front(); q.pop();
        int r = c / cols;
        int co = c % cols;
        int d = dist[c];
        for (int k = 0; k < 4; ++k) {
            int nr = r + DX[k];
            int nc = co + DY[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int ni = nr * cols + nc;
            if (grid[ni] != 0) continue;
            if (dist[ni] != INT_MAX) continue;
            dist[ni] = d + 1;
            q.push(ni);
        }
    }
}

std::vector<std::vector<int>> bfs_from_sources(
    const std::vector<int>& grid, int rows, int cols,
    const std::vector<int>& sources) {

    std::vector<std::vector<int>> out(sources.size());

    #pragma omp parallel for schedule(dynamic)
    for (int i = 0; i < (int)sources.size(); ++i) {
        bfs_single(grid, rows, cols, sources[i], out[i]);
    }
    return out;
}

}  // namespace lorr::preprocess
