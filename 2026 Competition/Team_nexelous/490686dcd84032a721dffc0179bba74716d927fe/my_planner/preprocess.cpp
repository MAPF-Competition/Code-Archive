#include "preprocess.h"

#include <algorithm>
#include <climits>
#include <queue>
#include <unordered_map>

namespace Preprocess {

static const int UNREACHABLE = 0xFFFF;
static const int MAX_CELLS_PRECOMPUTE = 10000; // 100x100 max for flat array

static std::vector<int> dist_table; // dist[src * n_cells + dst]
static int n_cells = 0;
static bool initialized = false;

void init_distance_table(int time_limit, SharedEnvironment* env) {
    n_cells = env->rows * env->cols;

    if (n_cells > MAX_CELLS_PRECOMPUTE || n_cells == 0) {
        initialized = false;
        return;
    }

    int total = n_cells * n_cells;
    dist_table.assign(total, UNREACHABLE);

    auto end_time =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    int completed = 0;
    for (int src = 0; src < n_cells; ++src) {
        if (std::chrono::steady_clock::now() > end_time)
            break;

        if (env->map[src] != 1)
            continue;

        // Standard BFS from src
        std::queue<int> q;
        dist_table[src * n_cells + src] = 0;
        q.push(src);

        while (!q.empty()) {
            int u = q.front();
            q.pop();
            int du = dist_table[src * n_cells + u];

            int r = u / env->cols;
            int c = u % env->cols;

            static const int dr[] = {-1, 1, 0, 0};
            static const int dc[] = {0, 0, -1, 1};
            for (int k = 0; k < 4; ++k) {
                int nr = r + dr[k];
                int nc = c + dc[k];
                if (nr < 0 || nr >= env->rows || nc < 0 || nc >= env->cols)
                    continue;
                int v = nr * env->cols + nc;
                if (env->map[v] != 1)
                    continue;
                if (dist_table[src * n_cells + v] == UNREACHABLE) {
                    int nd = du + 1;
                    if (nd >= UNREACHABLE)
                        continue;
                    dist_table[src * n_cells + v] = nd;
                    q.push(v);
                }
            }
        }
        ++completed;
    }

    initialized = (completed > 0);
}

int get_distance(SharedEnvironment* env, int src, int dst) {
    if (initialized && src >= 0 && src < n_cells && dst >= 0 && dst < n_cells) {
        int d = dist_table[src * n_cells + dst];
        if (d != UNREACHABLE)
            return d;
    }
    return DefaultPlanner::get_h(env, src, dst);
}

} // namespace Preprocess
