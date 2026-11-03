#include "DistOracle.h"
#include "heuristics.h"
#include <algorithm>
#include <cstdint>

namespace DistOracle {

namespace {

constexpr uint16_t UNREACH = 0xFFFF;

bool large_map = false;
int K = 0;
int n_cells = 0;
int n_cols = 0;
std::vector<uint16_t> tables; // cell-major: tables[cell*K + k]

// plain 4-connected BFS from `source`, writing distances into `out`
void bfs(const SharedEnvironment* env, int source, std::vector<uint16_t>& out)
{
    out.assign(n_cells, UNREACH);
    std::vector<int> queue;
    queue.reserve(n_cells / 4);
    out[source] = 0;
    queue.push_back(source);
    for (size_t head = 0; head < queue.size(); head++)
    {
        const int c = queue[head];
        const uint16_t d = out[c];
        const int row = c / n_cols, col = c % n_cols;
        const int nbrs[4] = {c + 1, c - 1, c + n_cols, c - n_cols};
        const bool ok[4] = {col + 1 < n_cols, col > 0, row + 1 < env->rows, row > 0};
        for (int j = 0; j < 4; j++)
        {
            if (!ok[j]) continue;
            const int nb = nbrs[j];
            if (env->map[nb] == 0 && out[nb] == UNREACH)
            {
                out[nb] = d + 1;
                queue.push_back(nb);
            }
        }
    }
}

inline int manhattan(int a, int b)
{
    return std::abs(a / n_cols - b / n_cols) + std::abs(a % n_cols - b % n_cols);
}

} // namespace

void initialize(SharedEnvironment* env, int num_landmarks)
{
    if (n_cells > 0)
        return; // already built (scheduler and planner share the oracle)
    n_cells = env->rows * env->cols;
    n_cols = env->cols;
    large_map = n_cells > 90000; // mirrors DefaultPlanner::is_large_map
    if (!large_map)
        return;

    K = num_landmarks;
    tables.assign((size_t)n_cells * K, UNREACH);

    // farthest-point sampling: each landmark's selection BFS doubles as its table
    std::vector<uint16_t> mind(n_cells, UNREACH);
    std::vector<uint16_t> d;
    int next_lm = -1;
    for (int c = 0; c < n_cells; c++)
    {
        if (env->map[c] == 0) { next_lm = c; break; }
    }
    for (int k = 0; k < K && next_lm >= 0; k++)
    {
        bfs(env, next_lm, d);
        for (int c = 0; c < n_cells; c++)
        {
            tables[(size_t)c * K + k] = d[c];
            if (d[c] != UNREACH && d[c] < mind[c])
                mind[c] = d[c];
        }
        // next landmark: farthest reachable free cell from the chosen set
        next_lm = -1;
        uint16_t best = 0;
        for (int c = 0; c < n_cells; c++)
        {
            if (env->map[c] == 0 && mind[c] != UNREACH && mind[c] > best)
            {
                best = mind[c];
                next_lm = c;
            }
        }
    }
}

int dist(SharedEnvironment* env, int from, int to)
{
    if (!large_map)
        return DefaultPlanner::get_h(env, from, to);

    int best = manhattan(from, to);
    const uint16_t* ta = &tables[(size_t)from * K];
    const uint16_t* tb = &tables[(size_t)to * K];
    for (int k = 0; k < K; k++)
    {
        const int da = ta[k], db = tb[k];
        if (da == UNREACH || db == UNREACH)
            continue;
        const int diff = da > db ? da - db : db - da;
        if (diff > best)
            best = diff;
    }
    return best;
}

}
