#include "stations.h"
#include "block_oracle.h"

#include <algorithm>
#include <climits>
#include <cstdint>
#include <deque>

namespace Stations {

namespace {

int g_rows = 0, g_cols = 0;
bool g_built = false;

std::vector<uint8_t> g_openness;          // per cell, 0..8
std::vector<int> g_station_cells;         // k station centers
std::vector<std::vector<int>> g_parking;  // per station: nearby parking cells

constexpr int PARKING_PER_STATION = 64;

}  // namespace

int openness(int cell)
{
    if (cell < 0 || cell >= static_cast<int>(g_openness.size()))
        return 0;
    return g_openness[cell];
}

void build(const std::vector<int>& map, int rows, int cols)
{
    if (g_built)
        return;
    g_rows = rows;
    g_cols = cols;

    // openness map
    g_openness.assign(map.size(), 0);
    for (int r = 0; r < rows; r++)
    {
        for (int c = 0; c < cols; c++)
        {
            const int cell = r * cols + c;
            if (map[cell] == 1)
                continue;
            int open = 0;
            for (int dr = -1; dr <= 1; dr++)
                for (int dc = -1; dc <= 1; dc++)
                {
                    if (dr == 0 && dc == 0) continue;
                    const int nr = r + dr, nc = c + dc;
                    if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                    if (map[nr * cols + nc] == 0) open++;
                }
            g_openness[cell] = static_cast<uint8_t>(open);
        }
    }

    // candidate sites: free cells with good openness, subsampled on a coarse
    // lattice for speed (every 4th row/col keeps ~6% of cells — plenty)
    std::vector<int> candidates;
    int traversable = 0;
    for (int r = 0; r < rows; r += 2)
        for (int c = 0; c < cols; c += 2)
        {
            const int cell = r * cols + c;
            if (map[cell] == 0)
                candidates.push_back(cell);
        }
    for (int v : map) if (v == 0) traversable++;
    if (candidates.empty())
        return;

    const int k = std::max(16, std::min(256, traversable / 400));

    // farthest-point spread, openness-weighted start; distances via the
    // oracle when ready (obstacle-aware), manhattan otherwise
    auto dist = [](int a, int b) {
        bool reach = true;
        return BlockOracle::h_direct(a, b, reach);
    };
    std::vector<int> best_d(candidates.size(), INT_MAX / 2);
    int first = candidates[0];
    for (int cell : candidates)
        if (g_openness[cell] > g_openness[first]) first = cell;

    g_station_cells.clear();
    g_station_cells.push_back(first);
    for (size_t i = 0; i < candidates.size(); i++)
        best_d[i] = dist(candidates[i], first);
    while (static_cast<int>(g_station_cells.size()) < k)
    {
        // next station: maximize spread distance, tie-broken by openness
        int best_i = -1;
        long long best_score = -1;
        for (size_t i = 0; i < candidates.size(); i++)
        {
            const long long score =
                static_cast<long long>(best_d[i]) * 16 + g_openness[candidates[i]];
            if (score > best_score)
            {
                best_score = score;
                best_i = static_cast<int>(i);
            }
        }
        if (best_i < 0 || best_d[best_i] <= 2)
            break;  // map saturated with stations
        const int s = candidates[best_i];
        g_station_cells.push_back(s);
        for (size_t i = 0; i < candidates.size(); i++)
            best_d[i] = std::min(best_d[i], dist(candidates[i], s));
    }

    // parking list per station: BFS-nearest free cells, openness-descending
    // so the most open spots fill first
    g_parking.assign(g_station_cells.size(), {});
    std::vector<int> seen(map.size(), -1);
    for (size_t si = 0; si < g_station_cells.size(); si++)
    {
        std::deque<int> q;
        q.push_back(g_station_cells[si]);
        seen[g_station_cells[si]] = static_cast<int>(si);
        std::vector<int>& lot = g_parking[si];
        while (!q.empty() && static_cast<int>(lot.size()) < PARKING_PER_STATION)
        {
            const int cur = q.front();
            q.pop_front();
            lot.push_back(cur);
            const int r = cur / cols, c = cur % cols;
            const int drs[4] = {0, 0, 1, -1}, dcs[4] = {1, -1, 0, 0};
            for (int kk = 0; kk < 4; kk++)
            {
                const int nr = r + drs[kk], nc = c + dcs[kk];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                const int ncell = nr * cols + nc;
                if (map[ncell] == 1 || seen[ncell] == static_cast<int>(si)) continue;
                seen[ncell] = static_cast<int>(si);
                q.push_back(ncell);
            }
        }
        std::stable_sort(lot.begin(), lot.end(), [&](int a, int b) {
            return g_openness[a] > g_openness[b];
        });
    }

    g_built = true;
}

bool built() { return g_built; }

int parking_cell(int agent_id, int loc)
{
    if (!g_built || g_station_cells.empty())
        return -1;
    int best_s = -1, best_d = INT_MAX;
    for (size_t si = 0; si < g_station_cells.size(); si++)
    {
        bool reach = true;
        const int d = BlockOracle::h_direct(loc, g_station_cells[si], reach);
        if (reach && d < best_d)
        {
            best_d = d;
            best_s = static_cast<int>(si);
        }
    }
    if (best_s < 0 || g_parking[best_s].empty())
        return -1;
    const std::vector<int>& lot = g_parking[best_s];
    // dispersal: stable per-agent slot in the nearest station's lot
    const size_t slot = static_cast<size_t>(agent_id * 2654435761u) % lot.size();
    return lot[slot];
}

}  // namespace Stations
