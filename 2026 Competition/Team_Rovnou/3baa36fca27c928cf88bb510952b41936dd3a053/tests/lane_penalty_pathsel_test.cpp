// Investigative unit test: does the lane-field against-flow PENALTY magnitude
// change the SELECTED guide path on the real warehouse_long_corridor_large map?
//
// Hypothesis H1 (from the penalty A/B + edge-usage diversity result, both flat):
//   penalty=100 already saturates against-flow avoidance, so raising it to 200
//   changes (almost) no guide path -> no different selection -> no throughput
//   lever. The guide-A* cost here mirrors src/dp_fork/search.cpp:157-158
//   exactly: g(next) = g(curr) + 1 + (weight(curr,dir) - 1) = g(curr) +
//   weight(curr,dir); h = manhattan (admissible, weight>=1).
//
// Standalone, no framework headers (LaneField is duck-typed), same build style
// as tests/lane_field_test.cpp:
//   g++ -std=c++17 -O2 tests/lane_penalty_pathsel_test.cpp -o /tmp/lpp && \
//     /tmp/lpp example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <queue>
#include <random>
#include <string>
#include <vector>

#include "../src/dp_fork/lane_field.h"

using DPFork::LaneField;

namespace {

struct Grid {
    int rows = 0, cols = 0;
    std::vector<int> map;  // 0 walkable, 1 blocked
    bool walk(int i) const { return map[i] == 0; }
};

Grid load_map(const char* path) {
    std::ifstream in(path);
    if (!in) { std::fprintf(stderr, "cannot open %s\n", path); std::exit(2); }
    std::string tok;
    int rows = 0, cols = 0;
    while (in >> tok) {
        if (tok == "height") in >> rows;
        else if (tok == "width") in >> cols;
        else if (tok == "map") break;
    }
    Grid g;
    g.rows = rows; g.cols = cols;
    g.map.assign(static_cast<size_t>(rows) * cols, 1);
    std::string line;
    std::getline(in, line);
    for (int r = 0; r < rows && std::getline(in, line); ++r)
        for (int c = 0; c < cols && c < (int)line.size(); ++c)
            if (line[c] != '@' && line[c] != 'T') g.map[r * cols + c] = 0;
    return g;
}

// Deterministic A* with edge cost = (use_lanes ? weight(cur,dir) : 1).
// Tie-break is total-order (f, g, cell) so an unchanged optimum yields a
// byte-identical path across penalties; neighbor order is fixed E,S,W,N.
std::vector<int> astar(const Grid& g, const LaneField& lf, bool use_lanes,
                       int start, int goal) {
    const int N = g.rows * g.cols;
    const long long INF = (1LL << 60);
    std::vector<long long> dist(N, INF);
    std::vector<int> parent(N, -1);
    auto H = [&](int c) {
        int r1 = c / g.cols, c1 = c % g.cols, r2 = goal / g.cols, c2 = goal % g.cols;
        return (long long)(std::abs(r1 - r2) + std::abs(c1 - c2));
    };
    // priority: (f, g, cell)
    using Key = std::tuple<long long, long long, int>;
    std::priority_queue<Key, std::vector<Key>, std::greater<Key>> open;
    dist[start] = 0;
    open.push({H(start), 0, start});
    while (!open.empty()) {
        auto [f, gg, cur] = open.top(); open.pop();
        if (gg != dist[cur]) continue;  // stale
        if (cur == goal) break;
        const int r = cur / g.cols, c = cur % g.cols;
        // dir: 0=E(+1),1=S(+cols),2=W(-1),3=N(-cols)
        const int nb[4] = {cur + 1, cur + g.cols, cur - 1, cur - g.cols};
        const bool ok[4] = {c + 1 < g.cols, r + 1 < g.rows, c > 0, r > 0};
        for (int d = 0; d < 4; ++d) {
            if (!ok[d]) continue;
            int nx = nb[d];
            if (!g.walk(nx)) continue;
            long long w = use_lanes ? lf.weight(cur, d) : 1;
            long long nd = gg + w;
            if (nd < dist[nx]) {
                dist[nx] = nd; parent[nx] = cur;
                open.push({nd + H(nx), nd, nx});
            }
        }
    }
    std::vector<int> path;
    if (dist[goal] >= INF) return path;  // unreachable
    for (int c = goal; c != -1; c = parent[c]) path.push_back(c);
    std::reverse(path.begin(), path.end());
    return path;
}

// against-flow edges traversed by a path (weight>kOk on the taken edge).
int against_edges(const Grid& g, const LaneField& lf, const std::vector<int>& p) {
    int n = 0;
    for (size_t i = 0; i + 1 < p.size(); ++i) {
        int diff = p[i + 1] - p[i], d;
        if (diff == 1) d = 0; else if (diff == g.cols) d = 1;
        else if (diff == -1) d = 2; else d = 3;
        if (lf.weight(p[i], d) > LaneField::kOk) ++n;
    }
    return n;
}

LaneField build_at(const Grid& g, int penalty) {
    setenv("LORR_LANES_PENALTY", std::to_string(penalty).c_str(), 1);
    LaneField lf;
    lf.build(g.rows, g.cols, g.map, "fulfill", /*log=*/false);
    return lf;
}

}  // namespace

int main(int argc, char** argv) {
    const char* mappath = argc > 1 ? argv[1]
        : "example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map";
    Grid g = load_map(mappath);
    std::printf("map %s  %dx%d  walkable=%d\n", mappath, g.rows, g.cols,
                (int)std::count(g.map.begin(), g.map.end(), 0));

    // Deterministic long-haul (start,goal) pairs spanning the corridors.
    std::vector<int> cells;
    for (int i = 0; i < g.rows * g.cols; ++i) if (g.walk(i)) cells.push_back(i);
    std::mt19937 rng(12345);
    std::uniform_int_distribution<int> pick(0, (int)cells.size() - 1);
    std::vector<std::pair<int,int>> pairs;
    const int WANT = 200, MIN_MAN = 250;
    int guard = 0;
    while ((int)pairs.size() < WANT && guard++ < 200000) {
        int s = cells[pick(rng)], t = cells[pick(rng)];
        int man = std::abs(s / g.cols - t / g.cols) + std::abs(s % g.cols - t % g.cols);
        if (man >= MIN_MAN) pairs.push_back({s, t});
    }
    std::printf("sampled %d long-haul pairs (manhattan>=%d)\n\n",
                (int)pairs.size(), MIN_MAN);

    // Baseline: no-lane shortest path (weight=1 everywhere).
    LaneField base = build_at(g, 100);  // geometry only; we pass use_lanes=false
    std::vector<std::vector<int>> base_path(pairs.size());
    for (size_t i = 0; i < pairs.size(); ++i)
        base_path[i] = astar(g, base, /*use_lanes=*/false, pairs[i].first, pairs[i].second);

    const std::vector<int> PENS = {2, 5, 10, 25, 50, 100, 150, 200, 255};
    std::vector<std::vector<std::vector<int>>> paths(PENS.size());

    std::printf("%-8s %9s %9s %12s %12s %13s\n", "penalty", "mean_len",
                "mean_agst", "%id_vs_base", "%id_vs_prev", "%id_vs_p100");
    int idx100 = -1;
    for (size_t pi = 0; pi < PENS.size(); ++pi) {
        if (PENS[pi] == 100) idx100 = (int)pi;
        LaneField lf = build_at(g, PENS[pi]);
        paths[pi].resize(pairs.size());
        double sum_len = 0, sum_agst = 0;
        int id_base = 0, id_prev = 0;
        for (size_t i = 0; i < pairs.size(); ++i) {
            paths[pi][i] = astar(g, lf, /*use_lanes=*/true, pairs[i].first, pairs[i].second);
            sum_len += paths[pi][i].size();
            sum_agst += against_edges(g, lf, paths[pi][i]);
            if (paths[pi][i] == base_path[i]) ++id_base;
            if (pi > 0 && paths[pi][i] == paths[pi - 1][i]) ++id_prev;
        }
        double np = pairs.size();
        double pid_prev = pi > 0 ? id_prev / np * 100 : 0.0;
        std::printf("%-8d %9.1f %9.3f %11.1f%% %11.1f%% ", PENS[pi],
                    sum_len / np, sum_agst / np, id_base / np * 100, pid_prev);
        if (pi == 0) std::printf("%12s\n", "-");
        else std::printf("%12s\n", "(below)");
    }

    // %identical vs p100, per penalty (the H1 core comparison).
    std::printf("\n=== identity vs penalty=100 (H1) ===\n");
    for (size_t pi = 0; pi < PENS.size(); ++pi) {
        int id = 0;
        for (size_t i = 0; i < pairs.size(); ++i)
            if (paths[pi][i] == paths[idx100][i]) ++id;
        std::printf("  penalty=%-4d  identical_to_p100 = %5.1f%%\n",
                    PENS[pi], id / (double)pairs.size() * 100);
    }

    // Verdict numbers.
    int id_100_200 = 0, agst100 = 0, agst200 = 0;
    int i200 = -1;
    for (size_t pi = 0; pi < PENS.size(); ++pi) if (PENS[pi] == 200) i200 = (int)pi;
    for (size_t i = 0; i < pairs.size(); ++i) {
        if (paths[idx100][i] == paths[i200][i]) ++id_100_200;
        agst100 += against_edges(g, build_at(g, 100), paths[idx100][i]);
        agst200 += against_edges(g, build_at(g, 200), paths[i200][i]);
    }
    double pid = id_100_200 / (double)pairs.size() * 100;
    std::printf("\n=== VERDICT ===\n");
    std::printf("  paths identical p100 vs p200 : %.1f%% (%d/%zu)\n", pid,
                id_100_200, pairs.size());
    std::printf("  total against-flow edges     : p100=%d  p200=%d\n",
                agst100, agst200);
    std::printf("  H1 (penalty saturated by 100): %s\n",
                pid >= 99.0 ? "SUPPORTED" : "REJECTED");

    // Structural invariants (true unit assertions).
    for (size_t i = 0; i < pairs.size(); ++i) {
        assert(!base_path[i].empty() && "baseline path must exist (connected)");
        assert(base_path[i].front() == pairs[i].first);
        assert(base_path[i].back() == pairs[i].second);
    }
    // Determinism: rebuild p100 and re-route one pair -> identical.
    {
        LaneField a = build_at(g, 100), b = build_at(g, 100);
        auto pa = astar(g, a, true, pairs[0].first, pairs[0].second);
        auto pb = astar(g, b, true, pairs[0].first, pairs[0].second);
        assert(pa == pb && "A* must be deterministic for identical field");
    }
    std::printf("\nlane_penalty_pathsel_test: ok\n");
    return 0;
}
