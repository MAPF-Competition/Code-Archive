#pragma once
// Shared standalone helpers for the L1/L2 layer benches
// (tools/bench_h.cpp, tools/bench_lanes.cpp).
//
// Design constraints (metric-design workflow, 2026-06):
//  - NO framework deps (no SharedEnv.h): only MovingAI .map files in.
//  - seconds-fast, deterministic (SplitMix64 RNG, fixed seeds, no
//    std::uniform_int_distribution whose output is implementation-defined).
//  - Direction encoding matches the fork everywhere:
//    0=E(+1), 1=S(+cols), 2=W(-1), 3=N(-cols) (ActionModel moves[] order).

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace BenchCommon {

struct Grid {
    int rows = 0, cols = 0;
    std::vector<uint8_t> walk;   // 1 = walkable
    std::vector<int32_t> comp;   // connected-component id, -1 = wall
    int largest_comp = -1;
    int largest_size = 0;
    int walkable = 0;
    int cells() const { return rows * cols; }
};

// MovingAI .map: "type ..\nheight H\nwidth W\nmap\n" then H rows of W chars.
// '.' and 'G' walkable; '@', 'T', 'O' and anything else = obstacle.
inline bool load_map(const std::string& path, Grid& g) {
    std::ifstream in(path);
    if (!in) return false;
    std::string tok;
    while (in >> tok) {
        if (tok == "height") in >> g.rows;
        else if (tok == "width") in >> g.cols;
        else if (tok == "map") break;
    }
    if (g.rows <= 0 || g.cols <= 0) return false;
    in.ignore();  // newline after "map"
    g.walk.assign(static_cast<size_t>(g.rows) * g.cols, 0);
    std::string line;
    for (int r = 0; r < g.rows; ++r) {
        if (!std::getline(in, line)) return false;
        for (int c = 0; c < g.cols && c < static_cast<int>(line.size()); ++c) {
            const char ch = line[c];
            if (ch == '.' || ch == 'G') {
                g.walk[static_cast<size_t>(r) * g.cols + c] = 1;
                ++g.walkable;
            }
        }
    }
    return true;
}

// dx for the four directions; callers must bounds-check with step_ok().
inline std::array<int, 4> moves(const Grid& g) {
    return {1, g.cols, -1, -g.cols};
}

// True iff a move from `cell` along `dir` stays on the map (no row wrap)
// and lands on a walkable cell; writes the target into `to`.
inline bool step_ok(const Grid& g, int cell, int dir, int& to) {
    const int r = cell / g.cols, c = cell % g.cols;
    switch (dir) {
        case 0: if (c + 1 >= g.cols) return false; to = cell + 1; break;
        case 1: if (r + 1 >= g.rows) return false; to = cell + g.cols; break;
        case 2: if (c <= 0) return false; to = cell - 1; break;
        default: if (r <= 0) return false; to = cell - g.cols; break;
    }
    return g.walk[to] != 0;
}

inline void label_components(Grid& g) {
    const int n = g.cells();
    g.comp.assign(n, -1);
    std::vector<int> queue;
    int id = 0;
    for (int seed = 0; seed < n; ++seed) {
        if (!g.walk[seed] || g.comp[seed] >= 0) continue;
        g.comp[seed] = id;
        queue.clear();
        queue.push_back(seed);
        for (size_t qi = 0; qi < queue.size(); ++qi) {
            const int u = queue[qi];
            for (int d = 0; d < 4; ++d) {
                int v;
                if (step_ok(g, u, d, v) && g.comp[v] < 0) {
                    g.comp[v] = id;
                    queue.push_back(v);
                }
            }
        }
        if (static_cast<int>(queue.size()) > g.largest_size) {
            g.largest_size = static_cast<int>(queue.size());
            g.largest_comp = id;
        }
        ++id;
    }
}

// Unweighted cell BFS from src; dist = -1 where unreachable.
inline void cell_bfs(const Grid& g, int src, std::vector<int32_t>& dist) {
    dist.assign(g.cells(), -1);
    if (src < 0 || src >= g.cells() || !g.walk[src]) return;
    std::vector<int32_t> queue;
    queue.reserve(g.walkable);
    dist[src] = 0;
    queue.push_back(src);
    for (size_t qi = 0; qi < queue.size(); ++qi) {
        const int u = queue[qi];
        for (int d = 0; d < 4; ++d) {
            int v;
            if (step_ok(g, u, d, v) && dist[v] < 0) {
                dist[v] = dist[u] + 1;
                queue.push_back(v);
            }
        }
    }
}

// SplitMix64: deterministic across platforms/compilers.
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() {
        s += 0x9E3779B97F4A7C15ULL;
        uint64_t z = s;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    uint32_t below(uint32_t n) {
        return static_cast<uint32_t>(next() % (n > 0 ? n : 1));
    }
};

inline double now_us() {
    return std::chrono::duration<double, std::micro>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// FNV-1a over int stream: determinism checksums.
struct Hash {
    uint64_t h = 1469598103934665603ULL;
    void add(int64_t v) {
        for (int i = 0; i < 8; ++i) {
            h ^= static_cast<uint64_t>(v >> (i * 8)) & 0xFF;
            h *= 1099511628211ULL;
        }
    }
};

}  // namespace BenchCommon
