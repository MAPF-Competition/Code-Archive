#pragma once

// Exact all-pairs walkable-cell distance oracle (docs/MAP_ROOT_STRATEGY.md orz
// P0, LORR_ALLPAIRS, default OFF = byte-identical).
//
// WHY: the 2024 archive survey showed the top GAME entries all carry an exact
// all-pairs table, and the #2 team ran the FULL 6500 fleet on brc202d with our
// ancestor algorithm once distances were exact — our fixed cap 1200 on orz is
// suspected to compensate ORACLE STARVATION (ALT lower bound / manhattan
// fallbacks), not PIBT physics. This tier gives every consumer of
// DistOracle::alt_h an exact O(1) distance instead of the 16-landmark bound.
//
// FORMAT: uint16 TRIANGULAR matrix over walkable-cell indices (the Team-Zn
// memory format): W*(W+1)/2 entries. orz900d W=96,603 -> ~9.3 GB, fits the
// 128 GB eval/box hosts; the eval preprocess window (30 min) covers the W
// BFS sweeps across threads. INDEXING IS uint64 THROUGHOUT — W^2/2 = 4.67e9
// exceeds uint32 (the exact overflow class that segfaults the 2024 archive
// binaries on orz-scale maps).

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <thread>
#include <vector>

namespace DPFork {
namespace AllPairs {

constexpr std::uint16_t kUnreach = 0xFFFF;

inline bool parse_on(const char* p) {
    return p != nullptr &&
           (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

inline bool enabled() {
    static const bool v = parse_on(std::getenv("LORR_ALLPAIRS"));
    return v;
}

// triangular index over walkable ids; convention idx(hi >= lo).
inline std::uint64_t tri_idx(std::uint64_t a, std::uint64_t b) {
    if (a < b) { const std::uint64_t t = a; a = b; b = t; }
    return a * (a + 1) / 2 + b;
}

struct State {
    int rows = 0, cols = 0;
    int W = 0;                        // walkable count
    std::vector<std::int32_t> cell2w; // map cell -> walkable id (-1 = wall)
    std::vector<std::int32_t> w2cell;
    std::vector<std::uint16_t> tri;   // uint64-indexed triangular distances
    bool ready = false;
};

// Build: one BFS per walkable source, writing only pairs (src, dst<=src) so
// every pair is stored once. Sources striped across `threads` workers; each
// worker owns disjoint rows of the triangle => no synchronization needed.
template <typename BlockedFn>
inline void build(State& st, int rows, int cols, BlockedFn blocked,
                  int threads) {
    st.rows = rows; st.cols = cols;
    const int C = rows * cols;
    st.cell2w.assign(C, -1);
    st.w2cell.clear();
    for (int c = 0; c < C; ++c) {
        if (!blocked(c)) {
            st.cell2w[c] = static_cast<std::int32_t>(st.w2cell.size());
            st.w2cell.push_back(c);
        }
    }
    st.W = static_cast<int>(st.w2cell.size());
    st.tri.assign(tri_idx(static_cast<std::uint64_t>(st.W) - 1,
                          static_cast<std::uint64_t>(st.W) - 1) + 1,
                  kUnreach);
    if (threads < 1) threads = 1;
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) {
        pool.emplace_back([&, t]() {
            std::vector<std::int32_t> dist(C);
            std::deque<int> q;
            for (int s = t; s < st.W; s += threads) {
                const int src = st.w2cell[static_cast<std::size_t>(s)];
                std::memset(dist.data(), -1, sizeof(std::int32_t) * C);
                dist[src] = 0; q.clear(); q.push_back(src);
                while (!q.empty()) {
                    const int u = q.front(); q.pop_front();
                    const int d = dist[u], r = u / cols, c0 = u % cols;
                    const int nb[4] = {u + 1, u - 1, u + cols, u - cols};
                    const bool ok[4] = {c0 + 1 < cols, c0 > 0, r + 1 < rows,
                                        r > 0};
                    for (int k = 0; k < 4; ++k) {
                        const int v = nb[k];
                        if (ok[k] && st.cell2w[v] >= 0 && dist[v] < 0) {
                            dist[v] = d + 1; q.push_back(v);
                        }
                    }
                }
                // write triangle row s (dst walkable ids <= s)
                const std::uint64_t base =
                    static_cast<std::uint64_t>(s) *
                    (static_cast<std::uint64_t>(s) + 1) / 2;
                for (int w = 0; w <= s; ++w) {
                    const int dc = dist[st.w2cell[static_cast<std::size_t>(w)]];
                    st.tri[base + static_cast<std::uint64_t>(w)] =
                        (dc < 0 || dc >= kUnreach)
                            ? kUnreach
                            : static_cast<std::uint16_t>(dc);
                }
            }
        });
    }
    for (auto& th : pool) th.join();
    st.ready = true;
}

inline int query(const State& st, int cell_a, int cell_b) {
    if (!st.ready) return -1;
    const int C = st.rows * st.cols;
    if (cell_a < 0 || cell_b < 0 || cell_a >= C || cell_b >= C) return -1;
    const std::int32_t a = st.cell2w[static_cast<std::size_t>(cell_a)];
    const std::int32_t b = st.cell2w[static_cast<std::size_t>(cell_b)];
    if (a < 0 || b < 0) return -1;
    const std::uint16_t d = st.tri[tri_idx(static_cast<std::uint64_t>(a),
                                           static_cast<std::uint64_t>(b))];
    return d == kUnreach ? -1 : static_cast<int>(d);
}

inline State& state() {
    static State s;
    return s;
}

}  // namespace AllPairs
}  // namespace DPFork
