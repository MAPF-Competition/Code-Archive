#pragma once
// Exact all-pairs walkable-distance oracle — uint16 TRIANGULAR matrix over
// walkable ids, uint64-indexed throughout (W^2/2 exceeds uint32 at orz scale
// 96.6k walkable ≈ 9.3 GB — the overflow class that segfaults the 2024
// archive binaries is banned by construction). One BFS per source, striped
// across threads; each worker owns disjoint triangle rows => no locks.
#include <cstdint>
#include <deque>
#include <thread>
#include <vector>

#include "grid.h"
#include "types.h"

namespace rovnou {

class Oracle {
  public:
    static constexpr std::uint16_t kUnreach = 0xFFFF;

    void build(const Grid& g, int threads) {
        grid_cells_ = g.cells();
        cell2w_.assign(static_cast<size_t>(grid_cells_), -1);
        w2cell_.clear();
        for (Cell c = 0; c < grid_cells_; ++c)
            if (g.walkable(c)) {
                cell2w_[static_cast<size_t>(c)] =
                    static_cast<std::int32_t>(w2cell_.size());
                w2cell_.push_back(c);
            }
        W_ = static_cast<int>(w2cell_.size());
        tri_.assign(tri_idx(static_cast<std::uint64_t>(W_) - 1,
                            static_cast<std::uint64_t>(W_) - 1) + 1,
                    kUnreach);
        if (threads < 1) threads = 1;
        std::vector<std::thread> pool;
        for (int t = 0; t < threads; ++t)
            pool.emplace_back([&, t] { worker(g, t, threads); });
        for (auto& th : pool) th.join();
        ready_ = true;
    }

    bool ready() const { return ready_; }
    int walkable() const { return W_; }

    // Exact walkable distance, -1 if unreachable / wall / not built.
    int dist(Cell a, Cell b) const {
        if (!ready_ || a < 0 || b < 0 || a >= grid_cells_ || b >= grid_cells_)
            return -1;
        const std::int32_t wa = cell2w_[static_cast<size_t>(a)];
        const std::int32_t wb = cell2w_[static_cast<size_t>(b)];
        if (wa < 0 || wb < 0) return -1;
        const std::uint16_t d = tri_[tri_idx(static_cast<std::uint64_t>(wa),
                                             static_cast<std::uint64_t>(wb))];
        return d == kUnreach ? -1 : static_cast<int>(d);
    }

    static std::uint64_t tri_idx(std::uint64_t a, std::uint64_t b) {
        if (a < b) { const std::uint64_t t = a; a = b; b = t; }
        return a * (a + 1) / 2 + b;
    }

  private:
    void worker(const Grid& g, int t, int stride) {
        std::vector<std::int32_t> dist(static_cast<size_t>(grid_cells_));
        std::deque<Cell> q;
        Cell nb[4];
        for (int s = t; s < W_; s += stride) {
            const Cell src = w2cell_[static_cast<size_t>(s)];
            std::fill(dist.begin(), dist.end(), -1);
            dist[static_cast<size_t>(src)] = 0;
            q.clear(); q.push_back(src);
            while (!q.empty()) {
                const Cell u = q.front(); q.pop_front();
                const int du = dist[static_cast<size_t>(u)];
                const int n = g.neighbors(u, nb);
                for (int k = 0; k < n; ++k)
                    if (dist[static_cast<size_t>(nb[k])] < 0) {
                        dist[static_cast<size_t>(nb[k])] = du + 1;
                        q.push_back(nb[k]);
                    }
            }
            const std::uint64_t base = static_cast<std::uint64_t>(s) *
                                       (static_cast<std::uint64_t>(s) + 1) / 2;
            for (int w = 0; w <= s; ++w) {
                const int d = dist[static_cast<size_t>(
                    w2cell_[static_cast<size_t>(w)])];
                tri_[base + static_cast<std::uint64_t>(w)] =
                    (d < 0 || d >= kUnreach) ? kUnreach
                                             : static_cast<std::uint16_t>(d);
            }
        }
    }

    int grid_cells_ = 0, W_ = 0;
    bool ready_ = false;
    std::vector<std::int32_t> cell2w_;
    std::vector<Cell> w2cell_;
    std::vector<std::uint16_t> tri_;
};

}  // namespace rovnou
