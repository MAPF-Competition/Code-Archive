#pragma once
#include <algorithm>
#include <deque>
#include <vector>

#include "../core/grid.h"
#include "../core/oracle.h"

namespace rovnou {

class TieredOracle {
  public:
    enum class Tier {
        kOnDemandBfs,
        kExactAllPairs,
    };

    static TieredOracle on_demand(const Grid& grid) {
        TieredOracle oracle;
        oracle.grid_ = grid;
        oracle.tier_ = Tier::kOnDemandBfs;
        return oracle;
    }

    static TieredOracle exact_all_pairs(const Grid& grid, int threads) {
        TieredOracle oracle;
        oracle.grid_ = grid;
        oracle.tier_ = Tier::kExactAllPairs;
        oracle.exact_.build(grid, threads);
        return oracle;
    }

    Tier tier() const { return tier_; }

    int dist(Cell a, Cell b) const {
        if (tier_ == Tier::kExactAllPairs && exact_.ready()) {
            return exact_.dist(a, b);
        }
        return bfs_dist(a, b);
    }

    std::vector<Cell> shortest_path(Cell start, Cell goal) const {
        if (!grid_.walkable(start) || !grid_.walkable(goal)) return {};
        if (start == goal) return {start};

        std::vector<Cell> parent(static_cast<size_t>(grid_.cells()), kNoCell);
        std::deque<Cell> queue;
        parent[static_cast<size_t>(start)] = start;
        queue.push_back(start);
        Cell nb[4];
        while (!queue.empty()) {
            const Cell current = queue.front();
            queue.pop_front();
            const int count = grid_.neighbors(current, nb);
            for (int i = 0; i < count; ++i) {
                const Cell next = nb[i];
                if (parent[static_cast<size_t>(next)] != kNoCell) continue;
                parent[static_cast<size_t>(next)] = current;
                if (next == goal) {
                    return reconstruct(parent, start, goal);
                }
                queue.push_back(next);
            }
        }
        return {};
    }

  private:
    int bfs_dist(Cell start, Cell goal) const {
        const std::vector<Cell> path = shortest_path(start, goal);
        return path.empty() ? -1 : static_cast<int>(path.size()) - 1;
    }

    static std::vector<Cell> reconstruct(const std::vector<Cell>& parent,
                                         Cell start, Cell goal) {
        std::vector<Cell> path;
        for (Cell c = goal; c != start; c = parent[static_cast<size_t>(c)]) {
            path.push_back(c);
        }
        path.push_back(start);
        std::reverse(path.begin(), path.end());
        return path;
    }

    Grid grid_;
    Tier tier_ = Tier::kOnDemandBfs;
    Oracle exact_;
};

}  // namespace rovnou
