#pragma once
#include <algorithm>
#include <deque>
#include <vector>

#include "../core/grid.h"

namespace rovnou {

struct LandmarkTable {
    Cell landmark = kNoCell;
    std::vector<int> dist;
};

class LandmarkOracle {
  public:
    static LandmarkOracle build(const Grid& grid,
                                const std::vector<Cell>& landmarks) {
        LandmarkOracle oracle;
        oracle.cells_ = grid.cells();
        for (Cell landmark : landmarks) {
            if (!grid.walkable(landmark)) continue;
            oracle.tables_.push_back(LandmarkTable{landmark, bfs(grid, landmark)});
        }
        return oracle;
    }

    static std::vector<Cell> corner_landmarks(const Grid& grid) {
        std::vector<Cell> candidates;
        candidates.reserve(4);
        add_if_walkable(grid, grid.at(0, 0), candidates);
        add_if_walkable(grid, grid.at(0, grid.cols - 1), candidates);
        add_if_walkable(grid, grid.at(grid.rows - 1, 0), candidates);
        add_if_walkable(grid, grid.at(grid.rows - 1, grid.cols - 1), candidates);
        return candidates;
    }

    int lower_bound(Cell from, Cell to) const {
        if (from < 0 || to < 0 || from >= cells_ || to >= cells_) return -1;
        int best = 0;
        for (const LandmarkTable& table : tables_) {
            const int a = table.dist[static_cast<size_t>(from)];
            const int b = table.dist[static_cast<size_t>(to)];
            if (a < 0 || b < 0) continue;
            best = std::max(best, std::abs(a - b));
        }
        return best;
    }

    size_t landmark_count() const { return tables_.size(); }

  private:
    static void add_if_walkable(const Grid& grid, Cell cell,
                                std::vector<Cell>& out) {
        if (grid.walkable(cell) &&
            std::find(out.begin(), out.end(), cell) == out.end()) {
            out.push_back(cell);
        }
    }

    static std::vector<int> bfs(const Grid& grid, Cell source) {
        std::vector<int> dist(static_cast<size_t>(grid.cells()), -1);
        std::deque<Cell> queue;
        dist[static_cast<size_t>(source)] = 0;
        queue.push_back(source);
        Cell nb[4];
        while (!queue.empty()) {
            const Cell current = queue.front();
            queue.pop_front();
            const int count = grid.neighbors(current, nb);
            for (int i = 0; i < count; ++i) {
                const Cell next = nb[i];
                if (dist[static_cast<size_t>(next)] >= 0) continue;
                dist[static_cast<size_t>(next)] =
                    dist[static_cast<size_t>(current)] + 1;
                queue.push_back(next);
            }
        }
        return dist;
    }

    int cells_ = 0;
    std::vector<LandmarkTable> tables_;
};

}  // namespace rovnou
