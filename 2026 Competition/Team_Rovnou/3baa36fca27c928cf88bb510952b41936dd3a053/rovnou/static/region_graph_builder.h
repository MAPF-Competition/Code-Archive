#pragma once
#include <deque>
#include <vector>

#include "../core/grid.h"
#include "region_graph.h"

namespace rovnou {

class RegionGraphBuilder {
  public:
    static RegionGraph connected_components(const Grid& grid) {
        RegionGraph graph;
        graph.cell2region.assign(static_cast<size_t>(grid.cells()), -1);
        Cell nb[4];
        for (Cell start = 0; start < grid.cells(); ++start) {
            if (!grid.walkable(start) ||
                graph.cell2region[static_cast<size_t>(start)] >= 0) {
                continue;
            }
            const int region = graph.R++;
            graph.static_capacity.push_back(0.0F);
            std::deque<Cell> queue;
            queue.push_back(start);
            graph.cell2region[static_cast<size_t>(start)] = region;
            while (!queue.empty()) {
                const Cell current = queue.front();
                queue.pop_front();
                graph.static_capacity[static_cast<size_t>(region)] += 1.0F;
                const int count = grid.neighbors(current, nb);
                for (int i = 0; i < count; ++i) {
                    const Cell next = nb[i];
                    if (graph.cell2region[static_cast<size_t>(next)] >= 0) {
                        continue;
                    }
                    graph.cell2region[static_cast<size_t>(next)] = region;
                    queue.push_back(next);
                }
            }
        }
        graph.realized_capacity = graph.static_capacity;
        graph.adj_offsets.assign(static_cast<size_t>(graph.R + 1), 0);
        return graph;
    }
};

}  // namespace rovnou
