#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "region_graph.h"

namespace rovnou {

class OpenMapPartition {
  public:
    static RegionGraph build_tiles(const Grid& grid, int tile_side) {
        const int side = std::max(1, tile_side);
        const int tile_rows = (grid.rows + side - 1) / side;
        const int tile_cols = (grid.cols + side - 1) / side;
        const int regions = tile_rows * tile_cols;

        RegionGraph graph;
        graph.R = regions;
        graph.is_open_partition = true;
        graph.cell2region.assign(static_cast<size_t>(grid.cells()), -1);
        graph.static_capacity.assign(static_cast<size_t>(regions), 0.0F);
        graph.realized_capacity.assign(static_cast<size_t>(regions), 0.0F);

        for (Cell cell = 0; cell < grid.cells(); ++cell) {
            if (!grid.walkable(cell)) continue;
            const int row = cell / grid.cols;
            const int col = cell % grid.cols;
            const int region =
                (row / side) * tile_cols + static_cast<int>(col / side);
            graph.cell2region[static_cast<size_t>(cell)] = region;
            graph.static_capacity[static_cast<size_t>(region)] += 1.0F;
        }
        graph.realized_capacity = graph.static_capacity;
        fill_adjacency(grid, regions, graph);
        return graph;
    }

  private:
    static void fill_adjacency(const Grid& grid, int regions,
                               RegionGraph& graph) {
        std::vector<std::int16_t> widths(
            static_cast<size_t>(regions * regions), 0);
        for (Cell cell = 0; cell < grid.cells(); ++cell) {
            const int from = graph.region_of(cell);
            if (from < 0) continue;
            Cell nb[4];
            const int count = grid.neighbors(cell, nb);
            for (int i = 0; i < count; ++i) {
                const int to = graph.region_of(nb[i]);
                if (to >= 0 && to != from) {
                    const size_t index = static_cast<size_t>(from * regions + to);
                    widths[index] = static_cast<std::int16_t>(
                        std::min<int>(32767, widths[index] + 1));
                }
            }
        }

        graph.adj_offsets.assign(static_cast<size_t>(regions + 1), 0);
        graph.adj.clear();
        graph.portal_width.clear();
        for (int from = 0; from < regions; ++from) {
            graph.adj_offsets[static_cast<size_t>(from)] =
                static_cast<int32_t>(graph.adj.size());
            for (int to = 0; to < regions; ++to) {
                const std::int16_t width =
                    widths[static_cast<size_t>(from * regions + to)];
                if (width <= 0) continue;
                graph.adj.push_back(to);
                graph.portal_width.push_back(width);
            }
        }
        graph.adj_offsets[static_cast<size_t>(regions)] =
            static_cast<int32_t>(graph.adj.size());
    }
};

}  // namespace rovnou
