#pragma once

// Hierarchical PORTAL / GATE graph — the corrected coarse routing kernel.
//
// WHY THIS EXISTS (measured, 2026-07-09). `slow/region_price.h` priced a coarse
// tile graph and ADDED the result to the fine unpriced distance. It lost on orz
// (tasks 312->277->181->129 as lambda rose; moved_sum fell with it) because of
// three defects, all fixed structurally here:
//
//  1. CONNECTIVITY. Its region Dijkstra walked the tile lattice with only a
//     bounds check, i.e. it routed THROUGH WALLS. Here a region transition
//     exists only where a real free->free cell crossing does.
//  2. UNITS. A region hop cost 1 while the fine term counted CELLS. Here every
//     edge carries a TRUE cell distance, so the graph speaks one unit: cells.
//  3. INJECTION. A coarse EXCESS potential added to an unpriced fine distance
//     is not a shortest-path field of any graph, so h could rise in every
//     direction and the agent BRAKED instead of rerouting. Here h(cell,goal) IS
//     the exact distance to the goal in a REAL graph, so it strictly descends —
//     congestion can only change WHICH route, never whether to move.
//
// A GATE is ONE crossing cell, and every gate is its own node. An earlier
// version collapsed a whole portal (a contiguous run of crossings) onto a single
// representative cell: on orz at tile=8 that squeezed 3512 openings of mean
// width 6.05, discarded 19,415 crossing cells, and gridlocked the fleet by tick
// ~1360 (moved 3704 -> 1100, failed_roots 0 -> 5277) because every agent queued
// on one cell. Bundling a portal's cells into one NODE is equally wrong: it
// makes h(a_i) identical for all a_i while the real walk differs, so h stops
// being a graph distance and the descent invariant dies. One cell, one node.
//
// Memory: intra-region fields are per (region, gate) over that region's cells
// only — never a per-goal full-map field (3.73 MiB/goal = the 20 GB eval OOM).

#include <algorithm>
#include <cstdint>
#include <deque>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"
#include "region_graph.h"

namespace rovnou {

// A contiguous run of free->free crossings between two regions. Identity and
// pricing unit (a wide portal is one congestion resource); routing uses gates.
struct Portal {
    std::int32_t id = -1;
    Cell cell_a = kNoCell;   // representative crossing (telemetry only)
    Cell cell_b = kNoCell;
    std::int32_t region_a = -1;
    std::int32_t region_b = -1;
    std::int16_t width = 0;  // contiguous crossings == usable lanes
};

// One crossing cell. `partner` is the adjacent cell in the neighbouring region;
// stepping between them is the region transition.
struct Gate {
    Cell cell = kNoCell;
    Cell partner = kNoCell;
    std::int32_t portal = -1;
    std::int32_t region = -1;
    std::int32_t partner_gate = -1;
    std::int32_t slot = -1;  // index within its region's gate list
};

class PortalGraph {
  public:
    static constexpr std::uint16_t kUnreach = 0xFFFF;

    // Cheap tile partition. `OpenMapPartition::build_tiles` also fills a region
    // ADJACENCY through a dense R*R matrix: at tile=8 on orz900d (R=15,334) that
    // is a 470 MB transient allocation, quadratic in tile fineness. PortalGraph
    // never reads it (it derives topology from real crossings), so it only needs
    // the cell->region map. This builder skips the quadratic step.
    static RegionGraph tile_partition(const Grid& grid, int tile_side) {
        const int side = std::max(1, tile_side);
        const int tcols = (grid.cols + side - 1) / side;
        const int trows = (grid.rows + side - 1) / side;
        RegionGraph g;
        g.R = trows * tcols;
        g.is_open_partition = true;
        g.cell2region.assign(static_cast<size_t>(grid.cells()), -1);
        g.static_capacity.assign(static_cast<size_t>(g.R), 0.0F);
        for (Cell c = 0; c < grid.cells(); ++c) {
            if (!grid.walkable(c)) continue;
            const int region = ((c / grid.cols) / side) * tcols +
                               ((c % grid.cols) / side);
            g.cell2region[static_cast<size_t>(c)] = region;
            g.static_capacity[static_cast<size_t>(region)] += 1.0F;
        }
        g.realized_capacity = g.static_capacity;
        return g;
    }

    void build(const Grid& grid, const RegionGraph& regions) {
        grid_ = &grid;
        R_ = regions.R;
        cell2region_ = regions.cell2region;
        index_region_cells(grid);
        extract_portals_and_gates(grid);
        build_intra_fields();
    }

    int portal_count() const { return static_cast<int>(portals_.size()); }
    const Portal& portal(int id) const {
        return portals_[static_cast<size_t>(id)];
    }
    int gate_count() const { return static_cast<int>(gates_.size()); }
    const Gate& gate(int id) const { return gates_[static_cast<size_t>(id)]; }
    // Gate ids incident to region r, in deterministic order (slot == index).
    const std::vector<std::int32_t>& gates_of(int r) const {
        return region_gates_[static_cast<size_t>(r)];
    }
    int region_count() const { return R_; }

    int region_of(Cell c) const {
        if (c < 0 || c >= static_cast<Cell>(cell2region_.size())) return -1;
        return cell2region_[static_cast<size_t>(c)];
    }
    int local(Cell cell) const {
        if (cell < 0 || cell >= static_cast<Cell>(cell2local_.size())) return -1;
        return cell2local_[static_cast<size_t>(cell)];
    }
    const std::vector<Cell>& region_cells(int r) const {
        return region_cells_[static_cast<size_t>(r)];
    }

    // Cell distance, INSIDE region r only, from region r's slot-k gate to `cell`.
    std::uint16_t intra(int r, int k, Cell cell) const {
        const int li = local(cell);
        if (li < 0 || region_of(cell) != r) return kUnreach;
        const size_t n = region_cells_[static_cast<size_t>(r)].size();
        return intra_[static_cast<size_t>(r)][static_cast<size_t>(k) * n +
                                             static_cast<size_t>(li)];
    }
    std::uint16_t intra_pair(int r, int k1, int k2) const {
        const size_t K = region_gates_[static_cast<size_t>(r)].size();
        return pair_[static_cast<size_t>(r)][static_cast<size_t>(k1) * K +
                                            static_cast<size_t>(k2)];
    }

    // BFS inside region r from `src` (must be in r); out is region-local.
    void intra_bfs(int r, Cell src, std::vector<std::uint16_t>& out) const {
        const std::vector<Cell>& cells = region_cells_[static_cast<size_t>(r)];
        out.assign(cells.size(), kUnreach);
        if (region_of(src) != r) return;
        std::deque<Cell> q;
        out[static_cast<size_t>(local(src))] = 0;
        q.push_back(src);
        Cell nb[4];
        while (!q.empty()) {
            const Cell u = q.front();
            q.pop_front();
            const std::uint16_t du = out[static_cast<size_t>(local(u))];
            const int cnt = grid_->neighbors(u, nb);
            for (int i = 0; i < cnt; ++i) {
                if (region_of(nb[i]) != r) continue;
                const int lv = local(nb[i]);
                if (out[static_cast<size_t>(lv)] != kUnreach) continue;
                out[static_cast<size_t>(lv)] = static_cast<std::uint16_t>(du + 1);
                q.push_back(nb[i]);
            }
        }
    }

    std::size_t bytes() const {
        std::size_t b = gates_.size() * sizeof(Gate);
        for (const auto& v : intra_) b += v.size() * sizeof(std::uint16_t);
        for (const auto& v : pair_) b += v.size() * sizeof(std::uint16_t);
        return b;
    }

  private:
    void index_region_cells(const Grid& grid) {
        cell2local_.assign(static_cast<size_t>(grid.cells()), -1);
        region_cells_.assign(static_cast<size_t>(R_), {});
        for (Cell c = 0; c < grid.cells(); ++c) {
            const int r = region_of(c);
            if (r < 0) continue;
            cell2local_[static_cast<size_t>(c)] =
                static_cast<int>(region_cells_[static_cast<size_t>(r)].size());
            region_cells_[static_cast<size_t>(r)].push_back(c);
        }
    }

    struct Crossing {
        std::int32_t ra, rb;
        std::int8_t dir;     // 0 = east step, 1 = south step
        std::int32_t coord;  // row for an east step, col for a south step
        Cell a, b;
    };

    void extract_portals_and_gates(const Grid& grid) {
        std::vector<Crossing> xs;
        for (Cell c = 0; c < grid.cells(); ++c) {
            const int ra = region_of(c);
            if (ra < 0) continue;
            const int row = c / grid.cols, col = c % grid.cols;
            if (col + 1 < grid.cols && grid.walkable(c + 1) &&
                region_of(c + 1) != ra)
                xs.push_back({ra, region_of(c + 1), 0, row, c, c + 1});
            if (row + 1 < grid.rows && grid.walkable(c + grid.cols) &&
                region_of(c + grid.cols) != ra)
                xs.push_back(
                    {ra, region_of(c + grid.cols), 1, col, c, c + grid.cols});
        }
        std::stable_sort(xs.begin(), xs.end(),
                         [](const Crossing& x, const Crossing& y) {
                             if (x.ra != y.ra) return x.ra < y.ra;
                             if (x.rb != y.rb) return x.rb < y.rb;
                             if (x.dir != y.dir) return x.dir < y.dir;
                             return x.coord < y.coord;
                         });

        portals_.clear();
        gates_.clear();
        region_gates_.assign(static_cast<size_t>(R_), {});
        size_t i = 0;
        while (i < xs.size()) {
            size_t j = i + 1;
            while (j < xs.size() && xs[j].ra == xs[i].ra &&
                   xs[j].rb == xs[i].rb && xs[j].dir == xs[i].dir &&
                   xs[j].coord == xs[j - 1].coord + 1)
                ++j;
            const Crossing& mid = xs[i + (j - i) / 2];
            Portal p;
            p.id = static_cast<std::int32_t>(portals_.size());
            p.cell_a = mid.a;
            p.cell_b = mid.b;
            p.region_a = mid.ra;
            p.region_b = mid.rb;
            p.width = static_cast<std::int16_t>(j - i);
            // Every crossing of the run becomes a PAIR of gates: the whole
            // opening is usable, and each cell is its own node so h stays a
            // real graph distance.
            for (size_t x = i; x < j; ++x) {
                const std::int32_t ga = static_cast<std::int32_t>(gates_.size());
                const std::int32_t gb = ga + 1;
                gates_.push_back({xs[x].a, xs[x].b, p.id, xs[x].ra, gb, -1});
                gates_.push_back({xs[x].b, xs[x].a, p.id, xs[x].rb, ga, -1});
            }
            portals_.push_back(p);
            i = j;
        }
        for (std::int32_t g = 0; g < static_cast<std::int32_t>(gates_.size());
             ++g) {
            auto& list = region_gates_[static_cast<size_t>(gates_[static_cast<size_t>(g)].region)];
            gates_[static_cast<size_t>(g)].slot = static_cast<std::int32_t>(list.size());
            list.push_back(g);
        }
    }

    void build_intra_fields() {
        intra_.assign(static_cast<size_t>(R_), {});
        pair_.assign(static_cast<size_t>(R_), {});
        std::vector<std::uint16_t> field;
        for (int r = 0; r < R_; ++r) {
            const std::vector<std::int32_t>& gs = region_gates_[static_cast<size_t>(r)];
            const size_t K = gs.size(), n = region_cells_[static_cast<size_t>(r)].size();
            intra_[static_cast<size_t>(r)].assign(K * n, kUnreach);
            for (size_t k = 0; k < K; ++k) {
                intra_bfs(r, gates_[static_cast<size_t>(gs[k])].cell, field);
                std::copy(field.begin(), field.end(),
                          intra_[static_cast<size_t>(r)].begin() +
                              static_cast<std::ptrdiff_t>(k * n));
            }
            pair_[static_cast<size_t>(r)].assign(K * K, kUnreach);
            for (size_t k1 = 0; k1 < K; ++k1)
                for (size_t k2 = 0; k2 < K; ++k2)
                    pair_[static_cast<size_t>(r)][k1 * K + k2] =
                        intra(r, static_cast<int>(k1),
                              gates_[static_cast<size_t>(gs[k2])].cell);
        }
    }

    const Grid* grid_ = nullptr;
    int R_ = 0;
    std::vector<std::int32_t> cell2region_;
    std::vector<int> cell2local_;
    std::vector<std::vector<Cell>> region_cells_;
    std::vector<Portal> portals_;
    std::vector<Gate> gates_;
    std::vector<std::vector<std::int32_t>> region_gates_;
    std::vector<std::vector<std::uint16_t>> intra_;  // [r][slot*n + local]
    std::vector<std::vector<std::uint16_t>> pair_;   // [r][k1*K + k2]
};

}  // namespace rovnou
