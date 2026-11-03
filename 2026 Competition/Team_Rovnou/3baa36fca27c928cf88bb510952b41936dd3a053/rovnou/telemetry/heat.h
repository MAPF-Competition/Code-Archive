#pragma once

// Region heat: where the fleet actually is, and what it is doing there.
//
// planviz on random-64-64-10 shows agents funnelled into the middle of the map.
// `exec_compatible` cannot address that -- it refuses moves the executor would
// delete, it never picks a different route. Pricing a route is the next lever,
// and pricing without measurement is how `slow/region_price.h` shipped three
// bugs. So: measure first.
//
// The obvious framing (`inflow > outflow => the centre fills up`) is only true
// as a TRANSIENT. Conservation forces inflow == outflow once occupancy settles,
// so a saturated jam reports balanced flow. The load-bearing measures are
// DENSITY (agents per FREE cell inside) and the split of what the inside agents
// do -- frozen vs advancing. inflow/outflow stay as the transient diagnostic.
//
// Diagnostic only: no planner state is derived from any of this.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"

namespace rovnou {

struct HeatRegion {
    int r0 = 0, r1 = 0, c0 = 0, c1 = 0;  // half-open [r0,r1) x [c0,c1)
};

struct HeatStats {
    int occupancy = 0;       // active agents inside now
    int inflow = 0;          // crossed in on the last observation
    int outflow = 0;         // crossed out on the last observation
    // Conservation forces the cumulative totals to converge once occupancy
    // settles: a persistent inflow_total > outflow_total means the region is
    // still filling (a transient), not that it is jammed.
    std::int64_t inflow_total = 0;
    std::int64_t outflow_total = 0;
    int frozen_inside = 0;   // inside and every horizon action is W
    int forward_inside = 0;  // inside and the executed step is a forward
    int demoted_inside = 0;  // inside and refused by the exec-compat filter
    int free_cells = 0;
    double density = 0.0;  // occupancy / free_cells, 0 when there is no capacity
    std::vector<std::pair<Cell, std::int64_t>> top_cells;  // visits, desc
};

class HeatMap {
  public:
    // The centre is the middle third of the bounding box, symmetric on both
    // sides (64 -> [21,43), leaving 21 outside each way).
    void build(const Grid& grid, int denom = 3) {
        grid_ = &grid;
        const int d = std::max(2, denom);
        region_.r0 = grid.rows / d;
        region_.r1 = grid.rows - region_.r0;
        region_.c0 = grid.cols / d;
        region_.c1 = grid.cols - region_.c0;
        visits_.assign(static_cast<size_t>(grid.cells()), 0);
        inflow_total_ = 0;
        outflow_total_ = 0;
        free_cells_ = 0;
        for (int r = region_.r0; r < region_.r1; ++r)
            for (int c = region_.c0; c < region_.c1; ++c)
                if (grid.walkable(grid.at(r, c))) ++free_cells_;
        last_ = HeatStats{};
    }

    const HeatRegion& region() const { return region_; }
    int free_cells_inside() const { return free_cells_; }

    bool inside(Cell cell) const {
        if (grid_ == nullptr || cell < 0) return false;
        const int r = cell / grid_->cols;
        const int c = cell % grid_->cols;
        return r >= region_.r0 && r < region_.r1 && c >= region_.c0 &&
               c < region_.c1;
    }

    // `actions` and `demoted` are optional (nullptr => those splits stay 0).
    void observe(const std::vector<Cell>& prev, const std::vector<Cell>& cur,
                 const std::vector<char>& active,
                 const std::vector<std::vector<ActionKind>>* actions,
                 const std::vector<char>* demoted) {
        HeatStats s;
        for (size_t a = 0; a < cur.size(); ++a) {
            if (a < active.size() && active[a] == 0) continue;
            const bool in_now = inside(cur[a]);
            const bool was_in = a < prev.size() && inside(prev[a]);
            if (in_now) {
                ++s.occupancy;
                ++visits_[static_cast<size_t>(cur[a])];
            }
            if (in_now && !was_in) ++s.inflow;
            if (!in_now && was_in) ++s.outflow;
            if (!in_now) continue;
            if (actions != nullptr && a < actions->size() &&
                !(*actions)[a].empty()) {
                const std::vector<ActionKind>& row = (*actions)[a];
                if (row[0] == ActionKind::kForward) ++s.forward_inside;
                bool all_wait = true;
                for (ActionKind k : row)
                    if (k != ActionKind::kWait) all_wait = false;
                if (all_wait) ++s.frozen_inside;
            }
            if (demoted != nullptr && a < demoted->size() && (*demoted)[a])
                ++s.demoted_inside;
        }
        inflow_total_ += s.inflow;
        outflow_total_ += s.outflow;
        s.inflow_total = inflow_total_;
        s.outflow_total = outflow_total_;
        s.free_cells = free_cells_;
        s.density = free_cells_ > 0
                        ? static_cast<double>(s.occupancy) / free_cells_
                        : 0.0;
        last_ = s;
    }

    // `topk == 0` skips the (sorted) hot-cell list.
    HeatStats stats(int topk) const {
        HeatStats s = last_;
        if (topk <= 0) return s;
        std::vector<std::pair<Cell, std::int64_t>> all;
        for (Cell c = 0; c < static_cast<Cell>(visits_.size()); ++c)
            if (visits_[static_cast<size_t>(c)] > 0)
                all.emplace_back(c, visits_[static_cast<size_t>(c)]);
        // Deterministic: visits descending, then cell id ascending.
        std::sort(all.begin(), all.end(),
                  [](const std::pair<Cell, std::int64_t>& x,
                     const std::pair<Cell, std::int64_t>& y) {
                      if (x.second != y.second) return x.second > y.second;
                      return x.first < y.first;
                  });
        if (static_cast<int>(all.size()) > topk)
            all.resize(static_cast<size_t>(topk));
        s.top_cells = std::move(all);
        return s;
    }

  private:
    const Grid* grid_ = nullptr;
    HeatRegion region_;
    int free_cells_ = 0;
    std::vector<std::int64_t> visits_;
    std::int64_t inflow_total_ = 0;
    std::int64_t outflow_total_ = 0;
    HeatStats last_;
};

}  // namespace rovnou
