#pragma once
// Per-map DIRECTED LANE FIELD -- ported from dp_fork/lane_field.h.
//
// WHY: the measured rovnou-vs-dp_fork gap is dominated on DENSE corridor maps
// (warehouse 13%) by dp_fork's static one-way lanes, which rovnou lacks
// entirely (project_rovnou_gap_rootcause). This is that field: per cell, per
// direction, an EDGE COST of kOk=1 (with the lane) or `against` (>1, against a
// one-way corridor). Consumed by the lane-aware goal heuristic so the whole
// route -- not just one step -- prefers lane-compliant edges.
//
// Deterministic, init-time, O(cells): Chebyshev clearance chamfer -> walkable
// run cross-sections -> one-way assignment (1-wide corridors alternate by
// ordinal parity; 3-8 wide passages split; wider = neutral). No RNG, no wall
// clock. Weights are never masks, so lane-allowed adjacency == base adjacency
// by construction (penalties never disconnect the graph). Neutral (all kOk) on
// open maps where every cell's clearance exceeds the corridor threshold, so
// enabling it on rand is inert -- matching dp_fork (rand ships lanes=false).
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"

namespace rovnou {

class LaneField {
  public:
    // Direction encoding matches Orientation / grid neighbour order:
    // 0=E(+1), 1=S(+cols), 2=W(-1), 3=N(-cols).
    enum Dir { kE = 0, kS = 1, kW = 2, kN = 3 };
    static constexpr int kOk = 1;
    static constexpr int kZoneClearance = 5;  // clearance <= 5 => corridor
    static constexpr int kMaxLaneWidth = 8;   // 3-8 wide passages split

    // `against` is the edge cost for moving against a one-way corridor
    // (clamped to [2,255]; must exceed kOk to bias). Returns the biased count.
    int build(const Grid& grid, int against) {
        const int rows = grid.rows, cols = grid.cols;
        const int n = rows * cols;
        rows_ = rows;
        cols_ = cols;
        w_.assign(static_cast<size_t>(std::max(0, n)) * 4,
                  static_cast<unsigned char>(kOk));
        if (n <= 0) return 0;
        const int pen = std::max(2, std::min(255, against));
        auto walk = [&](int i) { return grid.walk[static_cast<size_t>(i)] != 0; };

        // (1) Chebyshev clearance: two-pass 8-neighbour chamfer (exact L-inf;
        // out-of-bounds = obstacle at distance 0).
        constexpr int kInf = 1 << 29;
        std::vector<int> clr(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i)
            clr[static_cast<size_t>(i)] = walk(i) ? kInf : 0;
        auto at = [&](int r, int c) -> int {
            if (r < 0 || r >= rows || c < 0 || c >= cols) return 0;
            return clr[static_cast<size_t>(r * cols + c)];
        };
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (clr[static_cast<size_t>(i)] == 0) continue;
                int b = at(r - 1, c - 1);
                b = std::min(b, at(r - 1, c));
                b = std::min(b, at(r - 1, c + 1));
                b = std::min(b, at(r, c - 1));
                if (b + 1 < clr[static_cast<size_t>(i)])
                    clr[static_cast<size_t>(i)] = b + 1;
            }
        for (int r = rows - 1; r >= 0; --r)
            for (int c = cols - 1; c >= 0; --c) {
                const int i = r * cols + c;
                if (clr[static_cast<size_t>(i)] == 0) continue;
                int b = at(r + 1, c + 1);
                b = std::min(b, at(r + 1, c));
                b = std::min(b, at(r + 1, c - 1));
                b = std::min(b, at(r, c + 1));
                if (b + 1 < clr[static_cast<size_t>(i)])
                    clr[static_cast<size_t>(i)] = b + 1;
            }

        // (2a) walkable run lengths + ends through every cell.
        std::vector<int> hlen(static_cast<size_t>(n), 0);
        std::vector<int> hleft(static_cast<size_t>(n), 0);
        std::vector<int> vlen(static_cast<size_t>(n), 0);
        std::vector<int> vtop(static_cast<size_t>(n), 0);
        for (int r = 0; r < rows; ++r) {
            int c = 0;
            while (c < cols) {
                if (!walk(r * cols + c)) { ++c; continue; }
                int e = c;
                while (e < cols && walk(r * cols + e)) ++e;
                for (int k = c; k < e; ++k) {
                    hlen[static_cast<size_t>(r * cols + k)] = e - c;
                    hleft[static_cast<size_t>(r * cols + k)] = c;
                }
                c = e;
            }
        }
        for (int c = 0; c < cols; ++c) {
            int r = 0;
            while (r < rows) {
                if (!walk(r * cols + c)) { ++r; continue; }
                int e = r;
                while (e < rows && walk(e * cols + c)) ++e;
                for (int k = r; k < e; ++k) {
                    vlen[static_cast<size_t>(k * cols + c)] = e - r;
                    vtop[static_cast<size_t>(k * cols + c)] = r;
                }
                r = e;
            }
        }

        int biased = 0;
        // Preferred-direction setter: a cell flows along dir, so the edge OUT
        // of it in the OPPOSITE direction pays `against`.
        auto set_pref = [&](int i, int dir) {
            w_[(static_cast<size_t>(i) << 2) | static_cast<size_t>((dir + 2) & 3)] =
                static_cast<unsigned char>(pen);
            ++biased;
        };

        // (2b) classification; 1-wide corridor cells only MARKED here.
        std::vector<unsigned char> mark(static_cast<size_t>(n), 0);
        std::vector<unsigned char> row_h1(static_cast<size_t>(rows), 0);
        std::vector<unsigned char> col_v1(static_cast<size_t>(cols), 0);
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (!walk(i) || clr[static_cast<size_t>(i)] > kZoneClearance)
                    continue;
                const int h = hlen[static_cast<size_t>(i)];
                const int v = vlen[static_cast<size_t>(i)];
                if (h == v) continue;  // junction/ambiguous: neutral
                if (h > v) {           // horizontal passage, width = v
                    const int width = v;
                    if (width == 1) {
                        mark[static_cast<size_t>(i)] = 1;
                        row_h1[static_cast<size_t>(r)] = 1;
                    } else if (width <= kMaxLaneWidth) {
                        const int k = r - vtop[static_cast<size_t>(i)];
                        if (k < width / 2)
                            set_pref(i, kW);          // north half westbound
                        else if (k >= (width + 1) / 2)
                            set_pref(i, kE);          // south half eastbound
                    }
                } else {  // vertical passage, width = h
                    const int width = h;
                    if (width == 1) {
                        mark[static_cast<size_t>(i)] = 2;
                        col_v1[static_cast<size_t>(c)] = 1;
                    } else if (width <= kMaxLaneWidth) {
                        const int k = c - hleft[static_cast<size_t>(i)];
                        if (k < width / 2)
                            set_pref(i, kS);          // west half southbound
                        else if (k >= (width + 1) / 2)
                            set_pref(i, kN);          // east half northbound
                    }
                }
            }

        // (2c) 1-wide corridors: alternate by corridor ORDINAL parity (literal
        // row/col parity is degenerate on the real warehouse map).
        int ord = 0;
        for (int r = 0; r < rows; ++r) {
            if (!row_h1[static_cast<size_t>(r)]) continue;
            const int dir = ((ord++ & 1) == 0) ? kE : kW;
            for (int c = 0; c < cols; ++c) {
                const int i = r * cols + c;
                if (mark[static_cast<size_t>(i)] == 1) set_pref(i, dir);
            }
        }
        ord = 0;
        for (int c = 0; c < cols; ++c) {
            if (!col_v1[static_cast<size_t>(c)]) continue;
            const int dir = ((ord++ & 1) == 0) ? kS : kN;
            for (int r = 0; r < rows; ++r) {
                const int i = r * cols + c;
                if (mark[static_cast<size_t>(i)] == 2) set_pref(i, dir);
            }
        }
        return biased;
    }

    bool ready() const { return !w_.empty(); }

    // Edge cost of moving OUT of `from` in direction `dir`: kOk or `against`.
    int weight(Cell from, int dir) const {
        if (w_.empty() || from < 0 ||
            (static_cast<size_t>(from) << 2) >= w_.size())
            return kOk;
        return w_[(static_cast<size_t>(from) << 2) |
                  static_cast<size_t>(dir & 3)];
    }

  private:
    int rows_ = 0, cols_ = 0;
    std::vector<unsigned char> w_;  // per cell x 4 directions, edge cost
};

}  // namespace rovnou
