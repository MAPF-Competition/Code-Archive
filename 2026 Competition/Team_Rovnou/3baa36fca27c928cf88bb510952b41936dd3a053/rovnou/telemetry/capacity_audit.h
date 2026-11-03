#pragma once
// M0.5 Capacity Audit -- a DIAGNOSTIC instrument (default OFF, behaviour
// unchanged). It classifies WHERE the fleet is stuck so we can decide whether a
// congestion control layer (admission / regional K* / demand shaping) is worth
// building, or whether the bottleneck is dispersed (in which case those
// mechanism families -- all with measured refutations in this system: METER
// regional admission, K* capping, GGO guidance -- would not help).
//
// Per plan call it samples the fleet: an ACTIVE agent whose cell did not change
// since the previous call is "stuck". Each stuck agent is bucketed (priority
// order) into:
//   near-choke     -- on/adjacent to a width-1 corridor cell (discrete choke)
//   near-endpoint  -- within 2 Manhattan of its own goal (delivery/pickup queue)
//   dispersed      -- neither (open-aisle plan-time congestion)
// Plus per-choke occupancy EWMA -> a top-k concentration share (do a few chokes
// dominate the traffic?). The DECISION line: dispersed dominates => don't build
// the control layer; choke+endpoint dominate => the discrete-bottleneck
// hypothesis is alive and the audit numbers gate the next experiment.
#include <algorithm>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"

namespace rovnou {

class CapacityAudit {
  public:
    // Structural map profile for mechanism DISPATCH. Purely geometric (choke
    // density = 1-wide cells / walkable cells), so it is SEED-INVARIANT -- the
    // live audit validates it (warehouse high density -> 70% choke-bound stuck;
    // random low density -> 86% dispersed). `dense` selects lanes; `small_open`
    // selects flow (open AND small enough that the per-cycle congestion Dijkstra
    // stays in the planning budget -- flow times out on large maps).
    struct MapProfile {
        int cells = 0;
        int walkable = 0;
        int chokes = 0;
        float choke_density = 0.0f;  // chokes / walkable
        bool dense = false;          // -> enable_lanes
        bool small_open = false;     // -> enable_flow (full-field congestion)
        bool large_open = false;     // -> enable_region (coarse-region price:
                                     //    open but too big for the full field)
    };

    static MapProfile classify(const Grid& grid, float dense_thresh = 0.15f,
                               int flow_cell_cap = 20000) {
        MapProfile p;
        p.cells = grid.cells();
        p.walkable = grid.walkable_count();
        CapacityAudit a;
        a.build_chokes(grid);
        p.chokes = static_cast<int>(a.choke_count());
        p.choke_density = p.walkable > 0 ? static_cast<float>(p.chokes) /
                                               static_cast<float>(p.walkable)
                                         : 0.0f;
        p.dense = p.choke_density > dense_thresh;
        p.small_open = !p.dense && p.cells > 0 && p.cells <= flow_cell_cap;
        p.large_open = !p.dense && p.cells > flow_cell_cap;
        return p;
    }

    long long choke_count() const { return choke_count_; }

    // Chokes = cells whose passage cross-section (shorter of the horizontal and
    // vertical walkable runs through the cell) is exactly 1.
    void build_chokes(const Grid& grid) {
        const int rows = grid.rows, cols = grid.cols;
        const int n = rows * cols;
        cols_ = cols;
        is_choke_.assign(static_cast<size_t>(std::max(0, n)), 0);
        choke_occ_.assign(static_cast<size_t>(std::max(0, n)), 0.0);
        stuck_occ_.assign(static_cast<size_t>(std::max(0, n)), 0.0);
        if (n <= 0) return;
        auto walk = [&](int i) { return grid.walk[static_cast<size_t>(i)] != 0; };
        std::vector<int> hlen(static_cast<size_t>(n), 0);
        std::vector<int> vlen(static_cast<size_t>(n), 0);
        for (int r = 0; r < rows; ++r) {
            int c = 0;
            while (c < cols) {
                if (!walk(r * cols + c)) { ++c; continue; }
                int e = c;
                while (e < cols && walk(r * cols + e)) ++e;
                for (int k = c; k < e; ++k)
                    hlen[static_cast<size_t>(r * cols + k)] = e - c;
                c = e;
            }
        }
        for (int c = 0; c < cols; ++c) {
            int r = 0;
            while (r < rows) {
                if (!walk(r * cols + c)) { ++r; continue; }
                int e = r;
                while (e < rows && walk(e * cols + c)) ++e;
                for (int k = r; k < e; ++k)
                    vlen[static_cast<size_t>(k * cols + c)] = e - r;
                r = e;
            }
        }
        for (int i = 0; i < n; ++i) {
            if (!walk(i)) continue;
            const int w = std::min(hlen[static_cast<size_t>(i)],
                                   vlen[static_cast<size_t>(i)]);
            if (w == 1) { is_choke_[static_cast<size_t>(i)] = 1; ++choke_count_; }
        }
    }

    // One sample. prev/cur/goal indexed by agent; active[a]==0 skipped.
    void observe(const Grid& grid, const std::vector<Cell>& prev,
                 const std::vector<Cell>& cur, const std::vector<Cell>& goal,
                 const std::vector<char>& active) {
        ++calls_;
        const int n = static_cast<int>(cur.size());
        // Decay choke occupancy toward this call's occupancy (EWMA).
        for (int a = 0; a < n; ++a) {
            if (!active[static_cast<size_t>(a)]) continue;
            const Cell c = cur[static_cast<size_t>(a)];
            if (c >= 0 && c < static_cast<Cell>(is_choke_.size()) &&
                is_choke_[static_cast<size_t>(c)]) {
                choke_occ_[static_cast<size_t>(c)] =
                    kEwma * choke_occ_[static_cast<size_t>(c)] + (1.0 - kEwma);
            }
            ++active_ticks_;
            if (a < static_cast<int>(prev.size()) &&
                cur[static_cast<size_t>(a)] == prev[static_cast<size_t>(a)]) {
                ++stuck_;
                // Geometry-agnostic funnelling signal: where (which cell) do
                // stuck agents pile up? Concentration of this over cells
                // distinguishes global junction funnelling (few cells carry the
                // stuck mass, e.g. orz) from dispersed stalling (spread out).
                if (c >= 0 && c < static_cast<Cell>(stuck_occ_.size()))
                    stuck_occ_[static_cast<size_t>(c)] += 1.0;
                if (near_choke(grid, c)) {
                    ++stuck_choke_;
                } else if (a < static_cast<int>(goal.size()) &&
                           manhattan(grid, c, goal[static_cast<size_t>(a)]) <= 2) {
                    ++stuck_endpoint_;
                } else {
                    ++stuck_dispersed_;
                }
            }
        }
    }

    struct Summary {
        long long calls = 0;
        long long choke_count = 0;
        double stuck_frac = 0.0;
        double choke_frac = 0.0;      // of stuck agents, share on/near a choke
        double endpoint_frac = 0.0;   // of stuck, share queued at own goal
        double dispersed_frac = 0.0;  // of stuck, share in open aisles
        double choke_top_share = 0.0; // top-10% chokes' share of total choke occ
        double stuck_top_share = 0.0; // top-1% cells' share of ALL stuck mass
                                      // (geometry-agnostic funnelling signal)
    };

    Summary summarize() const {
        Summary s;
        s.calls = calls_;
        s.choke_count = choke_count_;
        s.stuck_frac = active_ticks_ > 0
                           ? static_cast<double>(stuck_) /
                                 static_cast<double>(active_ticks_)
                           : 0.0;
        const double st = stuck_ > 0 ? static_cast<double>(stuck_) : 1.0;
        s.choke_frac = static_cast<double>(stuck_choke_) / st;
        s.endpoint_frac = static_cast<double>(stuck_endpoint_) / st;
        s.dispersed_frac = static_cast<double>(stuck_dispersed_) / st;
        s.choke_top_share = top_share(choke_occ_, &is_choke_, 10);
        s.stuck_top_share = top_share(stuck_occ_, nullptr, 100);
        return s;
    }

    std::string summary_line() const {
        const Summary s = summarize();
        std::ostringstream o;
        o << "[ROVNOU:AUDIT] {"
          << "\"chokes\":" << s.choke_count
          << ",\"stuck_frac\":" << s.stuck_frac
          << ",\"choke_frac\":" << s.choke_frac
          << ",\"endpoint_frac\":" << s.endpoint_frac
          << ",\"dispersed_frac\":" << s.dispersed_frac
          << ",\"choke_top_share\":" << s.choke_top_share
          << ",\"stuck_top_share\":" << s.stuck_top_share << '}';
        return o.str();
    }

  private:
    static constexpr double kEwma = 0.99;  // ~100-call smoothing

    bool near_choke(const Grid& grid, Cell c) const {
        if (c < 0 || c >= static_cast<Cell>(is_choke_.size())) return false;
        if (is_choke_[static_cast<size_t>(c)]) return true;
        Cell nb[4];
        const int k = grid.neighbors(c, nb);
        for (int i = 0; i < k; ++i)
            if (is_choke_[static_cast<size_t>(nb[i])]) return true;
        return false;
    }

    int manhattan(const Grid& grid, Cell a, Cell b) const {
        if (a < 0 || b < 0) return 1 << 20;
        const int cols = grid.cols;
        return std::abs(a / cols - b / cols) + std::abs(a % cols - b % cols);
    }

    // Share of total occupancy carried by the busiest 1/frac_denom of cells
    // (optionally restricted to `mask` cells). High => concentrated (funnelled);
    // low => dispersed.
    static double top_share(const std::vector<double>& occ,
                            const std::vector<char>* mask, int frac_denom) {
        std::vector<double> v;
        double total = 0.0;
        for (size_t i = 0; i < occ.size(); ++i) {
            if (mask != nullptr && !(*mask)[i]) continue;
            if (occ[i] > 0.0) { v.push_back(occ[i]); total += occ[i]; }
        }
        if (v.empty() || total <= 0.0) return 0.0;
        std::sort(v.begin(), v.end(), std::greater<double>());
        const size_t topk = std::max<size_t>(
            1, v.size() / static_cast<size_t>(std::max(1, frac_denom)));
        double top = 0.0;
        for (size_t i = 0; i < topk && i < v.size(); ++i) top += v[i];
        return top / total;
    }

    int cols_ = 0;
    long long calls_ = 0, choke_count_ = 0, active_ticks_ = 0, stuck_ = 0;
    long long stuck_choke_ = 0, stuck_endpoint_ = 0, stuck_dispersed_ = 0;
    std::vector<char> is_choke_;
    std::vector<double> choke_occ_;
    std::vector<double> stuck_occ_;  // per-cell stuck-agent accumulation
};

}  // namespace rovnou
