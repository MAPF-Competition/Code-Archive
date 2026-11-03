#pragma once

// Per-portal congestion load -> a non-negative integer PRICE.
//
// The price is consumed by `fast/portal_heuristic.h` as the EDGE COST of a
// portal crossing (`cross_cost = 1 + price[p]`), so h stays the exact distance
// of a real graph. It is never added to h as a potential -- that form makes h
// rise in every direction at once and the agent brakes instead of rerouting
// (the `slow/region_price.h` failure that measured as REFUTED on orz).
//
//   price[p] = clamp(round(lambda * occupancy_ewma[p]), 0, price_max)
//
// occupancy_ewma[p] is the fraction of portal p's gate cells that hold an agent,
// smoothed over cycles. Reverse-flow and queue terms are deliberately absent:
// mixing them in from the start makes a negative result unattributable.
//
// Everything is integer fixed point (per-mille). Floats would put the planner's
// determinism at the mercy of FP contraction across build flavours.

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "../core/types.h"
#include "../static/portal_graph.h"

namespace rovnou {

struct PortalPriceConfig {
    bool enabled = false;  // LORR_ROVNOU_PORTAL_PRICE
    int lambda = 4;        // LORR_ROVNOU_PORTAL_PRICE_LAMBDA (price at full load)
    int price_max = 8;     // LORR_ROVNOU_PORTAL_PRICE_MAX
    int period = 8;        // LORR_ROVNOU_PORTAL_PRICE_PERIOD (cycles between recompute)
    int alpha_pct = 30;    // EWMA weight of the newest sample, percent
};

class PortalLoad {
  public:
    void build(const PortalGraph& pg) {
        const size_t P = static_cast<size_t>(pg.portal_count());
        capacity_.assign(P, 0);
        ewma_pm_.assign(P, 0);
        price_.assign(P, 0);
        occupied_.assign(P, 0);
        cell_portal_.clear();
        cell_portal_.reserve(static_cast<size_t>(pg.gate_count()) * 2);
        for (int i = 0; i < pg.gate_count(); ++i) {
            const Gate& g = pg.gate(i);
            cell_portal_[g.cell] = g.portal;
            ++capacity_[static_cast<size_t>(g.portal)];
        }
        samples_ = 0;
    }

    // One occupancy sample: the cells the fleet currently stands on.
    void observe(const std::vector<Cell>& agent_cells) {
        std::fill(occupied_.begin(), occupied_.end(), 0);
        for (Cell c : agent_cells) {
            const auto it = cell_portal_.find(c);
            if (it != cell_portal_.end())
                ++occupied_[static_cast<size_t>(it->second)];
        }
        const std::int32_t a = clamp_pct(alpha_pct_);
        for (size_t p = 0; p < ewma_pm_.size(); ++p) {
            const std::int32_t cap = std::max(1, capacity_[p]);
            const std::int32_t sample_pm =
                std::min(1000, occupied_[p] * 1000 / cap);
            ewma_pm_[p] = ((100 - a) * ewma_pm_[p] + a * sample_pm) / 100;
        }
        ++samples_;
    }

    // Quantise the EWMA into the crossing surcharge. Returns true iff the price
    // vector changed -- the caller must then drop the per-goal cache, and the
    // per-goal Dijkstra is the expensive part, so a steady fleet pays nothing.
    bool recompute_price(const PortalPriceConfig& cfg) {
        alpha_pct_ = cfg.alpha_pct;
        const std::int32_t lambda = std::max(0, cfg.lambda);
        const std::int32_t cap = std::max(0, cfg.price_max);
        bool changed = false;
        for (size_t p = 0; p < price_.size(); ++p) {
            const std::int32_t want = std::min(
                cap, (lambda * ewma_pm_[p] + 500) / 1000);  // round-to-nearest
            if (want != price_[p]) {
                price_[p] = want;
                changed = true;
            }
        }
        return changed;
    }

    const std::vector<std::int32_t>& price() const { return price_; }

    // ---- telemetry -------------------------------------------------------
    int nonzero_count() const {
        int n = 0;
        for (std::int32_t p : price_)
            if (p > 0) ++n;
        return n;
    }
    int price_percentile(int pct) const { return percentile(price_, pct); }
    int occupancy_p95_permille() const { return percentile(ewma_pm_, 95); }
    int occupancy_percentile_permille(int pct) const {
        return percentile(ewma_pm_, pct);
    }
    std::int64_t samples() const { return samples_; }
    int portal_count() const { return static_cast<int>(price_.size()); }

  private:
    static std::int32_t clamp_pct(int v) {
        return static_cast<std::int32_t>(std::min(100, std::max(0, v)));
    }
    static int percentile(const std::vector<std::int32_t>& v, int pct) {
        if (v.empty()) return 0;
        std::vector<std::int32_t> s(v);
        std::sort(s.begin(), s.end());
        size_t i = static_cast<size_t>(static_cast<std::int64_t>(pct) *
                                       static_cast<std::int64_t>(s.size() - 1) /
                                       100);
        return s[i];
    }

    std::unordered_map<Cell, std::int32_t> cell_portal_;  // gate cell -> portal
    std::vector<std::int32_t> capacity_;                  // gate cells per portal
    std::vector<std::int32_t> occupied_;                  // scratch, per sample
    std::vector<std::int32_t> ewma_pm_;                   // per-mille saturation
    std::vector<std::int32_t> price_;
    int alpha_pct_ = 30;
    std::int64_t samples_ = 0;
};

}  // namespace rovnou
