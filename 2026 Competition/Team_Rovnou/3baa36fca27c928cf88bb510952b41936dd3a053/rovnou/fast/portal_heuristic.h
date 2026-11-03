#pragma once

// Hierarchical goal heuristic over the GATE graph — the congestion-priced
// routing kernel that CANNOT brake.
//
//   h(cell, goal) = min over gates g of region(cell) of
//                       intra(region(cell), g, cell) + D(g)
//                   [and the exact intra-region distance when the goal shares
//                    the region]
//
//   D(g) = priced distance from gate cell g to the goal, in the graph where you
//          walk freely inside a region (true cell distances) and step across a
//          gate to its partner for 1 + price[portal].
//
// h is therefore the exact distance-to-goal of a REAL graph, so it strictly
// descends from every reachable non-goal cell. Congestion raises crossing costs,
// which changes the argmin route (REROUTE) and can never create a local minimum
// (BRAKE) — precisely the property the additive `slow/region_price.h` potential
// lacked. Integer costs throughout: no float tie can flatten the gradient.
//
// One gate per crossing CELL (not per portal): a portal's whole width is usable
// and h stays a real distance. Bundling a portal's cells into one node makes
// h(a_i) identical for all a_i while the real walk differs — that relaxation
// breaks descent (caught by `assert_strict_descent`), and collapsing them onto
// one representative cell gridlocked orz at tile=8 by tick ~1360.
//
// Memory per goal: O(gates) + the goal region's own cells. Never a full-map
// field (3.73 MiB/goal; orz-1800 live peaked at 31.8 GiB of goal cache -> 0).
// Because every crossing cell is its own node, the gate graph is an exact
// decomposition: measured h/true = 1.0000 on 13801 orz900d pairs at every tile.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"
#include "../static/portal_graph.h"

namespace rovnou {

class PortalHeuristic {
  public:
    static constexpr std::int32_t kUnreach = 1 << 29;

    PortalHeuristic(const Grid& grid, const PortalGraph& pg)
        : grid_(&grid), pg_(&pg) {}

    // `price[p] >= 0` is the extra integer cost of crossing PORTAL p this cycle
    // (a portal is one congestion resource; all its gates share the price).
    // nullptr => clean map. Prices invalidate the goal cache.
    void begin_cycle(const std::vector<std::int32_t>* price) {
        price_ = price;
        cache_.clear();
        build_us_.clear();
    }

    std::int32_t distance(Cell cell, Cell goal) {
        const int r = pg_->region_of(cell);
        if (r < 0) return kUnreach;
        const GoalData& gd = data_for(goal);
        std::int32_t best = kUnreach;
        if (r == gd.goal_region) {
            const std::uint16_t d =
                gd.goal_intra[static_cast<size_t>(pg_->local(cell))];
            if (d != PortalGraph::kUnreach) best = d;
        }
        const auto& gs = pg_->gates_of(r);
        for (size_t k = 0; k < gs.size(); ++k) {
            const std::uint16_t a = pg_->intra(r, static_cast<int>(k), cell);
            if (a == PortalGraph::kUnreach) continue;
            const std::int32_t dn = gd.node_dist[static_cast<size_t>(gs[k])];
            if (dn >= kUnreach) continue;
            best = std::min<std::int32_t>(best, a + dn);
        }
        return best;
    }

    std::size_t cached_goals() const { return cache_.size(); }
    // Cost of the priced rebuild: the per-goal Dijkstra is what pricing buys
    // its reroutes with, so it must stay off the critical path (KILL gate).
    std::size_t goal_builds() const { return builds_; }
    std::uint32_t build_us_percentile(int pct) const {
        if (build_us_.empty()) return 0;
        std::vector<std::uint32_t> s(build_us_);
        std::sort(s.begin(), s.end());
        const std::size_t i = static_cast<std::size_t>(
            static_cast<std::int64_t>(pct) *
            static_cast<std::int64_t>(s.size() - 1) / 100);
        return s[i];
    }
    std::size_t cache_bytes() const {
        std::size_t b = 0;
        for (const auto& kv : cache_)
            b += kv.second.node_dist.size() * sizeof(std::int32_t) +
                 kv.second.goal_intra.size() * sizeof(std::uint16_t);
        return b;
    }

  private:
    struct GoalData {
        std::vector<std::int32_t> node_dist;    // per gate
        std::vector<std::uint16_t> goal_intra;  // goal region's cells
        int goal_region = -1;
    };

    std::int32_t cross_cost(std::int32_t portal) const {
        const std::int32_t extra =
            (price_ != nullptr && static_cast<size_t>(portal) < price_->size())
                ? std::max(0, (*price_)[static_cast<size_t>(portal)])
                : 0;
        return 1 + extra;
    }

    const GoalData& data_for(Cell goal) {
        auto it = cache_.find(goal);
        if (it != cache_.end()) return it->second;
        const auto t0 = std::chrono::steady_clock::now();
        GoalData gd = build(goal);
        const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
        build_us_.push_back(static_cast<std::uint32_t>(us));
        ++builds_;
        return cache_.emplace(goal, std::move(gd)).first->second;
    }

    GoalData build(Cell goal) const {
        GoalData gd;
        gd.goal_region = pg_->region_of(goal);
        gd.node_dist.assign(static_cast<size_t>(pg_->gate_count()), kUnreach);
        if (gd.goal_region < 0) return gd;
        pg_->intra_bfs(gd.goal_region, goal, gd.goal_intra);

        using QN = std::pair<std::int32_t, std::int32_t>;
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        const auto& gs = pg_->gates_of(gd.goal_region);
        for (size_t k = 0; k < gs.size(); ++k) {
            const Cell gc = pg_->gate(gs[k]).cell;
            const std::uint16_t d =
                gd.goal_intra[static_cast<size_t>(pg_->local(gc))];
            if (d == PortalGraph::kUnreach) continue;
            if (d < gd.node_dist[static_cast<size_t>(gs[k])]) {
                gd.node_dist[static_cast<size_t>(gs[k])] = d;
                pq.push({d, gs[k]});
            }
        }

        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const std::int32_t v = top.second;
            if (top.first > gd.node_dist[static_cast<size_t>(v)]) continue;
            const Gate& g = pg_->gate(v);

            // (a) step across the gate into the neighbouring region.
            relax(gd, pq, g.partner_gate, top.first + cross_cost(g.portal));

            // (b) walk inside this region to any other gate of it.
            const auto& sib = pg_->gates_of(g.region);
            for (size_t k2 = 0; k2 < sib.size(); ++k2) {
                if (sib[k2] == v) continue;
                const std::uint16_t w =
                    pg_->intra_pair(g.region, g.slot, static_cast<int>(k2));
                if (w == PortalGraph::kUnreach) continue;
                relax(gd, pq, sib[k2], top.first + w);
            }
        }
        return gd;
    }

    template <typename PQ>
    static void relax(GoalData& gd, PQ& pq, std::int32_t node,
                      std::int32_t cand) {
        if (node < 0) return;
        if (cand < gd.node_dist[static_cast<size_t>(node)]) {
            gd.node_dist[static_cast<size_t>(node)] = cand;
            pq.push({cand, node});
        }
    }

    const Grid* grid_ = nullptr;
    const PortalGraph* pg_ = nullptr;
    const std::vector<std::int32_t>* price_ = nullptr;
    std::unordered_map<Cell, GoalData> cache_;
    std::vector<std::uint32_t> build_us_;  // this cycle, telemetry only
    std::size_t builds_ = 0;
};

}  // namespace rovnou
