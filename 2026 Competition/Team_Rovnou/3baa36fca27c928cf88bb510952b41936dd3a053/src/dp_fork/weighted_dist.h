#pragma once
// ============================================================================
// src/dp_fork/weighted_dist.h -- CELL-level weighted cost-to-go with a ROTATION
// correction. The shortest distance (in map_weights units) from every cell to a
// goal cell -- where moving from cell u in direction d costs MapWeights::move(
// u,d) -- PLUS the turns an agent at (loc,ori) must make to face the outgoing
// direction of that shortest path. Served as a CostToGo it bakes the static
// congestion field into BOTH the PIBT init and the LNS sum-of-loss objective
// (winner_lns uses the CostToGo everywhere) -- RAPID/SYSU's weighted heuristic,
// with NO runtime frank_wolfe.
//
// Why cell-level + rotation, not full (loc,ori): a (loc,ori) Dijkstra table is
// cells*4 ints, so the cache cannot hold all active goals and thrashes (measured
// 17.8ms x 2500 goals = budget blown). A cell table is cells ints, so the cache
// holds every active goal and each is computed ONCE per task (the default
// planner's amortisation: goals persist until reached). Dropping orientation
// from the COST lost ~half the throughput (warehouse: 150 vs 338), so we add it
// back cheaply: `exit[cell]` is the outgoing direction of the shortest weighted
// path, and the cost-to-go charges the agent for rotating from `ori` to it
// (0/1/2 turns). Header-only, std-only.
// ============================================================================

#include <cstdint>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

#include "lacam_grid.h"
#include "map_weights.h"

namespace DPFork {
namespace Lacam {

class WeightedDist {
   public:
    WeightedDist(const Grid& grid, MapWeights w)
        : grid_(grid), w_(std::move(w)) {}

    // Weighted cost-to-go from (loc,ori) to goal_loc, or -1 if unreachable: the
    // cell weighted distance plus the turns to face the path's outgoing dir.
    // Cell-level (orientation-agnostic) weighted cost-to-go, or -1 if unreachable.
    // MEASURED: adding a rotation-to-exit term made warehouse throughput WORSE
    // (p5 638->473, p15 646->541), so the cost is the pure cell weighted distance.
    // exit[] is retained for diagnostics / a future gated variant but not charged.
    int dist(int goal_loc, int loc, int /*ori*/) const {
        const Entry& e = table(goal_loc);
        const int v = e.dist[static_cast<std::size_t>(loc)];
        return v == kInf ? -1 : v;
    }

    // A CostToGo (goal,loc,ori)->int backed by this weighted table. Captures
    // `this`, which must outlive the returned functor.
    CostToGo cost_to_go() const {
        return [this](int goal_loc, int loc, int ori) -> int {
            return dist(goal_loc, loc, ori);
        };
    }

    const MapWeights& weights() const { return w_; }

   private:
    static constexpr int kInf = 1 << 29;

    // Minimum 90-degree turns to rotate heading `from` to heading `to` (0/1/2).
    static int rot_cost(int from, int to) {
        const int diff = (to - from) & 3;
        return diff == 3 ? 1 : diff;  // 0,1,2,1
    }

    struct Entry {
        std::vector<int> dist;          // weighted cell distance to goal
        std::vector<signed char> exit;  // outgoing dir of the shortest path (-1 @ goal/unreached)
        std::uint64_t stamp = 0;
    };

    const Entry& table(int goal_loc) const {
        auto it = cache_.find(goal_loc);
        if (it != cache_.end()) {
            it->second.stamp = ++tick_;
            return it->second;
        }
        if (cache_.size() >= kCacheCap) {  // LRU evict (deterministic stamps)
            auto victim = cache_.begin();
            for (auto jt = cache_.begin(); jt != cache_.end(); ++jt)
                if (jt->second.stamp < victim->second.stamp) victim = jt;
            cache_.erase(victim);
        }
        Entry e;
        compute(goal_loc, e);
        e.stamp = ++tick_;
        return cache_.emplace(goal_loc, std::move(e)).first->second;
    }

    // Backward cell Dijkstra from goal_loc. Predecessor of cell v in direction d
    // is u = behind(v,d) (u --FW(d)--> v), edge cost move(u,d); so when u is
    // relaxed via d, the OUTGOING direction of u's shortest path is d -> exit[u].
    void compute(int goal_loc, Entry& e) const {
        const int C = grid_.cells();
        e.dist.assign(static_cast<std::size_t>(C), kInf);
        e.exit.assign(static_cast<std::size_t>(C), -1);
        using QN = std::pair<int, int>;  // (dist, cell)
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        if (grid_.is_free(goal_loc)) {
            e.dist[static_cast<std::size_t>(goal_loc)] = 0;
            pq.push({0, goal_loc});
        }
        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const int dv = top.first, v = top.second;
            if (dv != e.dist[static_cast<std::size_t>(v)]) continue;  // stale
            for (int d = 0; d < 4; ++d) {
                const int u = grid_.behind_cell(v, d);  // u --FW(d)--> v
                if (u < 0) continue;
                const int nd = dv + w_.move(u, d);
                if (nd < e.dist[static_cast<std::size_t>(u)]) {
                    e.dist[static_cast<std::size_t>(u)] = nd;
                    e.exit[static_cast<std::size_t>(u)] = static_cast<signed char>(d);
                    pq.push({nd, u});
                }
            }
        }
    }

    // Hold all active goals (>= num agents) so each goal is computed ONCE per
    // task and reused until reached -- the default planner's amortisation.
    static constexpr std::size_t kCacheCap = 8192;

    const Grid& grid_;
    MapWeights w_;
    mutable std::unordered_map<int, Entry> cache_;
    mutable std::uint64_t tick_ = 0;
};

}  // namespace Lacam
}  // namespace DPFork
