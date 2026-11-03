#pragma once
// Coarse-region congestion price (the large-open fast-field method: full-map
// per-goal Dijkstra dies at 70k+ cells; this prices congestion on a small TILE
// region graph instead -- O(unique goal-regions x regions) not O(goals x cells)).
//
// The map is partitioned into square tiles (regions). Each plan call, fleet
// occupancy and DIRECTED region-edge flow are folded into EWMAs. A region is
// priced by its occupancy density; a directed region edge is priced by the
// REVERSE flow across it (contra-flow is what kills open-map throughput). A
// backward region-Dijkstra from the goal's region then yields a coarse
// congestion POTENTIAL per region, added (x lambda) to the fine base distance
// so whole routes steer around congested regions / contra-flow boundaries while
// the base heuristic keeps the intra-tile gradient.
//
// Deterministic, stdlib-only. Potentials are cached per goal-region and cleared
// on begin_cycle (per rebuild).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"

namespace rovnou {

class RegionPrice {
  public:
    static constexpr float kUnreach = 1e18F;

    void build(const Grid& grid, int tile_size) {
        grid_ = &grid;
        tile_ = std::max(1, tile_size);
        rcols_ = (grid.cols + tile_ - 1) / tile_;
        rrows_ = (grid.rows + tile_ - 1) / tile_;
        regions_ = rcols_ * rrows_;
        occ_.assign(static_cast<size_t>(regions_), 0.0F);
        // directed edges: for region r, 4 neighbour directions E,S,W,N; flow_
        // is the observed crossing count EWMA in that direction.
        flow_.assign(static_cast<size_t>(regions_) * 4, 0.0F);
        walkable_.assign(static_cast<size_t>(regions_), 0);
        edge_.assign(static_cast<size_t>(regions_) * 4, 0);
        pot_cache_.clear();

        // The region graph must mirror REAL grid connectivity: two tiles are
        // adjacent only if some walkable cell pair actually crosses their
        // boundary. Walking tile neighbours with a mere bounds check prices
        // routes through solid walls, and leaves all-wall tiles looking like
        // zero-occupancy highways.
        Cell nb[4];
        for (Cell u = 0; u < grid.cells(); ++u) {
            if (!grid.walkable(u)) continue;
            const int ru = region_of(u);
            ++walkable_[static_cast<size_t>(ru)];
            const int count = grid.neighbors(u, nb);
            for (int k = 0; k < count; ++k) {
                const int rv = region_of(nb[k]);
                if (rv == ru) continue;
                const int d = region_dir(ru, rv);
                if (d >= 0)
                    edge_[(static_cast<size_t>(ru) << 2) |
                          static_cast<size_t>(d)] = 1;
            }
        }
    }

    int region_count() const { return regions_; }
    int tile_size() const { return tile_; }

    // Does a walkable edge actually cross from `region` in direction `dir`?
    bool region_edge(int region, int dir) const {
        if (region < 0 || region >= regions_ || dir < 0 || dir > 3) return false;
        return edge_[(static_cast<size_t>(region) << 2) |
                     static_cast<size_t>(dir)] != 0;
    }

    int region_walkable(int region) const {
        if (region < 0 || region >= regions_) return 0;
        return walkable_[static_cast<size_t>(region)];
    }

    // Occupancy DENSITY (agents per walkable cell) of a region, in [0, ~1].
    // Pricing on density rather than head-count makes lambda's scale
    // map-independent and correctly treats a cramped tile as more congested.
    float region_density(int region) const {
        if (region < 0 || region >= regions_) return 0.0F;
        const int w = walkable_[static_cast<size_t>(region)];
        if (w <= 0) return 0.0F;
        return occ_[static_cast<size_t>(region)] / static_cast<float>(w);
    }

    // Unpriced region-hop distance from `from`'s region to `goal`'s region over
    // the real connectivity graph; -1 if disconnected. Test/telemetry only.
    int region_hops(Cell from, Cell goal) {
        const int rg = region_of(goal), rf = region_of(from);
        if (rg < 0 || rf < 0) return -1;
        const std::vector<float> d = dijkstra(rg, 0.0F, 0.0F);
        const float v = d[static_cast<size_t>(rf)];
        return v >= kUnreach ? -1 : static_cast<int>(v + 0.5F);
    }

    int region_of(Cell cell) const {
        if (grid_ == nullptr || cell < 0) return -1;
        const int r = cell / grid_->cols, c = cell % grid_->cols;
        return (r / tile_) * rcols_ + (c / tile_);
    }

    // Fold this call's fleet into the region occupancy + directed-flow EWMAs.
    void observe(const std::vector<Cell>& prev, const std::vector<Cell>& cur,
                 const std::vector<char>& active, float alpha) {
        std::vector<float> occ_now(static_cast<size_t>(regions_), 0.0F);
        std::vector<float> flow_now(static_cast<size_t>(regions_) * 4, 0.0F);
        for (size_t a = 0; a < cur.size(); ++a) {
            if (!active[a]) continue;
            const int rc = region_of(cur[a]);
            if (rc < 0) continue;
            occ_now[static_cast<size_t>(rc)] += 1.0F;
            if (a < prev.size()) {
                const int rp = region_of(prev[a]);
                if (rp >= 0 && rp != rc) {
                    const int d = region_dir(rp, rc);
                    if (d >= 0)
                        flow_now[(static_cast<size_t>(rp) << 2) |
                                 static_cast<size_t>(d)] += 1.0F;
                }
            }
        }
        for (int r = 0; r < regions_; ++r)
            occ_[static_cast<size_t>(r)] =
                alpha * occ_now[static_cast<size_t>(r)] +
                (1.0F - alpha) * occ_[static_cast<size_t>(r)];
        for (size_t e = 0; e < flow_.size(); ++e)
            flow_[e] = alpha * flow_now[e] + (1.0F - alpha) * flow_[e];
    }

    void begin_cycle() { pot_cache_.clear(); }

    // Lightweight telemetry snapshot of the current EWMA state.
    struct Stats {
        int regions = 0;         // total tiles
        int live_regions = 0;    // tiles holding at least one walkable cell
        int hot_regions = 0;     // tiles with occupancy density >= 0.5
        float max_occ = 0.0F;    // busiest tile occupancy EWMA (head count)
        float max_density = 0.0F;  // busiest tile occupancy DENSITY
        float total_flow = 0.0F;
    };
    Stats stats() const {
        Stats s;
        s.regions = regions_;
        for (int r = 0; r < regions_; ++r) {
            if (walkable_[static_cast<size_t>(r)] == 0) continue;
            ++s.live_regions;
            s.max_occ = std::max(s.max_occ, occ_[static_cast<size_t>(r)]);
            const float d = region_density(r);
            s.max_density = std::max(s.max_density, d);
            if (d >= 0.5F) ++s.hot_regions;
        }
        for (float f : flow_) s.total_flow += f;
        return s;
    }

    // Coarse congestion EXCESS of `cell` toward `goal`: (priced - unpriced)
    // region-graph distance, i.e. the extra region cost incurred by congestion
    // on the best route. Zero on an uncongested map (so it never perturbs a
    // clean route -- it only bends routes AROUND congestion). Cached per
    // goal-region.
    float potential(Cell cell, Cell goal, float lambda_region,
                    float lambda_contra) {
        const int rg = region_of(goal);
        const int rc = region_of(cell);
        if (rg < 0 || rc < 0) return 0.0F;
        const std::vector<float>& field =
            field_for(rg, lambda_region, lambda_contra);
        return field[static_cast<size_t>(rc)];
    }

  private:
    // Region-dir: 0=E(+1),1=S(+rcols),2=W(-1),3=N(-rcols) between adjacent tiles.
    int region_dir(int from, int to) const {
        const int d = to - from;
        if (d == 1 && (from % rcols_) + 1 == (to % rcols_)) return 0;
        if (d == rcols_) return 1;
        if (d == -1 && (from % rcols_) - 1 == (to % rcols_)) return 2;
        if (d == -rcols_) return 3;
        return -1;
    }

    // Congestion EXCESS field from the goal region: priced minus unpriced
    // region distance. The priced distance uses edge cost 1 + lr*occ + lc*rev;
    // the unpriced uses cost 1 (pure region hops). Their difference is the extra
    // region cost forced by congestion on the cheapest route -- zero on a clean
    // map, positive (and larger the deeper a cell sits behind congestion) when
    // the best route must cross congested / contra-flow regions. Cached per
    // goal-region (lr/lc are fixed per episode).
    const std::vector<float>& field_for(int goal_region, float lr, float lc) {
        auto it = pot_cache_.find(goal_region);
        if (it != pot_cache_.end()) return it->second;
        const std::vector<float> priced = dijkstra(goal_region, lr, lc);
        const std::vector<float> unpriced = dijkstra(goal_region, 0.0F, 0.0F);
        std::vector<float> excess(static_cast<size_t>(regions_), 0.0F);
        for (int r = 0; r < regions_; ++r) {
            const size_t i = static_cast<size_t>(r);
            excess[i] = (priced[i] >= kUnreach || unpriced[i] >= kUnreach)
                            ? 0.0F
                            : std::max(0.0F, priced[i] - unpriced[i]);
        }
        return pot_cache_.emplace(goal_region, std::move(excess)).first->second;
    }

    // Backward Dijkstra from the goal region over the region grid.
    // edge cost(u->v) = 1 + lr*occ[v] + lc*reverse_flow, where reverse_flow
    // crossing u->v is the observed flow v->u (contra-flow).
    std::vector<float> dijkstra(int goal_region, float lr, float lc) const {
        std::vector<float> dist(static_cast<size_t>(regions_), kUnreach);
        if (goal_region < 0 || goal_region >= regions_ ||
            walkable_[static_cast<size_t>(goal_region)] == 0) {
            return dist;
        }
        using QN = std::pair<float, int>;
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        dist[static_cast<size_t>(goal_region)] = 0.0F;
        pq.push({0.0F, goal_region});
        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const int v = top.second;
            if (top.first > dist[static_cast<size_t>(v)]) continue;
            const int vr = v / rcols_, vc = v % rcols_;
            for (int dir = 0; dir < 4; ++dir) {
                int ur = vr, uc = vc;  // predecessor u such that edge u->v used
                if (dir == 0) uc = vc - 1;        // v is east of u  -> u->v is E
                else if (dir == 1) ur = vr - 1;   // v south of u    -> S
                else if (dir == 2) uc = vc + 1;   // v west of u     -> W
                else ur = vr + 1;                 // v north of u    -> N
                if (ur < 0 || ur >= rrows_ || uc < 0 || uc >= rcols_) continue;
                const int u = ur * rcols_ + uc;
                // The forward edge u->v must actually exist on the grid (some
                // walkable cell pair crosses that tile boundary).
                if (!region_edge(u, dir)) continue;
                // reverse flow across u->v = observed flow v->u = flow_[v][opp].
                const float rev =
                    flow_[(static_cast<size_t>(v) << 2) |
                          static_cast<size_t>((dir + 2) & 3)];
                const float w = 1.0F + lr * region_density(v) + lc * rev;
                const float cand = top.first + w;
                if (cand < dist[static_cast<size_t>(u)]) {
                    dist[static_cast<size_t>(u)] = cand;
                    pq.push({cand, u});
                }
            }
        }
        return dist;
    }

    const Grid* grid_ = nullptr;
    int tile_ = 16, rcols_ = 0, rrows_ = 0, regions_ = 0;
    std::vector<float> occ_;   // per region occupancy EWMA (head count)
    std::vector<float> flow_;  // per region x 4 dir crossing EWMA
    std::vector<int> walkable_;  // per region walkable cell count
    std::vector<char> edge_;     // per region x 4 dir: real grid edge exists?
    std::unordered_map<int, std::vector<float>> pot_cache_;  // goal-region -> field
};

}  // namespace rovnou
