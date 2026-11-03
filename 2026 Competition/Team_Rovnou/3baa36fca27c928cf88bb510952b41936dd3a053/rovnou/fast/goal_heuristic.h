#pragma once
// Per-goal backward-BFS distance field, lazily built and cached for the whole
// episode.
//
// WHY THIS EXISTS: PIBT's heuristic h(agent, cell) = distance(cell, goal) is
// evaluated ~5*N per agent per PIBT step and the live planner runs PIBT
// `min_plan_steps` times per plan call. The production oracle tier is
// on-demand BFS (exact_all_pairs=false), so oracle.dist() is a full grid BFS
// per call -- unusable inside that hot loop. This cache pays ONE BFS per
// distinct goal cell (task endpoints recur across the episode) and then serves
// h in O(1). It is independent of the oracle tier and of any preprocess
// artifact, so it works on every map the moment the grid is known.
//
// Determinism: BFS order is fixed by the grid's deterministic 4-neighbour
// order (E,S,W,N); no RNG, no wall-clock. The cache map is keyed by goal cell
// and only ever read by key, so its internal ordering is irrelevant.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <atomic>
#include <deque>
#include <functional>
#include <list>
#include <queue>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include "portal_heuristic.h"
#include <utility>
#include <vector>

#include "../core/deadline.h"
#include "../core/grid.h"
#include "../core/types.h"
#include "../mid/flow_field.h"
#include "../slow/region_price.h"
#include "../static/lane_field.h"

namespace rovnou {

class GoalHeuristic {
  public:
    // Sentinel for "no path" / wall / out-of-range. Chosen well below INT_MAX
    // so it can be added to small rotation penalties without overflow and still
    // compares as "very far" inside PIBT's int heuristic.
    static constexpr std::int32_t kUnreach = 1 << 29;

    // With a LaneField, distance is the min LANE-WEIGHTED cost to the goal
    // (against-corridor edges cost `against` instead of 1), so the whole route
    // -- not just one step -- prefers lane-compliant edges. Without one (or an
    // empty field), it is plain BFS hop distance (byte-identical to before).
    explicit GoalHeuristic(const Grid& grid, const LaneField* lane = nullptr)
        : grid_(&grid), lane_(lane) {}

    // Congestion mode (mechanism-2 stage 2): for the current plan cycle, add a
    // per-edge op_flow cost from `flow` (lambda per counter-flow agent) to the
    // distance field, so the WHOLE route -- computed by Dijkstra -- steers
    // around head-on congestion (agents REROUTE, not stall). The congestion
    // field is per-cycle, so its cache is separate and cleared here; the static
    // lane cache is untouched and still serves the flow-building base distance.
    // `rebuild` clears the per-cycle congestion cache (recompute all goals).
    // When false, the cache is KEPT so only goals not seen since the last
    // rebuild pay a Dijkstra -- this amortises the congestion field across
    // several plan cycles so it stays in budget on large maps (congestion
    // changes slowly). `flow` should be a persistent field the caller keeps
    // stable between rebuilds.
    void begin_cycle(const FlowField* flow, int lambda, bool rebuild = true) {
        flow_ = flow;
        flow_lambda_ = lambda;
        if (rebuild) {
            cong_.clear();
            cong_oriented_.clear();
        }
    }
    void end_cycle() {
        flow_ = nullptr;
        flow_lambda_ = 0;
    }

    // Coarse-region congestion price (large-open fast-field): adds lambda_region
    // * region_potential to the CACHED base distance. Cheap per cycle (region
    // graph), so it avoids the full-field per-goal Dijkstra that times out on
    // large maps. Set once the RegionPrice has been observed/begin_cycle'd.
    void set_region_price(RegionPrice* rp, float lambda_region,
                          float lambda_contra) {
        region_price_ = rp;
        rp_lambda_region_ = lambda_region;
        rp_lambda_contra_ = lambda_contra;
    }
    void clear_region_price() { region_price_ = nullptr; }

    // Hierarchical PORTAL backend (fast/portal_heuristic.h). When set AND no
    // fine-field mode is active (no lane weights, no per-cycle congestion field,
    // no region price), `distance()` is served by the portal graph: an exact
    // distance in a real graph, so it strictly descends (pricing reroutes, never
    // brakes) and a goal costs O(portals) instead of a full-map field. nullptr
    // (the default) takes the incumbent path => byte-identical.
    void set_portal_backend(PortalHeuristic* portal) { portal_ = portal; }
    bool portal_active() const {
        return portal_ != nullptr && !congestion_on() && region_price_ == nullptr &&
               !(lane_ != nullptr && lane_->ready());
    }

    // Cache accounting + LRU byte budget. One cached field costs
    // grid.cells() * 4 B (3.73 MiB on orz900d), and one is materialised per
    // DISTINCT goal for the whole episode -- 5571 goals after 800 orz ticks is
    // ~20 GB, which OOM-kills the run well before eval's 5000 ticks. A budget of
    // 0 means unlimited (the historical behaviour). Eviction only ever costs a
    // recompute: a bounded cache reports exactly the distances an unbounded one
    // would.
    struct CacheStats {
        std::size_t entries = 0;
        std::size_t bytes = 0;
        std::size_t hit = 0;
        std::size_t miss = 0;
        std::size_t evict = 0;
    };

    struct PrewarmStats {
        int requested = 0;
        int unique = 0;
        int cached = 0;
        int built = 0;
        int degraded = 0;  // priced builds refused by the field budget (X-1b)
        int threads = 1;
    };

    // X-1b: charge every distance-field build to the plan call's work meter,
    // and REFUSE a per-cycle congestion build once the field budget is gone --
    // the goal is then served by its unpriced (lane/BFS) field, so the fleet
    // routes exactly as a lanes-only arm would instead of not routing at all.
    // Persistent base fields are charged but never refused: they are built once
    // per goal for the whole episode, and without one a goal is kUnreach.
    // nullptr (the default, and every deadline-off run) is zero overhead.
    void set_work_meter(WorkMeter* meter) {
        meter_ = meter;
        degraded_.clear();  // one plan call, one degrade set
    }
    void clear_work_meter() { meter_ = nullptr; }

    void set_cache_budget_bytes(std::size_t bytes) {
        budget_ = bytes;
        enforce_budget(base_);
        enforce_budget(cong_);
        enforce_budget(base_oriented_);
        enforce_budget(cong_oriented_);
    }

    CacheStats cache_stats() const {
        CacheStats s;
        s.entries = base_.map.size() + cong_.map.size() +
                    base_oriented_.map.size() + cong_oriented_.map.size();
        s.bytes = base_.bytes + cong_.bytes + base_oriented_.bytes +
                  cong_oriented_.bytes;
        s.hit = base_.hit + cong_.hit + base_oriented_.hit +
                cong_oriented_.hit;
        s.miss = base_.miss + cong_.miss + base_oriented_.miss +
                 cong_oriented_.miss;
        s.evict = base_.evict + cong_.evict + base_oriented_.evict +
                  cong_oriented_.evict;
        return s;
    }

    // Distance from `cell` to `goal` on the walkable 4-grid (edges undirected,
    // so a BFS rooted at the goal yields cell->goal distances). kUnreach if the
    // cell is out of range, a wall, or disconnected from the goal.
    // True (unpriced) distance. This is the PROGRESS measure: it is what says
    // whether a candidate cell is actually closer to the goal. Diagnostics
    // compare it against distance() to see whether the congestion price is
    // rerouting agents or merely braking them.
    // Reads the persistent base cache directly. Going through field_for() here
    // returned the CONGESTION field whenever a flow cycle was open, i.e. the
    // "unpriced" probe was priced -- harmless while only the region-price
    // diagnostic called it, wrong the moment anything else does.
    std::int32_t distance_base(Cell cell, Cell goal) {
        if (cell < 0 || cell >= grid_->cells()) return kUnreach;
        const std::vector<std::int32_t>& f = base_field_for(goal);
        if (f.empty()) return kUnreach;
        return f[static_cast<size_t>(cell)];
    }

    bool region_price_active() const { return region_price_ != nullptr; }

    // Orientation-true action distance from (cell, orientation) to `goal`.
    // The state graph is (cell,ori): quarter-turns and forwards both cost one
    // action. Static lane weights and per-cycle flow prices remain edge costs.
    std::int32_t distance_oriented(Cell cell, int orientation, Cell goal) {
        if (cell < 0 || cell >= grid_->cells()) return kUnreach;
        const std::vector<std::int32_t>& f = oriented_field_for(goal);
        if (f.empty()) return kUnreach;
        return f[static_cast<size_t>(oriented_index(cell, orientation))];
    }

    // Can distance_oriented() answer for `goal` without blowing the budget?
    //
    // The oriented field has four states per cell, so it costs four times a
    // plain one to build -- enough on a 70k-cell map to spend the whole plan
    // call in the field phase and never land a plan (warehouse: 5 tasks against
    // 473, with a perfectly healthy fleet). When the budget is gone the goal is
    // refused, and its agents route on the legacy cell-distance score instead.
    // Refusals are stable within a call because the meter only grows, and a
    // goal already materialised is never refused.
    //
    // Call this once per agent, in id order, before scoring: it MATERIALISES
    // the field, so the decision must not depend on candidate evaluation order.
    bool oriented_available(Cell goal) {
        if (goal < 0 || goal >= grid_->cells() || !grid_->walkable(goal)) {
            return false;
        }
        if (base_oriented_.map.find(goal) != base_oriented_.map.end()) {
            return true;
        }
        if (meter_ != nullptr && meter_->field_exhausted()) {
            note_degraded_goal(goal);
            return false;
        }
        return !oriented_field_for_base(goal).empty();
    }

    std::int32_t distance_oriented_base(Cell cell, int orientation, Cell goal) {
        if (cell < 0 || cell >= grid_->cells()) return kUnreach;
        const std::vector<std::int32_t>& f = oriented_field_for_base(goal);
        if (f.empty()) return kUnreach;
        return f[static_cast<size_t>(oriented_index(cell, orientation))];
    }

    std::int32_t step_cost(Cell u, Cell v) const {
        const int dir = dir_between(u, v);
        if (dir < 0) return kUnreach;
        return edge_weight(u, v, dir, congestion_on());
    }

    std::int32_t step_cost_base(Cell u, Cell v) const {
        const int dir = dir_between(u, v);
        if (dir < 0) return kUnreach;
        return edge_weight(u, v, dir, false);
    }

    std::int32_t distance(Cell cell, Cell goal) {
        if (cell < 0 || cell >= grid_->cells()) return kUnreach;
        // Hierarchical portal backend: an exact distance in a REAL graph, so it
        // strictly descends. Serving it here means no full-map field is ever
        // materialised for this goal (the 3.73 MiB/goal orz OOM).
        if (portal_active()) {
            const std::int32_t pd = portal_->distance(cell, goal);
            return pd >= PortalHeuristic::kUnreach ? kUnreach : pd;
        }
        const std::vector<std::int32_t>& f = field_for(goal);
        if (f.empty()) return kUnreach;  // invalid goal: no field is allocated
        std::int32_t d = f[static_cast<size_t>(cell)];
        if (region_price_ != nullptr && d < kUnreach) {
            // `potential` returns the congestion EXCESS already scaled by the
            // lambdas (priced-minus-unpriced region distance), so it is added
            // directly to the fine base distance.
            d += static_cast<std::int32_t>(
                region_price_->potential(cell, goal, rp_lambda_region_,
                                         rp_lambda_contra_) +
                0.5F);
        }
        return d;
    }

    // Whole distance field for a goal (size == grid.cells(), or empty when the
    // goal is invalid). NOTE: the returned pointer is invalidated by a later
    // distance()/field() call that evicts this goal -- do not hold it across
    // one. There are no production callers; it exists for tests and sweeps.
    const std::int32_t* field(Cell goal) { return field_for(goal).data(); }

    // Distinct goals materialised so far (telemetry / test observability).
    std::size_t cached_goals() const { return base_.map.size(); }
    // ...and oriented ones, which `cached_goals` cannot see: an ORI_H run
    // reported goals=0 for its whole life while holding 2.6 GB of fields.
    std::size_t cached_oriented_goals() const {
        return base_oriented_.map.size();
    }

    bool congestion_active() const { return congestion_on(); }

    PrewarmStats prewarm_targets(const std::vector<Cell>& targets,
                                 const std::vector<char>& active,
                                 int threads, bool oriented);

  private:
    bool congestion_on() const { return flow_ != nullptr && flow_lambda_ > 0; }

    // An LRU-ordered set of distance fields with byte accounting. `lru` holds
    // goals most-recently-used first; each map entry points at its own node.
    struct FieldCache {
        struct Entry {
            std::vector<std::int32_t> field;
            std::list<Cell>::iterator lru;
        };
        std::unordered_map<Cell, Entry> map;
        std::list<Cell> lru;
        std::size_t bytes = 0, hit = 0, miss = 0, evict = 0;

        void clear() {
            map.clear();
            lru.clear();
            bytes = 0;
        }
    };

    static std::size_t field_bytes(const std::vector<std::int32_t>& f) {
        return f.size() * sizeof(std::int32_t);
    }

    // Evict least-recently-used fields until the budget holds. Never evicts the
    // last entry: the caller is holding a reference to the field it just asked
    // for, and a single oversized field must still be answerable.
    void enforce_budget(FieldCache& c) {
        while (budget_ > 0 && c.bytes > budget_ && c.map.size() > 1) {
            const Cell victim = c.lru.back();
            auto it = c.map.find(victim);
            c.bytes -= field_bytes(it->second.field);
            c.map.erase(it);
            c.lru.pop_back();
            ++c.evict;
        }
    }

    // Static per-build cost in meter units: the number of states the build
    // relaxes. Deterministic and thread-independent (see WorkMeter).
    std::int64_t field_cost_units(bool oriented) const {
        if (walkable_ < 0) walkable_ = grid_->walkable_count();
        return static_cast<std::int64_t>(walkable_) * (oriented ? 4 : 1);
    }

    // A per-cycle congestion build is refused once the meter is dry. Base
    // builds are charged but always proceed.
    bool refuse_congestion_build() {
        return meter_ != nullptr && meter_->field_exhausted();
    }

    // `degraded_goals` must count GOALS, not queries. PIBT asks for h roughly
    // 5N times per step, so charging every refused lookup reported 45,118
    // degradations against a fleet holding 2,500 distinct goals -- a counter
    // that cannot be compared to anything.
    void note_degraded_goal(Cell goal) {
        if (degraded_.insert(goal).second) meter_->note_degraded_goal();
    }

    std::vector<std::int32_t>& insert_field(FieldCache& c, Cell goal,
                                            std::vector<std::int32_t> built) {
        const std::size_t added = field_bytes(built);
        c.lru.push_front(goal);
        auto ins = c.map.emplace(goal, FieldCache::Entry{std::move(built),
                                                         c.lru.begin()});
        c.bytes += added;
        // Safe: the just-inserted goal is at the LRU front, and unordered_map
        // erase of other keys never invalidates references to survivors.
        enforce_budget(c);
        return ins.first->second.field;
    }

    const std::vector<std::int32_t>& base_field_for(Cell goal) {
        auto it = base_.map.find(goal);
        if (it != base_.map.end()) {
            ++base_.hit;
            base_.lru.splice(base_.lru.begin(), base_.lru, it->second.lru);
            return it->second.field;
        }
        ++base_.miss;
        if (meter_ != nullptr) meter_->charge_field_build(field_cost_units(false));
        return insert_field(base_, goal, build_base(goal));
    }

    const std::vector<std::int32_t>& field_for(Cell goal) {
        // Congestion fields are per-cycle -> separate, cleared each begin_cycle.
        if (!congestion_on()) return base_field_for(goal);
        auto it = cong_.map.find(goal);
        if (it != cong_.map.end()) {
            ++cong_.hit;
            cong_.lru.splice(cong_.lru.begin(), cong_.lru, it->second.lru);
            return it->second.field;
        }
        if (refuse_congestion_build()) {
            note_degraded_goal(goal);
            return base_field_for(goal);  // lanes-only degradation
        }
        ++cong_.miss;
        if (meter_ != nullptr) meter_->charge_field_build(field_cost_units(false));
        return insert_field(cong_, goal, build(goal));
    }

    const std::vector<std::int32_t>& oriented_field_for(Cell goal) {
        if (!congestion_on()) return oriented_field_for_base(goal);
        auto it = cong_oriented_.map.find(goal);
        if (it != cong_oriented_.map.end()) {
            ++cong_oriented_.hit;
            cong_oriented_.lru.splice(cong_oriented_.lru.begin(),
                                      cong_oriented_.lru, it->second.lru);
            return it->second.field;
        }
        if (refuse_congestion_build()) {
            note_degraded_goal(goal);
            return oriented_field_for_base(goal);
        }
        ++cong_oriented_.miss;
        if (meter_ != nullptr) meter_->charge_field_build(field_cost_units(true));
        return insert_field(cong_oriented_, goal, build_oriented(goal, true));
    }

    const std::vector<std::int32_t>& oriented_field_for_base(Cell goal) {
        auto it = base_oriented_.map.find(goal);
        if (it != base_oriented_.map.end()) {
            ++base_oriented_.hit;
            base_oriented_.lru.splice(base_oriented_.lru.begin(),
                                      base_oriented_.lru, it->second.lru);
            return it->second.field;
        }
        ++base_oriented_.miss;
        if (meter_ != nullptr) meter_->charge_field_build(field_cost_units(true));
        return insert_field(base_oriented_, goal, build_oriented(goal, false));
    }

    // An invalid goal (out of range or a wall) gets NO field: it used to burn a
    // full grid.cells() allocation just to answer kUnreach.
    std::vector<std::int32_t> build(Cell goal) const {
        return build_field(goal, congestion_on());
    }

    // The persistent, unpriced field: lane weights only. Identical to build()
    // outside a flow cycle, and it is what a degraded goal falls back to.
    std::vector<std::int32_t> build_base(Cell goal) const {
        return build_field(goal, false);
    }

    std::vector<std::int32_t> build_field(Cell goal, bool use_congestion) const {
        if (goal < 0 || goal >= grid_->cells() || !grid_->walkable(goal)) {
            return {};
        }
        if (use_congestion || (lane_ != nullptr && lane_->ready())) {
            return build_dijkstra(goal, use_congestion);
        }
        return build_bfs(goal);
    }

    std::vector<std::int32_t> build_bfs(Cell goal) const {
        std::vector<std::int32_t> dist(static_cast<size_t>(grid_->cells()),
                                       kUnreach);
        std::deque<Cell> queue;
        dist[static_cast<size_t>(goal)] = 0;
        queue.push_back(goal);
        Cell nb[4];
        while (!queue.empty()) {
            const Cell u = queue.front();
            queue.pop_front();
            const std::int32_t du = dist[static_cast<size_t>(u)];
            const int count = grid_->neighbors(u, nb);
            for (int k = 0; k < count; ++k) {
                if (dist[static_cast<size_t>(nb[k])] == kUnreach) {
                    dist[static_cast<size_t>(nb[k])] = du + 1;
                    queue.push_back(nb[k]);
                }
            }
        }
        return dist;
    }

    // Backward Dijkstra: dist[u] = min lane-weighted cost from u to the goal,
    // where moving u->v costs lane_->weight(u, dir(u->v)). Deterministic PQ
    // ordering by (cost, cell).
    std::vector<std::int32_t> build_dijkstra(Cell goal,
                                             bool use_congestion) const {
        std::vector<std::int32_t> dist(static_cast<size_t>(grid_->cells()),
                                       kUnreach);
        using QN = std::pair<std::int32_t, Cell>;
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        dist[static_cast<size_t>(goal)] = 0;
        pq.push({0, goal});
        Cell nb[4];
        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const Cell v = top.second;
            if (top.first > dist[static_cast<size_t>(v)]) continue;  // stale
            const int count = grid_->neighbors(v, nb);
            for (int k = 0; k < count; ++k) {
                const Cell u = nb[k];  // edge u->v is used on a forward path
                const int dir = dir_between(u, v);
                // op_flow congestion: traversing u->v costs extra if `v` holds
                // agents heading back the other way (head-on), so Dijkstra
                // routes the whole path around congested corridors.
                const int w = edge_weight(u, v, dir, use_congestion);
                const std::int32_t cand = top.first + w;
                if (cand < dist[static_cast<size_t>(u)]) {
                    dist[static_cast<size_t>(u)] = cand;
                    pq.push({cand, u});
                }
            }
        }
        return dist;
    }

    using OriQueue = std::priority_queue<std::pair<std::int32_t, int>,
                                         std::vector<std::pair<std::int32_t, int>>,
                                         std::greater<std::pair<std::int32_t, int>>>;

    std::vector<std::int32_t> build_oriented(Cell goal,
                                             bool use_congestion) const {
        if (goal < 0 || goal >= grid_->cells() || !grid_->walkable(goal)) {
            return {};
        }
        std::vector<std::int32_t> dist(
            static_cast<size_t>(grid_->cells()) * 4U, kUnreach);
        OriQueue pq;
        for (int ori = 0; ori < 4; ++ori) {
            const int idx = oriented_index(goal, ori);
            dist[static_cast<size_t>(idx)] = 0;
            pq.push({0, idx});
        }
        while (!pq.empty()) {
            const auto top = pq.top();
            pq.pop();
            const std::int32_t dcur = top.first;
            const int state = top.second;
            if (dcur > dist[static_cast<size_t>(state)]) continue;
            const Cell cell = static_cast<Cell>(state / 4);
            const int ori = state % 4;

            relax_oriented(cell, (ori + 3) % 4, dcur + 1, dist, pq);
            relax_oriented(cell, (ori + 1) % 4, dcur + 1, dist, pq);

            const Cell prev = predecessor_for_forward(cell, ori);
            if (prev == kNoCell || !grid_->walkable(prev)) continue;
            const int w = edge_weight(prev, cell, ori, use_congestion);
            relax_oriented(prev, ori, dcur + w, dist, pq);
        }
        return dist;
    }

    void relax_oriented(Cell cell, int ori, std::int32_t cand,
                        std::vector<std::int32_t>& dist,
                        OriQueue& pq) const {
        const int idx = oriented_index(cell, ori);
        if (cand < dist[static_cast<size_t>(idx)]) {
            dist[static_cast<size_t>(idx)] = cand;
            pq.push({cand, idx});
        }
    }

    Cell predecessor_for_forward(Cell cell, int dir) const {
        const int r = cell / grid_->cols;
        const int c = cell % grid_->cols;
        if (dir == 0) return c > 0 ? cell - 1 : kNoCell;
        if (dir == 1) return r > 0 ? cell - grid_->cols : kNoCell;
        if (dir == 2) return c + 1 < grid_->cols ? cell + 1 : kNoCell;
        if (dir == 3) return r + 1 < grid_->rows ? cell + grid_->cols
                                                  : kNoCell;
        return kNoCell;
    }

    int edge_weight(Cell u, Cell v, int dir, bool use_congestion) const {
        int w = (lane_ != nullptr && dir >= 0) ? lane_->weight(u, dir)
                                               : LaneField::kOk;
        if (use_congestion && flow_ != nullptr && flow_lambda_ > 0 &&
            dir >= 0) {
            w += flow_lambda_ * flow_->counter(v, dir);
        }
        return w;
    }

    static int norm_ori(int orientation) {
        return ((orientation % 4) + 4) % 4;
    }

    static int oriented_index(Cell cell, int ori) {
        return static_cast<int>(cell) * 4 + norm_ori(ori);
    }

    // Direction of the step from u to its 4-neighbour v (0=E,1=S,2=W,3=N), via
    // row/col deltas so a 1-column grid never aliases vertical as E/W.
    int dir_between(Cell u, Cell v) const {
        const int cols = grid_->cols;
        const int dr = v / cols - u / cols;
        const int dc = v % cols - u % cols;
        if (dr == 0 && dc == 1) return 0;
        if (dr == 1 && dc == 0) return 1;
        if (dr == 0 && dc == -1) return 2;
        if (dr == -1 && dc == 0) return 3;
        return -1;
    }

    const Grid* grid_;
    const LaneField* lane_ = nullptr;
    PortalHeuristic* portal_ = nullptr;
    const FlowField* flow_ = nullptr;  // per-cycle congestion (begin_cycle)
    int flow_lambda_ = 0;
    RegionPrice* region_price_ = nullptr;  // coarse-region price (set_region_price)
    float rp_lambda_region_ = 0.0F;
    float rp_lambda_contra_ = 0.0F;
    FieldCache base_;  // lane/BFS distance fields (persistent across the episode)
    FieldCache cong_;  // congestion-priced fields (per flow cycle)
    FieldCache base_oriented_;  // O-1a h(cell,ori) fields
    FieldCache cong_oriented_;  // O-1a fields with per-cycle flow pricing
    std::size_t budget_ = 0;  // bytes; 0 == unlimited
    WorkMeter* meter_ = nullptr;   // X-1b plan-call field budget; null == off
    std::unordered_set<Cell> degraded_;  // goals refused THIS plan call
    mutable int walkable_ = -1;    // memoised grid_->walkable_count()
};

inline GoalHeuristic::PrewarmStats GoalHeuristic::prewarm_targets(
    const std::vector<Cell>& targets, const std::vector<char>& active,
    int threads, bool oriented) {
    PrewarmStats stats;
    stats.threads = std::max(1, std::min(32, threads));

    std::vector<Cell> unique;
    for (std::size_t i = 0; i < targets.size(); ++i) {
        if (!active.empty() &&
            (i >= active.size() || active[i] == static_cast<char>(0))) {
            continue;
        }
        ++stats.requested;
        const Cell goal = targets[i];
        if (goal < 0 || goal >= grid_->cells() || !grid_->walkable(goal)) {
            continue;
        }
        if (std::find(unique.begin(), unique.end(), goal) == unique.end()) {
            unique.push_back(goal);
        }
    }
    stats.unique = static_cast<int>(unique.size());

    FieldCache& cache =
        oriented ? (congestion_on() ? cong_oriented_ : base_oriented_)
                 : (congestion_on() ? cong_ : base_);

    const bool priced = congestion_on();
    std::vector<Cell> missing;
    for (Cell goal : unique) {
        auto it = cache.map.find(goal);
        if (it != cache.map.end()) {
            ++stats.cached;
            ++cache.hit;
            cache.lru.splice(cache.lru.begin(), cache.lru, it->second.lru);
            continue;
        }
        // X-1b: decide (and charge) BEFORE the fork, walking `unique` in its
        // deterministic order. Charging measured work after the join would make
        // the decision depend on thread-completion order. Priced fields degrade
        // to their unpriced twin; oriented fields degrade to the legacy score.
        // Only a plain base field is unrefusable -- nothing stands behind it.
        if ((priced || oriented) && meter_ != nullptr &&
            meter_->field_exhausted()) {
            note_degraded_goal(goal);
            ++stats.degraded;
            continue;  // the lazy path will serve it from the base field
        }
        if (meter_ != nullptr) meter_->charge_field_build(field_cost_units(oriented));
        missing.push_back(goal);
    }
    stats.built = static_cast<int>(missing.size());
    if (missing.empty()) return stats;

    std::vector<std::vector<std::int32_t>> built(missing.size());
    const auto build_one = [&](Cell goal) {
        return oriented ? build_oriented(goal, priced) : build_field(goal, priced);
    };
    if (stats.threads <= 1 || missing.size() == 1) {
        for (std::size_t i = 0; i < missing.size(); ++i) {
            built[i] = build_one(missing[i]);
        }
    } else {
        std::atomic<std::size_t> next{0};
        std::vector<std::thread> workers;
        const std::size_t worker_count =
            std::min<std::size_t>(stats.threads, missing.size());
        workers.reserve(worker_count);
        for (std::size_t t = 0; t < worker_count; ++t) {
            workers.emplace_back([&] {
                while (true) {
                    const std::size_t i = next.fetch_add(1);
                    if (i >= missing.size()) break;
                    built[i] = build_one(missing[i]);
                }
            });
        }
        for (std::thread& worker : workers) worker.join();
    }

    for (std::size_t i = 0; i < missing.size(); ++i) {
        ++cache.miss;
        cache.lru.push_front(missing[i]);
        auto inserted = cache.map.emplace(
            missing[i],
            FieldCache::Entry{std::move(built[i]), cache.lru.begin()});
        if (!inserted.second) {
            cache.lru.pop_front();
            continue;
        }
        cache.bytes += field_bytes(inserted.first->second.field);
        enforce_budget(cache);
    }
    return stats;
}

}  // namespace rovnou
