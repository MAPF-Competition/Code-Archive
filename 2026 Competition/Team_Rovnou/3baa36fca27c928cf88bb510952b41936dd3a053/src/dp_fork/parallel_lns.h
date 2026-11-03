#pragma once
// ============================================================================
// src/dp_fork/parallel_lns.h -- N-thread SEED-RACE + ADOPT-BEST over WinnerLns
// (the single-thread, test-guarded windowed LNS in winner_lns.h). This is the
// winners' #1 throughput multiplier, which our single-thread WLNS lacks:
//   * NMS (#1) eplanner.cpp:33-78 clones the whole solver 32x with distinct
//     seeds and adopts the max-score plan.
//   * Kitty (#2) / SYSU (#3) run N-thread LNS (LNS/Parallel/GlobalManager.cpp)
//     and commit the best improvement.
// See memory project_winner_architecture_groundtruth (pillar 3 = the prize).
//
// v1 (this file) = PURE seed-race: T independent WinnerLns copies, distinct
// seeds, each runs the full anytime improve() concurrently for the SAME wall
// budget; adopt the lexicographically best (collisions, then sum-of-cost). Each
// worker owns its paths_/CAT/DP/rng and writes only its own result slot -> NO
// shared mutable state during the race: lock-free, data-race-free, no merge
// logic. v2 will add periodic incumbent gossip (the Kitty/SYSU GlobalManager
// re-validated adopt-best) on top of this skeleton.
//
// HEURISTIC THREAD-SAFETY (the load-bearing prerequisite, proven by TSan):
// `Grid::make_self_heuristic` queries `Grid::goal_dist`, whose lazy `goal_cache_`
// WRITES an LRU stamp even on a cache HIT (lacam_grid.h:148) and rehashes its
// unordered_map on a MISS -- so sharing it across threads is unsafe. Two safe
// modes are supported:
//   * sealed/read-only tables for tests and small arenas, and
//   * a worker factory that returns private heuristic owners for production
//     caches such as WeightedDist.
// Header-only, std-only (+<thread>); reuses winner_lns.h verbatim.
// ============================================================================

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <queue>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "map_weights.h"
#include "weighted_dist.h"
#include "winner_lns.h"

namespace DPFork {
namespace WLns {

namespace L = ::DPFork::Lacam;

// Read-only, thread-safe cost-to-go: pre-warms grid.goal_dist for every active
// goal ONCE (serial) into a frozen table, then serves pure const reads. This is
// the heuristic analogue of dist_seal.h and the prerequisite for the lock-free
// parallel race. NOTE: holds cells()*4 ints per UNIQUE goal with no eviction, so
// it is a unit-test / small-arena convenience; warehouse-scale production uses
// the worker factory instead. The returned CostToGo captures a pointer into this
// object, which must outlive every worker that uses it.
class SealedHeuristic {
   public:
    SealedHeuristic(const L::Grid& grid, const std::vector<int>& goals) {
        for (int g : goals) {
            if (g < 0 || table_.find(g) != table_.end()) continue;
            table_.emplace(g, grid.goal_dist(g));  // copy the frozen BFS table
        }
    }

    // Seal an ARBITRARY cost-to-go (e.g. the highway WeightedDist or an
    // orientation-aware OrientH) so the parallel race can share the SAME
    // production heuristic race-free: pre-compute source(goal, loc, ori) for
    // every active goal and (loc,ori) into a frozen table, then serve pure const
    // reads. `source` may carry a mutable cache; it is consumed SERIALLY here on
    // one thread, so that is safe. Costs cells()*4 ints per unique goal.
    SealedHeuristic(const L::Grid& grid, const std::vector<int>& goals,
                    const L::CostToGo& source) {
        const int cells = grid.cells();
        for (int g : goals) {
            if (g < 0 || table_.find(g) != table_.end()) continue;
            std::vector<int> t(static_cast<std::size_t>(cells) * 4, -1);
            for (int loc = 0; loc < cells; ++loc)
                for (int ori = 0; ori < 4; ++ori)
                    t[static_cast<std::size_t>(loc) * 4 +
                      static_cast<std::size_t>(ori)] = source(g, loc, ori);
            table_.emplace(g, std::move(t));
        }
    }

    L::CostToGo cost_to_go() const {
        const std::unordered_map<int, std::vector<int>>* tbl = &table_;
        return [tbl](int goal_loc, int loc, int ori) -> int {
            const auto it = tbl->find(goal_loc);
            if (it == tbl->end()) return -1;  // unsealed goal (must not happen)
            return it->second[static_cast<std::size_t>(loc) * 4 +
                              static_cast<std::size_t>(ori & 3)];
        };
    }

   private:
    std::unordered_map<int, std::vector<int>> table_;
};

// PERSISTENT, incrementally-sealed, READ-ONLY cell-level weighted heuristic. It
// keeps one immutable cell-distance table per active goal (same backward weighted
// Dijkstra as WeightedDist, but with NO mutable LRU stamp on the READ path) and
// PERSISTS them across plan() calls: ensure() computes only the goals not yet
// present, so a warm goal is never recomputed. The returned CostToGo is
// orientation-independent and reads the frozen table with pure const lookups, so
// ONE instance is safely shared by every parallel worker -- the fix for the
// per-worker, per-tick COLD WeightedDist that starved the race (each worker was
// recomputing every goal's Dijkstra instead of improving). Call ensure() SERIALLY
// (before the race); the race then only reads. LRU-capped so memory stays
// O(min(active_goals, kCap) * cells).
class SealedCellHeuristic {
   public:
    SealedCellHeuristic() = default;
    SealedCellHeuristic(const L::Grid& grid, const std::vector<int>& goals,
                        L::MapWeights weights) {
        ensure(grid, goals, weights);
    }

    // Seal every goal in `goals` not already cached (one weighted Dijkstra each),
    // and mark the touched goals recently-used. Mutates the table -> call SERIALLY
    // before the parallel race, never concurrently with cost_to_go() reads.
    void ensure(const L::Grid& grid, const std::vector<int>& goals,
                const L::MapWeights& weights) {
        cells_ = grid.cells();
        for (int g : goals) {
            if (g < 0) continue;
            auto it = table_.find(g);
            if (it != table_.end()) {
                it->second.stamp = ++tick_;  // recently used -> survives eviction
                continue;
            }
            if (table_.size() >= kCap) evict_lru();
            Entry e;
            compute(grid, weights, g, e.dist);
            e.stamp = ++tick_;
            table_.emplace(g, std::move(e));
        }
    }

    L::CostToGo cost_to_go() const {
        const auto* tbl = &table_;
        const int cells = cells_;
        return [tbl, cells](int goal_loc, int loc, int /*ori*/) -> int {
            if (loc < 0 || loc >= cells) return -1;
            const auto it = tbl->find(goal_loc);
            if (it == tbl->end()) return -1;
            const int d = it->second.dist[static_cast<std::size_t>(loc)];
            return d == kInf ? -1 : d;
        };
    }

    std::size_t size() const { return table_.size(); }  // for tests/diagnostics

   private:
    static constexpr int kInf = 1 << 29;
    static constexpr std::size_t kCap = 8192;  // == WeightedDist::kGoalCacheCap

    struct Entry {
        std::vector<int> dist;
        std::uint64_t stamp = 0;
    };

    void evict_lru() {
        auto victim = table_.begin();
        for (auto it = table_.begin(); it != table_.end(); ++it)
            if (it->second.stamp < victim->second.stamp) victim = it;
        if (victim != table_.end()) table_.erase(victim);
    }

    static void compute(const L::Grid& grid, const L::MapWeights& weights,
                        int goal, std::vector<int>& dist) {
        const int C = grid.cells();
        dist.assign(static_cast<std::size_t>(C), kInf);
        using QN = std::pair<int, int>;
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        if (grid.is_free(goal)) {
            dist[static_cast<std::size_t>(goal)] = 0;
            pq.push({0, goal});
        }
        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const int dv = top.first;
            const int v = top.second;
            if (dv != dist[static_cast<std::size_t>(v)]) continue;
            for (int d = 0; d < 4; ++d) {
                const int u = grid.behind_cell(v, d);
                if (u < 0) continue;
                const int nd = dv + weights.move(u, d);
                if (nd < dist[static_cast<std::size_t>(u)]) {
                    dist[static_cast<std::size_t>(u)] = nd;
                    pq.push({nd, u});
                }
            }
        }
    }

    int cells_ = 0;
    std::unordered_map<int, Entry> table_;
    std::uint64_t tick_ = 0;
};

// Worker-private weighted heuristic owner. WeightedDist stores a Grid reference
// and mutates its own lazy cache, so both the grid copy and the WeightedDist
// instance must live together inside the worker owner.
class WeightedHeuristicOwner {
   public:
    WeightedHeuristicOwner(const L::Grid& grid, L::MapWeights weights)
        : grid_(grid), dist_(grid_, std::move(weights)) {}

    L::CostToGo cost_to_go() const { return dist_.cost_to_go(); }

   private:
    L::Grid grid_;
    L::WeightedDist dist_;
};

struct PLnsConfig {
    int threads = 4;       // seed-race width (the gate clamps to hardware cores)
    WLnsConfig lns = {};   // window/neighbor forwarded to each WinnerLns worker
};

struct PLnsResult {
    std::vector<Path> paths;           // the adopted (best) joint solution
    long long best_conf = 0, best_cost = 0;
    long long init_conf = 0, init_cost = 0;  // of the winning worker
    long long total_iters = 0;         // summed across all workers
    int threads = 0;                   // workers actually raced
    int winner = -1;                   // which worker produced `paths`
    // DIAGNOSTIC: max across workers (they run concurrently, so the slowest
    // worker's split is what the wall sees). setup = construct+alloc+init.
    long long setup_us_max = 0, improve_us_max = 0;
};

struct WorkerCostToGo {
    L::CostToGo h;
    std::shared_ptr<const void> owner;  // keeps worker-private heuristic state alive
};
using CostToGoFactory = std::function<WorkerCostToGo(int worker)>;

// Races `threads` independent WinnerLns workers and adopts the best. grid/goals/
// frozen are shared read-only. The factory form is preferred for production:
// each worker gets private heuristic ownership (for lazy caches such as
// WeightedDist/Grid::goal_dist). The CostToGo constructor remains for already
// sealed/read-only heuristics. Seeds are base seed + worker index.
class ParallelLns {
   public:
    ParallelLns(const L::Grid& grid, const std::vector<int>& goals,
                L::CostToGo h, const std::vector<std::uint8_t>& frozen,
                std::uint32_t seed, PLnsConfig cfg = {})
        : ParallelLns(
              grid, goals,
              [h = std::move(h)](int /*worker*/) mutable {
                  return WorkerCostToGo{h, nullptr};
              },
              frozen, seed, cfg) {}

    ParallelLns(const L::Grid& grid, const std::vector<int>& goals,
                CostToGoFactory h_factory,
                const std::vector<std::uint8_t>& frozen,
                std::uint32_t seed, PLnsConfig cfg = {})
        : grid_(grid),
          goals_(goals),
          h_factory_(std::move(h_factory)),
          frozen_(frozen),
          seed_(seed),
          cfg_(cfg) {}

    // Seed-race from a collision-free PIBT-rollout init (cold plan).
    PLnsResult solve(const L::Config& starts, long long budget_us) {
        return race(budget_us, [&](WinnerLns& w) { w.init(starts); });
    }

    // Seed-race from a carried warm seed (persistence path): matched agents keep
    // their refined sub-plan, only `replan` agents are re-routed, then improved.
    PLnsResult solve_from(const std::vector<Path>& seed,
                          const std::vector<int>& replan, long long budget_us) {
        return race(budget_us,
                    [&](WinnerLns& w) { w.init_from(seed, replan); });
    }

    void set_agent_heuristic(std::function<int(int, int, int)> f) {
        gp_h_ = std::move(f);
    }

    void set_congestion(std::function<long long(int, int, int)> f) {
        cw_ = std::move(f);
    }

   private:
    // Per-worker outcome. Each thread writes ONLY its own slot -> no lock.
    struct Slot {
        std::vector<Path> paths;
        long long conf = 0, cost = 0, init_conf = 0, init_cost = 0, iters = 0;
        // DIAGNOSTIC: per-worker wall time split into setup (WinnerLns construct +
        // per-worker O(cells*window) PathTable alloc + init_worker) vs improve.
        // Confirms whether the 24-thread timeout is dominated by per-tick alloc.
        long long setup_us = 0, improve_us = 0;
        bool done = false;
    };

    template <class Init>
    PLnsResult race(long long budget_us, Init init_worker) {
        const int T = std::max(1, cfg_.threads);

        // PERSISTENT worker pool. Confirmed by the [PLNS] log field: constructing
        // T fresh WinnerLns per tick allocated T x O(cells*window) PathTables and
        // A* buffers, so setup_us_max ~= the whole per-tick budget at 2500 agents
        // (and OOM'd at 24t). Allocate the T workers ONCE per (grid,threads) and
        // REUSE them across ticks via reset_problem (which early-returns the
        // ptab_/astar_ reallocation when grid/window/agents are unchanged and
        // touched-list clears the tables cheaply). Each worker t touches ONLY
        // pool[t] during the race -> still lock-free / TSan-clean. Keyed on the
        // grid OBJECT (not cell count) so a different map of equal size resets it;
        // reset_problem handles a window change. function-static is safe: one map,
        // ticks are sequential, race() is never re-entered concurrently.
        static std::vector<std::unique_ptr<WinnerLns>> s_pool;
        static const L::Grid* s_pool_grid = nullptr;
        static int s_pool_threads = -1;
        if (s_pool_grid != &grid_ || s_pool_threads != T) {
            s_pool.clear();
            s_pool.resize(static_cast<std::size_t>(T));
            s_pool_grid = &grid_;
            s_pool_threads = T;
        }

        // Build worker heuristic ownership serially. This avoids concurrent
        // factory execution and concurrent std::function copy-construction; the
        // parallel section only consumes one already-built CostToGo per worker.
        std::vector<WorkerCostToGo> hs;
        hs.reserve(static_cast<std::size_t>(T));
        for (int t = 0; t < T; ++t) hs.push_back(h_factory_(t));

        std::vector<Slot> slots(static_cast<std::size_t>(T));
        auto work = [&](int t) {
            const auto wt0 = std::chrono::steady_clock::now();
            WorkerCostToGo& wh = hs[static_cast<std::size_t>(t)];
            std::unique_ptr<WinnerLns>& pw = s_pool[static_cast<std::size_t>(t)];
            const std::uint32_t wseed = seed_ + static_cast<std::uint32_t>(t);
            if (!pw)  // first tick on this (grid,threads): allocate the worker once
                pw = std::make_unique<WinnerLns>(grid_, goals_, std::move(wh.h),
                                                 frozen_, wseed, cfg_.lns);
            else  // subsequent ticks: rebind, REUSING the O(cells*window) buffers
                pw->reset_problem(goals_, std::move(wh.h), frozen_, wseed,
                                  cfg_.lns);
            WinnerLns& w = *pw;
            if (gp_h_) w.set_agent_heuristic(gp_h_);
            if (cw_) w.set_congestion(cw_);
            init_worker(w);
            Slot& s = slots[static_cast<std::size_t>(t)];
            const auto wt1 = std::chrono::steady_clock::now();
            s.setup_us = std::chrono::duration_cast<std::chrono::microseconds>(
                             wt1 - wt0)
                             .count();
            if (budget_us > 0) {
                WLnsResult r = w.improve(budget_us);
                s.paths = std::move(r.paths);
                s.conf = r.best_conf;
                s.cost = r.best_cost;
                s.init_conf = r.init_conf;
                s.init_cost = r.init_cost;
                s.iters = r.iters;
            } else {
                s.paths = w.paths();
                s.conf = w.conflicts();
                s.cost = 0;
                s.init_conf = s.conf;
                s.init_cost = 0;
                s.iters = 0;
            }
            s.improve_us = std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now() - wt1)
                               .count();
            s.done = true;
        };

        std::vector<std::thread> pool;
        pool.reserve(static_cast<std::size_t>(T > 0 ? T - 1 : 0));
        for (int t = 1; t < T; ++t) pool.emplace_back(work, t);
        work(0);  // also use the calling thread as a worker
        for (auto& th : pool) th.join();

        // Adopt the lexicographically best (conf, then cost); ties -> lowest t.
        int best = -1;
        for (int t = 0; t < T; ++t) {
            const Slot& s = slots[static_cast<std::size_t>(t)];
            if (!s.done) continue;
            const Slot& b = (best < 0) ? s : slots[static_cast<std::size_t>(best)];
            if (best < 0 || s.conf < b.conf ||
                (s.conf == b.conf && s.cost < b.cost))
                best = t;
        }

        PLnsResult out;
        out.threads = T;
        out.winner = best;
        for (const auto& s : slots) {
            out.total_iters += s.iters;
            out.setup_us_max = std::max(out.setup_us_max, s.setup_us);
            out.improve_us_max = std::max(out.improve_us_max, s.improve_us);
        }
        if (best >= 0) {
            Slot& s = slots[static_cast<std::size_t>(best)];
            out.paths = std::move(s.paths);
            out.best_conf = s.conf;
            out.best_cost = s.cost;
            out.init_conf = s.init_conf;
            out.init_cost = s.init_cost;
        }
        return out;
    }

    const L::Grid& grid_;
    const std::vector<int>& goals_;
    CostToGoFactory h_factory_;
    const std::vector<std::uint8_t>& frozen_;
    std::uint32_t seed_;
    PLnsConfig cfg_;
    std::function<int(int, int, int)> gp_h_;
    std::function<long long(int, int, int)> cw_;
};

}  // namespace WLns
}  // namespace DPFork
