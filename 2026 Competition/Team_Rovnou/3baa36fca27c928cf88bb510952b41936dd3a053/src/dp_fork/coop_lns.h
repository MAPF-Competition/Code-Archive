#pragma once
// ============================================================================
// src/dp_fork/coop_lns.h -- COOPERATIVE parallel LNS (shared incumbent + gossip).
//
// ParallelLns (parallel_lns.h) is an ISLAND seed-race: each of T workers improves
// its OWN full copy independently and the best is adopted ONCE at the end. Measured
// REDUNDANT on warehouse (24t <= 1t) because the workers never ACCUMULATE iterations
// onto a single solution. CoopLns instead shares ONE incumbent: each worker loops
//   (1) PULL the latest shared best, (2) IMPROVE it for a CHUNK, (3) PUSH it back
//        if it beat the current best.
// Improvements COMPOUND across workers -- the next pull sees the previous push --
// directly scaling the measured lever "tasks grow with improve iterations"
// (single-thread 0 -> 351 as the improve budget grows) across all cores.
//
// Reuses WinnerLns (init_from / improve / paths / conflicts / cost) + a persistent
// worker pool (reset_problem reuses the O(cells*window) buffers across ticks). The
// ONLY shared mutable state is `best` under `mtx`; each worker's WinnerLns is
// thread-private and each thread t touches only pool[t] -> TSan-safe. Header-only.
// Gated by LORR_PLNS_COOP in winner_gate. The pull/improve/push counts are surfaced
// for the [COOP] diagnostic so "is cooperation actually compounding?" is a log fact.
// ============================================================================
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "winner_lns.h"

namespace DPFork {
namespace WLns {

namespace L = ::DPFork::Lacam;

struct CoopResult {
    std::vector<Path> paths;                 // the shared incumbent at the deadline
    long long best_conf = 0, best_cost = 0;  // its (collisions, sum-of-loss)
    long long init_conf = 0, init_cost = 0;  // of the seed before any improve
    long long total_iters = 0;               // destroy-repair iters, all workers
    long long total_syncs = 0;               // pull/improve/push cycles, all workers
    long long total_pushes = 0;              // cycles that improved the incumbent
    int threads = 0;
};

// Races `threads` WinnerLns workers over ONE shared incumbent with periodic gossip.
// grid/goals/frozen are shared read-only; the cost-to-go `h` must be a read-only
// (sealed) heuristic so every worker can share it during the parallel section.
class CoopLns {
   public:
    CoopLns(const L::Grid& grid, const std::vector<int>& goals, L::CostToGo h,
            const std::vector<std::uint8_t>& frozen, std::uint32_t seed,
            int threads, WLnsConfig lns_cfg, long long sync_us)
        : grid_(grid),
          goals_(goals),
          h_(std::move(h)),
          frozen_(frozen),
          seed_(seed),
          threads_(threads < 1 ? 1 : threads),
          lns_(lns_cfg),
          sync_us_(sync_us < 1000 ? 1000 : sync_us) {}

    void set_agent_heuristic(std::function<int(int, int, int)> f) {
        gp_h_ = std::move(f);
    }
    void set_congestion(std::function<long long(int, int, int)> f) {
        cw_ = std::move(f);
    }

    // Seed the incumbent from a warm carry (`replan` agents re-routed once), then
    // cooperatively improve it for `budget_us`.
    CoopResult solve_from(const std::vector<Path>& seed,
                          const std::vector<int>& replan, long long budget_us) {
        return run(budget_us,
                   [&](WinnerLns& w) { w.init_from(seed, replan); });
    }

    // Seed from a fresh PIBT rollout (cold), then cooperatively improve.
    CoopResult solve(const L::Config& starts, long long budget_us) {
        return run(budget_us, [&](WinnerLns& w) { w.init(starts); });
    }

   private:
    static long long us_until(const std::chrono::steady_clock::time_point& t) {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   t - std::chrono::steady_clock::now())
            .count();
    }

    template <class Init>
    CoopResult run(long long budget_us, Init init_worker) {
        const int T = threads_;
        const auto deadline =
            std::chrono::steady_clock::now() +
            std::chrono::microseconds(budget_us > 0 ? budget_us : 0);

        // PERSISTENT worker pool: reset_problem reuses each worker's
        // O(cells*window) PathTable / A* buffers across ticks (same fix as
        // ParallelLns). Keyed on the grid object + thread count; one map, ticks are
        // sequential, so a function-static pool is safe.
        static std::vector<std::unique_ptr<WinnerLns>> pool;
        static const L::Grid* pool_grid = nullptr;
        static int pool_threads = -1;
        if (pool_grid != &grid_ || pool_threads != T) {
            pool.clear();
            pool.resize(static_cast<std::size_t>(T));
            pool_grid = &grid_;
            pool_threads = T;
        }
        // Construct/reset every worker SERIALLY (no per-tick concurrent alloc) and
        // forward the per-worker heuristics.
        auto bind = [&](int t) {
            std::unique_ptr<WinnerLns>& pw = pool[static_cast<std::size_t>(t)];
            const std::uint32_t ws = seed_ + static_cast<std::uint32_t>(t);
            if (!pw)
                pw = std::make_unique<WinnerLns>(grid_, goals_, h_, frozen_, ws,
                                                 lns_);
            else
                pw->reset_problem(goals_, h_, frozen_, ws, lns_);
            if (gp_h_) pw->set_agent_heuristic(gp_h_);
            if (cw_) pw->set_congestion(cw_);
        };
        for (int t = 0; t < T; ++t) bind(t);

        // Initialise the shared incumbent from the seed (worker 0).
        init_worker(*pool[0]);
        std::mutex mtx;
        std::vector<Path> best = pool[0]->paths();
        long long best_conf = pool[0]->conflicts();
        long long best_cost = pool[0]->cost();

        CoopResult out;
        out.threads = T;
        out.init_conf = best_conf;
        out.init_cost = best_cost;
        std::atomic<long long> a_iters{0}, a_syncs{0}, a_pushes{0};

        auto work = [&](int t) {
            WinnerLns& w = *pool[static_cast<std::size_t>(t)];
            long long iters = 0, syncs = 0, pushes = 0;
            while (true) {
                const long long remain = us_until(deadline);
                if (remain < 1000) break;
                // PULL the latest shared incumbent.
                std::vector<Path> snap;
                {
                    std::lock_guard<std::mutex> lk(mtx);
                    snap = best;
                }
                w.init_from(snap, {});
                // IMPROVE it for a chunk (<= the gossip interval, <= remaining).
                const long long chunk = remain < sync_us_ ? remain : sync_us_;
                WLnsResult r = w.improve(chunk);
                iters += r.iters;
                ++syncs;
                // PUSH back iff it beat the CURRENT shared incumbent (re-checked
                // under the lock, so a peer's concurrent push is respected).
                {
                    std::lock_guard<std::mutex> lk(mtx);
                    if (r.best_conf < best_conf ||
                        (r.best_conf == best_conf && r.best_cost < best_cost)) {
                        best = std::move(r.paths);
                        best_conf = r.best_conf;
                        best_cost = r.best_cost;
                        ++pushes;
                    }
                }
            }
            a_iters += iters;
            a_syncs += syncs;
            a_pushes += pushes;
        };

        std::vector<std::thread> threads;
        threads.reserve(static_cast<std::size_t>(T > 0 ? T - 1 : 0));
        for (int t = 1; t < T; ++t) threads.emplace_back(work, t);
        work(0);  // the calling thread is worker 0
        for (auto& th : threads) th.join();

        out.total_iters = a_iters.load();
        out.total_syncs = a_syncs.load();
        out.total_pushes = a_pushes.load();
        out.paths = std::move(best);
        out.best_conf = best_conf;
        out.best_cost = best_cost;
        return out;
    }

    const L::Grid& grid_;
    const std::vector<int>& goals_;
    L::CostToGo h_;
    std::vector<std::uint8_t> frozen_;
    std::uint32_t seed_;
    int threads_;
    WLnsConfig lns_;
    long long sync_us_;
    std::function<int(int, int, int)> gp_h_;
    std::function<long long(int, int, int)> cw_;
};

}  // namespace WLns
}  // namespace DPFork
