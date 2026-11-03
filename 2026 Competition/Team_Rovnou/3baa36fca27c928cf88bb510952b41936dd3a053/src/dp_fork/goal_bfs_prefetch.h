#pragma once
// ============================================================================
// src/dp_fork/goal_bfs_prefetch.h -- O1C v3 background BFS prefetch.
// docs/O1C_V3_BG_PREFETCH_PLAN.md.
//
// Moves DistOracle exact-table (goal_bfs) BFS builds off the online deadline
// and into idle execution-window wall time on otherwise-idle cores. A worker
// pool drains a two-tier priority queue (tier 1: require_guide_path backlog
// goals confirmed in planner.cpp's setup loop; tier 2: future task-queue
// errands) and publishes finished tables via DistOracle::prefetch_insert.
//
// Non-intrusion: workers pause (finish-current-build, then wait) whenever
// planner_active() is true, via the PlannerActiveGuard RAII type constructed
// once per plan() call (mirrors the LorrProf::ScopedPhase pattern so every
// one of plan()'s exit points clears the flag automatically).
//
// Safety vs. the LORR_ASYNC regressor (939->0, warm-carry poisoning): that bug
// published an actual PLAN artifact from a background thread straight into
// next-tick's warm-carry seed, with a designed freshness check that was never
// wired to gate adoption (logged only). This feature carries NO plan state --
// only a read-only distance table, a pure function of (goal, map). The
// consumption side (DistOracle::goal_table) actually gates on cache presence
// (a genuine hit/miss check, not a log-only stamp): a late/never-finished
// prefetch simply misses and falls back to the existing synchronous build,
// which is exactly today's behavior.
//
// Gated by LORR_GOAL_BFS_PREFETCH=on, which REQUIRES LORR_GOAL_BFS=on (see
// DistOracle::goal_bfs_prefetch_enabled(), the single gate this file
// delegates to). Default OFF.
// ============================================================================
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <thread>
#include <unordered_set>
#include <vector>

#include "SharedEnv.h"
#include "dist_oracle.h"
#include "goal_lock_registry.h"

namespace DPFork {
namespace GoalBfsPrefetch {

// The ONE gate. Delegates to DistOracle so the worker-pool lifecycle here and
// dist_oracle.h's hot-path locking decision are always the same boolean --
// see DistOracle::goal_bfs_prefetch_enabled()'s comment for why a duplicated
// reimplementation would be dangerous (locking/no-locking disagreement).
inline bool enabled() { return DistOracle::goal_bfs_prefetch_enabled(); }

inline int threads() {
    static const int v = [] {
        const char* p = std::getenv("LORR_GOAL_BFS_PREFETCH_THREADS");
        int n = p != nullptr ? std::atoi(p) : 0;
        if (n <= 0) {
            const unsigned hw = std::thread::hardware_concurrency();
            n = static_cast<int>(std::max(1u, hw / 8u));
            n = std::min(n, 4);  // conservative starting point (plan §1.2)
        }
        return std::max(1, std::min(n, 32));
    }();
    return v;
}

// Planner-phase pause flag (non-intrusion, plan §1.2/§4c): workers must not
// START a new BFS build while true. An in-flight build is never aborted --
// each worker checks this only between items, so "finish current, then
// pause" falls out naturally.
inline std::atomic<bool>& planner_active() {
    static std::atomic<bool> v{false};
    return v;
}

// RAII guard modeled on LorrProf::ScopedPhase (inc/ProfTimer.h): construct at
// plan() entry, and its destructor clears the flag on EVERY exit path (plan()
// has 6 return points) without needing to touch each one by hand.
struct PlannerActiveGuard {
    PlannerActiveGuard() {
        planner_active().store(true, std::memory_order_release);
    }
    ~PlannerActiveGuard() {
        planner_active().store(false, std::memory_order_release);
    }
    PlannerActiveGuard(const PlannerActiveGuard&) = delete;
    PlannerActiveGuard& operator=(const PlannerActiveGuard&) = delete;
};

struct Stats {
    std::atomic<long long> built{0};    // fresh tables this worker inserted
    std::atomic<long long> hit{0};      // dequeued goal already cached
    std::atomic<long long> miss{0};     // built but prefetch_insert lost race
    std::atomic<long long> pause_ms{0}; // approx. time spent paused
};
inline Stats& stats() { static Stats s; return s; }

// Two-tier FIFO priority queue: tier 1 (require_guide_path backlog, highest
// value per plan §1.1) drains before tier 2 (future task-queue errands).
// Enqueue de-dupes against goals already pending so the queue cannot grow
// unboundedly across ticks.
class PriorityQueue {
public:
    void push(int goal, int priority) {
        std::lock_guard<std::mutex> lock(mu_);
        if (!queued_.insert(goal).second) return;
        if (priority <= 1) p1_.push_back(goal);
        else p2_.push_back(goal);
        cv_.notify_one();
    }

    // Waits up to `timeout` for an item; returns -1 if none arrived in time.
    int pop(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait_for(lock, timeout,
                     [&] { return !p1_.empty() || !p2_.empty(); });
        int g = -1;
        if (!p1_.empty()) { g = p1_.front(); p1_.pop_front(); }
        else if (!p2_.empty()) { g = p2_.front(); p2_.pop_front(); }
        if (g >= 0) queued_.erase(g);
        return g;
    }

    std::size_t depth() {
        std::lock_guard<std::mutex> lock(mu_);
        return p1_.size() + p2_.size();
    }

private:
    std::mutex mu_;
    std::condition_variable cv_;
    std::deque<int> p1_, p2_;
    std::unordered_set<int> queued_;
};
inline PriorityQueue& queue() { static PriorityQueue q; return q; }

inline void enqueue_backlog(int goal) {
    if (enabled()) queue().push(goal, /*priority=*/1);
}
inline void enqueue_future_errand(int goal) {
    if (enabled()) queue().push(goal, /*priority=*/2);
}

// One worker iteration: pause-check, then dequeue+build+publish one goal.
// Split out of the loop so tests can single-step it deterministically instead
// of racing a live background thread.
inline void run_one_iteration(const SharedEnvironment* env,
                              std::chrono::milliseconds pop_timeout) {
    if (planner_active().load(std::memory_order_acquire)) {
        stats().pause_ms.fetch_add(pop_timeout.count(),
                                   std::memory_order_relaxed);
        std::this_thread::sleep_for(pop_timeout);
        return;
    }
    const int goal = queue().pop(pop_timeout);
    if (goal < 0) return;
    if (DistOracle::goal_table_cached(goal)) {
        stats().hit.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    std::lock_guard<std::mutex> goal_lock(
        detail::goal_locks()[static_cast<std::size_t>(goal) & 1023u]);
    if (DistOracle::goal_table_cached(goal)) {
        stats().hit.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    std::vector<uint16_t> table;
    DistOracle::bfs_into(env, goal, table);
    if (DistOracle::prefetch_insert(goal, std::move(table))) {
        stats().built.fetch_add(1, std::memory_order_relaxed);
    } else {
        stats().miss.fetch_add(1, std::memory_order_relaxed);
    }
}

inline void worker_loop(const SharedEnvironment* env,
                        const std::atomic<bool>* running) {
    using namespace std::chrono_literals;
    while (running->load(std::memory_order_acquire)) {
        run_one_iteration(env, 5ms);
    }
}

class WorkerPool {
public:
    void start(const SharedEnvironment* env) {
        if (running_.exchange(true, std::memory_order_acq_rel)) return;
        const int n = threads();
        workers_.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            workers_.emplace_back(worker_loop, env, &running_);
        }
    }

    void stop() {
        if (!running_.exchange(false, std::memory_order_acq_rel)) return;
        for (auto& t : workers_) if (t.joinable()) t.join();
        workers_.clear();
    }

    bool running() const { return running_.load(std::memory_order_acquire); }

    ~WorkerPool() { stop(); }

private:
    std::atomic<bool> running_{false};
    std::vector<std::thread> workers_;
};
inline WorkerPool& pool() { static WorkerPool p; return p; }

// Idempotent: safe to call every tick from plan(); only the first call (per
// process) actually spawns threads. No-op entirely when disabled.
inline void ensure_started(const SharedEnvironment* env) {
    if (!enabled()) return;
    pool().start(env);
}

// [PREFETCH] log rail (cadence-gated, default every 100 ticks like the
// existing [LTM] rail in planner.cpp). No-op when disabled.
inline void emit_log_if_due(int tick) {
    if (!enabled()) return;
    static int last_tick = -1000000;
    if (tick - last_tick < 100) return;
    last_tick = tick;
    std::fprintf(stderr,
                 "[PREFETCH] tick=%d built=%lld hit=%lld miss=%lld "
                 "evicted_before_use=%lld pause_ms=%lld queue_depth=%zu\n",
                 tick, stats().built.load(), stats().hit.load(),
                 stats().miss.load(), DistOracle::prefetch_evicted_before_use(),
                 stats().pause_ms.load(), queue().depth());
}

}  // namespace GoalBfsPrefetch
}  // namespace DPFork
