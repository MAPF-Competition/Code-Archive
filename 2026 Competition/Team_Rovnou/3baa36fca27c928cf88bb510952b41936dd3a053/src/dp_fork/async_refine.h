#pragma once
// ============================================================================
// src/dp_fork/async_refine.h -- EXECUTE-WHILE-PLANNING background refiner.
//
// The winners (Kitty/SYSU GlobalManager) run the anytime LNS refine on a
// PERSISTENT background thread, OFF the per-tick critical path: plan() emits the
// committed actions from the latest published plan in O(1) and returns FAST
// (never crossing the framework deadline), while the expensive cost-to-go
// ensure() + improve() churn in the background between ticks. Measured: doing
// that work synchronously inside plan() blows the budget on warehouse-2500
// (SealedCellHeuristic::ensure rebuilds a weighted Dijkstra per new goal; at
// 15,382 distinct goals it thrashes -> 200-445ms serial spikes -> 20% timeouts
// -> 57 tasks). Moving it off the critical path is the fix.
//
// This file is the THREADING CORE only: a generic worker that runs an injected
// `Body` in a loop, restartable on submit() and cancellable, with clean RAII
// shutdown. The actual refine work + the problem/result hand-off live in the
// owner (winner_gate) so this core stays std-only and unit-testable with a mock
// Body. Gate: LORR_ASYNC.
// ============================================================================
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>

namespace DPFork {

class AsyncRefiner {
public:
    // The refine loop body, invoked on the background thread once per submitted
    // generation `gen`. It should read the owner's latest problem, run
    // ensure()+improve(), publish improved plans to the owner, and poll
    // `cancel` FREQUENTLY -- returning promptly once it is true (a newer problem
    // was submitted; the body is then re-invoked for the new generation).
    using Body = std::function<void(long long gen, const std::atomic<bool>& cancel)>;

    AsyncRefiner() = default;
    ~AsyncRefiner() { stop(); }

    AsyncRefiner(const AsyncRefiner&) = delete;
    AsyncRefiner& operator=(const AsyncRefiner&) = delete;

    // Launch the background thread (idempotent: a second call is ignored while
    // already running). The body is captured once.
    void start(Body body) {
        std::lock_guard<std::mutex> lk(m_);
        if (running_) return;
        body_ = std::move(body);
        stop_ = false;
        running_ = true;
        // started_gen_ == gen_ initially -> the thread parks until the first
        // submit() bumps gen_.
        started_gen_ = gen_;
        th_ = std::thread([this] { loop(); });
    }

    // Cancel any in-flight body, join the thread. Safe to call repeatedly and
    // from the destructor.
    void stop() {
        {
            std::lock_guard<std::mutex> lk(m_);
            if (!running_) return;
            stop_ = true;
            cancel_.store(true, std::memory_order_relaxed);
        }
        cv_.notify_all();
        if (th_.joinable()) th_.join();
        std::lock_guard<std::mutex> lk(m_);
        running_ = false;
    }

    // Owner -> bg: a new problem is ready (the owner has already written it to
    // its own shared slot). Cancels the current body and wakes the thread to
    // re-run for the new generation. Returns the new generation id.
    long long submit() {
        long long g;
        {
            std::lock_guard<std::mutex> lk(m_);
            g = ++gen_;
            cancel_.store(true, std::memory_order_relaxed);
        }
        cv_.notify_all();
        return g;
    }

    bool running() const {
        std::lock_guard<std::mutex> lk(m_);
        return running_;
    }

private:
    void loop() {
        for (;;) {
            long long g;
            {
                std::unique_lock<std::mutex> lk(m_);
                cv_.wait(lk, [this] { return stop_ || gen_ != started_gen_; });
                if (stop_) return;
                g = gen_;
                started_gen_ = g;
                cancel_.store(false, std::memory_order_relaxed);
            }
            // Run outside the lock so submit()/stop() never block on the body.
            if (body_) body_(g, cancel_);
        }
    }

    Body body_;
    std::thread th_;
    mutable std::mutex m_;
    std::condition_variable cv_;
    std::atomic<bool> cancel_{false};
    long long gen_ = 0;          // bumped by submit()
    long long started_gen_ = 0;  // last gen the loop began
    bool running_ = false;
    bool stop_ = false;
};

}  // namespace DPFork
