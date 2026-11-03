// Unit test for src/dp_fork/async_refine.h -- the execute-while-planning
// background refiner THREADING CORE (lifecycle, cancel/restart, clean
// shutdown). Mock Body, std-only; compiled standalone with -pthread.
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <thread>

#include "../src/dp_fork/async_refine.h"

using DPFork::AsyncRefiner;
using namespace std::chrono_literals;

namespace {

// Spin-wait until pred() or timeout; returns pred()'s final value. Threading
// tests are timing-dependent; a bounded spin keeps them robust, not flaky.
template <class F>
bool wait_until(F pred, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(1ms);
    }
    return pred();
}

// The body runs exactly once per submitted generation (no submit -> no run).
void test_runs_once_per_submit() {
    AsyncRefiner r;
    std::atomic<long long> ran{0};
    std::atomic<long long> last_gen{-1};
    r.start([&](long long gen, const std::atomic<bool>& /*cancel*/) {
        last_gen.store(gen);
        ran.fetch_add(1);
    });
    std::this_thread::sleep_for(20ms);
    assert(ran.load() == 0);  // parks until the first submit

    const long long g1 = r.submit();
    assert(wait_until([&] { return ran.load() >= 1; }));
    assert(last_gen.load() == g1);

    const long long g2 = r.submit();
    assert(wait_until([&] { return ran.load() >= 2; }));
    assert(last_gen.load() == g2);
    assert(g2 > g1);

    r.stop();
    assert(!r.running());
}

// A long-running body MUST observe cancel when a newer problem is submitted.
void test_cancel_interrupts_long_body() {
    AsyncRefiner r;
    std::atomic<bool> in_body{false};
    std::atomic<bool> saw_cancel{false};
    r.start([&](long long /*gen*/, const std::atomic<bool>& cancel) {
        in_body.store(true);
        while (!cancel.load(std::memory_order_relaxed))
            std::this_thread::sleep_for(1ms);
        saw_cancel.store(true);
    });
    r.submit();
    assert(wait_until([&] { return in_body.load(); }));
    r.submit();  // must cancel the in-flight body
    assert(wait_until([&] { return saw_cancel.load(); }));
    r.stop();
    assert(!r.running());
}

// stop() with no submit must not hang.
void test_clean_shutdown_without_submit() {
    AsyncRefiner r;
    r.start([](long long, const std::atomic<bool>&) {});
    r.stop();
    assert(!r.running());
}

// stop() must cancel a running body and join (no hang).
void test_stop_joins_running_body() {
    AsyncRefiner r;
    std::atomic<bool> in_body{false};
    r.start([&](long long, const std::atomic<bool>& cancel) {
        in_body.store(true);
        while (!cancel.load(std::memory_order_relaxed))
            std::this_thread::sleep_for(1ms);
    });
    r.submit();
    assert(wait_until([&] { return in_body.load(); }));
    r.stop();
    assert(!r.running());
}

// Destructor stops a running refiner cleanly (RAII).
void test_dtor_stops() {
    std::atomic<bool> in_body{false};
    {
        AsyncRefiner r;
        r.start([&](long long, const std::atomic<bool>& cancel) {
            in_body.store(true);
            while (!cancel.load(std::memory_order_relaxed))
                std::this_thread::sleep_for(1ms);
        });
        r.submit();
        assert(wait_until([&] { return in_body.load(); }));
    }  // ~AsyncRefiner must cancel + join here without hanging
    assert(in_body.load());
}

}  // namespace

int main() {
    test_runs_once_per_submit();
    test_cancel_interrupts_long_body();
    test_clean_shutdown_without_submit();
    test_stop_joins_running_body();
    test_dtor_stops();
    std::printf("async_refine_test: ok\n");
    return 0;
}
