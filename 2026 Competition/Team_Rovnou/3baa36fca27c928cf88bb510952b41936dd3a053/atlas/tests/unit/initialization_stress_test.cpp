// C1 concurrency stress -- idempotent one-time initialization (A0 section 6 "C1";
// OFFLINE_RUNTIME section 1). Framework-FREE: -I<atlas> only, stdlib threads.
//
// The framework starts planner/scheduler initialize on one thread and executor
// initialize on another. This exercises the shared state machine that reconciles
// them. Build under a sanitizer (ThreadSanitizer, or Address+UB) and the run must
// be clean.
//
// It pins:
//   * exactly one builder runs no matter how many threads race (counted);
//   * every racing caller observes the SAME complete immutable handle;
//   * a builder that THROWS publishes nothing -- no partial handle is ever
//     exposed -- and a later caller deterministically retries and succeeds;
//   * a caller whose preprocess deadline has already passed times out with a
//     null handle while a build is in flight, and never sees a partial object;
//   * re-initialization after success is idempotent (no rebuild).
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

#include "integration/initialization.h"

namespace {

using atlas::AtlasConfig;
using atlas::AtlasTimePoint;
using atlas::ContextHandle;
using atlas::InitOutcome;
using atlas::InitStatus;
using atlas::Initializer;
using atlas::InitializedContext;

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "init_stress: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

AtlasConfig dev_config() { return atlas::resolve_config(std::nullopt).config; }

ContextHandle make_ctx(uint64_t fingerprint) {
    return std::make_shared<const InitializedContext>(dev_config(), fingerprint);
}

AtlasTimePoint far_deadline() { return atlas::steady_now() + std::chrono::seconds(10); }

// ------------------ exactly one builder; all observe the same handle -----------

void race_yields_a_single_shared_handle() {
    const uint64_t fp = 0xA70A5C0DEULL;
    const int kThreads = 12;   // >= 8
    const int kIters = 300;    // a few hundred iterations

    for (int it = 0; it < kIters; ++it) {
        Initializer init;
        std::atomic<long> builder_calls{0};
        auto builder = [&]() -> ContextHandle {
            builder_calls.fetch_add(1, std::memory_order_relaxed);
            // Widen the race window WITHOUT sleeping on a wall clock.
            volatile unsigned spin = 0;
            for (int i = 0; i < 2000; ++i) spin += static_cast<unsigned>(i);
            (void)spin;
            return make_ctx(fp);
        };

        std::vector<InitOutcome> out(kThreads, InitOutcome{InitStatus::TimedOut, nullptr});
        std::vector<std::thread> ts;
        const AtlasTimePoint dl = far_deadline();
        for (int i = 0; i < kThreads; ++i) {
            ts.emplace_back([&, i]() { out[i] = init.initialize(fp, builder, dl, atlas::steady_now); });
        }
        for (auto& t : ts) t.join();

        check(builder_calls.load() == 1, "exactly one builder ran under the race");
        const InitializedContext* first = out[0].handle.get();
        check(first != nullptr, "a complete handle was published");
        for (int i = 0; i < kThreads; ++i) {
            check(out[i].status == InitStatus::Ready, "every racing caller is Ready");
            check(out[i].handle.get() == first, "every caller observes the SAME handle");
            check(out[i].handle->fingerprint == fp, "the handle carries the fingerprint");
        }

        // Idempotent: a later call neither rebuilds nor changes the handle.
        const InitOutcome again = init.initialize(fp, builder, dl, atlas::steady_now);
        check(again.status == InitStatus::Ready, "re-init is Ready");
        check(again.handle.get() == first, "re-init returns the same handle");
        check(builder_calls.load() == 1, "re-init does not rebuild");
    }
}

// -------------------- a throwing builder publishes nothing; retry works --------

void throwing_builder_never_publishes_a_partial() {
    const uint64_t fp = 0xBADB111DULL;
    const int kThreads = 8;

    Initializer init;
    std::atomic<long> bad_calls{0};
    auto bad = [&]() -> ContextHandle {
        bad_calls.fetch_add(1, std::memory_order_relaxed);
        throw std::runtime_error("builder failure");
    };

    std::vector<InitOutcome> out(kThreads, InitOutcome{InitStatus::TimedOut, nullptr});
    std::vector<std::thread> ts;
    const AtlasTimePoint dl = far_deadline();
    for (int i = 0; i < kThreads; ++i) {
        ts.emplace_back([&, i]() { out[i] = init.initialize(fp, bad, dl, atlas::steady_now); });
    }
    for (auto& t : ts) t.join();

    for (int i = 0; i < kThreads; ++i) {
        check(out[i].status == InitStatus::BuildFailed, "throwing builder yields BuildFailed");
        check(out[i].handle == nullptr, "no partial handle is ever exposed");
    }
    check(!init.is_ready(), "the initializer never became ready after failures");
    check(bad_calls.load() >= 1, "the failing builder actually ran");

    // A later caller retries with a good builder and succeeds -- the failed
    // attempts left no poisoned partial state behind.
    std::atomic<long> good_calls{0};
    auto good = [&]() -> ContextHandle {
        good_calls.fetch_add(1, std::memory_order_relaxed);
        return make_ctx(fp);
    };
    const InitOutcome ok = init.initialize(fp, good, dl, atlas::steady_now);
    check(ok.status == InitStatus::Ready, "retry after failure succeeds");
    check(ok.handle != nullptr && ok.handle->fingerprint == fp, "retry publishes a complete handle");
    check(good_calls.load() == 1, "exactly one successful build on retry");
    check(init.is_ready(), "ready after the successful retry");
}

// ---------------- a timed-out caller never observes a partial object -----------

void expired_deadline_times_out_without_partial() {
    const uint64_t fp = 0xC0FFEEULL;

    Initializer init;
    std::atomic<bool> building{false};
    std::atomic<bool> release{false};
    auto slow = [&]() -> ContextHandle {
        building.store(true, std::memory_order_release);
        while (!release.load(std::memory_order_acquire)) std::this_thread::yield();
        return make_ctx(fp);
    };

    InitOutcome builder_outcome{InitStatus::TimedOut, nullptr};
    std::thread builder_thread([&]() {
        builder_outcome = init.initialize(fp, slow, far_deadline(), atlas::steady_now);
    });

    // Wait (spin, no sleep) until the build is actually in flight.
    while (!building.load(std::memory_order_acquire)) std::this_thread::yield();

    // A caller whose deadline is already in the past must time out at once, with
    // a null handle -- it can never observe the still-unbuilt object.
    const AtlasTimePoint already_passed = atlas::steady_now();
    const InitOutcome timed = init.initialize(fp, slow, already_passed, atlas::steady_now);
    check(timed.status == InitStatus::TimedOut, "expired-deadline caller times out");
    check(timed.handle == nullptr, "the timed-out caller sees no partial handle");
    check(!init.is_ready(), "still not ready while the build is in flight");

    // Let the builder finish; it publishes a complete handle.
    release.store(true, std::memory_order_release);
    builder_thread.join();
    check(builder_outcome.status == InitStatus::Ready, "the builder eventually publishes Ready");
    check(builder_outcome.handle != nullptr, "the published handle is complete");
    check(builder_outcome.handle->fingerprint == fp, "the published handle carries the fingerprint");
    check(init.is_ready(), "ready after the in-flight build completed");
}

// ------------------- a mismatched fingerprint is a loud error ------------------

void fingerprint_mismatch_is_rejected() {
    Initializer init;
    auto builder = [&]() -> ContextHandle { return make_ctx(1); };
    const InitOutcome ok = init.initialize(1, builder, far_deadline(), atlas::steady_now);
    check(ok.status == InitStatus::Ready, "first fingerprint builds");
    bool threw = false;
    try {
        (void)init.initialize(2, builder, far_deadline(), atlas::steady_now);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "a second, different fingerprint is rejected (one map/config per initializer)");
}

}  // namespace

int main() {
    race_yields_a_single_shared_handle();
    throwing_builder_never_publishes_a_partial();
    expired_deadline_times_out_without_partial();
    fingerprint_mismatch_is_rejected();
    std::printf("init_stress: OK (%d checks)\n", g_checks);
    return 0;
}
