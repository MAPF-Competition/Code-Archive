#pragma once
// atlas/integration/initialization.h -- idempotent one-time initialization state
// machine (OFFLINE_RUNTIME 1; A0 section 6 "C1"). Framework-FREE: this adapter
// takes PLAIN VALUE inputs and includes NO ../inc header, so it compiles into the
// standalone library. (It is not a framework_*_entry.cpp, so the dependency scan
// holds it to the framework-free rule.)
//
// The framework starts planner/scheduler initialize on one thread and executor
// initialize on another. Atlas must build its immutable artifacts EXACTLY ONCE,
// keyed by a map/config fingerprint:
//   * exactly one builder runs; concurrent callers wait only within their shared
//     preprocess deadline (an injected `now` + deadline, so tests never sleep);
//   * a timeout or a throwing builder can NEVER expose or later mutate a partial
//     object -- publication is of a complete immutable handle only;
//   * a builder that throws publishes nothing and the next caller retries;
//   * one initializer serves one fingerprint: a mismatched fingerprint is a loud
//     std::invalid_argument, not a silent rebuild over a different map.
//
// The state machine is header-inline so a framework-free unit test links against
// the test translation unit alone. Production convenience builders live in
// initialization.cpp.
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>

#include "../runtime/config.h"
#include "../runtime/deadline.h"

namespace atlas {

// The complete, immutable artifact published by a successful initialization. It
// is always handed out as shared_ptr<const InitializedContext>, so no consumer
// can mutate it and no partial version is ever visible.
struct InitializedContext {
    const AtlasConfig config;
    const std::uint64_t fingerprint;

    InitializedContext(AtlasConfig config_in, std::uint64_t fingerprint_in)
        : config(config_in), fingerprint(fingerprint_in) {}
};

using ContextHandle = std::shared_ptr<const InitializedContext>;
// A builder returns a COMPLETE handle or throws. A null return is treated as a
// build failure (nothing is published).
using ContextBuilder = std::function<ContextHandle()>;

enum class InitStatus { Ready, TimedOut, BuildFailed };

struct InitOutcome {
    InitStatus status;
    ContextHandle handle;  // non-null iff status == Ready
};

// One initializer instance guards one map/config fingerprint. All shared state is
// touched only under mtx_; the builder runs WITHOUT the lock so waiters can honor
// their deadlines, and only its fully-built result is assigned back under the
// lock -- there is no window in which a partial handle is observable.
class Initializer {
public:
    Initializer() = default;
    Initializer(const Initializer&) = delete;
    Initializer& operator=(const Initializer&) = delete;

    // Get the shared handle, building it once if necessary.
    //
    //   fingerprint  the map/config key; must be identical across all callers of
    //                one initializer (a mismatch throws std::invalid_argument).
    //   builder      constructs the complete immutable context; may throw.
    //   deadline     this caller waits at most until here for an in-flight build.
    //   now_fn       injected clock; production passes steady_now.
    InitOutcome initialize(std::uint64_t fingerprint, const ContextBuilder& builder,
                           AtlasTimePoint deadline,
                           const std::function<AtlasTimePoint()>& now_fn) {
        std::unique_lock<std::mutex> lock(mtx_);
        for (;;) {
            if (has_fingerprint_ && fingerprint_ != fingerprint) {
                throw std::invalid_argument(
                    "Initializer: fingerprint mismatch (one map/config per initializer)");
            }
            switch (phase_) {
                case Phase::Ready:
                    return InitOutcome{InitStatus::Ready, handle_};

                case Phase::Building: {
                    // A build is in flight. Wait, bounded by this caller's own
                    // deadline; an already-passed deadline times out at once and
                    // never observes the still-unbuilt object.
                    if (now_fn() >= deadline) {
                        return InitOutcome{InitStatus::TimedOut, nullptr};
                    }
                    cv_.wait_until(lock, deadline);
                    continue;  // re-check phase (guards against spurious wakeups)
                }

                case Phase::Idle:
                    // Become the sole builder for this fingerprint.
                    phase_ = Phase::Building;
                    has_fingerprint_ = true;
                    fingerprint_ = fingerprint;
                    return run_build(lock, fingerprint, builder);
            }
        }
    }

    bool is_ready() const {
        std::lock_guard<std::mutex> lock(mtx_);
        return phase_ == Phase::Ready;
    }

private:
    enum class Phase { Idle, Building, Ready };

    // Run the builder with the lock RELEASED, then re-acquire to publish. On
    // success the complete handle becomes visible atomically; on failure nothing
    // is published and the phase resets so the next caller retries.
    InitOutcome run_build(std::unique_lock<std::mutex>& lock, std::uint64_t fingerprint,
                          const ContextBuilder& builder) {
        lock.unlock();
        ContextHandle built;
        bool threw = false;
        try {
            built = builder();
        } catch (...) {
            threw = true;
        }
        lock.lock();

        if (threw || !built) {
            phase_ = Phase::Idle;  // keep the fingerprint; a same-key retry is allowed
            cv_.notify_all();
            return InitOutcome{InitStatus::BuildFailed, nullptr};
        }
        handle_ = built;  // complete, immutable, published atomically under the lock
        phase_ = Phase::Ready;
        (void)fingerprint;
        cv_.notify_all();
        return InitOutcome{InitStatus::Ready, handle_};
    }

    mutable std::mutex mtx_;
    std::condition_variable cv_;
    Phase phase_ = Phase::Idle;
    bool has_fingerprint_ = false;
    std::uint64_t fingerprint_ = 0;
    ContextHandle handle_;  // null until Ready
};

}  // namespace atlas
