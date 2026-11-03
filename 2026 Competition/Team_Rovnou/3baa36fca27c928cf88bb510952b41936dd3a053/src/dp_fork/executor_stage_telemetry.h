#pragma once

#include <atomic>
#include <cstdio>

#include "../../inc/ProfTimer.h"

namespace DPFork::ExecutorStageTelemetry {

struct Snapshot {
    long long calls = 0;
    long long accepted = 0;

    long long fallbacks() const {
        return calls - accepted;
    }
};

inline std::atomic<long long>& call_count() {
    static std::atomic<long long> count{0};
    return count;
}

inline std::atomic<long long>& accepted_count() {
    static std::atomic<long long> count{0};
    return count;
}

inline Snapshot snapshot() {
    return {
        call_count().load(std::memory_order_relaxed),
        accepted_count().load(std::memory_order_relaxed),
    };
}

inline void record_call() {
    call_count().fetch_add(1, std::memory_order_relaxed);
}

inline void record_accepted() {
    accepted_count().fetch_add(1, std::memory_order_relaxed);
}

inline void initialize(bool enabled) {
    if (!enabled) return;
    static const bool registered = [] {
        LorrProf::on_process_exit([] {
            const Snapshot final = snapshot();
            std::fprintf(stderr,
                         "[EXEC_STAGE_KERNEL] calls=%lld accepted=%lld "
                         "fallbacks=%lld\n",
                         final.calls, final.accepted, final.fallbacks());
        });
        return true;
    }();
    (void)registered;
}

}  // namespace DPFork::ExecutorStageTelemetry
