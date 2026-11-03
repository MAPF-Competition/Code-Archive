#ifndef LORR26_PROF_TIMER_H
#define LORR26_PROF_TIMER_H

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <sys/resource.h>
#include <atomic>

namespace LorrProf {

enum class Phase {
    Scheduler,
    Planner,
    PlannerSetup,
    GuidePath,
    Seal,
    PibtRollout,
    RestartRacing,
    Epibt,
    Parsa,
    NbhdLns,
    Hotspot,
    Lns,
    Wlns,
    EnvRestore,
    Executor,
    GuideAstar,   // TIMER1: parallel guide-A* build (splits GuidePath for Amdahl s)
    FrankWolfe,   // TIMER1: serial Frank-Wolfe (GuideAstar+FrankWolfe==GuidePath)
    COUNT
};

enum class Counter {
    PlannedForwardTicks,
    PlannedTurnTicks,
    PlannedWaitTicks,
    ActualForwardTicks,
    ActualTurnTicks,
    ActualWaitTicks,
    SafetyBlockedTicks,
    AdgBlockedTicks,
    DelayBlockedTicks,
    GuidePathsRequired,
    GuidePathsProcessed,
    COUNT
};

inline bool enabled() {
    static const bool on = [] {
        const char* value = std::getenv("LORR_PROF");
        return value != nullptr &&
               (std::strcmp(value, "1") == 0 ||
                std::strcmp(value, "on") == 0 ||
                std::strcmp(value, "true") == 0);
    }();
    return on;
}

inline const char* phase_name(Phase phase) {
    switch (phase) {
        case Phase::Scheduler: return "scheduler";
        case Phase::Planner: return "planner";
        case Phase::PlannerSetup: return "planner_setup";
        case Phase::GuidePath: return "guide_path";
        case Phase::Seal: return "seal";
        case Phase::PibtRollout: return "pibt_rollout";
        case Phase::RestartRacing: return "restart_racing";
        case Phase::Epibt: return "epibt";
        case Phase::Parsa: return "parsa";
        case Phase::NbhdLns: return "nbhd_lns";
        case Phase::Hotspot: return "hotspot";
        case Phase::Lns: return "lns";
        case Phase::Wlns: return "wlns";
        case Phase::EnvRestore: return "env_restore";
        case Phase::Executor: return "executor";
        case Phase::GuideAstar: return "guide_astar";
        case Phase::FrankWolfe: return "frank_wolfe";
        case Phase::COUNT: return "count";
    }
    return "unknown";
}

inline const char* counter_name(Counter counter) {
    switch (counter) {
        case Counter::PlannedForwardTicks: return "planned_forward_ticks";
        case Counter::PlannedTurnTicks: return "planned_turn_ticks";
        case Counter::PlannedWaitTicks: return "planned_wait_ticks";
        case Counter::ActualForwardTicks: return "actual_forward_ticks";
        case Counter::ActualTurnTicks: return "actual_turn_ticks";
        case Counter::ActualWaitTicks: return "actual_wait_ticks";
        case Counter::SafetyBlockedTicks: return "safety_blocked_ticks";
        case Counter::AdgBlockedTicks: return "adg_blocked_ticks";
        case Counter::DelayBlockedTicks: return "delay_blocked_ticks";
        case Counter::GuidePathsRequired: return "guide_paths_required";
        case Counter::GuidePathsProcessed: return "guide_paths_processed";
        case Counter::COUNT: return "count";
    }
    return "unknown";
}

inline std::mutex& log_mutex() {
    static std::mutex mutex;
    return mutex;
}

// One timed phase occurrence. Records are BUFFERED in memory during the run and
// flushed in a single batch at process exit (see flush_ticks). This keeps the
// deadline-bounded planner loop free of per-phase stderr syscalls -- the
// observer effect that would otherwise depress the profiled run's throughput
// vs the unprofiled production run. push_back under the (uncontended on the
// single-threaded path) mutex is ~ns; the at-exit flush emits the SAME
// [PROF_TICK] lines so downstream parsing (analyze_run.py) is unchanged.
struct TickRecord {
    int tick;
    Phase phase;
    long long us;
};

inline std::vector<TickRecord>& tick_buffer() {
    static std::vector<TickRecord> buffer;
    return buffer;
}

inline std::atomic<long long>& counter_slot(Counter counter) {
    static std::atomic<long long> counters[static_cast<int>(Counter::COUNT)] = {};
    return counters[static_cast<int>(counter)];
}

inline void inc(Counter counter, long long n = 1) {
    if (!enabled()) return;
    counter_slot(counter).fetch_add(n, std::memory_order_relaxed);
}

struct ScopedPhase {
    using Clock = std::chrono::steady_clock;

    Phase phase;
    int tick;
    bool active;
    Clock::time_point start;

    ScopedPhase(Phase phase_in, int tick_in)
        : phase(phase_in), tick(tick_in), active(enabled()) {
        if (active) start = Clock::now();
    }

    ~ScopedPhase() {
        if (!active) return;
        // Measure BEFORE taking the lock so the recorded time excludes the
        // (tiny) buffer-append cost. No stderr I/O here -- just an in-memory
        // append; the batch is written once at exit by flush_ticks().
        const long long us =
            std::chrono::duration_cast<std::chrono::microseconds>(
                Clock::now() - start).count();
        std::lock_guard<std::mutex> lock(log_mutex());
        tick_buffer().push_back(TickRecord{tick, phase, us});
    }
};

// Emit every buffered phase record as a [PROF_TICK] line. Called once at
// process exit (from log_process_summary) -- OUTSIDE the timed planner loop,
// so the per-line fprintf cost never perturbs the measurement. Format is
// identical to the previous inline emit, so analyze_run.py needs no change.
inline void flush_ticks() {
    if (!enabled()) return;
    std::lock_guard<std::mutex> lock(log_mutex());
    auto& buffer = tick_buffer();
    for (const TickRecord& record : buffer) {
        std::fprintf(stderr,
                     "[PROF_TICK] tick=%d phase=%s us=%lld ms=%.3f\n",
                     record.tick, phase_name(record.phase), record.us,
                     static_cast<double>(record.us) / 1000.0);
    }
    buffer.clear();
}

inline long long current_thread_count() {
#if defined(__linux__)
    std::ifstream status("/proc/self/status");
    std::string key;
    while (status >> key) {
        if (key == "Threads:") {
            long long threads = 0;
            status >> threads;
            return threads;
        }
        std::string rest;
        std::getline(status, rest);
    }
#endif
    return 0;
}

inline long rss_kb_from_rusage(const struct rusage& usage) {
#if defined(__APPLE__) && defined(__MACH__)
    // macOS reports ru_maxrss in bytes; Linux reports it in kilobytes.
    return static_cast<long>((usage.ru_maxrss + 1023) / 1024);
#else
    return usage.ru_maxrss;
#endif
}

// PROCESS-EXIT HOOKS -- THE ONLY PLACE AN END-OF-RUN SUMMARY CAN STAND.
//
// src/driver.cpp:241 terminates with POSIX _exit(0), which skips std::atexit AND every static
// destructor. A controller therefore has no end-of-run callback at all, which is why its ledgers
// are emitted on a periodic heartbeat -- and a heartbeat's LAST beat is not the end of the run.
// Measured: Atlas prints its ledgers every 32 planning windows, an episode runs 300, so the final
// snapshot is taken at window 288 and the last ~4.33% of the fleet-episode is never reported. The
// evidence pipeline files that snapshot as an episode total.
//
// log_process_summary() is the last thing the driver calls (src/driver.cpp:237), after simulate()
// has joined the planner thread and saveResults() has written the run JSON. These hooks run there.
//
// THEY RUN BEFORE enabled(). That gate is `getenv("LORR_PROF")`, which no evidence run sets; a
// summary behind it would be inert in exactly the runs that matter. A controller's conservation
// ledger is not profiling and must not depend on a profiling switch.
inline std::vector<std::function<void()>>& exit_hooks() {
    static std::vector<std::function<void()>> hooks;
    return hooks;
}

inline void on_process_exit(std::function<void()> hook) {
    exit_hooks().push_back(std::move(hook));
}

inline void log_process_summary() {
    // Once, and only once: a duplicated final block would make the evidence parsers' `tail -1`
    // read a ledger twice and call it a total, which looks correct and is not.
    {
        std::vector<std::function<void()>> hooks;
        hooks.swap(exit_hooks());
        for (const std::function<void()>& hook : hooks) hook();
    }
    if (!enabled()) return;
    flush_ticks();  // drain the buffered [PROF_TICK] records first (batch I/O)
    struct rusage usage;
    std::memset(&usage, 0, sizeof(usage));
    getrusage(RUSAGE_SELF, &usage);
    const long long user_ms =
        static_cast<long long>(usage.ru_utime.tv_sec) * 1000LL +
        usage.ru_utime.tv_usec / 1000LL;
    const long long sys_ms =
        static_cast<long long>(usage.ru_stime.tv_sec) * 1000LL +
        usage.ru_stime.tv_usec / 1000LL;
    const unsigned int hw_threads = std::thread::hardware_concurrency();
    std::lock_guard<std::mutex> lock(log_mutex());
    for (int i = 0; i < static_cast<int>(Counter::COUNT); ++i) {
        const Counter counter = static_cast<Counter>(i);
        std::fprintf(stderr, "[PROF_COUNTER] name=%s value=%lld\n",
                     counter_name(counter),
                     counter_slot(counter).load(std::memory_order_relaxed));
    }
    std::fprintf(stderr,
                 "[PROF_PROCESS] hw_threads=%u threads=%lld user_ms=%lld "
                 "sys_ms=%lld rss_kb=%ld\n",
                 hw_threads, current_thread_count(), user_ms, sys_ms,
                 rss_kb_from_rusage(usage));
}

}  // namespace LorrProf

#endif
