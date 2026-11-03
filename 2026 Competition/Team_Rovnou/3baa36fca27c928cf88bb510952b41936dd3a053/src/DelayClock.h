#pragma once

// Cross-thread freeze bookkeeping for the 2026 stochastic delay model.
//
// The executor's next_command runs on the MAIN simulation thread every tick
// and sees true agent states (delay.inDelay); the planner and scheduler run
// on a worker thread that is only synced at episode boundaries
// (CompetitionSystem launches Entry::compute while the simulator keeps
// ticking). This module lets the per-tick side record freeze streaks and
// the episode side read them — hence atomics, relaxed ordering (counters
// are advisory heuristics, not synchronization).
//
// The framework only exposes WHETHER an agent is currently delayed, never
// the remaining duration; expected_remaining() estimates it from the
// instance's duration range (State.delay.minDelay/maxDelay) and the
// observed streak length, assuming a uniform duration model. For gaussian
// instances the uniform estimate is still a usable upper-bias proxy.
//
// Pure logic, no framework headers — unit tested by
// tests/delay_clock_test.cpp.

#include <atomic>
#include <memory>

namespace DelayClock {

// Streaks at or above this are "long frozen": treat the agent as a
// temporary obstacle / reassignment candidate. Standard-profile delays
// (1-8 ticks merged) stay below; official high-magnitude freezes (50-200
// ticks) trip it within their first 8 ticks.
constexpr int kFrozenThresholdTicks = 8;

struct Store {
    std::unique_ptr<std::atomic<int>[]> frozen;
    int n = 0;
};

inline Store& store() {
    static Store s;
    return s;
}

inline void init(int num_agents) {
    Store& s = store();
    s.frozen.reset(new std::atomic<int>[num_agents]);
    for (int i = 0; i < num_agents; ++i) {
        s.frozen[i].store(0, std::memory_order_relaxed);
    }
    s.n = num_agents;
}

inline void observe(int agent, bool in_delay) {
    Store& s = store();
    if (agent < 0 || agent >= s.n) return;
    if (in_delay) {
        s.frozen[agent].fetch_add(1, std::memory_order_relaxed);
    } else {
        s.frozen[agent].store(0, std::memory_order_relaxed);
    }
}

inline int frozen_ticks(int agent) {
    Store& s = store();
    if (agent < 0 || agent >= s.n) return 0;
    return s.frozen[agent].load(std::memory_order_relaxed);
}

inline bool long_frozen(int agent) {
    return frozen_ticks(agent) >= kFrozenThresholdTicks;
}

// E[remaining | elapsed] for duration ~ U[dmin, dmax]:
//   elapsed < dmin : (dmin+dmax)/2 - elapsed   (mean total minus elapsed)
//   elapsed >= dmin: (dmax - elapsed) / 2      (survivor uniform on [e,dmax])
// Floored at 1 so callers can divide / penalize safely.
inline int expected_remaining(int elapsed, int dmin, int dmax) {
    if (dmin <= 0 || dmax < dmin) return 1;
    long long rem;
    if (elapsed < dmin) {
        rem = (static_cast<long long>(dmin) + dmax) / 2 - elapsed;
    } else {
        rem = (static_cast<long long>(dmax) - elapsed) / 2;
    }
    return rem < 1 ? 1 : static_cast<int>(rem);
}

}  // namespace DelayClock
