#pragma once

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <ostream>

namespace DPFork::OpGenShadow {

struct WindowContract {
    int ticks_per_slot_ms = 1;
    int commit_slots = 1;
    int horizon_slots = 5;
    int margin_slots = 1;
};

struct Stats {
    int tick = 0;
    int agents = 0;
    WindowContract contract;
    long long wall_ms = 0;
    int would_commit = 0;
    bool deadline_miss = false;
    int diverged_agents = 0;
};

inline int ceil_div_positive(int num, int den) {
    num = std::max(0, num);
    den = std::max(1, den);
    return (num + den - 1) / den;
}

inline WindowContract compute_window_contract(int min_comm_ms,
                                              int action_time_ms,
                                              int max_counter,
                                              int margin_slots) {
    WindowContract c;
    c.ticks_per_slot_ms =
        std::max(1, action_time_ms) * std::max(1, max_counter);
    c.margin_slots = std::max(0, margin_slots);
    c.commit_slots =
        std::max(1, ceil_div_positive(min_comm_ms, c.ticks_per_slot_ms)) +
        c.margin_slots;
    c.horizon_slots = std::max(5, c.commit_slots);
    return c;
}

inline bool enabled() {
    const char* p = std::getenv("LORR_OPGEN_SHADOW");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

inline int margin_slots() {
    const char* p = std::getenv("LORR_OPGEN_MARGIN");
    if (p == nullptr || *p == '\0') return 1;
    const int v = std::atoi(p);
    return std::max(0, std::min(2, v));
}

inline void emit(std::ostream& out, const Stats& stats) {
    out << "[OPGEN_SHADOW] tick=" << stats.tick
        << " agents=" << stats.agents
        << " ticks_per_slot_ms=" << stats.contract.ticks_per_slot_ms
        << " commit_slots=" << stats.contract.commit_slots
        << " horizon_slots=" << stats.contract.horizon_slots
        << " margin_slots=" << stats.contract.margin_slots
        << " wall_ms=" << stats.wall_ms
        << " would_commit=" << stats.would_commit
        << " deadline_miss=" << (stats.deadline_miss ? 1 : 0)
        << " diverged_agents=" << stats.diverged_agents
        << '\n';
}

}  // namespace DPFork::OpGenShadow
