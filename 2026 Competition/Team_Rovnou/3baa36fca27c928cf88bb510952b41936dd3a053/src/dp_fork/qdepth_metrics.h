#pragma once

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <ostream>
#include <vector>

namespace DPFork::QDepth {

struct Stats {
    int agents = 0;
    int residual_total = 0;
    int residual_min = 0;
    int residual_max = 0;
    int empty_agents = 0;
    int underrun_agents = 0;
    long long underrun_idle_ticks = 0;
    std::vector<unsigned char> underrun_seen;
};

template <typename Action>
inline Stats summarize_residual_depth(
        const std::vector<std::vector<Action>>& staged_actions) {
    Stats stats;
    stats.agents = static_cast<int>(staged_actions.size());
    stats.underrun_seen.assign(staged_actions.size(), 0);
    if (staged_actions.empty()) return stats;
    stats.residual_min = static_cast<int>(staged_actions.front().size());
    for (const auto& q : staged_actions) {
        const int depth = static_cast<int>(q.size());
        stats.residual_total += depth;
        stats.residual_min = std::min(stats.residual_min, depth);
        stats.residual_max = std::max(stats.residual_max, depth);
        if (depth == 0) ++stats.empty_agents;
    }
    return stats;
}

inline void record_underrun(Stats& stats, int agent) {
    ++stats.underrun_idle_ticks;
    if (agent < 0 || agent >= static_cast<int>(stats.underrun_seen.size())) {
        return;
    }
    if (stats.underrun_seen[static_cast<std::size_t>(agent)] == 0) {
        stats.underrun_seen[static_cast<std::size_t>(agent)] = 1;
        ++stats.underrun_agents;
    }
}

inline bool enabled() {
    const char* p = std::getenv("LORR_QDEPTH_LOG");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

inline void emit(std::ostream& out, int tick, const Stats& stats) {
    out << "[QDEPTH] tick=" << tick
        << " agents=" << stats.agents
        << " residual_total=" << stats.residual_total
        << " residual_min=" << stats.residual_min
        << " residual_max=" << stats.residual_max
        << " empty_agents=" << stats.empty_agents
        << " underrun_agents=" << stats.underrun_agents
        << " underrun_idle_ticks=" << stats.underrun_idle_ticks
        << '\n';
}

}  // namespace DPFork::QDepth
