#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <ostream>
#include <unordered_set>
#include <vector>

namespace DPFork::RoutingSupply {

struct DemandStats {
    int required = 0;
    int unique_goals = 0;
    int duplicate_requests = 0;

    int reuse_per_mille() const {
        if (unique_goals <= 0) return 0;
        return static_cast<int>(
            (static_cast<long long>(required) * 1000LL) / unique_goals);
    }

    int dedup_savings_per_mille() const {
        if (required <= 0) return 0;
        return static_cast<int>(
            (static_cast<long long>(duplicate_requests) * 1000LL) / required);
    }
};

struct AdmissionStats {
    int admitted_stuck = 0;
    int admitted_backlog = 0;
    int gradient_carried = 0;
};

inline int supply_per_mille(int processed, int required) {
    if (required <= 0) return 0;
    return static_cast<int>(
        (static_cast<long long>(processed) * 1000LL) / required);
}

inline DemandStats measure_demand(const std::vector<bool>& require,
                                  const std::vector<int>& tasks) {
    const std::size_t n = std::min(require.size(), tasks.size());
    std::unordered_set<int> goals;
    goals.reserve(n);
    int required = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!require[i]) continue;
        ++required;
        goals.insert(tasks[i]);
    }
    const int unique_goals = static_cast<int>(goals.size());
    return DemandStats{
        required,
        unique_goals,
        std::max(0, required - unique_goals),
    };
}

inline bool log_enabled() {
    static const bool enabled = [] {
        const char* p = std::getenv("LORR_ROUTE_SUPPLY_LOG");
        if (p == nullptr) p = std::getenv("LORR_GUIDE_LOG");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return enabled;
}

inline void emit_log(std::ostream& out,
                     int tick,
                     const DemandStats& stats,
                     int processed,
                     int valid,
                     bool cap_active,
                     bool deadline,
                     bool h0,
                     const AdmissionStats& admission = AdmissionStats{}) {
    out << "[ROUTE_SUPPLY]"
        << " tick=" << tick
        << " required=" << stats.required
        << " unique_goal=" << stats.unique_goals
        << " duplicate=" << stats.duplicate_requests
        << " reuse_pm=" << stats.reuse_per_mille()
        << " dedup_save_pm=" << stats.dedup_savings_per_mille()
        << " processed=" << processed
        << " supply_pm=" << supply_per_mille(processed, stats.required)
        << " valid=" << valid
        << " admitted_stuck=" << admission.admitted_stuck
        << " admitted_backlog=" << admission.admitted_backlog
        << " gradient_carried=" << admission.gradient_carried
        << " cap_active=" << (cap_active ? 1 : 0)
        << " deadline=" << (deadline ? 1 : 0)
        << " h0=" << (h0 ? 1 : 0)
        << '\n';
}

}  // namespace DPFork::RoutingSupply
