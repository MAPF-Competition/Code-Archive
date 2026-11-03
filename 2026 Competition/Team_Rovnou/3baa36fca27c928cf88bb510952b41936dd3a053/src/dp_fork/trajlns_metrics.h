#pragma once
// TrajLNS instrumentation, dp_fork-OWNED (2026-07-03 hotfix).
//
// HARD RULE (submission 6a468802 compile failure): the eval server
// OVERWRITES default_planner/* with the organizers' pristine copies before
// compiling. Any dp_fork reference to members we add there breaks the eval
// build even though it compiles locally. So the S0a additions (metrics
// struct + base_flow) live HERE as dp_fork singletons instead of TrajLNS
// members. runtime_tuning_guard pins default_planner/TrajLNS.h clean.
#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <ostream>

namespace DPFork::TrajMetrics {

struct Stats {
    long long add_us = 0, remove_us = 0, update_dist_us = 0;
    long long heuristic_lazy_fill_us = 0;
    long long add_max_us = 0, remove_max_us = 0, update_dist_max_us = 0;
    int add_count = 0, remove_count = 0, update_dist_count = 0;
    int heuristic_lazy_fills = 0;
    long long dist2path_truncations = 0;
    std::size_t traj_dists_entries_highwater = 0;
    std::size_t heuristic_entries_highwater = 0;

    void reset_episode() { *this = Stats{}; }
    void record_add_traj_us(long long us) {
        add_us += us; ++add_count; add_max_us = std::max(add_max_us, us);
    }
    void record_remove_traj_us(long long us) {
        remove_us += us; ++remove_count;
        remove_max_us = std::max(remove_max_us, us);
    }
    void record_update_dist_2_path_us(long long us) {
        update_dist_us += us; ++update_dist_count;
        update_dist_max_us = std::max(update_dist_max_us, us);
    }
    void record_heuristic_lazy_fill_us(long long us) {
        heuristic_lazy_fill_us += us; ++heuristic_lazy_fills;
    }
    void record_dist2path_truncation() { ++dist2path_truncations; }
    void observe_traj_dists_entries(std::size_t n) {
        traj_dists_entries_highwater =
            std::max(traj_dists_entries_highwater, n);
    }
    void observe_heuristic_entries(std::size_t n) {
        heuristic_entries_highwater = std::max(heuristic_entries_highwater, n);
    }
};

inline Stats& store() {
    static Stats s;
    return s;
}

inline bool enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_TRAJLNS_METRICS");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

inline void emit(std::ostream& out, int tick, const Stats& m) {
    out << "[TRAJLNS] tick=" << tick
        << " add_us=" << m.add_us << " add_n=" << m.add_count
        << " add_max_us=" << m.add_max_us
        << " rm_us=" << m.remove_us << " rm_n=" << m.remove_count
        << " rm_max_us=" << m.remove_max_us
        << " upd_us=" << m.update_dist_us << " upd_n=" << m.update_dist_count
        << " upd_max_us=" << m.update_dist_max_us
        << " hfill_us=" << m.heuristic_lazy_fill_us
        << " hfill_n=" << m.heuristic_lazy_fills
        << " d2p_trunc=" << m.dist2path_truncations
        << " tdist_hw=" << m.traj_dists_entries_highwater
        << " heur_hw=" << m.heuristic_entries_highwater << '\n';
}

}  // namespace DPFork::TrajMetrics
