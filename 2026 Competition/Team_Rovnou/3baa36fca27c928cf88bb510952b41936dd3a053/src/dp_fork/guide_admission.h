#pragma once

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <ostream>
#include <vector>

namespace DPFork::GuideAdmission {

inline bool on_token(const char* p) {
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

inline bool off_token(const char* p) {
    return p != nullptr && (std::strcmp(p, "off") == 0 ||
                            std::strcmp(p, "0") == 0);
}

inline bool stuck_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GUIDE_ADMIT");
        return p != nullptr && std::strcmp(p, "stuck") == 0;
    }();
    return v;
}

inline bool& admit_fill_map_default() {
    static bool v = false;
    return v;
}

inline bool admit_fill_enabled(bool guide_share_active) {
    const char* p = std::getenv("LORR_GUIDE_ADMIT_FILL");
    if (on_token(p)) return true;
    if (off_token(p)) return false;
    return guide_share_active && admit_fill_map_default();
}

inline bool admit_fill_enabled() {
    return admit_fill_enabled(/*guide_share_active=*/true);
}

struct Observation {
    bool sampled = false;
    bool positive = false;
    bool plateau = false;
    int progress = 0;
};

struct EpisodeProgress {
    long long fleet_progress = 0;
    int gradient_carried = 0;
    int plateau_agents = 0;
    int samples = 0;
};

class ProgressTracker {
public:
    explicit ProgressTracker(int agents = 0) { resize(agents); }

    void resize(int agents) {
        if (agents <= 0) return;
        entries_.resize(static_cast<std::size_t>(agents));
    }

    Observation observe(int agent, int goal, int h_now, bool excluded) {
        if (agent < 0 || h_now < 0 || excluded) return Observation{};
        if (agent >= static_cast<int>(entries_.size())) resize(agent + 1);
        Entry& e = entries_[static_cast<std::size_t>(agent)];
        if (e.goal != goal || e.last_h < 0) {
            e.goal = goal;
            e.last_h = h_now;
            e.stuck_score = 0;
            return Observation{true, false, false, 0};
        }

        const int delta = e.last_h - h_now;
        e.last_h = h_now;
        if (delta > 0) {
            e.stuck_score = 0;
            return Observation{true, true, false, delta};
        }
        ++e.stuck_score;
        return Observation{true, false, true, 0};
    }

    int score(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(entries_.size())) return 0;
        return entries_[static_cast<std::size_t>(agent)].stuck_score;
    }

    int last_h(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(entries_.size())) return -1;
        return entries_[static_cast<std::size_t>(agent)].last_h;
    }

    int last_goal(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(entries_.size())) return -1;
        return entries_[static_cast<std::size_t>(agent)].goal;
    }

    void set_score_for_test(int agent, int score_value) {
        if (agent < 0) return;
        if (agent >= static_cast<int>(entries_.size())) resize(agent + 1);
        entries_[static_cast<std::size_t>(agent)].stuck_score = score_value;
    }

private:
    struct Entry {
        int goal = -1;
        int last_h = -1;
        int stuck_score = 0;
    };

    std::vector<Entry> entries_;
};

inline std::vector<int> fill_to_deadline_order(
    const std::vector<int>& quota_order,
    const std::vector<bool>& require) {
    std::vector<unsigned char> seen(require.size(), 0);
    std::vector<int> out;
    out.reserve(require.size());
    for (int agent : quota_order) {
        if (agent < 0 || agent >= static_cast<int>(require.size()) ||
            !require[static_cast<std::size_t>(agent)]) {
            continue;
        }
        seen[static_cast<std::size_t>(agent)] = 1;
        out.push_back(agent);
    }
    for (int agent = 0; agent < static_cast<int>(require.size()); ++agent) {
        if (require[static_cast<std::size_t>(agent)] &&
            !seen[static_cast<std::size_t>(agent)]) {
            out.push_back(agent);
        }
    }
    return out;
}

inline std::vector<int> rank_stuck_first(const std::vector<int>& base_order,
                                         const std::vector<bool>& require,
                                         const ProgressTracker& tracker) {
    std::vector<int> out = fill_to_deadline_order(base_order, require);
    std::stable_sort(out.begin(), out.end(),
                     [&](int a, int b) {
                         return tracker.score(a) > tracker.score(b);
                     });
    return out;
}

inline std::vector<int> admission_order(const std::vector<int>& quota_order,
                                        const std::vector<bool>& require,
                                        bool fill_to_deadline) {
    if (!fill_to_deadline) return quota_order;
    return fill_to_deadline_order(quota_order, require);
}

inline bool prog_log_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PROG_LOG");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline int anti_osc_penalty(int candidate_loc, int last_loc) {
    return last_loc >= 0 && candidate_loc == last_loc ? 1 : 0;
}

inline bool anti_osc_prefers(int a_loc, int b_loc, int last_loc) {
    return anti_osc_penalty(a_loc, last_loc) <
           anti_osc_penalty(b_loc, last_loc);
}

inline void emit_prog(std::ostream& out,
                      int tick,
                      const EpisodeProgress& progress) {
    out << "[PROG]"
        << " tick=" << tick
        << " fleet_progress=" << progress.fleet_progress
        << " gradient_carried=" << progress.gradient_carried
        << " plateau_agents=" << progress.plateau_agents
        << " samples=" << progress.samples
        << '\n';
}

}  // namespace DPFork::GuideAdmission
