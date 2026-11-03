// Guide-path budget policy.
//
// This is opt-in because the 2026-06-25 remote A/B on orz and iron_mini reduced
// wall time but also reduced task throughput. Keep the policy available for
// probes, but preserve the measured default path.
#pragma once

#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <climits>

namespace DPFork::GuideBudget {

constexpr int kGuideCapWarmCoveragePermille = 900;

struct RefreshDecision {
    bool require_rebuild;
    bool clear_idle_guide;
    bool bypass_stale_rank;
};

inline bool on_token(const char* p) {
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

inline bool off_token(const char* p) {
    return p != nullptr && (std::strcmp(p, "off") == 0 ||
                            std::strcmp(p, "0") == 0);
}

inline bool skip_idle_guide_enabled(bool /*large_map*/) {
    const char* p = std::getenv("LORR_SKIP_IDLE_GUIDE");
    if (on_token(p)) return true;
    if (off_token(p)) return false;
    return false;
}

inline bool stale_guide_bypass_enabled() {
    const char* p = std::getenv("LORR_STALE_GUIDE_BYPASS");
    if (on_token(p)) return true;
    if (off_token(p)) return false;
    return false;
}

inline int guide_ms_cap() {
    const char* raw = std::getenv("LORR_GUIDE_MS");
    if (raw == nullptr || *raw == '\0') return -1;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(raw, &end, 10);
    if (errno != 0 || end == raw || *end != '\0') return -1;
    if (value < 0) return -1;
    if (value > INT_MAX) return INT_MAX;
    return static_cast<int>(value);
}

inline bool guide_ms_cap_active(int guide_ms,
                                int valid_guides,
                                int total_agents) {
    if (guide_ms < 0) return false;
    if (total_agents <= 0) return true;
    if (valid_guides < 0) valid_guides = 0;
    if (valid_guides > total_agents) valid_guides = total_agents;
    return valid_guides * 1000 >=
           total_agents * kGuideCapWarmCoveragePermille;
}

inline RefreshDecision decide_refresh(bool skip_idle_guide,
                                      bool stale_guide_bypass,
                                      bool has_real_task,
                                      bool has_guide_path,
                                      bool guide_ends_at_task,
                                      bool guide_hits_big_frozen) {
    if (skip_idle_guide && !has_real_task) {
        return {false, has_guide_path, false};
    }
    const bool bypass_stale_rank =
        stale_guide_bypass && has_real_task && has_guide_path &&
        !guide_ends_at_task;
    return {!has_guide_path || !guide_ends_at_task || guide_hits_big_frozen,
            false, bypass_stale_rank};
}

}  // namespace DPFork::GuideBudget
