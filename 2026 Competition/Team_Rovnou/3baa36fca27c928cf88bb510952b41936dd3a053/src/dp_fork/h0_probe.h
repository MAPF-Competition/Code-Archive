#pragma once
// S1-M0-2 probe knobs (docs/PLANNER_REWRITE_DESIGN.md, time-scale ruling):
// LORR_ALT unseals ALT gradient queries at iron scale (landmarks are built
// there; alt_queries_enabled()'s exact-table-limit gate blocked queries and
// left the guide-starved majority on Manhattan). LORR_H0 additionally skips
// the guide A*+FW phase entirely = the S1 decision-loop lower bound
// (gradient + PIBT only). Both cached-static, default OFF.
#include <cstdlib>
#include <cstring>

namespace DPFork::H0Probe {

inline bool env_on(const char* name) {
    const char* p = std::getenv(name);
    return p != nullptr &&
           (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

inline bool h0_enabled() {
    static const bool e = env_on("LORR_H0");
    return e;
}

// ALT unseal: explicit LORR_ALT=on, or implied by H0 (without trajs the
// fallback would otherwise be Manhattan-blind on game terrain).
inline bool alt_override() {
    static const bool e = env_on("LORR_ALT") || h0_enabled();
    return e;
}

inline bool anti_osc_enabled() {
    static const bool e = env_on("LORR_ANTI_OSC");
    return e;
}

// Three-state LORR_ALT: 1 = force on, 0 = force off (A/B kill switch that
// beats the per-map pin), -1 = unset (map_config alt_fallback decides).
inline int alt_env_tristate() {
    static const int v = [] {
        const char* p = std::getenv("LORR_ALT");
        if (p == nullptr) return -1;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return 0;
        return -1;
    }();
    return v;
}

}  // namespace DPFork::H0Probe
