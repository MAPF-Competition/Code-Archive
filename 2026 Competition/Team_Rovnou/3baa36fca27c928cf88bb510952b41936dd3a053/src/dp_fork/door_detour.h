#pragma once

// DOOR-DETOUR, room-default with an explicit env override. The gate owns the
// room-only,
// executor-causal door-service recovery wired in planner.cpp. It observes
// several committed boundaries and, after persistent low service, maintains an
// 512-step direction lease. The old additive PIBT penalty remains
// below only as an exact-zero compatibility seam for the four-point knob.

#include <cstdlib>
#include <cstring>

namespace DPFork {
namespace DoorDetour {

inline bool& map_default() {
    static bool enabled_for_map = false;
    return enabled_for_map;
}

inline int parse_override(const char* value) {
    if (value == nullptr) return -1;
    if (std::strcmp(value, "on") == 0 || std::strcmp(value, "1") == 0) {
        return 1;
    }
    if (std::strcmp(value, "off") == 0 || std::strcmp(value, "0") == 0) {
        return 0;
    }
    return -1;
}

inline bool resolve(int override_value, bool default_value) {
    return override_value >= 0 ? override_value > 0 : default_value;
}

inline bool enabled() {
    return resolve(parse_override(std::getenv("LORR_DOOR_DETOUR")),
                   map_default());
}

// Weight multiplier (LORR_DOOR_DETOUR_W, default 1 = identity on the I3 base).
inline int weight() {
    static const int w = [] {
        const char* p = std::getenv("LORR_DOOR_DETOUR_W");
        const int v = p != nullptr ? std::atoi(p) : 1;
        return v > 0 ? v : 1;
    }();
    return w;
}

// Minimum blocker-chain length before the detour fires (selectivity #2).
inline constexpr int kChainMin = 2;

inline constexpr bool legacy_penalty_enabled() { return false; }

// Legacy additive selectivity hook. The experiment showed that penalizing a
// successor cannot solve a single-door queue, so LORR_DOOR_DETOUR now controls
// the executor-causal phased recovery instead. Keep this hook as an exact no-op
// while old call sites and the four-point gate contract remain compatible.
inline int penalty(bool is_door, int chain_len, int freeze_scope, int w) {
    if (!is_door) return 0;
    (void)chain_len;
    (void)freeze_scope;
    (void)w;
    return 0;
}

}  // namespace DoorDetour
}  // namespace DPFork
