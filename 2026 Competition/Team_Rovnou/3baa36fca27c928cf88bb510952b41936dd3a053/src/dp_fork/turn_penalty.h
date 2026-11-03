#pragma once
// ============================================================================
// LORR_TURN_W — Stage-1 guide-A* TURN penalty.
//
// The Stage-1 guide path (src/dp_fork/search.cpp astar) prices a direction
// change at ZERO g-cost today: a turn only nudges the `tie_breaker` by 0.1,
// the LAST key in cmp_less_of, consulted only after op_flow + all_vertex_flow +
// f all tie. So equal-length guide paths may zigzag freely, and Stage-2 PIBT
// (with the shipped rot_rank, +25.75 tasks on maze) then PAYS real rotation
// ticks to FOLLOW those crooked paths. On the maze production run rotation is
// ~17% of agent-ticks (action-ledger measurement) — much of it inherited from
// crooked guide paths that rot_rank cannot straighten (it only fixes the 1-step
// local choice, not the global route).
//
// This knob adds `weight()` to the guide-A* edge g-cost on every turn, so the
// GLOBAL guide path itself prefers straighter routes. It enters g -> f -> the
// primary op_flow+all_vertex_flow+f key, actually bending the path (unlike the
// tie_breaker). Admissibility holds for any weight >= 0: the DistOracle/Manhattan
// h ignores orientation, so it stays an underestimate of the turn-aware cost.
//
// The per-map default ships only where measured. Unset env inherits
// map_default_w(); LORR_TURN_W=<positive> overrides the dose; LORR_TURN_W=0/off
// is the kill switch. Default map_default_w()==0 keeps unknown maps behavior-
// identity (the `if (turn_w > 0)` guard in search.cpp is never taken).
//
// Validation (remote DEV, 2026-07-02):
//   random: LORR_TURN_W=2, 3000t x 12 seeds, +52.25 tasks, CI [+45.84,+58.66]
//   maze:   LORR_TURN_W=2, 3000t x 12 seeds, neutral, CI crosses 0
//
// Same three-state-less value-knob idiom as LORR_CONG_W: read once from env,
// bench.sh -e passthrough, NOT banner-printed, NOT in verify_knobs (a value
// knob with no banner token is trusted, not verified).
// ============================================================================

#include <cstdlib>
#include <cstring>

namespace DPFork {
namespace TurnPenalty {

inline int& map_default_w() {
    static int w = 0;
    return w;
}

// Per-turn g-cost added to the Stage-1 guide A* (search.cpp). The env override
// is read once; the map default is read live after scheduler/planner init.
inline int weight() {
    static const int env_override = [] {
        const char* p = std::getenv("LORR_TURN_W");
        if (p == nullptr || *p == '\0') return -1;  // unset -> map default
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return 0;
        char* end = nullptr;
        const long v = std::strtol(p, &end, 10);
        if (end != p && *end == '\0') return v > 0 ? static_cast<int>(v) : 0;
        return -1;  // invalid -> map default
    }();
    if (env_override >= 0) return env_override;
    return map_default_w();
}

}  // namespace TurnPenalty
}  // namespace DPFork
