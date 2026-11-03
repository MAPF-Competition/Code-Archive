#pragma once

// I3: per-episode delay snapshot shared by the forked planner's components
// (planner.cpp rebuilds it at episode setup; pibt.cpp and search.cpp read).
//
// LLLG-derived core insight (Arita & Okumura, arXiv:2605.16855): the
// planning window (~10-20 ticks) is far shorter than official freeze
// durations (50-200 ticks), so a long-frozen agent is effectively a static
// obstacle for the whole window. We implement that as SOFT costs — capped,
// never infinite — so one-cell corridors cannot be logically disconnected.
//
// Knobs:
//   LORR_PLANNER_DELAY=off  disable frozen-cell penalties + non-pushable
//   LORR_ROT_RANK=off       disable MAWPF-style rotation-aware ranking
//                           (Nagai & Okumura, arXiv:2605.15799: rotations
//                           cost real steps; LoRR macro actions are the
//                           V_max=1, T_rot=1 special case)

#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace DelayState {

inline std::vector<int> cell_penalty;   // map-sized; >0 = long-frozen body
inline std::vector<char> agent_frozen;  // per-agent long-frozen flag
inline bool enabled = false;            // rebuilt each episode

// Soft-cost cap: ~2x the longest expected detour value; finite so corridors
// stay passable when no alternative exists.
constexpr int kMaxFrozenPenalty = 600;
constexpr int kPenaltyPerRemainingTick = 3;

// DEFAULT OFF since the 2026-06-11 knob-verified ablation: additive
// penalties in TICK units were injected into CELL-unit heuristics
// (cell_penalty ~375 vs h ~tens; rot bonus 0-2 overriding real h
// differences), measuring -23.3% at high delay (I3) and -5.5% at
// standard (rot_rank), both significant. Re-enable via LORR_*=on after
// re-tuning to EPIBT-style tie-break form. Evaluation cannot set env,
// so OFF is the shipped behavior.
inline bool planner_delay_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PLANNER_DELAY");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline bool& rot_rank_map_default() {
    static bool v = false;
    return v;
}

inline bool rot_rank_enabled() {
    static const int env_override = [] {
        const char* p = std::getenv("LORR_ROT_RANK");
        if (p == nullptr || *p == '\0') return -1;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return 0;
        return -1;
    }();
    if (env_override >= 0) return env_override == 1;
    return rot_rank_map_default();
}

// LORR_ROT_W (default 1 == IDENTITY): multiplier on the rot_rank rotation
// penalty in PIBT successor ranking (src/dp_fork/pibt.cpp). Lets a maze A/B
// sweep how hard turns are de-prioritized without touching the gate. Read once;
// unset/non-positive/garbage => 1 (the shipped behavior is unchanged). Value
// knob with no banner token (same idiom as LORR_CONG_W): bench.sh -e passthrough,
// not banner-verified. To disable the rotation term entirely use LORR_ROT_RANK=off,
// not this multiplier.
inline int rot_weight() {
    static const int w = [] {
        const char* p = std::getenv("LORR_ROT_W");
        if (p == nullptr || *p == '\0') return 1;
        const int v = std::atoi(p);
        return v > 0 ? v : 1;
    }();
    return w;
}

inline int penalty_at(int loc) {
    if (!enabled || loc < 0 || loc >= static_cast<int>(cell_penalty.size()))
        return 0;
    return cell_penalty[loc];
}

inline bool is_frozen_agent(int agent) {
    return enabled && agent >= 0 &&
           agent < static_cast<int>(agent_frozen.size()) &&
           agent_frozen[agent] != 0;
}

}  // namespace DelayState
}  // namespace DPFork
