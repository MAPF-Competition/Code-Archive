#pragma once
// ============================================================================
// LIVE CONGESTION COUNTER (LORR_CONG, default OFF — R3).
//
// The six-team meta's replacement for dynamic flow guidance (the NCD-MIPT
// form): a dense per-cell occupancy counter over the first K steps of the
// agents' CURRENT planned paths, added to PIBT successor ranking as
// W * count. Three of the top teams abandoned Frank-Wolfe-style dynamic
// flow guidance for exactly this signal class, and our own FW-off random
// decomposition (experiments/ann_decomp.txt) showed the FW term is not
// where the random-map value lives — the live counter is the cheap,
// rollout-consistent congestion signal that fills that slot.
//
// Mechanism: at every rollout start the counter is RESET and seeded with
// each agent's CURRENT cell (the rollout's t0 position); as the multi-step
// rollout decides step-s actions, every agent's chosen destination cell is
// add()ed — so step-s ranking sees the accumulated planned occupancy of
// steps < s plus the seeds. Restart racing (LORR_RESTARTS) re-runs whole
// rollouts from a restored env snapshot: the counter is rebuilt at EACH
// restart's rollout start, so every restart ranks against exactly the
// state the first rollout saw (composability requirement).
//
// Unit discipline (R1): the weight multiplies a CELL-OCCUPANCY COUNT and is
// expressed in the same gp_h step-cost unit the rankers consult (one grid
// move = 1) — W2 * count adds W2 ranking steps per planned visit. Default
// weight 1 (LORR_CONG_W overrides; MapConfig.cong_w is the per-map default,
// 0 = off everywhere until a measured A/B flips a map).
//
// Storage: dense int16 counts + uint32 epoch stamps over map cells — the
// established O(1)-reset pattern of the epibt_core.h reservation table
// (stamp != epoch reads as 0; begin() bumps the epoch instead of clearing).
//
// Knob (R2/R3): LORR_CONG is a THREE-STATE gate (the LaneField/SA
// precedent): on/1 forces ON, off/0 forces OFF, unset follows the per-map
// default (MapConfig.cong_w > 0 — ships 0 everywhere). enabled() below is
// THE single gate; the [Knobs] banner in src/TaskScheduler.cpp calls it
// directly (after applying the map default, so it prints the EFFECTIVE
// state) and scripts/verify_knobs.py KNOB_MAP mirrors it ("cong", map
// semantics) — registered in the same change set as this file, together
// with the scripts/bench.sh docker -e passthrough entries (LORR_CONG and
// the value knob LORR_CONG_W, which like LORR_GUIDE_P is not
// banner-verified).
//
// R4: executor untouched; OFF (cong_w() == 0) skips every hook — the only
// cost is one cached-int gate check per rollout/ranking call.
// R5 (determinism): pure counters — no RNG, no wall clock in any decision;
// identical call sequences yield identical levels.
//
// Header-only pure logic over ints/vectors; begin_episode() is duck-typed
// on the env (needs map, num_of_agents, start_states[i].location) so
// tests/congestion_test.cpp compiles standalone without framework headers
// (the lane_field.h pattern).
// ============================================================================

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace Congestion {

// Cached env override (R5: read once per process): unset -> 0,
// on/1 -> +1, off/0 -> -1. Same strict token convention as every other
// fork gate.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_CONG");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// Per-map default weight (MapConfig.cong_w), applied at init by
// TaskScheduler.cpp (before the [Knobs] banner) and planner.cpp
// initialize(). 0 = off (R3: ships 0 everywhere).
inline int& map_default_w() {
    static int w = 0;
    return w;
}

// THE single gate (R2): env override wins, else the per-map default.
inline bool enabled() {
    const int o = env_override();
    return o != 0 ? (o > 0) : map_default_w() > 0;
}

// Effective ranking weight in gp_h step units (R1). 0 iff the gate is off,
// so hot paths gate and weight with ONE check: `if (cong_w() > 0)`.
// Resolution: LORR_CONG_W env (cached) > MapConfig.cong_w > 1 (the design
// default, so LORR_CONG=on alone is a live W=1 arm).
inline int cong_w() {
    if (!enabled()) return 0;
    static const long env_w = [] {
        const char* p = std::getenv("LORR_CONG_W");
        return p != nullptr ? std::strtol(p, nullptr, 10) : -1L;
    }();
    if (env_w >= 0) return static_cast<int>(env_w);
    return map_default_w() > 0 ? map_default_w() : 1;
}

// Dense per-cell occupancy counter with O(1) epoch reset (the epibt_core.h
// reservation-stamp pattern). All accessors are bounds-safe: out-of-range
// cells read as level 0 and ignore add/remove (rollout_next_state can keep
// an agent on a border cell, never out of range — but the counter must not
// be the thing that crashes if a caller ever passes -1).
class Counter {
 public:
    static constexpr std::int16_t kMaxCount = 0x7FFF;  // int16 saturation

    // Reset to an all-zero counter over num_cells cells. Reallocates only
    // on a size change; otherwise a single epoch bump (O(1)).
    void begin(int num_cells) {
        if (num_cells < 0) num_cells = 0;
        if (num_cells != static_cast<int>(count_.size())) {
            count_.assign(static_cast<std::size_t>(num_cells), 0);
            stamp_.assign(static_cast<std::size_t>(num_cells), 0);
            epoch_ = 0;
        }
        ++epoch_;
    }

    // Rollout-start rebuild: reset, then seed with every agent's CURRENT
    // cell (env->start_states is the rollout's t0 position; planner.cpp
    // restores it to the episode snapshot before each restart rollout, so
    // restarts rebuild the exact state the first rollout saw).
    template <class Env>
    void begin_episode(const Env* env) {
        if (env == nullptr) {
            begin(0);
            return;
        }
        begin(static_cast<int>(env->map.size()));
        for (int i = 0; i < env->num_of_agents; ++i) {
            add(env->start_states[i].location);
        }
    }

    // One planned occupancy of `cell` (saturating at kMaxCount).
    void add(int cell) {
        if (cell < 0 || cell >= static_cast<int>(count_.size())) return;
        if (stamp_[cell] != epoch_) {
            stamp_[cell] = epoch_;
            count_[cell] = 0;
        }
        if (count_[cell] < kMaxCount) ++count_[cell];
    }

    // Retract one occupancy (floor at 0; stale-epoch cells are already 0).
    void remove(int cell) {
        if (cell < 0 || cell >= static_cast<int>(count_.size())) return;
        if (stamp_[cell] == epoch_ && count_[cell] > 0) --count_[cell];
    }

    // Planned-occupancy level of `cell` this episode; 0 <= level <=
    // kMaxCount always (stale epochs and out-of-range cells read 0).
    int level(int cell) const {
        if (cell < 0 || cell >= static_cast<int>(count_.size())) return 0;
        return stamp_[cell] == epoch_ ? count_[cell] : 0;
    }

    int size() const { return static_cast<int>(count_.size()); }

 private:
    std::vector<std::int16_t> count_;
    std::vector<std::uint32_t> stamp_;
    std::uint32_t epoch_ = 0;
};

// One process-wide counter, allocated once and epoch-reused (the
// EPIBT::core() pattern); every consumer (PIBT ranking, EPIBT op ranking,
// rollout accumulation) reads the SAME instance.
inline Counter& counter() {
    static Counter c;
    return c;
}

}  // namespace Congestion
}  // namespace DPFork
