#pragma once

// Production PIBT regret tie-break (docs/LACAM_REVIVAL_PLAN.md Phase R).
//
// A per-agent x 5-slot (4 moves + wait) regret EWMA that PERSISTS across steps
// and ticks -- the lifelong "preference construction" of arXiv:2505.12623, as
// opposed to lacam_pibt.h's per-step regret which resets each rollout step. When
// a successor a causalPIBT agent wants is repeatedly blocked, that direction's
// regret rises; the sort comparator then breaks heuristic ties toward the
// lower-regret direction (dodge learned from experience). Pure/deterministic;
// the tri-state env gate + comparator wiring live at the pibt.cpp call site so
// an OFF run touches no regret state and is byte-identical.
//
// Direction slots are get_d-consistent (0=E,1=S,2=W,3=N); slot 4 = wait.

#include <array>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace PibtRegret {

inline bool parse_on(const char* p) {
    return p != nullptr && (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

// LORR_PIBT_REGRET (default OFF). Cached once; OFF => the comparator never reads
// regret and the learning hooks are skipped => byte-identical to HEAD.
inline bool enabled() {
    static const bool v = parse_on(std::getenv("LORR_PIBT_REGRET"));
    return v;
}

// LORR_PIBT_REGRET_W: EWMA step (default 0.1). Clamped to (0,1].
inline double weight() {
    static const double v = [] {
        const char* p = std::getenv("LORR_PIBT_REGRET_W");
        if (p == nullptr || *p == '\0') return 0.1;
        const double w = std::atof(p);
        if (w <= 0.0) return 0.1;
        return w > 1.0 ? 1.0 : w;
    }();
    return v;
}

// LORR_PIBT_REGRET_SCALE: multiplier applied when the comparator folds regret
// into the tie-break magnitude (default 1.0). Kept separate from the [0,1]
// learning range so the influence strength is tunable without changing dynamics.
inline double scale() {
    static const double v = [] {
        const char* p = std::getenv("LORR_PIBT_REGRET_SCALE");
        if (p == nullptr || *p == '\0') return 1.0;
        const double s = std::atof(p);
        return s < 0.0 ? 0.0 : s;
    }();
    return v;
}

// Direction slot for moving from->to (get_d convention), or 4 for a wait
// (to == from). Non-adjacent inputs are not expected from PIBT successors.
inline int dir_slot(int from, int to, int cols) {
    const int diff = to - from;
    if (diff == 0) return 4;        // wait
    if (diff == 1) return 0;        // East
    if (diff == -1) return 2;       // West
    if (diff == cols) return 1;     // South
    if (diff == -cols) return 3;    // North
    return 4;                        // fallback: treat as wait (no bias)
}

// Per-agent x 5-slot regret in [0,1]. EWMA toward 1 on block, toward 0 on
// success. Pure; the singleton state() is the process-wide instance the wiring
// uses, but tests construct their own State for isolation.
struct State {
    std::vector<std::array<float, 5>> regret;
    long long fires = 0;   // [PIBTREGRET] engagement counter (tie-break applied)

    void ensure(int n) {
        if (n > static_cast<int>(regret.size()))
            regret.resize(static_cast<std::size_t>(n), {0.f, 0.f, 0.f, 0.f, 0.f});
    }

    void note_blocked(int agent, int slot, double w) {
        if (agent < 0 || slot < 0 || slot >= 5) return;
        ensure(agent + 1);
        float& r = regret[static_cast<std::size_t>(agent)][static_cast<std::size_t>(slot)];
        r = static_cast<float>((1.0 - w) * r + w * 1.0);
    }

    void note_success(int agent, int slot, double w) {
        if (agent < 0 || slot < 0 || slot >= 5) return;
        ensure(agent + 1);
        float& r = regret[static_cast<std::size_t>(agent)][static_cast<std::size_t>(slot)];
        r = static_cast<float>((1.0 - w) * r);   // toward 0
    }

    float key(int agent, int slot) const {
        if (agent < 0 || agent >= static_cast<int>(regret.size()) ||
            slot < 0 || slot >= 5)
            return 0.0f;
        return regret[static_cast<std::size_t>(agent)][static_cast<std::size_t>(slot)];
    }
};

inline State& state() {
    static State s;
    return s;
}

// Tie-break contract: agent prefers slot_a over slot_b iff its regret is lower.
inline bool prefers(const State& s, int agent, int slot_a, int slot_b) {
    return s.key(agent, slot_a) < s.key(agent, slot_b);
}

}  // namespace PibtRegret
}  // namespace DPFork
