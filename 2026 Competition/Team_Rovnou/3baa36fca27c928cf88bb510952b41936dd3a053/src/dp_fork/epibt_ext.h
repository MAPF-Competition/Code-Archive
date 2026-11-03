#pragma once
// ============================================================================
// Opt-in extensions for the EPIBT(3) sampler (src/dp_fork/epibt_core.h).
// Both default OFF (R3: the eval box sets no env vars, so OFF is shipped).
//
//   LORR_EPIBT_DR  — delay-robust reservations.
//     An agent that is currently delayed (env->curr_states[i].delay.inDelay
//     from the episode-boundary sync, OR a positive DelayClock freeze
//     streak) will not move while the delay lasts; the arena autopsy showed
//     followers piling into its cell. With DR on, the agent's PHYSICAL cell
//     (curr_states location — under the fork's multi-step staging this can
//     differ from its staged start) is claimed in the time-expanded
//     reservation table for the full planning window, and the agent itself
//     is frozen on WWW and made unpushable (the same mechanism EPIBT
//     already uses for goal-unreachable agents), so everyone else plans
//     around it. Cost: reservation entries only — no extra search work.
//
//   LORR_EPIBT_JAM — jam-aware h term.
//     Cells hosting agents whose DelayClock non-movement streak is >=
//     kJamStreakTicks (8 == DelayClock::kFrozenThresholdTicks: official
//     50-200-tick freezes trip it, standard 1-8-tick micro-delays do not)
//     add kJamHBumpSteps = +2 to h_after_op for candidate ops ENDING ON or
//     PASSING THROUGH those cells — the autopsy's avoidance prescription.
//     R1 (units): h_after_op is in ACTION-STEPS; the bump is +2
//     action-steps per distinct jam cell on the op path, added BEFORE the
//     sub-unit class/idx tie-break encoding. Never a tick-unit value (the
//     I3 incident). Sized to bias ties and near-ties; it cannot force a
//     detour longer than two extra steps per jam cell.
//
// Gates: dr_enabled() / jam_enabled() below are THE single gates (R2): the
// [Knobs] banner in src/TaskScheduler.cpp calls them directly and
// scripts/verify_knobs.py KNOB_MAP mirrors them ("epibt_dr" / "epibt_jam",
// opt-in) — registered in the same change set as this file, together with
// the scripts/bench.sh docker -e passthrough entries.
//
// Determinism (R5): no RNG, no wall clock; all inputs are read exactly
// once per planning episode in prepare(). CAVEAT, measured 2026-06-11 on
// random-example_400 paired replays: env->curr_states is episode-synced
// (deterministic), but DelayClock atomics are written by the MAIN
// simulation thread while the worker plans (the framework keeps ticking
// during compute), so the streak snapshot — and therefore the DR hold set
// and jam cells — can differ between replays of the same run. Base EPIBT
// and the all-default configuration replay bit-identically (verified);
// with DR/JAM ON, replays are not bit-identical (162 vs 166 tasks on the
// smoke pair). This is the same trade the existing frozen-scheduler
// consumer of DelayClock makes: fresher-than-sync delay info in exchange
// for replay variance. Both knobs are OFF by default (R3), so production
// determinism is unaffected; S=4/S=1 screening must treat the variance as
// part of the arm.
//
// Header-only pure logic over ints/vectors; prepare() is duck-typed on the
// env (needs num_of_agents, map, curr_states[i].location/.delay.inDelay)
// so tests/epibt_ext_test.cpp compiles standalone without framework
// headers. Hook sites in epibt_core.h are marked /*EXT-HOOK*/.
// ============================================================================

#include "../DelayClock.h"

#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork {
namespace EPIBT {
namespace Ext {

// Shared on/off parser: only "on" / "1" enable (same convention as the
// LORR_EPIBT gate and every other opt-in knob).
inline bool parse_on(const char* p) {
    return p != nullptr &&
           (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

// Opt-in gates (R3) — the single source of truth for both knobs.
inline bool dr_enabled() {
    static const bool v = parse_on(std::getenv("LORR_EPIBT_DR"));
    return v;
}
inline bool jam_enabled() {
    static const bool v = parse_on(std::getenv("LORR_EPIBT_JAM"));
    return v;
}

// Jam threshold rides the canonical DelayClock constant so the two can
// never drift apart; the task spec pins it at 8 ticks.
constexpr int kJamStreakTicks = DelayClock::kFrozenThresholdTicks;
static_assert(kJamStreakTicks == 8,
              "jam-aware h term is specified for streak >= 8 ticks");
// ACTION-STEPS (R1): same unit as the h_after_op it is added to.
constexpr int kJamHBumpSteps = 2;

// DR predicate: currently delayed per the episode-synced flag OR any
// positive freeze streak observed by the per-tick side.
inline bool dr_hold(bool in_delay, int frozen_streak) {
    return in_delay || frozen_streak > 0;
}

// JAM predicate: long-frozen host (streak >= 8).
inline bool jam_host(int frozen_streak) {
    return frozen_streak >= kJamStreakTicks;
}

// +kJamHBumpSteps per DISTINCT jam cell the op enters or ends on
// (cell[1..op_len]). The op's start cell (cell[0]) never counts: every op
// of the agent hosting the jam starts there, so penalizing it would not
// differentiate candidates — and no other agent can start on a hosted
// cell. Ops that linger on one jam cell (e.g. FWW) are charged once.
inline int jam_penalty(const std::vector<char>& jam, const int* cell,
                       int op_len) {
    int bump = 0;
    for (int t = 1; t <= op_len; ++t) {
        const int c = cell[t];
        if (c < 0 || c >= static_cast<int>(jam.size()) || jam[c] == 0 ||
            c == cell[0]) {
            continue;
        }
        bool counted = false;
        for (int u = 1; u < t; ++u) {
            if (cell[u] == c) { counted = true; break; }
        }
        if (!counted) bump += kJamHBumpSteps;
    }
    return bump;
}

// Per-episode snapshot consumed by the /*EXT-HOOK*/ sites in epibt_core.h.
// *_active are false whenever the respective gate is off OR nothing
// qualifies this episode, so the hooks are zero-cost no-ops by default.
struct State {
    bool dr_active = false;
    bool jam_active = false;
    std::vector<char> hold;      // per-agent: DR freeze flag
    std::vector<int> hold_cell;  // per-agent: physical cell, -1 = unknown
    std::vector<char> jam;       // per-cell: hosts a long-frozen agent
};

// Testable core: explicit flags instead of env gates (unit tests cannot
// re-toggle the static-cached gates within one process).
template <class Env>
inline void prepare_impl(State& s, const Env* env, bool dr_on, bool jam_on) {
    s.dr_active = false;
    s.jam_active = false;
    if (env == nullptr || (!dr_on && !jam_on)) return;
    const int n = env->num_of_agents;
    const int cells = static_cast<int>(env->map.size());
    if (n <= 0 || cells <= 0) return;
    if (dr_on) {
        s.hold.assign(n, 0);
        s.hold_cell.assign(n, -1);
    }
    if (jam_on) s.jam.assign(cells, 0);
    const int m = static_cast<int>(env->curr_states.size());
    for (int i = 0; i < n && i < m; ++i) {
        const int loc = env->curr_states[i].location;
        const int streak = DelayClock::frozen_ticks(i);
        if (dr_on && dr_hold(env->curr_states[i].delay.inDelay, streak)) {
            s.hold[i] = 1;
            if (loc >= 0 && loc < cells) s.hold_cell[i] = loc;
            s.dr_active = true;
        }
        if (jam_on && jam_host(streak) && loc >= 0 && loc < cells) {
            s.jam[loc] = 1;
            s.jam_active = true;
        }
    }
}

template <class Env>
inline void prepare(State& s, const Env* env) {
    prepare_impl(s, env, dr_enabled(), jam_enabled());
}

}  // namespace Ext
}  // namespace EPIBT
}  // namespace DPFork
