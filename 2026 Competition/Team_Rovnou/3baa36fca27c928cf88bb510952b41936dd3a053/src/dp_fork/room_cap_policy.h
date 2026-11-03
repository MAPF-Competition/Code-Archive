#pragma once

// R3 -- room cap policy: the LORR_CAP_FRACTION knob + the pure cap resolution
// that makes a FLEET-FRACTION cap sweep runnable on ANY room instance.
//
// WHY THIS EXISTS (the defect, structural and grep-able)
// -----------------------------------------------------
// cap=100 is the only live congestion lever measured on room (remote 3000t
// 4-seed A/B 2026-06-25: 4/4 seeds, mean +46.75 tasks, 95% CI [+15.37,+78.13];
// the 80/120/140 sweep arms were all NULL). But that 100 is keyed inside
// identify_map() behind a DIMENSION gate:
//
//     if (r == 64 && c == 64) {                       // map_config.h ~:541
//         if (map_name_contains(env, "room") || has_room_wall_signature(env))
//             return {"room", ..., /*cap_agents=*/100, ...};
//     }
//
// The room-wall SIGNATURE check is nested INSIDE `r == 64 && c == 64`, so a
// hidden room whose grid is not exactly 64x64 falls through to the default
// MapConfig -- cap_agents = 0 -- and 0 means UNCAPPED (see the sentinel note
// below). The cap cannot fire there no matter how room-shaped the map is.
// This node does not touch that gate; it supplies the knob that lets a sweep
// reach a cap on an instance identify_map() does not recognise.
//
// THE 0 = UNCAPPED SENTINEL (why the env branch floors at 1)
// ---------------------------------------------------------
// Every cap consumer treats a non-positive cap as "nobody parks":
//     TaskScheduler.cpp:164   if (g_agent_cap <= 0) return false;   // capped()
//     planner_cap.h:33        if (cap <= 0 || cap >= n) return n;   // uncapped
// So a fraction that truncates to 0 (e.g. 0.001 * 150 = 0) would request
// MAXIMUM throttle and deliver NONE -- the exact inversion this node must not
// ship. resolve_cap() floors an engaged env fraction at 1.
//
// WHY THE ENV FRACTION REPLACES INSTEAD OF max()-ing (the precedence rule)
// -----------------------------------------------------------------------
// The legacy map path is a MAX:
//     effective_cap_agents(mc, n) = max(mc.cap_agents, (int)(mc.cap_fraction*n))
// On public room (cap_agents = 100, num_agents = 150) a max()-ing env fraction
// makes HALF the owner's sweep unrunnable -- the arms below 100/150 = 0.667
// silently collapse onto the 100 baseline and would be reported as "NULL":
//     0.55  -> max(100, (int)(82.5))  = 100   <-- ARM DOES NOT EXIST
//     0.667 -> max(100, (int)(100.05))= 100   <-- indistinguishable from 0.55
//     0.8   -> max(100, 120)          = 120
//     1.0   -> max(100, 150)          = 150
// So an ENGAGED env fraction REPLACES the map decision outright:
//     0.55 -> 82 | 0.667 -> 100 | 0.8 -> 120 | 1.0 -> 150   (all distinct)
// This is a deliberate divergence from effective_cap_agents' max(), and
// room_cap_policy_test.cpp::test_env_fraction_replaces_not_maxes is the pin.
//
// PRECEDENCE (explicit, documented, and enforced by named tests)
// -------------------------------------------------------------
//     1. LORR_CAP        (absolute, pre-existing) -- applied by the CALLER
//                        AFTER this header, so it still wins. Not an argument
//                        of resolve_cap(); see owner_wiring.
//     2. LORR_CAP_FRACTION (this node) -- when engaged (> 0) it REPLACES the
//                        map cap entirely: cap = clamp(fraction * num_agents).
//     3. MapConfig       -- max(cap_agents, map_fraction * num_agents),
//                        byte-identical to today's effective_cap_agents().
// Unset LORR_CAP_FRACTION => branch 3 => INERT. Nothing moves.
//
// ENGAGEMENT RECEIPT -- READ THIS BEFORE BELIEVING A SWEEP
// -------------------------------------------------------
// `cap_frac=` is NOT an engagement receipt. It only proves THE ENV ARRIVED.
// The engine-side observable -- the quantity that actually MOVED -- is the
// resolved cap the scheduler already prints (TaskScheduler.cpp:973):
//     std::cerr << " cap=" << g_agent_cap;
// A sweep arm is engaged iff `cap=` CHANGED against the baseline run:
//     public room  cap_frac=0.550 + cap=82   (vs baseline cap=100)  = engaged
//     hidden room  cap_frac=0.667 + cap=200  (vs baseline cap=0)    = the fix
//     hidden room  cap_frac=0.667 + cap=0    = NOT engaged (wiring gap)
// The pair is deliberate: `cap_frac=off` on a run that was meant to carry a
// fraction makes a typo'd/dropped arm SELF-IDENTIFYING in its own log rather
// than a convenient zero masquerading as a measured NULL.
//
// Header-only, framework-free (no map_config.h include -- map_config.h is the
// intended CALLER, so depending on it here would cycle). Pure <cstdlib>/
// <cstring>/<cmath>/<cstdio>/<string>. C++17, GCC 11.4.
//
// Gate idiom: src/dp_fork/op5_gate.h:56-78 -- pure uncached parse + a cached
// read-once env accessor + a pure resolver + a banner token printing the
// EFFECTIVE value. Deviation, per the owner's ruling: the knob is a DOUBLE,
// not a tri-state; unset means INERT (0.0), not "fall through to a default".

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace DPFork {
namespace RoomCapPolicy {

// A fraction of the fleet. 1.0 = cap at num_agents = every id < cap = UNCAPPED
// (the sweep's control arm). Anything above 1.0 is behaviourally identical to
// 1.0, so parse clamps down to it rather than inventing an unreachable cap.
inline constexpr double kMaxFraction = 1.0;

// 0.0 is the INERT sentinel: unset, empty, garbage, negative, or explicit zero.
inline constexpr double kInertFraction = 0.0;

// PURE, UNCACHED parse of a LORR_CAP_FRACTION-shaped string. Uncached so tests
// can exercise every arm in one process; the cached env_fraction() below
// delegates to it exactly once.
//
//   nullptr / empty / garbage / trailing junk -> 0.0 (INERT, prints off)
//   negative / zero                           -> 0.0 (INERT, prints off)
//   NaN / inf                                 -> 0.0 (INERT, prints off)
//   > 1.0                                     -> clamped to 1.0
//   otherwise                                 -> the value
//
// Garbage resolves to INERT rather than to some "default arm" on purpose: a
// mistyped fraction must run the BASELINE and say `cap_frac=off` in its own
// banner, so it can never be mistaken for a measured arm.
inline double parse_fraction(const char* p) {
    if (p == nullptr || *p == '\0') return kInertFraction;
    char* end = nullptr;
    const double v = std::strtod(p, &end);
    if (end == p) return kInertFraction;  // no digits consumed ("abc", "-")
    // Reject trailing junk ("0.667x", "0.5 0.6"); allow trailing whitespace.
    while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r') ++end;
    if (*end != '\0') return kInertFraction;
    if (!std::isfinite(v)) return kInertFraction;  // "inf", "nan", "1e999"
    if (v <= 0.0) return kInertFraction;           // negative and zero
    return v > kMaxFraction ? kMaxFraction : v;
}

// The legacy map-only cap. Byte-identical to map_config.h effective_cap_agents()
// (same max(), same truncation, same no-clamp on a negative cap_agents) so the
// unset arm of this node is provably a no-op against today's binary.
inline int legacy_cap(int cap_agents, double map_fraction, int num_agents) {
    int cap = cap_agents;
    if (map_fraction > 0.0 && num_agents > 0) {
        const int frac = static_cast<int>(map_fraction * num_agents);
        cap = cap > frac ? cap : frac;
    }
    return cap;
}

// PURE cap resolution. See the PRECEDENCE block above.
//
//   env_fraction > 0 && num_agents > 0
//       -> REPLACE: cap = clamp(1, (int)(min(env_fraction, 1.0) * num_agents),
//                               num_agents)
//          The floor of 1 is load-bearing: 0 is the UNCAPPED sentinel, so an
//          unfloored tiny fraction would invert the operator's intent.
//   otherwise
//       -> legacy_cap(): INERT, byte-identical to effective_cap_agents().
//
// num_agents <= 0 makes a fleet fraction meaningless (there is no fleet to take
// a fraction OF), so it falls through to legacy rather than fabricating a cap.
inline int resolve_cap(int cap_agents, double map_fraction, double env_fraction,
                       int num_agents) {
    if (env_fraction > 0.0 && num_agents > 0) {
        const double f =
            env_fraction > kMaxFraction ? kMaxFraction : env_fraction;
        int cap = static_cast<int>(f * num_agents);
        if (cap < 1) cap = 1;                    // never emit 0 = UNCAPPED
        if (cap > num_agents) cap = num_agents;  // cap >= n is already uncapped
        return cap;
    }
    return legacy_cap(cap_agents, map_fraction, num_agents);
}

// LORR_CAP_FRACTION, read ONCE per process (the op5_gate.h env_override idiom).
inline double env_fraction() {
    static const double v = parse_fraction(std::getenv("LORR_CAP_FRACTION"));
    return v;
}

// PURE banner formatter. Exposed so the banner shape is testable without env.
// Shape matches verify_knobs' \w+=\S+ : `cap_frac=off` or `cap_frac=0.667`.
// %.3f is fixed-width and locale-safe for the arms in play (0.55 -> "0.550",
// 0.667 -> "0.667", 1.0 -> "1.000") and never emits a space.
inline std::string format_banner(double fraction) {
    if (fraction <= 0.0) return "cap_frac=off";
    char buf[32];
    std::snprintf(buf, sizeof(buf), "cap_frac=%.3f", fraction);
    return std::string(buf);
}

// Banner token for the [Knobs] line. Prints the EFFECTIVE (post-parse,
// post-clamp) value: LORR_CAP_FRACTION=5 prints cap_frac=1.000, garbage prints
// cap_frac=off. NOT an engagement receipt on its own -- pair it with the
// scheduler's existing `cap=` (see the ENGAGEMENT RECEIPT block above).
inline const char* banner_token() {
    static const std::string s = format_banner(env_fraction());
    return s.c_str();
}

}  // namespace RoomCapPolicy
}  // namespace DPFork
