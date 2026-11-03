#pragma once
// ============================================================================
// OP5 GATE (LORR_OP5, default OFF) -- the three-state env gate for the
// five-step-generation engine (docs/FIVE_STEP_GENERATION_PLAN.md §7 F0).
//
// THE ORDER (owner): abolish 1-step generation. Every committed action must
// head a 5-slot operation whose whole 5-slot outcome was scored and survived
// joint selection. F0 lands the GATE + INSTRUMENTS ONLY -- no production
// behaviour. The engine (F1-F5) slots in behind this gate at the sanctioned
// planner refinement point, after the incumbent rollout and before the other
// opt-in refiners. The incumbent is retained unless OP5 strictly improves it.
//
// Gate discipline (three-state, modeled EXACTLY on local_phi.h / lane_field.h):
//   LORR_OP5   on/1 forces ON, off/0 forces OFF, unset -> map default (0).
// The env is read ONCE per process (static cache); no per-call getenv. The
// per-map default ships 0 (OFF everywhere) until a measured remote ABBA (F7)
// flips a map class. env_override wins over the default, both directions -- so
// no map pin can silently ship the engine and no env arm is indistinguishable
// from null (the L8 knob-is-a-ceiling receipt: engagement is asserted on the
// quantity that REACHES THE EXECUTOR, see op5_telemetry.h engaged()).
//
// OFF path (enabled()==false): the planner refiner is never entered, so the
// committed `actions` are byte-identical to the incumbent rollout. op5_contract.h's
// off_path_identical() is the predicate F5's OFF-path test reuses.
//
// Determinism (L: seeded splitmix64 only, no rand, no float in ordering keys):
// this header is pure integer/string logic; it holds no ordering key at all.
//
// Header-only, framework-free: only <cstdlib>/<cstring>, so
// tests/op5_gate_test.cpp compiles standalone (the local_phi.h precedent).
// ============================================================================

#include <cstdlib>
#include <cstring>

namespace DPFork {
namespace Op5 {

// --- gate ------------------------------------------------------------------

// Per-map default (MapConfig), applied at init before the [Knobs] banner.
// 0 = OFF (ships 0 everywhere at F0 until a measured A/B flips a map class).
inline int& map_default() {
    static int v = 0;
    return v;
}

// PURE, UNCACHED tri-state parse of a LORR_OP5-shaped string:
//   nullptr/empty/garbage -> 0 (unset / fall through to map default)
//   "on" / "1"            -> +1 (force ON)
//   "off" / "0"           -> -1 (force OFF)
// Uncached so tests can exercise every arm in one process; the cached
// env_override() below delegates to it exactly once.
inline int parse_tristate(const char* p) {
    if (p == nullptr || *p == '\0') return 0;
    if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
    if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
    return 0;
}

// PURE resolution: env override wins, else the per-map default. Exposed so the
// four-point + override-precedence logic is unit-testable without env.
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_OP5 three-state env override, read ONCE (static): the local_phi.h idiom.
inline int env_override() {
    static const int v = parse_tristate(std::getenv("LORR_OP5"));
    return v;
}

// THE single gate: env override wins, else the per-map default.
inline bool enabled() { return resolve(env_override(), map_default()); }

// Banner token for the [Knobs] line (src/TaskScheduler.cpp, the onoff() idiom).
// Prints the EFFECTIVE state so verify_knobs.py can assert engagement.
inline const char* banner_token() { return enabled() ? "op5=on" : "op5=off"; }

}  // namespace Op5
}  // namespace DPFork
