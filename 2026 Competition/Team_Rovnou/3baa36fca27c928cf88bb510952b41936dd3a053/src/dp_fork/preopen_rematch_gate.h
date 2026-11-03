#pragma once
// ============================================================================
// PREOPEN REMATCH GATE (LORR_MAZE_PREOPEN_REMATCH, default OFF)
// -- the three-state env gate for the maze/room pre-open errand rematch
// scheduler (docs S0b PREOPEN_REMATCH_SPEC.md §"Gate + signature (author A2)").
//
// THE ORDER (owner): the pre-open rematch mechanism (Takahiro P11
// rematch_pickup, ported into dp_fork::preopen) REPLACES the incumbent
// refine_assignments body ONLY when this gate resolves ON *and* the map is
// preopen_eligible(env) (preopen_eligibility.h). It slots in at the sanctioned
// insertion point (src/TaskScheduler.cpp:228, BEFORE the incumbent body) in the
// SAME additive shape the other dp_fork gates use, default OFF.
//
// Gate discipline (three-state, modeled EXACTLY on op5_gate.h):
//   LORR_MAZE_PREOPEN_REMATCH   on/1 forces ON, off/0 forces OFF,
//                               unset -> per-map default (0 = OFF everywhere).
// The env is read ONCE per process (static cache); no per-call getenv. The
// per-map default ships 0 (OFF for ALL signatures = ZERO REGRESSION) until a
// measured remote ABBA flips a signature (an OWNER action, decided AFTER the
// effect gate -- never in this pass). env_override wins over the map default in
// BOTH directions, so no map default can silently ship the mechanism and no env
// arm is indistinguishable from null.
//
// OFF path (enabled()==false): the insertion branch is never entered, so the
// committed schedule is BYTE-IDENTICAL to the incumbent refine_assignments
// (the SPEC non-negotiable).
//
// Determinism: pure integer/string logic; this header holds no ordering key.
//
// Standalone-compilable, framework-free: only <cstdlib>/<cstring> and a
// forward declaration of SharedEnvironment (the pointer is never dereferenced
// here -- the map default is uniformly OFF), so this header compiles on its own
// exactly like op5_gate.h.
//
// OWNER-WIRED (NOT in this pass): verify_knobs.py KNOB_MAP entry, bench.sh -e
// passthrough, the [Knobs] banner token, and any identify_map per-signature
// default flip all land AFTER a measured remote ABBA validates the effect.
// ============================================================================

#include <cstdlib>
#include <cstring>

// Only a pointer is taken (never dereferenced here); a forward declaration
// keeps this header framework-free and standalone-compilable.
class SharedEnvironment;

namespace PreopenRematchGate {

// PURE, UNCACHED tri-state parse of a LORR_MAZE_PREOPEN_REMATCH-shaped string
// (op5_gate.h::parse_tristate idiom):
//   nullptr/empty/garbage -> 0 (unset / fall through to the per-map default)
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
// override-precedence logic is unit-testable without env (op5_gate.h::resolve).
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_MAZE_PREOPEN_REMATCH three-state env override, read ONCE (static): the
// op5_gate.h / local_phi.h cached-static idiom -- no getenv on the hot path.
inline int env_override() {
    static const int v =
        parse_tristate(std::getenv("LORR_MAZE_PREOPEN_REMATCH"));
    return v;
}

// PER-MAP default (tri-state, 0 = fall through / OFF). Ships 0 for EVERY
// signature (maze, room, and all others) so the OFF path is byte-identical =
// ZERO REGRESSION. `env` is accepted so a future OWNER can dispatch a
// per-signature default here (include map_config.h and branch on
// has_maze_wall_signature / has_room_wall_signature) once a remote ABBA
// validates a class; today it is uniformly 0 and the pointer is unused.
inline int map_default(const SharedEnvironment* /*env*/) { return 0; }

// PER-SIGNATURE default POLICY, one source of truth for the TaskScheduler.cpp
// call site (which passes DPFork::has_maze_wall_signature /
// has_room_wall_signature). Pure bools in, tri-state default out, so the
// policy is unit-testable without a SharedEnvironment fixture
// (tests/preopen_rematch_default_test.cpp) and this header stays
// framework-free.
//   maze: PINNED ON -- submission 6a5805a9 (c8a6fc3): maze-B 0.852, the
//   [Invalid Schedules] engagement fingerprint appears on maze-A/B.
//   room: DEMOTED TO OFF (2026-07-17) -- eval receipt 6a58ba4f (e82e0fe):
//   the signature generalization (4k..20k cells) made the room pin fire on
//   the hidden rooms (~110x120 / ~90x110) for the FIRST time, proven by
//   [Invalid Schedules] newly appearing on room-A/B, and cost room-A
//   382->194 (-49%) / room-B 626->380 (-39%) -- 4-5x the measured 9-11%
//   hidden noise floor. Same churn law as the batch-rematch orz/iron KILL.
//   LORR_MAZE_PREOPEN_REMATCH=on remains the room experiment arm for the
//   cap-safe rematch (R1) after G0; any re-pin needs a registered per-map AB.
inline int resolve_map_default(bool maze_sig, bool /*room_sig*/) {
    return maze_sig ? 1 : 0;
}

// THE single gate: env override wins, else the per-map default. `env` is the
// current SharedEnvironment (may be nullptr; the default is env-independent).
inline bool enabled(const SharedEnvironment* env) {
    return resolve(env_override(), map_default(env));
}

// THE effective state, given the caller's signature evaluation. This header is
// deliberately framework-free (SharedEnvironment is only forward-declared), so
// it cannot call has_maze_wall_signature itself and map_default() above is a
// stale stub that returns 0 for EVERY map. Anything that reports state must go
// through here with the signatures the call site already computed, or it will
// report preopen_rematch=off on maze while the branch actually FIRES -- and a
// banner that misnames its own arm defeats the --expect engagement assertion
// the paired harness depends on (scripts/ab_bench.sh).
inline bool effective(bool maze_sig, bool room_sig) {
    return resolve(env_override(), resolve_map_default(maze_sig, room_sig));
}

// Banner token from the EFFECTIVE state (the onoff() idiom). Same resolution
// the scheduler branches on, so the two can never disagree.
inline const char* banner_token_for(bool maze_sig, bool room_sig) {
    return effective(maze_sig, room_sig) ? "preopen_rematch=on"
                                         : "preopen_rematch=off";
}

// Banner token for the [Knobs] line (the onoff() idiom). Prints the EFFECTIVE
// state so verify_knobs.py can assert engagement. OWNER wires this into the
// banner; provided here for parity with op5_gate.h::banner_token.
inline const char* banner_token(const SharedEnvironment* env) {
    return enabled(env) ? "preopen_rematch=on" : "preopen_rematch=off";
}

}  // namespace PreopenRematchGate
