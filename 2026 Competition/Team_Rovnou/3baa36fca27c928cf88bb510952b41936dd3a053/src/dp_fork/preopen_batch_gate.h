#pragma once
// ============================================================================
// PREOPEN BATCH GATE (LORR_PREOPEN_BATCH, default OFF)
// -- the three-state env gate for the orz/iron parallel, window-budgeted,
// multi-threaded batch pre-open errand rematch (dp_fork::preopen::
// BatchPreopenRematch; SPEC §"Gate + knobs + eligibility (author A2)").
//
// THE ORDER (owner): the batch rematch mechanism REPLACES the incumbent
// refine_assignments body ONLY when this gate resolves ON *and* the map is
// preopen_batch_eligible(env) (preopen_batch_eligibility.h). It slots in at the
// sanctioned insertion point in the SAME additive shape the other dp_fork gates
// use, default OFF. The parent wires the branch (NOT this pass).
//
// Gate discipline (three-state, modeled EXACTLY on preopen_rematch_gate.h):
//   LORR_PREOPEN_BATCH   on/1 forces ON, off/0 forces OFF,
//                        unset -> per-map default (0 = OFF everywhere).
// The env is read ONCE per process (static cache); no per-call getenv. The
// per-map default ships 0 (OFF for ALL signatures = ZERO REGRESSION) until a
// measured remote ABBA flips a signature (an OWNER action, decided AFTER the
// orz/iron effect gate -- never in this pass). env_override wins over the map
// default in BOTH directions, so no map default can silently ship the mechanism
// and no env arm is indistinguishable from null.
//
// OFF path (enabled()==false): the insertion branch is never entered, so the
// committed schedule is BYTE-IDENTICAL to the incumbent refine_assignments
// (the SPEC non-negotiable).
//
// KNOBS (batch_n / batch_threads / batch_window_ms): each is a cached-static
// accessor doing EXACTLY ONE getenv at first use, NEVER on a per-agent /
// per-tick / per-batch path (the iron -52% hot-path-getenv lesson). Read them
// once into locals at the top of rematch(); never inside a worker loop.
//
// Determinism: pure integer/string logic; this header holds no ordering key.
// batch_threads() sets the number of deterministic worker-local assignment
// chains. Repeating the same arm is deterministic, while different worker
// counts deliberately expose different search budgets.
//
// Standalone-compilable, framework-free: only <cstdlib>/<cstring> and a forward
// declaration of SharedEnvironment (the pointer is never dereferenced here --
// the map default is uniformly OFF), so this header compiles on its own exactly
// like preopen_rematch_gate.h / op5_gate.h.
//
// OWNER-WIRED (NOT in this pass): verify_knobs.py KNOB_MAP entries, bench.sh -e
// passthrough, the [Knobs] banner token, and any identify_map per-signature
// default flip all land AFTER a measured remote ABBA validates the effect.
// ============================================================================

#include <cstdlib>
#include <cstring>

// Only a pointer is taken (never dereferenced here); a forward declaration
// keeps this header framework-free and standalone-compilable.
class SharedEnvironment;

namespace PreopenBatchGate {

// PURE, UNCACHED tri-state parse of a LORR_PREOPEN_BATCH-shaped string
// (preopen_rematch_gate.h::parse_tristate idiom):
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
// override-precedence logic is unit-testable without env.
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_PREOPEN_BATCH three-state env override, read ONCE (static): the cached-
// static idiom -- no getenv on the hot path.
inline int env_override() {
    static const int v = parse_tristate(std::getenv("LORR_PREOPEN_BATCH"));
    return v;
}

// PER-MAP default (tri-state, 0 = fall through / OFF). Ships 0 for EVERY
// signature so the OFF path is byte-identical = ZERO REGRESSION. `env` is
// accepted so a future OWNER can dispatch a per-signature default here once a
// remote ABBA validates orz/iron; today it is uniformly 0 and unused.
inline int map_default(const SharedEnvironment* /*env*/) { return 0; }

// THE single gate: env override wins, else the per-map default. `env` may be
// nullptr; the default is env-independent.
inline bool enabled(const SharedEnvironment* env) {
    return resolve(env_override(), map_default(env));
}

// Banner token for the [Knobs] line (the onoff() idiom). Prints the EFFECTIVE
// state so verify_knobs.py can assert engagement. OWNER wires this into the
// banner; provided here for parity with preopen_rematch_gate.h::banner_token.
inline const char* banner_token(const SharedEnvironment* env) {
    return enabled(env) ? "preopen_batch=on" : "preopen_batch=off";
}

// ---- integer knobs -------------------------------------------------------
// All three are cached-static (ONE getenv at first use) and PURE-parseable via
// the exposed helpers below, so A3 can drive every arm without touching env.

// PURE parse for a STRICTLY-POSITIVE int knob (batch size / window ms):
//   nullptr/empty                -> def
//   non-numeric (atoi -> 0) or   -> def  (invalid falls back to the default,
//   <= 0                              the preopen_rematch_gate garbage->default
//                                     philosophy; a 0 batch/window is pathological)
//   positive                     -> the parsed value
inline int parse_positive_int(const char* p, int def) {
    if (p == nullptr || *p == '\0') return def;
    const int v = std::atoi(p);
    return v > 0 ? v : def;
}

// PURE parse for a NON-NEGATIVE int knob (thread count): 0 is a MEANINGFUL
// value (=> resolve to hardware_concurrency at the use site), so:
//   nullptr/empty -> def
//   negative      -> 0  (garbage-negative clamps to the auto sentinel)
//   >= 0          -> the parsed value (0 passes through as "auto")
inline int parse_nonneg_int(const char* p, int def) {
    if (p == nullptr || *p == '\0') return def;
    const int v = std::atoi(p);
    return v >= 0 ? v : 0;
}

// LORR_PREOPEN_BATCH_N (int, default 256): the rotating batch partition size.
// Cached-static; read once into a local at the top of rematch().
inline int batch_n() {
    static const int v =
        parse_positive_int(std::getenv("LORR_PREOPEN_BATCH_N"), 256);
    return v;
}

// LORR_PREOPEN_BATCH_THREADS (int, default 0 => hardware_concurrency AT THE USE
// SITE): the Phase-A/Phase-B worker count. This accessor NEVER calls
// hardware_concurrency() itself -- it returns the raw knob (0 = auto) and the
// batch module resolves 0 to std::thread::hardware_concurrency(). Reference
// settings: eval prod = 32 (full box), remote dev = 24 (12c/24t); set 12 to test
// remote at 12 cores; set 1 for the exact Hungarian reference arm. Values above
// one run that many deterministic, independently seeded assignment chains.
// Cached-static; read once into a local at the top of rematch().
inline int batch_threads() {
    static const int v =
        parse_nonneg_int(std::getenv("LORR_PREOPEN_BATCH_THREADS"), 0);
    return v;
}

// LORR_PREOPEN_BATCH_MS (int, default 200): the per-window wall budget in
// milliseconds. Cached-static; read once into a local at the top of rematch().
inline int batch_window_ms() {
    static const int v =
        parse_positive_int(std::getenv("LORR_PREOPEN_BATCH_MS"), 200);
    return v;
}

// Guide-safe H1 default. The outer LORR_PREOPEN_BATCH gate remains OFF, but an
// explicitly enabled arm must not silently fall back to fleet-wide churn.
inline constexpr int kDefaultChurnBudget = 32;

inline int parse_churn_budget(const char* p) {
    return parse_nonneg_int(p, kDefaultChurnBudget);
}

inline int churn_budget() {
    static const int v =
        parse_churn_budget(std::getenv("LORR_PREOPEN_CHURN"));
    return v;
}

}  // namespace PreopenBatchGate
