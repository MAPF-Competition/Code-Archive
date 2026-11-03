// ============================================================================
// tests/preopen_rematch_default_test.cpp -- R0 characterization lock for the
// pre-open rematch GATE HEADER contract (src/dp_fork/preopen_rematch_gate.h;
// plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md §4 R0).
//
// R0 demotes the legacy maze/room pre-open rematch map defaults to OFF until
// G0 (generation-safe schedule publication) and the per-map AB gates pass. The
// flip site (src/TaskScheduler.cpp inline preopen_map_default) is another
// session's WIP, so this test locks the HEADER contract the flip will lean on:
//   * parse_tristate: nullptr/empty/garbage -> 0, "on"/"1" -> +1,
//     "off"/"0" -> -1 (pure, uncached; every arm in one process).
//   * resolve: env override wins in BOTH directions; map_def > 0 turns the
//     gate on ONLY when the env is unset.
//   * map_default(nullptr) == 0 (the header ships OFF for every signature).
//   * R0 target semantics on resolve(): env unset + map_def forced to 0 must
//     be OFF; env "on" must stay ON (the experiment arm survives R0).
//
// Standalone, framework-free (op5_gate_test.cpp idiom); the gate header only
// forward-declares SharedEnvironment and never dereferences it, so nullptr is
// a legal env here. The cached env_override() reads LORR_MAZE_PREOPEN_REMATCH
// ONCE per process, so the env arms are selected by argv[1] (one arm per
// process, exactly the op5_gate_test/parallel_guide_gate_test idiom):
//   unset | on | off
//
// Build (standalone):
//   clang++ -std=c++17 -O2 tests/preopen_rematch_default_test.cpp \
//       -o /tmp/preopen_rematch_default_test \
//   && /tmp/preopen_rematch_default_test          # unset arm
//   && /tmp/preopen_rematch_default_test on \
//   && /tmp/preopen_rematch_default_test off
// ============================================================================
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../src/dp_fork/preopen_rematch_gate.h"

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        ++tests_run;                                                         \
        if (cond) {                                                          \
            ++tests_passed;                                                  \
        } else {                                                             \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,     \
                         #cond);                                             \
        }                                                                    \
    } while (0)

// ---------------------------------------------------------------------------
// parse_tristate: pure and uncached, so every mapping is checked in-process.
// nullptr/empty/garbage -> 0 (unset), "on"/"1" -> +1, "off"/"0" -> -1.
// ---------------------------------------------------------------------------
void t_parse_tristate() {
    CHECK(PreopenRematchGate::parse_tristate(nullptr) == 0);   // unset
    CHECK(PreopenRematchGate::parse_tristate("") == 0);        // empty -> unset
    CHECK(PreopenRematchGate::parse_tristate("banana") == 0);  // garbage
    CHECK(PreopenRematchGate::parse_tristate("2") == 0);       // garbage
    CHECK(PreopenRematchGate::parse_tristate("ON") == 0);      // case-sensitive
    CHECK(PreopenRematchGate::parse_tristate("on") == 1);      // force ON
    CHECK(PreopenRematchGate::parse_tristate("1") == 1);       // force ON
    CHECK(PreopenRematchGate::parse_tristate("off") == -1);    // force OFF
    CHECK(PreopenRematchGate::parse_tristate("0") == -1);      // force OFF
}

// ---------------------------------------------------------------------------
// resolve: env override wins in BOTH directions; the map default decides only
// when the env is unset (tri == 0).
// ---------------------------------------------------------------------------
void t_resolve_precedence() {
    CHECK(PreopenRematchGate::resolve(0, 0) == false);   // unset, map off
    CHECK(PreopenRematchGate::resolve(0, 1) == true);    // unset, map on
    CHECK(PreopenRematchGate::resolve(1, 0) == true);    // env on beats map off
    CHECK(PreopenRematchGate::resolve(1, -1) == true);   // env on beats map off
    CHECK(PreopenRematchGate::resolve(-1, 1) == false);  // env off beats map on
    CHECK(PreopenRematchGate::resolve(-1, 0) == false);  // env off, map off
    CHECK(PreopenRematchGate::resolve(0, -1) == false);  // unset, map neg = off
}

// ---------------------------------------------------------------------------
// map_default: the header ships 0 (OFF) for every signature; nullptr is legal
// because the pointer is never dereferenced.
// ---------------------------------------------------------------------------
void t_map_default_ships_off() {
    CHECK(PreopenRematchGate::map_default(nullptr) == 0);
}

// ---------------------------------------------------------------------------
// R0 target semantics (plan §4 R0), encoded on resolve(): once the flip site
// forces map_def to the header's 0, an unset env means the gate is OFF, and
// LORR_MAZE_PREOPEN_REMATCH=on remains the live experiment arm.
// ---------------------------------------------------------------------------
void t_r0_target_semantics() {
    const int r0_map_def = 0;  // R0: map default demoted to OFF everywhere
    // Unset env + demoted map default -> the gate is OFF (the pinned
    // baseline again has zero unexpected rematch engagement).
    CHECK(PreopenRematchGate::resolve(
              PreopenRematchGate::parse_tristate(nullptr), r0_map_def) ==
          false);
    // The experiment arm survives R0: explicit env "on" still turns the gate
    // on over the demoted default, and explicit "off" stays off.
    CHECK(PreopenRematchGate::resolve(
              PreopenRematchGate::parse_tristate("on"), r0_map_def) == true);
    CHECK(PreopenRematchGate::resolve(
              PreopenRematchGate::parse_tristate("off"), r0_map_def) == false);
}

// ---------------------------------------------------------------------------
// resolve_map_default: the per-signature default POLICY, one source of truth
// consumed by the TaskScheduler.cpp call site (which passes the map_config
// signature predicates). maze is the only pinned-ON signature; room was
// DEMOTED after eval receipt 6a58ba4f (2026-07-16): the signature
// generalization (4k..20k cells) made the room pin fire on the hidden rooms
// for the FIRST time ([Invalid Schedules] fingerprint appeared on room-A/B)
// and cost room-A 382->194 (-49%) / room-B 626->380 (-39%) -- 4-5x the
// measured 9-11% hidden noise floor. LORR_MAZE_PREOPEN_REMATCH=on remains
// the room experiment arm for the cap-safe rematch (R1) after G0.
// ---------------------------------------------------------------------------
void t_resolve_map_default_policy() {
    CHECK(PreopenRematchGate::resolve_map_default(true, false) == 1);   // maze
    CHECK(PreopenRematchGate::resolve_map_default(false, true) == 0);   // room
    CHECK(PreopenRematchGate::resolve_map_default(true, true) == 1);    // both
    CHECK(PreopenRematchGate::resolve_map_default(false, false) == 0);  // other
    // Composition with resolve(): unset env -> maze ON / room OFF; the env
    // override still wins in BOTH directions over the policy.
    CHECK(PreopenRematchGate::resolve(
              0, PreopenRematchGate::resolve_map_default(true, false)) == true);
    CHECK(PreopenRematchGate::resolve(
              0, PreopenRematchGate::resolve_map_default(false, true)) ==
          false);
    CHECK(PreopenRematchGate::resolve(
              -1, PreopenRematchGate::resolve_map_default(true, false)) ==
          false);
    CHECK(PreopenRematchGate::resolve(
              1, PreopenRematchGate::resolve_map_default(false, true)) == true);
}

}  // namespace

int main(int argc, char** argv) {
    // ---- pure logic: no env, no cached gate reads ----
    t_parse_tristate();
    t_resolve_precedence();
    t_map_default_ships_off();
    t_r0_target_semantics();
    t_resolve_map_default_policy();

    // ---- env-wiring arm: the cached env_override() is first read HERE ----
    const char* arm = argc >= 2 ? argv[1] : "unset";
    if (std::strcmp(arm, "unset") == 0) {
        unsetenv("LORR_MAZE_PREOPEN_REMATCH");
        CHECK(PreopenRematchGate::env_override() == 0);
        CHECK(PreopenRematchGate::enabled(nullptr) == false);
        CHECK(std::strcmp(PreopenRematchGate::banner_token(nullptr),
                          "preopen_rematch=off") == 0);
    } else if (std::strcmp(arm, "on") == 0) {
        setenv("LORR_MAZE_PREOPEN_REMATCH", "on", 1);
        CHECK(PreopenRematchGate::env_override() == 1);
        CHECK(PreopenRematchGate::enabled(nullptr) == true);
        CHECK(std::strcmp(PreopenRematchGate::banner_token(nullptr),
                          "preopen_rematch=on") == 0);
    } else if (std::strcmp(arm, "off") == 0) {
        setenv("LORR_MAZE_PREOPEN_REMATCH", "off", 1);
        CHECK(PreopenRematchGate::env_override() == -1);
        CHECK(PreopenRematchGate::enabled(nullptr) == false);
        CHECK(std::strcmp(PreopenRematchGate::banner_token(nullptr),
                          "preopen_rematch=off") == 0);
    } else {
        std::fprintf(stderr, "unknown preopen_rematch_default_test arm: %s\n",
                     arm);
        return 2;
    }

    std::printf("preopen_rematch_default_test[%s]: %d/%d checks passed\n", arm,
                tests_passed, tests_run);
    return tests_passed == tests_run ? 0 : 1;
}
