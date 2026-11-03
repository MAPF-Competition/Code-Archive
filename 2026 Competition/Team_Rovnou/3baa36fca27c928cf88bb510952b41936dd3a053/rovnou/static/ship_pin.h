#pragma once
// SHIP-1: does rovnou drive this map?
//
// The evaluation server runs the submitted binary with no LORR_* environment,
// so `LORR_ROVNOU=1` is a DEV-only lever. Shipping happens through the per-map
// `run:` pin in rovnou/maps.yaml, codegen'd into map_profiles.gen.h.
//
// Three invariants (docs/HARNESS_PLAN.md §3-9), each pinned by
// rovnou/tests/ship_pin_test.cpp:
//   (i)   the pin is the binary's default;
//   (ii)  an explicitly-set env ALWAYS overrides the pin, in both directions --
//         without this a pinned map could never be A/B'd again, and the param
//         lane would lose the ability to re-search a shipped knob;
//   (iii) the [Knobs] banner reports the effective value, not its source, so
//         `bench.sh --expect` verifies what actually ran.
//
// Pure, stdlib-free, eval-safe: no getenv here. The caller passes the env facts
// resolved once by EpisodeConfig::resolve() (the single getenv read point).

namespace rovnou {

/// Returns whether rovnou drives this map.
///
/// @param env_set      LORR_ROVNOU was explicitly present in the environment.
/// @param env_enabled  Its parsed value (meaningless when @p env_set is false).
/// @param pin_matched  The map matched an entry in the per-map profile table.
/// @param pin_run      That entry's `run:` flag.
inline bool pin_enabled(bool env_set, bool env_enabled, bool pin_matched,
                        bool pin_run) {
    if (env_set) return env_enabled;
    return pin_matched && pin_run;
}

}  // namespace rovnou
