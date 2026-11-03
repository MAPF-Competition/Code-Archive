// SHIP-1: the per-map `run:` pin decides whether rovnou drives a map.
//
// The evaluation server sets no environment variables, so a mechanism that can
// only be reached through LORR_ROVNOU=1 can win every A/B and still never ship.
// maps.yaml already carries `run:` and the generator already emits it; nothing
// read it. This test pins the three invariants of HARNESS_PLAN §3-9:
//
//   (i)   pin is the binary's default        -- env unset, pin run:true  -> on
//   (ii)  env always overrides the pin       -- LORR_ROVNOU=0 beats run:true
//                                               LORR_ROVNOU=1 beats run:false
//   (iii) the banner reports the EFFECTIVE value, whatever its source
//
// (ii) is what keeps a pinned knob re-searchable: once a map ships, the param
// lane must still be able to A/B against it.

#include <cassert>
#include <cstdlib>
#include <iostream>
#include <string>

#include "../core/episode_config.h"
#include "../static/map_profiles.h"
#include "../static/ship_pin.h"
#include "../telemetry/knobs_banner.h"

namespace {

// (i) + (ii): the pure resolution rule, independent of any environment.
void test_pin_enabled_truth_table() {
    // env unset -> the pin decides.
    assert(rovnou::pin_enabled(false, false, true, true) == true);
    assert(rovnou::pin_enabled(false, false, true, false) == false);
    // env unset and the map is unknown -> off (the incumbent keeps the map).
    assert(rovnou::pin_enabled(false, false, false, true) == false);
    assert(rovnou::pin_enabled(false, false, false, false) == false);
    // env set -> the env wins, in BOTH directions.
    assert(rovnou::pin_enabled(true, false, true, true) == false);
    assert(rovnou::pin_enabled(true, true, true, false) == true);
    assert(rovnou::pin_enabled(true, true, false, false) == true);
    assert(rovnou::pin_enabled(true, false, false, false) == false);
}

rovnou::EpisodeConfig resolve_config() {
    rovnou::EpisodeConfigInput input;
    input.num_agents = 400;
    input.base_seed = 1;
    return rovnou::EpisodeConfig::resolve(input);
}

// resolve() must report whether LORR_ROVNOU was explicitly set, or the caller
// cannot tell "env said off" from "env said nothing".
void test_env_presence_is_observable() {
    unsetenv("LORR_ROVNOU");
    assert(resolve_config().env_set_enabled == false);

    setenv("LORR_ROVNOU", "0", 1);
    const rovnou::EpisodeConfig off = resolve_config();
    assert(off.env_set_enabled == true);
    assert(off.enabled == false);

    setenv("LORR_ROVNOU", "1", 1);
    const rovnou::EpisodeConfig on = resolve_config();
    assert(on.env_set_enabled == true);
    assert(on.enabled == true);

    unsetenv("LORR_ROVNOU");
}

// (iii) the banner must never report the pin when the env overrode it.
void test_banner_reports_the_effective_value() {
    unsetenv("LORR_ROVNOU");
    rovnou::EpisodeConfig config = resolve_config();

    const rovnou::ResolvedMapProfile pinned_on{
        /*matched=*/true, /*run=*/true, /*flow=*/false, /*lanes=*/false,
        /*flow_lambda=*/4, /*lanes_penalty=*/10, /*name=*/"unit"};

    config.enabled = rovnou::pin_enabled(config.env_set_enabled, config.enabled,
                                         pinned_on.matched, pinned_on.run);
    assert(config.enabled == true);
    assert(rovnou::KnobsBanner::render(config).find("rovnou=on") !=
           std::string::npos);

    setenv("LORR_ROVNOU", "0", 1);
    rovnou::EpisodeConfig forced_off = resolve_config();
    forced_off.enabled =
        rovnou::pin_enabled(forced_off.env_set_enabled, forced_off.enabled,
                            pinned_on.matched, pinned_on.run);
    assert(forced_off.enabled == false);
    assert(rovnou::KnobsBanner::render(forced_off).find("rovnou=off") !=
           std::string::npos);
    unsetenv("LORR_ROVNOU");
}

// Today no map ships. This guard fails the day one does, which is the day
// rovnou/tests/off_identity_test.sh (which asserts `rovnou=off` with the env
// unset on random-64-64-10) must be taught about the pin.
void test_no_map_ships_yet() {
    for (std::size_t i = 0; i < rovnou::kMapProfileCount; ++i) {
        if (rovnou::kMapProfiles[i].run) {
            std::cerr << "map '" << rovnou::kMapProfiles[i].name
                      << "' now ships (run: true).\n"
                      << "Update rovnou/tests/off_identity_test.sh: with the "
                         "env unset that map's banner is now rovnou=on.\n";
            assert(false && "a map ships: update off_identity_test.sh");
        }
    }
}

}  // namespace

int main() {
    test_pin_enabled_truth_table();
    test_env_presence_is_observable();
    test_banner_reports_the_effective_value();
    test_no_map_ships_yet();
    std::cout << "ship_pin: OK\n";
    return 0;
}
