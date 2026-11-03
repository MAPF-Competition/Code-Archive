// LORR_ALT three-state gate (iron ALT pin, 2026-07-03): 1 = force on,
// 0 = force off (the A/B kill switch that beats the per-map pin),
// -1 = unset (map_config alt_fallback decides). Env-arm pattern.
// Self-contained on h0_probe.h so the eval all-targets build never needs
// framework headers here.
#include <cassert>
#include <cstdio>
#include <cstring>
#include "../src/dp_fork/h0_probe.h"

int main(int argc, char** argv) {
    const char* arm = argc > 1 ? argv[1] : "unset";
    if (std::strcmp(arm, "on") == 0) {
        assert(DPFork::H0Probe::alt_env_tristate() == 1);
    } else if (std::strcmp(arm, "off") == 0) {
        assert(DPFork::H0Probe::alt_env_tristate() == 0 &&
               "LORR_ALT=off must force-disable over the map pin");
    } else {
        assert(DPFork::H0Probe::alt_env_tristate() == -1 &&
               "unset => map_config alt_fallback decides");
    }
    std::printf("alt_tristate_test (%s arm): OK\n", arm);
    return 0;
}
