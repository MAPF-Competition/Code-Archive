// S1-M0-2 probe gates (env-arm pattern like refine_test):
//   LORR_ALT=on  -- unseal ALT gradient queries above the exact-table limit
//                   (iron-scale). Landmarks are ALREADY built there; only the
//                   query gate blocked them (fallback was Manhattan for the
//                   99.55% guide-starved majority).
//   LORR_H0=on   -- skip the guide A*+FW phase entirely: the S1 decision-loop
//                   lower bound (gradient + PIBT only). Implies ALT queries.
// Both default OFF => shipped path untouched (R3: eval sets no env).
#include <cassert>
#include <cstdio>
#include <cstring>
#include "../src/dp_fork/h0_probe.h"
#include "../src/dp_fork/dist_oracle.h"
#include "../src/dp_fork/guide_admission.h"

int main(int argc, char** argv) {
    const char* arm = argc > 1 ? argv[1] : "off";
    if (std::strcmp(arm, "alt") == 0) {
        assert(DPFork::H0Probe::alt_override() && "LORR_ALT=on must unseal");
        assert(!DPFork::H0Probe::h0_enabled());
    } else if (std::strcmp(arm, "h0") == 0) {
        assert(DPFork::H0Probe::h0_enabled() && "LORR_H0=on must enable");
        assert(DPFork::H0Probe::alt_override() &&
               "H0 implies ALT gradients (no trajs to fall back on)");
    } else if (std::strcmp(arm, "m1") == 0) {
        assert(DPFork::DistOracle::alt_k() == 64);
        assert(DPFork::GuideAdmission::stuck_enabled());
        assert(DPFork::H0Probe::anti_osc_enabled());
    } else if (std::strcmp(arm, "alt_sel_mix") == 0) {
        assert(DPFork::DistOracle::alt_selection_mix());
        assert(std::strcmp(DPFork::DistOracle::alt_selection_name(), "mix") == 0);
    } else {
        assert(!DPFork::H0Probe::alt_override() && "default OFF");
        assert(!DPFork::H0Probe::h0_enabled() && "default OFF");
        assert(DPFork::DistOracle::alt_k() == 16 && "default ALT K");
        assert(!DPFork::DistOracle::alt_selection_mix() && "default ALT selection");
        assert(std::strcmp(DPFork::DistOracle::alt_selection_name(), "fp") == 0);
        assert(!DPFork::GuideAdmission::stuck_enabled() && "default backlog admission");
        assert(!DPFork::H0Probe::anti_osc_enabled() && "default anti-osc off");
    }
    std::printf("h0_probe_test (%s arm): OK\n", arm);
    return 0;
}
