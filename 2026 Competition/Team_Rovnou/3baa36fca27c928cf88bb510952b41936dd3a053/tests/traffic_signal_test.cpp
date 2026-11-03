// Unit test for src/dp_fork/traffic_signal.h — the LORR_TRAFFIC master gate.
//
// The gate's only production consumer is the executor's diagnostic sensor; the
// raw-planned-occupancy scheduler/executor CONTROL knobs were reverted after
// they were measured to freeze/regress (see traffic_signal.h history). This
// test pins what remains: the three-state gate (on/off/unset->map default) and
// determinism.
//
// Pure logic, no framework headers; compiled standalone by make test-standalone
// in three arms (the env gate caches its read, so each override needs its own
// process):
//   /tmp/ts_test              (unset: per-map default decides)
//   LORR_TRAFFIC=on  ... on   (forced on)
//   LORR_TRAFFIC=off ... off  (forced off beats a map default)
#include <cassert>
#include <cstring>

#include "../src/dp_fork/traffic_signal.h"

namespace TS = DPFork::TrafficSignal;

static void test_gate(bool forced_on, bool forced_off) {
    TS::map_default_w() = 0;
    if (forced_on) {
        assert(TS::env_override() == 1);
        assert(TS::enabled());                 // env on wins
        TS::map_default_w() = 0;
        assert(TS::enabled());                 // still on (env beats map)
    } else if (forced_off) {
        assert(TS::env_override() == -1);
        assert(!TS::enabled());
        TS::map_default_w() = 5;               // env off WINS over a map default
        assert(!TS::enabled());
    } else {
        assert(TS::env_override() == 0);
        assert(!TS::enabled());                // unset + default 0 -> off
        TS::map_default_w() = 2;
        assert(TS::enabled());                 // unset follows the map default
    }
    TS::map_default_w() = 0;
}

// R5: the cached env read is stable across calls (pure, no RNG/clock).
static void test_determinism() {
    const bool a = TS::enabled();
    const bool b = TS::enabled();
    assert(a == b);
    assert(TS::env_override() == TS::env_override());
}

int main(int argc, char** argv) {
    const bool forced_on = argc > 1 && std::strcmp(argv[1], "on") == 0;
    const bool forced_off = argc > 1 && std::strcmp(argv[1], "off") == 0;
    test_gate(forced_on, forced_off);
    test_determinism();
    return 0;
}
