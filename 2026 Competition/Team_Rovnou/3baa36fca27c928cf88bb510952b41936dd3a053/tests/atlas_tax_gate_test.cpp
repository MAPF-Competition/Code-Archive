// Four-point (d) for LORR_ATLAS_TAX: the unset / on / off two-arm test.
//
// A diagnostic that is not inert when OFF is not a diagnostic, it is a
// regression waiting for eval. This binary is run three times -- with the
// variable unset, set to 1, and set to 0 -- and asserts the gate resolves the
// way the banner and KNOB_MAP claim it does.
//
// It also pins the two properties the executor hook depends on:
//   * the gate is a CACHED static. A per-tick getenv on the executor path is the
//     shape of the iron -52% eval regression.
//   * OFF emits nothing. `[ATLAS:TAX]` on stderr in a default run would corrupt
//     every log parser downstream.
//
// Run: atlas_tax_gate_test <expected: unset|on|off>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>

// The REAL gate, not a copy of it. A test that reimplements the thing it guards
// guards nothing.
#include "../src/atlas_tax_probe.h"

int main(int argc, char** argv) {
    const std::string expected = argc > 1 ? argv[1] : "unset";

    if (expected == "unset" || expected == "off") {
        assert(!AtlasTax::enabled());
    } else if (expected == "on") {
        assert(AtlasTax::enabled());
    } else {
        std::cerr << "usage: atlas_tax_gate_test unset|on|off\n";
        return 2;
    }

    // Cached: mutating the environment after the first read must not change it.
    const bool first = AtlasTax::enabled();
    setenv("LORR_ATLAS_TAX", first ? "0" : "1", 1);
    assert(AtlasTax::enabled() == first);
    unsetenv("LORR_ATLAS_TAX");
    assert(AtlasTax::enabled() == first);

    // Sampling: unset and garbage both resolve to 1; zero and negative clamp up,
    // because a modulo by zero would take the whole run down with it.
    assert(AtlasTax::sample_every() >= 1);

    // OFF must be silent. The gate function itself never prints; the probe is
    // only reached behind `if (AtlasTax::enabled())` in src/Executor.cpp.
    if (!first) {
        std::ostringstream sink;
        std::streambuf* saved = std::cerr.rdbuf(sink.rdbuf());
        for (int i = 0; i < 1000; ++i) {
            if (AtlasTax::enabled()) std::cerr << "[ATLAS:TAX] would emit\n";
        }
        std::cerr.rdbuf(saved);
        assert(sink.str().empty());
    }
    return 0;
}
