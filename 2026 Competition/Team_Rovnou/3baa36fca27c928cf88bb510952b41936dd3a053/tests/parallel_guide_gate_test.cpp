#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../src/dp_fork/parallel_guide.h"

static void clear_defaults() {
    DPFork::guide_par_map_default() = false;
    DPFork::guide_par_batch_map_default() = 0;
    DPFork::guide_par_below_large_gate_map_default() = false;
}

static SharedEnvironment make_env(int rows, int cols) {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    return env;
}

int main(int argc, char** argv) {
    assert(argc == 2);
    clear_defaults();
    const char* mode = argv[1];

    if (std::strcmp(mode, "unset_default_off") == 0) {
        unsetenv("LORR_GUIDE_PAR");
        assert(!DPFork::guide_par_enabled());
    } else if (std::strcmp(mode, "unset_default_on") == 0) {
        unsetenv("LORR_GUIDE_PAR");
        DPFork::guide_par_map_default() = true;
        assert(DPFork::guide_par_enabled());
    } else if (std::strcmp(mode, "env_off_overrides") == 0) {
        setenv("LORR_GUIDE_PAR", "off", 1);
        DPFork::guide_par_map_default() = true;
        assert(!DPFork::guide_par_enabled());
    } else if (std::strcmp(mode, "env_on_overrides") == 0) {
        setenv("LORR_GUIDE_PAR", "on", 1);
        assert(DPFork::guide_par_enabled());
    } else if (std::strcmp(mode, "batch_map_default") == 0) {
        unsetenv("LORR_GUIDE_PAR_BATCH");
        DPFork::guide_par_batch_map_default() = 256;
        assert(DPFork::guide_par_batch_size(1000) == 256);
        assert(DPFork::guide_par_batch_size(16) == 16);
    } else if (std::strcmp(mode, "batch_fallback") == 0) {
        unsetenv("LORR_GUIDE_PAR_BATCH");
        assert(DPFork::guide_par_batch_size(1000) == 128);
    } else if (std::strcmp(mode, "batch_env_overrides") == 0) {
        setenv("LORR_GUIDE_PAR_BATCH", "64", 1);
        DPFork::guide_par_batch_map_default() = 256;
        assert(DPFork::guide_par_batch_size(1000) == 64);
    } else if (std::strcmp(mode, "small_map_env_on_requires_eligibility") == 0) {
        setenv("LORR_GUIDE_PAR", "on", 1);
        SharedEnvironment env = make_env(140, 500);
        assert(!DPFork::guide_par_allowed(&env));
        DPFork::guide_par_below_large_gate_map_default() = true;
        assert(DPFork::guide_par_allowed(&env));
    } else if (std::strcmp(mode, "eligible_unset_still_off") == 0) {
        unsetenv("LORR_GUIDE_PAR");
        DPFork::guide_par_below_large_gate_map_default() = true;
        SharedEnvironment env = make_env(140, 500);
        assert(!DPFork::guide_par_allowed(&env));
    } else if (std::strcmp(mode, "large_map_env_on_allowed") == 0) {
        setenv("LORR_GUIDE_PAR", "on", 1);
        SharedEnvironment env = make_env(1912, 1800);
        assert(DPFork::guide_par_allowed(&env));
    } else if (std::strcmp(mode, "quantum_unset_off") == 0) {
        unsetenv("LORR_GUIDE_ASTAR_QUANTUM");
        setenv("LORR_ORIENT", "off", 1);
        SharedEnvironment env = make_env(1912, 1800);
        assert(DPFork::guide_astar_quantum_expansion_limit(&env) == 0);
    } else if (std::strcmp(mode, "quantum_on_large") == 0) {
        setenv("LORR_GUIDE_ASTAR_QUANTUM", "64", 1);
        setenv("LORR_ORIENT", "off", 1);
        SharedEnvironment env = make_env(1912, 1800);
        assert(DPFork::guide_astar_quantum_expansion_limit(&env) == 64);
    } else if (std::strcmp(mode, "quantum_off_large") == 0) {
        setenv("LORR_GUIDE_ASTAR_QUANTUM", "off", 1);
        setenv("LORR_ORIENT", "off", 1);
        SharedEnvironment env = make_env(1912, 1800);
        assert(DPFork::guide_astar_quantum_expansion_limit(&env) == 0);
    } else if (std::strcmp(mode, "quantum_on_small_inert") == 0) {
        setenv("LORR_GUIDE_ASTAR_QUANTUM", "64", 1);
        setenv("LORR_ORIENT", "off", 1);
        SharedEnvironment env = make_env(140, 500);
        assert(DPFork::guide_astar_quantum_expansion_limit(&env) == 0);
    } else {
        assert(false && "unknown parallel_guide_gate_test mode");
    }

    std::printf("parallel_guide_gate_test %s: ok\n", mode);
    return 0;
}
