#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../src/dp_fork/flow.h"

int main(int argc, char** argv) {
    const char* mode = argc > 1 ? argv[1] : "";
    DPFork::fw_replan_cap_map_default() = 0;
    DPFork::fw_map_default() = true;
    unsetenv("LORR_FW");
    unsetenv("LORR_FW_REALLOC");
    unsetenv("LORR_FW_REPLAN_CAP");

    if (std::strcmp(mode, "unset_default_zero") == 0) {
        assert(DPFork::fw_replan_cap() == 0);
    } else if (std::strcmp(mode, "map_default") == 0) {
        DPFork::fw_replan_cap_map_default() = 128;
        assert(DPFork::fw_replan_cap() == 128);
    } else if (std::strcmp(mode, "env_overrides") == 0) {
        DPFork::fw_replan_cap_map_default() = 128;
        setenv("LORR_FW_REPLAN_CAP", "64", 1);
        assert(DPFork::fw_replan_cap() == 64);
    } else if (std::strcmp(mode, "env_zero_unbounded") == 0) {
        DPFork::fw_replan_cap_map_default() = 128;
        setenv("LORR_FW_REPLAN_CAP", "0", 1);
        assert(DPFork::fw_replan_cap() == 0);
    } else if (std::strcmp(mode, "negative_falls_back") == 0) {
        DPFork::fw_replan_cap_map_default() = 128;
        setenv("LORR_FW_REPLAN_CAP", "-7", 1);
        assert(DPFork::fw_replan_cap() == 128);
    } else if (std::strcmp(mode, "fw_realloc_disables_fw") == 0) {
        setenv("LORR_FW_REALLOC", "on", 1);
        assert(!DPFork::fw_enabled());
    } else if (std::strcmp(mode, "fw_realloc_overrides_fw_on") == 0) {
        setenv("LORR_FW", "on", 1);
        setenv("LORR_FW_REALLOC", "on", 1);
        assert(!DPFork::fw_enabled());
    } else {
        assert(false && "unknown fw_replan_cap_test mode");
    }

    std::printf("fw_replan_cap_test %s: ok\n", mode);
    return 0;
}
