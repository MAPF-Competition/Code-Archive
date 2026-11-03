// Wiring guard for the LORR_A0_PROBE separation (NMSDP26 R1a residual).
//
// resolve_probe_config() is the single resolution seam for A0 probe state.
// Every consumer outside anneal_exec.h (whose legacy admission getenv is
// pinned by tests/runtime_tuning_guard_test.sh) must read the probe through
// probe_config_from_env(), never through a direct legacy-knob parse. A direct
// parse in TaskScheduler.cpp made the [Knobs] a0_sched_quota banner disagree
// with the actual plan() quota path. Source-scan style follows
// determinism_guard_test.cpp; cwd is rovnou/ under both test harnesses.

#include <cassert>
#include <fstream>
#include <sstream>
#include <string>

namespace {

std::string read_file(const std::string& path) {
    std::ifstream stream(path);
    assert(stream.good());
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    return buffer.str();
}

int count_occurrences(const std::string& haystack, const std::string& needle) {
    int count = 0;
    for (std::size_t pos = haystack.find(needle);
         pos != std::string::npos;
         pos = haystack.find(needle, pos + needle.size())) {
        ++count;
    }
    return count;
}

void test_scan_detects_known_literals() {
    // Positive control: the scanner must see the pinned legacy getenv that
    // runtime_tuning_guard_test.sh requires to stay in anneal_exec.h.
    const std::string anneal = read_file("../src/dp_fork/anneal_exec.h");
    assert(count_occurrences(anneal,
                             "std::getenv(\"LORR_ANNEAL_ADMISSION\")") == 1);
}

void test_task_scheduler_has_no_direct_legacy_probe_parse() {
    // The scheduler must not read the legacy admission knob at all; its only
    // probe source is the shared resolution seam.
    const std::string scheduler = read_file("../src/TaskScheduler.cpp");
    assert(count_occurrences(scheduler, "LORR_ANNEAL_ADMISSION") == 0);
    assert(count_occurrences(scheduler, "probe_config_from_env") >= 2);
}

void test_planner_has_no_direct_legacy_probe_parse() {
    // planner.cpp reads the probe only through probe_config_from_env().
    const std::string planner = read_file("../src/dp_fork/planner.cpp");
    assert(count_occurrences(planner, "LORR_ANNEAL_ADMISSION") == 0);
    assert(count_occurrences(planner, "probe_config_from_env") >= 1);
}

}  // namespace

int main() {
    test_scan_detects_known_literals();
    test_task_scheduler_has_no_direct_legacy_probe_parse();
    test_planner_has_no_direct_legacy_probe_parse();
    return 0;
}
