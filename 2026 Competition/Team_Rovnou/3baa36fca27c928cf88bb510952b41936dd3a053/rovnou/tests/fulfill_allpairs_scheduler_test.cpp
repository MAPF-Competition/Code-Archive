#include <cassert>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "SharedEnv.h"
#include "../../src/dp_fork/default_scan_replica.h"
#include "../../src/dp_fork/dist_oracle.h"

namespace {

SharedEnvironment make_detour_environment() {
    SharedEnvironment env;
    env.rows = 7;
    env.cols = 7;
    env.map.assign(49, 0);
    for (int row = 0; row < 6; ++row) {
        env.map[row * env.cols + 3] = 1;
    }
    return env;
}

std::string read_scheduler_source() {
    std::ifstream input("../src/TaskScheduler.cpp");
    assert(input.good());
    std::ostringstream contents;
    contents << input.rdbuf();
    return contents.str();
}

}  // namespace

int main() {
    assert(!DPFork::AllPairs::parse_on(nullptr));
    assert(DPFork::AllPairs::parse_on("on"));
    assert(!DPFork::AllPairs::parse_on("off"));

    setenv("LORR_ALLPAIRS", "on", 1);
    SharedEnvironment env = make_detour_environment();
    DPFork::DistOracle::init(&env, 4, 64);

    assert(DPFork::AllPairs::state().ready);
    assert(DPFork::DistOracle::st().goal_tables.empty());

    int distance = -1;
    assert(DPFork::DistOracle::try_ready_exact_distance(
        &env, 2, 4, distance));
    assert(distance == 14);
    assert(DPFork::DistOracle::ready_exact_goal(4));

    using DPFork::DefaultScanReplica::should_use_exact_consumer;
    assert(should_use_exact_consumer(true, true, false, true));
    assert(should_use_exact_consumer(true, true, true, false));
    assert(should_use_exact_consumer(true, false, true, false));
    assert(!should_use_exact_consumer(true, true, false, false));
    assert(!should_use_exact_consumer(true, false, false, true));
    assert(!should_use_exact_consumer(false, true, false, true));

    const std::string scheduler_source = read_scheduler_source();
    assert(scheduler_source.find("should_use_exact_consumer") !=
           std::string::npos);
    assert(scheduler_source.find("DPFork::DistOracle::try_ready_exact_distance(") !=
           std::string::npos);
    assert(scheduler_source.find("DPFork::DistOracle::ready_exact_goal(root)") !=
           std::string::npos);

    unsetenv("LORR_ALLPAIRS");
    return 0;
}
