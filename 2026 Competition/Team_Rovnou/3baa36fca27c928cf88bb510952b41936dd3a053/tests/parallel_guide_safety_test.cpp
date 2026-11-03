// Unit test for guide-path parallelization safety gates.
//
// The parallel guide builder runs A* workers concurrently. On large maps,
// A* uses DistOracle::goal_table(), which mutates a process-global LRU cache
// and returns raw pointers whose lifetime is only safe while the cache is not
// concurrently mutated. The guide-par gate must therefore reject the lazy exact
// oracle tier unless a read-only all-pairs artifact is active.

#include <cassert>
#include <cstdio>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/dist_oracle.h"
#include "../src/dp_fork/parallel_guide.h"

namespace {

SharedEnvironment make_open_env(int rows, int cols) {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.map.assign(static_cast<std::size_t>(rows * cols), 0);
    return env;
}

}  // namespace

int main() {
    SharedEnvironment env = make_open_env(8, 8);

    DPFork::DistOracle::exact_table_limit() = 1000000;
    DPFork::DistOracle::init(&env, 1, 64);
    assert(!DPFork::guide_par_dist_oracle_safe());

    DPFork::DistOracle::exact_table_limit() = 0;
    DPFork::DistOracle::init(&env, 1, 64);
    assert(DPFork::guide_par_dist_oracle_safe());

    std::printf("parallel_guide_safety_test: ok\n");
    return 0;
}
