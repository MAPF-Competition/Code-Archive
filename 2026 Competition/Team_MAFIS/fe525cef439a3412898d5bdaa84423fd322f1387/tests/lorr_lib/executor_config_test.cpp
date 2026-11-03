#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include "lorr_lib/ExecutorConfig.h"

int main() {
    std::string tmp = "/tmp/test_executor_params.json";
    {
        std::ofstream f(tmp);
        f << R"({
  "default":       { "tau": 0.55, "lookahead": 4, "drift_threshold_multiplier": 1.0 },
  "maze-32-32-2":  { "tau": 0.60, "lookahead": 5, "drift_threshold_multiplier": 1.0 },
  "iron_harvest":  { "tau": 0.50, "lookahead": 3, "drift_threshold_multiplier": 1.5 }
})";
    }

    auto all = lorr::ExecutorConfig::load(tmp);
    auto maze = all.for_map("maze-32-32-2.map");
    assert(std::fabs(maze.tau - 0.60f) < 1e-6);
    assert(maze.lookahead == 5);

    auto iron = all.for_map("iron_harvest/scene.map");
    assert(std::fabs(iron.tau - 0.50f) < 1e-6);
    assert(iron.lookahead == 3);
    assert(std::fabs(iron.drift_threshold_multiplier - 1.5f) < 1e-6);

    auto unknown = all.for_map("/some/other.map");
    assert(std::fabs(unknown.tau - 0.55f) < 1e-6);

    std::cout << "executor_config_test ok\n";
    return 0;
}
