#include <cassert>
#include <cmath>
#include <iostream>
#include <fstream>
#include <string>
#include "lorr_lib/SchedulerConfig.h"

int main() {
    // Write a temp config file
    std::string tmp = "/tmp/test_scheduler_params.json";
    {
        std::ofstream f(tmp);
        f << R"({
  "default":          { "solver": "greedy_lns", "k_prune": 30, "destroy_frac": 0.07, "w_len": 1.0, "w_delay": 0.5, "w_cong": 1.0, "w_idle": 0.1, "w_balance": 0.5 },
  "maze-32-32-2":    { "solver": "hungarian", "k_prune": 20, "destroy_frac": 0.10, "w_cong": 2.0 },
  "iron_harvest":    { "solver": "greedy_lns", "k_prune": 50, "destroy_frac": 0.03 }
})";
    }

    auto all = lorr::SchedulerConfig::load(tmp);

    auto maze = all.for_map("maps/maze-32-32-2.map");
    assert(maze.solver == "hungarian");
    assert(maze.k_prune == 20);
    assert(std::abs(maze.destroy_frac - 0.10f) < 1e-6);
    assert(std::abs(maze.w_cong - 2.0f) < 1e-6);
    // Unspecified fields should come from default
    assert(std::abs(maze.w_len - 1.0f) < 1e-6);

    auto ironh = all.for_map("scene_mp_2p_01.map");  // iron_harvest substring doesn't match — falls back to default
    // Actually use a matching map name
    auto ironh2 = all.for_map("iron_harvest/maps/scene.map");
    assert(ironh2.solver == "greedy_lns");
    assert(ironh2.k_prune == 50);

    auto unknown = all.for_map("/path/to/some_random_map.map");
    assert(unknown.solver == "greedy_lns");  // default
    assert(unknown.k_prune == 30);

    std::cout << "scheduler_config_test ok\n";
    return 0;
}
