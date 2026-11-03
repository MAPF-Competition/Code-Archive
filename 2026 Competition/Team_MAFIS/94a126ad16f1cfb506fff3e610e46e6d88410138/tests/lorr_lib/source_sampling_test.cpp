#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 4x4 grid, 0=free, 1=obstacle
    // 0 0 0 0
    // 0 1 1 0
    // 0 1 1 0
    // 0 0 0 0
    std::vector<int> grid = {0,0,0,0, 0,1,1,0, 0,1,1,0, 0,0,0,0};
    int rows = 4, cols = 4;
    std::vector<int> task_endpoints = {0, 5 /* obstacle, must be dropped */, 15};

    auto keys = lorr::preprocess::sample_key_cells(grid, rows, cols, task_endpoints, /*max_keys=*/100);
    // Must include free task endpoints, drop obstacle task endpoints, include at least one sample from each connected free region.
    assert(!keys.empty());
    // 0 and 15 are free, 5 is obstacle
    bool has_0 = false, has_15 = false, has_5 = false;
    for (int c : keys) {
        if (c == 0) has_0 = true;
        if (c == 15) has_15 = true;
        if (c == 5) has_5 = true;
    }
    assert(has_0);
    assert(has_15);
    assert(!has_5);

    std::cout << "source_sampling_test ok\n";
    return 0;
}
