#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 corridor layout
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    std::vector<int> task_endpoints = {0, 4, 10, 14};  // 4 corners

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 4;
    cfg.traffic_walks = 500;
    cfg.walk_length = 20;
    cfg.time_limit_ms = 30'000;

    auto pd = lorr::preprocess::run(grid, rows, cols, task_endpoints, cfg);

    assert(pd.rows == 3 && pd.cols == 5);
    assert(!pd.h_table.empty());
    assert(pd.h_table.size() == pd.key_cells.size());
    assert((int)pd.traffic_map.size() == rows * cols);
    assert((int)pd.traffic_prefix_sum.size() == (rows + 1) * (cols + 1));
    assert(!pd.bottleneck_cells.empty());
    assert(pd.bottleneck_set.count(7) == 1);   // corridor cell
    assert((int)pd.region_class.size() == rows * cols);
    assert(pd.region_class[2] == lorr::RegionClass::UNKNOWN);   // obstacle

    std::cout << "preprocess_run_test ok\n";
    return 0;
}
