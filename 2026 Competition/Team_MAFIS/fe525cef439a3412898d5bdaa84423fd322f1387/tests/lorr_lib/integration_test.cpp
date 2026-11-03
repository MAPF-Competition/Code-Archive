#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"
#include "lorr_lib/CandidatePruner.h"

int main() {
    // 10x10 all-free grid
    std::vector<int> grid(100, 0);
    std::vector<int> task_endpoints = {0, 9, 90, 99};

    lorr::PreprocessConfig cfg;
    cfg.max_keys = 10;
    cfg.traffic_walks = 200;
    cfg.walk_length = 30;
    auto pd = lorr::preprocess::run(grid, 10, 10, task_endpoints, cfg);
    assert(pd.rows == 10 && pd.cols == 10);

    lorr::CandidatePruner pruner(10, 10);
    for (size_t i = 0; i < task_endpoints.size(); ++i) {
        pruner.add_task((int)i, task_endpoints[i]);
    }

    // Agent at (5,5) = cell 55. Top-2 should include two closest corners of 4.
    auto cands = pruner.top_k(55, 2);
    assert((int)cands.size() == 2);

    // h_table lookup: find the BFS distance from key 0 (if it was picked) to cell 55.
    // Since max_keys=10 and task_endpoints.size()=4 plus samples, at least keys 0,9,90,99
    // should be in key_cells. Find the index.
    int k0_idx = -1;
    for (size_t i = 0; i < pd.key_cells.size(); ++i) {
        if (pd.key_cells[i] == 0) { k0_idx = (int)i; break; }
    }
    assert(k0_idx >= 0);
    assert(pd.h_table[k0_idx][55] == 10);  // Manhattan on 4-neighbor grid

    std::cout << "integration_test ok\n";
    return 0;
}
