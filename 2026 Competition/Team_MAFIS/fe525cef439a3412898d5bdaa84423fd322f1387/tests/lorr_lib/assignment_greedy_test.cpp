#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Assignment.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"

int main() {
    // Construct a minimal problem: 3 agents, 3 tasks, 5x5 grid.
    lorr::PrecomputedData pd;
    pd.rows = 5; pd.cols = 5;
    pd.key_cells = {0, 4, 20, 24};
    pd.h_table.assign(4, std::vector<int>(25));
    for (int k = 0; k < 4; ++k) {
        int kr = pd.key_cells[k] / 5, kc = pd.key_cells[k] % 5;
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                pd.h_table[k][r*5+c] = std::abs(r-kr) + std::abs(c-kc);
    }
    pd.traffic_map.assign(25, 0.0f);
    pd.traffic_prefix_sum.assign(36, 0.0f);

    std::vector<lorr::AgentRef> agents = {
        {0, 0,  true, 0, 0},
        {1, 4,  true, 0, 0},
        {2, 20, true, 0, 0},
    };
    std::vector<lorr::TaskRef> tasks = {
        {100, 0,  1, {0}},
        {101, 4,  1, {4}},
        {102, 20, 1, {20}},
    };
    // Candidates: each agent gets all 3 tasks.
    std::vector<std::vector<int>> candidates = {
        {100, 101, 102},
        {100, 101, 102},
        {100, 101, 102},
    };

    lorr::CostMatrix::Config cfg;
    cfg.w_len = 1.0f;
    lorr::CostMatrix cm(pd, cfg);

    lorr::GreedySolver solver;
    auto assignment = solver.solve(agents, tasks, candidates, cm, /*time_limit_ms=*/1000);

    // Expected: each agent picked its closest task
    assert((int)assignment.size() == 3);
    assert(assignment[0] == 100);
    assert(assignment[1] == 101);
    assert(assignment[2] == 102);

    std::cout << "assignment_greedy_test ok\n";
    return 0;
}
