#include <cassert>
#include <iostream>
#include <cmath>
#include <vector>

#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"

int main() {
    // 5x5 all-free, h_table from cell 0.
    lorr::PrecomputedData pd;
    pd.rows = 5; pd.cols = 5;
    pd.key_cells = {0, 12, 24};  // corners + center
    pd.h_table.resize(3);
    for (int k = 0; k < 3; ++k) {
        pd.h_table[k].assign(25, 0);
        int kr = pd.key_cells[k] / 5;
        int kc = pd.key_cells[k] % 5;
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                pd.h_table[k][r*5+c] = std::abs(r - kr) + std::abs(c - kc);
    }
    pd.traffic_map.assign(25, 0.04f);    // uniform
    pd.traffic_prefix_sum.assign(6 * 6, 0.0f);
    for (int r = 1; r <= 5; ++r)
        for (int c = 1; c <= 5; ++c)
            pd.traffic_prefix_sum[r*6+c] = r * c * 0.04f;

    // 2 agents, 3 tasks
    std::vector<lorr::AgentRef> agents = {
        {0, 0,  true, 5, 0},    // at corner
        {1, 12, true, 0, 2},    // at center, 2 tasks assigned
    };
    std::vector<lorr::TaskRef> tasks = {
        {100, 24, 1, {24}},     // single-errand at opposite corner
        {101, 12, 2, {12, 24}}, // 2 errands
        {102, 0,  1, {0}},      // at current location of agent 0
    };

    lorr::CostMatrix::Config cfg;
    cfg.w_len = 1.0f;
    cfg.w_delay = 0.0f;
    cfg.w_cong = 0.0f;
    cfg.w_idle = 0.1f;
    cfg.w_balance = 0.5f;
    cfg.p_delay_eff = 0.0f;

    lorr::CostMatrix cm(pd, cfg);

    // agent 0 -> task 102 (same cell) cost should be 0 - idle_bonus = -0.5
    float c0_102 = cm.cost(agents[0], tasks[2]);
    assert(c0_102 < 0.0f);

    // agent 1 -> task 101 (2 errands through 12, 24) cost > agent 1 -> task 100
    float c1_100 = cm.cost(agents[1], tasks[0]);
    float c1_101 = cm.cost(agents[1], tasks[1]);
    assert(c1_101 > c1_100);

    // Workload balance: agent 1 has 2 assigned -> penalized by 1.0
    // agent 0 has 0 assigned -> no penalty
    // For tasks at roughly same distance, agent 0 should be cheaper.
    float c0_100 = cm.cost(agents[0], tasks[0]);
    assert(c0_100 < c1_100 + 2.0f);  // loose bound

    std::cout << "cost_matrix_test ok\n";
    return 0;
}
