#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Assignment.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"

int main() {
    // Same setup as Hungarian test — min-cost flow on sparse candidates must match.
    lorr::PrecomputedData pd;
    pd.rows = 1; pd.cols = 3;
    pd.key_cells = {0, 1, 2};
    pd.h_table = {{1,10,5}, {10,1,5}, {10,10,1}};
    pd.traffic_map.assign(3, 0.0f);
    pd.traffic_prefix_sum.assign(2*4, 0.0f);

    std::vector<lorr::AgentRef> agents = {
        {0, 0, true, 0, 0},
        {1, 1, true, 0, 0},
        {2, 2, true, 0, 0},
    };
    std::vector<lorr::TaskRef> tasks = {
        {100, 0, 1, {0}},
        {101, 1, 1, {1}},
        {102, 2, 1, {2}},
    };
    std::vector<std::vector<int>> candidates = {
        {100, 101, 102}, {100, 101, 102}, {100, 101, 102}
    };

    lorr::CostMatrix::Config cfg; cfg.w_len = 1.0f;
    lorr::CostMatrix cm(pd, cfg);

    lorr::MinCostFlowSolver solver;
    auto a = solver.solve(agents, tasks, candidates, cm, 1000);
    assert((int)a.size() == 3);
    assert(a[0] == 100);
    assert(a[1] == 101);
    assert(a[2] == 102);

    std::cout << "assignment_min_cost_flow_test ok\n";
    return 0;
}
