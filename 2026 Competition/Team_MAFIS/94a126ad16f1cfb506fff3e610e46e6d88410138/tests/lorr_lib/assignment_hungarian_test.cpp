#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Assignment.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"

int main() {
    // 3 agents, 3 tasks with crossed optimal.
    // costs:
    //   a0 -> t100: 10, t101: 1,  t102: 5
    //   a1 -> t100: 2,  t101: 10, t102: 7
    //   a2 -> t100: 5,  t101: 3,  t102: 10
    // Hungarian optimum: a0->t101 (1), a1->t100 (2), a2->t102 (10) = 13
    // Greedy would pick a1->t100 (2), a0->t101 (1), a2->t102 (10) = 13 (same here).
    // Construct with different structure to distinguish.
    // Actually crafted:
    //   a0: t100=1,  t101=10, t102=5
    //   a1: t100=10, t101=1,  t102=5
    //   a2: t100=10, t101=10, t102=1
    // Greedy order a0 first -> a0:t100(1), a1:t101(1), a2:t102(1) = 3 (optimal)
    // So greedy == Hungarian here. Test mainly confirms Hungarian gives optimal.

    lorr::PrecomputedData pd;
    pd.rows = 1; pd.cols = 3;
    pd.key_cells = {0, 1, 2};
    pd.h_table.assign(3, std::vector<int>(3));
    // Synthetic: h_table[k][c] = cost we want for agent at cell k to task at cell c.
    // cost(a, t) = w_len * path = pd.h_table[agent_key_idx][task_cell].
    // agent cells = {0,1,2}; task cells via errand_cells = {0,1,2}.
    pd.h_table[0] = {1, 10, 5};   // agent at 0 -> task at 0=1, task at 1=10, task at 2=5
    pd.h_table[1] = {10, 1, 5};
    pd.h_table[2] = {10, 10, 1};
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

    lorr::HungarianSolver hungarian;
    auto assignment = hungarian.solve(agents, tasks, candidates, cm, 1000);
    assert((int)assignment.size() == 3);
    assert(assignment[0] == 100);
    assert(assignment[1] == 101);
    assert(assignment[2] == 102);

    // Duplicate-claim test: 2 agents, 1 task -> one gets task, other gets -1.
    std::vector<lorr::AgentRef> agents2 = {
        {0, 0, true, 0, 0},
        {1, 1, true, 0, 0},
    };
    std::vector<lorr::TaskRef> tasks2 = { {100, 0, 1, {0}} };
    std::vector<std::vector<int>> candidates2 = { {100}, {100} };
    auto a2 = hungarian.solve(agents2, tasks2, candidates2, cm, 1000);
    assert((int)a2.size() == 2);
    int taken = 0;
    for (int x : a2) if (x == 100) taken++;
    assert(taken == 1);

    std::cout << "assignment_hungarian_test ok\n";
    return 0;
}
