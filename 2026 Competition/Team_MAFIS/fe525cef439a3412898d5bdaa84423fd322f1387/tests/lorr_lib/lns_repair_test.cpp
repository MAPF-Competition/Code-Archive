#include <cassert>
#include <iostream>
#include <cmath>
#include <unordered_map>
#include <vector>
#include "lorr_lib/LNSRepair.h"
#include "lorr_lib/Assignment.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"

int main() {
    // 3 agents, 3 tasks, crossed optimum.
    lorr::PrecomputedData pd;
    pd.rows = 1; pd.cols = 3;
    pd.key_cells = {0,1,2};
    pd.h_table = {{1,10,5},{10,1,5},{10,10,1}};
    pd.traffic_map.assign(3,0); pd.traffic_prefix_sum.assign(8,0);

    std::vector<lorr::AgentRef> agents = {
        {0,0,true,0,0}, {1,1,true,0,0}, {2,2,true,0,0}
    };
    std::vector<lorr::TaskRef> tasks = {
        {100,0,1,{0}}, {101,1,1,{1}}, {102,2,1,{2}}
    };
    std::vector<std::vector<int>> candidates = {
        {100,101,102}, {100,101,102}, {100,101,102}
    };

    lorr::CostMatrix::Config cfg; cfg.w_len = 1.0f;
    lorr::CostMatrix cm(pd, cfg);

    // Seed with bad assignment
    std::vector<int> bad = {102, 100, 101};  // costs 5, 10, 10 = 25
    lorr::LNSRepair::Config lns_cfg;
    lns_cfg.destroy_frac = 0.5f;
    lns_cfg.max_iterations = 50;
    lns_cfg.seed = 1;

    lorr::LNSRepair lns(lns_cfg);
    auto improved = lns.improve(bad, agents, tasks, candidates, cm, 1000);

    // Check total cost dropped
    float orig_cost = 0, new_cost = 0;
    std::unordered_map<int, const lorr::TaskRef*> tbi;
    for (const auto& t : tasks) tbi[t.task_id] = &t;
    for (size_t i = 0; i < agents.size(); ++i) {
        if (bad[i] >= 0) orig_cost += cm.cost(agents[i], *tbi[bad[i]]);
        if (improved[i] >= 0) new_cost += cm.cost(agents[i], *tbi[improved[i]]);
    }
    assert(new_cost <= orig_cost);
    // Optimum sum = 3 (1+1+1); any reasonable LNS should find it.
    assert(new_cost <= 3.01f);

    std::cout << "lns_repair_test ok\n";
    return 0;
}
