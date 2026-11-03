// Unit tests for src/reassignment.h — ATPP-style lag-triggered local
// Hungarian reassignment (Kumagai & Okumura, arXiv:2605.07744, adapted to
// lifelong: realized lag replaces LaCAM path-cost feedback).
//
// Pure logic — no framework dependencies; compiled standalone by
// `make test-standalone`.
#include <cassert>
#include <vector>

#include "../src/reassignment.h"

using Reassignment::LagEntry;
using Reassignment::compute_lag;
using Reassignment::hungarian;
using Reassignment::select_laggers;

static long long total_cost(const std::vector<std::vector<long long>>& cost,
                            const std::vector<int>& asg) {
    long long t = 0;
    for (size_t r = 0; r < asg.size(); ++r) {
        assert(asg[r] >= 0 && asg[r] < static_cast<int>(cost[r].size()));
        t += cost[r][asg[r]];
    }
    return t;
}

int main() {
    // ---- compute_lag: elapsed + remaining - original estimate ----
    // Assigned at t=10 with estimate 15; at t=20 still 12 away -> 7 behind.
    assert(compute_lag(20, 10, 15, 12) == 7);
    // On schedule: elapsed 5, remaining 10, estimate 15 -> lag 0.
    assert(compute_lag(15, 10, 15, 10) == 0);
    // Ahead of schedule is negative.
    assert(compute_lag(12, 10, 15, 10) == -3);

    // ---- select_laggers: min-lag filter, descending order, cap ----
    {
        std::vector<LagEntry> in = {{0, 5}, {1, 30}, {2, 8}, {3, 12}, {4, -2}};
        auto out = select_laggers(in, 2, 8);
        assert(out.size() == 2);
        assert(out[0].agent == 1 && out[0].lag == 30);
        assert(out[1].agent == 3 && out[1].lag == 12);
    }
    {
        std::vector<LagEntry> in = {{7, 9}, {3, 9}};
        auto out = select_laggers(in, 10, 8);
        assert(out.size() == 2);
        // Equal lag ties break by agent id for determinism.
        assert(out[0].agent == 3 && out[1].agent == 7);
    }
    {
        std::vector<LagEntry> in = {{0, 1}};
        assert(select_laggers(in, 10, 8).empty());
    }

    // ---- hungarian: known optima ----
    {
        // Optimal: r0->c1 (1), r1->c0 (2), r2->c2 (2), total 5.
        std::vector<std::vector<long long>> cost = {
            {4, 1, 3}, {2, 0, 5}, {3, 2, 2}};
        auto asg = hungarian(cost);
        assert(asg.size() == 3);
        assert(total_cost(cost, asg) == 5);
        // Columns must be distinct.
        assert(asg[0] != asg[1] && asg[1] != asg[2] && asg[0] != asg[2]);
    }
    {
        // Rectangular 2x4: r0->c2 (1), r1->c0 (3), total 4.
        std::vector<std::vector<long long>> cost = {
            {5, 9, 1, 7}, {3, 8, 2, 4}};
        auto asg = hungarian(cost);
        assert(total_cost(cost, asg) == 4);
        assert(asg[0] == 2 && asg[1] == 0);
    }
    {
        // Swap case: both agents hold the wrong task.
        // current r0->c0 (10) + r1->c1 (9) = 19; optimal cross = 2 + 3 = 5.
        std::vector<std::vector<long long>> cost = {{10, 2}, {3, 9}};
        auto asg = hungarian(cost);
        assert(asg[0] == 1 && asg[1] == 0);
        assert(total_cost(cost, asg) == 5);
    }
    {
        // 1x1 and empty.
        std::vector<std::vector<long long>> one = {{42}};
        auto asg = hungarian(one);
        assert(asg.size() == 1 && asg[0] == 0);
        assert(hungarian({}).empty());
    }

    return 0;
}
