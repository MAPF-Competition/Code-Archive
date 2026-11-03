// TDD for errand-chain cost-to-go (the v2 the errand_lookthrough header defers):
//   - horizon extends past the front waypoint through the remaining errand chain
//   - reaching the front target leaves a POSITIVE cost-to-go (removes the
//     "h==0 at the reached cell -> WAIT wins" turnaround tax, structurally)
//   - max_hops caps the horizon (0 == front-only == current behavior)
//   - the cost is time-denominated (sum of travel-time legs), monotone in chain
#include <cassert>
#include <cstdio>
#include <vector>

#include "../../src/dp_fork/errand_chain_cost.h"

namespace {

// Deterministic 1-D "grid": travel time == absolute coordinate difference.
long long line_dist(int a, int b) { return a < b ? b - a : a - b; }

void test_front_only_reproduces_current_behavior() {
    // max_hops == 0 must sum ONLY start->front, matching today's h.
    const std::vector<int> chain = {10, 25, 40};
    assert(DPFork::ErrandChainCost::chain_cost_to_go(0, chain, line_dist, 0) ==
           10);
    assert(DPFork::ErrandChainCost::chain_tail_cost(chain, line_dist, 0) == 0);
}

void test_empty_and_single_chain() {
    const std::vector<int> empty = {};
    assert(DPFork::ErrandChainCost::chain_cost_to_go(5, empty, line_dist) == 0);
    const std::vector<int> single = {12};
    assert(DPFork::ErrandChainCost::chain_cost_to_go(4, single, line_dist) == 8);
    assert(DPFork::ErrandChainCost::chain_tail_cost(single, line_dist) == 0);
}

void test_reaching_front_leaves_positive_cost_to_go() {
    // THE FIX: at the front target (start == g0) the current h is 0 (park), but
    // the chain cost-to-go must still be dist(g0,g1)+... > 0 so errand+1 is a
    // valued direction rather than WAIT.
    const std::vector<int> chain = {10, 25, 40};
    const long long at_front =
        DPFork::ErrandChainCost::chain_cost_to_go(10, chain, line_dist);
    assert(at_front == 30);  // 0 + (25-10) + (40-25)
    assert(DPFork::ErrandChainCost::chain_tail_cost(chain, line_dist) == 30);
}

void test_full_chain_sum_and_max_hops() {
    const std::vector<int> chain = {10, 25, 40};
    // full: (10-0)+(25-10)+(40-25) = 10+15+15 = 40
    assert(DPFork::ErrandChainCost::chain_cost_to_go(0, chain, line_dist) == 40);
    // 1 hop past front: 10 + 15 = 25
    assert(DPFork::ErrandChainCost::chain_cost_to_go(0, chain, line_dist, 1) ==
           25);
}

void test_monotone_in_chain_length() {
    const std::vector<int> two = {10, 25};
    const std::vector<int> three = {10, 25, 40};
    assert(DPFork::ErrandChainCost::chain_cost_to_go(0, three, line_dist) >
           DPFork::ErrandChainCost::chain_cost_to_go(0, two, line_dist));
}

}  // namespace

int main() {
    test_front_only_reproduces_current_behavior();
    test_empty_and_single_chain();
    test_reaching_front_leaves_positive_cost_to_go();
    test_full_chain_sum_and_max_hops();
    test_monotone_in_chain_length();
    std::printf("errand_chain_cost_test: OK\n");
    return 0;
}
