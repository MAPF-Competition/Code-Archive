#include <cassert>
#include <cstdlib>
#include <vector>

#include "../src/dp_fork/macro_op_cache.h"

namespace Cache = DPFork::MacroOpCache;

int main() {
    Cache::ScoreCache cache;
    cache.reset(/*agents=*/2, /*ops=*/3);
    cache.set_score(0, 0, 10);
    cache.set_score(0, 1, 15);
    cache.set_score(1, 2, -4);
    assert(cache.score(0, 0) == 10);
    assert(cache.score(0, 1) == 15);
    assert(cache.score(1, 2) == -4);
    assert(cache.score(9, 0) == Cache::kInvalidScore);

    Cache::AssignmentScore assignment(2);
    assert(assignment.total() == 0);
    assignment.set(0, 0, cache.score(0, 0));
    assignment.set(1, 2, cache.score(1, 2));
    assert(assignment.total() == 6);
    assert(assignment.op(0) == 0);
    assert(assignment.op(1) == 2);

    const long long delta = assignment.delta_if_set(
        0, /*new_op=*/1, cache.score(0, 1));
    assert(delta == 5);
    assignment.set(0, 1, cache.score(0, 1));
    assert(assignment.total() == 11);

    assignment.clear(1);
    assert(assignment.total() == 15);
    assert(assignment.op(1) == Cache::kNoOp);

    const std::vector<int> starts = {8, 20};
    const std::vector<int> endpoints = {10, 17, 23};
    const std::vector<int> goals = {12, 26};
    Cache::ScoreCache baked = Cache::build_baked_distance_cache(
        starts, goals, endpoints,
        [](int cell, int goal) { return std::abs(goal - cell); });
    assert(baked.score(0, 0) == 2);   // start h 4 -> end h 2
    assert(baked.score(0, 2) == -7);  // start h 4 -> end h 11
    assert(baked.score(1, 1) == -3);  // start h 6 -> end h 9
    return 0;
}
