#include <algorithm>
#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/CandidatePruner.h"

int main() {
    // Map: 5x5 all free. Tasks at cells 0, 4, 20, 24. Agent at cell 12 (center).
    lorr::CandidatePruner pruner(5, 5);
    pruner.add_task(100, 0);
    pruner.add_task(101, 4);
    pruner.add_task(102, 20);
    pruner.add_task(103, 24);

    auto cands = pruner.top_k(12, 3);
    assert((int)cands.size() == 3);
    // All 4 corners equidistant, result ascending by id after tie
    // Ensure no duplicates
    std::vector<int> seen(cands.begin(), cands.end());
    std::sort(seen.begin(), seen.end());
    assert(std::adjacent_find(seen.begin(), seen.end()) == seen.end());

    pruner.remove_task(100);
    auto cands2 = pruner.top_k(12, 3);
    assert((int)cands2.size() == 3);
    for (int id : cands2) assert(id != 100);

    std::cout << "candidate_pruner_test ok\n";
    return 0;
}
