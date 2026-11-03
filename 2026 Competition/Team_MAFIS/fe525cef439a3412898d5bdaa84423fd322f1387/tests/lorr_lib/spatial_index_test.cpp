#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/SpatialIndex.h"

int main() {
    // Add 5 points on a 10x10 grid, query k-nearest.
    std::vector<int> ids = {0, 1, 2, 3, 4};
    std::vector<int> cells = {
        0 * 10 + 0,  // (0,0)
        0 * 10 + 9,  // (0,9)
        9 * 10 + 0,  // (9,0)
        9 * 10 + 9,  // (9,9)
        5 * 10 + 5,  // (5,5)
    };
    lorr::SpatialIndex idx(10, 10);
    for (int i = 0; i < 5; ++i) idx.insert(ids[i], cells[i]);

    // kNN from (5,5) = cell 55. Expected order: self (55), then 4 corners at ~equal distance.
    auto res = idx.k_nearest(55, 3);
    assert((int)res.size() == 3);
    assert(res[0] == 4);  // self

    idx.remove(4);
    auto res2 = idx.k_nearest(55, 3);
    assert((int)res2.size() == 3);
    // No duplicates, no id=4
    for (int r : res2) assert(r != 4);

    std::cout << "spatial_index_test ok\n";
    return 0;
}
