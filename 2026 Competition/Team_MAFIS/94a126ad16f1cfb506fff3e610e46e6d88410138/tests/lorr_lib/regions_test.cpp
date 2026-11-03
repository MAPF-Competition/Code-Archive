#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 corridor layout:
    // 0 0 1 0 0
    // 0 0 0 0 0
    // 0 0 1 0 0
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    auto rclass = lorr::preprocess::classify_regions(grid, rows, cols);
    assert((int)rclass.size() == rows * cols);

    // Cell (1,2) = index 7 in a corridor (degree 2, adjacent to both rooms) => CORRIDOR
    assert(rclass[7] == lorr::RegionClass::CORRIDOR);

    // Obstacle cells should be UNKNOWN.
    assert(rclass[2] == lorr::RegionClass::UNKNOWN);

    // Free cells with degree >= 3 => OPEN or INTERSECTION. (1,1)=index 6 has degree 3 (up, right, down, left ~ depends).
    // Simple sanity: classified.
    assert(rclass[6] != lorr::RegionClass::UNKNOWN);

    std::cout << "regions_test ok\n";
    return 0;
}
