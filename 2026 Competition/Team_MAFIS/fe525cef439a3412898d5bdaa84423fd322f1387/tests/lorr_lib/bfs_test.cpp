#include <cassert>
#include <climits>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x3 grid, center obstacle:
    // 0 0 0
    // 0 1 0
    // 0 0 0
    std::vector<int> grid = {0,0,0, 0,1,0, 0,0,0};
    int rows = 3, cols = 3;
    std::vector<int> keys = {0, 8};  // top-left, bottom-right

    auto dists = lorr::preprocess::bfs_from_sources(grid, rows, cols, keys);

    assert((int)dists.size() == 2);
    assert((int)dists[0].size() == 9);
    assert(dists[0][0] == 0);
    assert(dists[0][1] == 1);
    assert(dists[0][2] == 2);
    assert(dists[0][3] == 1);
    assert(dists[0][4] == INT_MAX);     // obstacle
    assert(dists[0][5] == 3);            // go around
    assert(dists[0][6] == 2);
    assert(dists[0][8] == 4);            // 0->3->6->7->8

    assert(dists[1][0] == 4);
    assert(dists[1][8] == 0);

    std::cout << "bfs_test ok\n";
    return 0;
}
