#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x5 grid with two rooms connected by a single-cell corridor at (1,2):
    // 0 0 1 0 0
    // 0 0 0 0 0
    // 0 0 1 0 0
    std::vector<int> grid = {
        0,0,1,0,0,
        0,0,0,0,0,
        0,0,1,0,0,
    };
    int rows = 3, cols = 5;
    auto bottlenecks = lorr::preprocess::detect_bottlenecks(grid, rows, cols);

    // Cell (1,2) = index 7 must be a bottleneck (cut vertex between left and right rooms).
    bool has_7 = false;
    for (int c : bottlenecks) if (c == 7) has_7 = true;
    assert(has_7);

    // Cell (1,0) = index 5 is a corner, low-degree but not a cut vertex. Depending
    // on corridor-cell heuristic (degree <= 2), it may or may not be included.
    // We at minimum require index 7.

    std::cout << "bottleneck_test ok\n";
    return 0;
}
