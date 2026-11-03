#include <cassert>
#include <iostream>
#include <vector>
#include "lorr_lib/Preprocess.h"

int main() {
    // 3x3 all-free grid; with enough walks, every free cell should have > 0 traffic.
    std::vector<int> grid(9, 0);
    auto traffic = lorr::preprocess::random_walk_traffic(grid, 3, 3, /*walks=*/1000, /*length=*/50, /*seed=*/1);
    assert((int)traffic.size() == 9);

    float total = 0;
    for (float v : traffic) total += v;
    assert(total > 0.99f && total < 1.01f);  // normalized to sum=1

    // Every cell should have nonzero probability (given enough walks).
    for (float v : traffic) {
        assert(v > 0.0f);
    }

    // Grid with single obstacle — obstacle cell must have traffic = 0.
    std::vector<int> grid2 = {0,0,0, 0,1,0, 0,0,0};
    auto t2 = lorr::preprocess::random_walk_traffic(grid2, 3, 3, 1000, 50, 2);
    assert(t2[4] == 0.0f);

    std::cout << "traffic_test ok\n";
    return 0;
}
