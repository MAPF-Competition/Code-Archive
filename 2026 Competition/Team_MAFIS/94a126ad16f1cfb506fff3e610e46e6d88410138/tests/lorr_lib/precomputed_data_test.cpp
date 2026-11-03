#include <cassert>
#include <iostream>
#include "lorr_lib/PrecomputedData.h"

int main() {
    lorr::PrecomputedData pd;
    assert(pd.h_table.empty());
    assert(pd.key_cells.empty());
    assert(pd.traffic_map.empty());
    assert(pd.traffic_prefix_sum.empty());
    assert(pd.bottleneck_cells.empty());
    assert(pd.bottleneck_set.empty());
    assert(pd.region_class.empty());
    assert(pd.rows == 0);
    assert(pd.cols == 0);

    pd.rows = 4;
    pd.cols = 5;
    pd.region_class.assign(20, lorr::RegionClass::OPEN);
    assert(pd.region_class[7] == lorr::RegionClass::OPEN);

    std::cout << "precomputed_data_test ok\n";
    return 0;
}
