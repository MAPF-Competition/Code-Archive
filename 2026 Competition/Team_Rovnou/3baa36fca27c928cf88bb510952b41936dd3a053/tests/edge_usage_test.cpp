#include <cassert>
#include <cstdio>

#include "edge_usage.h"

int main() {
    DPFork::EdgeUsage::reset(12);
    DPFork::EdgeUsage::add_move(5, 0);
    DPFork::EdgeUsage::add_move(5, 0);
    DPFork::EdgeUsage::add_move(6, 2);

    assert(DPFork::EdgeUsage::sum_squares() == 5);

    const std::string path = "/tmp/lorr_edge_usage_test.txt";
    assert(DPFork::EdgeUsage::dump(path, 3, 4));
    assert(DPFork::EdgeUsage::read_sum_squares(path) == 5);

    std::remove(path.c_str());
    std::printf("edge_usage dump/sum: OK\n");
    return 0;
}
