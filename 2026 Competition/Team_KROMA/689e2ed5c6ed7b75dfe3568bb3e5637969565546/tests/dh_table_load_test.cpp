#include <iostream>

#include "dh_table.h"

namespace {
int failures = 0;

void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << std::endl;
        failures++;
    }
}
} // namespace

int main()
{
    auto& table = DefaultPlanner::DHTable::instance();

    table.try_load("random-64-64-10.map");

    check(table.ready(), "expected random-64-64-10 DH table to load from bundled precompute/dh");
    check(table.num_pivots() == 40, "expected 40 DH pivots for random-64-64-10");
    check(table.num_cells() == 64 * 64, "expected 64x64 DH cell count for random-64-64-10");

    const int dh = table.h(0, 63);
    check(dh >= 0, "expected non-negative DH heuristic");

    if (failures != 0)
    {
        return 1;
    }

    std::cout << "dh_table_load test passed" << std::endl;
    return 0;
}
