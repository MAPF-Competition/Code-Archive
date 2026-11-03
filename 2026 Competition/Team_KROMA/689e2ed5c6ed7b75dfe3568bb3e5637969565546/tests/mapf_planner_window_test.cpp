#include <iostream>

#include "MAPFPlanner.h"

namespace {
int failures = 0;

void check_window(int min_comm_ms, int action_time_ms, int max_counter, int expected)
{
    const int actual = MAPFPlanner::min_plan_steps_for_window(min_comm_ms, action_time_ms, max_counter);
    if (actual != expected)
    {
        std::cerr << "min_plan_steps_for_window(" << min_comm_ms << ", "
                  << action_time_ms << ", " << max_counter << ") = "
                  << actual << ", expected " << expected << std::endl;
        failures++;
    }
}
} // namespace

int main()
{
    // The planner wrapper should ask DefaultPlanner for exactly the executor
    // communication window rounded up, never the old floor(expr)+1 behavior.
    check_window(50, 100, 1, 1);
    check_window(100, 100, 1, 1);
    check_window(101, 100, 1, 2);
    check_window(200, 100, 2, 1);
    check_window(201, 100, 2, 2);

    if (failures != 0)
    {
        return 1;
    }

    std::cout << "mapf_planner_window test passed" << std::endl;
    return 0;
}
