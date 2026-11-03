// Unit tests for the executor-side ADG/TPG command decision helper.
//
// These tests lock the legal Execution Track subset: the helper may only decide
// GO/STOP from staged planner actions and per-location visit order. It must not
// reroute agents or change staged spatial actions.
//
// Build: g++ -std=c++17 -O2 tests/adg_order_test.cpp -o /tmp/adg_order_test && /tmp/adg_order_test

#include "../src/dp_fork/adg_order.h"

#include <cstdio>
#include <cstdlib>
#include <list>
#include <unordered_map>

using DPFork::ADG::LocationOrders;
using DPFork::ADG::can_go_for_front_action;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        if (!(cond)) {                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,    \
                         msg);                                              \
            std::exit(1);                                                   \
        }                                                                   \
    } while (0)

int main() {
    {
        LocationOrders orders;
        CHECK(!can_go_for_front_action(false, false, orders, 0, 4),
              "agent with no staged action must not GO");
    }

    {
        LocationOrders orders;
        CHECK(can_go_for_front_action(true, false, orders, 0, 4),
              "rotation should GO because it does not change location order");
    }

    {
        LocationOrders orders;
        CHECK(can_go_for_front_action(true, false, orders, 0, 4),
              "staged wait should GO as a local timing action");
    }

    {
        LocationOrders orders;
        CHECK(can_go_for_front_action(true, true, orders, 8, 4),
              "forward into an unconstrained location should GO");
    }

    {
        LocationOrders orders;
        orders[8] = {4, 2};
        CHECK(can_go_for_front_action(true, true, orders, 8, 4),
              "forward should GO when agent owns target ADG front");
    }

    {
        LocationOrders orders;
        orders[8] = {2, 4};
        CHECK(!can_go_for_front_action(true, true, orders, 8, 4),
              "forward should STOP behind an unresolved target dependency");
    }

    std::printf("adg_order: OK\n");
    return 0;
}
