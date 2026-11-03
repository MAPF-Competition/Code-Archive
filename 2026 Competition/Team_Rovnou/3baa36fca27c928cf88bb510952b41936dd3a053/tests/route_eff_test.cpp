#include <cassert>
#include <cstdlib>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "../src/dp_fork/route_eff.h"

using namespace DPFork::RouteEff;

static void assert_close(double got, double want) {
    assert(std::fabs(got - want) < 1e-9);
}

static void test_direct_pickup_ratio_is_one() {
    reset_for_test();
    configure_map(1, 4, std::vector<int>(4, 0));
    assign(0, 10, {2, 3}, 0, 0);
    add_move(0, 0, 1);
    add_move(0, 1, 2);
    reach_waypoint(0, 10, {2, 3}, 0, 1);
    const Summary& s = current_summary();
    assert(s.pickup.n() == 1);
    assert_close(s.pickup.mean(), 1.0);
}

static void test_detour_ratio_is_greater_than_one() {
    reset_for_test();
    configure_map(2, 3, std::vector<int>(6, 0));
    assign(0, 11, {2}, 0, 0);
    add_move(0, 0, 3);
    add_move(0, 3, 4);
    add_move(0, 4, 5);
    add_move(0, 5, 2);
    reach_waypoint(0, 11, {2}, 0, 1);
    const Summary& s = current_summary();
    assert(s.pickup.n() == 1);
    assert(s.pickup.mean() > 1.0);
}

static void test_pickup_and_delivery_are_split() {
    reset_for_test();
    configure_map(1, 5, std::vector<int>(5, 0));
    assign(0, 12, {1, 4}, 0, 0);
    add_move(0, 0, 1);
    reach_waypoint(0, 12, {1, 4}, 0, 1);
    add_move(0, 1, 2);
    add_move(0, 2, 3);
    add_move(0, 3, 4);
    reach_waypoint(0, 12, {1, 4}, 1, 2);
    const Summary& s = current_summary();
    assert(s.pickup.n() == 1);
    assert(s.deliver.n() == 1);
    assert_close(s.pickup.mean(), 1.0);
    assert_close(s.deliver.mean(), 1.0);
}

static void test_emit_contract() {
    reset_for_test();
    add_sample({LegKind::Pickup, 2, 2});
    add_sample({LegKind::Deliver, 4, 2});
    std::ostringstream out;
    emit(out, "all");
    const std::string text = out.str();
    assert(text.find("[ROUTE_EFF] window=all legs=pickup n=1 mean=1.0000") !=
           std::string::npos);
    assert(text.find("[ROUTE_EFF] window=all legs=deliver n=1 mean=2.0000") !=
           std::string::npos);
}

int main() {
    setenv("LORR_ROUTE_EFF", "on", 1);
    test_direct_pickup_ratio_is_one();
    test_detour_ratio_is_greater_than_one();
    test_pickup_and_delivery_are_split();
    test_emit_contract();
    return 0;
}
