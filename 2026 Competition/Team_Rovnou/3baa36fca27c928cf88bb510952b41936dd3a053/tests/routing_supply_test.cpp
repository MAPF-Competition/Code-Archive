#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "../src/dp_fork/routing_supply.h"

static void test_counts_unique_required_goals() {
    const std::vector<bool> require = {
        true, true, false, true, true, true,
    };
    const std::vector<int> tasks = {
        10, 20, 999, 10, 20, 30,
    };

    const DPFork::RoutingSupply::DemandStats stats =
        DPFork::RoutingSupply::measure_demand(require, tasks);

    assert(stats.required == 5);
    assert(stats.unique_goals == 3);
    assert(stats.duplicate_requests == 2);
    assert(stats.reuse_per_mille() == 1666);
    assert(stats.dedup_savings_per_mille() == 400);
}

static void test_empty_demand_is_zero_safe() {
    const std::vector<bool> require = {false, false, false};
    const std::vector<int> tasks = {1, 2, 3};

    const DPFork::RoutingSupply::DemandStats stats =
        DPFork::RoutingSupply::measure_demand(require, tasks);

    assert(stats.required == 0);
    assert(stats.unique_goals == 0);
    assert(stats.duplicate_requests == 0);
    assert(stats.reuse_per_mille() == 0);
    assert(stats.dedup_savings_per_mille() == 0);
    assert(DPFork::RoutingSupply::supply_per_mille(0, stats.required) == 0);
}

static void test_bounds_to_available_tasks() {
    const std::vector<bool> require = {true, true, true};
    const std::vector<int> tasks = {7, 7};

    const DPFork::RoutingSupply::DemandStats stats =
        DPFork::RoutingSupply::measure_demand(require, tasks);

    assert(stats.required == 2);
    assert(stats.unique_goals == 1);
    assert(stats.duplicate_requests == 1);
}

static void test_emit_h0_supply_log() {
    const DPFork::RoutingSupply::DemandStats stats{
        12, 3, 9,
    };
    const DPFork::RoutingSupply::AdmissionStats admission{
        2, 4, 5,
    };
    std::ostringstream out;

    DPFork::RoutingSupply::emit_log(
        out, 42, stats, 0, 8, true, true, true, admission);

    const std::string line = out.str();
    assert(line.find("[ROUTE_SUPPLY]") != std::string::npos);
    assert(line.find("tick=42") != std::string::npos);
    assert(line.find("required=12") != std::string::npos);
    assert(line.find("unique_goal=3") != std::string::npos);
    assert(line.find("duplicate=9") != std::string::npos);
    assert(line.find("reuse_pm=4000") != std::string::npos);
    assert(line.find("supply_pm=0") != std::string::npos);
    assert(line.find("admitted_stuck=2") != std::string::npos);
    assert(line.find("admitted_backlog=4") != std::string::npos);
    assert(line.find("gradient_carried=5") != std::string::npos);
    assert(line.find("h0=1") != std::string::npos);
}

int main() {
    test_counts_unique_required_goals();
    test_empty_demand_is_zero_safe();
    test_bounds_to_available_tasks();
    test_emit_h0_supply_log();
    return 0;
}
