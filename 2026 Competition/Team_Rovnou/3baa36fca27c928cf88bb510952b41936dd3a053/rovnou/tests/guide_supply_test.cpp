#include <cassert>
#include <cstdlib>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../mid/guide_path_pool.h"
#include "../mid/guide_supply.h"
#include "../static/tiered_oracle.h"

using namespace rovnou;

static Grid make_grid() {
    Grid grid;
    const char* text =
        "type o\nheight 5\nwidth 7\nmap\n"
        ".......\n"
        ".@@@@@.\n"
        ".......\n"
        ".@@@@@.\n"
        ".......\n";
    assert(Grid::parse(text, grid));
    return grid;
}

static void assert_valid_path(const Grid& grid,
                              const std::vector<Cell>& path) {
    assert(!path.empty());
    for (size_t i = 0; i < path.size(); ++i) {
        assert(grid.walkable(path[i]));
        if (i == 0) continue;
        const int diff = std::abs(path[i] - path[i - 1]);
        assert(diff == 1 || diff == grid.cols);
    }
}

static void test_path_supply_uses_walkable_route() {
    const Grid grid = make_grid();
    const TieredOracle oracle = TieredOracle::on_demand(grid);
    FleetState fleet = FleetState::from_positions({grid.at(0, 0), grid.at(4, 0)});
    fleet.goal_cell = {grid.at(0, 6), grid.at(4, 6)};

    const GuideSupplyResult supplied = GuideSupply::assign_paths(
        oracle, fleet, GuidePathPool::make(2), SupplyLedger{},
        /*burst_threads=*/1);

    assert(supplied.ledger.required == 2);
    assert(supplied.ledger.processed == 2);
    assert(supplied.pool.epoch == 1);
    assert(supplied.pool.slab[0].cells.front() == grid.at(0, 0));
    assert(supplied.pool.slab[0].cells.back() == grid.at(0, 6));
    assert_valid_path(grid, supplied.pool.slab[0].cells);
    assert_valid_path(grid, supplied.pool.slab[1].cells);
}

static void test_parallel_burst_matches_single_thread() {
    const Grid grid = make_grid();
    const TieredOracle oracle = TieredOracle::exact_all_pairs(grid, 2);
    FleetState fleet = FleetState::from_positions(
        {grid.at(0, 0), grid.at(2, 0), grid.at(4, 0), grid.at(0, 6)});
    fleet.goal_cell = {grid.at(0, 6), grid.at(2, 6), grid.at(4, 6), grid.at(4, 6)};

    const GuideSupplyResult one = GuideSupply::assign_paths(
        oracle, fleet, GuidePathPool::make(4), SupplyLedger{},
        /*burst_threads=*/1);
    const GuideSupplyResult many = GuideSupply::assign_paths(
        oracle, fleet, GuidePathPool::make(4), SupplyLedger{},
        /*burst_threads=*/24);

    assert(one.ledger.required == many.ledger.required);
    assert(one.ledger.processed == many.ledger.processed);
    assert(one.pool.epoch == 1);
    assert(many.pool.epoch == 1);
    for (size_t agent = 0; agent < one.pool.slab.size(); ++agent) {
        assert(one.pool.slab[agent].cells == many.pool.slab[agent].cells);
    }
}

static void test_parked_agents_do_not_require_supply() {
    const Grid grid = make_grid();
    const TieredOracle oracle = TieredOracle::on_demand(grid);
    FleetState fleet = FleetState::from_positions({grid.at(0, 0), grid.at(2, 0)});
    fleet.goal_cell = {grid.at(0, 6), grid.at(2, 6)};
    fleet = fleet.with_admit_state(AgentId{1}, AdmitState::kParked, grid.at(2, 0));

    const GuideSupplyResult supplied = GuideSupply::assign_paths(
        oracle, fleet, GuidePathPool::make(2), SupplyLedger{},
        /*burst_threads=*/8);

    assert(supplied.ledger.required == 1);
    assert(supplied.ledger.processed == 1);
    assert(!supplied.pool.slab[0].cells.empty());
    assert(supplied.pool.slab[1].cells.empty());
}

int main() {
    test_path_supply_uses_walkable_route();
    test_parallel_burst_matches_single_thread();
    test_parked_agents_do_not_require_supply();
    return 0;
}
