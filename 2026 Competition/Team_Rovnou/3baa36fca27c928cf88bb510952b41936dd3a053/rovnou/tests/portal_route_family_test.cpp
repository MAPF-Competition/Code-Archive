#include "../../src/dp_fork/portal_route_guidance.h"
#include "../../src/dp_fork/room_zones.h"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace PortalRoutes = DPFork::PortalRoutes;

namespace {

PortalRoutes::Grid two_door_grid() {
    constexpr int rows = 7;
    constexpr int cols = 9;
    PortalRoutes::Grid grid;
    grid.rows = rows;
    grid.cols = cols;
    grid.walk.assign(rows * cols, 1);
    grid.door.assign(rows * cols, 0);
    grid.zone.assign(rows * cols, -1);
    for (int row = 0; row < rows; ++row) {
        const int wall = row * cols + 4;
        grid.walk[wall] = 0;
        for (int col = 0; col < 4; ++col) grid.zone[row * cols + col] = 0;
        for (int col = 5; col < cols; ++col) grid.zone[row * cols + col] = 1;
    }
    for (int row : {1, 5}) {
        const int door = row * cols + 4;
        grid.walk[door] = 1;
        grid.door[door] = 1;
        grid.zone[door] = 0;
    }
    return grid;
}

void assert_adjacent_path(const PortalRoutes::Grid& grid,
                          const std::vector<int>& path) {
    assert(!path.empty());
    for (std::size_t index = 1; index < path.size(); ++index) {
        const int left = path[index - 1];
        const int right = path[index];
        const int row_delta = std::abs(left / grid.cols - right / grid.cols);
        const int col_delta = std::abs(left % grid.cols - right % grid.cols);
        assert(row_delta + col_delta == 1);
        assert(grid.walk[static_cast<std::size_t>(right)] != 0);
    }
}

void test_same_zone_pair_portals_only() {
    const PortalRoutes::Grid grid = two_door_grid();
    const std::vector<PortalRoutes::Portal> portals =
        PortalRoutes::discover_portals(grid);
    assert(portals.size() == 2);
    const std::vector<int> alternatives =
        PortalRoutes::alternative_portals(portals, 0, 1, 13, 3);
    assert(alternatives == std::vector<int>({49}));
    assert(PortalRoutes::alternative_portals(portals, 0, 2, 13, 3).empty());
}

void test_bounded_stitch_uses_selected_door() {
    const PortalRoutes::Grid grid = two_door_grid();
    const int start = 3 * grid.cols + 1;
    const int base_portal = 1 * grid.cols + 4;
    const int selected_portal = 5 * grid.cols + 4;
    const int join = 3 * grid.cols + 6;
    const std::vector<int> base_guide = {
        start, 2 * grid.cols + 1, 1 * grid.cols + 1,
        1 * grid.cols + 2, 1 * grid.cols + 3, base_portal,
        1 * grid.cols + 5, 1 * grid.cols + 6, 2 * grid.cols + 6,
        join, 3 * grid.cols + 7, 3 * grid.cols + 8};

    const auto route = PortalRoutes::build_stitched_route(
        grid, /*agent=*/3, /*task_id=*/17, /*task_generation=*/0,
        start, base_guide,
        base_portal, selected_portal, /*from_zone=*/0, /*to_zone=*/1,
        /*expansion_limit=*/200);
    assert(route.has_value());
    assert(route->selected_portal == selected_portal);
    assert(route->join_cell == join);
    assert(route->cells.front() == start);
    assert(route->cells.back() == join);
    assert(std::find(route->cells.begin(), route->cells.end(), selected_portal) !=
           route->cells.end());
    assert(std::find(route->cells.begin(), route->cells.end(), base_portal) ==
           route->cells.end());
    assert_adjacent_path(grid, route->cells);
}

void test_limit_and_unreachable_are_exact_fallbacks() {
    PortalRoutes::Grid grid = two_door_grid();
    const int start = 3 * grid.cols + 1;
    const int base_portal = 1 * grid.cols + 4;
    const int selected_portal = 5 * grid.cols + 4;
    const std::vector<int> base_guide = {
        start, 2 * grid.cols + 1, 1 * grid.cols + 1,
        1 * grid.cols + 2, 1 * grid.cols + 3, base_portal,
        1 * grid.cols + 5, 1 * grid.cols + 6};
    assert(!PortalRoutes::build_stitched_route(
        grid, 0, 4, 0, start, base_guide, base_portal, selected_portal,
        0, 1, /*expansion_limit=*/1).has_value());
    grid.walk[selected_portal] = 0;
    assert(!PortalRoutes::build_stitched_route(
        grid, 0, 4, 0, start, base_guide, base_portal, selected_portal,
        0, 1, /*expansion_limit=*/200).has_value());
}

void test_seed_selection_is_deterministic_and_diverse() {
    const std::vector<int> alternatives = {49, 58, 67};
    const int first = PortalRoutes::select_portal(alternatives, 7, 123u);
    assert(first == PortalRoutes::select_portal(alternatives, 7, 123u));
    bool saw_difference = false;
    for (std::uint32_t seed = 124; seed < 140; ++seed) {
        saw_difference = saw_difference ||
            PortalRoutes::select_portal(alternatives, 7, seed) != first;
    }
    assert(saw_difference);
}

void test_selection_diff_counts_only_changed_routes() {
    assert(PortalRoutes::selection_diff_count(
               {0, -1, 2}, {0, -1, 2}) == 0);
    assert(PortalRoutes::selection_diff_count(
               {1, -1, 2}, {0, -1, 2}) == 1);
    assert(PortalRoutes::selection_diff_count(
               {0, -1}, {0, -1, 2}) == 1);
}

void test_commitment_invalidates_at_join_or_task_change() {
    PortalRoutes::Route route;
    route.agent = 2;
    route.task_id = 11;
    route.task_generation = 3;
    route.from_zone = 0;
    route.to_zone = 1;
    route.join_cell = 8;
    route.cells = {1, 2, 3, 8};
    assert(PortalRoutes::commitment_is_live(route, 11, 3, 2));
    assert(!PortalRoutes::commitment_is_live(route, 12, 3, 2));
    assert(!PortalRoutes::commitment_is_live(route, 11, 4, 2));
    assert(!PortalRoutes::commitment_is_live(route, 11, 3, 8));
    assert(!PortalRoutes::commitment_is_live(route, 11, 3, 7));
    assert(PortalRoutes::advance_cursor(route, 1, 7) == 1);
}

void test_catalog_precomputes_routes_and_seed_selects_indices() {
    const PortalRoutes::Grid grid = two_door_grid();
    const int start = 3 * grid.cols + 1;
    const int base_portal = 1 * grid.cols + 4;
    const std::vector<std::vector<int>> guides = {{
        start, 2 * grid.cols + 1, 1 * grid.cols + 1,
        1 * grid.cols + 2, 1 * grid.cols + 3, base_portal,
        1 * grid.cols + 5, 1 * grid.cols + 6, 2 * grid.cols + 6,
        3 * grid.cols + 6, 3 * grid.cols + 7}};
    const std::vector<PortalRoutes::Approach> approaches = {
        {0, base_portal, 0, 1}};
    const PortalRoutes::Catalog catalog = PortalRoutes::build_catalog(
        grid, {start}, {17}, {2}, guides, approaches,
        /*max_alternatives=*/3, /*expansion_limit=*/200);
    assert(catalog.by_agent.size() == 1);
    assert(catalog.by_agent[0].size() == 1);
    assert(catalog.by_agent[0][0].task_generation == 2);

    const std::vector<int> selection =
        PortalRoutes::select_routes(catalog, 123u);
    assert(selection == std::vector<int>({0}));
    assert(PortalRoutes::select_routes(
               catalog, 123u, std::vector<int>({0})) ==
           std::vector<int>({0}));
    const PortalRoutes::Route* route =
        PortalRoutes::selected_route(catalog, selection, 0);
    assert(route != nullptr);
    const int cursor = PortalRoutes::advance_cursor(*route, 0, start);
    assert(cursor == 0);
    assert(PortalRoutes::route_heuristic(
               *route, cursor, route->cells[1], grid.cols) <
           PortalRoutes::route_heuristic(
               *route, cursor, route->cells[0], grid.cols));
    assert(PortalRoutes::advance_cursor(
               *route, cursor, route->join_cell) == -1);
}

void test_route_heuristic_cannot_skip_to_a_later_suffix_cell() {
    PortalRoutes::Route route;
    route.selected_portal = 14;
    route.join_cell = 31;
    route.cells = {11, 12, 13, 14, 24, 34, 33, 32, 31};

    // Cell 21 is geometrically close to the far end of this U-shaped suffix,
    // but taking it would skip the selected portal.  Guidance must rank the
    // immediate physical waypoint (12) first.
    assert(PortalRoutes::route_heuristic(
               route, /*cursor=*/0, /*cell=*/12, /*cols=*/10) <
           PortalRoutes::route_heuristic(
               route, /*cursor=*/0, /*cell=*/21, /*cols=*/10));
}

PortalRoutes::Route capacity_test_route(
        int agent, int base_portal, int selected_portal) {
    PortalRoutes::Route route;
    route.agent = agent;
    route.base_portal = base_portal;
    route.selected_portal = selected_portal;
    route.from_zone = 0;
    route.to_zone = 1;
    route.join_cell = selected_portal + 1;
    route.cells = {100 + agent, selected_portal, selected_portal + 1};
    return route;
}

void test_door_capacity_value_rejects_congestion_transfer() {
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(8);
    for (int agent = 4; agent < 8; ++agent) {
        catalog.by_agent[static_cast<std::size_t>(agent)] = {
            capacity_test_route(agent, 10, 20),
            capacity_test_route(agent, 10, 30),
        };
    }
    const std::vector<PortalRoutes::Approach> approaches = {
        {0, 20, 0, 1, 0}, {1, 20, 0, 1, 0},
        {2, 20, 0, 1, 0}, {3, 20, 0, 1, 0},
        {4, 10, 0, 1, 1}, {5, 10, 0, 1, 1},
        {6, 10, 0, 1, 1}, {7, 10, 0, 1, 1},
    };
    const PortalRoutes::DoorLoadSnapshot load =
        PortalRoutes::build_door_load_snapshot(
            approaches, catalog, /*horizon_steps=*/16);
    const std::vector<int> shifted_to_busy = {
        -1, -1, -1, -1, 0, 0, 0, 0};
    const std::vector<int> shifted_to_free = {
        -1, -1, -1, -1, 1, 1, 1, 1};
    const PortalRoutes::DoorCapacityValue busy =
        PortalRoutes::evaluate_door_capacity(
            load, catalog, shifted_to_busy);
    const PortalRoutes::DoorCapacityValue free =
        PortalRoutes::evaluate_door_capacity(
            load, catalog, shifted_to_free);
    assert(PortalRoutes::door_capacity_better(free, busy));
    assert(free.overload_area < busy.overload_area);
}

void test_door_capacity_prices_opposing_flow() {
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(4);
    const std::vector<PortalRoutes::Approach> same_direction = {
        {0, 20, 0, 1, 0}, {1, 20, 0, 1, 0},
        {2, 20, 0, 1, 0}, {3, 20, 0, 1, 0},
    };
    const std::vector<PortalRoutes::Approach> opposing = {
        {0, 20, 0, 1, 0}, {1, 20, 0, 1, 0},
        {2, 20, 1, 0, 0}, {3, 20, 1, 0, 0},
    };
    const PortalRoutes::DoorCapacityValue same =
        PortalRoutes::evaluate_door_capacity(
            PortalRoutes::build_door_load_snapshot(
                same_direction, catalog, /*horizon_steps=*/16),
            catalog, std::vector<int>(4, -1));
    const PortalRoutes::DoorCapacityValue conflict =
        PortalRoutes::evaluate_door_capacity(
            PortalRoutes::build_door_load_snapshot(
                opposing, catalog, /*horizon_steps=*/16),
            catalog, std::vector<int>(4, -1));
    assert(same.overload_area == conflict.overload_area);
    assert(same.opposing_area < conflict.opposing_area);
    assert(PortalRoutes::door_capacity_better(same, conflict));
}

void test_door_capacity_dominance_rejects_component_tradeoff() {
    const PortalRoutes::DoorCapacityValue incumbent{
        /*overload_area=*/10,
        /*opposing_area=*/1,
        /*demand_square=*/50,
        /*peak_queue=*/3,
    };
    const PortalRoutes::DoorCapacityValue tradeoff{
        /*overload_area=*/9,
        /*opposing_area=*/2,
        /*demand_square=*/50,
        /*peak_queue=*/3,
    };
    const PortalRoutes::DoorCapacityValue dominant{
        /*overload_area=*/9,
        /*opposing_area=*/1,
        /*demand_square=*/49,
        /*peak_queue=*/3,
    };
    assert(!PortalRoutes::door_capacity_dominates(tradeoff, incumbent));
    assert(PortalRoutes::door_capacity_dominates(dominant, incumbent));
}

void test_throughput_proxy_charges_route_detour_against_queue_savings() {
    const PortalRoutes::DoorCapacityValue incumbent{
        /*overload_area=*/10,
        /*opposing_area=*/2,
        /*demand_square=*/50,
        /*peak_queue=*/3,
    };
    const PortalRoutes::DoorCapacityValue candidate{
        /*overload_area=*/6,
        /*opposing_area=*/1,
        /*demand_square=*/40,
        /*peak_queue=*/2,
    };
    assert(PortalRoutes::door_throughput_proxy_better(
        candidate, incumbent,
        /*candidate_route_steps=*/13, /*incumbent_route_steps=*/10));
    assert(!PortalRoutes::door_throughput_proxy_better(
        candidate, incumbent,
        /*candidate_route_steps=*/14, /*incumbent_route_steps=*/10));

    PortalRoutes::Route route = capacity_test_route(0, 10, 30);
    route.cells = {100, 101, 30, 31};
    assert(PortalRoutes::route_steps_to_portal(route) == 2);
}

void test_capacity_equal_route_is_exact_fallback() {
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(1);
    catalog.by_agent[0] = {capacity_test_route(0, 20, 30)};
    const std::vector<PortalRoutes::Approach> approaches = {
        {0, 20, 0, 1, 0},
    };
    const PortalRoutes::DoorLoadSnapshot load =
        PortalRoutes::build_door_load_snapshot(
            approaches, catalog, /*horizon_steps=*/16);
    PortalRoutes::SelectionPolicy policy;
    policy.activation_modulus = 1;
    const std::vector<int> selected = PortalRoutes::select_routes(
        catalog, /*seed=*/17u, std::vector<int>(1, -1), load, policy);
    assert(selected == std::vector<int>({-1}));
}

void test_realized_paths_price_priority_induced_arrival_shift() {
    std::vector<unsigned char> door_mask(100, 0);
    std::vector<int> zone_by_cell(100, -1);
    door_mask[50] = 1;
    for (int cell : {10, 11, 12, 13, 14, 15, 16, 17,
                     20, 21, 22, 23, 24, 25, 26, 27}) {
        zone_by_cell[static_cast<std::size_t>(cell)] = 0;
    }
    zone_by_cell[60] = 1;
    zone_by_cell[61] = 1;

    const std::vector<std::vector<int>> simultaneous = {
        {10, 11, 12, 13, 14, 15, 16, 17, 50, 60, 60, 60, 60},
        {20, 21, 22, 23, 24, 25, 26, 27, 50, 61, 61, 61, 61},
    };
    const std::vector<std::vector<int>> staggered = {
        simultaneous[0],
        {20, 21, 22, 23, 23, 23, 23, 24, 25, 26, 27, 50, 61},
    };

    const PortalRoutes::DoorCapacityValue simultaneous_value =
        PortalRoutes::evaluate_realized_door_capacity(
            simultaneous, door_mask, zone_by_cell,
            /*horizon_steps=*/13);
    const PortalRoutes::DoorCapacityValue staggered_value =
        PortalRoutes::evaluate_realized_door_capacity(
            staggered, door_mask, zone_by_cell,
            /*horizon_steps=*/13);
    assert(staggered_value.overload_area <
           simultaneous_value.overload_area);
    assert(staggered_value.peak_queue < simultaneous_value.peak_queue);
    // Delaying an arrival by holding in the approach queue is congestion
    // relocation, not capacity improvement. The realized price must expose
    // that tradeoff and the component-wise rail must reject it.
    assert(staggered_value.queue_hold_area >
           simultaneous_value.queue_hold_area);
    assert(!PortalRoutes::door_capacity_dominates(
        staggered_value, simultaneous_value));
}

void test_realized_wait_flags_exclude_in_flight_cell_holds() {
    std::vector<unsigned char> door_mask(100, 0);
    std::vector<int> zone_by_cell(100, -1);
    door_mask[50] = 1;
    for (int cell : {20, 21, 22, 23, 24, 25, 26, 27}) {
        zone_by_cell[static_cast<std::size_t>(cell)] = 0;
    }
    zone_by_cell[61] = 1;
    const std::vector<std::vector<int>> paths = {{
        20, 21, 22, 23, 23, 23, 23, 24, 25, 26, 27, 50, 61}};
    const std::vector<std::vector<unsigned char>> progressing = {{
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
    const std::vector<std::vector<unsigned char>> waiting = {{
        0, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 0}};

    const PortalRoutes::DoorCapacityValue progressing_value =
        PortalRoutes::evaluate_realized_door_capacity(
            paths, door_mask, zone_by_cell, /*horizon_steps=*/12,
            progressing);
    const PortalRoutes::DoorCapacityValue waiting_value =
        PortalRoutes::evaluate_realized_door_capacity(
            paths, door_mask, zone_by_cell, /*horizon_steps=*/12, waiting);
    assert(progressing_value.queue_hold_area == 0);
    assert(waiting_value.queue_hold_area == 3);
    assert(progressing_value.door_occupancy_area == 1);

    const std::vector<std::vector<int>> slow_door_exit = {{
        20, 21, 22, 23, 24, 25, 26, 27, 50, 50, 50, 61, 61}};
    const std::vector<std::vector<unsigned char>> still_progressing = {{
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
    const std::vector<std::vector<unsigned char>> waiting_on_door = {{
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 0, 0}};
    const PortalRoutes::DoorCapacityValue exposed_value =
        PortalRoutes::evaluate_realized_door_capacity(
            slow_door_exit, door_mask, zone_by_cell,
            /*horizon_steps=*/12, still_progressing);
    const PortalRoutes::DoorCapacityValue waiting_on_door_value =
        PortalRoutes::evaluate_realized_door_capacity(
            slow_door_exit, door_mask, zone_by_cell,
            /*horizon_steps=*/12, waiting_on_door);
    assert(exposed_value.queue_hold_area == 0);
    assert(exposed_value.door_occupancy_area == 3);
    assert(exposed_value.door_wait_area == 0);
    assert(waiting_on_door_value.door_wait_area == 2);
    assert(!PortalRoutes::door_capacity_dominates(
        waiting_on_door_value, exposed_value));
    assert(!PortalRoutes::door_capacity_dominates(
        exposed_value, progressing_value));
}

void test_capacity_aware_selection_uses_marginal_door_price() {
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(8);
    for (int agent = 4; agent < 8; ++agent) {
        catalog.by_agent[static_cast<std::size_t>(agent)] = {
            capacity_test_route(agent, 10, 20),
            capacity_test_route(agent, 10, 30),
        };
    }
    const std::vector<PortalRoutes::Approach> approaches = {
        {0, 20, 0, 1, 0}, {1, 20, 0, 1, 0},
        {2, 20, 0, 1, 0}, {3, 20, 0, 1, 0},
        {4, 10, 0, 1, 1}, {5, 10, 0, 1, 1},
        {6, 10, 0, 1, 1}, {7, 10, 0, 1, 1},
    };
    const PortalRoutes::DoorLoadSnapshot load =
        PortalRoutes::build_door_load_snapshot(
            approaches, catalog, /*horizon_steps=*/16);
    PortalRoutes::SelectionPolicy policy;
    policy.activation_modulus = 1;
    const std::vector<int> selected = PortalRoutes::select_routes(
        catalog, /*seed=*/17u, std::vector<int>(8, -1), load, policy);
    int busy_door = 0;
    int free_door = 0;
    for (int agent = 4; agent < 8; ++agent) {
        const PortalRoutes::Route* route = PortalRoutes::selected_route(
            catalog, selected, agent);
        if (route == nullptr) continue;
        busy_door += route->selected_portal == 20;
        free_door += route->selected_portal == 30;
    }
    assert(free_door > 0);
    assert(free_door > busy_door);
    const PortalRoutes::DoorCapacityValue selected_value =
        PortalRoutes::evaluate_door_capacity(load, catalog, selected);
    const std::vector<int> all_busy = {
        -1, -1, -1, -1, 0, 0, 0, 0};
    assert(PortalRoutes::door_capacity_better(
        selected_value,
        PortalRoutes::evaluate_door_capacity(load, catalog, all_busy)));
}

void test_causal_selection_changes_exactly_one_agent_route() {
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(8);
    for (int agent = 4; agent < 8; ++agent) {
        catalog.by_agent[static_cast<std::size_t>(agent)] = {
            capacity_test_route(agent, 10, 20),
            capacity_test_route(agent, 10, 30),
        };
    }
    const std::vector<PortalRoutes::Approach> approaches = {
        {0, 20, 0, 1, 0}, {1, 20, 0, 1, 0},
        {2, 20, 0, 1, 0}, {3, 20, 0, 1, 0},
        {4, 10, 0, 1, 1}, {5, 10, 0, 1, 1},
        {6, 10, 0, 1, 1}, {7, 10, 0, 1, 1},
    };
    const PortalRoutes::DoorLoadSnapshot load =
        PortalRoutes::build_door_load_snapshot(
            approaches, catalog, /*horizon_steps=*/16);
    const std::vector<int> base(8, -1);
    const std::vector<int> selected = PortalRoutes::select_single_route(
        catalog, /*seed=*/17u, base, load);

    assert(PortalRoutes::selection_diff_count(selected, base) == 1);
    assert(PortalRoutes::single_changed_agent(selected, base) >= 4);
    assert(selected == PortalRoutes::select_single_route(
                           catalog, /*seed=*/17u, base, load));
    const PortalRoutes::DoorCapacityValue selected_value =
        PortalRoutes::evaluate_door_capacity(load, catalog, selected);
    const PortalRoutes::DoorCapacityValue base_value =
        PortalRoutes::evaluate_door_capacity(load, catalog, base);
    assert(PortalRoutes::door_capacity_dominates(
        selected_value, base_value));
}

void test_persistent_route_rebases_to_current_window() {
    PortalRoutes::Route stale = capacity_test_route(3, 10, 20);
    stale.task_id = 41;
    stale.task_generation = 2;
    stale.cells = {100, 101, 20, 21};

    PortalRoutes::Route fresh = stale;
    fresh.cells = {130, 131, 20, 21};
    PortalRoutes::Route wrong_generation = fresh;
    wrong_generation.task_generation = 3;
    PortalRoutes::Catalog catalog;
    catalog.by_agent.resize(4);
    catalog.by_agent[3] = {wrong_generation, fresh};

    const auto rebased = PortalRoutes::find_rebased_route(
        catalog, /*agent=*/3, stale);
    assert(rebased.has_value());
    assert(rebased->cells == fresh.cells);
    assert(rebased->cells.front() == 130);

    const auto suffix = PortalRoutes::rebase_committed_suffix(
        stale, /*current_cell=*/101);
    assert(suffix.has_value());
    assert(suffix->cells == std::vector<int>({101, 20, 21}));
    assert(!PortalRoutes::rebase_committed_suffix(
                stale, /*current_cell=*/999).has_value());
    assert(!PortalRoutes::rebase_committed_suffix(
                stale, /*current_cell=*/21).has_value());

    stale.selected_portal = 30;
    assert(!PortalRoutes::find_rebased_route(
                catalog, /*agent=*/3, stale).has_value());
}

void test_room_map_exposes_alternative_door_families() {
    const std::filesystem::path repository_root =
        std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
    std::ifstream input(repository_root /
        "example_problems/room.domain/maps/room-64-64-16.map");
    assert(input.good());
    std::string label;
    std::string type;
    int rows = 0;
    int cols = 0;
    input >> label >> type >> label >> rows >> label >> cols >> label;
    assert(type == "octile");
    assert(rows == 64 && cols == 64);

    std::vector<int> map(static_cast<std::size_t>(rows * cols), 1);
    std::string row;
    for (int r = 0; r < rows; ++r) {
        input >> row;
        assert(static_cast<int>(row.size()) == cols);
        for (int c = 0; c < cols; ++c) {
            map[static_cast<std::size_t>(r * cols + c)] =
                row[static_cast<std::size_t>(c)] == '.' ? 0 : 1;
        }
    }

    DPFork::RoomZones& zones = DPFork::RoomZones::instance();
    zones.build(rows, cols, map);
    PortalRoutes::Grid grid;
    grid.rows = rows;
    grid.cols = cols;
    grid.walk.resize(map.size());
    grid.door.resize(map.size());
    grid.zone.resize(map.size());
    for (std::size_t cell = 0; cell < map.size(); ++cell) {
        grid.walk[cell] = static_cast<unsigned char>(map[cell] == 0);
        grid.door[cell] = static_cast<unsigned char>(
            zones.is_door(static_cast<int>(cell)));
        grid.zone[cell] = zones.zone_of(static_cast<int>(cell));
    }

    const std::vector<PortalRoutes::Portal> portals =
        PortalRoutes::discover_portals(grid);
    int portals_with_alternatives = 0;
    for (const PortalRoutes::Portal& portal : portals) {
        if (!PortalRoutes::alternative_portals(
                 portals, portal.zone_low, portal.zone_high,
                 portal.cell, PortalRoutes::kMaxAlternatives).empty()) {
            ++portals_with_alternatives;
        }
    }
    assert(zones.num_doors() == 42);
    assert(portals_with_alternatives > 0);
}

}  // namespace

int main() {
    test_same_zone_pair_portals_only();
    test_bounded_stitch_uses_selected_door();
    test_limit_and_unreachable_are_exact_fallbacks();
    test_seed_selection_is_deterministic_and_diverse();
    test_selection_diff_counts_only_changed_routes();
    test_commitment_invalidates_at_join_or_task_change();
    test_catalog_precomputes_routes_and_seed_selects_indices();
    test_route_heuristic_cannot_skip_to_a_later_suffix_cell();
    test_door_capacity_value_rejects_congestion_transfer();
    test_door_capacity_prices_opposing_flow();
    test_door_capacity_dominance_rejects_component_tradeoff();
    test_throughput_proxy_charges_route_detour_against_queue_savings();
    test_capacity_equal_route_is_exact_fallback();
    test_realized_paths_price_priority_induced_arrival_shift();
    test_realized_wait_flags_exclude_in_flight_cell_holds();
    test_capacity_aware_selection_uses_marginal_door_price();
    test_causal_selection_changes_exactly_one_agent_route();
    test_persistent_route_rebases_to_current_window();
    test_room_map_exposes_alternative_door_families();
    return 0;
}
