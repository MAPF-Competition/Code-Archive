#include <cassert>
#include <cstdint>
#include <vector>

#include "../../src/dp_fork/oriented_route_frontier.h"

namespace Frontier = DPFork::OrientedRouteFrontier;
namespace Search = DPFork::OrientedGuideSearch;

static Search::Grid open_grid(int rows, int cols) {
    return {rows, cols,
            std::vector<std::uint8_t>(
                static_cast<std::size_t>(rows * cols), 1)};
}

static void refines_the_incumbent_as_a_whole_route() {
    const Search::Grid grid = open_grid(2, 2);
    const auto forward_cost = [](int from, int to, int) {
        Search::ForwardCost cost;
        if (from == 0 && to == 2) cost.move = 2;
        return cost;
    };
    Search::Scratch primary_scratch;
    const Search::Result incumbent = Search::find_path(
        grid, 0, /*orientation=*/1, 3, primary_scratch, forward_cost,
        [](int, int) { return 0; }, [] { return false; });

    assert(incumbent.found);
    assert(incumbent.path == std::vector<int>({0, 1, 3}));
    assert(incumbent.actions == 4);
    assert(incumbent.rotations == 2);

    Frontier::Scratch frontier_scratch;
    const Search::Result refined = Frontier::refine_path(
        grid, 0, /*orientation=*/1, 3, incumbent, frontier_scratch,
        forward_cost, [] { return false; });

    assert(refined.found);
    assert(refined.path == std::vector<int>({0, 2, 3}));
    assert(refined.actions == 3);
    assert(refined.rotations == 1);
    assert(refined.move_cost == 3);
}

static void preserves_weighted_action_cost_before_rotation_count() {
    const Search::Grid grid = open_grid(2, 2);
    const auto forward_cost = [](int from, int to, int) {
        Search::ForwardCost cost;
        if (from == 0 && to == 2) cost.move = 3;
        return cost;
    };
    Search::Scratch primary_scratch;
    const Search::Result incumbent = Search::find_path(
        grid, 0, /*orientation=*/1, 3, primary_scratch, forward_cost,
        [](int, int) { return 0; }, [] { return false; });

    assert(incumbent.path == std::vector<int>({0, 1, 3}));
    assert(incumbent.move_cost + incumbent.rotations == 4);

    Frontier::Scratch frontier_scratch;
    const Search::Result best = Frontier::find_path(
        grid, 0, /*orientation=*/1, 3,
        Frontier::budget_from_incumbent(incumbent), frontier_scratch,
        forward_cost, [] { return false; });

    assert(best.path == incumbent.path);
    assert(best.move_cost + best.rotations == 4);

    Frontier::Scratch refinement_scratch;
    const Search::Result refined = Frontier::refine_path(
        grid, 0, /*orientation=*/1, 3, incumbent, refinement_scratch,
        forward_cost, [] { return false; });

    assert(refined.path == incumbent.path);
    assert(refined.move_cost + refined.rotations == 4);
}

static void does_not_spend_rotation_credit_on_higher_flow() {
    const Search::Grid grid = open_grid(2, 2);
    const auto forward_cost = [](int from, int to, int) {
        Search::ForwardCost cost;
        if (from == 0 && to == 2) cost.op_flow = 1;
        return cost;
    };
    Search::Scratch primary_scratch;
    const Search::Result incumbent = Search::find_path(
        grid, 0, /*orientation=*/1, 3, primary_scratch, forward_cost,
        [](int, int) { return 0; }, [] { return false; });

    assert(incumbent.found);
    assert(incumbent.path == std::vector<int>({0, 1, 3}));
    assert(incumbent.rotations == 2);
    assert(incumbent.op_flow == 0);

    Frontier::Scratch frontier_scratch;
    const Search::Result refined = Frontier::refine_path(
        grid, 0, /*orientation=*/1, 3, incumbent, frontier_scratch,
        forward_cost, [] { return false; });

    assert(refined.path == incumbent.path);
    assert(refined.actions == incumbent.actions);
    assert(refined.op_flow == incumbent.op_flow);
}

static void minimizes_weighted_actions_inside_the_legacy_budget() {
    const Search::Grid grid = open_grid(2, 2);
    Frontier::Scratch scratch;
    const Search::Result result = Frontier::find_path(
        grid, 0, /*orientation=*/1, 3,
        {/*move_limit=*/3, /*op_flow_limit=*/0,
         /*vertex_flow_limit=*/0, /*forward_limit=*/2}, scratch,
        [](int from, int to, int) {
            Search::ForwardCost cost;
            if (from == 0 && to == 2) cost.move = 2;
            return cost;
        }, [] { return false; });

    assert(result.found);
    assert(result.path == std::vector<int>({0, 2, 3}));
    assert(result.actions == 3);
    assert(result.rotations == 1);
    assert(result.move_cost == 3);
}

static void rejects_a_short_route_above_the_flow_budget() {
    const Search::Grid grid = open_grid(2, 3);
    Frontier::Scratch scratch;
    const Search::Result result = Frontier::find_path(
        grid, 0, /*orientation=*/0, 2,
        {/*move_limit=*/4, /*op_flow_limit=*/0,
         /*vertex_flow_limit=*/0, /*forward_limit=*/4}, scratch,
        [](int from, int to, int) {
            Search::ForwardCost cost;
            if (from == 0 && to == 1) cost.op_flow = 20;
            return cost;
        }, [] { return false; });

    assert(result.found);
    assert(result.path == std::vector<int>({0, 3, 4, 5, 2}));
    assert(result.forward == 4);
    assert(result.actions == 7);
    assert(result.op_flow == 0);
}

static void fails_closed_when_no_route_fits_both_budgets() {
    const Search::Grid grid = open_grid(2, 3);
    Frontier::Scratch scratch;
    const Search::Result result = Frontier::find_path(
        grid, 0, /*orientation=*/0, 2,
        {/*move_limit=*/4, /*op_flow_limit=*/0,
         /*vertex_flow_limit=*/0, /*forward_limit=*/2}, scratch,
        [](int from, int to, int) {
            Search::ForwardCost cost;
            if (from == 0 && to == 1) cost.op_flow = 20;
            return cost;
        }, [] { return false; });

    assert(!result.found);
    assert(!result.deadline_hit);
}

int main() {
    refines_the_incumbent_as_a_whole_route();
    preserves_weighted_action_cost_before_rotation_count();
    does_not_spend_rotation_credit_on_higher_flow();
    minimizes_weighted_actions_inside_the_legacy_budget();
    rejects_a_short_route_above_the_flow_budget();
    fails_closed_when_no_route_fits_both_budgets();
    return 0;
}
