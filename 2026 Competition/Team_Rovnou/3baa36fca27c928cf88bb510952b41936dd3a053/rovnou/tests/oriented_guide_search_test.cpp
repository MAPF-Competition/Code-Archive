#include <cassert>
#include <cstdint>
#include <vector>

#include "../../src/dp_fork/oriented_guide_search.h"

namespace Search = DPFork::OrientedGuideSearch;

static Search::Grid make_grid(const std::vector<const char*>& rows) {
    assert(!rows.empty());
    const int cols = static_cast<int>(std::char_traits<char>::length(rows[0]));
    std::vector<std::uint8_t> walkable;
    for (const char* row : rows) {
        assert(static_cast<int>(std::char_traits<char>::length(row)) == cols);
        for (int col = 0; col < cols; ++col) {
            walkable.push_back(row[col] != '#');
        }
    }
    return {static_cast<int>(rows.size()), cols, std::move(walkable)};
}

static Search::Result solve(const Search::Grid& grid, int start,
                            int orientation, int goal) {
    Search::Scratch scratch;
    return Search::find_path(
        grid, start, orientation, goal, scratch,
        [](int, int, int) { return Search::ForwardCost{}; },
        [](int, int) { return 0; }, [] { return false; });
}

static void keeps_headings_as_distinct_states() {
    const Search::Grid grid = make_grid({
        ".#.....#",
        "....#...",
        ".#.##...",
        "..#.#...",
        "#...##..",
        "##...#..",
        "...#....",
        "#.#.#...",
    });
    const Search::Result result = solve(grid, 0, 0, 63);

    assert(result.found);
    assert(result.forward == 14);
    assert(result.rotations == 9);
    assert(result.actions == 23);
    assert(result.path.front() == 0);
    assert(result.path.back() == 63);
    assert(result.metrics.expanded > 0);
    assert(result.metrics.generated >= result.metrics.expanded);
    assert(result.metrics.state_capacity == 256);
}

static void charges_the_actual_start_orientation() {
    const Search::Grid grid = make_grid({".."});
    const Search::Result east = solve(grid, 0, 0, 1);
    const Search::Result west = solve(grid, 0, 2, 1);

    assert(east.found && west.found);
    assert(east.actions == 1);
    assert(west.actions == 3);
    assert(west.rotations == 2);
    assert(east.path == west.path);
}

static void keeps_forward_prices_in_the_primary_objective() {
    const Search::Grid grid = make_grid({"...", "..."});
    Search::Scratch scratch;
    const Search::Result result = Search::find_path(
        grid, 0, 0, 2, scratch,
        [](int from, int to, int) {
            Search::ForwardCost cost;
            if (from == 0 && to == 1) cost.op_flow = 20;
            return cost;
        },
        [](int, int) { return 0; }, [] { return false; });

    assert(result.found);
    assert(result.path == std::vector<int>({0, 3, 4, 5, 2}));
    assert(result.forward == 4);
    assert(result.rotations == 3);
    assert(result.op_flow == 0);
}

static void preserves_move_cost_before_minimizing_rotations() {
    const Search::Grid grid = make_grid({"..", ".."});
    Search::Scratch scratch;
    const Search::Result result = Search::find_path(
        grid, 0, /*orientation=*/1, 3, scratch,
        [](int from, int to, int) {
            Search::ForwardCost cost;
            if (from == 0 && to == 2) cost.move = 2;
            return cost;
        },
        [](int, int) { return 0; }, [] { return false; });

    assert(result.found);
    assert(result.path == std::vector<int>({0, 1, 3}));
    assert(result.move_cost == 2);
    assert(result.rotations == 2);
}

static void deadline_and_invalid_input_fail_closed() {
    const Search::Grid grid = make_grid({".."});
    Search::Scratch scratch;
    const Search::Result expired = Search::find_path(
        grid, 0, 0, 1, scratch,
        [](int, int, int) { return Search::ForwardCost{}; },
        [](int, int) { return 0; }, [] { return true; });
    const Search::Result invalid = solve(grid, 0, 7, 1);

    assert(!expired.found && expired.deadline_hit);
    assert(!invalid.found && !invalid.deadline_hit);
}

int main() {
    keeps_headings_as_distinct_states();
    charges_the_actual_start_orientation();
    keeps_forward_prices_in_the_primary_objective();
    preserves_move_cost_before_minimizing_rotations();
    deadline_and_invalid_input_fail_closed();
    return 0;
}
