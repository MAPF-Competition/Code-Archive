#include <cassert>
#include <cstdint>
#include <string>
#include <vector>

#include "../../src/dp_fork/guide_turn_probe.h"

namespace Probe = DPFork::GuideTurnProbe;

static Probe::Grid open_grid(int rows, int cols) {
    return Probe::Grid{
        rows, cols,
        std::vector<std::uint8_t>(static_cast<std::size_t>(rows * cols), 1)};
}

static Probe::Grid ascii_grid(const std::vector<std::string>& rows) {
    assert(!rows.empty());
    const int cols = static_cast<int>(rows.front().size());
    std::vector<std::uint8_t> walkable;
    for (const std::string& row : rows) {
        assert(static_cast<int>(row.size()) == cols);
        for (char cell : row) walkable.push_back(cell != '#');
    }
    return Probe::Grid{static_cast<int>(rows.size()), cols,
                       std::move(walkable)};
}

static void test_exact_reference_keeps_heading_labels_distinct() {
    const Probe::Grid grid = open_grid(3, 3);
    const std::vector<int> crooked = {0, 1, 4, 5, 8};
    const Probe::PathCost current =
        Probe::path_cost(crooked, /*start_orientation=*/0, grid);
    const Probe::ExactResult exact = Probe::exact_fastest_actions(
        grid, /*start=*/0, /*start_orientation=*/0, /*goal=*/8);

    assert(current.reachable);
    assert(current.forward == 4);
    assert(current.rotations == 3);
    assert(exact.cost.reachable);
    assert(exact.cost.forward == 4);
    assert(exact.cost.rotations == 1);
    assert(exact.cost.action_ticks() == 5);
    assert(exact.metrics.expanded > 0);
    assert(exact.metrics.generated >= exact.metrics.expanded);
    assert(exact.metrics.peak_open > 0);
    assert(exact.metrics.state_capacity == 36);
}

static void test_exact_reference_minimizes_action_ticks_before_distance() {
    const Probe::Grid grid = ascii_grid({
        ".#.....#",
        "....#...",
        ".#.##...",
        "..#.#...",
        "#...##..",
        "##...#..",
        "...#....",
        "#.#.#...",
    });
    const Probe::ExactResult exact = Probe::exact_fastest_actions(
        grid, /*start=*/0, /*start_orientation=*/0, /*goal=*/63);

    // The shortest spatial route is 14 forward + 9 rotations = 23 ticks.
    // The fastest action route deliberately walks farther: 16 + 6 = 22.
    assert(exact.cost.reachable);
    assert(exact.cost.forward == 16);
    assert(exact.cost.rotations == 6);
    assert(exact.cost.action_ticks() == 22);
}

static void test_initial_orientation_is_charged() {
    const Probe::Grid grid = open_grid(1, 2);
    const Probe::PathCost cost =
        Probe::path_cost({0, 1}, /*start_orientation=*/2, grid);
    assert(cost.reachable);
    assert(cost.forward == 1);
    assert(cost.rotations == 2);
}

static void test_invalid_path_fails_closed() {
    const Probe::Grid grid = open_grid(2, 2);
    const Probe::PathCost non_adjacent =
        Probe::path_cost({0, 3}, /*start_orientation=*/0, grid);
    const Probe::PathCost through_wall = Probe::path_cost(
        {0, 1}, /*start_orientation=*/0,
        Probe::Grid{1, 2, std::vector<std::uint8_t>{1, 0}});
    assert(!non_adjacent.reachable);
    assert(!through_wall.reachable);
}

static void test_only_executor_received_rows_are_counted() {
    const Probe::PathCost current{4, 3, true};
    const Probe::PathCost exact{4, 1, true};
    const Probe::Receipt accepted = Probe::make_receipt(
        current, exact, /*planned_first_action=*/2,
        /*executor_action=*/2, /*guide_valid=*/true);
    assert(accepted.received);
    assert(accepted.excess_rotations == 2);
    assert(accepted.length_delta == 0);
    assert(accepted.action_delta == 2);

    const Probe::Receipt rejected = Probe::make_receipt(
        current, exact, /*planned_first_action=*/2,
        /*executor_action=*/1, /*guide_valid=*/true);
    assert(!rejected.received);

    const Probe::Receipt trivial = Probe::make_receipt(
        Probe::PathCost{0, 0, true}, Probe::PathCost{0, 0, true},
        /*planned_first_action=*/3, /*executor_action=*/3,
        /*guide_valid=*/true);
    assert(!trivial.received);
}

static void test_completed_guide_trace_payload_is_self_contained() {
    const std::string data = Probe::guide_path_data(
        /*start=*/4, /*start_orientation=*/2, /*goal=*/8,
        /*g=*/7, /*op_flow=*/11, /*vertex_flow=*/13,
        std::vector<int>{4, 5, 8});
    assert(data.find("\"start\":4") != std::string::npos);
    assert(data.find("\"start_ori\":2") != std::string::npos);
    assert(data.find("\"goal\":8") != std::string::npos);
    assert(data.find("\"g\":7") != std::string::npos);
    assert(data.find("\"op_flow\":11") != std::string::npos);
    assert(data.find("\"vertex_flow\":13") != std::string::npos);
    assert(data.find("\"path\":[4,5,8]") != std::string::npos);
}

static void test_trace_rows_join_only_on_executor_receipt() {
    const std::string guide =
        "{\"tick\":10,\"agent\":7,\"layer\":\"guide\","
        "\"event\":\"path\",\"data\":{\"start\":0,\"start_ori\":0,"
        "\"goal\":8,\"g\":4,\"op_flow\":5,\"vertex_flow\":6,"
        "\"path\":[0,1,4,5,8]}}";
    const std::string exec =
        "{\"tick\":10,\"agent\":7,\"layer\":\"exec\","
        "\"event\":\"tick\",\"data\":{\"x\":0,\"y\":0,\"ori\":0,"
        "\"cmd\":0,\"indelay\":0,\"counter\":0,\"goal\":8,"
        "\"act\":0}}";
    Probe::GuideEvent guide_event;
    Probe::ExecEvent exec_event;
    assert(Probe::parse_guide_event(guide, guide_event));
    assert(Probe::parse_exec_event(exec, /*cols=*/3, exec_event));
    assert(guide_event.path == std::vector<int>({0, 1, 4, 5, 8}));
    assert(exec_event.staged_action == 0);
    assert(exec_event.counter == 0);

    const Probe::Grid grid = open_grid(3, 3);
    const int planned = Probe::guide_action_at(
        guide_event.path, exec_event.location, exec_event.orientation, grid);
    const Probe::Receipt receipt = Probe::make_receipt(
        Probe::path_cost(guide_event.path, guide_event.start_orientation, grid),
        Probe::exact_fastest_actions(
            grid, guide_event.start, guide_event.start_orientation,
            guide_event.goal).cost,
        planned, exec_event.staged_action,
        Probe::is_executor_action_start(exec_event));
    assert(receipt.received);
    assert(receipt.excess_rotations == 2);

    exec_event.command = 1;
    assert(!Probe::is_executor_action_start(exec_event));
}

static void test_guide_action_tracks_path_orientation() {
    const Probe::Grid grid = open_grid(3, 3);
    const std::vector<int> path{0, 1, 4, 5, 8};
    assert(Probe::guide_action_at(path, 0, /*orientation=*/0, grid) == 0);
    assert(Probe::guide_action_at(path, 1, /*orientation=*/0, grid) == 1);
    assert(Probe::guide_action_at(path, 4, /*orientation=*/1, grid) == 2);
    assert(Probe::guide_action_at(path, 8, /*orientation=*/1, grid) == -1);
}

static void test_receipt_join_uses_trace_order_and_fails_closed() {
    const Probe::Grid grid = open_grid(3, 3);
    Probe::GuideEvent old_guide;
    old_guide.goal = 8;
    old_guide.sequence = 1;
    old_guide.path = {0, 1, 4, 5, 8};
    Probe::ExecEvent executed;
    executed.location = 0;
    executed.orientation = 0;
    executed.command = 0;
    executed.goal = 8;
    executed.staged_action = 0;
    executed.counter = 0;
    executed.sequence = 5;
    int planned_action = -1;

    Probe::GuideEvent future_guide = old_guide;
    future_guide.sequence = 6;
    assert(Probe::received_guide_index(
               {old_guide, future_guide}, executed, grid, planned_action) == 0);
    assert(planned_action == 0);

    Probe::GuideEvent newer_mismatch = old_guide;
    newer_mismatch.sequence = 4;
    newer_mismatch.path = {0, 3, 4, 5, 8};
    assert(Probe::received_guide_index(
               {old_guide, newer_mismatch}, executed, grid,
               planned_action) == -1);
}

int main() {
    test_exact_reference_keeps_heading_labels_distinct();
    test_exact_reference_minimizes_action_ticks_before_distance();
    test_initial_orientation_is_charged();
    test_invalid_path_fails_closed();
    test_only_executor_received_rows_are_counted();
    test_completed_guide_trace_payload_is_self_contained();
    test_trace_rows_join_only_on_executor_receipt();
    test_guide_action_tracks_path_orientation();
    test_receipt_join_uses_trace_order_and_fails_closed();
    return 0;
}
