// RED-first contract for the rand-only NMS-shaped OP5 clone race.
//
// The production implementation must keep the existing LORR_OP5 gate as the
// sole default-OFF switch, run one independent operation-assignment search per
// requested worker, reduce deterministically, and never emit a conflicting
// five-step assignment.  Fixed-work mode makes the search reproducible in a
// unit test; the production facade supplies a shared wall deadline instead.

#include <cassert>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../../src/dp_fork/op5_gate.h"
#include "../../src/dp_fork/op5_race.h"
#include "../../src/dp_fork/op5_refiner.h"
#include "../../src/dp_fork/op5_task_distance.h"
#include "../../src/dp_fork/refine.h"

namespace {

using DPFork::Op5::AssignConfig;
using DPFork::Op5::AssignResult;
using DPFork::Op5::GridView;
using DPFork::Op5::Heuristic;
using DPFork::Op5::EngineConfig;
using DPFork::Op5::EngineResult;
using DPFork::Op5::JointAssigner;
using DPFork::Op5::OpId;
using DPFork::Op5::RaceConfig;
using DPFork::Op5::RaceResult;
using DPFork::Op5::Reservation;
using DPFork::Op5::RobotState;

struct Fixture {
    int rows = 7;
    int cols = 7;
    std::vector<int> walls = std::vector<int>(49, 0);

    GridView grid() const { return GridView{rows, cols, &walls}; }
};

int manhattan(int cols, int from, int to) {
    const int from_row = from / cols;
    const int from_col = from % cols;
    const int to_row = to / cols;
    const int to_col = to % cols;
    const int row_delta = from_row > to_row
        ? from_row - to_row : to_row - from_row;
    const int col_delta = from_col > to_col
        ? from_col - to_col : to_col - from_col;
    return row_delta + col_delta;
}

std::vector<RobotState> crossing_robots() {
    return {
        {8, 0, 40}, {12, 2, 36}, {36, 0, 12}, {40, 2, 8},
        {22, 1, 26}, {26, 3, 22}, {10, 1, 38}, {38, 3, 10},
    };
}

void test_nms_random_power_shape() {
    const std::vector<RobotState> robots = {
        {8, 0, 40, 30, true},
        {12, 2, 36, 10, true},
        {36, 0, 12, 20, true},
        {40, 2, 8, 0, false},
    };
    const std::vector<std::int64_t> power =
        DPFork::Op5::nms_random_robot_power(robots);

    assert((power == std::vector<std::int64_t>{4, 16, 9, 0}));
}

void test_remaining_task_chain_distance() {
    const std::vector<int> locations = {10, 20, 30};
    const auto distance = [](int from, int to) {
        return from > to ? from - to : to - from;
    };
    assert(DPFork::Op5::remaining_task_distance(
               5, locations, 1, distance) == 25);
    assert(DPFork::Op5::remaining_task_distance(
               5, locations, 3, distance) == 0);
}

bool conflict_free(const GridView& grid,
                   const std::vector<RobotState>& robots,
                   const std::vector<OpId>& ops) {
    if (ops.size() != robots.size()) return false;
    Reservation reservation(grid);
    for (std::size_t robot = 0; robot < robots.size(); ++robot) {
        const Reservation::Node node{
            robots[robot].cell, robots[robot].ori};
        if (reservation.collides(
                static_cast<int>(robot), node, ops[robot])) {
            return false;
        }
        reservation.add_op(static_cast<int>(robot), node, ops[robot]);
    }
    return true;
}

std::string read_repo_file(const std::string& path) {
    for (const std::string& candidate : {path, "../" + path}) {
        std::ifstream stream(candidate);
        if (!stream.good()) continue;
        std::ostringstream buffer;
        buffer << stream.rdbuf();
        return buffer.str();
    }
    assert(false && "repository source file not found");
    return {};
}

void test_rand_facade_wiring() {
    const std::string source = read_repo_file(
        "src/dp_fork/op5_engine_facade.cpp");
    assert(source.find("identify_map") != std::string::npos);
    assert(source.find("race_supported_map") != std::string::npos);
    assert(source.find("visible_cpu_worker_count") != std::string::npos);
    assert(source.find("run_deadline_race") != std::string::npos);
    assert(source.find("commit_assignment") != std::string::npos);
    assert(source.find("attach_race_receipt") != std::string::npos);
    assert(source.find("remaining_task_distance") != std::string::npos);
    const std::string race_source = read_repo_file(
        "src/dp_fork/op5_race.cpp");
    assert(race_source.find("nms_random_power = true") != std::string::npos);
}

void test_incumbent_preserving_refiner_contract() {
    using DPFork::Refine::RefineCandidate;
    using DPFork::Refine::pick_best;

    const long long incumbent_score = 100;
    assert(pick_best(incumbent_score, {{99, true}}) == -1);
    assert(pick_best(incumbent_score, {{100, true}}) == -1);
    assert(pick_best(incumbent_score, {{101, false}}) == -1);
    assert(pick_best(incumbent_score, {{101, true}}) == 0);

    const DPFork::Op5::PrefixScore incumbent{2, incumbent_score};
    const RefineCandidate fewer_completions =
        DPFork::Op5::make_refine_candidate(incumbent, {1, 1000}, true);
    const RefineCandidate equal_but_worse =
        DPFork::Op5::make_refine_candidate(incumbent, {2, 99}, true);
    const RefineCandidate more_completions =
        DPFork::Op5::make_refine_candidate(incumbent, {3, -1000}, true);
    assert(pick_best(incumbent_score, {fewer_completions}) == -1);
    assert(pick_best(incumbent_score, {equal_but_worse}) == -1);
    assert(pick_best(incumbent_score, {more_completions}) == 0);

    const std::string planner = read_repo_file("src/dp_fork/planner.cpp");
    assert(planner.find("run_op5_refiner") != std::string::npos);
    assert(planner.find("Refine::pick_best(") != std::string::npos);
    assert(planner.find("base_score.tie_break_score, candidates") !=
           std::string::npos);
    assert(planner.find("actions = std::move(candidate)") !=
           std::string::npos);
}

void test_rand_scope_and_existing_gate() {
    assert(DPFork::Op5::race_supported_map("random"));
    assert(!DPFork::Op5::race_supported_map("room"));
    assert(!DPFork::Op5::race_supported_map("random-or-room"));
    assert(!DPFork::Op5::enabled());
}

void test_worker_count_uses_all_visible_cpus() {
    assert(DPFork::Op5::worker_count_for_topology(32, 16) == 32);
    assert(DPFork::Op5::worker_count_for_topology(24, 12) == 24);
    assert(DPFork::Op5::worker_count_for_topology(1, 1) == 1);
    assert(DPFork::Op5::worker_count_for_topology(0, 12) == 12);
    assert(DPFork::Op5::worker_count_for_topology(0, 0) == 1);
}

void test_fixed_work_parallel_race() {
    const Fixture fixture;
    const GridView grid = fixture.grid();
    const std::vector<RobotState> robots = crossing_robots();
    const Heuristic heuristic = [robots, cols = fixture.cols](
            int robot, int cell) {
        return manhattan(cols, cell,
                         robots[static_cast<std::size_t>(robot)].goal_cell);
    };

    AssignConfig greedy_config;
    greedy_config.seed = 17;
    greedy_config.reconstruct_budget = 1000;
    greedy_config.nms_random_power = true;
    JointAssigner greedy_assigner(grid, heuristic, greedy_config);
    const AssignResult greedy = greedy_assigner.assign(robots);

    RaceConfig config;
    config.workers = 4;
    config.iterations_per_worker = 32;
    config.seed = 17;

    const RaceResult first = DPFork::Op5::run_fixed_race(
        grid, heuristic, robots, config);
    const RaceResult second = DPFork::Op5::run_fixed_race(
        grid, heuristic, robots, config);

    assert(first.workers_started == config.workers);
    assert(first.iterations_run ==
           config.workers * config.iterations_per_worker);
    assert(first.best.score >= greedy.score);
    assert(first.best.ops == second.best.ops);
    assert(first.best.score == second.best.score);
    assert(first.iterations_run == second.iterations_run);
    assert(conflict_free(grid, robots, first.best.ops));

    EngineConfig engine_config;
    engine_config.num_steps = 4;
    EngineResult committed = DPFork::Op5::commit_assignment(
        first.best, robots, engine_config);
    DPFork::Op5::attach_race_receipt(first, committed);
    assert(committed.actions.size() == robots.size());
    assert(committed.commit_slots == 4);
    assert(committed.lookahead_slots == DPFork::Op5::kOpLen);
    for (const auto& actions : committed.actions) {
        assert(actions.size() == 4);
    }
    assert(committed.funnel.engaged());
    assert(committed.funnel.race_workers == config.workers);
    assert(committed.funnel.race_iterations == first.iterations_run);
    assert(committed.funnel.race_wall_us == first.wall_us);
    const std::string receipt = DPFork::Op5::format_line(committed.funnel);
    assert(receipt.find("race_workers=4") != std::string::npos);
    assert(receipt.find("race_iterations=128") != std::string::npos);
}

void test_stop_callback_interrupts_initial_reconstruction() {
    const Fixture fixture;
    const GridView grid = fixture.grid();
    const std::vector<RobotState> robots = crossing_robots();
    const Heuristic heuristic = [robots, cols = fixture.cols](
            int robot, int cell) {
        return manhattan(cols, cell,
                         robots[static_cast<std::size_t>(robot)].goal_cell);
    };
    AssignConfig config;
    config.seed = 31;
    config.reconstruct_budget = 1000;
    JointAssigner complete_assigner(grid, heuristic, config);
    const AssignResult complete = complete_assigner.assign(robots);
    JointAssigner assigner(grid, heuristic, config);
    int stop_polls = 0;
    const DPFork::Op5::SearchResult result = assigner.search(
        robots, 1000, [&stop_polls] { return ++stop_polls >= 2; });

    assert(stop_polls == 2);
    assert(result.iterations_run == 0);
    assert(result.best.funnel.ops_considered <
           complete.funnel.ops_considered);
    assert(conflict_free(grid, robots, result.best.ops));
}

}  // namespace

int main() {
    test_rand_scope_and_existing_gate();
    test_worker_count_uses_all_visible_cpus();
    test_nms_random_power_shape();
    test_remaining_task_chain_distance();
    test_fixed_work_parallel_race();
    test_stop_callback_interrupts_initial_reconstruction();
    test_rand_facade_wiring();
    test_incumbent_preserving_refiner_contract();
    return 0;
}
