#include <cassert>
#include <chrono>
#include <cmath>
#include <list>
#include <random>
#include <unordered_set>
#include <vector>

#include "../src/dp_fork/preopen_eligibility.h"
#include "../src/dp_fork/preopen_rematch.h"

using dp_fork::preopen::PreopenRematch;
namespace assignment_anneal = dp_fork::preopen::assignment_anneal;

namespace {

int location(int columns, int x, int y) {
    return y * columns + x;
}

SharedEnvironment make_environment() {
    constexpr int kRows = 8;
    constexpr int kColumns = 128;
    constexpr int kAgents = 12;
    SharedEnvironment environment;
    environment.rows = kRows;
    environment.cols = kColumns;
    environment.num_of_agents = kAgents;
    environment.map.assign(kRows * kColumns, 0);

    environment.curr_states.emplace_back(location(kColumns, 0, 0), 0, 0);
    environment.curr_states.emplace_back(location(kColumns, 6, 0), 0, 0);
    for (int agent = 2; agent < kAgents; ++agent) {
        environment.curr_states.emplace_back(
            location(kColumns, 5 + 10 * agent, 4), 0, 0);
    }

    const auto add_task = [&](int task_id, int pickup) {
        Task task(task_id, std::list<int>{pickup}, 0);
        task.idx_next_loc = 0;
        task.t_completed = -1;
        environment.task_pool[task_id] = task;
    };
    // First pair has distance matrix [[0, 6], [6, 10]]. Hungarian minimizes
    // the sum with the diagonal (worst=10); the balanced anneal can select the
    // cross assignment (worst=6), giving the parallel chains a real landscape.
    add_task(100, location(kColumns, 0, 0));
    add_task(101, location(kColumns, 1, 5));
    for (int agent = 2; agent < kAgents; ++agent) {
        add_task(100 + agent, location(kColumns, 5 + 10 * agent, 5));
    }
    return environment;
}

TimePoint generous_deadline() {
    return std::chrono::steady_clock::now() + std::chrono::minutes(1);
}

void configure_maze_semantics(PreopenRematch& rematch) {
    rematch.externality_weight = 0.0;
    rematch.tail_weight = 0.0;
    rematch.switch_margin = 0.0;
    rematch.pickup_lock_dist = 0;
    rematch.candidate_k = 24;
}

std::vector<int> run_maze_reference() {
    SharedEnvironment environment = make_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    PreopenRematch rematch;
    configure_maze_semantics(rematch);
    rematch.rematch(&environment, schedule, generous_deadline());
    return schedule;
}

struct ParallelResult {
    std::vector<int> schedule;
    int workers = 0;
    int cost_workers = 0;
    int chains = 0;
    int transitions = 0;
    int unique_assignments = 0;
};

ParallelResult run_parallel(int thread_count) {
    SharedEnvironment environment = make_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    PreopenRematch rematch;
    configure_maze_semantics(rematch);
    rematch.parallel_threads = thread_count;
    rematch.rematch(&environment, schedule, generous_deadline());
    return {
        schedule,
        rematch.last_worker_count(),
        rematch.last_cost_worker_count(),
        rematch.last_chain_count(),
        rematch.last_chain_transitions(),
        rematch.last_unique_assignments(),
    };
}

SharedEnvironment make_named_environment(int rows, int columns,
                                         int agent_count,
                                         const char* map_name) {
    SharedEnvironment environment;
    environment.rows = rows;
    environment.cols = columns;
    environment.num_of_agents = agent_count;
    environment.map_name = map_name;
    environment.map.assign(static_cast<std::size_t>(rows) * columns, 0);
    return environment;
}

void require_maze_refine_entry_for_target_maps() {
    SharedEnvironment random =
        make_named_environment(64, 64, 400, "random-32-32-20");
    SharedEnvironment fulfill =
        make_named_environment(140, 500, 2500, "fulfill");
    SharedEnvironment boston =
        make_named_environment(256, 256, 600, "Boston_0_256");

    assert(preopen_eligible(&random) &&
           "random must enter the same refine rematch path as maze");
    assert(preopen_eligible(&fulfill) &&
           "fulfill must enter the same refine rematch path as maze");
    assert(preopen_eligible(&boston) &&
           "boston must enter the same refine rematch path as maze");
}

void require_balanced_assignment_objective() {
    const std::vector<std::vector<double>> cost = {
        {0.0, 6.0},
        {6.0, 10.0},
    };
    const std::vector<int> hungarian = {0, 1};
    const std::vector<int> balanced = {1, 0};
    assert(assignment_anneal::balanced_energy(cost, balanced) <
           assignment_anneal::balanced_energy(cost, hungarian));
    assert(assignment_anneal::metropolis_accept(9.0, 10.0, 0.0, 0.99));
    assert(!assignment_anneal::metropolis_accept(11.0, 10.0, 0.0, 0.0));
}

void require_deterministic_distinct_chain_seeds() {
    const std::uint32_t first = assignment_anneal::chain_seed(7, 0);
    const std::uint32_t repeated = assignment_anneal::chain_seed(7, 0);
    assert(first == repeated);
    for (int chain = 1; chain < 12; ++chain) {
        assert(first != assignment_anneal::chain_seed(7, chain));
    }
}

void require_sparse_candidate_diversity() {
    constexpr int kRows = 64;
    std::vector<std::vector<double>> cost(
        kRows, std::vector<double>(kRows, 1.0e12));
    std::vector<int> initial(kRows, 0);
    for (int row = 0; row < kRows; ++row) {
        initial[row] = row;
        cost[row][row] = 10.0;
        cost[row][row ^ 1] = 9.0;
    }
    std::vector<assignment_anneal::ChainResult> results;
    for (int chain = 0; chain < 12; ++chain) {
        results.push_back(assignment_anneal::run_chain(
            cost, initial, assignment_anneal::chain_seed(3, chain)));
    }
    assert(assignment_anneal::unique_assignment_count(results) > 12);
}

void require_adaptive_chain_depth_for_large_batches() {
    assert(assignment_anneal::transition_count_for_rows(12) >= 512);
    assert(assignment_anneal::transition_count_for_rows(256) == 512);
    assert(assignment_anneal::transition_count_for_rows(1024) >= 8192);
    assert(assignment_anneal::uses_reference_clone(256));
    assert(!assignment_anneal::uses_reference_clone(1024));
}

void require_dummy_assignment_can_move_to_unused_task() {
    const std::vector<std::vector<double>> cost = {
        {1.0, 1.0e12, 100.0, 100.0},
        {1.0e12, 1.0, 100.0, 100.0},
    };
    const std::vector<int> dummy_assignment = {2, 3};
    const auto result = assignment_anneal::run_chain(
        cost, dummy_assignment, assignment_anneal::chain_seed(4, 0), 512);
    assert(result.transitions == 512);
    assert(result.best_energy <
           assignment_anneal::balanced_energy(cost, dummy_assignment));
    assert((result.best_assignment == std::vector<int>{0, 1}));
}

void require_incremental_proposal_energy_matches_full_evaluation() {
    const std::vector<std::vector<double>> cost = {
        {1.0, 8.0, 12.0, 100.0, 100.0},
        {7.0, 2.0, 9.0, 100.0, 100.0},
        {6.0, 5.0, 3.0, 100.0, 100.0},
    };
    assignment_anneal::AssignmentState state(cost, {3, 4, 2});
    const auto move = assignment_anneal::make_column_proposal(
        cost, state, 0, 0);
    assert(move.valid);
    assert(std::abs(move.energy - assignment_anneal::balanced_energy(
        cost, {0, 4, 2})) < 1.0e-9);
    assignment_anneal::commit_proposal(state, move);
    assert(std::abs(state.energy() - assignment_anneal::balanced_energy(
        cost, state.assignment)) < 1.0e-9);

    const auto swap = assignment_anneal::make_column_proposal(
        cost, state, 1, 0);
    assert(swap.valid);
    assert(std::abs(swap.energy - assignment_anneal::balanced_energy(
        cost, {4, 0, 2})) < 1.0e-9);

    std::mt19937 random(17);
    for (int iteration = 0; iteration < 1000; ++iteration) {
        const int row = static_cast<int>(random() % cost.size());
        const int column = static_cast<int>(random() % cost.front().size());
        const auto proposal = assignment_anneal::make_column_proposal(
            cost, state, row, column);
        if (!proposal.valid) continue;
        std::vector<int> expected = state.assignment;
        expected[static_cast<std::size_t>(proposal.first_row)] =
            proposal.target_column;
        if (proposal.second_row >= 0) {
            expected[static_cast<std::size_t>(proposal.second_row)] =
                proposal.first_old_column;
        }
        assert(std::abs(proposal.energy -
            assignment_anneal::balanced_energy(cost, expected)) < 1.0e-9);
        if (iteration % 2 == 0) {
            assignment_anneal::commit_proposal(state, proposal);
            assert(state.assignment == expected);
            assert(std::abs(state.energy() -
                assignment_anneal::balanced_energy(cost, expected)) < 1.0e-9);
        }
    }
}

void require_fast_shared_feasible_starts_are_distinct() {
    constexpr int kRows = 128;
    constexpr int kColumns = 256;
    std::vector<std::vector<double>> cost(
        kRows, std::vector<double>(kColumns, 1.0e12));
    for (int row = 0; row < kRows; ++row) {
        cost[row][row] = 1.0;
        for (int column = kRows; column < kColumns; ++column) {
            cost[row][column] = 100.0;
        }
    }
    const std::vector<int> shared =
        assignment_anneal::shared_feasible_columns(cost);
    assert(shared.size() == kRows);

    std::unordered_set<std::uint64_t> starts;
    for (int clone = 0; clone < 32; ++clone) {
        const std::vector<int> assignment =
            assignment_anneal::randomized_shared_assignment(
                shared, kRows, assignment_anneal::chain_seed(9, clone));
        assert(assignment.size() == kRows);
        starts.insert(assignment_anneal::assignment_hash(assignment));
    }
    assert(starts.size() == 32);
}

}  // namespace

int main() {
    require_balanced_assignment_objective();
    require_deterministic_distinct_chain_seeds();
    require_sparse_candidate_diversity();
    require_adaptive_chain_depth_for_large_batches();
    require_dummy_assignment_can_move_to_unused_task();
    require_incremental_proposal_energy_matches_full_evaluation();
    require_fast_shared_feasible_starts_are_distinct();
    const std::vector<int> maze_schedule = run_maze_reference();
    const ParallelResult one_worker = run_parallel(1);
    const ParallelResult twelve_workers = run_parallel(12);

    assert(one_worker.schedule == maze_schedule &&
           "one-worker preopen remains the maze reference arm");
    assert(twelve_workers.schedule != one_worker.schedule &&
           "twelve annealing chains must be able to select a distinct assignment");
    assert(twelve_workers.workers == 12 &&
           "all twelve configured assignment workers must run");
    assert(twelve_workers.cost_workers == 12 &&
           "all twelve configured workers build exact cost rows");
    assert(twelve_workers.chains == 12 &&
           "all twelve configured workers must run an assignment chain");
    assert(twelve_workers.transitions ==
               12 * assignment_anneal::transition_count_for_rows(12) &&
           "each assignment clone must run the adaptive search depth");
    assert(twelve_workers.unique_assignments > 12 &&
           "parallel chains must explore diverse assignments");
    require_maze_refine_entry_for_target_maps();
    return 0;
}
