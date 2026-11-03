#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstring>
#include <list>
#include <vector>

#include "../src/dp_fork/preopen_batch.h"
#include "../src/dp_fork/preopen_batch_eligibility.h"
#include "../src/dp_fork/preopen_batch_gate.h"

using dp_fork::preopen::BatchPreopenRematch;
namespace assignment_anneal = dp_fork::preopen::assignment_anneal;

namespace {

SharedEnvironment make_open_environment(int rows, int columns,
                                        int agent_count) {
    SharedEnvironment environment;
    environment.rows = rows;
    environment.cols = columns;
    environment.num_of_agents = agent_count;
    environment.map.assign(static_cast<std::size_t>(rows) * columns, 0);
    return environment;
}

void add_unopened_task(SharedEnvironment& environment, int task_id,
                       int pickup) {
    Task task(task_id, std::list<int>{pickup}, 0);
    task.idx_next_loc = 0;
    task.t_completed = -1;
    environment.task_pool[task_id] = task;
}

TimePoint future_deadline() {
    return std::chrono::steady_clock::now() + std::chrono::minutes(1);
}

TimePoint expired_deadline() {
    return std::chrono::steady_clock::now() - std::chrono::minutes(1);
}

SharedEnvironment make_private_pairs_environment() {
    SharedEnvironment environment = make_open_environment(4, 64, 12);
    for (int agent = 0; agent < environment.num_of_agents; ++agent) {
        const int current = 2 + 5 * agent;
        environment.curr_states.emplace_back(current, 0, 0);
        add_unopened_task(environment, 100 + agent, current + 64);
    }
    return environment;
}

SharedEnvironment make_assignment_tradeoff_environment() {
    constexpr int kColumns = 128;
    SharedEnvironment environment = make_open_environment(8, kColumns, 12);
    environment.curr_states.emplace_back(0, 0, 0);
    environment.curr_states.emplace_back(6, 0, 0);
    for (int agent = 2; agent < 12; ++agent) {
        environment.curr_states.emplace_back(5 + 10 * agent + 4 * kColumns,
                                             0, 0);
    }
    add_unopened_task(environment, 100, 0);
    add_unopened_task(environment, 101, 1 + 5 * kColumns);
    for (int agent = 2; agent < 12; ++agent) {
        add_unopened_task(environment, 100 + agent,
                          5 + 10 * agent + 5 * kColumns);
    }
    return environment;
}

struct AssignmentArmResult {
    std::vector<int> schedule;
    int workers = 0;
    int cost_workers = 0;
    int full_clones = 0;
    int reference_clones = 0;
    int chains = 0;
    int transitions = 0;
    int initial_assignments = 0;
    int unique_assignments = 0;
};

AssignmentArmResult run_assignment_arm(int threads) {
    SharedEnvironment environment = make_assignment_tradeoff_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    BatchPreopenRematch rematch;
    rematch.externality_weight = 0.0;
    rematch.pickup_lock_dist = 0;
    rematch.threads = threads;
    rematch.rematch(&environment, schedule, future_deadline());
    return {schedule, rematch.last_worker_count(),
            rematch.last_cost_worker_count(), rematch.last_full_clone_count(),
            rematch.last_reference_clone_count(),
            rematch.last_chain_count(),
            rematch.last_chain_transitions(),
            rematch.last_unique_initial_assignments(),
            rematch.last_unique_assignments()};
}

void test_default_off_gate_contract() {
    assert(PreopenBatchGate::parse_tristate(nullptr) == 0);
    assert(PreopenBatchGate::parse_tristate("") == 0);
    assert(PreopenBatchGate::parse_tristate("invalid") == 0);
    assert(PreopenBatchGate::parse_tristate("on") == 1);
    assert(PreopenBatchGate::parse_tristate("1") == 1);
    assert(PreopenBatchGate::parse_tristate("off") == -1);
    assert(PreopenBatchGate::parse_tristate("0") == -1);
    assert(!PreopenBatchGate::resolve(0, 0));
    assert(PreopenBatchGate::resolve(1, 0));
    assert(!PreopenBatchGate::resolve(-1, 1));
}

void test_batch_limit_rotates_and_reaches_assignment_chains() {
    SharedEnvironment environment = make_private_pairs_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    BatchPreopenRematch rematch;
    rematch.externality_weight = 0.0;
    rematch.pickup_lock_dist = 0;
    rematch.threads = 12;
    rematch.batch_n = 4;

    rematch.rematch(&environment, schedule, future_deadline());
    assert(std::count_if(schedule.begin(), schedule.end(),
                         [](int task) { return task >= 0; }) == 4);
    assert(rematch.last_batch_agent_count() == 4);
    assert(rematch.cursor_value() == 4);
    assert(rematch.last_chain_count() == 12);

    rematch.rematch(&environment, schedule, future_deadline());
    assert(std::count_if(schedule.begin(), schedule.end(),
                         [](int task) { return task >= 0; }) == 8);
    assert(rematch.cursor_value() == 8);
    std::vector<int> assigned;
    std::copy_if(schedule.begin(), schedule.end(),
                 std::back_inserter(assigned),
                 [](int task) { return task >= 0; });
    std::sort(assigned.begin(), assigned.end());
    assert(std::adjacent_find(assigned.begin(), assigned.end()) ==
           assigned.end());
}

void test_expired_deadline_is_atomic_noop() {
    SharedEnvironment environment = make_private_pairs_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    const std::vector<int> original = schedule;
    BatchPreopenRematch rematch;
    rematch.threads = 12;
    rematch.rematch(&environment, schedule, expired_deadline());
    assert(schedule == original);
    assert(rematch.stat_aborts_ == 1);
}

void test_parallel_workers_build_cost_rows_and_assignment_chains() {
    const int transitions_per_clone =
        assignment_anneal::transition_count_for_rows(12);
    const AssignmentArmResult serial = run_assignment_arm(1);
    const AssignmentArmResult parallel = run_assignment_arm(12);
    const AssignmentArmResult repeated = run_assignment_arm(12);
    const AssignmentArmResult parallel32 = run_assignment_arm(32);
    const AssignmentArmResult repeated32 = run_assignment_arm(32);
    assert(serial.chains == 0);
    assert(serial.full_clones == 0);
    assert(serial.reference_clones == 0);
    assert(parallel.cost_workers == 12);
    assert(parallel.workers == 12);
    assert(parallel.full_clones == 12);
    assert(parallel.reference_clones == 1);
    assert(parallel.chains == 12);
    assert(transitions_per_clone >= 512);
    assert(parallel.transitions == 12 * transitions_per_clone);
    assert(parallel.initial_assignments > 1);
    assert(parallel.unique_assignments > 12);
    assert(parallel.schedule != serial.schedule);
    assert(parallel.schedule == repeated.schedule);
    assert(parallel32.workers == 32);
    assert(parallel32.full_clones == 32);
    assert(parallel32.reference_clones == 1);
    assert(parallel32.chains == 32);
    assert(parallel32.transitions == 32 * transitions_per_clone);
    assert(parallel32.initial_assignments > 1);
    assert(parallel32.schedule == repeated32.schedule);
    std::vector<int> assigned = parallel.schedule;
    std::sort(assigned.begin(), assigned.end());
    assert(std::adjacent_find(assigned.begin(), assigned.end()) ==
           assigned.end());
}

void test_reference_clone_hungarian_is_deadline_bounded() {
    const std::vector<std::vector<double>> cost = {
        {1.0, 4.0},
        {4.0, 1.0},
    };
    assert((assignment_anneal::hungarian_assignment_until(
                cost, future_deadline()) == std::vector<int>{0, 1}));
    assert(assignment_anneal::hungarian_assignment_until(
               cost, expired_deadline()).empty());
}

void test_full_clone_depth_scales_beyond_the_old_cap() {
    constexpr std::size_t kLargeBatchRows = 1024;
    assert(assignment_anneal::transition_count_for_rows(kLargeBatchRows) >=
           8 * static_cast<int>(kLargeBatchRows));
}

void test_parallel_exact_tables_are_reused_across_windows() {
    SharedEnvironment environment = make_assignment_tradeoff_environment();
    std::vector<int> schedule(environment.num_of_agents, -1);
    BatchPreopenRematch rematch;
    rematch.externality_weight = 0.0;
    rematch.pickup_lock_dist = 0;
    rematch.threads = 12;

    rematch.rematch(&environment, schedule, future_deadline());
    assert(rematch.last_prewarm_new_source_count() == 12);
    assert(rematch.last_prewarm_cached_source_count() == 0);

    rematch.rematch(&environment, schedule, future_deadline());
    assert(rematch.last_prewarm_new_source_count() == 0);
    assert(rematch.last_prewarm_cached_source_count() == 12);
    assert(rematch.last_full_clone_count() == 12);
}

SharedEnvironment make_dimensions_environment(int rows, int columns,
                                              const char* map_name) {
    SharedEnvironment environment = make_open_environment(rows, columns, 1);
    environment.map_name = map_name;
    return environment;
}

SharedEnvironment make_room_environment() {
    SharedEnvironment environment = make_open_environment(64, 64, 1);
    environment.map_name = "room-64-64-16";
    for (int x = 0; x < 64; ++x) {
        if (x == 8 || x == 24 || x == 40 || x == 56) continue;
        environment.map[16 * 64 + x] = 1;
        environment.map[32 * 64 + x] = 1;
        environment.map[48 * 64 + x] = 1;
    }
    for (int y = 0; y < 64; ++y) {
        if (y == 8 || y == 24 || y == 40 || y == 56) continue;
        environment.map[y * 64 + 16] = 1;
        environment.map[y * 64 + 32] = 1;
        environment.map[y * 64 + 48] = 1;
    }
    return environment;
}

void test_map_eligibility() {
    SharedEnvironment random =
        make_dimensions_environment(64, 64, "random-32-32-20");
    SharedEnvironment fulfill =
        make_dimensions_environment(140, 500, "fulfill");
    SharedEnvironment boston =
        make_dimensions_environment(256, 256, "Boston_0_256");
    SharedEnvironment orz = make_dimensions_environment(656, 1491, "orz");
    SharedEnvironment iron = make_dimensions_environment(1912, 1800, "iron");
    SharedEnvironment maze = make_dimensions_environment(32, 32, "maze");
    SharedEnvironment unknown = make_dimensions_environment(50, 50, "unknown");
    SharedEnvironment room = make_room_environment();

    assert(preopen_batch_eligible(&random));
    assert(preopen_batch_eligible(&fulfill));
    assert(preopen_batch_eligible(&boston));
    assert(preopen_batch_eligible(&orz));
    assert(preopen_batch_eligible(&iron));
    assert(preopen_batch_eligible(&room));
    assert(!preopen_batch_eligible(&maze));
    assert(!preopen_batch_eligible(&unknown));
    assert(!preopen_batch_eligible(nullptr));
}

}  // namespace

int main() {
    test_default_off_gate_contract();
    test_batch_limit_rotates_and_reaches_assignment_chains();
    test_expired_deadline_is_atomic_noop();
    test_parallel_workers_build_cost_rows_and_assignment_chains();
    test_reference_clone_hungarian_is_deadline_bounded();
    test_full_clone_depth_scales_beyond_the_old_cap();
    test_parallel_exact_tables_are_reused_across_windows();
    test_map_eligibility();
    return 0;
}
