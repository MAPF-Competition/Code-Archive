#include <Planner/eplanner.hpp>

#include <Objects/Environment/environment.hpp>
#include <Planner/PIBT/pibts.hpp>
#include <settings.hpp>

#include <algorithm>
#include <thread>
#include <tuple>
#include <vector>

EPlanner::EPlanner(SharedEnvironment *env) : env(env) {
}

EPlanner::EPlanner() {
    env = new SharedEnvironment();
}

std::pair<std::vector<Action>, std::vector<uint32_t>> EPlanner::plan(TimePoint end_time) {
    std::vector<Action> best_actions(env->num_of_agents, Action::W);
    std::vector<uint32_t> best_desires(env->num_of_agents, 0U);

    using Result = std::tuple<double, std::vector<Action>, uint64_t, std::vector<uint32_t>, std::vector<int64_t>, uint32_t>;
    const uint32_t thread_count = get_worker_threads();
    std::vector<std::vector<Result>> results_pack(thread_count);

    PIBTS base_solver(get_robots_handler().get_robots(), end_time);

    auto do_work = [&](uint32_t thr, uint64_t seed) {
        ETimer timer;
        PIBTS solver = base_solver;
        solver.solve(seed);
        results_pack[thr].emplace_back(
            solver.get_score(),
            solver.get_actions(),
            timer.get_ms(),
            solver.get_desires(),
            solver.get_changes(),
            solver.step);
    };

    static Randomizer rnd;
    std::vector<std::thread> threads(thread_count);
    for (uint32_t thr = 0; thr < thread_count; thr++) {
        threads[thr] = std::thread(do_work, thr, rnd.get());
    }
    for (uint32_t thr = 0; thr < thread_count; thr++) {
        threads[thr].join();
    }

    std::vector<Result> results;
    for (auto &pack : results_pack) {
        for (auto &item : pack) {
            results.emplace_back(std::move(item));
        }
    }

    std::sort(results.begin(), results.end(), [](const Result &lhs, const Result &rhs) {
        return std::get<0>(lhs) > std::get<0>(rhs);
    });

    if (!results.empty()) {
        best_actions = std::get<1>(results.front());
        best_desires = std::get<3>(results.front());
    }

    return {best_actions, best_desires};
}
