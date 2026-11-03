#include <Planner/eplanner.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Environment/environment.hpp>
#include <Planner/PIBT/pibts.hpp>
#include <settings.hpp>

#include <algorithm>
#include <thread>

EPlanner::EPlanner(SharedEnvironment *env) : env(env) {}

EPlanner::EPlanner() {
    env = new SharedEnvironment();
}

std::vector<std::vector<Action>> EPlanner::plan(TimePoint end_time, uint32_t num_steps) {
    ETimer timer;

    if (num_steps < 1) {
        num_steps = 1;
    }
    if (num_steps > DEPTH) {
        num_steps = DEPTH;
    }

    std::vector<std::vector<Action>> plan(env->num_of_agents, std::vector<Action>(num_steps, Action::W));

#ifdef ENABLE_PIBTS
    {
        // (score, multi-step actions)
        using ItemType = std::tuple<double, std::vector<std::vector<Action>>>;

        const uint32_t THR = THREADS;
        std::vector<std::vector<ItemType>> results_pack(THR);

        PIBTS main_pibt_solver(get_robots_handler().get_robots(), end_time);

        auto do_work = [&](uint32_t thr, uint64_t seed) {
            PIBTS pibt = main_pibt_solver;
            pibt.solve(seed);
            results_pack[thr].emplace_back(pibt.get_score(), pibt.get_multi_actions(num_steps));
        };

        static Randomizer rnd;
        std::vector<std::thread> threads(THR);
        for (uint32_t thr = 0; thr < THR; thr++) {
            threads[thr] = std::thread(do_work, thr, rnd.get());
        }
        for (uint32_t thr = 0; thr < THR; thr++) {
            threads[thr].join();
        }

        double best_score = -1e300;
        for (uint32_t thr = 0; thr < THR; thr++) {
            for (auto &[score, actions]: results_pack[thr]) {
                if (best_score < score) {
                    best_score = score;
                    plan = std::move(actions);
                }
            }
        }

        PRINT(Printer() << "Planner: " << timer << ", best: " << best_score << '\n';);
    }
#endif

    return plan;
}
