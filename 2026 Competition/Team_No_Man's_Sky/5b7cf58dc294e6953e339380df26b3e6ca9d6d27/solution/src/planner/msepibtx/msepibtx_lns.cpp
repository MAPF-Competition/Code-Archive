#include <planner/msepibtx/msepibtx_lns.hpp>

#include <environment/info.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <chrono>


namespace straple {

bool MSEPIBTX_LNS::consider() {
    return old_score - 1e-6 <= cur_score;
}

MSEPIBTX_LNS::RetType MSEPIBTX_LNS::try_build(uint32_t r, uint32_t step, uint32_t &counter) {
    if (counter % 4 == 0 && get_now() >= step_end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desired_op[r][step];
    for (const uint32_t desired: robot_desires[r]) {
        desired_op[r][step] = desired;
        const uint32_t to_r = get_used(r, step);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r, step);
            if (consider()) {
                return RetType::ACCEPTED;
            } else {
                remove_path(r, step);
                desired_op[r][step] = old_desired;
                return RetType::REJECTED;
            }
        } else if (to_r != static_cast<uint32_t>(-2)) {
            ASSERT(to_r < robots.size(), 460, "MSEPIBTX_LNS: invalid to_r");

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit)) {
                continue;
            }

            remove_path(to_r, step);
            add_path(r, step);

            const RetType res = try_build(to_r, step, ++counter);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r, step);
                add_path(to_r, step);
                desired_op[r][step] = old_desired;
                return res;
            }

            remove_path(r, step);
            add_path(to_r, step);
        }
    }

    desired_op[r][step] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void MSEPIBTX_LNS::try_build(uint32_t r, uint32_t step) {
    // Завершившие задачу агенты "выключены": активного окна нет, попытка
    // remove_path упадёт в ASSERT. Пропускаем без изменений score.
    if (is_task_finished_at_step(r, step)) {
        return;
    }
    if (agent_active_step[r] != static_cast<int64_t>(step)) {
        // Off-graph / out-of-sync — также не трогаем.
        return;
    }
    old_score = cur_score;
    remove_path(r, step);
    uint32_t counter = 0;
    if (try_build(r, step, counter) != RetType::ACCEPTED) {
        add_path(r, step);
    }
}

void MSEPIBTX_LNS::on_step_after_build(uint32_t step) {
    ASSERT(step < min_plan_steps, 462, "MSEPIBTX_LNS: invalid step in hook");

    const TimePoint now = get_now();
    if (now >= end_time) {
        return;
    }

    const uint32_t remaining_steps = min_plan_steps - step;
    const auto remaining_budget = end_time - now;
    step_end_time = now + remaining_budget / remaining_steps;
    if (step_end_time > end_time) {
        step_end_time = end_time;
    }

    while (get_now() < step_end_time) {
        std::shuffle(order.begin(), order.end(), rnd.generator);

        visited_counter++;
        for (uint32_t r = 0; r < robots.size(); r++) {
            visited[r] = 0;
            curr_visited[r] = 0;
        }

        bool any_progress = false;
        for (const uint32_t r: order) {
            if (get_now() >= step_end_time) {
                break;
            }
            if (visited[r] != visited_counter) {
                const double score_before = cur_score;
                try_build(r, step);
                lns_step++;
                any_progress = true;
                plan_stats_.lns_iters_total++;
                if (cur_score > score_before + 1e-9) {
                    plan_stats_.lns_iters_accepted++;
                }
            }
        }

        if (!any_progress) {
            break;
        }
    }
}

MSEPIBTX_LNS::MSEPIBTX_LNS(Robots &new_robots, TimePoint end_time_arg,
                           const std::vector<uint32_t> &operations,
                           uint32_t min_plan_steps_arg)
    : MSEPIBTX(new_robots, end_time_arg, operations, min_plan_steps_arg) {
    plan_stats_planner_name_ = "MSEPIBTX_LNS";
    plan_stats_.planner_name = plan_stats_planner_name_;
}

void MSEPIBTX_LNS::solve(uint64_t seed) {
    rnd = Randomizer(seed);
    MSEPIBTX::solve();
}

void MSEPIBTX_LNS::run_lns_phase(uint32_t step) {
    on_step_after_build(step);
}

void MSEPIBTX_LNS::set_seed_for_lns(uint64_t seed) {
    rnd = Randomizer(seed);
}

void MSEPIBTX_LNS::clone_state_from_lns(const MSEPIBTX_LNS &other) {
    MSEPIBTX::clone_state_from(other);
    lns_step = other.lns_step;
    old_score = other.old_score;
    step_end_time = other.step_end_time;
    // rnd НЕ копируется — diversity потоков должна сохраняться, иначе
    // следующая LNS-фаза даст тот же shuffle во всех потоках.
}

} // namespace straple
