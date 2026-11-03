#include <planner/msepibtx/msepibtx_tick_lns.hpp>

#include <environment/info.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <chrono>


namespace straple {

bool MSEPIBTX_TICK_LNS::consider() {
    return old_score - 1e-6 <= cur_score;
}

MSEPIBTX_TICK_LNS::RetType MSEPIBTX_TICK_LNS::try_build(uint32_t r, uint32_t step,
                                                       uint32_t &counter) {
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
            ASSERT(to_r < robots.size(), 660, "MSEPIBTX_TICK_LNS: invalid to_r");

            // skipped_init_ guard (как в build_impl).
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter &&
                 visited_num[to_r] >= get_config().planner.epibt.revisit)) {
                continue;
            }

            // FIX: inheritance корректно только если у to_r окно владеет step
            // (selective head-snip / conflict-skip могли перевести в другой
            // step или -1).
            if (agent_active_step[to_r] != static_cast<int64_t>(step)) {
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

void MSEPIBTX_TICK_LNS::try_build(uint32_t r, uint32_t step) {
    if (is_task_finished_at_step(r, step)) {
        return;
    }
    if (skipped_init_[r]) {
        return;
    }
    if (agent_active_step[r] != static_cast<int64_t>(step)) {
        return;
    }
    old_score = cur_score;
    remove_path(r, step);
    uint32_t counter = 0;
    if (try_build(r, step, counter) != RetType::ACCEPTED) {
        add_path(r, step);
    }
}

void MSEPIBTX_TICK_LNS::on_step_after_build(uint32_t step) {
    ASSERT(step < min_plan_steps, 662, "MSEPIBTX_TICK_LNS: invalid step in hook");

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

MSEPIBTX_TICK_LNS::MSEPIBTX_TICK_LNS(Robots &new_robots, TimePoint end_time_arg,
                                     const std::vector<uint32_t> &operations,
                                     uint32_t min_plan_steps_arg)
    : MSEPIBTX_TICK(new_robots, end_time_arg, operations, min_plan_steps_arg) {
    plan_stats_.planner_name = "MSEPIBTX_TICK_LNS";
}

void MSEPIBTX_TICK_LNS::solve(uint64_t seed) {
    rnd = Randomizer(seed);
    MSEPIBTX_TICK::solve();
}

void MSEPIBTX_TICK_LNS::run_lns_phase(uint32_t step) {
    on_step_after_build(step);
}

void MSEPIBTX_TICK_LNS::set_seed_for_lns(uint64_t seed) {
    rnd = Randomizer(seed);
}

} // namespace straple
