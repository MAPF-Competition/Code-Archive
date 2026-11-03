#include <planner/epibtx_tick/epibtx_tick_lns.hpp>

#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>
#include <string>


namespace straple {

EPIBTX_TICK_LNS::EPIBTX_TICK_LNS(Robots &robots, TimePoint end_time,
                                 const std::vector<uint32_t> &operations,
                                 uint32_t wait_cap)
    : EPIBTX_TICK(robots, end_time, operations, wait_cap) {
}

EPIBTX_TICK_LNS::EPIBTX_TICK_LNS(Robots &robots, TimePoint end_time,
                                 const std::vector<uint32_t> &operations,
                                 const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                                 const std::vector<std::vector<uint32_t>> &shared_robot_desires)
    : EPIBTX_TICK(robots, end_time, operations, shared_smart_dist_dp, shared_robot_desires) {
}

bool EPIBTX_TICK_LNS::consider() const {
    return old_score - 1e-6 <= cur_score;
}

EPIBTX_TICK_LNS::RetType EPIBTX_TICK_LNS::try_build(uint32_t r, uint32_t &counter) {
    if (counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desires[r];
    for (const uint32_t desired : robot_desires[r]) {
        desires[r] = desired;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r);
            if (consider()) {
                return RetType::ACCEPTED;
            } else {
                remove_path(r);
                desires[r] = old_desired;
                return RetType::REJECTED;
            }
        } else if (to_r != static_cast<uint32_t>(-2)) {
            ASSERT(to_r < robots.size(), 440, "EPIBTX_TICK_LNS::try_build: invalid to_r");

            // Skipped agents имеют partial reservation (force-or-skip) — часть
            // slots может принадлежать другому. remove_path(to_r) упал бы на
            // ASSERT владения. Та же защита, что в build_impl / EPIBTX_LNS.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter &&
                 visited_num[to_r] >= get_config().planner.epibt.revisit)) {
                continue;
            }

            remove_path(to_r);
            add_path(r);

            const RetType res = try_build(to_r, ++counter);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                desires[r] = old_desired;
                return res;
            }

            remove_path(r);
            add_path(to_r);
        }
        // to_r == -2: op заблокирован >=2 агентами — пропускаем (как baseline LNS).
    }

    desires[r] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void EPIBTX_TICK_LNS::try_build(uint32_t r) {
    old_score = cur_score;
    remove_path(r);
    uint32_t counter = 0;
    if (try_build(r, counter) != RetType::ACCEPTED) {
        add_path(r);
    }
}

void EPIBTX_TICK_LNS::solve(uint64_t seed) {
    rnd = Randomizer(seed);

    // Initial build (как EPIBTX_TICK::solve, но без deadlock-override — его
    // считаем в конце на финальных desires после LNS-свипов).
    run_build_pass();

    lns_sweeps_ = 0;
    lns_step = 0;

    auto call_sweep = [&]() {
        visited_counter++;
        for (const uint32_t r : order) {
            if (get_now() >= end_time) {
                break;
            }
            if (r < skipped_init_.size() && skipped_init_[r]) {
                continue;
            }
            if (visited[r] != visited_counter) {
                try_build(r);
            }
        }
    };

    while (get_now() < end_time) {
        std::shuffle(order.begin(), order.end(), rnd.generator);
        call_sweep();
        lns_sweeps_++;
        lns_step++;
    }

    apply_deadlock_force_rotate();
}

} // namespace straple
