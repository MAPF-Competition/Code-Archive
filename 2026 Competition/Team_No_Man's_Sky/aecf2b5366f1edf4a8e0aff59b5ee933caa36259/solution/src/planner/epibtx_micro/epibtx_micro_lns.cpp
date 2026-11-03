#include <planner/epibtx_micro/epibtx_micro_lns.hpp>

#include <utils/assert.hpp>
#include <utils/config.hpp>

#include <algorithm>


namespace straple {

bool EPIBTX_MICRO_LNS::consider() {
    return old_score - 1e-6 <= cur_score;
}

EPIBTX_MICRO_LNS::RetType EPIBTX_MICRO_LNS::try_build(uint32_t r, uint32_t &counter) {
    if (counter % 4 == 0 && planner_deadline_reached(end_time)) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desires[r];
    for (const uint32_t desired: robot_desires[r]) {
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
            ASSERT(to_r < robots.size(), 351, "EPIBTX_MICRO_LNS: invalid to_r");

            // Skipped agents имеют partial reservation (vertex+edges, без
            // полного path). remove_path для них упадёт. Просто пропускаем.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit)) {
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
    }

    desires[r] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void EPIBTX_MICRO_LNS::try_build(uint32_t r) {
    // Пропускаем агентов в skipped_init_ — у них нет full path в used_pos/edge,
    // remove_path упадёт на ASSERT 321 ("removing pos not owned by r").
    if (r < skipped_init_.size() && skipped_init_[r]) {
        return;
    }
    old_score = cur_score;
    remove_path(r);
    uint32_t counter = 0;
    if (try_build(r, counter) != RetType::ACCEPTED) {
        add_path(r);
    }
}

EPIBTX_MICRO_LNS::EPIBTX_MICRO_LNS(World &robots, TimePoint end_time,
                                   const std::vector<uint32_t> &operations)
    : EPIBTX_MICRO(robots, end_time, operations) {
}

EPIBTX_MICRO_LNS::EPIBTX_MICRO_LNS(World &robots, TimePoint end_time,
                                   const std::vector<uint32_t> &operations,
                                   const std::vector<uint32_t> &inherited_desires,
                                   const std::vector<int> &prev_loc,
                                   const std::vector<int> &prev_ori)
    : EPIBTX_MICRO(robots, end_time, operations, inherited_desires, prev_loc, prev_ori) {
}

EPIBTX_MICRO_LNS::EPIBTX_MICRO_LNS(World &robots, TimePoint end_time,
                                   const std::vector<uint32_t> &operations,
                                   const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                                   const std::vector<std::vector<uint32_t>> &shared_robot_desires)
    : EPIBTX_MICRO(robots, end_time, operations,
                   shared_smart_dist_dp, shared_robot_desires) {
}

void EPIBTX_MICRO_LNS::solve(uint64_t seed) {
    rnd = Randomizer(seed);
    EPIBTX::solve();

    auto call_epibtx = [&]() {
        visited_counter++;
        for (const uint32_t r: order) {
            if (planner_deadline_reached(end_time)) {
                break;
            }
            // skipped_init_ check — try_build() сам проверяет, но дешевле
            // пропустить здесь.
            if (r < skipped_init_.size() && skipped_init_[r]) {
                continue;
            }
            if (visited[r] != visited_counter) {
                try_build(r);
            }
        }
    };

    while (!planner_deadline_reached(end_time)) {
        std::shuffle(order.begin(), order.end(), rnd.generator);
        call_epibtx();
    }
}

void EPIBTX_MICRO_LNS::parallel_solve(uint64_t seed) {
    rnd = Randomizer(seed);
    while (!planner_deadline_reached(end_time) && lns_step < robots.size() * 10) {
        const uint32_t r = rnd.get(0, robots.size() - 1);
        try_build(r);// сам skip'ает skipped_init_
        lns_step++;
    }
}

uint32_t EPIBTX_MICRO_LNS::get_lns_steps() const {
    return lns_step;
}

} // namespace straple
