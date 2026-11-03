#include <Planner/epibt_lns.hpp>

#include <Objects/Basic/assert.hpp>
#include <Objects/Environment/info.hpp>
#include <Tools/tools.hpp>

#include <algorithm>
#include <thread>

bool EPIBT_LNS::consider() {
    return old_score - 1e-6 <= cur_score
#ifdef ENABLE_LNS_ANNEALING
           || rnd.get_d() < std::exp(-((old_score - cur_score) / old_score) / temp)
#endif
            ;
}

EPIBT_LNS::RetType EPIBT_LNS::try_build(uint32_t r, uint32_t &counter) {
    if (counter % 4 == 0 && get_now() >= end_time) {
        return RetType::REJECTED;
    }

    visited[r] = visited_counter;
    uint32_t old_desired = desires[r];

    for (uint32_t desired: robot_desires[r]) {
        desires[r] = desired;
        uint32_t to_r = get_used(r);
        if (to_r == -1) {
            add_path(r);
            if (consider()) {
                return RetType::ACCEPTED;
            } else {
                remove_path(r);
                desires[r] = old_desired;
                return RetType::REJECTED;
            }
        } else if (to_r != -2) {
            ASSERT(0 <= to_r && to_r < robots.size(), "invalid to_r");
            blocker_hits[to_r]++;
            const uint32_t old_to_desired = desires[to_r];
            const bool must_push =
                visited[to_r] == visited_counter || counter > 3'000;
            const bool prefer_push = blocker_hits[to_r] >= 2;

            remove_path(to_r);
            add_path(r);

            if (must_push || prefer_push) {
                if (try_push_aside(to_r, old_to_desired)) {
                    if (consider()) {
                        blocker_hits[to_r] = 0;
                        return RetType::ACCEPTED;
                    }

                    remove_path(to_r);
                    desires[to_r] = old_to_desired;
                }

                if (must_push) {
                    remove_path(r);
                    desires[r] = old_desired;
                    desires[to_r] = old_to_desired;
                    add_path(to_r);
                    continue;
                }
            }

            if (rnd.get_d() < 0.3) {
                remove_path(r);
                desires[r] = old_desired;
                desires[to_r] = old_to_desired;
                add_path(to_r);
                continue;
            }

            RetType res = try_build(to_r, ++counter);
            if (res == RetType::ACCEPTED) {
                blocker_hits[to_r] = 0;
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                desires[r] = old_desired;
                return res;
            }

            if (try_push_aside(to_r, old_to_desired)) {
                if (consider()) {
                    return RetType::ACCEPTED;
                }

                remove_path(to_r);
                desires[to_r] = old_to_desired;
                add_path(to_r);
            }

            remove_path(r);
            desires[to_r] = old_to_desired;
            add_path(to_r);
        }
    }

    desires[r] = old_desired;
    visited[r] = 0;
    return RetType::FAILED;
}

void EPIBT_LNS::try_build(uint32_t r) {
    ++visited_counter;
    old_score = cur_score;
    remove_path(r);
    uint32_t counter = 0;
    if (try_build(r, counter) != RetType::ACCEPTED) {
        add_path(r);
    }
}

EPIBT_LNS::EPIBT_LNS(const std::vector<Robot> &robots, TimePoint end_time)
    : EPIBT(robots, end_time) {
}

void EPIBT_LNS::solve(uint64_t seed) {
    EPIBT::solve();

    rnd = Randomizer(seed);
    temp = 0.001;
    while (get_now() < end_time) {
        uint32_t r = rnd.get(0, robots.size() - 1);
        try_build(r);
        temp *= 0.999;
        lns_step++;
    }
}

EPIBT_LNS::ParallelPlannerSnapshot EPIBT_LNS::capture_snapshot() {
    ParallelPlannerSnapshot snapshot;
    snapshot.cur_score = cur_score;
    snapshot.epibt_step = epibt_step;
    snapshot.available_operation_depth = available_operation_depth;
    snapshot.visited_counter = visited_counter;
    snapshot.old_score = old_score;
    snapshot.temp = temp;
    snapshot.lns_step = lns_step;
    snapshot.desires = std::move(desires);
    snapshot.visited = std::move(visited);
    snapshot.order = std::move(order);
    snapshot.robot_power = std::move(robot_power);
    snapshot.smart_dist_dp = std::move(smart_dist_dp);
    snapshot.robot_desires = std::move(robot_desires);
    snapshot.used_edge = std::move(used_edge);
    snapshot.used_pos = std::move(used_pos);
    return snapshot;
}

void EPIBT_LNS::restore_snapshot(const ParallelPlannerSnapshot &snapshot) {
    cur_score = snapshot.cur_score;
    epibt_step = snapshot.epibt_step;
    available_operation_depth = snapshot.available_operation_depth;
    visited_counter = snapshot.visited_counter;
    old_score = snapshot.old_score;
    temp = snapshot.temp;
    lns_step = snapshot.lns_step;
    desires = snapshot.desires;
    visited = snapshot.visited;
    order = snapshot.order;
    robot_power = snapshot.robot_power;
    smart_dist_dp = snapshot.smart_dist_dp;
    robot_desires = snapshot.robot_desires;
    used_edge = snapshot.used_edge;
    used_pos = snapshot.used_pos;
}

void EPIBT_LNS::parallel_solve(uint64_t seed, bool include_serial_candidate) {
    const uint32_t hardware_threads = std::thread::hardware_concurrency();
    const uint32_t workers_num = std::max<uint32_t>(
        1,
        std::min<uint32_t>(THREADS, hardware_threads == 0 ? THREADS : hardware_threads));

    if (workers_num == 1) {
        solve(seed);
        return;
    }

    const uint32_t snapshot_count = workers_num + (include_serial_candidate ? 1 : 0);
    std::vector<ParallelPlannerSnapshot> snapshots(snapshot_count);
    uint32_t worker_offset = 0;

    if (include_serial_candidate) {
        EPIBT_LNS serial_worker(robots, end_time);
        serial_worker.solve(seed);
        snapshots[0] = serial_worker.capture_snapshot();
        worker_offset = 1;
    }

    launch_threads(workers_num, [&](uint32_t thr) {
        EPIBT_LNS worker(robots, end_time);
        worker.solve(seed + 0x9e3779b97f4a7c15ULL * thr);
        snapshots[thr + worker_offset] = worker.capture_snapshot();
    });

    uint32_t best = 0;
    for (uint32_t i = 1; i < snapshots.size(); i++) {
        if (snapshots[best].cur_score < snapshots[i].cur_score) {
            best = i;
        }
    }

    restore_snapshot(snapshots[best]);
}

uint32_t EPIBT_LNS::get_lns_steps() const {
    return lns_step;
}
