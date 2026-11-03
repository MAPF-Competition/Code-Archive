#include <scheduler/hungarian/hungarian_greedy_scheduler.hpp>

#include <environment/heuristic_matrix.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <vector>


namespace straple {
namespace {

// Sentinel cost для dummy-роботов / dummy-задач при квадратизации матрицы.
constexpr int64_t kDummyCost = static_cast<int64_t>(1) << 40;  // ~1e12

} // namespace


uint32_t HungarianGreedyScheduler::get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) {
        return kUnreachablePenalty;
    }
    const uint32_t source = robots[r].node;
    const uint64_t dist_to_target = get_hm().get(source, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}

void HungarianGreedyScheduler::on_update_begin(uint32_t /*timestep*/) {
    const auto &cfg = get_config().scheduler.hungarian_greedy;
    source_weight   = std::max<uint32_t>(1, cfg.source_weight);
    threshold       = std::max<uint32_t>(1, cfg.threshold);
    stability_bonus = cfg.stability_bonus;

    // Снимок предыдущих desire'ов: robots[r].task_id здесь = задача с прошлого тика
    // (до того как базовый update сбросит agent_assigned у переназначаемых задач).
    prev_task.assign(robots.size(), kNoTask);
    for (uint32_t r = 0; r < robots.size(); r++) {
        prev_task[r] = robots[r].task_id;
    }
}

// Rectangular Hungarian (Jonker–Volgenant), rows = workers (n), cols = jobs (m), n ≤ m.
// Стандартный O(n²·m) с potentials u/v и shortest-augmenting-path.
std::vector<uint32_t> HungarianGreedyScheduler::hungarian_min_sum(
        const std::vector<int64_t> &cost,
        uint32_t n,
        uint32_t m) {
    ASSERT(n <= m, 420, "hungarian: n > m not supported (caller should transpose)");
    ASSERT(cost.size() == static_cast<size_t>(n) * m, 421, "hungarian: cost size mismatch");
    constexpr int64_t kInf = std::numeric_limits<int64_t>::max() / 4;

    std::vector<int64_t> u(n + 1, 0);
    std::vector<int64_t> v(m + 1, 0);
    std::vector<int32_t> p(m + 1, 0);
    std::vector<int32_t> way(m + 1, 0);

    for (uint32_t i = 1; i <= n; i++) {
        p[0] = static_cast<int32_t>(i);
        int32_t j0 = 0;
        std::vector<int64_t> minv(m + 1, kInf);
        std::vector<char> used(m + 1, false);
        do {
            used[j0] = true;
            const uint32_t i0 = static_cast<uint32_t>(p[j0]);
            int64_t delta = kInf;
            int32_t j1 = -1;
            for (uint32_t j = 1; j <= m; j++) {
                if (used[j]) {
                    continue;
                }
                const int64_t cur = cost[static_cast<size_t>(i0 - 1) * m + (j - 1)] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j]  = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1    = static_cast<int32_t>(j);
                }
            }
            ASSERT(j1 != -1, 422, "hungarian: no augmenting path (matrix infeasible)");
            for (uint32_t j = 0; j <= m; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j]    -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            const int32_t j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    std::vector<uint32_t> assign(n, kNoTask);
    for (uint32_t j = 1; j <= m; j++) {
        const int32_t i = p[j];
        if (i > 0 && i <= static_cast<int32_t>(n)) {
            assign[i - 1] = j - 1;
        }
    }
    return assign;
}

void HungarianGreedyScheduler::solve_hungarian(TimePoint end_time) {
    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    const uint32_t m = static_cast<uint32_t>(free_tasks.size());
    if (n == 0 || m == 0) {
        return;
    }

    // Cost-матрица n × max(n, m): если m < n — dummy задачи (cost = kDummyCost).
    const uint32_t cols = std::max(n, m);
    std::vector<int64_t> cost(static_cast<size_t>(n) * cols, kDummyCost);

    std::vector<uint32_t> task_id_to_idx;
    if (stability_bonus > 0) {
        task_id_to_idx.assign(task_to_robot.size(), std::numeric_limits<uint32_t>::max());
        for (uint32_t j = 0; j < m; j++) {
            task_id_to_idx[free_tasks[j]] = j;
        }
    }

    for (uint32_t i = 0; i < n; i++) {
        const uint32_t r = free_robots[i];
        for (uint32_t j = 0; j < m; j++) {
            const uint32_t t = free_tasks[j];
            const uint32_t d = get_dist(r, t);
            cost[static_cast<size_t>(i) * cols + j] = static_cast<int64_t>(d);
        }
        // Bonus за сохранение предыдущего assignment'а: cost(r, prev_task[r]) -= bonus.
        if (stability_bonus > 0 && r < prev_task.size()) {
            const uint32_t prev = prev_task[r];
            if (prev != kNoTask && prev < task_id_to_idx.size()) {
                const uint32_t j = task_id_to_idx[prev];
                if (j != std::numeric_limits<uint32_t>::max()) {
                    int64_t &cell = cost[static_cast<size_t>(i) * cols + j];
                    cell -= static_cast<int64_t>(stability_bonus);
                    if (cell < 0) {
                        cell = 0;
                    }
                }
            }
        }
    }

    if (get_now() >= end_time) {
        return;
    }

    std::vector<uint32_t> assign = hungarian_min_sum(cost, n, cols);

    for (uint32_t i = 0; i < n; i++) {
        const uint32_t r = free_robots[i];
        const uint32_t a = assign[i];
        if (a == kNoTask || a >= m) {
            continue;
        }
        const uint32_t t = free_tasks[a];
        if (!task_pool.contains(t)) {
            continue;
        }
        if (task_pool.at(t).agent_assigned != kNoRobot) {
            continue;
        }
        if (task_to_robot[t] != kNoRobot) {
            continue;
        }
        add(r, t);
        stats_.assigned++;
    }
}

void HungarianGreedyScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.solve_budget_remaining_us = remaining;
    }
    for (uint32_t r : free_robots) {
        remove(r);
    }

    // Mode: free_robots.size() < threshold → Hungarian, иначе greedy heap (база).
    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    if (n > 0 && n < threshold) {
        solve_hungarian(end_time);
    } else {
        solve_greedy_heap(end_time);
    }

    validate();
    fallback_fill();

    stats_.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}

} // namespace straple
