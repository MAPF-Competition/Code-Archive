#include <scheduler/greedy/multi_task_greedy_scheduler.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/time.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <tuple>
#include <utility>
#include <vector>


namespace straple {

uint32_t MultiTaskGreedyScheduler::get_dist(uint32_t r, uint32_t t) const {
    // dp[r] меряется от tail_node[r] (позиция после текущей очереди робота r).
    return get_dist_from_node(tail_node[r], t);
}

uint32_t MultiTaskGreedyScheduler::get_dist_from_node(uint32_t source_node, uint32_t t) const {
    if (t == kNoTask) {
        return kUnreachablePenalty;
    }
    const uint64_t source_weight = get_config().scheduler.multi_greedy.source_weight;
    const uint64_t dist_to_target = get_hm().get(source_node, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}

void MultiTaskGreedyScheduler::add(uint32_t r, uint32_t t) {
    ASSERT(r < desires_queue.size(), 205, "invalid r");
    ASSERT(t < task_to_robot.size(), 206, "invalid t");
    ASSERT(task_to_robot[t] == kNoRobot, 208, "task already assigned");

    cur_score += get_dist_from_node(tail_node[r], t);
    desires_queue[r].push_back(t);
    task_to_robot[t] = r;
    tail_node[r] = task_end_node[t];
}

void MultiTaskGreedyScheduler::validate() {
#ifdef LORR_ENABLE_ASSERT
    std::vector<char> seen(task_to_robot.size(), 0);
    for (uint32_t r = 0; r < desires_queue.size(); r++) {
        for (uint32_t t : desires_queue[r]) {
            ASSERT(t < seen.size(), 209, "task id out of range");
            ASSERT(!seen[t], 210, "task assigned to two queues");
            seen[t] = 1;
            ASSERT(task_to_robot[t] == r, 211, "task_to_robot inconsistent with desires_queue");
        }
    }
#endif
}

void MultiTaskGreedyScheduler::rebuild_task_caches(uint32_t t) {
    if (task_metric.size() <= t) {
        task_metric.resize(t + 1, std::numeric_limits<uint32_t>::max());
        task_target.resize(t + 1, 0);
        task_end_node.resize(t + 1, 0);
    }
    const auto &task = task_pool.at(t);
    ASSERT(!task.targets.empty(), 216, "task with empty targets");
    task_target[t] = task.targets[0];

    uint64_t d = 0;
    for (size_t i = 0; i + 1 < task.targets.size(); i++) {
        const Position pos(task.targets[i], 0);
        d += get_hm().get(get_graph().get_node(pos), task.targets[i + 1]);
    }
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    task_metric[t] = static_cast<uint32_t>(std::min(d, kMax));

    const Position last_pos(task.targets.back(), 0);
    task_end_node[t] = get_graph().get_node(last_pos);
}

TimePoint MultiTaskGreedyScheduler::rebuild_deadline_for(TimePoint end_time) const {
    // qd==1 → capped oldest-first (persist); qd>1 → полный rebuild (solve пересобирает
    // dp по раундам от tail_node, персист round-0 строки некорректен).
    if (queue_depth == 1) {
        return dp_rebuild_deadline(end_time, get_config().scheduler.persist_dp_rebuild_budget_ms);
    }
    return end_time;
}

void MultiTaskGreedyScheduler::update(uint32_t timestep) {
    Timer timer_update;
    stats_ = {};
    stats_.timestep = timestep;
    stats_.total_robots = robots.size();
    stats_.total_tasks = task_pool.size();

    this->timestep = timestep;
    queue_depth = std::max<uint32_t>(1, get_config().scheduler.multi_greedy.queue_depth);

    desires_queue.assign(robots.size(), {});
    tail_node.assign(robots.size(), 0);
    timestep_updated.resize(robots.size());
    dp.resize(robots.size());

    free_robots.clear();
    free_tasks.clear();

    // (1) free_tasks — задачи, которые можно переназначать.
    for (auto &[t, task] : task_pool) {
        if (task.is_taken) {
            continue;
        }
        if (task.agent_assigned != kNoRobot) {
            robots[task.agent_assigned].task_id = kNoTask;
            robots[task.agent_assigned].target = 0;
            task.agent_assigned = kNoRobot;
        }
        free_tasks.push_back(t);
    }

    // (2) free_robots — без taken-задачи; taken → desires_queue[r] = [taken_task].
    std::vector<std::pair<uint32_t, uint32_t>> fixed_pairs;
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t t = robots[r].task_id;
        if (task_pool.contains(t) && task_pool.at(t).is_taken) {
            desires_queue[r].push_back(t);
            fixed_pairs.push_back({r, t});
            continue;
        }
        free_robots.push_back(r);
    }

    // (3) Кэши target / метрика / end_node (free + taken: taken нужен end_node для tail).
    for (uint32_t t : free_tasks) {
        rebuild_task_caches(t);
    }
    for (auto &[r, t] : fixed_pairs) {
        rebuild_task_caches(t);
    }

    // (4) task_to_robot: free → kNoRobot, taken → fixed.
    for (uint32_t t : free_tasks) {
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
        }
        task_to_robot[t] = kNoRobot;
    }
    for (auto &[r, t] : fixed_pairs) {
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
        }
        task_to_robot[t] = r;
    }

    // (5) tail_node: свободные — текущая позиция; taken — конец taken-задачи.
    for (uint32_t r : free_robots) {
        tail_node[r] = robots[r].node;
    }
    for (auto &[r, t] : fixed_pairs) {
        tail_node[r] = task_end_node[t];
    }

    cur_score = 0;
    validate();

    stats_.free_robots = free_robots.size();
    stats_.free_tasks = free_tasks.size();
    stats_.fixed_taken = static_cast<uint32_t>(fixed_pairs.size());
    stats_.update_ms = static_cast<double>(timer_update.get_ns()) / 1e6;
}

void MultiTaskGreedyScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.solve_budget_remaining_us = remaining;
    }

    auto task_still_free = [&](uint32_t task_id) -> bool {
        if (task_id >= task_to_robot.size()) {
            return false;
        }
        if (task_to_robot[task_id] != kNoRobot) {
            return false;
        }
        if (!task_pool.contains(task_id)) {
            return false;
        }
        if (task_pool.at(task_id).agent_assigned != kNoRobot) {
            return false;
        }
        return true;
    };

    for (uint32_t round = 0; round < queue_depth; round++) {
        if (get_now() >= end_time) {
            break;
        }

        std::vector<uint32_t> active;
        active.reserve(free_robots.size());
        for (uint32_t r : free_robots) {
            if (desires_queue[r].size() == round) {
                active.push_back(r);
            }
        }
        if (active.empty()) {
            break;
        }

        // round 0 — dp[r] уже посчитан базовым rebuild_dp (от robots[r].node). round>0 —
        // пересчитываем dp[r] активных от обновлённой tail_node[r] (через базовый
        // rebuild_dp_row, который меряет от tail_node[r] по нашему get_dist).
        if (round > 0) {
            std::atomic<size_t> next_index{0};
            launch_threads(threads_, [&](uint32_t) {
                while (true) {
                    if (get_now() >= end_time) {
                        return;
                    }
                    const size_t i = next_index.fetch_add(1, std::memory_order_relaxed);
                    if (i >= active.size()) {
                        return;
                    }
                    rebuild_dp_row(active[i]);
                }
            });
            if (get_now() >= end_time) {
                break;
            }
        }

        using HeapEntry = std::tuple<uint32_t, uint32_t, uint32_t>;
        std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> heap;
        for (uint32_t r : active) {
            if (!dp[r].empty()) {
                heap.push({dp[r][0].first, r, 0u});
                stats_.solve_heap_pushed++;
            }
        }

        std::vector<char> assigned_in_round(robots.size(), 0);

        while (!heap.empty() && get_now() < end_time) {
            auto [dist, r, idx] = heap.top();
            heap.pop();
            stats_.solve_heap_popped++;

            if (assigned_in_round[r]) {
                continue;
            }

            const uint32_t task_id = dp[r][idx].second;
            ASSERT(dist == dp[r][idx].first, 212, "heap dist mismatch");

            if (!task_still_free(task_id)) {
                stats_.solve_task_skipped++;
                if (idx + 1 < dp[r].size()) {
                    heap.push({dp[r][idx + 1].first, r, idx + 1});
                }
                continue;
            }

            add(r, task_id);
            assigned_in_round[r] = 1;
            stats_.assigned++;
        }

        validate();
    }

    // Fallback: робот без задачи → любая оставшаяся free_task.
    auto it = free_tasks.begin();
    for (uint32_t r : free_robots) {
        if (!desires_queue[r].empty()) {
            continue;
        }
        while (it != free_tasks.end() && task_to_robot[*it] != kNoRobot) {
            ++it;
        }
        if (it == free_tasks.end()) {
            break;
        }
        add(r, *it);
        stats_.fallback_assigned++;
    }

    stats_.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}

std::vector<uint32_t> MultiTaskGreedyScheduler::get_schedule() const {
    std::vector<uint32_t> head(desires_queue.size(), kNoTask);
    for (uint32_t r = 0; r < desires_queue.size(); r++) {
        if (!desires_queue[r].empty()) {
            head[r] = desires_queue[r][0];
        }
    }
    return head;
}

} // namespace straple
