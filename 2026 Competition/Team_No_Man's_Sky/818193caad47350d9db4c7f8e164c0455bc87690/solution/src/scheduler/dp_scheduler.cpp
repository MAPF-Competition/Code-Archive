#include <scheduler/dp_scheduler.hpp>

#include "SharedEnv.h"
#include <scheduler/scheduler.hpp>
#include <bridge/shared_env_bridge_internal.hpp>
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
#include <climits>
#include <cstdint>
#include <limits>
#include <queue>
#include <tuple>
#include <utility>
#include <vector>


namespace straple {

// ---------------------------------------------------------------------------
// Template-method pipeline
// ---------------------------------------------------------------------------

auto DpScheduler::get_impl(const Request &request) -> Result {
    // Сброс фазовых метрик на входе каждого get_impl: наследники (TOPK/LNS/LNS2)
    // переопределяют update() и могут не чистить базовый stats_, а фазы могут
    // рано выйти (rebuild_dp при n==0) → на persistent-инстансе last_phase_ms
    // иначе вернул бы rebuild_dp_time_ms прошлого прогона (инфлированный avg).
    stats_ = {};
    SharedEnvironment *env = request.env;
    const int time_limit_ms = request.time_limit_ms;
    bridge::detail::prepare_robots_and_task_pool(env, robots, task_pool);

    const TimePoint end_time = get_now() + std::chrono::milliseconds(std::max(1, time_limit_ms));
    before_solve(request, end_time);
    update(static_cast<uint32_t>(env->curr_timestep));
    rebuild_dp(end_time);
    solve(end_time);
    after_solve_log(request);
    return finalize_schedule(env);
}

auto DpScheduler::finalize_schedule(SharedEnvironment *env) -> Result {
    const std::vector<uint32_t> schedule = get_schedule();
    ASSERT(static_cast<int>(schedule.size()) == env->num_of_agents, 300,
           "DpScheduler schedule size mismatch");
    Result result;
    result.proposed_schedule.assign(static_cast<size_t>(env->num_of_agents), -1);
    for (int i = 0; i < env->num_of_agents; i++) {
        const uint32_t t = schedule[static_cast<uint32_t>(i)];
        result.proposed_schedule[static_cast<size_t>(i)] =
                (t == kNoTask) ? -1 : static_cast<int>(t);
    }
    return result;
}

// ---------------------------------------------------------------------------
// Dist / bookkeeping helpers
// ---------------------------------------------------------------------------

void DpScheduler::remove(uint32_t r) {
    ASSERT(r < desires.size(), 104, "invalid r");
    const uint32_t t = desires[r];
    if (t == kNoTask) {
        return;
    }
    cur_score -= get_dist(r, t);
    task_to_robot[t] = kNoRobot;
    desires[r] = kNoTask;
}

void DpScheduler::add(uint32_t r, uint32_t t) {
    ASSERT(r < desires.size(), 105, "invalid r");
    ASSERT(t < task_to_robot.size(), 106, "invalid t");
    ASSERT(desires[r] == kNoTask, 107, "already have task");
    ASSERT(task_to_robot[t] == kNoRobot, 108, "already have robot");
    cur_score += get_dist(r, t);
    task_to_robot[t] = r;
    desires[r] = t;
}

void DpScheduler::validate() {
#ifdef LORR_ENABLE_ASSERT
    std::vector<char> seen(task_to_robot.size(), 0);
    for (uint32_t r = 0; r < desires.size(); r++) {
        const uint32_t t = desires[r];
        if (t == kNoTask) {
            continue;
        }
        ASSERT(t < seen.size(), 109, "task id out of range");
        ASSERT(!seen[t], 110, "task assigned to two robots");
        seen[t] = 1;
        ASSERT(task_to_robot[t] == r, 111, "task_to_robot inconsistent with desires");
    }
#endif
}

// ---------------------------------------------------------------------------
// dp[r] rebuild: последовательный для одного робота, параллельный для всех
// ---------------------------------------------------------------------------

void DpScheduler::rebuild_dp_row_default(uint32_t r) {
    auto &row = dp[r];
    row.resize(free_tasks.size());
    for (size_t i = 0; i < free_tasks.size(); i++) {
        const uint32_t t = free_tasks[i];
        row[i] = {get_dist(r, t), t};
    }
    std::sort(row.begin(), row.end());
    timestep_updated[r] = timestep + 1;
}

TimePoint DpScheduler::rebuild_deadline_for(TimePoint end_time) const {
    return dp_rebuild_deadline(end_time, get_config().scheduler.persist_dp_rebuild_budget_ms);
}

void DpScheduler::rebuild_dp(TimePoint end_time) {
    Timer timer_rebuild;
    stats_.threads_cfg = get_config().threads;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.rdp_budget_remaining_us = remaining;
    }
    const TimePoint rebuild_deadline = rebuild_deadline_for(end_time);

    // Приоритет — роботы, у которых dp[r] устарел дольше всего (timestep_updated меньше).
    std::vector<uint32_t> order = free_robots;
    std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
        return timestep_updated[lhs] < timestep_updated[rhs];
    });

    const size_t n = order.size();
    if (n == 0) {
        return;
    }

    std::atomic<size_t> next_index{0};
    std::atomic<uint32_t> threads_entered{0};
    std::atomic<uint32_t> robots_processed{0};
    std::atomic<uint32_t> exit_deadline{0};
    std::atomic<uint32_t> exit_no_work{0};
    std::atomic<int64_t> first_lambda_remaining_us{INT64_MIN};

    launch_threads(threads_, [&](uint32_t /*thr_id*/) {
        const uint32_t entered_idx = threads_entered.fetch_add(1, std::memory_order_relaxed);
        if (entered_idx == 0) {
            const auto remaining_us = std::chrono::duration_cast<std::chrono::microseconds>(
                    end_time - get_now()).count();
            first_lambda_remaining_us.store(remaining_us, std::memory_order_relaxed);
        }
        while (true) {
            if (get_now() >= rebuild_deadline) {
                exit_deadline.fetch_add(1, std::memory_order_relaxed);
                return;
            }
            const size_t i = next_index.fetch_add(1, std::memory_order_relaxed);
            if (i >= n) {
                exit_no_work.fetch_add(1, std::memory_order_relaxed);
                return;
            }
            rebuild_dp_row(order[i]);
            robots_processed.fetch_add(1, std::memory_order_relaxed);
        }
    });

    stats_.rdp_threads_entered = threads_entered.load(std::memory_order_relaxed);
    stats_.rdp_robots_processed = robots_processed.load(std::memory_order_relaxed);
    stats_.rdp_exit_deadline = exit_deadline.load(std::memory_order_relaxed);
    stats_.rdp_exit_no_work = exit_no_work.load(std::memory_order_relaxed);
    {
        const int64_t v = first_lambda_remaining_us.load(std::memory_order_relaxed);
        stats_.rdp_first_lambda_remaining_us = (v == INT64_MIN) ? 0 : v;
    }

    stats_.rebuild_dp_time_ms = static_cast<double>(timer_rebuild.get_ns()) / 1e6;
}

// ---------------------------------------------------------------------------
// update — построение free_robots/free_tasks + кэшей (с хуками подкласса)
// ---------------------------------------------------------------------------

void DpScheduler::build_task_caches() {
    for (uint32_t t : free_tasks) {
        if (task_metric.size() <= t) {
            task_metric.resize(t + 1, std::numeric_limits<uint32_t>::max());
            task_target.resize(t + 1, 0);
        }
        const auto &task = task_pool.at(t);
        ASSERT(!task.targets.empty(), 116, "task with empty targets");
        task_target[t] = task.targets[0];

        uint64_t d = 0;
        for (size_t i = 0; i + 1 < task.targets.size(); i++) {
            const uint32_t src = task.targets[i];
            const uint32_t dst = task.targets[i + 1];
            const Position pos(src, 0);
            d += get_hm().get(get_graph().get_node(pos), dst);
        }
        constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
        task_metric[t] = static_cast<uint32_t>(std::min(d, kMax));
    }
}

void DpScheduler::update(uint32_t timestep) {
    Timer timer_update;
    stats_ = {};
    stats_.timestep = timestep;
    stats_.total_robots = robots.size();
    stats_.total_tasks = task_pool.size();

    on_update_begin(timestep);

    this->timestep = timestep;
    desires.assign(robots.size(), kNoTask);
    timestep_updated.resize(desires.size());
    dp.resize(desires.size());

    free_robots.clear();
    free_tasks.clear();

    // (1) free_tasks = задачи, которые можно переназначать (не is_taken).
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

    // (2) free_robots = роботы без taken-задачи; taken фиксируют desires[r].
    std::vector<uint32_t> fixed_robots;
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t t = robots[r].task_id;
        if (task_pool.contains(t) && task_pool.at(t).is_taken) {
            desires[r] = t;
            fixed_robots.push_back(r);
            continue;
        }
        free_robots.push_back(r);
    }

    // (3) task_metric / task_target (хук; дефолт = greedy-цикл по HM).
    build_task_caches();

    // (4) Резерв задача → робот: free_tasks → kNoRobot, taken → закреплены.
    for (uint32_t t : free_tasks) {
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
        }
        task_to_robot[t] = kNoRobot;
    }
    for (uint32_t r : fixed_robots) {
        const uint32_t t = desires[r];
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
        }
        task_to_robot[t] = r;
    }

    // (5) Начальный cur_score (хук initial_robot_cost; дефолт get_dist(r,kNoTask)).
    cur_score = 0;
    for (uint32_t r : free_robots) {
        cur_score += initial_robot_cost(r);
    }
    validate();

    on_update_end();

    stats_.free_robots = free_robots.size();
    stats_.free_tasks = free_tasks.size();
    stats_.fixed_taken = static_cast<uint32_t>(fixed_robots.size());
    stats_.update_ms = static_cast<double>(timer_update.get_ns()) / 1e6;
}

// ---------------------------------------------------------------------------
// Greedy-heap раздача (общий скелет) + fallback
// ---------------------------------------------------------------------------

void DpScheduler::solve_greedy_heap(TimePoint end_time) {
    // used_task: задача уже выбрана в этом проходе. Битовый массив поверх task_to_robot.
    std::vector<char> used_task(task_to_robot.size(), 0);

    auto task_still_free = [&](uint32_t task_id) -> bool {
        if (task_id >= used_task.size() || used_task[task_id]) {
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

    // Heap: (dist, robot_id, index_in_dp). Pop минимум, назначаем, push следующий кандидат.
    using HeapEntry = std::tuple<uint32_t, uint32_t, uint32_t>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> heap;
    for (uint32_t r : free_robots) {
        if (!dp[r].empty()) {
            heap.push({dp[r][0].first, r, 0u});
            stats_.solve_heap_pushed++;
        }
    }

    while (!heap.empty() && get_now() < end_time) {
        auto [dist, r, index] = heap.top();
        heap.pop();
        stats_.solve_heap_popped++;

        const uint32_t task_id = dp[r][index].second;
        ASSERT(dist == dp[r][index].first, 112, "heap dist mismatch");

        if (!task_still_free(task_id)) {
            stats_.solve_task_skipped++;
            if (index + 1 < dp[r].size()) {
                heap.push({dp[r][index + 1].first, r, index + 1});
            }
            continue;
        }

        add(r, task_id);
        used_task[task_id] = 1;
        stats_.assigned++;
    }
}

void DpScheduler::fallback_fill() {
    auto it = free_tasks.begin();
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) {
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
}

} // namespace straple
