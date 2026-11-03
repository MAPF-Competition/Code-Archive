#include <scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp>

#include "SharedEnv.h"
#include <environment/dynamic_heuristic_matrix.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>


namespace straple {
namespace {

constexpr int64_t kDummyCost = static_cast<int64_t>(1) << 40;

} // namespace


void TopkHungarianGreedyScheduler::before_solve(const Request &request, TimePoint end_time) {
    // Congestion-DHM пересчитываем ДО update(): его task_metric-цепочка и get_dist
    // читают congestion-дистанцию. No-op при выключенной фиче / не-владельце.
    congestion_owner = request.congestion_owner;
    heatmap_snapshot_ = request.heatmap_snapshot;
    refresh_signal_ = request.refresh_signal;
    recompute_congestion(end_time);
}


void TopkHungarianGreedyScheduler::after_solve_log(const Request &request) const {
    // Per-call [sched] лог — opt-in через LORR_SCHED_LOG=1. По умолчанию тихо:
    // в BACKGROUND-режиме воркер зовёт get() непрерывно → сотни МБ логов на прогон.
    // Метрики в CSV берутся из JSON-вывода, не из этого лога.
    static const bool sched_log_enabled = []() {
        const char *p = std::getenv("LORR_SCHED_LOG");
        return p != nullptr && p[0] == '1' && p[1] == '\0';
    }();
    if (!sched_log_enabled) {
        return;
    }
    const double total_ms = stats_.update_ms + stats_.rebuild_dp_ms + stats_.solve_ms;
    LOG(SCHED, DEBUG, "[sched] tick=", request.env->curr_timestep,
        " type=TOPK_HUNGARIAN_GREEDY",
        " budget_ms=", request.time_limit_ms,
        " R=", stats_.free_robots, "/", stats_.total_robots,
        " T=", stats_.free_tasks, "/", stats_.total_tasks,
        " taken=", stats_.fixed_taken,
        " assigned=", stats_.assigned,
        " fb=", stats_.fallback_assigned,
        " mode=", (topk_.mode_used ? "TOPK_HUN" : "GREEDY"),
        " k_cfg=", topk_.k_cfg,
        " thr_cfg=", topk_.threshold_cfg,
        " sw=", topk_.source_weight_cfg,
        " la_k=", topk_.lookahead_k_cfg,
        " la_pool=", topk_.lookahead_pool,
        " la_claim=", topk_.lookahead_claimed,
        " la_qd=", queue_depth,
        " la_queued=", topk_.lookahead_queued,
        " M'=", topk_.topk_unique_tasks,
        " hun_real/dummy=", topk_.hungarian_assigned_real, "/", topk_.hungarian_assigned_dummy,
        " topk_ms=", topk_.topk_build_ms,
        " hun_ms=", topk_.hungarian_ms,
        " | upd=", stats_.update_ms, "ms",
        " rdp=", stats_.rebuild_dp_ms, "ms",
        " slv=", stats_.solve_ms, "ms",
        " tot=", total_ms, "ms");
}


uint32_t TopkHungarianGreedyScheduler::get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) {
        return kUnreachablePenalty;
    }
    // Lookahead-робот меряет следующую задачу из точки завершения текущей
    // (+ остаток пути как офсет); свободный — из своей клетки (офсет 0).
    const bool lookahead = (r < is_lookahead.size() && is_lookahead[r] != 0);
    const uint64_t base_offset = lookahead ? lookahead_offset[r] : 0;
    const uint64_t dist_to_target = lookahead
            ? dyn_or_hm_from_cell(lookahead_source_cell[r], task_target[t])
            : dyn_or_hm(robots[r].node, task_target[t]);
    uint64_t dist = base_offset * lookahead_offset_weight
            + dist_to_target * source_weight + task_metric[t];
    // Stability-бонус: свободный робот держит СВОЮ текущую задачу — вычитаем бонус
    // из её cost (anti-churn при reassign). Lookahead-агентов не трогаем (claim-only).
    if (stability_bonus > 0 && !lookahead && r < robot_prev_task.size()
            && t == robot_prev_task[r]) {
        dist = (dist > stability_bonus) ? dist - stability_bonus : 0;
    }
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}


uint32_t TopkHungarianGreedyScheduler::hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const {
    uint32_t best = std::numeric_limits<uint32_t>::max();
    for (uint32_t dir = 0; dir < 4; dir++) {
        const uint32_t node = get_graph().get_node(Position(cell_1based, dir));
        if (node == 0) {
            continue;
        }
        const uint32_t d = get_hm().get(node, target_pos);
        if (d < best) {
            best = d;
        }
    }
    return best;
}


uint32_t TopkHungarianGreedyScheduler::dyn_or_hm(uint32_t source_node, uint32_t target_pos) const {
    if (congestion_active) {
        const uint32_t d = get_scheduler_dynamic_hm().get(source_node, target_pos);
        if (d != HeuristicMatrix::kInvalidDist) {
            return d;
        }
    }
    return get_hm().get(source_node, target_pos);
}


uint32_t TopkHungarianGreedyScheduler::dyn_or_hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const {
    if (!congestion_active) {
        return hm_from_cell(cell_1based, target_pos);
    }
    uint32_t best = std::numeric_limits<uint32_t>::max();
    for (uint32_t dir = 0; dir < 4; dir++) {
        const uint32_t node = get_graph().get_node(Position(cell_1based, dir));
        if (node == 0) {
            continue;
        }
        const uint32_t d = dyn_or_hm(node, target_pos);
        if (d < best) {
            best = d;
        }
    }
    return best;
}


void TopkHungarianGreedyScheduler::recompute_congestion(TimePoint end_time) {
    congestion_active = false;
    const auto &cfg = get_config().scheduler.topk_hungarian_greedy;
    dhm_lambda          = cfg.dhm_lambda;
    dhm_scale           = cfg.dhm_scale;
    dhm_recompute_every = std::max<uint32_t>(1u, cfg.dhm_recompute_every);
    dhm_max_targets     = cfg.dhm_max_targets;
    dhm_budget_ms       = cfg.dhm_budget_ms;
    dhm_random_only     = cfg.dhm_random_only;

    if (!congestion_owner || dhm_lambda <= 0.0) {
        return;
    }
    const MapType map_type = get_map_type();
    if (map_type == MapType::IRON_HARVEST) {
        return;
    }
    if (dhm_random_only && map_type != MapType::RANDOM) {
        return;
    }

    std::vector<uint32_t> targets;
    targets.reserve(task_pool.size() * 2);
    for (const auto &[t, task] : task_pool) {
        (void) t;
        if (task.is_taken) {
            continue;
        }
        for (const uint32_t wp : task.targets) {
            if (wp != 0u) {
                targets.push_back(wp);
            }
        }
    }
    if (targets.empty()) {
        return;
    }

    static uint64_t recompute_counter = 0;
    const bool do_recompute = !get_scheduler_dynamic_hm().ready()
            || (recompute_counter % dhm_recompute_every) == 0u;
    recompute_counter++;

    if (do_recompute) {
        const TimePoint now = get_now();
        std::chrono::milliseconds remaining_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(end_time - now);
        if (remaining_ms.count() < 0) {
            remaining_ms = std::chrono::milliseconds(0);
        }
        std::chrono::milliseconds budget = std::max<std::chrono::milliseconds>(
                std::chrono::milliseconds(5), remaining_ms / 3);
        if (dhm_budget_ms > 0u) {
            budget = std::max<std::chrono::milliseconds>(
                    std::chrono::milliseconds(5),
                    std::min<std::chrono::milliseconds>(
                            budget, std::chrono::milliseconds(dhm_budget_ms)));
        }
        try {
            const MovementHeatmap &heatmap =
                    heatmap_snapshot_ != nullptr ? *heatmap_snapshot_ : get_movement_heatmap();
            get_scheduler_dynamic_hm().recompute(
                    targets, heatmap,
                    dhm_lambda, dhm_scale, dhm_max_targets, now + budget);
        } catch (...) {
            get_scheduler_dynamic_hm().reset();
        }
    }
    congestion_active = get_scheduler_dynamic_hm().ready();
}


void TopkHungarianGreedyScheduler::build_lookahead_pool(const std::vector<uint32_t> &busy_robots) {
    is_lookahead.assign(robots.size(), 0);
    lookahead_source_cell.assign(robots.size(), 0);
    lookahead_offset.assign(robots.size(), 0);
    lookahead_pool.clear();
    queue_agents.clear();
    uint32_t eff_k = lookahead_k;
    if (lookahead_pct > 0) {
        const uint64_t base = (lookahead_base == 1)
                ? static_cast<uint64_t>(free_robots.size())
                : static_cast<uint64_t>(free_tasks.size());
        eff_k = static_cast<uint32_t>((static_cast<uint64_t>(lookahead_pct) * base) / 100);
    }
    topk_.lookahead_k_cfg = eff_k;
    if (eff_k == 0 || busy_robots.empty()) {
        return;
    }

    std::vector<std::pair<uint64_t, uint32_t>> by_remaining;
    by_remaining.reserve(busy_robots.size());
    for (uint32_t r : busy_robots) {
        const uint32_t tid = robots[r].task_id;
        if (!task_pool.contains(tid)) {
            continue;
        }
        const auto &task = task_pool.at(tid);
        if (task.targets.empty()) {
            continue;
        }
        uint64_t remaining = get_hm().get(robots[r].node, task.targets[0]);
        for (size_t i = 0; i + 1 < task.targets.size(); i++) {
            remaining += hm_from_cell(task.targets[i], task.targets[i + 1]);
        }
        by_remaining.push_back({remaining, r});
    }
    if (by_remaining.empty()) {
        return;
    }

    const uint32_t take = std::min<uint32_t>(
            eff_k, static_cast<uint32_t>(by_remaining.size()));
    std::partial_sort(by_remaining.begin(), by_remaining.begin() + take, by_remaining.end());

    const bool queue_mode = (queue_depth >= 2);
    lookahead_pool.reserve(take);
    queue_agents.reserve(take);
    for (uint32_t i = 0; i < take; i++) {
        const uint64_t remaining = by_remaining[i].first;
        const uint32_t r = by_remaining[i].second;
        const uint32_t endpoint_cell = task_pool.at(robots[r].task_id).targets.back();
        lookahead_source_cell[r] = endpoint_cell;
        lookahead_offset[r] = remaining;
        if (queue_mode) {
            is_lookahead[r] = 2;
            queue_agents.push_back(r);
        } else {
            is_lookahead[r] = 1;
            free_robots.push_back(r);
            lookahead_pool.push_back(r);
        }
    }
    topk_.lookahead_pool = static_cast<uint32_t>(take);
}


void TopkHungarianGreedyScheduler::preclaim_queue_chains() {
    for (uint32_t r : queue_agents) {
        uint32_t source_cell = lookahead_source_cell[r];
        for (uint32_t d = 0; d < queue_depth; d++) {
            uint32_t best_t = kNoTask;
            uint64_t best_cost = std::numeric_limits<uint64_t>::max();
            for (uint32_t t : free_tasks) {
                if (t >= task_to_robot.size() || task_to_robot[t] != kNoRobot) {
                    continue;
                }
                if (!task_pool.contains(t) || task_pool.at(t).agent_assigned != kNoRobot) {
                    continue;
                }
                const uint64_t c = hm_from_cell(source_cell, task_target[t]);
                if (c < best_cost) {
                    best_cost = c;
                    best_t = t;
                }
            }
            if (best_t == kNoTask) {
                break;
            }
            task_to_robot[best_t] = r;
            topk_.lookahead_queued++;
            source_cell = task_pool.at(best_t).targets.back();
        }
    }
}


void TopkHungarianGreedyScheduler::remove(uint32_t r) {
    ASSERT(r < desires.size(), 504, "invalid r");
    const uint32_t t = desires[r];
    if (t == kNoTask) {
        return;
    }
    task_to_robot[t] = kNoRobot;
    desires[r] = kNoTask;
}


void TopkHungarianGreedyScheduler::add(uint32_t r, uint32_t t) {
    ASSERT(r < desires.size(), 505, "invalid r");
    ASSERT(t < task_to_robot.size(), 506, "invalid t");
    ASSERT(desires[r] == kNoTask, 507, "already have task");
    ASSERT(task_to_robot[t] == kNoRobot, 508, "already have robot");
    task_to_robot[t] = r;
    desires[r] = t;
}


void TopkHungarianGreedyScheduler::update(uint32_t timestep) {
    Timer timer_update;
    stats_ = {};
    topk_ = {};
    stats_.timestep = timestep;
    stats_.total_robots = robots.size();
    stats_.total_tasks = task_pool.size();

    this->timestep = timestep;
    desires.assign(robots.size(), kNoTask);
    timestep_updated.resize(desires.size());
    dp.resize(desires.size());

    // Снимок текущей задачи каждого робота ДО reassign-сброса ниже. Нужен для
    // stability_bonus в get_dist (робот держит свою задачу при reassign=ON).
    robot_prev_task.assign(robots.size(), kNoTask);
    for (uint32_t r = 0; r < robots.size(); r++) {
        robot_prev_task[r] = robots[r].task_id;
    }

    {
        const auto &cfg = get_config().scheduler.topk_hungarian_greedy;
        source_weight = std::max<uint32_t>(1, cfg.source_weight);
        threshold     = std::max<uint32_t>(1, cfg.threshold);
        k_topk        = std::max<uint32_t>(1, cfg.k);
        lookahead_k   = cfg.lookahead_k;
        lookahead_pct  = cfg.lookahead_pct;
        lookahead_base = cfg.lookahead_base;
        queue_depth    = std::max<uint32_t>(1, cfg.lookahead_queue_depth);
        lookahead_offset_weight = std::max<uint32_t>(1, cfg.lookahead_offset_weight);
        stability_bonus = cfg.stability_bonus;
        refine_iters = cfg.refine_iters;
        refine_k     = cfg.refine_k;
    }
    topk_.source_weight_cfg = source_weight;
    topk_.threshold_cfg     = threshold;
    topk_.k_cfg             = k_topk;

    free_robots.clear();
    free_tasks.clear();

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

    std::vector<uint32_t> busy_robots;
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t t = robots[r].task_id;
        if (task_pool.contains(t) && task_pool.at(t).is_taken) {
            busy_robots.push_back(r);
            continue;
        }
        free_robots.push_back(r);
    }

    // Lookahead: top-K скоро-освобождающихся занятых роботов в free_robots.
    // При lookahead_k=0 — no-op (is_lookahead весь 0), поведение неизменно.
    build_lookahead_pool(busy_robots);

    std::vector<uint32_t> fixed_robots;
    fixed_robots.reserve(busy_robots.size());
    for (uint32_t r : busy_robots) {
        if (is_lookahead[r] == 1) {
            continue;  // joint-mode: в free_robots, не fixed
        }
        desires[r] = robots[r].task_id;
        fixed_robots.push_back(r);
    }

    {
        for (uint32_t t : free_tasks) {
            if (task_metric.size() <= t) {
                task_metric.resize(t + 1, std::numeric_limits<uint32_t>::max());
                task_target.resize(t + 1, 0);
            }
            const auto &task = task_pool.at(t);
            ASSERT(!task.targets.empty(), 516, "task with empty targets");
            task_target[t] = task.targets[0];
            uint64_t d = 0;
            for (size_t i = 0; i + 1 < task.targets.size(); i++) {
                const uint32_t src = task.targets[i];
                const uint32_t dst = task.targets[i + 1];
                const Position pos(src, 0);
                // Congestion-цепочка (dyn_or_hm == baseline get_hm().get при выкл. фиче).
                d += dyn_or_hm(get_graph().get_node(pos), dst);
            }
            constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
            task_metric[t] = static_cast<uint32_t>(std::min(d, kMax));
        }
    }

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

    validate();

    stats_.free_robots = free_robots.size();
    stats_.free_tasks  = free_tasks.size();
    stats_.fixed_taken = static_cast<uint32_t>(fixed_robots.size());
    stats_.update_ms   = static_cast<double>(timer_update.get_ns()) / 1e6;
}


// Same JV-based hungarian как в HungarianGreedyScheduler, с anytime-обрывом по end_time.
std::vector<uint32_t> TopkHungarianGreedyScheduler::hungarian_min_sum(
        const std::vector<int64_t> &cost,
        uint32_t n,
        uint32_t m,
        TimePoint end_time) {
    ASSERT(n <= m, 520, "topk-hungarian: n > m");
    ASSERT(cost.size() == static_cast<size_t>(n) * m, 521, "topk-hungarian: cost size mismatch");
    constexpr int64_t kInf = std::numeric_limits<int64_t>::max() / 4;

    std::vector<int64_t> u(n + 1, 0);
    std::vector<int64_t> v(m + 1, 0);
    std::vector<int32_t> p(m + 1, 0);
    std::vector<int32_t> way(m + 1, 0);

    for (uint32_t i = 1; i <= n; i++) {
        // Anytime: JV прерывается на границе строки по TL (чек раз в 8 строк).
        if ((i & 7u) == 0u && get_now() >= end_time) {
            break;
        }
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
            ASSERT(j1 != -1, 522, "topk-hungarian: no augmenting path");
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


void TopkHungarianGreedyScheduler::solve_topk_hungarian(TimePoint end_time) {
    Timer timer_h;
    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    const uint32_t m_total = static_cast<uint32_t>(free_tasks.size());
    if (n == 0 || m_total == 0) {
        return;
    }

    Timer timer_topk;
    // Шаг 1: top-K задач на робота (из отсортированного dp[r]) → union task_id → column.
    std::unordered_set<uint32_t> seen_tasks;
    std::vector<uint32_t> col_to_task;
    col_to_task.reserve(static_cast<size_t>(n) * std::min(k_topk, m_total));

    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> topk(n);
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t r = free_robots[i];
        const auto &row = dp[r];
        const uint32_t take = std::min(k_topk, static_cast<uint32_t>(row.size()));
        topk[i].reserve(take);
        for (uint32_t j = 0; j < take; j++) {
            const uint32_t d = row[j].first;
            const uint32_t t = row[j].second;
            topk[i].push_back({d, t});
            if (seen_tasks.insert(t).second) {
                col_to_task.push_back(t);
            }
        }
    }
    const uint32_t m_prime = static_cast<uint32_t>(col_to_task.size());
    topk_.topk_unique_tasks = m_prime;
    topk_.topk_build_ms = static_cast<double>(timer_topk.get_ns()) / 1e6;

    if (m_prime == 0) {
        return;
    }

    std::vector<uint32_t> task_to_col(task_to_robot.size(),
                                      std::numeric_limits<uint32_t>::max());
    for (uint32_t c = 0; c < m_prime; c++) {
        task_to_col[col_to_task[c]] = c;
    }

    // Шаг 2: cost matrix N × max(N, M'). Пары не из top-K → kDummyCost.
    const uint32_t cols = std::max(n, m_prime);
    std::vector<int64_t> cost(static_cast<size_t>(n) * cols, kDummyCost);
    for (uint32_t i = 0; i < n; i++) {
        for (auto [d, t] : topk[i]) {
            const uint32_t c = task_to_col[t];
            ASSERT(c != std::numeric_limits<uint32_t>::max(), 523, "topk: task missing in col map");
            cost[static_cast<size_t>(i) * cols + c] = static_cast<int64_t>(d);
        }
    }

    if (get_now() >= end_time) {
        return;
    }

    static const bool anytime_hungarian = []() {
        const char *p = std::getenv("LORR_SCHED_ANYTIME_HUNGARIAN");
        return !(p != nullptr && p[0] == '0' && p[1] == '\0');
    }();
    std::vector<uint32_t> assign = hungarian_min_sum(
            cost, n, cols, anytime_hungarian ? end_time : TimePoint::max());
    topk_.hungarian_ms = static_cast<double>(timer_h.get_ns()) / 1e6;

    // Шаг 3: применяем real assignments. assign[i] >= m_prime → dummy.
    std::vector<char> used_task(task_to_robot.size(), 0);
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t r = free_robots[i];
        const uint32_t a = assign[i];
        if (a == kNoTask || a >= m_prime) {
            topk_.hungarian_assigned_dummy++;
            continue;
        }
        const uint32_t t = col_to_task[a];
        if (!task_pool.contains(t)) {
            topk_.hungarian_assigned_dummy++;
            continue;
        }
        if (task_pool.at(t).agent_assigned != kNoRobot) {
            topk_.hungarian_assigned_dummy++;
            continue;
        }
        if (task_to_robot[t] != kNoRobot) {
            topk_.hungarian_assigned_dummy++;
            continue;
        }
        add(r, t);
        used_task[t] = 1;
        stats_.assigned++;
        topk_.hungarian_assigned_real++;
    }

    // Шаг 4: GREEDY heap fallback для роботов без real задачи.
    for (uint32_t r : free_robots) {
        if (desires[r] != kNoTask) {
            continue;
        }
        const auto &row = dp[r];
        for (auto [d, t] : row) {
            if (t >= used_task.size() || used_task[t]) {
                continue;
            }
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
            used_task[t] = 1;
            stats_.assigned++;
            break;
        }
    }
}


void TopkHungarianGreedyScheduler::solve_greedy_heap(TimePoint end_time) {
    std::vector<char> used_task(task_to_robot.size(), 0);

    auto task_still_free = [&](uint32_t task_id) -> bool {
        if (task_id >= used_task.size() || used_task[task_id]) {
            return false;
        }
        // queue-mode preclaim помечает task_to_robot для зарезервированных задач;
        // greedy-ветка обязана их пропускать, иначе add() → ASSERT 508.
        if (task_id < task_to_robot.size() && task_to_robot[task_id] != kNoRobot) {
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

    // Ключ кучи (меньший = выше приоритет). default=дистанция (nearest-first,
    // байт-в-байт baseline). regret-режим: высокий regret (gap дистанции до
    // СЛЕДУЮЩЕЙ опции робота) = высокий приоритет = меньший ключ; единственная
    // опция (index — последний) = ключ 0 (берётся первой, иначе low-regret робот
    // украдёт её последнюю хорошую задачу). dp[r] отсортирован по возрастанию.
    const bool regret_order =
            get_config().scheduler.topk_hungarian_greedy.greedy_regret_order > 0u;
    constexpr uint32_t kRegretKeyMax = 0xFFFFFFFFu;
    auto heap_key = [&](uint32_t r, uint32_t index) -> uint32_t {
        if (!regret_order) {
            return dp[r][index].first;
        }
        if (index + 1u < dp[r].size()) {
            return kRegretKeyMax - (dp[r][index + 1u].first - dp[r][index].first);
        }
        return 0u;
    };

    using HeapEntry = std::tuple<uint32_t, uint32_t, uint32_t>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> heap;
    for (uint32_t r : free_robots) {
        if (!dp[r].empty()) {
            heap.push({heap_key(r, 0u), r, 0u});
            stats_.solve_heap_pushed++;
        }
    }

    while (!heap.empty() && get_now() < end_time) {
        auto [key, r, index] = heap.top();
        heap.pop();
        stats_.solve_heap_popped++;
        const uint32_t task_id = dp[r][index].second;
        ASSERT(key == heap_key(r, index), 512, "heap key mismatch");

        if (!task_still_free(task_id)) {
            stats_.solve_task_skipped++;
            if (index + 1 < dp[r].size()) {
                heap.push({heap_key(r, index + 1), r, index + 1});
            }
            continue;
        }
        add(r, task_id);
        used_task[task_id] = 1;
        stats_.assigned++;
    }
}


// Bounded LNS-style refine: top-K-worst назначенных свободных роботов, ходы строго
// понижающие SUM (Σ get_dist). REPLACEMENT (r1: t1→t') и SWAP (r1↔r2). Кандидаты —
// top-k_topk dp[r1]. O(refine_iters·refine_k·k_topk). Lookahead/фиксированных не трогаем.
void TopkHungarianGreedyScheduler::refine(TimePoint end_time) {
    auto is_refinable = [&](uint32_t r) -> bool {
        if (r >= desires.size() || desires[r] == kNoTask) {
            return false;
        }
        if (r < is_lookahead.size() && is_lookahead[r] != 0) {
            return false;
        }
        return true;
    };

    auto aborted = [&]() -> bool {
        if (get_now() >= end_time) {
            return true;
        }
        if (refresh_signal_ != nullptr && refresh_signal_->load(std::memory_order_relaxed)) {
            return true;
        }
        return false;
    };

    std::vector<std::pair<uint32_t, uint32_t>> assigned_dist;  // (dist, r)
    assigned_dist.reserve(free_robots.size());

    constexpr uint32_t kAbortCheckInterval = 256;

    for (uint32_t pass = 0; pass < refine_iters; pass++) {
        if (aborted()) {
            break;
        }

        assigned_dist.clear();
        for (uint32_t r : free_robots) {
            if (!is_refinable(r)) {
                continue;
            }
            assigned_dist.push_back({get_dist(r, desires[r]), r});
        }
        if (assigned_dist.empty()) {
            break;
        }

        const uint32_t worst_count = (refine_k == 0)
                ? static_cast<uint32_t>(assigned_dist.size())
                : std::min<uint32_t>(refine_k, static_cast<uint32_t>(assigned_dist.size()));
        if (worst_count < assigned_dist.size()) {
            std::nth_element(
                    assigned_dist.begin(), assigned_dist.begin() + worst_count, assigned_dist.end(),
                    [](const auto &lhs, const auto &rhs) { return lhs.first > rhs.first; });
            std::sort(
                    assigned_dist.begin(), assigned_dist.begin() + worst_count,
                    [](const auto &lhs, const auto &rhs) { return lhs.first > rhs.first; });
        } else {
            std::sort(
                    assigned_dist.begin(), assigned_dist.end(),
                    [](const auto &lhs, const auto &rhs) { return lhs.first > rhs.first; });
        }

        bool any_improvement = false;
        uint32_t abort_check_count = 0;

        for (uint32_t worst_index = 0; worst_index < worst_count; worst_index++) {
            if (++abort_check_count >= kAbortCheckInterval) {
                abort_check_count = 0;
                if (aborted()) {
                    break;
                }
            }

            const uint32_t r1 = assigned_dist[worst_index].second;
            if (!is_refinable(r1)) {
                continue;
            }
            const uint32_t t1 = desires[r1];
            const uint32_t d1 = get_dist(r1, t1);

            int64_t best_delta = 0;
            uint32_t best_repl_task = kNoTask;
            uint32_t best_swap_partner = kNoRobot;
            uint32_t best_swap_task = kNoTask;

            const auto &row = dp[r1];
            const uint32_t scan_limit = std::min<uint32_t>(
                    k_topk, static_cast<uint32_t>(row.size()));
            bool repl_found = false;
            for (uint32_t j = 0; j < scan_limit; j++) {
                const uint32_t t_cand = row[j].second;
                if (t_cand == t1 || t_cand >= task_to_robot.size()) {
                    continue;
                }
                const uint32_t owner = task_to_robot[t_cand];
                if (owner == kNoRobot) {
                    if (!repl_found
                            && task_pool.contains(t_cand)
                            && task_pool.at(t_cand).agent_assigned == kNoRobot) {
                        const uint32_t d_cand = get_dist(r1, t_cand);
                        const int64_t delta = static_cast<int64_t>(d_cand) - static_cast<int64_t>(d1);
                        if (delta < best_delta) {
                            best_delta = delta;
                            best_repl_task = t_cand;
                            best_swap_partner = kNoRobot;
                        }
                        repl_found = true;
                    }
                    continue;
                }
                const uint32_t r2 = owner;
                if (r2 == r1 || !is_refinable(r2) || desires[r2] != t_cand) {
                    continue;
                }
                const uint32_t t2 = t_cand;
                const uint32_t d22 = get_dist(r2, t2);
                const uint32_t d12 = get_dist(r1, t2);
                const uint32_t d21 = get_dist(r2, t1);
                const int64_t delta = static_cast<int64_t>(d12) + static_cast<int64_t>(d21)
                                    - static_cast<int64_t>(d1) - static_cast<int64_t>(d22);
                if (delta < best_delta) {
                    best_delta = delta;
                    best_swap_partner = r2;
                    best_swap_task = t2;
                    best_repl_task = kNoTask;
                }
            }

            if (best_delta >= 0) {
                continue;
            }
            if (best_swap_partner != kNoRobot) {
                const uint32_t r2 = best_swap_partner;
                const uint32_t t2 = best_swap_task;
                remove(r1);
                remove(r2);
                add(r1, t2);
                add(r2, t1);
                assigned_dist[worst_index].first = get_dist(r1, t2);
                topk_.refine_swaps++;
                any_improvement = true;
            } else if (best_repl_task != kNoTask) {
                const uint32_t t_new = best_repl_task;
                remove(r1);
                add(r1, t_new);
                assigned_dist[worst_index].first = get_dist(r1, t_new);
                topk_.refine_repls++;
                any_improvement = true;
            }
        }

        topk_.refine_passes++;

        if (aborted()) {
            break;
        }
        if (!any_improvement) {
            break;
        }
    }
}


void TopkHungarianGreedyScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.solve_budget_remaining_us = remaining;
    }
    for (uint32_t r : free_robots) {
        remove(r);
    }

    // Queue-mode: queue-агенты резервируют цепочки задач ДО матчинга свободных.
    if (queue_depth >= 2 && !queue_agents.empty()) {
        preclaim_queue_chains();
    }

    const uint32_t n = static_cast<uint32_t>(free_robots.size());
    if (n > 0 && n < threshold) {
        topk_.mode_used = 1;
        solve_topk_hungarian(end_time);
    } else {
        topk_.mode_used = 0;
        solve_greedy_heap(end_time);
    }

    validate();

    // Освобождаем выигранные lookahead-роботами задачи ДО fallback, чтобы их подхватил
    // свободный робот (todo.md #5). release → fallback видит t свободной.
    for (uint32_t r : lookahead_pool) {
        if (desires[r] != kNoTask && desires[r] != robots[r].task_id) {
            topk_.lookahead_claimed++;
        }
        remove(r);
    }

    auto it = free_tasks.begin();
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) {
            continue;
        }
        // Lookahead-роботы не добиваются произвольной задачей в fallback.
        if (r < is_lookahead.size() && is_lookahead[r]) {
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

    // Lookahead-роботы остаются на ТЕКУЩЕЙ задаче. Восстанавливаем desires ПОСЛЕ fallback.
    for (uint32_t r : lookahead_pool) {
        desires[r] = robots[r].task_id;
    }

    if (refine_iters > 0) {
        refine(end_time);
    }

    stats_.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}

} // namespace straple
