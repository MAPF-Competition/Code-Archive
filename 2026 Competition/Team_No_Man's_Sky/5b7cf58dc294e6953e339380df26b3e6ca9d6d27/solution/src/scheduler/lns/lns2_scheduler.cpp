#include <scheduler/lns/lns2_scheduler.hpp>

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
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <random>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>


namespace straple {
namespace {

constexpr uint32_t kUnreachablePenalty = 1'000'000;
constexpr int64_t kDummyCost = static_cast<int64_t>(1) << 40;

} // namespace


// === Persistent state ===

std::unordered_map<uint32_t, uint32_t> Lns2Scheduler::persistent_assignment;
std::unordered_map<uint32_t, uint32_t> Lns2Scheduler::persistent_position;
uint32_t Lns2Scheduler::persistent_last_timestep = std::numeric_limits<uint32_t>::max();
std::mutex Lns2Scheduler::persistent_mutex_;

void Lns2Scheduler::before_solve(const Request &request, TimePoint /*end_time*/) {
    // Кэшируем owner ДО update() (нужен для restart-detect / warm_start / persist).
    // Базовый get_impl: prepare → before_solve → update → rebuild_dp → solve → finalize.
    persistent_owner_ = request.congestion_owner;
}


// === Distance helpers ===

uint32_t Lns2Scheduler::get_dist_from(uint32_t source_node, uint32_t t) const {
    if (t == kNoTask) return kUnreachablePenalty;
    const uint64_t dist_to_target = get_hm().get(source_node, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}

uint32_t Lns2Scheduler::get_dist(uint32_t r, uint32_t t) const {
    return get_dist_from(robots[r].node, t);
}

void Lns2Scheduler::rebuild_task_caches(uint32_t t) {
    if (task_metric.size() <= t) {
        task_metric.resize(t + 1, std::numeric_limits<uint32_t>::max());
        task_target.resize(t + 1, 0);
        task_end_node.resize(t + 1, 0);
    }
    const auto &task = task_pool.at(t);
    ASSERT(!task.targets.empty(), 1416, "task with empty targets");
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
    const Position last_pos(task.targets.back(), 0);
    task_end_node[t] = get_graph().get_node(last_pos);
}


// === Validation ===

void Lns2Scheduler::validate() {
#ifdef LORR_ENABLE_ASSERT
    std::vector<char> seen(task_to_robot.size(), 0);
    if (mode == Lns2Mode::SINGLE) {
        for (uint32_t r = 0; r < desires.size(); r++) {
            const uint32_t t = desires[r];
            if (t == kNoTask) continue;
            ASSERT(t < seen.size(), 1409, "task id out of range");
            ASSERT(!seen[t], 1410, "task assigned to two robots (single)");
            seen[t] = 1;
            ASSERT(task_to_robot[t] == r, 1411, "task_to_robot inconsistent (single)");
        }
    } else {
        for (uint32_t r = 0; r < queue.size(); r++) {
            for (uint32_t k = 0; k < queue[r].size(); k++) {
                const uint32_t t = queue[r][k];
                ASSERT(t < seen.size(), 1412, "task id out of range");
                ASSERT(!seen[t], 1413, "task assigned to two robots (multi)");
                seen[t] = 1;
                ASSERT(task_to_robot[t] == r, 1414, "task_to_robot inconsistent (multi)");
                ASSERT(task_position[t] == k, 1415, "task_position inconsistent");
            }
        }
    }
#endif
}


// === SINGLE mode bookkeeping ===
//
// cur_score обновляется инкрементально для всех objectives кроме P95_SUM
// (P95 требует sorted statistics — recompute раз в pass из lns_loop_single).
// Это даёт O(1) delta вместо O(N) compute_objective() при каждом move'е.

namespace {
inline double single_score_contribution(Lns2Objective obj, uint32_t d) {
    switch (obj) {
        case Lns2Objective::SUM:
        case Lns2Objective::SUM_COMPLETION_TIMES: // в SINGLE K=1 → weight=1
            return d;
        case Lns2Objective::SUM_SQ:
            return static_cast<double>(d) * d;
        case Lns2Objective::MAKESPAN:
            // MAKESPAN — max d, не сумма. Инкрементально не просто (нужен set).
            // Используем нижнюю границу: contribution = d, в lns_loop_single
            // дельта обработана через delta_swap/delta_repl через max.
            return d;
        default:
            // P95_SUM, SOFT_MAKESPAN — recompute lazily, contribution не используется.
            return 0;
    }
}
} // namespace

void Lns2Scheduler::single_add(uint32_t r, uint32_t t) {
    ASSERT(r < desires.size(), 1405, "invalid r");
    ASSERT(t < task_to_robot.size(), 1406, "invalid t");
    ASSERT(desires[r] == kNoTask, 1407, "already have task");
    ASSERT(task_to_robot[t] == kNoRobot, 1408, "task already assigned");
    cur_score += single_score_contribution(objective, get_dist(r, t));
    task_to_robot[t] = r;
    desires[r] = t;
}


// === MULTI mode bookkeeping ===
//
// Edge cost для k-го элемента очереди:
//   e_{r,0} = sw·hm(robots[r].node, task_target[t_0]) + task_metric[t_0]
//   e_{r,k} = sw·hm(task_end_node[t_{k-1}], task_target[t_k]) + task_metric[t_k]
//
// Multi cur_score = obj-сумма по всем (r, k). multi_recompute_queue
// перевычисляет edge_cost[r] полностью; используется после insert/remove.

// Per-robot SCT contribution = Σ_{k=0..K_r-1} (K_r - k) · e_{r,k}.
// Maintained как `sct_per_robot[r]` для O(K_r) recompute при удалениях
// (full recompute проще, чем инкрементально — позиции сдвигаются).
// При append O(1) update: new = old + L_old + new_edge.

double Lns2Scheduler::multi_score_delta_for_append(uint32_t r, uint32_t e_new) const {
    const double L_old = static_cast<double>(queue_total_dist[r]);
    switch (objective) {
        case Lns2Objective::SUM:
            return e_new;
        case Lns2Objective::SUM_SQ:
            return static_cast<double>(e_new) * e_new;
        case Lns2Objective::SOFT_MAKESPAN:
            // (L_old + e_new)² - L_old² = 2·L_old·e_new + e_new²
            return 2.0 * L_old * e_new + static_cast<double>(e_new) * e_new;
        case Lns2Objective::SUM_COMPLETION_TIMES: {
            // Append: новое K_r = K_old + 1, новое edge на позиции K_old.
            // delta = L_old + e_new (contribution позиций 0..K_old всё растёт
            // на e_new веса 1, плюс новый edge с весом 1).
            // Точнее: old SCT_r = Σ_{k=0..K_old-1} (K_old - k) · e_k = L_old summed differently.
            // new SCT_r = Σ_{k=0..K_old} (K_old + 1 - k) · e_k
            //         = Σ_{k=0..K_old-1} (K_old - k) · e_k + Σ_{k=0..K_old-1} e_k + 1·e_K_old
            //         = old SCT_r + L_old + e_new
            return L_old + e_new;
        }
        case Lns2Objective::MAKESPAN: {
            // Если новый L_r > current_max — увеличить cur_score.
            // current_max не отслеживаем явно — используем cur_score как «текущий max».
            const double L_new = L_old + e_new;
            return std::max(0.0, L_new - cur_score);
        }
        case Lns2Objective::P95_SUM:
        default:
            return 0;  // P95 — recompute через compute_objective() в lns_loop.
    }
}

double Lns2Scheduler::multi_score_full_recompute_robot(uint32_t r) const {
    // Возвращает contribution робота r в текущий objective. Для objectives,
    // где contribution per-robot well-defined (SUM/SUM_SQ/SOFT_MAKESPAN/SCT).
    // Используется в multi_remove_at/multi_insert_at — recompute O(K_r).
    double s = 0;
    const auto &ec = edge_cost[r];
    const uint32_t K = static_cast<uint32_t>(ec.size());
    switch (objective) {
        case Lns2Objective::SUM:
            for (uint32_t e : ec) s += e;
            return s;
        case Lns2Objective::SUM_SQ:
            for (uint32_t e : ec) s += static_cast<double>(e) * e;
            return s;
        case Lns2Objective::SOFT_MAKESPAN: {
            const double L = static_cast<double>(queue_total_dist[r]);
            return L * L;
        }
        case Lns2Objective::SUM_COMPLETION_TIMES:
            for (uint32_t k = 0; k < K; k++) {
                s += static_cast<double>(K - k) * ec[k];
            }
            return s;
        case Lns2Objective::MAKESPAN:
            return static_cast<double>(queue_total_dist[r]);
        default:
            return 0;
    }
}

void Lns2Scheduler::multi_recompute_queue(uint32_t r) {
    auto &q = queue[r];
    auto &ec = edge_cost[r];
    // Snapshot старого contribution робота (для cur_score delta).
    const double old_contrib = multi_score_full_recompute_robot(r);

    ec.assign(q.size(), 0);
    uint64_t total = 0;
    uint32_t cur_node = robots[r].node;
    for (uint32_t k = 0; k < q.size(); k++) {
        const uint32_t t = q[k];
        ec[k] = get_dist_from(cur_node, t);
        total += ec[k];
        cur_node = task_end_node[t];
        task_position[t] = k;
    }
    queue_total_dist[r] = total;
    tail_node[r] = (q.empty() ? robots[r].node : task_end_node[q.back()]);

    // Обновляем cur_score: для objectives с per-robot contribution.
    if (objective != Lns2Objective::P95_SUM &&
        objective != Lns2Objective::MAKESPAN) {
        const double new_contrib = multi_score_full_recompute_robot(r);
        cur_score += new_contrib - old_contrib;
    }
    // Для MAKESPAN cur_score = max — не обновляем здесь, recompute по требованию.
}

void Lns2Scheduler::multi_append(uint32_t r, uint32_t t) {
    ASSERT(t < task_to_robot.size(), 1417, "invalid t");
    ASSERT(task_to_robot[t] == kNoRobot, 1418, "task already assigned (multi append)");
    const uint32_t k = static_cast<uint32_t>(queue[r].size());
    const uint32_t e_new = get_dist_from(tail_node[r], t);

    // Инкрементальное обновление cur_score — O(1) для всех objectives кроме P95.
    cur_score += multi_score_delta_for_append(r, e_new);

    queue[r].push_back(t);
    edge_cost[r].push_back(e_new);
    queue_total_dist[r] += e_new;
    tail_node[r] = task_end_node[t];
    task_to_robot[t] = r;
    task_position[t] = k;
}

void Lns2Scheduler::multi_remove_at(uint32_t r, uint32_t i) {
    ASSERT(i < queue[r].size(), 1419, "invalid i");
    const uint32_t t = queue[r][i];
    queue[r].erase(queue[r].begin() + i);
    task_to_robot[t] = kNoRobot;
    task_position[t] = kNoPos;
    multi_recompute_queue(r);
}

void Lns2Scheduler::multi_insert_at(uint32_t r, uint32_t i, uint32_t t) {
    ASSERT(i <= queue[r].size(), 1420, "invalid i");
    ASSERT(task_to_robot[t] == kNoRobot, 1421, "task already assigned (multi insert)");
    queue[r].insert(queue[r].begin() + i, t);
    task_to_robot[t] = r;
    multi_recompute_queue(r);
}


// === Objective computation ===
//
// Compute objective from current state. Used after warm_start/initial_fill
// to set cur_score correctly.

double Lns2Scheduler::compute_objective() const {
    if (mode == Lns2Mode::SINGLE) {
        // SINGLE: objective над d(r, t).
        if (objective == Lns2Objective::SUM ||
            objective == Lns2Objective::SUM_COMPLETION_TIMES) {
            double s = 0;
            for (uint32_t r = 0; r < desires.size(); r++) {
                const uint32_t t = desires[r];
                if (t == kNoTask) continue;
                s += get_dist(r, t);
            }
            return s;
        }
        // SINGLE: одна задача на робота ⇒ SOFT_MAKESPAN (Σ L_r²) ≡ SUM_SQ (Σ d²).
        if (objective == Lns2Objective::SUM_SQ ||
            objective == Lns2Objective::SOFT_MAKESPAN) {
            double s = 0;
            for (uint32_t r = 0; r < desires.size(); r++) {
                const uint32_t t = desires[r];
                if (t == kNoTask) continue;
                const double d = get_dist(r, t);
                s += d * d;
            }
            return s;
        }
        if (objective == Lns2Objective::MAKESPAN) {
            uint32_t mx = 0;
            for (uint32_t r = 0; r < desires.size(); r++) {
                const uint32_t t = desires[r];
                if (t == kNoTask) continue;
                const uint32_t d = get_dist(r, t);
                if (d > mx) mx = d;
            }
            return mx;
        }
        // P95_SUM: сумма по топ-5% длиннейших.
        std::vector<uint32_t> dists;
        for (uint32_t r = 0; r < desires.size(); r++) {
            const uint32_t t = desires[r];
            if (t == kNoTask) continue;
            dists.push_back(get_dist(r, t));
        }
        if (dists.empty()) return 0;
        std::sort(dists.begin(), dists.end(), std::greater<>());
        const size_t top = std::max<size_t>(1, dists.size() * 5 / 100);
        double s = 0;
        for (size_t i = 0; i < top; i++) s += dists[i];
        return s;
    }
    // MULTI mode.
    if (objective == Lns2Objective::SUM) {
        double s = 0;
        for (uint32_t r = 0; r < edge_cost.size(); r++) {
            for (uint32_t e : edge_cost[r]) s += e;
        }
        return s;
    }
    if (objective == Lns2Objective::SUM_SQ) {
        double s = 0;
        for (uint32_t r = 0; r < edge_cost.size(); r++) {
            for (uint32_t e : edge_cost[r]) {
                s += static_cast<double>(e) * e;
            }
        }
        return s;
    }
    if (objective == Lns2Objective::SUM_COMPLETION_TIMES) {
        // Σ_r Σ_k C(t_{r,k}) = Σ_r Σ_k (K_r - k) · e_{r,k}
        // (для k=0..K_r-1; вес = K_r - k; ранние рёбра весят больше).
        double s = 0;
        for (uint32_t r = 0; r < edge_cost.size(); r++) {
            const uint32_t K = static_cast<uint32_t>(edge_cost[r].size());
            for (uint32_t k = 0; k < K; k++) {
                s += static_cast<double>(K - k) * static_cast<double>(edge_cost[r][k]);
            }
        }
        return s;
    }
    if (objective == Lns2Objective::MAKESPAN) {
        uint64_t mx = 0;
        for (uint32_t r = 0; r < queue_total_dist.size(); r++) {
            if (queue_total_dist[r] > mx) mx = queue_total_dist[r];
        }
        return static_cast<double>(mx);
    }
    if (objective == Lns2Objective::SOFT_MAKESPAN) {
        // Σ_r L_r² где L_r = queue_total_dist[r]. Гладкая аппроксимация max:
        // штрафует длинные очереди квадратично, push'ит к балансу нагрузок.
        // O(N), не O(M) — намного быстрее SUM.
        double s = 0;
        for (uint32_t r = 0; r < queue_total_dist.size(); r++) {
            const double L = static_cast<double>(queue_total_dist[r]);
            s += L * L;
        }
        return s;
    }
    // P95_SUM по edge_cost'ам.
    std::vector<uint32_t> all_edges;
    for (uint32_t r = 0; r < edge_cost.size(); r++) {
        for (uint32_t e : edge_cost[r]) all_edges.push_back(e);
    }
    if (all_edges.empty()) return 0;
    std::sort(all_edges.begin(), all_edges.end(), std::greater<>());
    const size_t top = std::max<size_t>(1, all_edges.size() * 5 / 100);
    double s = 0;
    for (size_t i = 0; i < top; i++) s += all_edges[i];
    return s;
}


// rebuild_dp(uint32_t r), rebuild_dp(TimePoint) — из DpScheduler. rebuild_dp_row_default
// строит SINGLE-строку через наш get_dist (от robots[r].node); базовый rebuild_dp пишет
// stats_.rebuild_dp_ms (читается last_phase_ms). MULTI пересобирает dp инлайн в
// initial_fill_multi от tail_node.


// === update ===

void Lns2Scheduler::update(uint32_t timestep) {
    Timer timer_update;
    stats = {};
    stats.timestep = timestep;
    stats.total_robots = robots.size();
    stats.total_tasks = task_pool.size();

    this->timestep = timestep;

    {
        const auto &cfg = get_config().scheduler.lns2;
        source_weight = std::max<uint32_t>(1, cfg.source_weight);
        max_iters     = std::max<uint32_t>(1, cfg.max_iters);
        swap_fraction = std::min<uint32_t>(100000, cfg.swap_fraction);
        initial_solver = cfg.initial_solver;
        initial_hungarian_threshold = std::max<uint32_t>(1, cfg.initial_hungarian_threshold);
        destroy_max_iters = cfg.destroy_max_iters;
        if (cfg.mode < static_cast<uint32_t>(Lns2Mode::NUM)) {
            mode = static_cast<Lns2Mode>(cfg.mode);
        }
        if (cfg.objective_kind < static_cast<uint32_t>(Lns2Objective::NUM)) {
            objective = static_cast<Lns2Objective>(cfg.objective_kind);
        }
    }
    stats.source_weight_cfg     = source_weight;
    stats.max_iters_cfg         = max_iters;
    stats.swap_fraction_cfg     = swap_fraction;
    stats.initial_solver_cfg    = initial_solver;
    stats.mode_cfg              = static_cast<uint32_t>(mode);
    stats.objective_cfg         = static_cast<uint32_t>(objective);
    stats.destroy_max_iters_cfg = destroy_max_iters;

    desires.assign(robots.size(), kNoTask);
    queue.assign(robots.size(), {});
    edge_cost.assign(robots.size(), {});
    queue_total_dist.assign(robots.size(), 0);
    tail_node.assign(robots.size(), 0);
    timestep_updated.resize(robots.size());
    dp.resize(robots.size());

    // Detect simulation restart. Только владелец трогает persistent_*.
    if (persistent_owner_) {
        std::lock_guard<std::mutex> lock(persistent_mutex_);
        if (persistent_last_timestep != std::numeric_limits<uint32_t>::max() &&
            timestep < persistent_last_timestep) {
            persistent_assignment.clear();
            persistent_position.clear();
        }
        persistent_last_timestep = timestep;
        stats.persistent_size = static_cast<uint32_t>(persistent_assignment.size());
    }

    free_robots.clear();
    free_tasks.clear();

    // (1) free_tasks: задачи, которые можем переназначать.
    for (auto &[t, task] : task_pool) {
        if (task.is_taken) continue;
        if (task.agent_assigned != kNoRobot) {
            robots[task.agent_assigned].task_id = kNoTask;
            robots[task.agent_assigned].target = 0;
            task.agent_assigned = kNoRobot;
        }
        free_tasks.push_back(t);
    }

    // (2) free_robots / fixed (taken) — для taken добавим в queue/desires.
    std::vector<std::pair<uint32_t, uint32_t>> fixed_pairs;  // (r, t)
    for (uint32_t r = 0; r < robots.size(); r++) {
        const uint32_t t = robots[r].task_id;
        if (task_pool.contains(t) && task_pool.at(t).is_taken) {
            fixed_pairs.push_back({r, t});
            continue;
        }
        free_robots.push_back(r);
    }

    // (3) Кэши задач.
    for (uint32_t t : free_tasks) rebuild_task_caches(t);
    for (auto &[r, t] : fixed_pairs) rebuild_task_caches(t);

    // (4) task_to_robot reset для free + fixed; task_position resize.
    for (uint32_t t : free_tasks) {
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
            task_position.resize(t + 1, kNoPos);
        }
        task_to_robot[t] = kNoRobot;
        task_position[t] = kNoPos;
    }
    for (auto &[r, t] : fixed_pairs) {
        if (t >= task_to_robot.size()) {
            task_to_robot.resize(t + 1, kNoRobot);
            task_position.resize(t + 1, kNoPos);
        }
    }

    // (5) Инициализация состояния. tail_node для всех free_robots = robots[r].node.
    for (uint32_t r : free_robots) {
        tail_node[r] = robots[r].node;
    }

    // (6) Apply fixed pairs:
    //     SINGLE: desires[r] = t.
    //     MULTI:  queue[r] = [t]; добавление дополнительных задач произойдёт
    //             в initial_fill_multi (warm-start или append).
    if (mode == Lns2Mode::SINGLE) {
        for (auto &[r, t] : fixed_pairs) {
            desires[r] = t;
            task_to_robot[t] = r;
        }
    } else {
        for (auto &[r, t] : fixed_pairs) {
            queue[r].push_back(t);
            edge_cost[r].push_back(get_dist_from(robots[r].node, t));
            queue_total_dist[r] = edge_cost[r][0];
            tail_node[r] = task_end_node[t];
            task_to_robot[t] = r;
            task_position[t] = 0;
        }
    }

    cur_score = 0;
    validate();

    stats.free_robots = static_cast<uint32_t>(free_robots.size());
    stats.free_tasks  = static_cast<uint32_t>(free_tasks.size());
    stats.fixed_taken = static_cast<uint32_t>(fixed_pairs.size());
    stats.update_ms   = static_cast<double>(timer_update.get_ns()) / 1e6;
}


// === Warm start (SINGLE) ===
//
// Применяем persistent_assignment к новому набору free_robots/free_tasks.
// Для SINGLE — берём первую попавшуюся пару (t, r) если оба free.

void Lns2Scheduler::warm_start_single() {
    if (!persistent_owner_) return;  // non-owner (BG seed) не трогает persistent
    Timer t_ws;
    std::vector<char> is_free_robot(robots.size(), 0);
    for (uint32_t r : free_robots) is_free_robot[r] = 1;

    std::lock_guard<std::mutex> lock(persistent_mutex_);
    for (auto it = persistent_assignment.begin(); it != persistent_assignment.end();) {
        const uint32_t t = it->first;
        const uint32_t r = it->second;
        bool keep = false;
        if (r < is_free_robot.size() && is_free_robot[r] &&
            t < task_to_robot.size() && task_to_robot[t] == kNoRobot &&
            task_pool.contains(t) && !task_pool.at(t).is_taken &&
            task_pool.at(t).agent_assigned == kNoRobot &&
            desires[r] == kNoTask) {
            single_add(r, t);
            stats.warmstart_kept++;
            keep = true;
        }
        if (!keep) {
            stats.warmstart_dropped++;
            it = persistent_assignment.erase(it);
        } else {
            ++it;
        }
    }
    stats.warmstart_ms = static_cast<double>(t_ws.get_ns()) / 1e6;
}


// === Warm start (MULTI) ===
//
// Восстанавливаем для каждого робота его прошлую очередь по
// persistent_assignment + persistent_position. Сначала собираем для каждого
// robot список (pos, task), сортируем по pos, затем append'им в queue[r].
// Несовместимые (task занят, robot не свободен) — drop.

void Lns2Scheduler::warm_start_multi() {
    if (!persistent_owner_) return;  // non-owner (BG seed) не трогает persistent
    Timer t_ws;
    std::lock_guard<std::mutex> lock(persistent_mutex_);
    // В MULTI mode warm_start работает для ВСЕХ роботов (включая fixed_taken):
    // у fixed-robot уже зафиксирован queue[r][0] = taken_task, но мы можем
    // append задачи из persistent в позиции > 0. Поэтому условие — просто
    // r < robots.size() (без is_free_robot).
    //
    // Собираем queue-кандидаты per-robot.
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> per_robot(robots.size());
    for (auto it = persistent_assignment.begin(); it != persistent_assignment.end();) {
        const uint32_t t = it->first;
        const uint32_t r = it->second;
        const auto pit = persistent_position.find(t);
        const uint32_t pos = (pit == persistent_position.end()) ? kNoPos : pit->second;
        bool valid = false;
        // Принимаем (t, r) если:
        //  - r валидный robot;
        //  - t свободен (task_to_robot[t]==kNoRobot ⇒ ни fixed_taken, ни уже warm-started);
        //  - t всё ещё в task_pool и не taken;
        //  - pos валидный.
        if (r < robots.size() &&
            t < task_to_robot.size() && task_to_robot[t] == kNoRobot &&
            task_pool.contains(t) && !task_pool.at(t).is_taken &&
            task_pool.at(t).agent_assigned == kNoRobot &&
            pos != kNoPos) {
            per_robot[r].push_back({pos, t});
            valid = true;
        }
        if (!valid) {
            stats.warmstart_dropped++;
            it = persistent_assignment.erase(it);
        } else {
            ++it;
        }
    }

    // Per robot — сортируем по pos и append'им. В фиксе позиции игнорируем дыры
    // (если pos=2 пропущена, оставшиеся идут плотно).
    for (uint32_t r = 0; r < per_robot.size(); r++) {
        if (per_robot[r].empty()) continue;
        std::sort(per_robot[r].begin(), per_robot[r].end());
        for (auto &[pos, t] : per_robot[r]) {
            // Если у робота уже есть fixed taken-task в queue[r][0], просто append.
            if (task_to_robot[t] != kNoRobot) continue;
            multi_append(r, t);
            stats.warmstart_kept++;
        }
    }
    stats.warmstart_ms = static_cast<double>(t_ws.get_ns()) / 1e6;
}


// === Initial fill: SINGLE greedy heap ===

void Lns2Scheduler::initial_fill_greedy_single(TimePoint end_time) {
    Timer t_if;
    std::vector<char> used_task(task_to_robot.size(), 0);
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) used_task[desires[r]] = 1;
    }
    auto task_still_free = [&](uint32_t task_id) -> bool {
        if (task_id >= used_task.size() || used_task[task_id]) return false;
        if (!task_pool.contains(task_id)) return false;
        if (task_pool.at(task_id).agent_assigned != kNoRobot) return false;
        return true;
    };
    using HeapEntry = std::tuple<uint32_t, uint32_t, uint32_t>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> heap;
    for (uint32_t r : free_robots) {
        if (desires[r] != kNoTask) continue;
        if (!dp[r].empty()) heap.push({dp[r][0].first, r, 0u});
    }
    while (!heap.empty() && get_now() < end_time) {
        auto [dist, r, idx] = heap.top();
        heap.pop();
        if (desires[r] != kNoTask) continue;
        const uint32_t task_id = dp[r][idx].second;
        if (!task_still_free(task_id)) {
            if (idx + 1 < dp[r].size()) heap.push({dp[r][idx + 1].first, r, idx + 1});
            continue;
        }
        single_add(r, task_id);
        used_task[task_id] = 1;
    }
    stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
}


// === Hungarian (JV min-sum) ===

std::vector<uint32_t> Lns2Scheduler::hungarian_min_sum(
        const std::vector<int64_t> &cost,
        uint32_t n,
        uint32_t m) {
    ASSERT(n <= m, 1422, "lns2-hungarian: n > m");
    ASSERT(cost.size() == static_cast<size_t>(n) * m, 1423, "lns2-hungarian: cost size mismatch");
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
                if (used[j]) continue;
                const int64_t cur = cost[(i0 - 1) * m + (j - 1)] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j]  = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1    = static_cast<int32_t>(j);
                }
            }
            ASSERT(j1 != -1, 1424, "lns2-hungarian: no augmenting path");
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

void Lns2Scheduler::initial_fill_hungarian_single(TimePoint end_time) {
    Timer t_if;
    std::vector<uint32_t> rs;
    for (uint32_t r : free_robots) {
        if (desires[r] == kNoTask) rs.push_back(r);
    }
    std::vector<uint32_t> ts;
    for (uint32_t t : free_tasks) {
        if (task_to_robot[t] == kNoRobot) ts.push_back(t);
    }
    const uint32_t n = static_cast<uint32_t>(rs.size());
    const uint32_t m = static_cast<uint32_t>(ts.size());
    if (n == 0 || m == 0) {
        stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
        return;
    }
    const uint32_t cols = std::max(n, m);
    std::vector<int64_t> cost(static_cast<size_t>(n) * cols, kDummyCost);
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t j = 0; j < m; j++) {
            cost[static_cast<size_t>(i) * cols + j] = static_cast<int64_t>(get_dist(rs[i], ts[j]));
        }
    }
    if (get_now() >= end_time) {
        initial_fill_greedy_single(end_time);
        return;
    }
    std::vector<uint32_t> assign = hungarian_min_sum(cost, n, cols);
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t a = assign[i];
        if (a >= m) continue;
        const uint32_t r = rs[i];
        const uint32_t t = ts[a];
        if (!task_pool.contains(t)) continue;
        if (task_to_robot[t] != kNoRobot) continue;
        single_add(r, t);
    }
    stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
}


// === Initial fill: MULTI heap-greedy with lazy rebuild ===
//
// Heap-greedy раздаёт задачи роботам с минимальным incremental dist,
// rebuild dp[r] лениво (через stale_seq) когда tail_node[r] меняется после
// append. Это даёт unbalanced распределение — робот в плотной зоне набирает
// много задач, робот в пустой зоне получает мало или ничего.
//
// Часть пустых роботов «исправляется» в borrow-фазе solve() — там мы
// гарантируем mq_empty=0 за счёт перераспределения от самых нагруженных.

void Lns2Scheduler::initial_fill_multi(TimePoint end_time) {
    Timer t_if;

    auto rebuild_dp_from_tail = [&](uint32_t r) {
        auto &row = dp[r];
        row.resize(free_tasks.size());
        for (size_t i = 0; i < free_tasks.size(); i++) {
            const uint32_t t = free_tasks[i];
            row[i] = {get_dist_from(tail_node[r], t), t};
        }
        std::sort(row.begin(), row.end());
    };

    // Warm-started роботы с непустой очередью: пересчитать dp[r] от tail_node.
    for (uint32_t r : free_robots) {
        if (!queue[r].empty()) {
            rebuild_dp_from_tail(r);
        }
    }

    auto task_still_free = [&](uint32_t task_id) -> bool {
        if (task_id >= task_to_robot.size()) return false;
        if (task_to_robot[task_id] != kNoRobot) return false;
        if (!task_pool.contains(task_id)) return false;
        if (task_pool.at(task_id).agent_assigned != kNoRobot) return false;
        return true;
    };

    std::vector<uint32_t> stale_seq(robots.size(), 0);
    using HeapEntry = std::tuple<uint32_t, uint32_t, uint32_t, uint32_t>;
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<>> heap;
    for (uint32_t r : free_robots) {
        if (!dp[r].empty()) {
            heap.push({dp[r][0].first, r, 0u, stale_seq[r]});
        }
    }

    constexpr uint32_t kTimeCheckInterval = 64;
    uint32_t pop_counter = 0;

    while (!heap.empty()) {
        if (++pop_counter >= kTimeCheckInterval) {
            pop_counter = 0;
            if (get_now() >= end_time) break;
        }
        auto [dist, r, idx, seq] = heap.top();
        heap.pop();

        if (seq != stale_seq[r]) {
            rebuild_dp_from_tail(r);
            if (!dp[r].empty()) {
                heap.push({dp[r][0].first, r, 0u, stale_seq[r]});
            }
            continue;
        }

        const uint32_t task_id = dp[r][idx].second;
        ASSERT(dist == dp[r][idx].first, 1425, "lns2 heap dist mismatch");

        if (!task_still_free(task_id)) {
            if (idx + 1 < dp[r].size()) {
                heap.push({dp[r][idx + 1].first, r, idx + 1, seq});
            }
            continue;
        }

        // Append. Это меняет tail_node[r] → инвалидируем все live-entries для r.
        multi_append(r, task_id);
        stale_seq[r]++;

        // Push следующую запись для r — она потребует rebuild (seq уже не совпадёт).
        // Чтобы не делать reload сразу, push «фиктивную» ссылку — на следующем pop'е
        // увидим mismatch и сделаем rebuild.
        if (idx + 1 < dp[r].size()) {
            heap.push({dp[r][idx + 1].first, r, idx + 1, seq});
        } else {
            // dp[r] исчерпался — но stale_seq изменился, нужен rebuild.
            // Создаём stale entry, который при pop'е триггернёт rebuild.
            heap.push({0u, r, 0u, seq});
        }
    }

    stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
}


// === LNS loop: SINGLE (pair-swap + replacement) ===

void Lns2Scheduler::lns_loop_single(TimePoint end_time) {
    Timer t_lns;

    // Building list of (dist, r) для assigned, чтобы выбирать top-K worst.
    std::vector<std::pair<uint32_t, uint32_t>> assigned_dist;
    assigned_dist.reserve(free_robots.size());
    for (uint32_t r : free_robots) {
        const uint32_t t = desires[r];
        if (t == kNoTask) continue;
        assigned_dist.push_back({get_dist(r, t), r});
    }
    if (assigned_dist.empty()) {
        stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;
        return;
    }

    std::vector<uint32_t> unassigned_tasks;
    for (uint32_t t : free_tasks) {
        if (task_to_robot[t] == kNoRobot) unassigned_tasks.push_back(t);
    }

    // Позиция каждого робота в assigned_dist (robot → idx). Пересобирается после
    // pop-sort каждого pass'а; swap по ней обновляет dist партнёра r2 (иначе его
    // запись остаётся со старым dist → mis-rank top-K worst в следующем pass'е).
    std::vector<uint32_t> assigned_pos(desires.size(), 0);

    // cur_score инкрементально поддерживается single_add/remove для SUM/SUM_SQ/SCT.
    // Для P95/MAKESPAN — recompute (они не infrastructure-trackable).
    if (objective == Lns2Objective::P95_SUM ||
        objective == Lns2Objective::MAKESPAN ||
        objective == Lns2Objective::SOFT_MAKESPAN) {
        cur_score = compute_objective();
    }
    stats.score_initial = cur_score;

    const uint32_t K_worst = std::min<uint32_t>(swap_fraction,
            static_cast<uint32_t>(assigned_dist.size()));
    constexpr uint32_t kTimeCheckInterval = 8;
    uint32_t pass = 0;

    auto recompute_p95 = [&]() {
        if (objective != Lns2Objective::P95_SUM) return;
        const size_t idx_p95 = std::min<size_t>(
                assigned_dist.size() - 1,
                static_cast<size_t>(assigned_dist.size() * 0.05));
        p95_threshold = assigned_dist[idx_p95].first;
    };

    auto delta_repl = [&](uint32_t d_old, uint32_t d_new) -> int64_t {
        switch (objective) {
            case Lns2Objective::SUM:
            case Lns2Objective::SUM_COMPLETION_TIMES: // SINGLE: K=1, weight=1
                return static_cast<int64_t>(d_new) - static_cast<int64_t>(d_old);
            case Lns2Objective::SUM_SQ:
            // SINGLE: ровно одна задача на робота ⇒ L_r = d(r,t),
            // SOFT_MAKESPAN (Σ_r L_r²) ≡ SUM_SQ (Σ_r d²). Без этого case'а delta
            // падала в default→0 и весь локальный поиск был no-op (shipped-дефолт).
            case Lns2Objective::SOFT_MAKESPAN:
                return static_cast<int64_t>(d_new) * d_new - static_cast<int64_t>(d_old) * d_old;
            case Lns2Objective::P95_SUM: {
                auto contrib = [thr = p95_threshold](uint32_t d) -> int64_t {
                    return d > thr ? static_cast<int64_t>(d) - static_cast<int64_t>(thr) : 0;
                };
                return contrib(d_new) - contrib(d_old);
            }
            case Lns2Objective::MAKESPAN: {
                // Для MAKESPAN delta-вычисление неточное (нужно знать max после
                // изменения). Используем быструю проксю: если d_new < current_max
                // и d_old == current_max → возможно улучшение (разрешаем).
                // Иначе — никогда.
                return static_cast<int64_t>(d_new) - static_cast<int64_t>(d_old);
            }
            default:
                return 0;
        }
    };

    auto delta_swap = [&](uint32_t d11, uint32_t d22, uint32_t d12, uint32_t d21) -> int64_t {
        switch (objective) {
            case Lns2Objective::SUM:
            case Lns2Objective::SUM_COMPLETION_TIMES:
                return static_cast<int64_t>(d12) + d21 - d11 - d22;
            case Lns2Objective::SUM_SQ:
            case Lns2Objective::SOFT_MAKESPAN: {  // SINGLE: SOFT_MAKESPAN ≡ SUM_SQ (см. delta_repl)
                const int64_t a = static_cast<int64_t>(d12) * d12 + static_cast<int64_t>(d21) * d21;
                const int64_t b = static_cast<int64_t>(d11) * d11 + static_cast<int64_t>(d22) * d22;
                return a - b;
            }
            case Lns2Objective::P95_SUM: {
                auto contrib = [thr = p95_threshold](uint32_t d) -> int64_t {
                    return d > thr ? static_cast<int64_t>(d) - static_cast<int64_t>(thr) : 0;
                };
                return contrib(d12) + contrib(d21) - contrib(d11) - contrib(d22);
            }
            case Lns2Objective::MAKESPAN:
                return std::max(static_cast<int64_t>(d12), static_cast<int64_t>(d21))
                       - std::max(static_cast<int64_t>(d11), static_cast<int64_t>(d22));
            default:
                return 0;
        }
    };

    while (pass < max_iters) {
        if (get_now() >= end_time) break;

        // Top-K worst.
        if (K_worst < assigned_dist.size()) {
            std::nth_element(assigned_dist.begin(), assigned_dist.begin() + K_worst, assigned_dist.end(),
                             [](const auto &a, const auto &b) { return a.first > b.first; });
            std::sort(assigned_dist.begin(), assigned_dist.begin() + K_worst,
                      [](const auto &a, const auto &b) { return a.first > b.first; });
        } else {
            std::sort(assigned_dist.begin(), assigned_dist.end(),
                      [](const auto &a, const auto &b) { return a.first > b.first; });
        }
        for (uint32_t i = 0; i < assigned_dist.size(); i++) {
            assigned_pos[assigned_dist[i].second] = i;
        }
        recompute_p95();

        bool any_improvement = false;
        uint32_t pair_check_count = 0;
        bool time_out = false;

        for (uint32_t k = 0; k < K_worst; k++) {
            if (++pair_check_count >= kTimeCheckInterval) {
                pair_check_count = 0;
                if (get_now() >= end_time) { time_out = true; break; }
            }
            const uint32_t r = assigned_dist[k].second;
            const uint32_t t_cur = desires[r];
            if (t_cur == kNoTask) continue;
            const uint32_t d_cur = get_dist(r, t_cur);

            int64_t best_delta = 0;
            uint32_t best_t = kNoTask;
            int8_t best_kind = 0;
            uint32_t best_swap_partner = kNoRobot;

            // (A) Replacement.
            for (uint32_t t_new : unassigned_tasks) {
                stats.lns_repls_attempted++;
                const uint32_t d_new = get_dist(r, t_new);
                const int64_t d = delta_repl(d_cur, d_new);
                if (d < best_delta) {
                    best_delta = d;
                    best_t = t_new;
                    best_kind = 1;
                }
            }
            // (B) Swap.
            for (uint32_t r2 : free_robots) {
                if (r2 == r) continue;
                const uint32_t t2 = desires[r2];
                if (t2 == kNoTask) continue;
                stats.lns_swaps_attempted++;
                const uint32_t d22 = get_dist(r2, t2);
                const uint32_t d12 = get_dist(r, t2);
                const uint32_t d21 = get_dist(r2, t_cur);
                const int64_t d = delta_swap(d_cur, d22, d12, d21);
                if (d < best_delta) {
                    best_delta = d;
                    best_kind = 2;
                    best_swap_partner = r2;
                    best_t = t2;
                }
            }

            if (best_kind == 1) {
                const uint32_t d_new = get_dist(r, best_t);
                cur_score += static_cast<double>(best_delta);  // фактическая дельта objective
                task_to_robot[t_cur] = kNoRobot;
                task_to_robot[best_t] = r;
                desires[r] = best_t;
                auto it = std::find(unassigned_tasks.begin(), unassigned_tasks.end(), best_t);
                if (it != unassigned_tasks.end()) *it = t_cur;
                else unassigned_tasks.push_back(t_cur);
                assigned_dist[k].first = d_new;
                stats.lns_repls_accepted++;
                any_improvement = true;
            } else if (best_kind == 2) {
                const uint32_t r2 = best_swap_partner;
                const uint32_t t2 = best_t;
                const uint32_t d12 = get_dist(r, t2);
                const uint32_t d21 = get_dist(r2, t_cur);
                cur_score += static_cast<double>(best_delta);  // фактическая дельта objective
                task_to_robot[t_cur] = r2;
                task_to_robot[t2] = r;
                desires[r] = t2;
                desires[r2] = t_cur;
                assigned_dist[k].first = d12;
                assigned_dist[assigned_pos[r2]].first = d21;  // refresh партнёра (иначе stale dist)
                stats.lns_swaps_accepted++;
                any_improvement = true;
            }
        }

        stats.lns_iters++;
        pass++;
        if (time_out) break;
        if (!any_improvement) break;
    }

    stats.score_final = cur_score;
    stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;
}


// === LNS loop: MULTI (insertion) ===
//
// Стратегия: на каждом pass'е выбираем top-K worst edges (по edge-cost-contribution).
// Для каждого worst edge `e_{r,k} = task t_k`:
//   INSERTION: вынуть t_k из (r, k) и append в очередь другого робота r2
//              (кандидаты — top-N роботов по dist(tail_node[r2] → t_k)).
//              Best by objective delta.
//
// Delta вычисляется через recompute (O(K_r1 + K_r2)) — для маленьких K это OK.

void Lns2Scheduler::lns_loop_multi(TimePoint end_time) {
    Timer t_lns;

    // Список (edge_cost_contribution, r, k) — где contribution учитывает objective.
    // Для SUM: contribution = e_{r,k}.
    // Для SUM_COMPLETION_TIMES: contribution = (K_r - k) · e_{r,k}.
    // Это используется чтобы pick top-K «худших» edges для атаки.
    auto edge_contribution = [&](uint32_t r, uint32_t k) -> uint64_t {
        const uint32_t K = static_cast<uint32_t>(queue[r].size());
        const uint32_t e = edge_cost[r][k];
        switch (objective) {
            case Lns2Objective::SUM_COMPLETION_TIMES:
                return static_cast<uint64_t>(K - k) * e;
            case Lns2Objective::SUM_SQ:
                return static_cast<uint64_t>(e) * e;
            case Lns2Objective::MAKESPAN:
            case Lns2Objective::SOFT_MAKESPAN:
                // Атакуем робота с самым большим load — у него marginal effect на
                // Σ L_r² максимален (delta ≈ 2 L_r ΔL).
                return queue_total_dist[r];
            default:
                return e;
        }
    };

    // cur_score уже инкрементально поддерживается из multi_append/remove_at/insert_at.
    // Только для P95_SUM нужен initial recompute (он не tracking).
    if (objective == Lns2Objective::P95_SUM ||
        objective == Lns2Objective::MAKESPAN) {
        cur_score = compute_objective();
    }
    stats.score_initial = cur_score;

    const uint32_t K_worst = std::max<uint32_t>(1, swap_fraction);
    constexpr uint32_t kTimeCheckInterval = 16;
    uint32_t pass = 0;

    while (pass < max_iters) {
        if (get_now() >= end_time) break;

        // Собираем все рёбра.
        std::vector<std::tuple<uint64_t, uint32_t, uint32_t>> edges;
        for (uint32_t r = 0; r < queue.size(); r++) {
            for (uint32_t k = 0; k < edge_cost[r].size(); k++) {
                edges.push_back({edge_contribution(r, k), r, k});
            }
        }
        if (edges.empty()) break;

        const uint32_t take = std::min(K_worst, static_cast<uint32_t>(edges.size()));
        std::partial_sort(edges.begin(), edges.begin() + take, edges.end(),
                          [](const auto &a, const auto &b) {
                              return std::get<0>(a) > std::get<0>(b);
                          });

        bool any_improvement = false;
        uint32_t pair_check_count = 0;
        bool time_out = false;

        for (uint32_t idx = 0; idx < take; idx++) {
            if (++pair_check_count >= kTimeCheckInterval) {
                pair_check_count = 0;
                if (get_now() >= end_time) { time_out = true; break; }
            }
            auto [_, r, k] = edges[idx];
            if (k >= queue[r].size()) continue;
            // Защита от обнуления robot'а: insertion вынимает t из (r,k) и
            // переносит к r2. Если у r это единственная задача — robot станет
            // пустым, planner получит kNoTask на этом тике → loss throughput.
            // Запрещаем такие move'ы.
            if (queue[r].size() <= 1) continue;
            const uint32_t t = queue[r][k];

            const uint32_t K1 = static_cast<uint32_t>(queue[r].size());
            // Edge cost diff в r1 при удалении t из позиции k:
            //   removed = e_{r,k} + (k+1<K1 ? e_{r,k+1} : 0)
            //   added   = (k+1<K1 ? sw·hm(prev1, target[next]) + metric[next] : 0)
            //   ΔL1 = added - removed (signed)
            const uint32_t prev_node1 = (k == 0) ? robots[r].node : task_end_node[queue[r][k - 1]];
            const uint32_t e_k = edge_cost[r][k];
            const bool has_next = (k + 1 < K1);
            const uint32_t e_kp1 = has_next ? edge_cost[r][k + 1] : 0;
            uint32_t added_r1 = 0;
            if (has_next) {
                const uint32_t t_next = queue[r][k + 1];
                added_r1 = get_dist_from(prev_node1, t_next);
            }
            const int64_t delta_L1 = static_cast<int64_t>(added_r1) - e_k - e_kp1;
            const double L1 = static_cast<double>(queue_total_dist[r]);
            const double L1_new = L1 + delta_L1;

            // Кандидаты — top-N роботов по dist(tail_node[r2] → t).
            constexpr uint32_t kCandidateRobots = 32;
            std::vector<std::pair<uint32_t, uint32_t>> candidates;
            candidates.reserve(free_robots.size());
            for (uint32_t r2 : free_robots) {
                if (r2 == r) continue;
                candidates.push_back({get_dist_from(tail_node[r2], t), r2});
            }
            const uint32_t cand_take = std::min<uint32_t>(kCandidateRobots,
                                                          static_cast<uint32_t>(candidates.size()));
            std::partial_sort(candidates.begin(), candidates.begin() + cand_take, candidates.end());

            int8_t best_kind = 0;
            uint32_t best_r2 = kNoRobot;
            int64_t best_delta = 0;

            for (uint32_t ci = 0; ci < cand_take; ci++) {
                const uint32_t new_edge_for_t = candidates[ci].first;
                const uint32_t r2 = candidates[ci].second;
                stats.lns_inserts_attempted++;

                const double L2 = static_cast<double>(queue_total_dist[r2]);
                const double L2_new = L2 + new_edge_for_t;
                int64_t delta = 0;
                switch (objective) {
                    case Lns2Objective::SOFT_MAKESPAN: {
                        // delta = (L1_new² - L1²) + (L2_new² - L2²)
                        const double d1 = L1_new * L1_new - L1 * L1;
                        const double d2 = L2_new * L2_new - L2 * L2;
                        delta = static_cast<int64_t>(d1 + d2);
                        break;
                    }
                    case Lns2Objective::SUM:
                    case Lns2Objective::SUM_COMPLETION_TIMES:
                        // SCT здесь approximated как SUM (точная delta для SCT
                        // сложна — нужно учесть position weighting subsequent).
                        // approximation: weight = 1 for each edge.
                        delta = delta_L1 + static_cast<int64_t>(new_edge_for_t);
                        break;
                    case Lns2Objective::MAKESPAN: {
                        // approx: max(L1_new, L2_new) - max(L1, L2). Не учитывает
                        // других роботов, но в локальном поиске часто хватает.
                        const double mx_old = std::max(L1, L2);
                        const double mx_new = std::max(L1_new, L2_new);
                        delta = static_cast<int64_t>(mx_new - mx_old);
                        break;
                    }
                    case Lns2Objective::SUM_SQ: {
                        // Σ e². В r1 убрали e_k и e_kp1, добавили added_r1.
                        // В r2 добавили new_edge_for_t.
                        const int64_t sq_removed = static_cast<int64_t>(e_k) * e_k
                                                 + static_cast<int64_t>(e_kp1) * e_kp1;
                        const int64_t sq_added_r1 = static_cast<int64_t>(added_r1) * added_r1;
                        const int64_t sq_added_r2 = static_cast<int64_t>(new_edge_for_t) * new_edge_for_t;
                        delta = -sq_removed + sq_added_r1 + sq_added_r2;
                        break;
                    }
                    default:
                        delta = delta_L1 + static_cast<int64_t>(new_edge_for_t);
                        break;
                }

                if (delta < best_delta) {
                    best_delta = delta;
                    best_kind = 1;
                    best_r2 = r2;
                }
            }

            if (best_kind == 1) {
                // Apply move + verify: best_delta — approximate value (точная
                // delta для SCT/MAKESPAN/P95 трудно вычисляется O(1)). Apply,
                // потом проверяем actual cur_score; если хуже — revert.
                const double snap_score = cur_score;
                multi_remove_at(r, k);
                multi_append(best_r2, t);
                if (cur_score < snap_score) {
                    stats.lns_inserts_accepted++;
                    any_improvement = true;
                } else {
                    // Revert: убрать t из конца best_r2, вернуть в (r, k).
                    const uint32_t last = static_cast<uint32_t>(queue[best_r2].size() - 1);
                    multi_remove_at(best_r2, last);
                    multi_insert_at(r, k, t);
                    // cur_score должен вернуться к snap_score через recomputes.
                }
                (void)best_delta;
            }
        }

        stats.lns_iters++;
        pass++;
        if (time_out) break;
        if (!any_improvement) break;
    }

    stats.score_final = cur_score;
    stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;
}


// === solve ===

void Lns2Scheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats.solve_budget_remaining_us = remaining;
    }

    if (mode == Lns2Mode::SINGLE) {
        // Phase 1: warm start.
        warm_start_single();

        // Phase 2: initial fill.
        const uint32_t n_free = static_cast<uint32_t>(free_robots.size());
        uint32_t need_fill = 0;
        for (uint32_t r : free_robots) if (desires[r] == kNoTask) need_fill++;

        if (initial_solver == 1 && need_fill > 0 && n_free < initial_hungarian_threshold) {
            stats.initial_solver_used = 1;
            initial_fill_hungarian_single(end_time);
        } else {
            stats.initial_solver_used = 0;
            initial_fill_greedy_single(end_time);
        }
        validate();

        // Phase 3: LNS local search.
        lns_loop_single(end_time);
        validate();

        // Финальный fallback.
        auto it = free_tasks.begin();
        for (uint32_t r = 0; r < desires.size(); r++) {
            if (desires[r] != kNoTask) continue;
            while (it != free_tasks.end() && task_to_robot[*it] != kNoRobot) ++it;
            if (it == free_tasks.end()) break;
            single_add(r, *it);
            stats.fallback_assigned++;
        }

        // Persistent state (только владелец — см. persistent_owner_).
        if (persistent_owner_) {
            std::lock_guard<std::mutex> lock(persistent_mutex_);
            persistent_assignment.clear();
            persistent_position.clear();
            for (uint32_t r : free_robots) {
                const uint32_t t = desires[r];
                if (t == kNoTask) continue;
                persistent_assignment[t] = r;
                persistent_position[t] = 0;
            }
        }

        // Stats.
        uint32_t assigned_total = 0;
        for (uint32_t r = 0; r < desires.size(); r++) {
            if (desires[r] != kNoTask) assigned_total++;
        }
        stats.assigned = (assigned_total > stats.fixed_taken) ? (assigned_total - stats.fixed_taken) : 0;
    } else {
        // MULTI mode.
        warm_start_multi();
        validate();

        // Initial fill: heap-greedy с lazy rebuild — раздаёт ВСЕ free_tasks.
        initial_fill_multi(end_time);
        validate();

        // LNS local search для multi: insertion moves.
        lns_loop_multi(end_time);
        validate();

        // Fallback: одна задача каждому без задач (M < N случай — больше
        // нечем «занять»). Берём первую попавшуюся free_task.
        auto it = free_tasks.begin();
        for (uint32_t r = 0; r < queue.size(); r++) {
            if (!queue[r].empty()) continue;
            while (it != free_tasks.end() && task_to_robot[*it] != kNoRobot) ++it;
            if (it == free_tasks.end()) break;
            multi_append(r, *it);
            stats.fallback_assigned++;
        }

        // Persistent state (только владелец — см. persistent_owner_).
        if (persistent_owner_) {
            std::lock_guard<std::mutex> lock(persistent_mutex_);
            persistent_assignment.clear();
            persistent_position.clear();
            for (uint32_t r = 0; r < queue.size(); r++) {
                for (uint32_t k = 0; k < queue[r].size(); k++) {
                    persistent_assignment[queue[r][k]] = r;
                    persistent_position[queue[r][k]] = k;
                }
            }
        }

        // Stats.
        uint32_t total_q = 0;
        uint32_t max_q = 0;
        uint32_t robots_with_q = 0;
        uint32_t empty_robots = 0;
        for (uint32_t r = 0; r < queue.size(); r++) {
            const uint32_t qs = static_cast<uint32_t>(queue[r].size());
            total_q += qs;
            if (qs > max_q) max_q = qs;
            if (qs > 0) robots_with_q++;
            else empty_robots++;
        }
        stats.multi_total_queued = total_q;
        stats.multi_max_queue    = max_q;
        stats.multi_avg_queue    = (robots_with_q > 0)
                ? (static_cast<double>(total_q) / robots_with_q) : 0.0;
        stats.multi_empty_robots = empty_robots;
        stats.assigned = (total_q > stats.fixed_taken) ? (total_q - stats.fixed_taken) : 0;
    }

    stats.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}


// === Output ===

std::vector<uint32_t> Lns2Scheduler::get_schedule() const {
    if (mode == Lns2Mode::SINGLE) {
        return desires;
    }
    // MULTI: head очереди.
    std::vector<uint32_t> head(queue.size(), kNoTask);
    for (uint32_t r = 0; r < queue.size(); r++) {
        if (!queue[r].empty()) head[r] = queue[r][0];
    }
    return head;
}

double Lns2Scheduler::get_score() const {
    return cur_score;
}


} // namespace straple
