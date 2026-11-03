#include <scheduler/lns/lns_scheduler.hpp>

#include "SharedEnv.h"
#include <scheduler/scheduler.hpp>
#include <bridge/shared_env_bridge_internal.hpp>
#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/map.hpp>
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
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <random>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>


namespace straple {
namespace {

constexpr uint32_t kUnreachablePenalty = 1'000'000;

} // namespace


// Class-static state.
std::unordered_map<uint32_t, uint32_t> LnsScheduler::persistent_assignment;
uint32_t LnsScheduler::persistent_last_timestep = std::numeric_limits<uint32_t>::max();
std::mutex LnsScheduler::persistent_mutex_;


void LnsScheduler::before_solve(const Request &request, TimePoint /*end_time*/) {
    // Кэшируем owner/refresh ДО update() (update'у нужен persistent_owner_ для
    // restart-detect, solve'у — для warm_start/persist). Базовый get_impl делает
    // prepare → before_solve → update → rebuild_dp → solve → finalize.
    refresh_signal_ = request.refresh_signal;
    persistent_owner_ = request.congestion_owner;
}


uint32_t LnsScheduler::get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) return kUnreachablePenalty;
    const uint32_t source = robots[r].node;
    const uint64_t dist_to_target = get_hm().get(source, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}


int64_t LnsScheduler::pair_contribution(uint32_t d) const {
    if (objective_kind == LnsObjective::SUM) {
        // SUM: вклад = d.
        return static_cast<int64_t>(d);
    }
    if (objective_kind == LnsObjective::SUM_SQ) {
        // SUM_SQ: вклад = d². Хранится в int64_t (d ≤ 1M ⟹ d² ≤ 10¹², fits).
        const int64_t v = static_cast<int64_t>(d);
        return v * v;
    }
    // P95_SUM: вклад = (d − threshold), только если d > p95_threshold. Та же
    // конвенция, что в obj_delta_repl/obj_delta_swap — иначе recompute_cur_score и
    // дельты считают в разных единицах и cur_score дрейфует (destroy/repair accept
    // и stats.score_final искажались).
    return (d > p95_threshold) ? static_cast<int64_t>(d) - static_cast<int64_t>(p95_threshold) : 0;
}


void LnsScheduler::recompute_cur_score() {
    // O(N): пройти все free_robots, для assigned добавить pair_contribution(d),
    // для unassigned — pair_contribution(kUnreachablePenalty) (penalty за пустое
    // назначение).
    cur_score = 0;
    for (uint32_t r : free_robots) {
        const uint32_t t = desires[r];
        const uint32_t d = (t == kNoTask) ? kUnreachablePenalty : get_dist(r, t);
        cur_score += static_cast<double>(pair_contribution(d));
    }
    if (congestion_active_) {
        cur_score += congestion_term(cong_);  // block_load ведётся инкрементально add/remove/ходами
    }
}


void LnsScheduler::remove(uint32_t r) {
    ASSERT(r < desires.size(), 904, "invalid r");
    const uint32_t t = desires[r];
    if (t == kNoTask) return;
    // cur_score: было pair(d_assigned), станет pair(kUnreachablePenalty) —
    // unassigned penalty. delta = pair(penalty) - pair(d).
    const uint32_t d = get_dist(r, t);
    cur_score += static_cast<double>(pair_contribution(kUnreachablePenalty))
               - static_cast<double>(pair_contribution(d));
    if (congestion_active_) {
        // Снятие маршрута (r,t): для его блоков Δ(load²)=−2·load+1, затем load−−.
        const std::vector<int32_t> &route = cong_route_blocks(cong_, r, t);
        int64_t acc = 0;
        for (const int32_t b : route) {
            acc += -2 * static_cast<int64_t>(cong_.block_load[b]) + 1;
            cong_.block_load[b] -= 1;
        }
        cur_score += congestion_weight_ * static_cast<double>(acc);
    }
    task_to_robot[t] = kNoRobot;
    desires[r] = kNoTask;
}


void LnsScheduler::add(uint32_t r, uint32_t t) {
    ASSERT(r < desires.size(), 905, "invalid r");
    ASSERT(t < task_to_robot.size(), 906, "invalid t");
    ASSERT(desires[r] == kNoTask, 907, "already have task");
    ASSERT(task_to_robot[t] == kNoRobot, 908, "already have robot");
    // cur_score: было pair(kUnreachablePenalty), станет pair(d).
    // delta = pair(d) - pair(penalty).
    const uint32_t d = get_dist(r, t);
    cur_score += static_cast<double>(pair_contribution(d))
               - static_cast<double>(pair_contribution(kUnreachablePenalty));
    if (congestion_active_) {
        // Добавление маршрута (r,t): для его блоков Δ(load²)=+2·load+1, затем load++.
        const std::vector<int32_t> &route = cong_route_blocks(cong_, r, t);
        int64_t acc = 0;
        for (const int32_t b : route) {
            acc += 2 * static_cast<int64_t>(cong_.block_load[b]) + 1;
            cong_.block_load[b] += 1;
        }
        cur_score += congestion_weight_ * static_cast<double>(acc);
    }
    task_to_robot[t] = r;
    desires[r] = t;
}


// validate(), rebuild_dp(uint32_t r), rebuild_dp(TimePoint) — из DpScheduler
// (rebuild_dp_row_default строит строку через наш get_dist; базовый rebuild_dp
// пишет stats_.rebuild_dp_time_ms, который читает last_phase_ms).


void LnsScheduler::update(uint32_t timestep) {
    Timer timer_update;
    stats = {};
    stats.timestep = timestep;
    stats.total_robots = robots.size();
    stats.total_tasks = task_pool.size();

    this->timestep = timestep;
    desires.assign(robots.size(), kNoTask);
    timestep_updated.resize(desires.size());
    dp.resize(desires.size());

    {
        const auto &cfg = get_config().scheduler.lns;
        source_weight = std::max<uint32_t>(1, cfg.source_weight);
        max_iters     = std::max<uint32_t>(1, cfg.max_iters);
        swap_fraction = std::min<uint32_t>(100, cfg.swap_fraction);
        initial_solver = cfg.initial_solver;
        initial_hungarian_threshold = std::max<uint32_t>(1, cfg.initial_hungarian_threshold);
        if (cfg.objective_kind < static_cast<uint32_t>(LnsObjective::NUM)) {
            objective_kind = static_cast<LnsObjective>(cfg.objective_kind);
        } else {
            objective_kind = LnsObjective::SUM;
        }
        destroy_max_iters = cfg.destroy_max_iters;
        full_budget = cfg.full_budget;
        congestion_weight_ = std::max(0.0, cfg.congestion_weight);
        congestion_block_ = std::max<uint32_t>(1, cfg.congestion_block);
        congestion_active_ = congestion_weight_ > 0.0;
        force_sequential_ = cfg.force_sequential;
    }
    if (congestion_active_) {
        cong_build_grid();   // block_free_ + dims по карте (1×)
        cong_reset();        // cong_.block_load=0 + route_cache clear (per solve)
    }
    stats.source_weight_cfg  = source_weight;
    stats.max_iters_cfg      = max_iters;
    stats.swap_fraction_cfg  = swap_fraction;
    stats.initial_solver_cfg = initial_solver;
    stats.objective_kind_cfg = static_cast<uint32_t>(objective_kind);

    // Detect simulation restart: timestep < persistent_last_timestep → reset.
    // (Handles re-runs в одном процессе через benchmark.py / multiple LoRR
    // executions if planner перезапускается.) Только владелец трогает persistent_*.
    if (persistent_owner_) {
        std::lock_guard<std::mutex> lock(persistent_mutex_);
        if (persistent_last_timestep != std::numeric_limits<uint32_t>::max() &&
            timestep < persistent_last_timestep) {
            persistent_assignment.clear();
        }
        persistent_last_timestep = timestep;
        stats.persistent_size = static_cast<uint32_t>(persistent_assignment.size());
    }

    free_robots.clear();
    free_tasks.clear();

    for (auto &[t, task] : task_pool) {
        if (task.is_taken) continue;
        if (task.agent_assigned != kNoRobot) {
            robots[task.agent_assigned].task_id = kNoTask;
            robots[task.agent_assigned].target = 0;
            task.agent_assigned = kNoRobot;
        }
        free_tasks.push_back(t);
    }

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

    {
        for (uint32_t t : free_tasks) {
            if (task_metric.size() <= t) {
                task_metric.resize(t + 1, std::numeric_limits<uint32_t>::max());
                task_target.resize(t + 1, 0);
            }
            const auto &task = task_pool.at(t);
            ASSERT(!task.targets.empty(), 916, "task with empty targets");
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

    // Initial cur_score: все free_robots unassigned ⟹ вклад каждого
    // = pair_contribution(kUnreachablePenalty). Через pair() для consistency
    // с objective_kind. NB: для P95_SUM в начале solve() p95_threshold=0,
    // поэтому pair(penalty) = penalty (penalty > 0 всегда). После initial_fill
    // и в lns_loop p95_threshold обновится → recompute_cur_score().
    cur_score = 0;
    for (uint32_t r : free_robots) {
        cur_score += static_cast<double>(pair_contribution(kUnreachablePenalty));
    }
    validate();

    stats.free_robots = free_robots.size();
    stats.free_tasks  = free_tasks.size();
    stats.fixed_taken = static_cast<uint32_t>(fixed_robots.size());
    stats.update_ms   = static_cast<double>(timer_update.get_ns()) / 1e6;
}


// Применяет persistent_assignment к текущему free_robots/free_tasks.
// Сохраняем (r, t), если робот r ∈ free_robots И задача t ∈ free_tasks.
void LnsScheduler::warm_start() {
    if (!persistent_owner_) return;  // non-owner (BG seed) не трогает persistent
    Timer t_ws;
    std::lock_guard<std::mutex> lock(persistent_mutex_);

    // Чтобы быстро проверять, в free_robots ли r — сделаем bitmap.
    std::vector<char> is_free_robot(robots.size(), 0);
    for (uint32_t r : free_robots) is_free_robot[r] = 1;

    // task_to_robot уже содержит kNoRobot для free_tasks. Проверяем persistent.
    for (auto it = persistent_assignment.begin(); it != persistent_assignment.end();) {
        const uint32_t t = it->first;
        const uint32_t r = it->second;
        // Validate: задача всё ещё свободна, робот всё ещё свободен.
        bool keep = false;
        if (r < is_free_robot.size() && is_free_robot[r] &&
            t < task_to_robot.size() && task_to_robot[t] == kNoRobot &&
            task_pool.contains(t) && !task_pool.at(t).is_taken &&
            task_pool.at(t).agent_assigned == kNoRobot) {
            // Применяем (r, t).
            // remove() для free_robots уже не вызывался — desires[r] == kNoTask.
            // Если desires[r] != kNoTask (уже warm-started через что-то другое) — пропускаем.
            if (desires[r] == kNoTask) {
                add(r, t);
                stats.warmstart_kept++;
                keep = true;
            }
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


// Жадная heap-доразметка для оставшихся unassigned свободных роботов.
void LnsScheduler::initial_fill_greedy(TimePoint end_time) {
    Timer t_if;

    std::vector<char> used_task(task_to_robot.size(), 0);
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) {
            used_task[desires[r]] = 1;
        }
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
        if (desires[r] != kNoTask) continue;  // уже warm-started
        if (!dp[r].empty()) {
            heap.push({dp[r][0].first, r, 0u});
        }
    }
    while (!heap.empty() && get_now() < end_time) {
        auto [dist, r, index] = heap.top();
        heap.pop();
        if (desires[r] != kNoTask) continue;
        const uint32_t task_id = dp[r][index].second;
        if (!task_still_free(task_id)) {
            if (index + 1 < dp[r].size()) {
                heap.push({dp[r][index + 1].first, r, index + 1});
            }
            continue;
        }
        add(r, task_id);
        used_task[task_id] = 1;
    }

    stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
}


// LNS smart loop: на каждом pass проходим топ-K worst (r, t) пар (по dist),
// для каждой ищем best improvement через replacement (всех unassigned)
// и pair-swap (всех остальных assigned). Принимаем только улучшения.
//
// Сложность на pass: O(K · (N + U)), где U = |unassigned|.
// На N=1500, K=70, U=750 — 70·2250 = 158K ops, < 1ms.
// Цикл passes до сходимости (когда нет улучшений) или time budget.
//
// `swap_fraction` config-параметр переиспользуется как **K worst-pairs**.
// Default 10 → top-10 worst назначений каждый pass.
void LnsScheduler::lns_loop(TimePoint end_time) {
    Timer t_lns;

    // Список assigned (r, dist) для top-K отбора.
    std::vector<std::pair<uint32_t, uint32_t>> assigned_dist;  // (dist, r)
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

    // robot → idx в assigned_dist. Пересобирается после pop-sort каждого pass'а;
    // swap по ней обновляет dist партнёра r2 (иначе его запись остаётся со старым
    // dist → mis-rank top-K worst в следующем pass'е).
    std::vector<uint32_t> assigned_pos(desires.size(), 0);

    std::vector<uint32_t> unassigned_tasks;
    for (uint32_t t : free_tasks) {
        if (task_to_robot[t] == kNoRobot) unassigned_tasks.push_back(t);
    }

    stats.score_initial = cur_score;

    const uint32_t K_worst = std::min<uint32_t>(swap_fraction,
                                                static_cast<uint32_t>(assigned_dist.size()));
    constexpr uint32_t kTimeCheckInterval = 8;
    uint32_t pass = 0;

    while (pass < max_iters) {
        if (get_now() >= end_time) break;

        // Top-K worst по dist. Используем nth_element + partial_sort.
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

        // Для P95_SUM objective: фиксируем threshold = 95-й перцентиль на pass.
        // assigned_dist[k=N*0.05] (отсортирован desc) ≈ p95.
        // ВАЖНО: после смены p95 cur_score (P95_SUM) устарел — пересчитываем.
        if (objective_kind == LnsObjective::P95_SUM) {
            const size_t idx_p95 = std::min<size_t>(
                    assigned_dist.size() - 1,
                    static_cast<size_t>(assigned_dist.size() * 0.05));
            const uint32_t new_p95 = assigned_dist[idx_p95].first;
            if (new_p95 != p95_threshold) {
                p95_threshold = new_p95;
                recompute_cur_score();
            }
        }

        bool any_improvement = false;
        uint32_t pair_check_count = 0;
        bool time_out = false;

        for (uint32_t k = 0; k < K_worst; k++) {
            if (++pair_check_count >= kTimeCheckInterval) {
                pair_check_count = 0;
                if (get_now() >= end_time) {
                    time_out = true;
                    break;
                }
            }

            const uint32_t r = assigned_dist[k].second;
            const uint32_t t_cur = desires[r];
            if (t_cur == kNoTask) continue;
            const uint32_t d_cur = get_dist(r, t_cur);

            // best_delta в double: dist-часть (obj_delta) + опц. congestion-часть
            // (cong_delta_*). Порог 0.0 = только строгие улучшения (как раньше).
            double best_delta = 0.0;
            uint32_t best_t = kNoTask;
            int8_t   best_kind = 0;  // 1 = replacement, 2 = swap
            uint32_t best_swap_partner = kNoRobot;

            // (A) Best replacement среди unassigned.
            for (uint32_t t_new : unassigned_tasks) {
                stats.lns_repls_attempted++;
                const uint32_t d_new = get_dist(r, t_new);
                double delta = static_cast<double>(obj_delta_repl(d_cur, d_new));
                if (congestion_active_) {
                    delta += cong_delta_repl(cong_, r, t_cur, t_new);
                }
                if (delta < best_delta) {
                    best_delta = delta;
                    best_t = t_new;
                    best_kind = 1;
                }
            }

            // (B) Best pair-swap с любым другим assigned. O(N) per worst.
            for (uint32_t r2 : free_robots) {
                if (r2 == r) continue;
                const uint32_t t2 = desires[r2];
                if (t2 == kNoTask) continue;
                stats.lns_swaps_attempted++;
                const uint32_t d22 = get_dist(r2, t2);
                const uint32_t d12 = get_dist(r, t2);
                const uint32_t d21 = get_dist(r2, t_cur);
                double delta = static_cast<double>(obj_delta_swap(d_cur, d22, d12, d21));
                if (congestion_active_) {
                    delta += cong_delta_swap(cong_, r, t_cur, r2, t2);
                }
                if (delta < best_delta) {
                    best_delta = delta;
                    best_kind = 2;
                    best_swap_partner = r2;
                    best_t = t2;
                }
            }

            // Применяем best. cur_score обновляется через best_delta (dist +
            // congestion). При congestion cong_.block_load переносим на новый маршрут
            // (cong_stamp) — best_delta посчитан на block_load ДО переноса, поэтому
            // stamp'аем после cur_score += (значения консистентны).
            if (best_kind == 1) {
                cur_score += best_delta;
                if (congestion_active_) {
                    cong_stamp(cong_, r, t_cur, -1);
                    cong_stamp(cong_, r, best_t, +1);
                }
                task_to_robot[t_cur] = kNoRobot;
                task_to_robot[best_t] = r;
                desires[r] = best_t;
                auto it = std::find(unassigned_tasks.begin(), unassigned_tasks.end(), best_t);
                if (it != unassigned_tasks.end()) {
                    *it = t_cur;
                } else {
                    unassigned_tasks.push_back(t_cur);
                }
                assigned_dist[k].first = get_dist(r, best_t);
                stats.lns_repls_accepted++;
                any_improvement = true;
            } else if (best_kind == 2) {
                cur_score += best_delta;
                const uint32_t r2 = best_swap_partner;
                const uint32_t t2 = best_t;
                if (congestion_active_) {
                    cong_stamp(cong_, r, t_cur, -1);
                    cong_stamp(cong_, r2, t2, -1);
                    cong_stamp(cong_, r, t2, +1);
                    cong_stamp(cong_, r2, t_cur, +1);
                }
                task_to_robot[t_cur] = r2;
                task_to_robot[t2] = r;
                desires[r] = t2;
                desires[r2] = t_cur;
                assigned_dist[k].first = get_dist(r, t2);
                assigned_dist[assigned_pos[r2]].first = get_dist(r2, t_cur);  // refresh партнёра
                stats.lns_swaps_accepted++;
                any_improvement = true;
            }
        }

        stats.lns_iters++;
        pass++;

        if (time_out) break;
        if (!any_improvement) break;  // local optimum
    }

    // Phase 4: Destroy+Repair — escape local optimum.
    // Берём random K assigned пары, разсоединяем, Hungarian re-match.
    // Если total cur_score лучше — accept, иначе revert.
    {
        std::mt19937 rng(timestep * 0xDEADBEEFu + 0x55555u);
        if (full_budget) {
            while (get_now() < end_time) {
                if (refresh_signal_ != nullptr && refresh_signal_->load(std::memory_order_relaxed)) {
                    break;
                }
                (void)destroy_repair_iteration(end_time, destroy_size, rng);
            }
        } else {
            for (uint32_t it = 0; it < destroy_max_iters; it++) {
                if (get_now() >= end_time) break;
                (void)destroy_repair_iteration(end_time, destroy_size, rng);
            }
        }
    }
    stats.dr_size_cfg = destroy_size;
    stats.cong_astar_built = cong_.astar_built;
    stats.cong_route_reused = cong_.route_reused;

    stats.score_final = cur_score;
    stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;
}


// Параллельный LNS — async island model. N потоков работают на локальных
// копиях (desires/task_to_robot/cur_score), периодически push улучшения в
// shared best и pull лучшего если кто-то опередил.
//
// Ключевое:
//   * read-only state (free_robots, free_tasks, task_target/metric,
//     task_pool, robots, get_dist) — shared, не мутируется в воркерах.
//   * mutable state (desires, task_to_robot, cur_score, unassigned_tasks,
//     assigned_dist) — локально в воркере (его собственные копии).
//   * shared best защищён mutex'ом + version counter. Push на improvement,
//     pull periodic (каждые ~16 passes если version moved).
//
// Объективная функция (SUM/SUM_SQ/P95_SUM) — та же что в sequential
// lns_loop. P95_SUM threshold вычисляется per-pass per-thread (на локальном
// assigned_dist).
//
// В конце: лучший shared state копируется обратно в this->desires/
// task_to_robot/cur_score, дальше работает destroy_repair и persistent save.
void LnsScheduler::lns_loop_parallel(TimePoint end_time, int n_threads) {
    Timer t_lns;

    if (n_threads < 1) {
        n_threads = 1;
    }
    // Если 1 поток — fallback на sequential, чтобы избежать overhead'а.
    if (n_threads == 1) {
        lns_loop(end_time);
        return;
    }

    // ---- Pre-compute initial unassigned_tasks ----------------------------
    std::vector<uint32_t> initial_unassigned;
    for (uint32_t t : free_tasks) {
        if (task_to_robot[t] == kNoRobot) {
            initial_unassigned.push_back(t);
        }
    }

    if (free_robots.empty()) {
        stats.score_initial = cur_score;
        stats.score_final = cur_score;
        stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;
        return;
    }

    stats.score_initial = cur_score;

    // ---- Shared best ----------------------------------------------------
    struct SharedBest {
        std::mutex mu;
        std::vector<uint32_t> desires;
        std::vector<uint32_t> task_to_robot;
        std::vector<int32_t> block_load;   // congestion: нагрузка блоков лучшего решения
        double cur_score = 0;
        uint64_t version = 0;
    };
    SharedBest best;
    best.desires       = desires;
    best.task_to_robot = task_to_robot;
    best.block_load    = cong_.block_load;   // соответствует desires (initial_fill наполнил)
    best.cur_score     = cur_score;
    best.version       = 0;

    // Atomic stop flag — позволяет одному потоку остановить других при
    // достижении end_time (small optimization; основной exit — get_now()).
    std::atomic<bool> stop_flag{false};

    // Aggregated stats (захватываются после join'а).
    std::atomic<uint64_t> total_iters{0};
    std::atomic<uint64_t> total_swaps_acc{0};
    std::atomic<uint64_t> total_repls_acc{0};
    std::atomic<uint64_t> total_swaps_att{0};
    std::atomic<uint64_t> total_repls_att{0};
    std::atomic<uint64_t> total_pushes{0};
    std::atomic<uint64_t> total_pulls{0};
    std::atomic<uint64_t> total_astar_built{0};
    std::atomic<uint64_t> total_route_reused{0};

    // Read-only snapshot для воркеров (быстрое копирование без mutex'а).
    const uint32_t k_worst = swap_fraction;
    const uint32_t max_iter = max_iters;
    const LnsObjective obj_kind = objective_kind;
    const std::vector<uint32_t> &shared_free_robots = free_robots;
    const std::vector<uint32_t> &shared_free_tasks  = free_tasks;
    (void)shared_free_tasks;  // используется initial_unassigned'ом

    // ---- Worker --------------------------------------------------------
    auto worker = [&](int worker_id) {
        // Локальные копии mutable state.
        std::vector<uint32_t> local_desires       = desires;
        std::vector<uint32_t> local_task_to_robot = task_to_robot;
        double local_score                        = cur_score;
        uint64_t local_version                    = 0;
        std::vector<uint32_t> local_unassigned    = initial_unassigned;
        uint32_t local_p95 = p95_threshold;  // start from current
        // congestion: своя копия состояния (block_load соответствует local_desires;
        // route_cache warm-started из initial_fill → island не строит block-A* заново).
        CongestionState local_cong = cong_;

        // Helper: пересчитать local_score с нуля под текущим local_p95.
        // Используется после смены local_p95 (objective=P95_SUM).
        auto recompute_local_score = [&]() {
            double s = 0;
            for (uint32_t r : shared_free_robots) {
                const uint32_t t = local_desires[r];
                uint32_t d;
                if (t == kNoTask) {
                    d = kUnreachablePenalty;
                } else {
                    d = get_dist(r, t);
                }
                if (obj_kind == LnsObjective::SUM) {
                    s += static_cast<double>(d);
                } else if (obj_kind == LnsObjective::SUM_SQ) {
                    const int64_t v = static_cast<int64_t>(d);
                    s += static_cast<double>(v * v);
                } else {
                    if (d > local_p95) s += static_cast<double>(d);
                }
            }
            if (congestion_active_) {
                s += congestion_term(local_cong);
            }
            local_score = s;
        };

        // Per-worker RNG: разные seed'ы → разные перестановки top-K → разные
        // пути исследования. БЕЗ shuffle все воркеры детерминистично находят
        // одинаковый best_swap/best_repl для каждой pair → speedup ≈ 1×
        // (push/pull race определяет кто запишется первым, остальные no-op).
        // С shuffle worker A может apply'нуть pair X первым (изменив local
        // state), worker B — pair Y первым → разные траектории дальше.
        std::mt19937 rng(static_cast<uint32_t>(timestep) * 0x9E3779B9u
                + static_cast<uint32_t>(worker_id) * 0x85EBCA6Bu + 1u);

        std::vector<std::pair<uint32_t, uint32_t>> assigned_dist;  // (dist, r)
        assigned_dist.reserve(shared_free_robots.size());

        constexpr uint32_t kPullEvery = 16;  // sync с shared каждые 16 passes
        constexpr uint32_t kTimeCheckInterval = 8;
        uint32_t pass = 0;
        uint64_t local_iters = 0;
        uint64_t local_swaps_acc = 0, local_repls_acc = 0;
        uint64_t local_swaps_att = 0, local_repls_att = 0;
        uint64_t local_pushes = 0, local_pulls = 0;

        // Обновление assigned_dist из local_desires.
        auto rebuild_assigned_dist = [&]() {
            assigned_dist.clear();
            for (uint32_t r : shared_free_robots) {
                const uint32_t t = local_desires[r];
                if (t == kNoTask) continue;
                assigned_dist.push_back({get_dist(r, t), r});
            }
        };

        // obj_delta_swap / obj_delta_repl используют member objective_kind +
        // p95_threshold. Чтобы не дёргать this->p95_threshold (race), я
        // делаю локальный delta через явный obj_kind switch.
        auto local_obj_delta_repl = [&](uint32_t d_old, uint32_t d_new) -> int64_t {
            if (obj_kind == LnsObjective::SUM) {
                return static_cast<int64_t>(d_new) - static_cast<int64_t>(d_old);
            }
            if (obj_kind == LnsObjective::SUM_SQ) {
                const int64_t a = static_cast<int64_t>(d_old) * static_cast<int64_t>(d_old);
                const int64_t b = static_cast<int64_t>(d_new) * static_cast<int64_t>(d_new);
                return b - a;
            }
            // P95_SUM
            const bool old_in = d_old > local_p95;
            const bool new_in = d_new > local_p95;
            int64_t delta = 0;
            if (old_in) delta -= static_cast<int64_t>(d_old);
            if (new_in) delta += static_cast<int64_t>(d_new);
            return delta;
        };
        auto local_obj_delta_swap = [&](uint32_t d11, uint32_t d22,
                                         uint32_t d12, uint32_t d21) -> int64_t {
            if (obj_kind == LnsObjective::SUM) {
                return (static_cast<int64_t>(d12) + static_cast<int64_t>(d21))
                     - (static_cast<int64_t>(d11) + static_cast<int64_t>(d22));
            }
            if (obj_kind == LnsObjective::SUM_SQ) {
                const int64_t a = static_cast<int64_t>(d11) * static_cast<int64_t>(d11)
                                + static_cast<int64_t>(d22) * static_cast<int64_t>(d22);
                const int64_t b = static_cast<int64_t>(d12) * static_cast<int64_t>(d12)
                                + static_cast<int64_t>(d21) * static_cast<int64_t>(d21);
                return b - a;
            }
            int64_t delta = 0;
            if (d11 > local_p95) delta -= static_cast<int64_t>(d11);
            if (d22 > local_p95) delta -= static_cast<int64_t>(d22);
            if (d12 > local_p95) delta += static_cast<int64_t>(d12);
            if (d21 > local_p95) delta += static_cast<int64_t>(d21);
            return delta;
        };

        while (pass < max_iter && !stop_flag.load(std::memory_order_relaxed)) {
            if (get_now() >= end_time) break;

            rebuild_assigned_dist();
            if (assigned_dist.empty()) break;

            const uint32_t K = std::min<uint32_t>(k_worst,
                    static_cast<uint32_t>(assigned_dist.size()));

            // top-K worst.
            if (K < assigned_dist.size()) {
                std::nth_element(assigned_dist.begin(), assigned_dist.begin() + K,
                        assigned_dist.end(),
                        [](const auto &a, const auto &b) { return a.first > b.first; });
                std::sort(assigned_dist.begin(), assigned_dist.begin() + K,
                        [](const auto &a, const auto &b) { return a.first > b.first; });
            } else {
                std::sort(assigned_dist.begin(), assigned_dist.end(),
                        [](const auto &a, const auto &b) { return a.first > b.first; });
            }

            if (obj_kind == LnsObjective::P95_SUM) {
                const size_t idx_p95 = std::min<size_t>(
                        assigned_dist.size() - 1,
                        static_cast<size_t>(assigned_dist.size() * 0.05));
                const uint32_t new_p95 = assigned_dist[idx_p95].first;
                if (new_p95 != local_p95) {
                    local_p95 = new_p95;
                    // P95_SUM зависит от threshold — пересчитываем local_score
                    // под новый p95, иначе delta'ы накапливаются на стейл значении
                    // и push compare с best.cur_score становится несравнимым.
                    recompute_local_score();
                }
            }

            // Shuffle top-K worst — даёт каждому воркеру свой order
            // обработки. После apply первой pair state divirges → разные
            // best для последующих pair'ов → реальная parallel diversity.
            // Дёшево: K=10 элементов swap-permute, ~100ns.
            std::shuffle(assigned_dist.begin(), assigned_dist.begin() + K, rng);

            bool any_improvement = false;
            uint32_t pair_check_count = 0;
            bool time_out = false;

            for (uint32_t k = 0; k < K; k++) {
                if (++pair_check_count >= kTimeCheckInterval) {
                    pair_check_count = 0;
                    if (get_now() >= end_time) {
                        time_out = true;
                        break;
                    }
                }

                const uint32_t r = assigned_dist[k].second;
                const uint32_t t_cur = local_desires[r];
                if (t_cur == kNoTask) continue;
                const uint32_t d_cur = get_dist(r, t_cur);

                double best_delta = 0.0;  // dist (local_obj_delta) + опц. congestion (local_cong)
                uint32_t best_t = kNoTask;
                int8_t   best_kind = 0;
                uint32_t best_swap_partner = kNoRobot;

                // (A) Best replacement.
                for (uint32_t t_new : local_unassigned) {
                    local_repls_att++;
                    const uint32_t d_new = get_dist(r, t_new);
                    double delta = static_cast<double>(local_obj_delta_repl(d_cur, d_new));
                    if (congestion_active_) {
                        delta += cong_delta_repl(local_cong, r, t_cur, t_new);
                    }
                    if (delta < best_delta) {
                        best_delta = delta;
                        best_t = t_new;
                        best_kind = 1;
                    }
                }

                // (B) Best swap.
                for (uint32_t r2 : shared_free_robots) {
                    if (r2 == r) continue;
                    const uint32_t t2 = local_desires[r2];
                    if (t2 == kNoTask) continue;
                    local_swaps_att++;
                    const uint32_t d22 = get_dist(r2, t2);
                    const uint32_t d12 = get_dist(r, t2);
                    const uint32_t d21 = get_dist(r2, t_cur);
                    double delta = static_cast<double>(local_obj_delta_swap(d_cur, d22, d12, d21));
                    if (congestion_active_) {
                        delta += cong_delta_swap(local_cong, r, t_cur, r2, t2);
                    }
                    if (delta < best_delta) {
                        best_delta = delta;
                        best_kind = 2;
                        best_swap_partner = r2;
                        best_t = t2;
                    }
                }

                // Apply best — local_score += best_delta (dist + congestion); local_cong
                // block_load переносим на новый маршрут (best_delta посчитан ДО переноса).
                if (best_kind == 1) {
                    local_score += best_delta;
                    if (congestion_active_) {
                        cong_stamp(local_cong, r, t_cur, -1);
                        cong_stamp(local_cong, r, best_t, +1);
                    }
                    local_task_to_robot[t_cur] = kNoRobot;
                    local_task_to_robot[best_t] = r;
                    local_desires[r] = best_t;
                    auto it = std::find(local_unassigned.begin(), local_unassigned.end(), best_t);
                    if (it != local_unassigned.end()) {
                        *it = t_cur;
                    } else {
                        local_unassigned.push_back(t_cur);
                    }
                    assigned_dist[k].first = get_dist(r, best_t);
                    local_repls_acc++;
                    any_improvement = true;
                } else if (best_kind == 2) {
                    local_score += best_delta;
                    const uint32_t r2 = best_swap_partner;
                    const uint32_t t2 = best_t;
                    if (congestion_active_) {
                        cong_stamp(local_cong, r, t_cur, -1);
                        cong_stamp(local_cong, r2, t2, -1);
                        cong_stamp(local_cong, r, t2, +1);
                        cong_stamp(local_cong, r2, t_cur, +1);
                    }
                    local_task_to_robot[t_cur] = r2;
                    local_task_to_robot[t2] = r;
                    local_desires[r] = t2;
                    local_desires[r2] = t_cur;
                    assigned_dist[k].first = get_dist(r, t2);
                    local_swaps_acc++;
                    any_improvement = true;
                }
            }

            local_iters++;
            pass++;

            // Push improvement в shared best (если local лучше).
            if (any_improvement) {
                std::lock_guard<std::mutex> lg(best.mu);
                if (local_score < best.cur_score) {
                    best.desires       = local_desires;
                    best.task_to_robot = local_task_to_robot;
                    if (congestion_active_) {
                        best.block_load = local_cong.block_load;
                    }
                    best.cur_score     = local_score;
                    best.version++;
                    local_version = best.version;
                    local_pushes++;
                }
            }

            // Periodic pull от shared best (если опередил кто-то).
            if (pass % kPullEvery == 0) {
                std::lock_guard<std::mutex> lg(best.mu);
                if (best.version > local_version && best.cur_score < local_score) {
                    local_desires       = best.desires;
                    local_task_to_robot = best.task_to_robot;
                    local_score         = best.cur_score;
                    local_version       = best.version;
                    if (congestion_active_) {
                        local_cong.block_load = best.block_load;
                    }
                    // Перестроим local_unassigned по новому local_task_to_robot.
                    local_unassigned.clear();
                    for (uint32_t t : shared_free_tasks) {
                        if (local_task_to_robot[t] == kNoRobot) {
                            local_unassigned.push_back(t);
                        }
                    }
                    // best.cur_score был computed под p95 другого воркера.
                    // Под нашим local_p95 значение может отличаться — recompute.
                    if (obj_kind == LnsObjective::P95_SUM) {
                        recompute_local_score();
                    }
                    local_pulls++;
                }
            }

            if (time_out) break;
            if (!any_improvement) {
                // Local optimum: попробовать pull shared, если кто-то улучшил
                // — продолжим работать на новом state. Иначе break.
                std::lock_guard<std::mutex> lg(best.mu);
                if (best.version > local_version && best.cur_score < local_score) {
                    local_desires       = best.desires;
                    local_task_to_robot = best.task_to_robot;
                    local_score         = best.cur_score;
                    local_version       = best.version;
                    if (congestion_active_) {
                        local_cong.block_load = best.block_load;
                    }
                    local_unassigned.clear();
                    for (uint32_t t : shared_free_tasks) {
                        if (local_task_to_robot[t] == kNoRobot) {
                            local_unassigned.push_back(t);
                        }
                    }
                    // best.cur_score был computed под p95 другого воркера.
                    // Под нашим local_p95 значение может отличаться — recompute.
                    if (obj_kind == LnsObjective::P95_SUM) {
                        recompute_local_score();
                    }
                    local_pulls++;
                } else {
                    break;
                }
            }
        }

        total_iters.fetch_add(local_iters, std::memory_order_relaxed);
        total_swaps_acc.fetch_add(local_swaps_acc, std::memory_order_relaxed);
        total_repls_acc.fetch_add(local_repls_acc, std::memory_order_relaxed);
        total_swaps_att.fetch_add(local_swaps_att, std::memory_order_relaxed);
        total_repls_att.fetch_add(local_repls_att, std::memory_order_relaxed);
        total_pushes.fetch_add(local_pushes, std::memory_order_relaxed);
        total_pulls.fetch_add(local_pulls, std::memory_order_relaxed);
        total_astar_built.fetch_add(local_cong.astar_built, std::memory_order_relaxed);
        total_route_reused.fetch_add(local_cong.route_reused, std::memory_order_relaxed);
    };

    // ---- Spawn threads --------------------------------------------------
    std::vector<std::thread> threads;
    threads.reserve(n_threads);
    for (int i = 0; i < n_threads; i++) {
        threads.emplace_back(worker, i);
    }
    for (auto &t : threads) {
        t.join();
    }

    // ---- Apply best state back в this -----------------------------------
    // cong_.block_load синкаем с best (соответствует best.desires) — иначе
    // sequential destroy_repair (add/remove ведут cong_) поедет.
    {
        std::lock_guard<std::mutex> lg(best.mu);
        if (best.cur_score < cur_score) {
            desires       = best.desires;
            task_to_robot = best.task_to_robot;
            cur_score     = best.cur_score;
            if (congestion_active_) {
                cong_.block_load = best.block_load;
            }
        }
    }

    // ---- Stats ----------------------------------------------------------
    stats.lns_iters         = static_cast<uint32_t>(total_iters.load());
    stats.lns_swaps_accepted = static_cast<uint32_t>(total_swaps_acc.load());
    stats.lns_repls_accepted = static_cast<uint32_t>(total_repls_acc.load());
    stats.lns_swaps_attempted = static_cast<uint32_t>(total_swaps_att.load());
    stats.lns_repls_attempted = static_cast<uint32_t>(total_repls_att.load());
    stats.cong_astar_built = total_astar_built.load();
    stats.cong_route_reused = total_route_reused.load();
    stats.score_final = cur_score;
    stats.lns_ms = static_cast<double>(t_lns.get_ns()) / 1e6;

    // Phase 4 (destroy+repair) — только sequential на главном потоке.
    if (full_budget) {
        std::mt19937 rng(timestep * 0xDEADBEEFu + 0x55555u);
        while (get_now() < end_time) {
            if (refresh_signal_ != nullptr && refresh_signal_->load(std::memory_order_relaxed)) {
                break;
            }
            (void)destroy_repair_iteration(end_time, destroy_size, rng);
        }
    } else if (destroy_max_iters > 0) {
        std::mt19937 rng(timestep * 0xDEADBEEFu + 0x55555u);
        for (uint32_t it = 0; it < destroy_max_iters; it++) {
            if (get_now() >= end_time) break;
            (void)destroy_repair_iteration(end_time, destroy_size, rng);
        }
    }
    stats.dr_size_cfg = destroy_size;
}


// Destroy+Repair: snapshot K worst (или random K) пар, удалить, Hungarian
// re-match среди K_robots × M_subset (worst K + sample of unassigned).
// Если new total < old, accept; иначе revert.
bool LnsScheduler::destroy_repair_iteration(TimePoint end_time, uint32_t K, std::mt19937 &rng) {
    constexpr int64_t kDummyCost = static_cast<int64_t>(1) << 40;

    // Список assigned (r, t) пар.
    std::vector<std::pair<uint32_t, uint32_t>> assigned;
    assigned.reserve(free_robots.size());
    for (uint32_t r : free_robots) {
        const uint32_t t = desires[r];
        if (t == kNoTask) continue;
        assigned.push_back({r, t});
    }
    if (assigned.size() < 2) return false;
    K = std::min(K, static_cast<uint32_t>(assigned.size()));

    // Pick K random индексы.
    std::vector<uint32_t> picked;
    picked.reserve(K);
    {
        std::vector<uint32_t> idxs(assigned.size());
        for (uint32_t i = 0; i < idxs.size(); i++) idxs[i] = i;
        // Partial Fisher-Yates first K.
        for (uint32_t i = 0; i < K; i++) {
            std::uniform_int_distribution<uint32_t> dist(i, static_cast<uint32_t>(idxs.size()) - 1);
            const uint32_t j = dist(rng);
            std::swap(idxs[i], idxs[j]);
            picked.push_back(idxs[i]);
        }
    }

    // Сохранить snapshot для revert. Делаем DEEP snapshot всего desires
    // и task_to_robot среди затронутых роботов/задач — иначе revert может
    // оставить inconsistencies (если Hungarian repair меняет owner для tasks).
    std::vector<uint32_t> snap_robots(K);
    std::vector<uint32_t> snap_tasks(K);
    for (uint32_t i = 0; i < K; i++) {
        snap_robots[i] = assigned[picked[i]].first;
        snap_tasks[i]  = assigned[picked[i]].second;
    }
    const double old_score = cur_score;
    // Snapshot desires для всех snap_robots (на случай, если Hungarian
    // ассайнит им другую задачу).
    std::vector<uint32_t> snap_desires_save(K);
    for (uint32_t i = 0; i < K; i++) {
        snap_desires_save[i] = desires[snap_robots[i]];
    }

    // Destroy: для каждой picked пары — снять.
    for (uint32_t i = 0; i < K; i++) {
        remove(snap_robots[i]);
    }

    if (get_now() >= end_time) {
        // Time out — revert (вернуть оригинальные desires).
        for (uint32_t i = 0; i < K; i++) {
            if (snap_desires_save[i] != kNoTask &&
                task_to_robot[snap_desires_save[i]] == kNoRobot) {
                add(snap_robots[i], snap_desires_save[i]);
            }
        }
        return false;
    }

    // Кандидаты: ТОЛЬКО snap_tasks (K тасков). Hungarian среди них — это
    // permutation среди K snap_robots × K snap_tasks. Revert тривиален:
    // snap_tasks ВСЕГДА останутся в snap_robots-domain, можно безопасно
    // восстановить точные snap_desires_save при failure.
    std::vector<uint32_t> candidate_tasks(snap_tasks);

    const uint32_t M = static_cast<uint32_t>(candidate_tasks.size());
    if (M == 0) {
        // Восстановить.
        for (uint32_t i = 0; i < K; i++) {
            if (task_to_robot[snap_tasks[i]] == kNoRobot) {
                add(snap_robots[i], snap_tasks[i]);
            }
        }
        return false;
    }

    // Cost matrix K × max(K, M).
    const uint32_t cols = std::max(K, M);
    std::vector<int64_t> cost(static_cast<size_t>(K) * cols, kDummyCost);
    for (uint32_t i = 0; i < K; i++) {
        for (uint32_t j = 0; j < M; j++) {
            cost[static_cast<size_t>(i) * cols + j] = static_cast<int64_t>(get_dist(snap_robots[i], candidate_tasks[j]));
        }
    }
    std::vector<uint32_t> assign = hungarian_min_sum(cost, K, cols);

    // Применить новое assignment (только real, не dummy).
    std::vector<uint32_t> new_robots, new_tasks;
    for (uint32_t i = 0; i < K; i++) {
        const uint32_t a = assign[i];
        if (a >= M) continue;
        const uint32_t r = snap_robots[i];
        const uint32_t t = candidate_tasks[a];
        if (!task_pool.contains(t)) continue;
        if (task_to_robot[t] != kNoRobot) continue;
        add(r, t);
        new_robots.push_back(r);
        new_tasks.push_back(t);
    }

    stats.dr_iters_attempted++;

    if (cur_score < old_score) {
        // Improvement — keep.
        stats.dr_iters_accepted++;
        return true;
    }
    // Revert: сначала разсоединить ВСЕ snap_robots (некоторые могли получить
    // нетривиальные новые задачи через Hungarian), потом восстановить snap_desires_save.
    for (uint32_t i = 0; i < K; i++) {
        if (desires[snap_robots[i]] != kNoTask) {
            remove(snap_robots[i]);
        }
    }
    for (uint32_t i = 0; i < K; i++) {
        const uint32_t t_old = snap_desires_save[i];
        if (t_old == kNoTask) continue;
        if (task_to_robot[t_old] != kNoRobot) continue;  // не должно быть, но safety
        if (desires[snap_robots[i]] != kNoTask) continue;
        add(snap_robots[i], t_old);
    }
    return false;
}

void LnsScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats.solve_budget_remaining_us = remaining;
    }
    // НЕ вызываем remove() для free_robots: warm_start ниже сам решит, что
    // оставить, что отбросить. desires[r] для free_robots сейчас = kNoTask
    // (после update()).

    // Phase 1: warm start из persistent_assignment.
    warm_start();

    // Phase 2: initial fill для оставшихся unassigned.
    // Hungarian initial — точный min-sum optimum, лучший warm start для LNS,
    // но дорог на N >= threshold. Greedy initial — быстро и near-optimal.
    const uint32_t n_free = static_cast<uint32_t>(free_robots.size());
    if (initial_solver == 1 && n_free > 0 && n_free < initial_hungarian_threshold) {
        stats.initial_solver_used = 1;
        initial_fill_hungarian(end_time);
    } else {
        stats.initial_solver_used = 0;
        initial_fill_greedy(end_time);
    }

    validate();

    // Phase 3: LNS улучшение в оставшемся бюджете.
    // Параллелизм управляется через единый Config.threads (env LORR_THREADS).
    // threads>1 → async-island LNS (lns_loop_parallel: локальные копии state,
    // push improvements в shared best через mutex+version counter, periodic
    // pull если кто-то из threads опередил). threads=1 → sequential lns_loop.
    // Congestion работает и в island-параллелизме: каждый island держит свою
    // CongestionState (block_load зависит от решения), синк через shared best.
    // force_sequential_ форсит sequential (для чистого A/B / отладки).
    const int parallel_threads = static_cast<int>(get_config().threads);
    if (parallel_threads > 1 && !force_sequential_) {
        lns_loop_parallel(end_time, parallel_threads);
    } else {
        lns_loop(end_time);
    }

    validate();

    // Финальный fallback (на случай если кто-то остался без задачи и были free_tasks).
    auto it = free_tasks.begin();
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) continue;
        while (it != free_tasks.end() && task_to_robot[*it] != kNoRobot) ++it;
        if (it == free_tasks.end()) break;
        add(r, *it);
        stats.fallback_assigned++;
    }

    // Сохраняем persistent_assignment для следующего тика: только для
    // free_robots (taken задачи и так фиксированы LoRR-инвариантом). Только
    // владелец (см. persistent_owner_) — иначе seed/worker мутируют статик гонкой.
    if (persistent_owner_) {
        std::lock_guard<std::mutex> lock(persistent_mutex_);
        persistent_assignment.clear();
        for (uint32_t r : free_robots) {
            const uint32_t t = desires[r];
            if (t == kNoTask) continue;
            persistent_assignment[t] = r;
        }
    }
    // assigned для статистики — все r у кого desires != kNoTask минус fixed_taken.
    uint32_t assigned_total = 0;
    for (uint32_t r = 0; r < desires.size(); r++) {
        if (desires[r] != kNoTask) assigned_total++;
    }
    stats.assigned = assigned_total - stats.fixed_taken;

    stats.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}


// get_schedule() — из DpScheduler (return desires).


// Same JV-based hungarian как в HungarianGreedyScheduler.
std::vector<uint32_t> LnsScheduler::hungarian_min_sum(
        const std::vector<int64_t> &cost,
        uint32_t n,
        uint32_t m) {
    ASSERT(n <= m, 920, "lns-hungarian: n > m");
    ASSERT(cost.size() == static_cast<size_t>(n) * m, 921, "lns-hungarian: cost size mismatch");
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
                    j1 = static_cast<int32_t>(j);
                }
            }
            ASSERT(j1 != -1, 922, "lns-hungarian: no augmenting path");
            for (uint32_t j = 0; j <= m; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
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


// Hungarian-initial: для оставшихся unassigned free_robots строим N×M cost
// matrix и находим точный min-sum через JV. Используется когда N < threshold.
void LnsScheduler::initial_fill_hungarian(TimePoint end_time) {
    Timer t_if;
    constexpr int64_t kDummyCost = static_cast<int64_t>(1) << 40;

    // Только unassigned free robots после warm_start.
    std::vector<uint32_t> rs;
    for (uint32_t r : free_robots) {
        if (desires[r] == kNoTask) rs.push_back(r);
    }
    // Только free task'и без robot'а.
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
        // Бюджет исчерпан до Hungarian — fallback на greedy для оставшихся.
        initial_fill_greedy(end_time);
        return;
    }

    std::vector<uint32_t> assign = hungarian_min_sum(cost, n, cols);
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t a = assign[i];
        if (a >= m) continue;  // dummy
        const uint32_t r = rs[i];
        const uint32_t t = ts[a];
        if (!task_pool.contains(t)) continue;
        if (task_to_robot[t] != kNoRobot) continue;
        add(r, t);
    }
    stats.initial_fill_ms = static_cast<double>(t_if.get_ns()) / 1e6;
}


// Objective delta для swap (r1,t1) ↔ (r2,t2): возвращает new_obj − old_obj.
// LNS принимает swap если delta < 0.
int64_t LnsScheduler::obj_delta_swap(uint32_t d11, uint32_t d22,
                                      uint32_t d12, uint32_t d21) const {
    if (objective_kind == LnsObjective::SUM) {
        // SUM: delta по тем же 2 парам.
        return static_cast<int64_t>(d12) + static_cast<int64_t>(d21)
               - static_cast<int64_t>(d11) - static_cast<int64_t>(d22);
    }
    if (objective_kind == LnsObjective::SUM_SQ) {
        // SUM_SQ: delta по квадратам.
        const int64_t a = static_cast<int64_t>(d12) * d12 + static_cast<int64_t>(d21) * d21;
        const int64_t b = static_cast<int64_t>(d11) * d11 + static_cast<int64_t>(d22) * d22;
        return a - b;
    }
    // P95_SUM: для каждой пары contrib = (d - threshold) если d > threshold,
    // иначе 0. Минимизация = равномерное «уплощение» хвоста. threshold
    // фиксирован на pass — delta вычисляется за O(1).
    auto contrib = [thr = p95_threshold](uint32_t d) -> int64_t {
        return d > thr ? static_cast<int64_t>(d) - static_cast<int64_t>(thr) : 0;
    };
    return contrib(d12) + contrib(d21) - contrib(d11) - contrib(d22);
}


// Objective delta для replacement (r: t_old → t_new).
int64_t LnsScheduler::obj_delta_repl(uint32_t d_old, uint32_t d_new) const {
    if (objective_kind == LnsObjective::SUM) {
        return static_cast<int64_t>(d_new) - static_cast<int64_t>(d_old);
    }
    if (objective_kind == LnsObjective::SUM_SQ) {
        return static_cast<int64_t>(d_new) * d_new - static_cast<int64_t>(d_old) * d_old;
    }
    // P95_SUM: contrib(d) = max(0, d - p95_threshold).
    auto contrib = [thr = p95_threshold](uint32_t d) -> int64_t {
        return d > thr ? static_cast<int64_t>(d) - static_cast<int64_t>(thr) : 0;
    };
    return contrib(d_new) - contrib(d_old);
}


// ============================= Congestion-aware ==============================

// block_free_[b]=1, если блок содержит хоть одну free-клетку. Карта неизменна →
// строится один раз (пересобирается только при смене congestion_block_). Буферы
// main-состояния cong_ — через cong_state_init/cong_reset; island-копии — copy cong_.
void LnsScheduler::cong_build_grid() {
    const uint32_t block = std::max<uint32_t>(1, congestion_block_);
    const uint32_t cols = get_map().get_cols();
    const uint32_t rows = get_map().get_rows();
    const uint32_t grid_cols = (cols + block - 1) / block;
    const uint32_t grid_rows = (rows + block - 1) / block;
    if (!block_free_.empty() && cong_map_cols_ == cols && cong_map_rows_ == rows
            && cong_grid_cols_ == grid_cols && cong_grid_rows_ == grid_rows) {
        return;
    }
    cong_map_cols_  = cols;
    cong_map_rows_  = rows;
    cong_grid_cols_ = grid_cols;
    cong_grid_rows_ = grid_rows;
    const size_t n = static_cast<size_t>(grid_cols) * grid_rows;
    block_free_.assign(n, 0);
    const uint32_t map_size = get_map().get_size();
    for (uint32_t cell = 1; cell < map_size; cell++) {
        if (!get_map().is_free(cell)) {
            continue;
        }
        const int32_t b = cong_block_of(cell);
        if (b >= 0) {
            block_free_[b] = 1;
        }
    }
}


void LnsScheduler::cong_state_init(CongestionState &state) const {
    const size_t n = block_free_.size();
    state.block_load.assign(n, 0);
    state.net.assign(n, 0);
    state.astar_g.assign(n, 0);
    state.astar_from.assign(n, -1);
    state.astar_visit.assign(n, 0);
    state.astar_epoch = 0;
    state.touched.clear();
    state.route_cache.clear();
    state.astar_built = 0;
    state.route_reused = 0;
}


void LnsScheduler::cong_reset() {
    cong_state_init(cong_);
}


int32_t LnsScheduler::cong_block_of(uint32_t cell_1based) const {
    if (cell_1based == 0 || cong_map_cols_ == 0) {
        return -1;
    }
    const uint32_t block = std::max<uint32_t>(1, congestion_block_);
    const uint32_t idx = cell_1based - 1;
    const uint32_t block_row = (idx / cong_map_cols_) / block;
    const uint32_t block_col = (idx % cong_map_cols_) / block;
    return static_cast<int32_t>(block_row * cong_grid_cols_ + block_col);
}


// A* по сетке блоков (4-связность, block_free_, edge-cost 1, манхэттен-эвристика
// consistent). visited через версию-маркер state.astar_visit==epoch → без обнуления
// массивов на каждый вызов. Пройденные блоки (from..to) append в out (с дублями —
// вызывающий дедупит).
void LnsScheduler::cong_block_astar(CongestionState &state, int32_t from_block,
                                    int32_t to_block, std::vector<int32_t> &out) const {
    if (from_block < 0 || to_block < 0) {
        return;
    }
    if (from_block == to_block) {
        out.push_back(from_block);
        return;
    }
    const int32_t grid_cols = static_cast<int32_t>(cong_grid_cols_);
    const int32_t grid_rows = static_cast<int32_t>(cong_grid_rows_);
    const int32_t target_row = to_block / grid_cols;
    const int32_t target_col = to_block % grid_cols;
    auto heuristic = [&](int32_t block) -> uint32_t {
        const int32_t row = block / grid_cols;
        const int32_t col = block % grid_cols;
        const int32_t drow = row > target_row ? row - target_row : target_row - row;
        const int32_t dcol = col > target_col ? col - target_col : target_col - col;
        return static_cast<uint32_t>(drow + dcol);
    };
    state.astar_epoch++;
    const uint32_t epoch = state.astar_epoch;
    using AstarNode = std::pair<uint32_t, int32_t>;  // (f = g + h, block)
    std::priority_queue<AstarNode, std::vector<AstarNode>, std::greater<>> open;
    state.astar_g[from_block]     = 0;
    state.astar_from[from_block]  = -1;
    state.astar_visit[from_block] = epoch;
    open.push({heuristic(from_block), from_block});
    bool found = false;
    constexpr int kNeighborOffsets[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};
    while (!open.empty()) {
        const int32_t block = open.top().second;
        open.pop();
        if (block == to_block) {
            found = true;
            break;
        }
        const uint32_t g = state.astar_g[block];
        const int32_t row = block / grid_cols;
        const int32_t col = block % grid_cols;
        for (const auto &offset : kNeighborOffsets) {
            const int32_t nrow = row + offset[0];
            const int32_t ncol = col + offset[1];
            if (nrow < 0 || ncol < 0 || nrow >= grid_rows || ncol >= grid_cols) {
                continue;
            }
            const int32_t nblock = nrow * grid_cols + ncol;
            if (block_free_[nblock] == 0) {
                continue;
            }
            const uint32_t ng = g + 1;
            if (state.astar_visit[nblock] == epoch && state.astar_g[nblock] <= ng) {
                continue;
            }
            state.astar_g[nblock]     = ng;
            state.astar_from[nblock]  = block;
            state.astar_visit[nblock] = epoch;
            open.push({ng + heuristic(nblock), nblock});
        }
    }
    if (!found) {
        // Грубая сетка (block_free = «есть free-клетка», рёбра не проверяют реальную
        // связность границ) может не найти путь → fallback на концевые блоки.
        out.push_back(from_block);
        out.push_back(to_block);
        return;
    }
    int32_t cur = to_block;
    while (cur >= 0 && state.astar_visit[cur] == epoch) {
        out.push_back(cur);
        if (cur == from_block) {
            break;
        }
        cur = state.astar_from[cur];
    }
}


// Уникальные блоки примерного маршрута агента r по задаче t: block-A* от клетки
// робота через все waypoints. Кэшируется по (r,t) на время solve.
const std::vector<int32_t> &LnsScheduler::cong_route_blocks(CongestionState &state,
                                                            uint32_t r, uint32_t t) const {
    const uint64_t key = (static_cast<uint64_t>(r) << 32) | static_cast<uint64_t>(t);
    auto it = state.route_cache.find(key);
    if (it != state.route_cache.end()) {
        state.route_reused++;
        return it->second;
    }
    state.astar_built++;
    std::vector<int32_t> blocks;
    const uint32_t robot_cell = get_graph().get_pos(robots[r].node).get_pos();
    int32_t cur_block = cong_block_of(robot_cell);
    const auto &targets = task_pool.at(t).targets;
    for (const uint32_t wp : targets) {
        const int32_t to_block = cong_block_of(wp);
        if (to_block < 0) {
            continue;
        }
        cong_block_astar(state, cur_block, to_block, blocks);
        cur_block = to_block;
    }
    std::sort(blocks.begin(), blocks.end());
    blocks.erase(std::unique(blocks.begin(), blocks.end()), blocks.end());
    auto res = state.route_cache.emplace(key, std::move(blocks));
    return res.first->second;
}


void LnsScheduler::cong_stamp(CongestionState &state, uint32_t r, uint32_t t, int32_t sign) const {
    const std::vector<int32_t> &route = cong_route_blocks(state, r, t);
    for (const int32_t b : route) {
        state.block_load[b] += sign;
    }
}


// Свернуть накопленный в state.net/state.touched ход: Δ(Σload²)=Σ_b(2·load_b·net_b+net_b²).
// Пересечения маршрутов (net_b=0) дают нулевой вклад автоматически. Сбрасывает scratch.
double LnsScheduler::cong_finish_delta(CongestionState &state) const {
    int64_t acc = 0;
    for (const int32_t b : state.touched) {
        const int64_t net = static_cast<int64_t>(state.net[b]);
        acc += 2 * static_cast<int64_t>(state.block_load[b]) * net + net * net;
        state.net[b] = 0;
    }
    state.touched.clear();
    return congestion_weight_ * static_cast<double>(acc);
}


double LnsScheduler::cong_delta_repl(CongestionState &state,
                                     uint32_t r, uint32_t t_old, uint32_t t_new) const {
    const std::vector<int32_t> &old_route = cong_route_blocks(state, r, t_old);
    const std::vector<int32_t> &new_route = cong_route_blocks(state, r, t_new);
    for (const int32_t b : old_route) {
        if (state.net[b] == 0) {
            state.touched.push_back(b);
        }
        state.net[b] -= 1;
    }
    for (const int32_t b : new_route) {
        if (state.net[b] == 0) {
            state.touched.push_back(b);
        }
        state.net[b] += 1;
    }
    return cong_finish_delta(state);
}


double LnsScheduler::cong_delta_swap(CongestionState &state,
                                     uint32_t r, uint32_t t1, uint32_t r2, uint32_t t2) const {
    // r: t1→t2, r2: t2→t1. Ссылки на 4 маршрута стабильны (unordered_map node-based).
    const std::vector<int32_t> &r_t1  = cong_route_blocks(state, r, t1);
    const std::vector<int32_t> &r_t2  = cong_route_blocks(state, r, t2);
    const std::vector<int32_t> &r2_t2 = cong_route_blocks(state, r2, t2);
    const std::vector<int32_t> &r2_t1 = cong_route_blocks(state, r2, t1);
    auto accumulate_route = [&state](const std::vector<int32_t> &route, int32_t sign) {
        for (const int32_t b : route) {
            if (state.net[b] == 0) {
                state.touched.push_back(b);
            }
            state.net[b] += sign;
        }
    };
    accumulate_route(r_t1, -1);
    accumulate_route(r2_t2, -1);
    accumulate_route(r_t2, +1);
    accumulate_route(r2_t1, +1);
    return cong_finish_delta(state);
}


double LnsScheduler::congestion_term(const CongestionState &state) const {
    int64_t acc = 0;
    for (const int32_t load : state.block_load) {
        acc += static_cast<int64_t>(load) * static_cast<int64_t>(load);
    }
    return congestion_weight_ * static_cast<double>(acc);
}


} // namespace straple
