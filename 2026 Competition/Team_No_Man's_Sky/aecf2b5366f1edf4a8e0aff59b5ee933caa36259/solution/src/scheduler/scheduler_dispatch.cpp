#include <bridge/shared_env_bridge_internal.hpp>
#include <scheduler/scheduler.hpp>
#include <scheduler/scheduler_metrics.hpp>
#include <scheduler/scheduler_series.hpp>

#include "ActionModel.h"
#include "const.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include <environment/action_model.hpp>
#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/movement_heatmap.hpp>
#include <environment/position.hpp>
#include <bridge/world.hpp>
#include <environment/task.hpp>
#include <scheduler/greedy/greedy_scheduler.hpp>
#include <scheduler/greedy/multi_task_greedy_scheduler.hpp>
#include <scheduler/hungarian/hungarian_greedy_scheduler.hpp>
#include <scheduler/hungarian/component_topk_scheduler.hpp>
#include <scheduler/hungarian/topk_hungarian_greedy_scheduler.hpp>
#include <scheduler/lns/lns2_scheduler.hpp>
#include <scheduler/lns/lns_scheduler.hpp>
#include <scheduler/ssp/ssp_greedy_scheduler.hpp>
#include <utils/config.hpp>
#include <utils/assert.hpp>
#include <utils/debug_log.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

namespace straple::bridge::detail {

// ---------------------------------------------------------------------------
// Greedy task assignment (через straple::GreedyScheduler)
// ---------------------------------------------------------------------------
//
// Бридж между LoRR-типами (SharedEnvironment, ::Task, ::State) и
// straple-типами (World, TaskPool). На каждый такт:
//
//   1. Собирает straple::World из planning_state(env, i) для каждого
//      агента (та же утилита fill_robots_from_roll, что используется
//      EPIBT'ом).
//   2. Конвертирует env->task_pool в straple::TaskPool, срезая
//      уже пройденные waypoint'ы (targets = locations[idx_next_loc..]).
//      is_taken ⇔ idx_next_loc > 0 (робот уже прошёл первый waypoint —
//      задачу нельзя переназначить).
//   3. Прогоняет GreedyScheduler::update → rebuild_dp (параллельно) →
//      solve.
//   4. Пишет результат в proposed_schedule.

[[nodiscard]] straple::TaskPool build_straple_task_pool(
        SharedEnvironment *env, const std::vector<::State> &roll) {
    straple::TaskPool task_pool;
    const int cols = env->cols;
    for (const auto &kv : env->task_pool) {
        const ::Task &lorr = kv.second;
        if (lorr.locations.empty()) {
            continue;
        }
        int start = lorr.idx_next_loc;
        if (start < 0) {
            start = 0;
        }
        if (static_cast<size_t>(start) >= lorr.locations.size()) {
            continue;
        }

        straple::Task st;
        st.task_id = static_cast<uint32_t>(kv.first);
        st.agent_assigned = (lorr.agent_assigned >= 0)
                                    ? static_cast<uint32_t>(lorr.agent_assigned)
                                    : straple::GreedyScheduler::kNoRobot;
        st.targets.reserve(lorr.locations.size() - static_cast<size_t>(start));
        for (size_t j = static_cast<size_t>(start); j < lorr.locations.size(); j++) {
            const int loc = lorr.locations[j];
            if (loc < 0) {
                continue;
            }
            st.targets.push_back(static_cast<uint32_t>(loc + 1));
        }
        if (st.targets.empty()) {
            continue;
        }

        // is_taken — политика переназначения.
        //
        // По LoRR (TaskManager::validate_task_assignment) задачу можно
        // переназначить, пока её владелец не прошёл первый waypoint
        // (idx_next_loc == 0). Но между compute'ом и validate'ом
        // main-thread успевает прогнать simulator.move несколько раз,
        // поэтому переносить задачу от агента, который *вот-вот*
        // достигнет waypoint'а — опасно (race → warning
        // «already opened»).
        //
        // Порог «вот-вот» считается по **Manhattan**-расстоянию
        // (|dx| + |dy|) между клетками агента и первого waypoint'а.
        // HM-расстояние тут не подходит: оно включает штрафы за
        // повороты, и Manhattan=1 может соответствовать HM=3-5 — тогда
        // порог «hm ≤ 1» не ловит реальное «рядом».
        //
        // Правила:
        //   idx_next_loc > 0                             → taken
        //   agent_assigned != -1 и Manhattan(agent, wp0) ≤ 1 → taken
        //   иначе                                        → free
        int manhattan_diag = -1;// для лога
        const char *taken_reason = "";
        if (lorr.idx_next_loc > 0) {
            st.is_taken = true;
            taken_reason = "idx_next_loc>0";
        } else if (lorr.agent_assigned != -1) {
            // Переназначение — RUNTIME-конфиг `scheduler.enable_reassign` (НЕ CMake-
            // макрос). При reassign=ON: is_taken=true только если агент вот-вот дойдёт
            // до первого waypoint'а (Manhattan ≤ 2); далеко → task в free_tasks,
            // scheduler может отдать другому. При reassign=OFF любая owned-задача taken.
            // (prepare_robots_and_task_pool ниже пере-решает is_taken по тому же флагу;
            // здесь держим консистентность для задач вне curr_task_schedule.)
            bool taken = true;
            if (get_config().scheduler.enable_reassign) {
                const size_t ai = static_cast<size_t>(lorr.agent_assigned);
                bool close_enough = false;
                if (ai < roll.size() && cols > 0) {
                    const int agent_loc = roll[ai].location;
                    const int wp_loc = lorr.locations[static_cast<size_t>(start)];
                    if (agent_loc >= 0 && wp_loc >= 0) {
                        const int ax = agent_loc / cols;
                        const int ay = agent_loc % cols;
                        const int wx = wp_loc / cols;
                        const int wy = wp_loc % cols;
                        manhattan_diag = std::abs(ax - wx) + std::abs(ay - wy);
                        // Порог 2 подобран бенчмарком: ≤1 узко (race), ≥3 широко.
                        close_enough = (manhattan_diag <= 2);
                    }
                }
                taken = close_enough;
            }
            st.is_taken = taken;
            taken_reason = taken ? "taken" : "reassignable";
        } else {
            st.is_taken = false;
            taken_reason = "free";
        }
#if LORR_LOG_SCHED >= LORR_LVL_TRACE
        // Построчный лог по каждой задаче, которая в LoRR помечена
        // agent_assigned != -1 (то есть именно те, где наша is_taken-политика
        // может разойтись с LoRR validate). task_id, владелец, idx_next_loc,
        // locations (все waypoint'ы с координатами), Manhattan, решение.
        if (lorr.agent_assigned != -1 || lorr.idx_next_loc > 0) {
            std::ostringstream line;
            line << "[greedy_debug] tick=" << env->curr_timestep
                 << " task=" << kv.first
                 << " agent=" << lorr.agent_assigned
                 << " idx=" << lorr.idx_next_loc
                 << " size=" << lorr.locations.size();
            if (manhattan_diag >= 0) {
                line << " manhattan=" << manhattan_diag;
            }
            line << " is_taken=" << (st.is_taken ? "true" : "false")
                 << " reason=" << taken_reason
                 << " wps=";
            for (size_t j = 0; j < lorr.locations.size(); j++) {
                const int loc = lorr.locations[j];
                if (j > 0) {
                    line << ",";
                }
                if (loc < 0 || cols <= 0) {
                    line << "?";
                } else {
                    line << (loc / cols) << "x" << (loc % cols);
                }
                if (static_cast<int>(j) == lorr.idx_next_loc) {
                    line << "*";// маркер текущего next_loc
                }
            }
            LOG(SCHED, TRACE, line.str());
        }
#endif
        task_pool.insert(st);
    }
    return task_pool;
}

void prepare_robots_and_task_pool(SharedEnvironment *env, World &robots, TaskPool &task_pool) {
    // input snapshot = env->curr_task_schedule (== caller proposed_schedule на
    // запуске планер-потока). Override robots[i].task_id и force is_taken берут
    // именно его, чтобы шедулер видел текущие назначения и не переназначал их.
    constexpr uint32_t no_task_sentinel = std::numeric_limits<uint32_t>::max();
    std::vector<::State> roll(static_cast<size_t>(env->num_of_agents));
    for (int i = 0; i < env->num_of_agents; i++) {
        roll[static_cast<size_t>(i)] = planning_state(env, i);
        clamp_agent_on_grid(env, roll[static_cast<size_t>(i)], "prepare_robots_and_task_pool", i);
    }
    robots = World(static_cast<uint32_t>(env->num_of_agents));
    fill_robots_from_roll(env, robots, roll);
    for (int i = 0; i < env->num_of_agents; i++) {
        int tid = -1;
        if (static_cast<size_t>(i) < env->curr_task_schedule.size()) {
            tid = env->curr_task_schedule[static_cast<size_t>(i)];
        }
        if (tid < 0 || env->task_pool.find(tid) == env->task_pool.end()) {
            robots[static_cast<uint32_t>(i)].task_id = no_task_sentinel;
            robots[static_cast<uint32_t>(i)].target = 0;
            robots[static_cast<uint32_t>(i)].targets.clear();
        } else {
            robots[static_cast<uint32_t>(i)].task_id = static_cast<uint32_t>(tid);
        }
    }
    task_pool = build_straple_task_pool(env, roll);
    // Реконсиляция владельца по curr_task_schedule (авторитетный input шедулера).
    // По умолчанию задача жёстко пинится за владельцем (is_taken=true) — историческое
    // поведение, при котором reassignment по факту выключен (этот цикл затирал
    // решение build_straple_task_pool). При LORR_SCHEDULER_REASSIGN=1 уважаем
    // политику переназначения: задачу можно отдать другому роботу, пока её владелец
    // НЕ прошёл первый waypoint (idx_next_loc==0) И стоит далеко (Manhattan>2) от него.
    const bool reassign_active = get_config().scheduler.enable_reassign;
    const uint32_t reassign_cap = get_config().scheduler.reassign_cap;
    std::vector<std::pair<int, uint32_t>> reassignable;  // (manhattan, tid) для cap
    for (int i = 0; i < env->num_of_agents; i++) {
        int tid = -1;
        if (static_cast<size_t>(i) < env->curr_task_schedule.size()) {
            tid = env->curr_task_schedule[static_cast<size_t>(i)];
        }
        if (tid < 0) {
            continue;
        }
        if (!task_pool.contains(static_cast<uint32_t>(tid))) {
            continue;
        }
        auto &task = task_pool.at(static_cast<uint32_t>(tid));
        task.agent_assigned = static_cast<uint32_t>(i);
        bool taken = true;
        int manh = -1;
        if (reassign_active) {
            const auto it = env->task_pool.find(tid);
            if (it != env->task_pool.end()) {
                const ::Task &lorr = it->second;
                if (lorr.idx_next_loc <= 0) {
                    const int start = lorr.idx_next_loc < 0 ? 0 : lorr.idx_next_loc;
                    const int cols = env->cols;
                    if (start < static_cast<int>(lorr.locations.size()) && cols > 0) {
                        const int agent_loc = roll[static_cast<size_t>(i)].location;
                        const int wp_loc = lorr.locations[static_cast<size_t>(start)];
                        if (agent_loc >= 0 && wp_loc >= 0) {
                            manh = std::abs(agent_loc / cols - wp_loc / cols) +
                                   std::abs(agent_loc % cols - wp_loc % cols);
                            taken = (manh <= 2);
                        }
                    }
                }
            }
        }
        task.is_taken = taken;
        if (reassign_active && !taken && manh >= 0) {
            reassignable.push_back({manh, static_cast<uint32_t>(tid)});
        }
    }
    // Cap: слишком много reassignable → rebuild_dp воркера не успевает (budget-блоут,
    // см. fulfill-A). Пиним обратно БЛИЖАЙШИХ к waypoint'у (меньше всего выгоды от
    // переназначения), оставляя reassignable только `reassign_cap` самых дальних.
    if (reassign_cap > 0 && reassignable.size() > reassign_cap) {
        std::sort(reassignable.begin(), reassignable.end());  // по возрастанию Manhattan
        const size_t to_pin = reassignable.size() - reassign_cap;
        for (size_t k = 0; k < to_pin; k++) {
            const uint32_t tid = reassignable[k].second;
            if (task_pool.contains(tid)) {
                task_pool.at(tid).is_taken = true;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Scheduler dispatch
// ---------------------------------------------------------------------------
//
// Базовый Scheduler живёт в scheduler/scheduler.hpp; конкретные шедулеры — это сами
// straple::GreedyScheduler / LnsScheduler / ... (наследуют Scheduler и реализуют
// get_impl, строя robots/task_pool из env прямо в this). Здесь — общая обвязка:
// тайминг + метрики в Scheduler::get(), фабрика make_scheduler (свежий инстанс на
// вызов), DefaultScheduler (базовое расписание), точка входа schedule_impl.

namespace {

// Статический аккумулятор метрик по SchedulerType. Инстансы шедулеров создаются
// свежими на каждый вызов (make_scheduler), поэтому метрики не могут жить на
// инстансе — копим их здесь. В BACKGROUND-режиме во время warmup ОДИН slot
// пишется ДВУМЯ потоками (worker + синхронный seed) одновременно, поэтому RMW в
// Scheduler::get() сериализуется scheduler_metrics_mutex() (поля — plain, не
// atomic, чтобы не менять read-API в motion_metrics). Чтение метрик —
// post-run, однопоточное.
SchedulerDispatchMetrics &scheduler_metrics_slot(SchedulerType type) {
    static SchedulerDispatchMetrics slots[static_cast<size_t>(SchedulerType::NUM)];
    static SchedulerDispatchMetrics overflow;
    const size_t index = static_cast<size_t>(type);
    if (index >= static_cast<size_t>(SchedulerType::NUM)) {
        return overflow;
    }
    return slots[index];
}

std::mutex &scheduler_metrics_mutex() {
    static std::mutex m;
    return m;
}

// ---------------------------------------------------------------------------
// Reassign-thrash tracker (задача 47) — main-thread only
// ---------------------------------------------------------------------------
//
// Живёт в schedule_impl (единственный вызов — planner-track task_td, один поток).
// На каждый РЕАЛЬНЫЙ тик (гейт по env->system_timestep) сравнивает committed-
// расписание (env->curr_task_schedule) с прошлым тиком и классифицирует смены:
//   • prev жива в пуле и idx_next_loc==0  → thrash (агенту сменили НЕначатую цель);
//   • prev исчезла из пула               → легитимный оборот (finish→reassign);
//   • иначе                              → не считаем.
// Помимо диагностики держит assign_system_tick[agent] — тик, когда текущая задача
// стала назначенной; его читает min-hold apply-lock (reassign_min_hold_ticks).
// Запись — один поток; копия агрегатов снимается под mutex_ (пост-ран read).
class ReassignThrashTracker {
public:
    void observe(const SharedEnvironment *env) {
        if (env == nullptr) {
            return;
        }
        const int agent_count = env->num_of_agents;
        const int now = env->system_timestep;
        if (!initialized_ || static_cast<int>(prev_committed_task_.size()) != agent_count) {
            reset_baseline(env, agent_count, now);
            return;
        }
        if (now <= last_system_tick_) {
            return;  // тот же тик — не двойной счёт (assign-tick уже актуален)
        }
        last_system_tick_ = now;

        std::lock_guard<std::mutex> lock(mutex_);
        metrics_.observed_ticks++;
        long tick_switch_before_open = 0;  // дельты этого интервала (для series-кривых)
        long tick_committed_switch = 0;
        long tick_switch_after_gone = 0;
        long tick_agents_with_task = 0;
        for (int agent = 0; agent < agent_count; agent++) {
            const int cur = committed_task(env, agent);
            if (cur >= 0) {
                tick_agents_with_task++;
            }
            const int prev = prev_committed_task_[static_cast<size_t>(agent)];
            if (cur != prev) {
                metrics_.committed_switch_total++;
                tick_committed_switch++;
                if (prev >= 0) {
                    const ::Task *prev_task = live_task(env, prev);
                    if (prev_task != nullptr && prev_task->idx_next_loc == 0) {
                        metrics_.switch_before_open_total++;
                        tick_switch_before_open++;
                        const uint32_t s = ++switches_before_open_[static_cast<size_t>(agent)];
                        if (s > metrics_.max_switches_before_open) {
                            metrics_.max_switches_before_open = s;
                        }
                        if (ever_thrashed_[static_cast<size_t>(agent)] == 0) {
                            ever_thrashed_[static_cast<size_t>(agent)] = 1;
                            metrics_.agents_ever_thrashed++;
                        }
                    } else if (prev_task == nullptr) {
                        metrics_.switch_after_gone_total++;
                        tick_switch_after_gone++;
                        switches_before_open_[static_cast<size_t>(agent)] = 0;
                    }
                }
                // История для ping-pong guard: задача ДО текущей = старая cur (prev).
                task_before_current_[static_cast<size_t>(agent)] = prev;
                // Частотное окно (для max_switches_per_window guard): скользящее окно
                // reassign_switch_window_ticks, счётчик смен внутри него.
                const int freq_window = static_cast<int>(std::max(
                        1u, get_config().scheduler.reassign_switch_window_ticks));
                if (now - switch_window_start_[static_cast<size_t>(agent)] >= freq_window) {
                    switch_window_start_[static_cast<size_t>(agent)] = now;
                    switch_count_window_[static_cast<size_t>(agent)] = 0;
                }
                switch_count_window_[static_cast<size_t>(agent)]++;
                assign_system_tick_[static_cast<size_t>(agent)] = now;
                prev_committed_task_[static_cast<size_t>(agent)] = cur;
            } else if (cur >= 0) {
                // Задача не менялась; если агент уже прошёл первый waypoint
                // (idx_next_loc>0) — цель «открыта», thrash по ней невозможен → сброс.
                const ::Task *cur_task = live_task(env, cur);
                if (cur_task != nullptr && cur_task->idx_next_loc > 0) {
                    switches_before_open_[static_cast<size_t>(agent)] = 0;
                }
            }
        }
#ifdef LORR_STATS
        // Per-tick точка серии (кривые для viewer). Только под -DLORR_STATS: в
        // submission весь sink компилируется в no-op, память не растёт.
        series_.tick.push_back(static_cast<long>(now));
        series_.switch_before_open.push_back(tick_switch_before_open);
        series_.committed_switch.push_back(tick_committed_switch);
        series_.switch_after_gone.push_back(tick_switch_after_gone);
        series_.agents_with_task.push_back(tick_agents_with_task);
#else
        (void) tick_switch_before_open;
        (void) tick_committed_switch;
        (void) tick_switch_after_gone;
        (void) tick_agents_with_task;
#endif
    }

    // Возраст текущего назначения агента в системных тиках (для min-hold lock).
    // Большое значение при неизвестном агенте → «старая» задача, lock не срабатывает.
    [[nodiscard]] int assignment_age(int agent, int now) const {
        if (agent < 0 || agent >= static_cast<int>(assign_system_tick_.size())) {
            return std::numeric_limits<int>::max();
        }
        return now - assign_system_tick_[static_cast<size_t>(agent)];
    }

    // Задача, которую агент держал НЕПОСРЕДСТВЕННО перед текущей (для ping-pong guard).
    // -1 если неизвестна.
    [[nodiscard]] int previous_task(int agent) const {
        if (agent < 0 || agent >= static_cast<int>(task_before_current_.size())) {
            return -1;
        }
        return task_before_current_[static_cast<size_t>(agent)];
    }

    // Сколько раз агент сменил задачу в ТЕКУЩЕМ окне (для частотного лимита). Если
    // окно истекло (now за пределами window от старта) — 0. 0 при неизвестном агенте.
    [[nodiscard]] uint32_t switches_in_window(int agent, int now, int window) const {
        if (agent < 0 || agent >= static_cast<int>(switch_count_window_.size())) {
            return 0;
        }
        if (now - switch_window_start_[static_cast<size_t>(agent)] >= window) {
            return 0;
        }
        return switch_count_window_[static_cast<size_t>(agent)];
    }

    [[nodiscard]] ReassignThrashMetrics snapshot() {
        std::lock_guard<std::mutex> lock(mutex_);
        return metrics_;
    }

    [[nodiscard]] ReassignThrashSeries snapshot_series() {
        std::lock_guard<std::mutex> lock(mutex_);
        return series_;
    }

private:
    static int committed_task(const SharedEnvironment *env, int agent) {
        if (static_cast<size_t>(agent) < env->curr_task_schedule.size()) {
            return env->curr_task_schedule[static_cast<size_t>(agent)];
        }
        return -1;
    }

    // Живая задача с оставшимся waypoint'ом (idx_next_loc в [0,size)), иначе nullptr
    // (завершена / отсутствует). idx_next_loc==0 ⇒ агент её ещё не начал.
    static const ::Task *live_task(const SharedEnvironment *env, int task_id) {
        const auto it = env->task_pool.find(task_id);
        if (it == env->task_pool.end()) {
            return nullptr;
        }
        const ::Task &task = it->second;
        if (task.idx_next_loc < 0
                || task.idx_next_loc >= static_cast<int>(task.locations.size())) {
            return nullptr;
        }
        return &task;
    }

    void reset_baseline(const SharedEnvironment *env, int agent_count, int now) {
        std::lock_guard<std::mutex> lock(mutex_);
        prev_committed_task_.assign(static_cast<size_t>(agent_count), -1);
        assign_system_tick_.assign(static_cast<size_t>(agent_count), now);
        switches_before_open_.assign(static_cast<size_t>(agent_count), 0u);
        ever_thrashed_.assign(static_cast<size_t>(agent_count), 0);
        task_before_current_.assign(static_cast<size_t>(agent_count), -1);
        switch_window_start_.assign(static_cast<size_t>(agent_count), now);
        switch_count_window_.assign(static_cast<size_t>(agent_count), 0u);
        for (int agent = 0; agent < agent_count; agent++) {
            prev_committed_task_[static_cast<size_t>(agent)] = committed_task(env, agent);
        }
        last_system_tick_ = now;
        initialized_ = true;
    }

    std::mutex mutex_;
    ReassignThrashMetrics metrics_;
    ReassignThrashSeries series_;
    std::vector<int> prev_committed_task_;
    std::vector<int> assign_system_tick_;
    std::vector<uint32_t> switches_before_open_;
    std::vector<char> ever_thrashed_;
    std::vector<int> task_before_current_;    // задача до текущей (ping-pong guard)
    std::vector<int> switch_window_start_;    // старт частотного окна на агента
    std::vector<uint32_t> switch_count_window_; // смен в текущем окне
    int last_system_tick_ = -1;
    bool initialized_ = false;
};

ReassignThrashTracker &reassign_thrash_tracker() {
    static ReassignThrashTracker tracker;
    return tracker;
}

} // namespace

Scheduler::Result Scheduler::get(const Request &request) {
    const TimePoint started = get_now();
    Result result = get_impl(request);
    const double solve_ms =
            std::chrono::duration<double, std::milli>(get_now() - started).count();
    uint64_t assigned_agents = 0;
    for (const int task_id : result.proposed_schedule) {
        if (task_id != -1) {
            assigned_agents++;
        }
    }
    const SchedulerPhaseMs phase = last_phase_ms();
    {
        // BACKGROUND warmup: worker + sync seed пишут один slot одновременно →
        // сериализуем RMW (иначе torn/lost counters, data race / UB).
        std::lock_guard<std::mutex> lock(scheduler_metrics_mutex());
        SchedulerDispatchMetrics &metrics = scheduler_metrics_slot(scheduler_type());
        metrics.calls++;
        metrics.solve_ms_sum += solve_ms;
        metrics.solve_ms_max = std::max(metrics.solve_ms_max, solve_ms);
        metrics.assigned_agents_sum += assigned_agents;
        metrics.update_ms_sum += phase.update_ms;
        metrics.rebuild_dp_time_ms_sum += phase.rebuild_dp_time_ms;
        metrics.solve_phase_ms_sum += phase.solve_ms;
    }
    // Per-tick scheduler-стата → metrics.scheduler.series.* (кривые «как работал
    // шедулер по тикам»). Весь блок под -DLORR_STATS: в submission даже не строим stat
    // и не зовём last_diag_stats() (нулевой overhead; scheduler_observe и так no-op).
    // См. scheduler_series.hpp.
#ifdef LORR_STATS
    // Вырожденный DEFAULT-seed (самый первый вызов процесса, skip_first_tick) — это
    // base-echo, а не «наш» шедулер: mode_used=-1, free_*=0, budget=0. В серию его НЕ
    // пишем, иначе он засоряет ВСЕ кривые вырожденной tick-0 точкой (−1 у mode_used).
    if (scheduler_type() != SchedulerType::DEFAULT) {
        SchedulerInfo stat;
        // system_timestep (Simulator ставит каждый тик, снапшот его копирует), а НЕ
        // curr_timestep — последний у шедулера навсегда 0 (см. ниже про call-counter),
        // отчего серия схлопывалась в tick=0. Зеркало executor'а (env->system_timestep).
        stat.tick = request.env != nullptr ? static_cast<long>(request.env->system_timestep) : 0;
        stat.solve_time_ms = solve_ms;
        stat.preprocess_time_ms = phase.update_ms;  // update(): чистка+построение ДО алгоритма
        stat.rebuild_dp_time_ms = phase.rebuild_dp_time_ms; // rebuild_dp фаза (DpScheduler-семейство)
        // idle = всего − назначенные (proposed_schedule entry != -1).
        stat.agents_without_task =
                static_cast<long>(result.proposed_schedule.size() - assigned_agents);
        stat.n_agents = static_cast<long>(result.proposed_schedule.size());
        stat.scheduler_type = static_cast<int>(scheduler_type());
        const SchedulerDiagStats diag = last_diag_stats();
        stat.mode_used = diag.mode_used;
        stat.refine_churn = diag.refine_churn;
        stat.topk_unique_tasks = diag.topk_unique_tasks;
        stat.budget_remaining_time_ms = static_cast<double>(diag.solve_budget_remaining_us) / 1000.0;
        stat.free_tasks = diag.free_tasks;
        stat.free_agents = diag.free_robots;
        stat.fixed_taken = diag.fixed_taken;
        stat.lns_iters = diag.lns_iters;
        stat.lns_accepted = diag.lns_accepted;
        stat.rdp_exit_deadline = diag.rdp_exit_deadline;
        stat.rdp_robots_processed = diag.rdp_robots_processed;
        stat.hungarian_assigned_real = diag.hungarian_assigned_real;
        stat.hungarian_assigned_dummy = diag.hungarian_assigned_dummy;
        stat.topk_build_time_ms = diag.topk_build_ms;
        stat.hungarian_solve_time_ms = diag.hungarian_ms;
        scheduler_observe(stat);
    }
#endif
    return result;
}

// SchedulerType::DEFAULT — наш стек не запускается; берём базовое расписание из
// env->curr_task_schedule, отбрасывая task_id, которых уже нет в env->task_pool
// (бывшая ветка "else" в schedule_impl). Сюда же маршрутизируется stub /
// skip_first_tick / неизвестный тип.
class DefaultScheduler final : public Scheduler {
public:
    explicit DefaultScheduler(uint32_t threads) : Scheduler(threads) {}

private:
    Result get_impl(const Request &request) override {
        SharedEnvironment *env = request.env;
        Result result;
        result.proposed_schedule.assign(static_cast<size_t>(env->num_of_agents), -1);
        for (int agent_index = 0; agent_index < env->num_of_agents; agent_index++) {
            int task_id = -1;
            if (static_cast<size_t>(agent_index) < env->curr_task_schedule.size()) {
                task_id = env->curr_task_schedule[static_cast<size_t>(agent_index)];
            }
            if (task_id >= 0 && env->task_pool.find(task_id) == env->task_pool.end()) {
                task_id = -1;
            }
            result.proposed_schedule[static_cast<size_t>(agent_index)] = task_id;
        }
        return result;
    }

    SchedulerType scheduler_type() const override {
        return SchedulerType::DEFAULT;
    }
};

// Фабрика инстанса шедулера по типу. Зовётся build-once (worker_loop / held_scheduler),
// инстанс переиспользуется между тиками; каждый класс заново строит robots/task_pool из
// env в своём get_impl. dp[r] персистентен, досоздаётся rebuild_dp'ом oldest-first под
// бюджет persist_dp_rebuild_budget_ms.
std::unique_ptr<Scheduler> make_scheduler(SchedulerType type, uint32_t threads) {
    switch (type) {
        case SchedulerType::GREEDY:                return std::make_unique<straple::GreedyScheduler>(threads);
        case SchedulerType::MULTI_GREEDY:          return std::make_unique<straple::MultiTaskGreedyScheduler>(threads);
        case SchedulerType::HUNGARIAN_GREEDY:      return std::make_unique<straple::HungarianGreedyScheduler>(threads);
        case SchedulerType::TOPK_HUNGARIAN_GREEDY: return std::make_unique<straple::TopkHungarianGreedyScheduler>(threads);
        case SchedulerType::COMPONENT_TOPK_HUNGARIAN: return std::make_unique<straple::ComponentTopkScheduler>(threads);
        case SchedulerType::SSP_GREEDY:            return std::make_unique<straple::SspGreedyScheduler>(threads);
        case SchedulerType::LNS:                   return std::make_unique<straple::LnsScheduler>(threads);
        case SchedulerType::LNS2:                  return std::make_unique<straple::Lns2Scheduler>(threads);
        case SchedulerType::DEFAULT:               return std::make_unique<DefaultScheduler>(threads);
        default:
            break;
    }
    FAILED_ASSERT(226, "make_scheduler: unreachable scheduler_type " + scheduler_type_to_string(type));
    return std::make_unique<DefaultScheduler>(threads);
}

// Build-once holder: инстанс шедулера строится ОДИН раз на (type, threads) и
// переиспользуется между тиками (зеркало make_planner/worker_planner). thread_local —
// каждый поток держит свой инстанс (sync-seed на planner-потоке отдельно от фонового
// worker'а → нет гонок). Свежий env строится в get_impl каждый тик
// (prepare_robots_and_task_pool + update); dp[r] персистентен, rebuild_dp обновляет
// строки oldest-first под бюджет persist_dp_rebuild_budget_ms (недошедшие — stale).
[[nodiscard]] Scheduler &held_scheduler(SchedulerType type, uint32_t threads) {
    thread_local std::unique_ptr<Scheduler> held;
    thread_local SchedulerType held_type = SchedulerType::NUM;
    thread_local uint32_t held_threads = std::numeric_limits<uint32_t>::max();
    if (held == nullptr || held_type != type || held_threads != threads) {
        held = make_scheduler(type, threads);
        held->set_persistent();
        held_type = type;
        held_threads = threads;
    }
    return *held;
}

SchedulerDispatchMetrics active_scheduler_metrics() {
    const SchedulerType sch_type = get_config().scheduler.type;
    if (sch_type == SchedulerType::DEFAULT || sch_type >= SchedulerType::NUM) {
        return {};
    }
    // Копия под мьютексом: BACKGROUND-воркер живёт до atexit и может дописывать
    // slot под тем же мьютексом, пока harness читает метрики при дампе out.json.
    // Возврат const& давал torn double (data race). Читатель (motion_metrics)
    // биндит const& к временной копии — lifetime extension, семантика прежняя.
    std::lock_guard<std::mutex> lock(scheduler_metrics_mutex());
    return scheduler_metrics_slot(sch_type);
}

ReassignThrashMetrics active_reassign_thrash_metrics() {
    return reassign_thrash_tracker().snapshot();
}

ReassignThrashSeries active_reassign_thrash_series() {
    return reassign_thrash_tracker().snapshot_series();
}

namespace {

// Фоновый шедулер (SchedulerMode::BACKGROUND): отдельный поток непрерывно считает
// расписание на снапшоте env, не деля plan-бюджет с планнером. schedule_impl на
// верхнем уровне публикует свежий снапшот (полная копия SharedEnvironment — она
// plain-copyable) и забирает последнее готовое расписание. Снапшот изолирует воркер
// от живого env (его мутит main-поток). HM/graph — процесс-глобальные и read-only
// на Precomputed-картах (warehouse/simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D) → конкуренция с планнером
// безопасна. Аналог STEP у planner.
class AsyncScheduler {
public:
    static AsyncScheduler &instance() {
        static AsyncScheduler inst;
        return inst;
    }

    void submit(const SharedEnvironment &env, SchedulerType type, int tl_ms) {
        bool need_notify = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            scheduler_type_ = type;
            time_limit_ms_ = tl_ms;
            if (!started_) {
                started_ = true;
                worker_ = std::thread([this] { worker_loop(); });
            }
            // Коалесинг: копируем снапшот ТОЛЬКО когда воркер свободен (предыдущий
            // уже взят). Пока воркер занят — пропускаем (он подхватит свежий, когда
            // освободится). Так main-поток не держит лок на копировании каждый вызов
            // и не голодит воркер; число копий ограничено пропускной способностью
            // воркера, а не частотой вызовов schedule_impl.
            if (!has_pending_) {
                pending_snapshot_ = env;  // полная копия — консистентный снапшот
                // scheduler-DHM: замораживаем heatmap здесь (main-поток, где идёт
                // publish) → worker читает приватную копию без гонки на published_.
                // Только при активной фиче (TOPK + dhm_lambda>0) → иначе ноль копий.
                pending_has_heatmap_ =
                        type == SchedulerType::TOPK_HUNGARIAN_GREEDY
                        && get_config().scheduler.topk_hungarian_greedy.dhm_lambda > 0.0;
                if (pending_has_heatmap_) {
                    pending_heatmap_ = get_movement_heatmap();
                }
                has_pending_ = true;
                need_notify = true;
                refresh_signal_.store(true, std::memory_order_relaxed);
            }
        }
        if (need_notify) {
            cv_.notify_one();
        }
    }

    // Возвращает ВЫХОД воркера (out) и его ВХОД (in = snapshot.curr_task_schedule,
    // на котором воркер оптимизировал). Дельта (out!=in) = осознанные изменения
    // воркера; применять надо только их, иначе стейл-расхождение «вход воркера vs
    // живой current» перетасовывает всех агентов (churn).
    [[nodiscard]] bool latest_schedule(std::vector<int> &out, std::vector<int> &in) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_result_) {
            return false;
        }
        out = result_schedule_;
        in = input_schedule_;
        return true;
    }

    // Блокирует вызывающий поток (executor на STEP-boundary), пока scheduler-worker не
    // освободится (нет pending И не считает) либо до deadline. Даёт фоновому шедулеру то
    // же «растянутое» окно, что executor даёт планеру. No-op если воркер не запущен.
    void wait_ready(TimePoint deadline) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!started_) {
            return;
        }
        cv_result_.wait_until(lock, deadline, [this] {
            return stop_ || (!has_pending_ && !busy_);
        });
    }

    // continuous: воркер свободен (запущен, нет pending, не считает). Дешёвая проверка
    // для executor — публиковать ли снапшот каждый тик (иначе копия env/task_pool на
    // main-потоке впустую, пока воркер занят). До первого submit (не started) → true,
    // чтобы первая публикация прошла.
    bool worker_idle() {
        std::lock_guard<std::mutex> lock(mutex_);
        return !has_pending_ && !busy_;
    }

    ~AsyncScheduler() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        cv_.notify_one();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

private:
    void worker_loop() {
        // AgentBall HM: помечаем этот BG-поток → get_hm().get() отдаёт дешёвый Manhattan
        // вместо чтения agent_ball_rows_ (иначе гонка с recompute → SEGV на iron). Для
        // прочих Kind флаг игнорируется. Ставим один раз на весь жизненный цикл потока.
        straple::set_hm_scheduler_thread(true);
        // Инстанс шедулера строится ОДИН раз и переиспользуется между итерациями
        // (пересоздаётся только при смене типа) — dp[r] и timestep_updated переживают
        // между тиками. rebuild_dp каждый тик обновляет dp[r] самых давно-обновлённых
        // роботов под бюджет (persist_dp_rebuild_budget_ms); недошедшие держат dp
        // прошлого тика. env/task_pool берутся из свежего снапшота в get_impl.
        std::unique_ptr<Scheduler> scheduler;
        SchedulerType built_type = SchedulerType::NUM;
        while (true) {
            SharedEnvironment snapshot;
            MovementHeatmap heatmap_snapshot;
            bool has_heatmap = false;
            SchedulerType type = SchedulerType::DEFAULT;
            int tl_ms = 0;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [this] { return has_pending_ || stop_; });
                if (stop_) {
                    return;
                }
                snapshot = std::move(pending_snapshot_);
                if (pending_has_heatmap_) {
                    heatmap_snapshot = std::move(pending_heatmap_);
                    has_heatmap = true;
                    pending_has_heatmap_ = false;
                }
                type = scheduler_type_;
                tl_ms = time_limit_ms_;
                has_pending_ = false;
                // continuous: пропускаем пересчёт, если tick снапшота не изменился с
                // прошлого обработанного — состояние то же, считать заново бессмысленно.
                if (get_config().scheduler.continuous
                        && snapshot.system_timestep == last_processed_tick_) {
                    busy_ = false;
                    cv_result_.notify_all();
                    continue;
                }
                last_processed_tick_ = snapshot.system_timestep;
                busy_ = true;
                refresh_signal_.store(false, std::memory_order_relaxed);
            }
            // Вход, на котором воркер оптимизирует (committed assignment снапшота) —
            // для дельта-применения. scheduler->get не мутирует curr_task_schedule.
            std::vector<int> input = snapshot.curr_task_schedule;
            // Бюджет НЕ делится с планнером; 0 = фактически без лимита (1 час).
            const int budget_ms = tl_ms > 0 ? tl_ms : 3'600'000;
            const TimePoint deadline = get_now() + std::chrono::milliseconds(budget_ms);
            sync_hm_targets(&snapshot, deadline);  // no-op для Precomputed HM
            // Build-once: инстанс строится ОДИН раз и переиспользуется между раундами
            // (зеркало planner worker_planner = make_planner). Свежий снапшот env
            // строится в get_impl каждый раунд (prepare_robots_and_task_pool + update);
            // dp[r] персистентен в инстансе и досоздаётся rebuild_dp'ом под бюджет
            // (см. persist_dp_rebuild_budget_ms, default 300ms).
            if (scheduler == nullptr || built_type != type) {
                scheduler = make_scheduler(type, get_config().threads);
                scheduler->set_persistent();
                built_type = type;
            }
            // congestion_owner=true: фоновый worker — единственный поток-владелец
            // scheduler-DHM в BACKGROUND (seed-sync ниже владельцем НЕ является).
            // heatmap_snapshot — приватная замороженная копия (или nullptr → фича выкл).
            Scheduler::Result result = scheduler->get(
                    {&snapshot, budget_ms, true, &refresh_signal_,
                     has_heatmap ? &heatmap_snapshot : nullptr});
            {
                std::lock_guard<std::mutex> lock(mutex_);
                result_schedule_ = std::move(result.proposed_schedule);
                input_schedule_ = std::move(input);
                has_result_ = true;
                busy_ = false;
            }
            cv_result_.notify_all();
        }
    }

    std::mutex mutex_;
    std::condition_variable cv_;
    std::condition_variable cv_result_;
    std::thread worker_;
    bool started_ = false;
    bool stop_ = false;
    bool has_pending_ = false;
    bool has_result_ = false;
    bool busy_ = false;
    std::atomic<bool> refresh_signal_{false};
    SharedEnvironment pending_snapshot_;
    MovementHeatmap pending_heatmap_;       // frozen heatmap для scheduler-DHM (см. submit)
    bool pending_has_heatmap_ = false;
    std::vector<int> result_schedule_;
    std::vector<int> input_schedule_;
    SchedulerType scheduler_type_ = SchedulerType::DEFAULT;
    int time_limit_ms_ = 1000;
    int last_processed_tick_ = -1;   // continuous: tick последнего пересчитанного снапшота
};

} // namespace

int step_stretch_budget_ms(const SharedEnvironment *env) {
    if (env == nullptr) {
        return 0;
    }
    // period·action_time — та же «растяжка», что executor даёт планеру (зеркалит
    // step_boundary_period в executor_dispatch.cpp: LORR_STEP_PERIOD либо action_cost).
    static const int override_period = [] {
        const char *p = std::getenv("LORR_STEP_PERIOD");
        return (p != nullptr && p[0] != '\0') ? std::atoi(p) : 0;
    }();
    const int action_cost = std::max(1, env->max_counter);
    const int period = override_period > 0 ? override_period : action_cost;
    const int action_time = std::max(1, env->action_time);
    return period * action_time;
}

void async_scheduler_wait_ready(TimePoint deadline) {
    AsyncScheduler::instance().wait_ready(deadline);
}

// LORR_SCHEDULER_CONTINUOUS: executor публикует свежий снапшот (свежие позиции +
// task-кэш, домешанный на boundary) фоновому воркеру КАЖДЫЙ boundary. Воркер крутится
// непрерывно (submit-коалесинг: пока занят — снапшот дропается, освободился — берёт
// свежайший). schedule_impl при continuous НЕ публикует, только забирает latest.
void async_scheduler_submit_fresh(const SharedEnvironment &env) {
    const auto sch_type = get_config().scheduler.type;
    if (backend_straple_stub.load() || sch_type == SchedulerType::DEFAULT
            || sch_type >= SchedulerType::NUM
            || get_config().scheduler.mode != SchedulerMode::BACKGROUND) {
        return;
    }
    AsyncScheduler::instance().submit(
            env, sch_type, get_config().scheduler.background_time_limit_ms);
}

// continuous: воркер свободен → executor стоит опубликовать свежий снапшот (иначе копия
// env/task_pool впустую). Дешёвая проверка под mutex, без копий.
bool async_scheduler_worker_idle() {
    return AsyncScheduler::instance().worker_idle();
}

void schedule_impl(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env) {
    ensure_backend(env);
    if (env == nullptr) {
        return;
    }
    if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents) {
        proposed_schedule.resize(static_cast<size_t>(env->num_of_agents), -1);
    }
    const auto sch_type = get_config().scheduler.type;
    const bool is_straple_scheduler = !backend_straple_stub.load()
            && sch_type != SchedulerType::DEFAULT && sch_type < SchedulerType::NUM;

    // Пропускаем кастомный шедулер на самом первом вызове в процессе:
    // на больших картах (city/warehouse/iron/orz) первый sync_hm_targets строит
    // тысячи Lazy-строк HM и занимает 5+ секунд. LoRR даёт initial_plan_time_limit,
    // и если мы его превысим — initial plan не готов, BaseSystem вызывает
    // simulator.move(), внутри executor читает previous_locations[-1]
    // (инициализированный в -1 в Executor::initialize, обновляется только внутри
    // Executor::process_new_plan при system_timestep == 0) → heap-buffer-overflow
    // в tpg[-1]. В локальной сборке starter-kit Executor — SIGSEGV; в ROLLING
    // executor тест-системы — [Invalid Actions] и 0 задач на fulfill-картах.
    // Возвращаем base schedule (как DEFAULT) → initial plan успевает → HM
    // прогревается асинхронно в следующих вызовах scheduler'а в отдельном
    // planner-потоке.
    //
    // Используем счётчик вызовов, а не env->curr_timestep: env-поле синхронизируется
    // LoRR'ом только когда planner успел вернуться за min_comm_time; при планер-таймауте
    // env->curr_timestep навсегда остался бы 0 и кастомный scheduler никогда не включился.
    static std::atomic<uint64_t> schedule_call_counter{0};
    const uint64_t this_call = schedule_call_counter.fetch_add(1, std::memory_order_relaxed);
    const bool skip_first_tick = is_straple_scheduler && this_call == 0;

    // Reassign-thrash tracker (задача 47): по committed-расписанию ЖИВОГО env, ДО
    // основной логики. Наполняет диагностику (out.json scheduler.reassign.*) и
    // assign-tick для min-hold apply-lock ниже. Один поток (planner-track), гейт по
    // system_timestep внутри observe. skip_first_tick — только baseline (без счёта).
    const bool thrash_track_active = is_straple_scheduler;
    if (thrash_track_active) {
        reassign_thrash_tracker().observe(env);
    }
    const uint32_t reassign_min_hold_ticks = get_config().scheduler.reassign_min_hold_ticks;
    // Warehouse-gate (map-split): на WAREHOUSE-картах (fulfill-A/B/C) применяем
    // warehouse-специфичный margin (дефолт 5, задача 47), на прочих — общий (0, байт-в-байт).
    const uint32_t reassign_switch_margin_pct =
            (get_map_type() == MapType::WAREHOUSE
             && get_config().scheduler.reassign_switch_margin_pct_warehouse > 0u)
                    ? get_config().scheduler.reassign_switch_margin_pct_warehouse
                    : get_config().scheduler.reassign_switch_margin_pct;
    const uint32_t reassign_max_switches_per_window =
            get_config().scheduler.reassign_max_switches_per_window;
    const uint32_t reassign_switch_window_ticks =
            get_config().scheduler.reassign_switch_window_ticks;

    bool handled = false;

    if (is_straple_scheduler && !skip_first_tick
            && get_config().scheduler.mode == SchedulerMode::BACKGROUND) {
        // BACKGROUND: публикуем снапшот воркеру (коалесинг внутри submit) и применяем
        // последнее ГОТОВОЕ расписание. Пока воркер не выдал первый результат —
        // сваливаемся в синхронный seed ниже (та же ветка, что DEFAULT), чтобы не
        // оставлять агентов без целей. После первого результата применяем фон.
        AsyncScheduler &async = AsyncScheduler::instance();
        // STEP-stretch: бюджет воркера = period·action_time (как у планера), иначе
        // фиксированный background_time_limit_ms. Дольше worker считает за окно →
        // executor его дожидается (next_command_step_planner, LORR_SCHEDULER_STEP_STRETCH).
        int background_budget_ms = get_config().scheduler.background_time_limit_ms;
        if (get_config().scheduler.step_stretch
                && get_config().planner.mode == PlannerMode::STEP) {
            const int stretched = step_stretch_budget_ms(env);
            if (stretched > 0) {
                background_budget_ms = stretched;
            }
        }
        // continuous: снапшот публикует executor КАЖДЫЙ boundary (свежие данные) —
        // здесь НЕ публикуем, чтобы не было двух паблишеров с разных потоков; только
        // забираем latest ниже. Иначе (обычный режим) — публикуем снапшот planner-env.
        if (!get_config().scheduler.continuous) {
            async.submit(*env, sch_type, background_budget_ms);
        }
        // Fresh-wait (LORR_SCHEDULER_BG_FRESH_WAIT_MS): дождаться результата
        // ИМЕННО ЭТОГО снапшота вместо last-ready прошлого окна — срезает окно
        // структурного лага назначений. Дедлайн не выходит за остаток
        // plan-бюджета вызова (минус резерв на apply-pass и планер main-потока).
        const int fresh_wait_ms = get_config().scheduler.bg_fresh_wait_ms;
        if (fresh_wait_ms > 0) {
            constexpr int kFreshWaitReserveMs = 250;
            const TimePoint budget_deadline =
                    env->plan_start_time
                    + std::chrono::milliseconds(
                            std::max(0, time_limit_ms - kFreshWaitReserveMs));
            const TimePoint wait_deadline = std::min(
                    get_now() + std::chrono::milliseconds(fresh_wait_ms),
                    budget_deadline);
            if (wait_deadline > get_now()) {
                async.wait_ready(wait_deadline);
            }
        }
        std::vector<int> latest_out;
        std::vector<int> latest_in;
        if (async.latest_schedule(latest_out, latest_in)
                && latest_out.size() == static_cast<size_t>(env->num_of_agents)
                && latest_in.size() == static_cast<size_t>(env->num_of_agents)) {
            // Фоновое расписание посчитано на УСТАРЕВШЕМ снапшоте: задачи могли
            // финишировать/появиться, а агенты — «открыть» (idx_next_loc>0) задачу,
            // которую снапшот считал свободной. Применять latest напрямую нельзя:
            // (а) Entry::update_goal_locations (unmodifiable) делает
            //     env->task_pool[t].locations.at(idx) → operator[] вставляет пустой
            //     Task для несуществующего t → std::out_of_range (краш BG-режима);
            // (б) переназначение уже открытой задачи LoRR-валидатор всё равно
            //     откатит, но планнер потратит окно на цель, которую отберут.
            // Поэтому пере-собираем КОРРЕКТНОЕ расписание против ЖИВОГО env:
            //   pass 1 — пиним за владельцами текущие задачи, которые НЕЛЬЗЯ
            //            переназначать: открытые (idx_next_loc>0) всегда, а при
            //            выключенном reassign — ВСЕ текущие. Иначе воркер на стейл-
            //            снапшоте глобально переоптимизирует (Hungarian нестабилен)
            //            и перетасовывает агентов каждое окно → real→real churn и
            //            шквал schedule errors (task already opened / finished).
            //   pass 2 — ДЕЛЬТА: если воркер осознанно изменил агента
            //            (latest_out≠latest_in) → применяем latest_out; иначе держим
            //            ЖИВОЙ current (воркер его не трогал, стейл-расхождение — не
            //            повод для переназначения). Задача должна быть жива и свободна.
            // Результат валиден по построению: каждый элемент либо -1, либо живая
            // задача без дублей. incoming = текущий proposed_schedule (main-thread
            // мог уже обнулить только что финишировавших) — уважаем его -1.
            const bool reassign_active = get_config().scheduler.enable_reassign;
            // RANDOM-only override: на rand-картах меньший guard (агрессивнее reassign,
            // maze-A/B+room-A/B+rand-A/B/C/D-win iter6/7); на warehouse/iron — консервативный global (низкий guard
            // на 10k-агентной fulfill-A: −1% + 9× sched-errors, iter8). 0 = global везде.
            const uint32_t reassign_guard =
                    (get_config().scheduler.bg_reassign_guard_random > 0
                     && get_map_type() == MapType::RANDOM)
                    ? get_config().scheduler.bg_reassign_guard_random
                    : get_config().scheduler.bg_reassign_guard;
            const std::vector<int> incoming = proposed_schedule;
            auto task_at = [&](int t_id) -> const ::Task * {
                if (t_id < 0) {
                    return nullptr;
                }
                const auto it = env->task_pool.find(t_id);
                if (it == env->task_pool.end()) {
                    return nullptr;
                }
                const ::Task &task = it->second;
                if (task.idx_next_loc < 0
                        || task.idx_next_loc >= static_cast<int>(task.locations.size())) {
                    return nullptr;
                }
                return &task;
            };
            // HM-дистанция от клетки агента (LoRR 0-based) до waypoint (LoRR 0-based),
            // min по 4 ориентациям (как topk hm_from_cell). Для switch-margin guard.
            // UINT32_MAX = недостижимо/невалидно. HM глобален read-only на Precomputed.
            auto hm_agent_to_wp = [&](int agent_loc0, int wp_loc0) -> uint32_t {
                if (agent_loc0 < 0 || wp_loc0 < 0) {
                    return std::numeric_limits<uint32_t>::max();
                }
                const uint32_t target = static_cast<uint32_t>(wp_loc0 + 1);
                const uint32_t cell = static_cast<uint32_t>(agent_loc0 + 1);
                uint32_t best = std::numeric_limits<uint32_t>::max();
                for (uint32_t dir = 0; dir < 4; dir++) {
                    const uint32_t node = get_graph().get_node(Position(cell, dir));
                    if (node == 0) {
                        continue;
                    }
                    const uint32_t d = get_hm().get(node, target);
                    if (d < best) {
                        best = d;
                    }
                }
                return best;
            };
            std::vector<int> rebuilt(static_cast<size_t>(env->num_of_agents), -1);
            std::unordered_set<int> claimed;
            claimed.reserve(static_cast<size_t>(env->num_of_agents) * 2);
            for (int agent_index = 0; agent_index < env->num_of_agents; agent_index++) {
                const int cur = (static_cast<size_t>(agent_index) < env->curr_task_schedule.size())
                        ? env->curr_task_schedule[static_cast<size_t>(agent_index)]
                        : -1;
                if (cur < 0 || incoming[static_cast<size_t>(agent_index)] != cur) {
                    continue;  // не владеет / только что освобождён main-thread'ом
                }
                const ::Task *task = task_at(cur);
                bool must_keep = task != nullptr
                        && (task->idx_next_loc > 0 || !reassign_active);
                // about-to-open guard: при reassign не двигаем задачу, владелец
                // которой уже близко (Manhattan ≤ guard по ЖИВЫМ позициям) к её
                // первому waypoint'у — между apply и validate он может «открыть» её,
                // и переназначение даст "task opened by other" error.
                if (!must_keep && reassign_active && reassign_guard > 0 && task != nullptr
                        && static_cast<size_t>(agent_index) < env->curr_states.size()
                        && env->cols > 0) {
                    const int aloc = env->curr_states[static_cast<size_t>(agent_index)].location;
                    const int wploc = task->locations[static_cast<size_t>(task->idx_next_loc)];
                    if (aloc >= 0 && wploc >= 0) {
                        const int manh = std::abs(aloc / env->cols - wploc / env->cols)
                                + std::abs(aloc % env->cols - wploc % env->cols);
                        if (manh <= static_cast<int>(reassign_guard)) {
                            must_keep = true;
                        }
                    }
                }
                // min-hold apply-lock (задача 47, anti-thrash): не отдаём задачу,
                // полученную < reassign_min_hold_ticks тиков назад — цель не «дрожит»
                // окно-в-окно (агент успевает поехать к ней). Порог на ПРИМЕНЕНИЕ, не
                // cost-discount (тот refuted). Только неоткрытые (idx>0 уже must_keep).
                if (!must_keep && reassign_active && reassign_min_hold_ticks > 0
                        && task != nullptr) {
                    const int age = reassign_thrash_tracker().assignment_age(
                            agent_index, env->system_timestep);
                    if (age >= 0 && age < static_cast<int>(reassign_min_hold_ticks)) {
                        must_keep = true;
                    }
                }
                // ping-pong / частотный / switch-margin guards — только когда воркер
                // ПРЕДЛАГАЕТ сменить cur на другую задачу (w_out). Отклоняют
                // осциллирующие / слишком частые / малополезные смены → reassign не
                // дёргает агента без веской причины. Все порог-на-APPLY, не cost-discount.
                if (!must_keep && reassign_active && task != nullptr) {
                    const int w_out = latest_out[static_cast<size_t>(agent_index)];
                    const int w_in  = latest_in[static_cast<size_t>(agent_index)];
                    const bool worker_switch = (w_out >= 0 && w_out != cur && w_out != w_in);
                    if (worker_switch) {
                        // (1) ping-pong: воркер возвращает на задачу, которую агент держал
                        // непосредственно перед текущей (осцилляция T1→T2→T1).
                        if (get_config().scheduler.reassign_pingpong_guard
                                && w_out == reassign_thrash_tracker().previous_task(agent_index)) {
                            must_keep = true;
                        }
                        // (2) частотный лимит: агент уже сменил задачу max раз в окне.
                        if (!must_keep && reassign_max_switches_per_window > 0) {
                            const uint32_t switches = reassign_thrash_tracker().switches_in_window(
                                    agent_index, env->system_timestep,
                                    static_cast<int>(std::max(1u, reassign_switch_window_ticks)));
                            if (switches >= reassign_max_switches_per_window) {
                                must_keep = true;
                            }
                        }
                        // (3) switch-margin: новая цель ближе к агенту (HM) менее чем на
                        // margin% — копеечный выигрыш, не дёргаем.
                        if (!must_keep && reassign_switch_margin_pct > 0
                                && static_cast<size_t>(agent_index) < env->curr_states.size()) {
                            const ::Task *new_task = task_at(w_out);
                            if (new_task != nullptr) {
                                const int aloc = env->curr_states[static_cast<size_t>(agent_index)].location;
                                const int cur_wp = task->locations[static_cast<size_t>(task->idx_next_loc)];
                                const int new_wp = new_task->locations[static_cast<size_t>(new_task->idx_next_loc)];
                                const uint32_t d_cur = hm_agent_to_wp(aloc, cur_wp);
                                const uint32_t d_new = hm_agent_to_wp(aloc, new_wp);
                                if (d_cur != std::numeric_limits<uint32_t>::max()
                                        && d_new != std::numeric_limits<uint32_t>::max()) {
                                    // держим cur, если new улучшает дистанцию < margin%:
                                    //   d_new >= d_cur·(100−margin)/100 ⟺ 100·d_new ≥ (100−margin)·d_cur
                                    const uint32_t margin = std::min<uint32_t>(100u, reassign_switch_margin_pct);
                                    if (static_cast<uint64_t>(d_new) * 100u
                                            >= static_cast<uint64_t>(d_cur) * (100u - margin)) {
                                        must_keep = true;
                                    }
                                }
                            }
                        }
                    }
                }
                if (must_keep && claimed.insert(cur).second) {
                    rebuilt[static_cast<size_t>(agent_index)] = cur;
                }
            }
            for (int agent_index = 0; agent_index < env->num_of_agents; agent_index++) {
                if (rebuilt[static_cast<size_t>(agent_index)] >= 0) {
                    continue;  // уже запинено в pass 1
                }
                const int w_out = latest_out[static_cast<size_t>(agent_index)];
                const int w_in  = latest_in[static_cast<size_t>(agent_index)];
                int desired;
                if (w_out != w_in) {
                    // Воркер ОСОЗНАННО изменил агента (назначил свободному / переназначил)
                    // — применяем его решение.
                    desired = w_out;
                } else {
                    // Воркер НЕ трогал агента → держим ЖИВОЙ current (без стейл-churn);
                    // если main-thread уже обнулил (задача финишировала) — -1.
                    const int cur = (static_cast<size_t>(agent_index) < env->curr_task_schedule.size())
                            ? env->curr_task_schedule[static_cast<size_t>(agent_index)] : -1;
                    desired = (incoming[static_cast<size_t>(agent_index)] == cur) ? cur : -1;
                }
                const ::Task *desired_task = task_at(desired);
                bool acceptable = desired_task != nullptr;
                // Уже ОТКРЫТУЮ задачу (idx_next_loc>0) можно держать только за её
                // текущим владельцем (curr_task_schedule[agent]==desired). Иначе
                // pass-1 не запинил её (десинк curr_task_schedule), а назначение
                // открытой задачи не-владельцу LoRR-валидатор отвергнет
                // ("task opened by other") → потраченное окно планирования.
                if (acceptable && desired_task->idx_next_loc > 0) {
                    const int cur = (static_cast<size_t>(agent_index) < env->curr_task_schedule.size())
                            ? env->curr_task_schedule[static_cast<size_t>(agent_index)] : -1;
                    acceptable = (desired == cur);
                }
                if (acceptable && claimed.insert(desired).second) {
                    rebuilt[static_cast<size_t>(agent_index)] = desired;
                }
            }
            proposed_schedule = std::move(rebuilt);
            handled = true;
        }
    }

    if (!handled && is_straple_scheduler && !skip_first_tick) {
        // Синхронный путь: DEFAULT-режим, А ТАКЖЕ seed для BACKGROUND пока воркер
        // не выдал первый результат. HM sync — половина бюджета, остальное на
        // scheduler (rebuild_dp / solve).
        const int sync_budget_ms = std::max(1, time_limit_ms / 2);
        const TimePoint sync_deadline = get_now() + std::chrono::milliseconds(sync_budget_ms);
        sync_hm_targets(env, sync_deadline);
        Scheduler &scheduler = held_scheduler(sch_type, get_config().threads);
        // congestion_owner только в чистом DEFAULT(sync)-режиме — там planner-поток
        // единственный, кто трогает scheduler-DHM. В BACKGROUND эта же ветка =
        // seed (worker считает параллельно) → НЕ владелец, иначе гонка на rows_.
        const bool congestion_owner =
                get_config().scheduler.mode == SchedulerMode::DEFAULT;
        const Scheduler::Result result =
                scheduler.get({env, time_limit_ms, congestion_owner});
        // Selective write-back — пишем только изменённые относительно входного
        // snapshot'а (env->curr_task_schedule) записи: main-thread LoRR параллельно
        // обнуляет позиции finished-задач, полный overwrite вернул бы завершённую
        // задачу → "task already finished" в validate_task_assignment.
        for (int agent_index = 0; agent_index < env->num_of_agents; agent_index++) {
            const int input_task_id =
                    (static_cast<size_t>(agent_index) < env->curr_task_schedule.size())
                            ? env->curr_task_schedule[static_cast<size_t>(agent_index)]
                            : -1;
            const int output_task_id = result.proposed_schedule[static_cast<size_t>(agent_index)];
            if (input_task_id != output_task_id) {
                proposed_schedule[static_cast<size_t>(agent_index)] = output_task_id;
            }
        }
        handled = true;
    }

    if (!handled) {
        Scheduler &scheduler = held_scheduler(SchedulerType::DEFAULT, get_config().threads);
        Scheduler::Result result = scheduler.get({env, time_limit_ms});
        proposed_schedule = std::move(result.proposed_schedule);
    }

    // SAFETY INVARIANT (root-cause fix for the BACKGROUND-mode crash).
    // Entry::update_goal_locations (src/Entry.cpp:58, UNMODIFIABLE) runs
    //   env->task_pool[t_id].locations.at(idx_next_loc)
    // where map::operator[] inserts an empty Task for an absent t_id, so any
    // proposed_schedule entry that is not a live task throws std::out_of_range
    // (rethrown via future.get() in BaseSystem::simulate -> std::terminate;
    // observed as the BACKGROUND ".at(0) on size 0" crash). The BACKGROUND
    // selective write-back can RETAIN a stale incoming entry it never
    // re-validated against the current pool. Enforce the contract on the FINAL
    // schedule: every entry is either -1 or a task that exists in
    // env->task_pool with a remaining waypoint. DEFAULT/synchronous paths
    // already emit valid schedules, so this is a no-op for them.
    {
        static std::atomic<uint64_t> nullified_total{0};
        for (int agent_index = 0; agent_index < env->num_of_agents; agent_index++) {
            const int t_id = proposed_schedule[static_cast<size_t>(agent_index)];
            if (t_id < 0) {
                continue;
            }
            const auto it = env->task_pool.find(t_id);
            const bool live = it != env->task_pool.end()
                    && it->second.idx_next_loc >= 0
                    && it->second.idx_next_loc < static_cast<int>(it->second.locations.size());
            if (!live) {
                const uint64_t n = nullified_total.fetch_add(1, std::memory_order_relaxed) + 1;
                if (n <= 8) {
                    DEBUG_LOG("[sched_guard] tick=", env->curr_timestep,
                              " agent=", agent_index,
                              " nullified stale task_id=", t_id,
                              " (absent or no remaining waypoint); cumulative=", n);
                }
                proposed_schedule[static_cast<size_t>(agent_index)] = -1;
            }
        }
    }
}

} // namespace straple::bridge::detail
