#pragma once

// ВНУТРЕННИЙ header bridge — не входит в публичный shared_env_bridge.hpp,
// чтобы не плодить зависимости стартер-кита от straple-типов (Robots,
// TaskPool, ActionType). Используется только из solution/-кода.
//
// Цель: сделать helper'ы, ранее жившие исключительно внутри
// shared_env_bridge.cpp (namespace straple::bridge::detail), доступными
// `solution/src/executor/executor_dispatch.cpp` для реализации
// micro_planner v2 — per-tick запуск EPIBT/PIBT-семейства из executor'а.

#include "ActionModel.h"
#include "Plan.h"
#include "States.h"
#include "Tasks.h"
#include <environment/info.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/time.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>

class SharedEnvironment;

// Глобальный (не в straple::bridge::detail) конвертер LoRR ::State counter/action →
// straple::ActionType move_phase. Определён в bridge_state_convert.cpp; объявлен здесь,
// чтобы planner_dispatch.cpp мог его звать.
[[nodiscard]] straple::ActionType lorr_state_to_move_phase(const ::State &st);

namespace straple::bridge::detail {

// Bridge-кэш task data: planner-side и executor-side `SharedEnvironment` —
// разные объекты (`env` vs `exec_env`, см. BaseSystem). `sync_shared_env_executor`
// в unmodifiable `CompetitionSystem.cpp` заполняет в `exec_env` ТОЛЬКО sim-state
// (`simulator.sync_shared_env`); task-данные (task_pool / curr_task_schedule /
// goal_locations) кладутся `task_manager.sync_shared_env` ИСКЛЮЧИТЕЛЬНО в
// planner-side env. Без bridge-кэша executor-сторона `fill_robots_from_roll`
// видит curr_task_schedule[i] = -1 и target = current_cell → planner-в-executor
// (MICRO_PLANNER=ENABLE) возвращает все W. Кэш заполняется в `plan_paths_impl`
// (вызывается при каждом `MAPFPlanner::plan`, в т.ч. при ENABLE — там early-return,
// но снимок делается ДО) и читается из `next_command_micro_planner` через
// backup/restore полей env.
struct TaskDataCache {
    std::vector<std::vector<std::pair<int, int>>> goal_locations;
    std::vector<int> curr_task_schedule;
    std::unordered_map<int, ::Task> task_pool;
    int num_of_agents = 0;
    bool valid = false;
};

[[nodiscard]] TaskDataCache &get_task_data_cache();
[[nodiscard]] std::mutex &task_data_cache_mutex();

// One-time backend init (graph, hm, operations). Идемпотентна.
void ensure_backend(SharedEnvironment *env);

// HM warm-up: dijkstra rows для каждого активного waypoint'а (no-op для
// Precomputed/Manhattan). Дедлайн ограничивает CPU.
void sync_hm_targets(const SharedEnvironment *env, TimePoint deadline);

// Снимок состояния для планирования. Если `env->curr_states[i]`
// определён — оттуда; иначе fallback на `env->system_states`.
[[nodiscard]] const ::State &planning_state(const SharedEnvironment *env, int agent);

// Заполнить out снимком из planning_state(env, i) и зажать в границы карты.
void copy_planning_snapshot(const SharedEnvironment *env, std::vector<::State> &out);

void clamp_agent_on_grid(const SharedEnvironment *env, ::State &st, const char *ctx, int agent_idx);

// Главный helper: мост LoRR ::State → straple::Robot. Заполняет node, pos,
// move_phase, primitive_progress/duration, in_delay, task_id, target,
// priority. Размер `roll` обязан быть == env->num_of_agents.
void fill_robots_from_roll(SharedEnvironment *env, Robots &robots, const std::vector<::State> &roll);

// Конвертер env->task_pool (::Task) → straple::TaskPool: срезает пройденные
// waypoint'ы и проставляет is_taken/agent_assigned. Определён в scheduler_dispatch.cpp,
// вызывается из get_impl каждого шедулера (solution/src/scheduler/greedy/*.cpp).
[[nodiscard]] straple::TaskPool build_straple_task_pool(SharedEnvironment *env, const std::vector<::State> &roll);

// Общий per-call вход для шедулеров: строит robots (fill_robots_from_roll, затем
// override task_id по env->curr_task_schedule) и task_pool (build_straple_task_pool,
// затем force is_taken для текущих назначений). Определён в scheduler_dispatch.cpp,
// вызывается из get_impl каждого шедулера. robots/task_pool перезаписываются целиком.
void prepare_robots_and_task_pool(SharedEnvironment *env, Robots &robots, TaskPool &task_pool);

// EPIBT/EPIBT_LNS/etc. в bridge ассертят, что у каждого робота node != 0.
// Вынесено сюда для использования в executor.
void assert_epibt_robots_graph_ok(const Robots &robots);

// Конвертер из horizon в первый primitive (один на агента).
void epibt_first_primitives_from_horizon(const std::vector<std::vector<ActionType>> &horizon,
        int num_agents, std::vector<ActionType> &at);

// Конвертер straple::ActionType → LoRR ::Action (одна штука).
[[nodiscard]] ::Action straple_action_type_to_lorr(ActionType x);

// Векторный конвертер.
void straple_actions_to_lorr(const std::vector<ActionType> &at, int num_agents, std::vector<::Action> &out);

// EPIBT-семейство (EPIBT, EPIBT_LNS, PEPIBT_LNS, EPIBTX и LNS-/micro-/tick-варианты).
[[nodiscard]] bool planner_is_epibt_family(PlannerType pt);

// MSEPIBTX-семейство (MSEPIBTX[_LNS/_LNS2/_LNS3/_TICK/_TICK_LNS] + PMSEPIBTX_LNS[/2/3]).
[[nodiscard]] bool planner_is_msepibtx_family(PlannerType pt);

// Число макрошагов horizon'а MSEPIBTX-семейства: comm_time / (action_time *
// max_counter) + 1, нижняя граница 1. Знаменатель защищён std::max(1, ...) от
// деления на ноль. Единый источник для bridge (plan_paths_impl) и executor
// (run_micro_solver).
[[nodiscard]] int compute_min_plan_steps(const SharedEnvironment *env);

// Backend-stub флаг: выставляется в ensure_backend (shared_env_bridge.cpp), когда
// тест отключён и наш стек не должен запускаться. Читается из scheduler/planner
// dispatch на других потоках → atomic. Определение — в shared_env_bridge.cpp.
extern std::atomic<bool> backend_straple_stub;

// Scheduler dispatch (определён в scheduler_dispatch.cpp): выбирает straple-шедулер
// по SchedulerType и пишет proposed_schedule. Вызывается из schedule_from_shared_env.
void schedule_impl(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env);

// STEP-stretch (LORR_SCHEDULER_STEP_STRETCH): period·action_time как «растянутый»
// бюджет фонового шедулера и общий дедлайн ожидания. step_stretch_budget_ms и
// async_scheduler_wait_ready оба определены в scheduler_dispatch.cpp
// (async_scheduler_wait_ready блокирует executor, пока scheduler-worker не освободится).
[[nodiscard]] int step_stretch_budget_ms(const SharedEnvironment *env);
void async_scheduler_wait_ready(TimePoint deadline);

// LORR_SCHEDULER_CONTINUOUS: executor публикует свежий снапшот (свежие позиции +
// task-кэш, домешанный на boundary) фоновому scheduler-воркеру КАЖДЫЙ boundary, чтобы
// воркер крутился непрерывно на свежих данных. Определена в scheduler_dispatch.cpp.
void async_scheduler_submit_fresh(const SharedEnvironment &env);
// continuous: воркер свободен → executor публикует свежий снапшот (дешёвая проверка, без копий).
[[nodiscard]] bool async_scheduler_worker_idle();

// Bridge helpers, определённые в bridge/-модулях (shared_env_bridge / bridge_state_convert /
// bridge_action_convert / bridge_logging); объявлены здесь, чтобы planner dispatch
// (planner_dispatch.cpp) и прочие TU могли их звать кросс-TU.
[[nodiscard]] bool env_flag(const char *name);
[[nodiscard]] float action_model_agent_size();
[[nodiscard]] int clamp_cell_index(const SharedEnvironment *env, int loc, const char *ctx, int agent_idx);
[[nodiscard]] int delay_prefix_ticks_from_state(const ::State &st);
// Стартер-китовый Grid из env. Карта неизменна за прогон → строится один раз
// (magic static) и переиспользуется; ActionModelWithRotate держит const Grid&,
// поэтому кэш обязан пережить любую созданную модель.
[[nodiscard]] Grid &cached_grid_from_shared_env(const SharedEnvironment *env);
void log_curr_vs_system_if_debug(const SharedEnvironment *env);
void log_geo_snapshot(const SharedEnvironment *env, const std::vector<::State> &roll,
        const std::vector<::Action> &lo_actions, int plan_idx);
void log_wait_replacements_if_enabled(const std::vector<::Action> &requested_actions,
        const std::vector<::Action> &resolved_actions, ActionModelWithRotate &model, int tick,
        int bridge_plan_idx);
void fill_plan_with_waits_after_first(const std::vector<::Action> &first_col, int min_plan_steps,
        Plan &plan, int num_agents);
void fill_plan_from_epibt_horizon(const std::vector<std::vector<ActionType>> &horizon,
        int min_plan_steps, Plan &plan, int num_agents);

// Planner dispatch entry (определён в planner_dispatch.cpp): выбирает PlannerType-бэкенд
// (PIBT / EPIBT-семейство / TFOG / CAUSAL / DEFAULT) и пишет plan. Вызывается из
// plan_paths_from_shared_env.
void plan_paths_impl(int time_limit_ms, Plan &plan, SharedEnvironment *env);

} // namespace straple::bridge::detail
