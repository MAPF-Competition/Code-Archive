#pragma once

#include <cstdint>
#include <vector>

class SharedEnvironment;
struct Plan;

namespace straple {

// Binds the LoRR competition SharedEnvironment / Plan to Straple graph, heuristics, and planners.
// Planner / scheduler / graph-guidance are selected at runtime from environment
// variables (LORR_PLANNER / LORR_SCHEDULER / LORR_GUIDANCE). Defaults live in
// solution/src/utils/config.hpp and are what the evaluation server uses. The bench
// harness overrides via env per-run, so switching configurations no longer needs
// a recompile. The heavy lifting (switch tables over PlannerType) lives in
// shared_env_bridge.cpp; the thin helpers below are callable from unmodifiable
// start-kit code (src/MAPFPlanner.cpp, src/TaskScheduler.cpp).

void init_from_shared_env(SharedEnvironment *env, int preprocess_time_limit_ms);

void schedule_from_shared_env(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env);

void plan_paths_from_shared_env(int time_limit_ms, Plan &plan, SharedEnvironment *env);

// Lazy HM: подтянуть rows для текущих active targets из env->task_pool.
// Идемпотентно для Precomputed/Manhattan kinds. Должно быть вызвано
// перед get_hm().get(...) если HM построен в Lazy режиме.
//
// Используется executor'ами, которые применяют HM напрямую без bridge
// schedule_from_shared_env / plan_paths_from_shared_env (например
// PRIORITY_TPG executor с use_hm_distance=true на E-track).
void sync_hm_targets_from_shared_env(SharedEnvironment *env);

// Runtime config probes. Read LORR_PLANNER / LORR_SCHEDULER env on first call,
// cache, return true when the planner/scheduler is Straple rather than start-kit
// DEFAULT. Safe to call before init_from_shared_env (caches independently of
// backend state). Used by src/MAPFPlanner.cpp and src/TaskScheduler.cpp to
// dispatch between DefaultPlanner and straple::*.
//
// Также проверяют, включён ли наш кастомный код для текущего теста через
// `is_test_enabled(get_test_type())` — если тест отключён в
// `kDefaults.tests` или через env `LORR_TEST_*`, возвращают `false`, и
// starter-kit едет на DEFAULT-стеке.
//
// Версии с `env` (рекомендуемые) на первом вызове инициализируют
// `get_map_type()` / `get_test_type()` из `env->map_name` / `num_of_agents`
// / `max_counter`, чтобы per-test флаги работали корректно. Версии без
// аргументов оставлены для обратной совместимости — они проверяют только
// тип planner/scheduler из config'а, без per-test fallback'а.
[[nodiscard]] bool use_straple_planner(SharedEnvironment *env);
[[nodiscard]] bool use_straple_scheduler(SharedEnvironment *env);

[[nodiscard]] bool use_straple_planner();
[[nodiscard]] bool use_straple_scheduler();

// Инициализирует `straple::get_test_type()` из `env` (через `get_map_type()` +
// `env->num_of_agents` + `env->max_counter`), если он ещё `UNDEFINED`. Делает
// это идемпотентно — повторные вызовы no-op. Безопасно звать с `env == nullptr`.
//
// Используется внутри `use_straple_planner(env)` / `use_straple_scheduler(env)`
// и в начале `init_from_shared_env`.
void ensure_test_type_initialized(SharedEnvironment *env);

// Тест явно отключён в `kDefaults.tests` или через env `LORR_TEST_<NAME>=0`?
// Если `true` — никакой код (ни наш, ни DEFAULT) НЕ должен запускаться:
// scheduler возвращает `-1` для всех агентов, planner кладёт `W` в каждый
// слот плана, executor возвращает STOP и не строит TPG. Это нужно чтобы
// preprocessing на этой карте занимал околонуля времени (важно для iron,
// где default heuristics инициализируется секундами).
//
// На первом вызове (с env) инициализирует `get_test_type()` через
// `ensure_test_type_initialized`. Безопасно с env=nullptr (вернёт false).
[[nodiscard]] bool is_test_disabled(SharedEnvironment *env);

// То же, но без инициализации test_type'а — возвращает `false` если test_type
// ещё `UNDEFINED`. Используется из мест, где env недоступен (executor
// next_command), и опирается на то что bridge уже инициализировал test_type
// раньше (через MAPFPlanner::initialize / TaskScheduler::initialize).
[[nodiscard]] bool is_test_disabled();



// Все runtime-параметры (planner / scheduler / guidance / executor +
// числа: epibt depth/revisit/micro_cap, greedy source weight, hm
// threshold/manhattan-fallback) — единая точка `straple::get_config()`
// в utils/config.hpp. env override через одноимённые `LORR_*`.

} // namespace straple
