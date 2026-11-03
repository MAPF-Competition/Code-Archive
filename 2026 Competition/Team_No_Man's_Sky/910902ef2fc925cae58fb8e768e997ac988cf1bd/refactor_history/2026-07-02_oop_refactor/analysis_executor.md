# Анализ зоны «Executor иерархия + async_step_planner»

Зона: `solution/src/executor/**` (11.7k строк, 20 файлов). Контекст (read-only):
`inc/Executor.h` (extended marker), `src/CompetitionSystem.cpp` (threading model),
`src/motion_metrics.cpp`, `solution/src/planner/planner_dispatch.hpp`,
`solution/src/scheduler/scheduler_dispatch.cpp`, `solution/src/environment/movement_heatmap.hpp`,
`solution/src/utils/head_conflict_guard.hpp`. Стандарт: **C++20** (CMakeLists.txt:4).
Всё ниже верифицировано чтением кода + grep по всему репо; находки прошлых аудитов
(`refactor_history/cleanup_audit.md` PASS 1-3) не переоткрываю, только ссылаюсь.

**Ключевой факт для плана:** executor-каталог подключён к CMake **ЯВНЫМ списком**
(CMakeLists.txt:179-188, ветка extended-marker `process_plan_type` в inc/Executor.h,
detect на CMakeLists.txt:169-171). Любой новый/переименованный .cpp в
`solution/src/executor/` требует правки этого списка. `epibtx_replay`/тесты
executor-файлы НЕ линкуют (CMakeLists.txt:326-338, 375-445) — call-sites вне
solution/src при переименованиях зоны: только `src/motion_metrics.cpp` (includes
`executor/{epibtx_series,executor_series}.hpp`) — модифицируемый кастомный файл.

---

## Карта архитектуры

### Классы и наследование (текущее состояние — уже честное)

```
straple::exec::Executor (база, executor.hpp:46-72; 4 pure virtual: initialize /
process_new_plan / next_command / mcp; поле threads_ — НЕ читается никем)
├── rolling_executor::RollingExecutor final  (executor_rolling_policy.hpp:115; тела —
│     executor_rolling_policy_common.cpp; ROLLING и CHAIN_PUSH = 2 singleton-инстанса
│     одного класса с разными PolicyConfig: rolling_defaults()/chain_push_defaults(),
│     executor_dispatch.cpp:89-116)
├── smart_executor::SmartExecutor final     (executor_smart_policy.{hpp,cpp}; SMART/
│     SMART_CHAIN/SMART_ADAPT/SMART_BEST = ОДИН инстанс, поведение ветвится ЧТЕНИЕМ
│     get_config().executor.type ВНУТРИ класса — см. «Нарушения» Н-1)
├── lookahead_executor::LookaheadExecutor final (executor_lookahead_policy.{hpp,cpp})
├── micro_executor::MicroExecutor final     (executor_micro_policy.{hpp,cpp})
├── priority_tpg_executor::PriorityTpgExecutor final (executor_priority_tpg_policy.{hpp,cpp};
│     ФЛАГМАН; + свободная predict_resolve_external — ActionModel-oracle, юзается
│     dispatch'ем из 6 мест)
└── DefaultExecutor final (локальный класс в executor_dispatch.cpp:4191-4249,
      делегат в DefaultPlanner::execute_* + eval-workaround сброс transient)
```

Диспатч: `exec::get_executor(type, threads)` (executor_dispatch.cpp:4262-4301) —
switch по ExecutorType, **function-local static** singleton на каждый case, возврат
`Executor&`. Вызывается ТОЛЬКО из executor_dispatch.cpp (5 call-sites: 4314, 4360,
4567, 4605, 4798) — инкапсуляция уже хорошая. Персистентность инстанса легитимна:
executor статеен между тиками (blocked-counters и т.п.), в отличие от Scheduler.

### Хост-диспатч (методы ::Executor из inc/Executor.h)

`executor_dispatch.cpp:4307-4800` определяет `::Executor::{initialize, process_new_plan,
next_command, mcp}`. `next_command` — толстый оркестратор (4364-4792): head-on-deadlock
check → delay-age tracking → heatmap-коллектор → STALE_FLUSH → `runBackend` лямбда
(mode-диспатч: STEP → next_command_step_planner; SYNC_STEP → ...sync_step...; TICK →
adaptive_commit | micro_planner; иначе → policy.next_command) → sync
env->staged_actions ← side-channel → опц. STEP_USE_EXECUTOR ре-диспатч в policy →
универсальный apply_head_conflict_guard → launch async worker + busy-wait до
tick-deadline → LORR_STATS серии → exec_diag.

### Оглавление executor_dispatch.cpp (4800 строк — что где лежит)

| Строки | Сущность |
|---|---|
| 1-85 | Шапка (стейл: «трёх policy») + 60 include'ов |
| 87-116 | anon-ns: rolling_defaults()/chain_push_defaults() (PolicyConfig-фабрики) |
| 118-236 | Predict-quality probe `log_predict_mismatch` (вход process_new_plan) |
| 238-372 | Trace-обёртки DEFAULT executor'а (trace_default_next_command/pnp) |
| 374-411 | fwd-decl run_micro_solver; `g_simulator_staged_ptr`; `g_micro_prev_*` (inheritance-state micro/tick) |
| 413-843 | `collect_movement_heatmap_from_execution` — heatmap-коллектор (гейты 5 фич, spread-ядра mode 0-4 + BFS, streak, dyn-GG flow, publish для не-STEP, debug) |
| 845-1183 | `run_micro_solver` — switch по PlannerType (PIBT / EPIBTX_MICRO / PEPIBTX_MICRO_LNS / EPIBTX_TICK / EPIBTX_TICK_MICRO / TICK_DIJKSTRA / TICK_OPPOOL / default→make_planner persistent) + LORR_STATS-блок |
| 1185-1254 | `process_new_plan_micro` — pnp для mode != DEFAULT (регистрация side-channel, политика очистки staged, predicted=system) |
| 1256-1949 | `next_command_micro_planner` — синхронный per-tick/boundary solve: backend, task-cache swap (RAII EnvTaskRestorer), Robots snapshot, solver, stable_plan, TICK-finalizer, 3 вида трейсов (в т.ч. detached-поток JSON-сериализации 1901-1945) |
| 1951-2003 | step-trace шапка; predict_next_{loc,ori}_helper; `async_step_planner_singleton` |
| 2005-3165 | вложенный anon-ns: ~20 env-флаг-аксессоров STEP-пайплайна (singletick/resync/zero_predict/sync_resolve_div|rej|smallmap/pred_fallback_hold/async_step_lns*/step_use_executor/raw_horizon/step_planner_log*), `StepLnsBudgetController`, `StepBoundaryStat`, **ExecDiag** (2440-2656 + exit-коды 70-75), forward_dest_cell, `predict_states_after_action_cost` (1-tick), delay-prefix модель, `predict_states_after_action_cost_multitick` (2910-3091), emit_step_planner_event (compile-guard), `step_boundary_period` |
| 3167-3351 | `launch_async_step_solve_after_guard` — predict → snapshot → task-cache swap → fill_robots → launch |
| 3353-3444 | SYNC_STEP: sync_step_full_budget_enabled + `next_command_sync_step_planner` |
| 3446-3519 | `next_command_tick_adaptive_commit` |
| 3521-4178 | `next_command_step_planner` — consume-сторона STEP: poll/wait, scheduler-stretch, PRED-декомпозиция, zero-predict re-sync (2.4), sync-resolve гейты (2.5), запись horizon в staged (3), HOLD, cold-sync, AIMD-контроллер бюджета + heartbeat, NDJSON-трейс |
| 4183-4304 | `namespace straple::exec`: DefaultExecutor + get_executor |
| 4307-4800 | Определения ::Executor::{initialize, process_new_plan, next_command, mcp} |

### AsyncStepPlanner (async_step_planner.{hpp,cpp})

Чистый воркер-класс: 1 поток (создаётся в ctor при первом обращении к singleton'у,
dispatch:2000-2003), состояния IDLE/RUNNING/DONE, mutex+2 cv. `launch()` блокируется
до idle предыдущего job'а, публикует heatmap/dyn-GG snapshot ПОД локом при idle
(cpp:199-234), submit'ит job. `worker_loop` (cpp:283-811): держит **worker-локальный
persistent planner** (`std::unique_ptr<bridge::detail::Planner> worker_planner`,
cpp:292-293, пересоздание при смене типа), плюс побочные guidance-джобы ПЕРЕД solve
(TrafficFlow compute, dyn-GG rebuild, DHM recompute pre/post-solve) — всё
thread-confined к воркеру, дисциплина publish-at-idle. EPIBTX-серии: воркер заполняет
`EpibtxInfo` из `Planner::Result.diag_*` и зовёт `epibtx_observe` (cpp:738-773) —
байт-в-байт клон блока в dispatch:1140-1176 (см. Клоны К-1).

### Потоковая модель (для оценки гонок; проверено по src/CompetitionSystem.cpp)

- **Main/simulator-поток**: `simulator.move` → `Executor::next_command` каждый тик
  (CompetitionSystem.cpp:256); `Executor::process_new_plan` — тоже main (:237),
  строго между планировочными раундами.
- **Planner-поток** (`task_td`, CompetitionSystem.cpp:243-246): `planner->compute` →
  MAPFPlanner::plan + TaskScheduler::plan — работает ПАРАЛЛЕЛЬНО c simulator.move.
- **AsyncStepPlanner worker** (STEP): читает singletons read-only + published_-буферы.
- **AsyncScheduler worker** (BACKGROUND scheduler, scheduler_dispatch.cpp).
- Env-объектов два: planner-env и exec-env (sync_shared_env_planner/executor,
  CompetitionSystem.cpp:56-66) → полей env исполнитель с планером не делит; общие
  точки — синглтоны (heatmap, HM, config) и bridge::TaskDataCache (под mutex).

---

## Нарушения наследования

- **Н-1 [главное]. SmartExecutor: скрытый type-switch внутри подкласса.**
  4 значения оси (SMART/SMART_CHAIN/SMART_ADAPT/SMART_BEST) отображаются в ОДИН
  инстанс (executor_dispatch.cpp:4272-4277), а различия поведения решаются чтением
  `get_config().executor.type` ИЗНУТРИ класса: `smart_adaptive_window`
  (executor_smart_policy.cpp:92-113, `et == SMART_ADAPT || et == SMART_BEST`) и
  `smart_chain_mcp_enabled` (cpp:133-152, `et == SMART_CHAIN || et == SMART_BEST`).
  Это конфиг-switch там, где по образцу RollingExecutor должен быть **параметр
  конструктора**: RollingExecutor уже делает правильно — один класс, два инстанса с
  разными `PolicyConfig` (dispatch:4264-4270). Фикс: `SmartPolicyConfig{adaptive_window,
  chain_mcp}` в ctor, get_executor конструирует варианты (env-override'ы поверх
  дефолтов сохранить, как apply_env_overrides у Rolling). Классы НЕ плодить —
  вариантность здесь честно конфигурационная (как ROLLING/CHAIN_PUSH); ответ на
  фокус-вопрос: **один класс + PolicyConfig чище, чем 4 подкласса-обёртки**.
- **Н-2. STEP/SYNC_STEP/TICK-режимы — процедурный «теневой executor» мимо иерархии.**
  При mode != DEFAULT `::Executor::process_new_plan` (dispatch:4357-4358) и
  `runBackend` (4485-4566) уходят в свободные функции `*_micro/step/sync_step/
  adaptive_commit` со состоянием в file-scope глобалах: `g_simulator_staged_ptr`
  (:395), `g_micro_prev_*` (:407-411), `g_step_async_warm`/`g_step_async_last_boundary_ts`
  (:2009-2010), `step_lns_budget_controller()` (:2414), `step_current_boundary_stat()`
  (:2432), `step_delay_age()` (:2865), статики в next_command_sync_step_planner:3409 и
  tick_adaptive_commit:3479. Это не wrapper-делегация (паттерна «Executor внутри
  Executor» нет), но это вторая, внеклассовая машина исполнения. Целевая форма: класс
  `StepModeDriver` (НЕ наследник exec::Executor — другой контракт: владеет
  side-channel и AsyncStepPlanner), поля = перечисленные глобалы, методы =
  process_new_plan_micro/next_command_*/launch_after_guard; dispatch держит его
  singleton'ом рядом с get_executor (см. План Ш-3).
- **Н-3. Дублированный предикат «LNS ли worker» (зеркало через 2 TU).**
  `async_step_lns_enabled_here` (dispatch:2215-2252) обязан «зеркалить решение
  worker'а» — список типов EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX захардкожен в dispatch,
  а фактическое поведение определяется make_planner-диспетчеризацией воркера
  (async_step_planner.cpp:705-721). Рассинхрон уже случался (BUGFIX 2026-06-12 в
  комментарии :2225-2229; SIGSEGV-история в :2234-2248). Фикс: единый предикат
  `bool planner_runs_full_budget(PlannerType)` в одном заголовке (async_step_planner.hpp
  или planner_dispatch.hpp), оба места зовут его.
- **Н-4. `mcp` как pure virtual в базе — контракт без вызывающих.** `::Executor::mcp`
  (dispatch:4794-4800) не вызывается НИКЕМ в репо (grep `\.mcp(|->mcp(` по всему
  дереву: только определение и внутренний вызов SmartExecutor::next_command:681;
  starter-kit зовёт свободную `DefaultPlanner::mcp` — default_executor.cpp:236,241).
  Каждый подкласс вынужден реализовывать мёртвый метод (5 реализаций-заглушек).
  Предложение: в базе `virtual bool mcp(...)` с дефолтом FAILED_ASSERT (как у
  DefaultExecutor), у SMART оставить override (используется изнутри); заглушки
  Rolling/Lookahead/Micro/PriorityTpg удалить. `::Executor::mcp`-делегат оставить
  (объявлен в unmodifiable inc/Executor.h:32 — 6 строк defensively).
- **Н-5 (мелочь). PolicyConfig-фабрики rolling_defaults/chain_push_defaults живут в
  dispatch** (dispatch:89-116), а не рядом с классом (executor_rolling_policy.*). При
  разрезке файла переехать к RollingExecutor.

## Баги

- **Б-1 [high, conf 9] LORR_STEP_TRACE: поля predict_states_ms / fill_robots_ms /
  after_guard_total_ms в NDJSON ВСЕГДА 0 — диагностика лжёт.**
  Порядок в тике: `next_command_step_planner` СНАЧАЛА обнуляет stat
  (`stat = StepBoundaryStat{}`, dispatch:3578-3579), в КОНЦЕ печатает boundary-event
  из stat (:4123-4141, эти поля — :4136-4137). Но заполняются они ПОЗЖЕ в этом же
  тике — в `launch_async_step_solve_after_guard` (:3262-3263, :3329-3330, :3349-3350),
  который вызывается из `Executor::next_command` ПОСЛЕ runBackend и guard'а
  (:4695-4701). На следующем boundary reset:3579 стирает записанное до печати. Итог:
  значения вычисляются, но ни разу не печатаются (всегда 0 в трейсе). Влияние —
  только диагностика (LORR_STEP_TRACE), но именно ей меряли «где теряется
  boundary-время». Фикс: не резетить эти 3 поля (печатать launch-тайминги предыдущего
  boundary с комментарием) либо перенести печать boundary-event после launch.
- **Б-2 [medium, conf 8] Data race publish↔read heatmap'а в PlannerMode::DEFAULT.**
  Цепочка: (1) коллектор публикует на main-потоке для всех режимов != STEP —
  dispatch:798-802 (`if (mode != STEP) heatmap.publish()`), publish пишет `published_`
  и `published_max_` без синхронизации (movement_heatmap.hpp:53-55, 86-91);
  (2) в mode=DEFAULT EPIBTX solve работает на **planner-потоке** (task_td,
  CompetitionSystem.cpp:243-256 — конкурентно с simulator.move) и читает
  `get_movement_heatmap().get()/read_max()` (epibtx_score.cpp:157,191);
  (3) гейты включают коллектор на дефолтах (stuck_lambda=3.0 config.hpp:2153,
  stuck_collect_mode=1 :2158, dijkstra_lambda=6.0 :2189 — на RANDOM-картах).
  → конкурентные write/read одних float-векторов = формальный UB; на первом publish
  (resize published_) возможен реальный crash читателя. В STEP (флагман) гонки нет:
  publish только из launch при idle-worker (async_step_planner.cpp:199-234).
  Комментарий-обоснование ветки «остальные режимы: воркера нет → публикуем тут»
  (dispatch:794-797) не учитывает, что в DEFAULT читатель — planner-поток.
  SYNC_STEP/TICK безопасны (solve на main). Фикс: в DEFAULT-режиме публиковать в
  `Executor::process_new_plan` (main, строго между планировочными раундами —
  planner-поток в этот момент гарантированно не работает, CompetitionSystem.cpp:230-246).
- **Б-3 [medium, conf 8, КРОСС-ЗОНА scheduler] AsyncScheduler::submit копирует ВЕСЬ
  MovementHeatmap (включая badness_) на planner-потоке, пока main-коллектор пишет
  badness_ каждый тик.** scheduler_dispatch.cpp:513-516
  (`pending_heatmap_ = get_movement_heatmap()`) с комментарием «main-поток, где идёт
  publish» — комментарий ЛОЖЕН: submit вызывается из schedule_impl →
  TaskScheduler::plan → planner-поток, а writer badness_ — main
  (begin_commit decay dispatch:492-494 + accumulate в emit :584-674). Копирование
  вектора во время конкурентной записи — UB (+ crash-окно на первом
  begin_commit-resize). Гейт: TOPK + `dhm_lambda > 0` (дефолт 0.0, config.hpp:2457) →
  на флагмане спит, но это заявленный экспериментальный scheduler-DHM путь. Фикс на
  стороне scheduler-зоны: копировать `clone_published()` (READ-сторона),
  движок для этого уже есть (movement_heatmap.hpp:76-81).
- **Б-4 [low, conf 9] StepBoundaryStat: got_async/used_cold_sync/rejects_at_this_tick —
  write-only поля.** Записи dispatch:4095-4096, 4121; чтений нет (печать использует
  локальные переменные; grep подтверждает). Мёртвый вес; связан с Б-1 (единственный
  смысл stat — кросс-функционная передача launch-таймингов — сломан).
- **Б-5 [low, conf 8] exec_diag считает «empty staged» = 100% для не-STEP режимов →
  ложный CRIT-73 при включённых diag-asserts.** `exec_diag_update(env,
  g_simulator_staged_ptr)` (dispatch:4790) получает nullptr в mode=DEFAULT (указатель
  ставится только в process_new_plan_micro:1240) → каждый агент-тик учитывается как
  empty_staged (:2497-2511) → empty_pct=100 → при `LORR_EXEC_DIAG_ASSERTS=1` ASSERT 73
  «Planner полностью сломан» (:2643-2647) убьёт ЗДОРОВЫЙ DEFAULT-прогон на тике 4000.
  Дефолт enable_diag_asserts=false → латентно. Фикс: в DEFAULT-режиме передавать
  &env->staged_actions (или скипать staged-метрики при nullptr).
- **Б-6 [low, conf 7] predict_next_loc_helper не проверяет границы карты.**
  dispatch:1967-1977: `case 0: return loc + 1` без проверки края строки/карты (в
  отличие от forward_dest_cell:2682-2695, возвращающего -1). Используется в
  zero-predict offset-поиске (:3741-3766): traj_loc может «перелиться» через край
  строки и теоретически ложно совпасть с eff_loc → неверный offset → выдача неверного
  хвоста горизонта. На валидных планах EPIBTX FW через край не строится → риск мал;
  фикс бесплатен — заменить на forward_dest_cell (-1 = «нет совпадения»).
- **Не-баг (проверено): staged_actions handoff.** Side-channel указатель стабилен
  (внешний vector — поле Simulator; sync перед каждым next_command); все
  читатели/писатели staged — main-поток; worker получает Robots по значению.
- **Не-баг (проверено): predicted_states handoff.** predicted возвращается по значению
  из process_new_plan (main) → Simulator → env->curr_states; все вызовы host-методов
  policy — main-поток.
- **Не-баг (проверено): agent_command sizing.** next_command_micro_planner пишет
  agent_command[i] без resize, но Simulator.cpp:136 всегда даёт вектор размера
  num_of_agents (и все прочие entry-пути resize'ят).
- **Не-баг (проверено): AsyncStepPlanner.** Все переходы состояний под mu_; publish в
  launch строго при state != RUNNING; DHM/TF/dyn-GG recompute worker-confined;
  post-solve DHM читает приватный clone_published (прежний formal-UB закрыт,
  async_step_planner.cpp:776-789).

## Клоны

- **К-1. Блок «Planner::Result.diag_* → EpibtxInfo» ×2, ~35 строк байт-в-байт:**
  executor_dispatch.cpp:1140-1176 (SYNC/TICK-путь) и async_step_planner.cpp:739-773
  (worker). Уже расходятся в мелочах (sync-вариант под `#ifdef LORR_STATS`, worker —
  без). → helper `EpibtxInfo make_epibtx_info(const Planner::Result&, int tick,
  long n, PlannerType)` в epibtx_series.hpp.
- **К-2. RAII EnvTaskRestorer + swap-in из TaskDataCache ×2, ~30 строк:**
  dispatch:1306-1343 (next_command_micro_planner) и :3286-3323
  (launch_async_step_solve_after_guard). → утилита `ScopedTaskDataSwap`.
- **К-3. Тройной клон inheritance-механики в run_micro_solver:** проверка
  `inheritance_valid` (7 условий) + пост-solve снапшот g_micro_prev_loc/ori/n/tick —
  EPIBTX_MICRO (:916-972), PEPIBTX_MICRO_LNS (:987-1025), EPIBTX_TICK_MICRO
  (:1045-1086). → `micro_inheritance_valid(n, timestep)` +
  `micro_snapshot_prev(env, n, timestep)`.
- **К-4. Head-on swap-detection pre-pass ×4:** RollingExecutor::next_command
  (rolling_common.cpp:427-475), SmartExecutor::next_command (smart.cpp:617-661),
  LookaheadExecutor::next_command (lookahead.cpp:170-204), MicroExecutor::next_command
  (micro.cpp:197-235, в цикле по sim-тикам). Первые три почти дословные
  (cell_occupant → opposite-ori → front FW → lower-id wins). → свободная
  `detect_head_on_swaps(...)` (Micro-вариант параметризовать источником loc/ori).
- **К-5. «blocked counters» бухгалтерия ×5:** lazily-resized storage +
  increment/reset по факту FW-движения — rolling_common.cpp:148-160, 599-613;
  smart.cpp:157-169, 593-607; lookahead.cpp:46-51, 318-332; micro.cpp:37-42, 301-315;
  tpg.cpp:1244-1249, 1843-1863. → член базы или mixin `BlockedCounters`.
- **К-6. env-bool парсинг `p[0] != '0' || p[1] != '\0'` ~25 раз в dispatch** (яркие:
  :140-145, :916-922, :987-993, :1045-1051, :1227-1229, :1489-1495, :1648-1652,
  :2069-2078, :2099-2135, :2201-2210, :2304-2329, :3387-3396, :4431-4438, :4503-4506,
  :4533-4539) при живом кэшированном `rolling_executor::env_bool/env_int`
  (rolling_common.cpp:48-100). Тот же пункт был в cleanup_audit tier-2 — для dispatch
  НЕ сделан. → единые env-хелперы; долгосрочно эти ~40 env мигрируют в config
  (см. Контракты п.4).
- **К-7. Action→буква таггеры ×5:** atype_char/action_to_char лямбды ×2 внутри ОДНОЙ
  функции (next_command_micro_planner: :1719-1736 и :1818-1835) + action_tag_impl
  (rolling_common.cpp:106-112) + action_name (tpg.cpp:90-99) + action_to_str
  (executor_trace.cpp:55-64). → одна inline-функция в executor.hpp.
- **К-8. `const int moves[4] = {1, cols, -1, -cols}`** в trace_default_next_command
  (dispatch:257) — при живой `exec::orientation_moves` (executor.hpp:20-22).
- **К-9. Persistent-planner слот ×2:** `static unique_ptr<Planner> micro_planner +
  micro_planner_type` (dispatch:1123-1128) и `worker_planner + worker_planner_type`
  (async_step_planner.cpp:292-293, 711-714) — идентичная ensure-логика. → мини-структ
  `PersistentPlannerSlot{ ensure(pt); }` в planner_dispatch.hpp (согласовать с
  planner-зоной).
- Известное из cleanup_audit (не переоткрываю): дубль `#include <unordered_map>`
  rolling_common.cpp:19-20.

## Мёртвый код

- **М-1. `exec::Executor::threads_` — write-only член базы.** Записывается ctor'ом
  (executor.hpp:55), не читается НИ ОДНИМ policy (grep `threads_` по
  solution/src/executor: только декларация :71 и комментарий :51). Все 7 подклассов
  таскают неиспользуемый параметр. Рекомендация: удалить поле (параметр фабрики
  можно оставить для контракта make_* — но лучше тоже убрать до реальной нужды).
- **М-2. Цепочка mcp вне SMART.** `::Executor::mcp` — 0 вызовов в репо (доказательство
  в Н-4: grep `\.mcp(|->mcp(` по solution/src, src, inc, default_planner — только
  определение dispatch:4799 и SmartExecutor-внутренний smart.cpp:681; starter-kit
  зовёт свободную DefaultPlanner::mcp — default_executor.cpp:236). Недостижимы:
  RollingExecutor::mcp (rolling_common.cpp:624-659), LookaheadExecutor::mcp
  (lookahead.cpp:336-383), MicroExecutor::mcp (micro.cpp:319-339),
  PriorityTpgExecutor::mcp (tpg.cpp:2185-2207), DefaultExecutor::mcp
  (dispatch:4237-4248). План — Н-4.
- **М-3. Write-only поля StepBoundaryStat** (Б-4): got_async, used_cold_sync,
  rejects_at_this_tick (декл. dispatch:2427-2430; записи 4095-4096, 4121; чтений 0).
- **М-4. CMakeLists REMOVE_ITEM для несуществующих файлов:** CMakeLists.txt:175-177
  удаляет из SOURCES `src/ExecutorRollingPolicy.cpp` и `src/RollingExecutor.cpp` —
  файлов НЕТ в дереве (ls src/: остался только src/Executor.cpp; удалены в cleanup
  PASS 1). REMOVE_ITEM — no-op. Убрать 2 строки + поправить комментарий
  CMakeLists:160-168, упоминающий эти файлы.
- Остальное живое: все env-гейтнутые ветки (zero_predict, resync, hold, sync_resolve,
  tick_finalize, stable_plan, STEP_USE_EXECUTOR, trace'ы) имеют включаемые пути и
  бенч-историю в комментариях; `predict_states_after_action_cost` (1-tick) жив под
  LORR_ASYNC_STEP_SINGLETICK (:3251-3252). Мёртвое из прошлых пассов
  (StepPlannerPredictedState, log_raw_line, dbg_total_adds) уже удалено (PASS 2).

## Перф

- **П-1. Busy-wait спин с mutex-локом на каждой итерации** (dispatch:4733-4737):
  `while (now < deadline) { if (!is_running()) break; }`, где `is_running()` берёт
  `mu_` (async_step_planner.cpp:273-276). Миллионы lock/unlock за ~95ms boundary-тика
  + конкуренция за mu_ с воркером в момент его DONE-перехода. Замена: метод
  `AsyncStepPlanner::wait_not_running(TimePoint)` через
  `cv_main_.wait_until(lk, deadline, [&]{ return state_ != State::RUNNING; })` —
  семантика идентична (worker notify_all после DONE, cpp:797), ядро освобождается.
  Риск low.
- **П-2. `env->staged_actions = *g_simulator_staged_ptr` — глубокая копия ВСЕХ staged
  каждый тик** (dispatch:4579-4581, повторно :4654) ради чтения guard'ом
  env->staged_actions (head_conflict_guard.hpp:98-117; side-channel указатель guard
  использует только для write-through :191-196). На 10k агентов — 10k inner-vector
  присваиваний за тик. Вариант: guard читает напрямую из sim_staged_ptr (когда задан).
  Согласовать с utils-зоной; риск medium.
- **П-3. predict_resolve — аллокации на каждый вызов** (tpg.cpp:1140-1228: 8 векторов
  размера n + unordered_map current_bins с per-cell vector'ами). Вызывается: multitick
  predict — period раз на boundary (dispatch:2994); PriorityTpg::next_command —
  каждый тик в mode=DEFAULT (tpg.cpp:2137, E-track горячий путь); плюс гейтнутые
  пути. → scratch-буферы (thread_local/член). Внутри per-agent циклов виртуализации
  нет и не добавлять.
- **П-4. Двойной persistent EPIBTX на весь прогон.** Cold-start STEP создаёт
  `micro_planner` (function-local static, dispatch:1123) — полный persistent-инстанс,
  после первого boundary не нужный (кроме гейтнутых sync-resolve путей), но живущий
  до конца процесса ПАРАЛЛЕЛЬНО worker_planner'у. На fulfill — двойные
  DP/reservation-структуры EPIBTX. → сброс cold-планера после прогрева STEP (если
  sync-resolve гейты выключены). Риск low-medium.
- **П-5. Копия TaskDataCache на каждый boundary** (места К-2): goal_locations +
  curr_task_schedule + task_pool под mutex (dispatch:3290-3301). На boundary, не тик —
  терпимо; отметить, не трогать без замера.
- **П-6. Горячие пути защищены — инвариант подтверждаю.** Виртуальные вызовы только
  на границе тика (1-4 вызова/тик через get_executor); все policy — `final`
  (девиртуализация в TU); солвер — 1 Planner::get на boundary. Наивная ООП-изация
  опасна в: compute_priorities (шаблонные лямбды-провайдеры, tpg.cpp:368-575 — НЕ
  заменять на виртуальные интерфейсы), predict_resolve рекурсия (per-agent),
  decide_go (rolling_common:481-592), emit-лямбда коллектора (dispatch:584-674,
  per-agent×kernel). Там сохранить свободные функции/лямбды/final.

## Устаревшие комментарии / доки

- **У-1.** executor_dispatch.cpp:1-8 — «рантайм-диспатч между **тремя** policy».
  Фактически 8 типов / 6 классов + 3 планер-режимных пути.
- **У-2.** executor.hpp:74-78 (докстринг get_executor) — перечисляет SMART*/ROLLING/
  CHAIN_PUSH/DEFAULT, опуская LOOKAHEAD/MICRO/PRIORITY_TPG (флагман!), которые в
  switch есть (dispatch:4279-4290).
- **У-3.** predict_quality_sink.hpp:21-27 — «Запись в out.json происходит однажды
  через std::atexit ... дописываем 5 массивов» — ЛОЖЬ: реализация пишет
  sidecar-NDJSON и объясняет, почему atexit НЕ работает (driver `_exit(0)`,
  predict_quality_sink.cpp:24-31, 97-101; merge делает benchmark.py). Тот же миф в
  executor_dispatch.cpp:214-215.
- **У-4.** async_step_planner.hpp:62-64 — «ждём короткое время (max
  ~exec_time_limit/5)» — фактически wait до `period*action_time - 5` ≈ 295ms
  (dispatch:3670-3677 с бенч-обоснованием). И hpp:22-23 «EPIBTX::solve()×2» — теперь
  единый make_planner-диспатч любого PlannerType (async_step_planner.cpp:705-721).
- **У-5.** executor_rolling_policy.hpp:3-12 — «Policy (DEFAULT | ROLLING | CHAIN_PUSH
  | SMART)», «SUBMISSION_CONFIG.executor» (давно kDefaults), «behaviour lives in ...
  free functions declared below» (тела давно — методы RollingExecutor).
- **У-6 (кросс-зона bridge).** shared_env_bridge_internal.hpp:127-129 —
  «step_stretch_budget_ms определён в executor_dispatch.cpp» — фактически в
  scheduler_dispatch.cpp:653-667.
- **У-7 (кросс-зона scheduler).** scheduler_dispatch.cpp:513-515 — «замораживаем
  heatmap здесь (main-поток, где идёт publish)» — submit работает на planner-потоке
  (Б-3).
- **У-8.** CMakeLists.txt:160-168, 175-177 — комментарий и REMOVE_ITEM ссылаются на
  удалённые src/{ExecutorRollingPolicy,RollingExecutor}.cpp (М-4).
- **У-9.** executor_series.hpp:15 / epibtx_series.hpp:23 — «(C++17)» при проектном
  C++20 — безвредно, поправить попутно.

## План рефакторинга (шаги)

Каждый шаг компилируем по построению; сборка недоступна — сигнатуры сверять грепом.
Шаги с новыми/удаляемыми .cpp требуют правки ЯВНОГО списка CMakeLists.txt:179-188
(только marker-ветка; S-track else-ветку :189-192 не трогать).
Порядок: Ш-1 → Ш-2 → Ш-3 → Ш-4 → Ш-5 → Ш-6 → Ш-7.

- **Ш-1. Фабрика make_executor по единому паттерну (charter §1) + Н-1 + М-1.**
  `std::unique_ptr<exec::Executor> make_executor(ExecutorType, uint32_t threads)`;
  владелец — dispatch: `static std::unique_ptr<exec::Executor> instance +
  ExecutorType instance_type` (паттерн worker_planner). get_executor остаётся тонкой
  обёрткой (5 call-sites не меняются) либо call-sites → `active_executor()`.
  SmartExecutor получает `SmartPolicyConfig{adaptive_window, chain_mcp}` в ctor
  (фабрика конструирует по типу; env-override'ы сохранить); threads_ убрать из базы.
  Файлы: executor.hpp, executor_dispatch.cpp, executor_smart_policy.{hpp,cpp}.
  Риск: **medium** (семантика persistence — один инстанс на процесс — сохранить).
- **Ш-2. Фиксы Б-1/Б-4 (trace-тайминги + write-only), Б-5 (exec_diag nullptr),
  Б-6 (bounds в predict_next_loc_helper), М-3.** Файлы: executor_dispatch.cpp.
  Риск: **low** (диагностика; Б-6 — поведенческий no-op на валидных планах).
- **Ш-3. Разрезка executor_dispatch.cpp (~4800 → 5-6 TU по ответственности):**
  1) `executor/heatmap_collector.cpp` (+hpp) — collect_movement_heatmap_from_execution
     (413-843) + фикс Б-2 (publish для DEFAULT-режима переносится в
     process_new_plan-путь);
  2) `executor/micro_solver.cpp` — run_micro_solver + g_micro_prev_* (374-411,
     845-1183) с дедупом К-3;
  3) `executor/step_mode_driver.{hpp,cpp}` — класс StepModeDriver (Н-2): поля =
     g_simulator_staged_ptr, warm/last_boundary_ts, budget-controller, boundary-stat,
     delay_age, stale-flush prev; методы = process_new_plan_micro,
     next_command_{micro,step,sync_step,tick_adaptive}, launch_after_guard,
     step_boundary_period; предикт-хелперы приватные;
  4) `executor/exec_diag.cpp` — ExecDiag + checkpoint/ASSERT'ы (2440-2656);
  5) `executor/executor_dispatch.cpp` (остаток ~800 строк) — DefaultExecutor,
     фабрика, ::Executor::* методы, trace_default_* (или в executor_trace.cpp),
     log_predict_mismatch.
  CMake: +4 файла в список :179-188. Риск: **medium-high** (большой механический
  перенос; строго 1-в-1, отдельным коммитом от смысловых правок; символам новых TU
  дать внутреннюю линковку — не создать ODR-конфликтов emit/forward_dest_cell и пр.).
- **Ш-4. Дедупы К-1/К-2/К-7/К-8/К-9** (make_epibtx_info в epibtx_series.hpp;
  ScopedTaskDataSwap; единый action_char; orientation_moves в trace_default;
  PersistentPlannerSlot). Файлы: новые TU из Ш-3, async_step_planner.cpp,
  epibtx_series.hpp, planner_dispatch.hpp. Риск: **low**.
- **Ш-5. Н-3 (единый предикат LNS-worker'а) + П-1 (cv-wait вместо спина).**
  `AsyncStepPlanner::wait_not_running(TimePoint)`; `planner_runs_full_budget(PlannerType)`
  в async_step_planner.hpp. Файлы: async_step_planner.{hpp,cpp}, step_mode_driver.cpp.
  Риск: **low-medium** (тайминг boundary — прогнать флагман-смок).
- **Ш-6. К-4/К-5 (policy-дедупы swap-detect, blocked-counters) + Н-4/М-2 (mcp →
  невиртуальный дефолт FAILED_ASSERT, удалить 4 мёртвых override).** Файлы:
  executor.hpp, все 5 policy .cpp/.hpp. Риск: **medium** (общая утилита обязана дать
  байт-идентичное поведение всех политик — сверять построчно).
- **Ш-7. Комментарии/доки У-1..У-5, У-8, У-9 + перенос epibtx_series.hpp в planner/.**
  Метрики планера живут в executor/; включатели: planner_dispatch.hpp,
  pepibtx_lns2.hpp, async_step_planner.cpp, executor_dispatch.cpp,
  src/motion_metrics.cpp (+docs metrics_viewer.md); header-only → CMake не трогать.
  Риск: **low**. У-6/У-7 и Б-3 — передать зонам bridge/scheduler.

Опционально (после смока): П-2 (guard читает sim_staged напрямую — согласовать с
utils-зоной), П-3 (scratch-буферы predict_resolve), П-4 (release cold-планера).

## Требования к общим контрактам

1. **executor.hpp (зона владеет):** база остаётся 4-методной; mcp → non-pure с
   FAILED_ASSERT-дефолтом (Н-4); threads_ удаляется; добавляется
   `make_executor(ExecutorType, uint32_t) → unique_ptr<Executor>` (charter §1).
   Никакой новой виртуализации внутри policy-циклов (charter §2 соблюдён и сейчас).
2. **planner_dispatch.hpp (зона planner):** сохранить сигнатуры
   `Planner::get(Request)`, `Planner::Result.diag_*`, `make_planner(pt)` — на них
   стоят worker_loop и run_micro_solver. Если planner-зона убирает
   FreshDelegatingPlanner — поведение make_planner для EPIBT/MSEPIBTX-типов должно
   остаться fresh-эквивалентным, иначе меняется worker-путь STEP. Хелпер
   PersistentPlannerSlot (К-9) — согласовать размещение. Перенос epibtx_series.hpp
   в planner/ (Ш-7) — правка их include.
3. **scheduler-зона:** Б-3 (full-copy heatmap на planner-потоке → clone_published) и
   У-7. Правило: новые фоновые читатели heatmap'а — только через приватный снапшот.
4. **config/params-зона:** ~40 теневых `getenv("LORR_STEP_*|LORR_ASYNC_STEP_*|
   LORR_TICK_*|LORR_MICRO_*")` в executor_dispatch.cpp — кандидаты на реестр env
   (их Н-1/Ш-8); в ЭТОМ PR не переносить (объём), зафиксировать контракт «новые
   executor-knobs — только через config.hpp». LORR_STEP_PERIOD читается дважды
   (dispatch:3155-3161 и scheduler_dispatch.cpp:659-662) — при миграции станет одной
   осью.
5. **bridge-зона:** У-6; сигнатуры bridge::detail (ensure_backend,
   fill_robots_from_roll, TaskDataCache+mutex, compute_min_plan_steps,
   clamp_agent_on_grid, straple_action_type_to_lorr, planner_is_*_family,
   step_stretch_budget_ms/async_scheduler_wait_ready) — executor-зона потребитель,
   менять синхронно.
6. **CMake:** правки только явного executor-списка (:179-188) + удаление мёртвых
   REMOVE_ITEM (:175-177); новые executor-TU добавлять ТОЛЬКО в marker-ветку
   (S-track else-ветка не компилирует executor вовсе).
7. **Потоковый инвариант (в charter):** publish() double-buffer синглтонов
   (MovementHeatmap, DynamicGraphGuidance) разрешён только когда все фоновые читатели
   idle; в mode=DEFAULT читатель heatmap'а — planner-поток, publish должен уходить в
   межраундовое окно (Б-2). Полный copy синглтона на чужом потоке запрещён (Б-3).
