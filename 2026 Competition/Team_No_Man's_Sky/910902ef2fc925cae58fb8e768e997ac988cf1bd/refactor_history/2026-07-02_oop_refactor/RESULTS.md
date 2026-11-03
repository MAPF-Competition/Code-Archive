# Итоги рефакторинга OOP-иерархии и багфиксов (2026-07-02)

Ветка: `refactor-1/oop-hierarchy-and-params`. База: `main` (56eec52).
**Компиляция НЕ проверялась** — сервер занят, локальная сборка запрещена. Верификация
— перекрёстным ревью «компиляция глазами»: сверка символов/сигнатур/инклудов грепом
по всему дереву (см. раздел «Верификация»). Перед merge/submit ОБЯЗАТЕЛЕН один
compile-smoke через `run_remote.sh` и A/B флагмана vs baseline (поведение заявлено
байт-идентичным вне закрытого списка багфиксов).

Нетто: **74 файла, +3644 / −7934** (−4290 строк, в основном удаление мёртвых планеров).

## Что сделано (по коммитам)

### 1. Удаление мёртвых планеров (12 PlannerType, 28 файлов)
- `EPIBTX_TICK(+_LNS,+_MICRO)` — устаревший форк EPIBTX; per-tick семантика давно
  портирована в EPIBTX как `reservation_mode==1`. Бенчи отрицательные.
- `MSEPIBTX_TICK(+_LNS)` — полный форк MSEPIBTX с отставшим скорингом + открытый
  SIGSEGV (кампания 2026-06-22).
- `PMSEPIBTX_LNS4..9` + `MSEPIBTX_LNS_ALLSTEPS` — мёртвые May-эксперименты
  (LNS7 — документированная катастрофа, LNS9 нёс WAIT-префикс-баг).
- `TICK_OPPOOL` — 75%-клон TICK_DIJKSTRA.
- `utils/dsu.{hpp,cpp}` — 0 использований.
- **Числовые значения `PlannerType` закреплены явно** (`= N`) — сериализация в
  out.json/CSV сопоставима с историей; дырки в нумерации легальны.
  `planner_type_to_string` переведён на NUM-safe `switch`.
- Синхронно: enum + `info.cpp`-таблицы, dispatch-адаптеры, `benchmark.py`-списки,
  CMake-GLOB, family-предикаты, executor `run_micro_solver`-ветки.
- Осиротевший external step-API MSEPIBTX (`clone_state_from`/`run_lns_phase`/
  `set_seed_for_lns`/`clone_state_from_lns` — единственный потребитель PMSEPIBTX_LNS7
  удалён) вырезан, фазы `solve()` → private.
- **Багфикс:** `DeadlockForceState` (function-local static, мутировался N потоками
  портфелей → UB) → `thread_local`.

### 2. Устранение анти-паттерна «планер держит планер» (главный запрос пользователя)
- `FreshDelegatingPlanner` (make_planner для не-EPIBTX → owned-обёртка, чей
  `get_impl` звал `get_planner(pt).get()` синглтона) **удалён**.
- Единая фабрика `instantiate_planner(pt)` создаёт OWNED-инстанс РЕАЛЬНОГО подкласса;
  `get_planner` (shared-синглтон, DEFAULT, ленивый через `call_once`-кэш) и
  `make_planner` (owned + persistent для EPIBTX-цепочки) используют её общий switch.
  Убрано дублирование 21-кейсного switch.
- Побочно исправлено: `EPIBTX2_LNS` теперь доступен в DEFAULT (раньше отсутствовал
  в get_planner-switch → FAILED_ASSERT).
- Мёртвый `run_planner_horizon` удалён.

### 3. Багфиксы planner-core
- **Б-tick:** `epibtx_persistent_round` (флагманская STEP-ветка) — единственная из 5
  `*_persistent_round`, НЕ штамповавшая `g_epibtx_debug_tick` → в STEP тик навсегда
  −1: LORR_EPIBTX_TRACE/W_REASONS не срабатывали, congestion-EMA коммитилась 1 раз
  за процесс. Добавлен штамп (при дефолтах — фичи off, поведение неизменно).
- Тавтологичный `ASSERT(operations == desires, 41)` в `EPIBT` ctor удалён (`desires`
  инициализируется из `operations` в init-list, до ASSERT не мутируется).

### 4. Bridge / env-унификация / concurrency
- **`utils/env.hpp`** — единые `env_u32/env_int/env_double/env_bool` вместо 3
  copy-paste клонов (graph_guidance, gg_topology_passes) + bridge `env_flag`→делегат.
- **Grid-кэш:** `temp_grid_from_shared_env` (диск round-trip на КАЖДЫЙ plan-call:
  random_device + запись .map + парс + unlink) → `cached_grid_from_shared_env`
  (magic static, карта статична за прогон). 3 call-site на `Grid&`.
- **Init-гонка (Б-init):** `backend_ready`/`backend_straple_stub` → `std::atomic`;
  тело `ensure_backend` → `ensure_backend_impl` под `std::call_once`. Устраняет
  двойной `init_operations()`/OperationsMap при конкурентном входе init_td vs main
  (исторический assert «invalid action»). `init_from_shared_env` упрощён.
- **backtrace warmup:** холостой `::backtrace()` до установки хендлеров (первый вызов
  на glibc грузит libgcc через malloc — не async-signal-safe).
- **Magic-static** для 3 ленивых env-кэшей (`action_model_agent_size`,
  `delay_prefix_ticks_from_state`, `wait_repl_stats_enabled`) — фикс data race.
- `planning_state`: недостижимый фолбэк → `k_fallback` вместо `curr_states[0]`
  (состояние чужого агента №0).
- Удалены мёртвые `use_straple_planner()`/`use_straple_scheduler()` без аргументов.

### 5. Scheduler
- **Torn-read метрик:** `active_scheduler_metrics()` возвращал `const&` на slot,
  дописываемый BACKGROUND-воркером (живёт до atexit) под мьютексом, пока harness
  читает при дампе → data race. Теперь возврат КОПИИ под `scheduler_metrics_mutex`.
- `DpScheduler::get_impl` сбрасывает `stats_` на входе (наследники переопределяют
  `update()` без reset, а `rebuild_dp` при n==0 рано выходит → stale `rebuild_dp_ms`).
- Удалён мёртвый public `get_score()` у LnsScheduler/Lns2Scheduler.
- Fix stale-комментария про место определения `step_stretch_budget_ms`.

## Верификация (без компилятора)
- ✅ 0 ссылок на удалённые enum-значения / классы / заголовки (греп по solution/src,
  src, tools, tests, inc, CMakeLists, scripts).
- ✅ `instantiate_planner`-switch покрывает все 21 определённый подкласс.
- ✅ `planner_type_to_string`/`string_to_planner_type` полны против enum.
- ✅ Все atomic-чтения используют `.load()`; namespace extern/def совпадают.
- ✅ Все project-relative `#include` резолвятся в существующие файлы (0 unresolved).
- ✅ Все затронутые .cpp/.hpp — скобочно сбалансированы.
- ✅ `benchmark.py` проходит `py_compile`.
- ⚠️ НЕ проверено компилятором: шаблонные инстанциации, транзитивные инклуды,
  ODR — это ловит только реальная сборка.

## Сознательно отложено (follow-up, в этой ветке НЕ трогалось)
- LNS2 destroy-машинерия (`destroy_max_iters`/`destroy_size`): LNS (не LNS2) реально
  использует `destroy_repair` с общим конфигом — per-field верификация рискованна
  без компилятора.
- Дедуп JV Hungarian ×4 → `hungarian_solver.{hpp,cpp}` (новый TU + CMake explicit list).
- Унификация `update()` через новые хуки; перф-буферы шедулера (нужен replay-diff).
- Shutdown-UAF eager-touch синглтонов (get_dynamic_hm и др. на iron могут OOM при
  преждевременной аллокации — нужна аккуратная валидация каждого getter'а).
- Разрезка `executor_dispatch.cpp` (4800 строк) на TU; SmartPolicyConfig в ctor.
- Встраивание CAUSAL/TFOG в Planner-иерархию (нужен `SharedEnvironment*` в Request).
- Консолидация PMSEPIBTX-портфелей в один параметризованный класс.
- X-macro для enum-осей; вынос kDefaults из заголовка; `--gg` алиас в benchmark.py.
- Унификация фоновых воркеров (`background_worker.hpp`), series-шаблон.

Полный анализ по зонам — `analysis_*.md` в этой папке; план — `charter.md`.
