# Анализ зоны «Concurrency-аудит поперёк зон (races/lifetime/atomics)»

Дата: 2026-07-02. Ветка: `refactor-1/oop-hierarchy-and-params`. Аналитик read-only, без сборки.
Все file:line сверены чтением кода в этой сессии. Дефолты конфига сверены по `config.hpp::kDefaults`
(stuck_lambda=3.0 + stuck_random_only=true; dijkstra_lambda=6.0 + random_only=true + warehouse=true;
scheduler dhm_lambda=0.0; tflow_* все 0/false; dyn_gg_* 0; congestion_lambda=0; planner.mode=STEP;
scheduler.mode=BACKGROUND; background_time_limit_ms=1000; step_stretch=false; enable_reassign=true).

## Карта архитектуры (потоки процесса)

Потоки в flagship-прогоне (EPIBTX·STEP + TOPK_HUNGARIAN_GREEDY·BACKGROUND + PRIORITY_TPG):

| # | Поток | Кто порождает | Что делает |
|---|-------|---------------|------------|
| T0 | main (симулятор) | driver | `simulator.move` → `Executor::next_command` каждый тик: heatmap/dyn-GG-коллектор → step-dispatch (poll/wait ASP) → head_conflict_guard → `launch_async_step_solve_after_guard` → spin-pacing; `Executor::process_new_plan`; в конце — out.json (`src/motion_metrics.cpp`) |
| T1 | init_td (preprocess) | `CompetitionSystem.cpp:319` | `Entry::initialize` → `MAPFPlanner/TaskScheduler::initialize` → `init_from_shared_env` → `ensure_backend` (map/graph/GG/HM/operations; внутри `launch_threads`-пулы) |
| T2 | task_td («planner thread», на каждый round) | `CompetitionSystem.cpp:246` | `Entry::compute` → `schedule_impl` (submit в AsyncScheduler / sync-seed) → `update_goal_locations` → `plan_paths_impl` (в STEP: снимок TaskDataCache + ранний выход) |
| T3 | ASP-worker (persistent) | `AsyncStepPlanner` ctor (`executor_dispatch.cpp:2000-2003`) | `worker_loop`: TF compute → dyn-GG rebuild → DHM recompute (`launch_threads(threads)`) → `make_planner->get` (EPIBTX solve; внутри `launch_threads` в `init_smart_dist_dp`/`init_robot_desires`; PEPIBTX — портфель потоков) |
| T4 | AsyncScheduler-worker (persistent) | `scheduler_dispatch.cpp:500` | `worker_loop`: снапшот env → `sync_hm_targets` (в проде no-op, см. ниже) → `make_scheduler->get` (внутри `rebuild_dp` = `launch_threads`) |
| T5 | EpibtxTrafficFlowService-worker (opt-in `tflow_follow`) | `epibtx_tflow_service.cpp:107` | `service_loop`: TF engine compute → COW-снапшот; читает planner-DHM через `get_row` |
| T6 | эфемерные пулы `launch_threads` | HM init / DHM recompute / EPIBTX init / PEPIBTX,PMSEPIBTX портфели / scheduler rebuild_dp | spawn+join на каждый вызов |
| T7 | detached trace-поток (debug `LORR_MICRO_AGENT_TRACE`) | `executor_dispatch.cpp:1901-1945` | одноразовая сериализация json, `detach()` |

Ключевой факт (проверен по `src/CompetitionSystem.cpp:130-265`): **T2 живёт ПАРАЛЛЕЛЬНО T0** —
«while the planner is running, move from previous plans». `env` (planner) и `exec_env` (executor)
— разные объекты, но все straple-синглтоны общие. T0 и T1 тоже параллельны на preprocess:
`std::thread init_td(...); simulator.initialise_executor(...)` (`CompetitionSystem.cpp:319-321`).

### Таблица разделяемых структур

| Структура | Пишет | Читает | Примитив | Дыра |
|---|---|---|---|---|
| `MovementHeatmap.badness_` | T0-коллектор (`executor_dispatch.cpp:437-843`, каждый тик) | T0 `publish()` | однопоточно (main) | копия ВСЕГО объекта на T2 (`scheduler_dispatch.cpp:516`) при `dhm_lambda>0` — **Б4** |
| `MovementHeatmap.published_` | T0 `publish()` (STEP: `async_step_planner.cpp:223` под `mu_` при idle-worker; не-STEP: `executor_dispatch.cpp:798-802`) | T3 + его solve-дети; T2 (копия/TOPK-fallback) | handoff через `AsyncStepPlanner::mu_` (STEP) | чтение живого объекта с T2 в DEFAULT-sync scheduler-mode — **Б8** |
| `DynamicHeuristicMatrix` (planner, `get_dynamic_hm`) | T3 `recompute` (строки — во временные Row, публикация под `rows_mtx_`) | T3+solve-дети (`get` под мьютексом), T5 (`get_row`) | `rows_mtx_` + COW `shared_ptr<const Row>` | корректно; перф-дыра (мьютекс в hot path, **П1**); lifetime — **Б3** |
| `get_scheduler_dynamic_hm` | T4 (`congestion_owner=true`) | T4 | контракт «ровно один поток-владелец» (`scheduler.hpp:64-69`) + внутренний мьютекс | контракт держится кодом ревью, не типом; lifetime — **Б3** |
| `PartitionDynamicHeuristicMatrix` | T3 | T3+solve-дети | однопоточный владелец (T3), `ready_` — plain bool | ок при текущей дисциплине (дети — после записи, happens-before через spawn) |
| `DynamicGraphGuidance.flow_/published_/penalty_` | T0 (flow), T0 publish в launch, T3 rebuild | T3+solve-дети (`penalty()`), gated `ready_` (acquire) | `mu_`-handoff + atomic ready_ | корректно (default-off) |
| `TrafficFlow` (глобальный) | T3 `compute` (STEP) / T2 (MSEPIBTX sync-режим) | T3+solve-дети, `build_anticipatory_penalty` | однопоточный compute→read | `off_path_cache_` мутируется читателями — **Б5** |
| `HeuristicMatrix` | T1 init (полная постройка); `sync_targets` — только Kind::Lazy | все потоки `get()` | НЕТ примитивов | в проде Lazy НЕ создаётся → `get()` read-only → ок; latent-гонка Lazy — **Б1** |
| `TaskDataCache` | T2 (`planner_dispatch.cpp:1865-1872`) | T0 (`executor_dispatch.cpp:1311, 3291`) | `task_data_cache_mutex()` с обеих сторон | корректно; перф (полные копии task_pool под локом, **П4**) |
| `proposed_schedule` (LoRR) | T2 (`Entry::compute`) и T0 (`TaskManager::update_tasks:220` зануляет finished) | оба | НЕТ (unmodifiable дизайн LoRR) | унаследованная гонка; наш `schedule_impl` уже митигирует (incoming-снапшот, selective write-back, `sched_guard`) — **Б11**, не чиним |
| `config` (`mutable_config_instance`) | T1 (`apply_test_config_overrides`, `set_planner_mode/type`, `set_epibtx_congestion_disabled`) | все потоки | нет | гонка только в окне init-параллелизма T0/T1 — покрывается **Б2** |
| `backend_ready`/`init_called`/map_type/test_type | T1 `ensure_backend` и T0 `Executor::initialize` | оба | plain bool check-then-set | **Б2** (двойной init) |
| `g_epibtx_debug_tick` | T3 (`planner_dispatch.cpp:1287,1330,...`), T0 (micro/cold-sync) | T3+портфель-дети (`epibtx_build.cpp`) | оркестровка (main пишет только при idle-worker) | хрупкий инвариант, живой гонки в flagship нет |
| `g_epibtx_congestion` | поток(и), выполняющие `EPIBTX::solve` (`epibtx_solve.cpp:329-352`) | score-потоки | stamp-gate по plain int | **Б6** при PEPIBTX-портфеле + `congestion_lambda>0` |
| метрики planner/scheduler/executor series | T3/T4/T0 (`*_observe` под `*_series_mutex`) | T0 в конце (под тем же мьютексом) | мьютекс с обеих сторон | корректно, КРОМЕ dispatch-агрегата шедулера — **Б7** |
| `g_simulator_staged_ptr`, `sim_staged`, `step_delay_age`, `stuck_prev_*`, exec_diag | T0 | T0 | однопоточно | ок |
| `Randomizer` | per-instance в каждом солвере/потоке портфеля | — | изоляция инстансов | ок |

## Нарушения наследования / структурные анти-паттерны зоны

1. **Три рукописных клона «фоновый воркер»** — один и тот же паттерн
   (mutex + cv + stop_ + pending + result + state), написанный трижды с разными деталями:
   - `AsyncStepPlanner` (`solution/src/executor/async_step_planner.{hpp,cpp}`) — state-enum, 2 cv;
   - `AsyncScheduler` (`solution/src/scheduler/scheduler_dispatch.cpp:485-649`, анонимный ns) — 5 bool-флагов, 2 cv, коалесинг;
   - `EpibtxTrafficFlowService` (`solution/src/planner/traffic_flow/epibtx_tflow_service.{hpp,cpp}`) — atomic running/stop + версии входа + COW-выход.
   Каждый заново решает одни и те же задачи (submit-коалесинг, handoff, shutdown-join) и каждый
   по-своему ошибается (см. Б4, Б7, Б10). Предложение: общий шаблон
   `utils/background_worker.hpp` (`BackgroundWorker<Job, Result>`: submit/poll/wait_until/stop,
   политика коалесинга) + доменные хуки. Это НЕ семейство Planner/Scheduler/Executor, диспатча
   по типу нет — чистое устранение клонов инфраструктуры.
2. **Четыре рукописных «build-once инстанс по типу»**: `worker_planner`+`worker_planner_type`
   (`async_step_planner.cpp:292-293,710-714`), `static micro_planner`+`micro_planner_type`
   (`executor_dispatch.cpp:1123-1128`), `scheduler`+`built_type` в `AsyncScheduler::worker_loop`
   (`scheduler_dispatch.cpp:572-614`), `held_scheduler` thread_local
   (`scheduler_dispatch.cpp:454-465`). Один и тот же кэш «пересоздать при смене типа» —
   вынести в маленький helper (`CachedInstance<Base, TypeEnum>`), уменьшит поверхность ошибок
   при переходе на make_*-фабрики из charter.
3. **`MovementHeatmap` и `DynamicGraphGuidance`** — дублируют паттерн double-buffer
   (begin_commit stamp-gate −2/decay → accumulate → publish → reset;
   `movement_heatmap.cpp:14-83` ≈ `dynamic_graph_guidance.cpp:17-62`). Объединять аккуратно и
   только шаблоном/CRTP (accumulate/add_flow — per-agent hot path, виртуализация запрещена).
4. **Анти-виртуализация (перф-инвариант, НЕ трогать):** `MovementHeatmap::get/read_max`,
   `DynamicGraphGuidance::penalty`, `HeuristicMatrix::get`, `DynamicHeuristicMatrix::row_dist`,
   `TflowSnapshot::*` — header-inline, зовутся из per-op/per-agent циклов миллионы раз за тик.
   Любая «база HeatmapBase с виртуальным get» = девиртуализационный регресс. Виртуальная граница
   зоны — только `Planner::get/get_impl`, `Scheduler::get/get_impl`, `Executor`-методы (раз в тик).

## Баги (гонки, lifetime, UB)

### Б2 [HIGH] Двойной init: `ensure_backend`/`init_from_shared_env` гоняются между main и init_td
- Цепочка: `CompetitionSystem.cpp:319` запускает `init_td` (→ `Entry::initialize` → …→
  `init_from_shared_env` → `ensure_backend`), а СРАЗУ на следующей строке `:321` main зовёт
  `simulator.initialise_executor` → `Executor::initialize` (`executor_dispatch.cpp:4307-4316`) →
  `PriorityTpgExecutor::initialize` → `init_from_shared_env(env, …)`
  (`executor_priority_tpg_policy.cpp:1276`). Параллельно.
- Guard'ы — plain bool check-then-set: `static bool init_called`
  (`shared_env_bridge.cpp:810-815`) и `bool backend_ready` (`:111,:372,:738`). Оба потока могут
  пройти проверку до записи → **двойной конкурентный `ensure_backend`**: двойной
  `init_operations`/постройка graph/HM/GG + конкурентные мутации `config`
  (`apply_test_config_overrides` → `set_planner_mode`, `config.cpp:589-591`).
- Код сам свидетельствует: комментарий `shared_env_bridge.cpp:802-806` — «при повторе наблюдался
  assert "invalid action" в graph::get_to_node (внутренний backend_ready … по каким-то причинам
  не блокирует)». «Какие-то причины» — это и есть эта гонка.
- Фикс: `std::once_flag` + `std::call_once` вокруг тела `ensure_backend` (и убрать дублирующий
  `init_called`). Стоимость — ноль на горячем пути (once после init). Риск low.

### Б3 [HIGH] Shutdown use-after-destroy: порядок разрушения статиков vs живые воркеры
- `async_step_planner_singleton()` (function-local static, `executor_dispatch.cpp:2000-2003`)
  конструируется на первом boundary. Его worker (T3) ЛЕНИВО конструирует другие
  function-local-static синглтоны **со своего потока**: `get_dynamic_hm()` /
  `get_partition_dynamic_hm()` (первый вызов — `async_step_planner.cpp:553-554,589,620`),
  `get_traffic_flow()` (`:402,440`), `get_epibtx_tflow()` (`:503`). Статики разрушаются в
  обратном порядке завершения конструирования ⇒ эти синглтоны (созданы ПОЗЖЕ) разрушаются
  РАНЬШЕ, чем `~AsyncStepPlanner` (join воркера).
- На выходе из main: `~DynamicHeuristicMatrix` (освобождает `rows_`, рушит `rows_mtx_`)
  выполняется, пока T3 может быть в середине `recompute`/`get_smart_dist` (последний launch
  имеет бюджет ~period·action_time; main после последнего тика лишь пишет out.json и выходит) →
  UAF / lock разрушенного мьютекса. **Flagship-реально** на RANDOM/WAREHOUSE
  (dijkstra_lambda=6.0 default). Та же схема: `AsyncScheduler::instance()` (создан на T2) vs
  `get_scheduler_dynamic_hm()` (создан на T4 позже) — гейт `dhm_lambda>0`; и
  `get_epibtx_tflow()`/`get_traffic_flow()` — гейт tflow-флагов.
- Фикс (дёшево, без mutex): в хвосте `ensure_backend` (T1, задолго до первого boundary)
  **эагерно дотронуться** до всех этих синглтонов: `get_movement_heatmap(); get_dynamic_gg();
  get_dynamic_hm(); get_partition_dynamic_hm(); get_scheduler_dynamic_hm(); get_traffic_flow();
  get_epibtx_tflow();` — тогда все они сконструированы РАНЬШЕ ASP/AsyncScheduler и разрушаются
  ПОСЛЕ их join'ов. Плюс комментарий-инвариант. Риск low.

### Б4 [MEDIUM] Копия живого `MovementHeatmap` на planner-потоке (гонка с main-коллектором)
- `scheduler_dispatch.cpp:516`: `pending_heatmap_ = get_movement_heatmap();` — копирует ВЕСЬ
  объект, включая WRITE-буфер `badness_`. Вызов идёт из `schedule_impl` → `AsyncScheduler::submit`,
  т.е. на **T2 (planner thread)**, конкурентно с T0, который каждый тик мутирует `badness_`
  (`begin_commit` decay-цикл + `accumulate`, `executor_dispatch.cpp:492-761`) и на boundary
  пишет `published_` (`publish()` в `async_step_planner.cpp:223`).
- Комментарии лгут о потоке: `scheduler_dispatch.cpp:509-511` и `scheduler.hpp:76-81` — «main-поток
  (где идёт publish()) копирует heatmap при submit». `schedule_impl` НЕ на main (проверено:
  `Entry::compute` живёт в `task_td`, `CompetitionSystem.cpp:246`, параллельно `simulator.move`).
- Окно: gated `dhm_lambda>0` (default 0 → flagship не задет). При включении: steady-state — torn
  float'ы; первые тики — `assign` (realloc) `badness_`/`published_` под чтение → UAF-копия.
- Фикс: копировать только READ-сторону готовым `clone_published()`
  (`movement_heatmap.hpp:76-81`) и защитить пару publish()/clone_published() крошечным мьютексом
  внутри MovementHeatmap (оба вызова — раз в boundary/round, вне per-agent циклов; `accumulate`
  НЕ трогать). Обновить оба лживых комментария. Риск medium (default-off фича).

### Б5 [MEDIUM] `TrafficFlow::off_path_cache_` — mutable-кэш мутируется в const-методе из портфеля
- `traffic_flow.cpp:686-733`: `get_off_path_penalty` при промахе ПИШЕТ в
  `off_path_cache_[r]` (unordered_map). Вызывается из `MSEPIBTX::get_smart_dist`
  (`msepibtx.cpp:389`), который в PMSEPIBTX_LNS* исполняется на `launch_threads(threads_count)`
  портфеле (`pmsepibtx_lns.cpp:43` и все lns2-9) — каждый поток гоняет ВЕСЬ флот ⇒ конкурентные
  insert в одну и ту же map → UB (rehash под читателем).
- Gated: `tflow_off_path_lambda > 0` (default 0.0, `config.hpp:2065`). Сервисный
  `TflowSnapshot::off_path_penalty` кэша сознательно НЕ имеет («Live HM (без кэша — снимок
  immutable…», `epibtx_tflow_service.hpp:39-42`) — авторы про опасность знали, глобальный
  TrafficFlow не дочинили.
- Фикс: `thread_local`-кэш, либо просто убрать кэш из глобального TrafficFlow (feature
  default-off; при включении сравнить на бенче). Риск low.

### Б6 [MEDIUM] `g_epibtx_congestion` — небезопасный commit внутри `solve()` при портфеле
- `epibtx_solve.cpp:329-352`: commit с TOCTOU stamp-gate по plain
  `g_epibtx_congestion_last_commit_tick` и записью в `inline std::vector<float>`
  (`epibtx_internal.hpp:412,419`). При PEPIBTX/PEPIBTX_LNS `solve()` исполняется K потоками
  портфеля параллельно → двойной commit + write-write; читатель — `epibtx_score.cpp:106-108`.
- Gated: `congestion_lambda > 0` (default 0.0, `config.hpp:2132`).
- Фикс: вынести commit из `solve()` на однопоточную границу (worker_loop после `get`, где
  desires финальны), либо атомарный exchange на stamp + оставлять commit только победителю.
  Риск low-medium (default-off).

### Б7 [LOW-MED] Чтение `SchedulerDispatchMetrics` без мьютекса при живом воркере
- Писатель: `Scheduler::get` под `scheduler_metrics_mutex()` (`scheduler_dispatch.cpp:343-354`),
  в т.ч. на T4. Читатель: `src/motion_metrics.cpp:1345` (`active_scheduler_metrics()`) — БЕЗ
  мьютекса (он приватный в анонимном ns TU и наружу не отдан). AsyncScheduler никто не
  останавливает до записи out.json (join — только в static-деструкторе) ⇒ T4 может дописывать
  slot конкурентно с чтением на T0 → torn double в метриках. Series-агрегат при этом читается
  корректно (`motion_metrics.cpp:1176` берёт `scheduler_series_mutex`).
- Фикс: экспортировать `scheduler_dispatch_metrics_snapshot()` (копия под мьютексом) из
  `scheduler_dispatch.cpp` и читать её в motion_metrics (файл кастомный, править можно,
  осторожно). Альтернатива/дополнение: явный `AsyncScheduler::shutdown()` перед дампом
  метрик — но точки вызова в unmodifiable driver нет, поэтому snapshot-API проще. Риск low.

### Б8 [LOW] TOPK congestion: fallback на живой heatmap в DEFAULT(sync)-режиме шедулера
- `topk_hungarian_greedy_scheduler.cpp:219-222`: `heatmap_snapshot_ != nullptr ? *heatmap_snapshot_
  : get_movement_heatmap()` — в sync-режиме (`congestion_owner=true`, snapshot=nullptr,
  `scheduler_dispatch.cpp:858-865`) читает ЖИВОЙ `published_` на T2, пока T0 публикует.
  Не-flagship режим + `dhm_lambda>0`. Фикс объединить с Б4 (clone_published под мини-мьютексом).

### Б1 [LATENT] `HeuristicMatrix::sync_targets` (Kind::Lazy) полностью несинхронизирован
- `heuristic_matrix.cpp:1201-1274`: evict `std::vector<uint16_t>().swap(matrix_[row])`,
  `matrix_[row].resize(...)`, мутации `built_targets_`/`desired_scratch_` — без какого-либо
  примитива; `get()` Lazy-ветка читает `matrix_[row]` lock-free (`heuristic_matrix.hpp:281-307`).
  Вызывается с ЧЕТЫРЁХ потоков: T4 (`scheduler_dispatch.cpp:604`), T2 (`:857`;
  `planner_dispatch.cpp:216,337,656`), T0 (`executor_dispatch.cpp:1303`,
  `executor_priority_tpg_policy.cpp:1365`), T3 (диагностика `run_dhm_comparison` →
  `partition_dynamic_heuristic_matrix.cpp` вызывает `get_hm().sync_targets`).
- **Проверено: в продовом бинаре недостижимо.** `init_hm` (`heuristic_matrix.cpp:1690-1755`)
  никогда не выбирает Lazy (IRON→BlockPDB/Manhattan, GAME→Precomputed, остальные→Precomputed);
  `Kind::Lazy` конструируется только в `tests/heuristic_matrix_{test,benchmark}.cpp`. Все
  продовые `sync_hm_targets` — no-op после init.
- Но: (а) doc лжёт — `readme/guidance/heuristic_matrix.md:12` «Lazy … Нужен для game/orz900d»
  (orz давно Precomputed ~69.5 GiB после pos→row-компакции); (б) комментарий
  `scheduler_dispatch.cpp:686-696` («первый sync_hm_targets строит тысячи Lazy-строк … 5+ секунд»)
  описывает несуществующую конфигурацию; (в) если Lazy вернут (комментарий в init_hm это
  допускает) — мгновенный UB во flagship-топологии потоков.
- Решение: либо задокументировать Lazy как test-only (ASSERT в ctor при production-путях),
  либо при возврате в прод — портировать на COW-паттерн DynamicHeuristicMatrix
  (`rows_mtx_` + `shared_ptr<const Row>` — референс уже в кодовой базе).

### Б9 [LOW, diag-only] `run_dhm_comparison` мутирует глобальный HM с worker-потока
- `partition_dynamic_heuristic_matrix.cpp` (в `run_dhm_comparison`): `get_hm().sync_targets(targets)`
  вызывается на T3 (`async_step_planner.cpp:545`, env `LORR_DHM_COMPARE=1`). На Precomputed —
  no-op; на Lazy был бы гонкой (см. Б1). Достаточно комментария/гейта.

### Б10 [LOW] `EpibtxTrafficFlowService::stop` vs `ensure_running` — гонка на объекте `worker_`
- `epibtx_tflow_service.cpp:103-119`: между CAS `running_` и присваиванием `worker_ = std::thread(...)`
  конкурирующий `stop()` (exchange) может прочитать `worker_.joinable()` на недостроенном объекте.
  Практически `stop()` зовётся только из деструктора (однопоточный exit) — латентно. Починится
  бесплатно при унификации в BackgroundWorker (шаг 8).

### Б11 [INFO, unmodifiable] Унаследованная гонка LoRR на `proposed_schedule`
- `TaskManager::update_tasks` (`src/TaskManager.cpp:213-222`, T0, каждый тик) пишет
  `assignment[agent_id] = -1`, пока T2 в `Entry::compute` пишет тот же вектор. Дизайн LoRR,
  файлы unmodifiable. Наши митигации уже на месте: incoming-снапшот + selective write-back
  (`scheduler_dispatch.cpp:762-846,866-879`) + финальный `sched_guard` (`:889-923`). Не трогаем;
  зафиксировано, чтобы будущие рефакторы эти митигации не «упростили».

## Клоны (кроме нарушений наследования выше)

1. **Диспатч-диагностика солвера в EpibtxInfo** — байт-в-байт дважды:
   `async_step_planner.cpp:738-774` и `executor_dispatch.cpp:1134-1176` (23 присваивания
   diag_* → stat.*). Вынести helper `fill_epibtx_info(const Planner::Result&, …)` в
   `epibtx_series.hpp` (header-only, CMake не трогается).
2. **`EnvTaskRestorer` + подмена трёх полей env из TaskDataCache** — дважды:
   `executor_dispatch.cpp:1306-1343` и `:3286-3323`. Вынести RAII-класс в
   `shared_env_bridge_internal.hpp`.
3. **Гейт «карта разрешена для фичи» (`*_random_only` / `*_warehouse` / не-IRON)** — 6+ копий
   формулы: `executor_dispatch.cpp:442-478`, `async_step_planner.cpp:345-377,519-531`,
   `epibtx_score.cpp:54-65`, `topk_hungarian_greedy_scheduler.cpp:171-177`. Одна функция
   `feature_map_gate(map_type, random_only, warehouse_ok, iron_ok)` уберёт рассинхрон
   (сейчас формулы уже слегка разъехались: у dijkstra есть warehouse-ветка, у sched-DHM нет).
4. Клон-семейство «predict_resolve + подсчёт reject» — 5 почти одинаковых блоков в
   `executor_dispatch.cpp` (1653-1696, 3816-3842, 3944-3967, 4099-4121, 4540-4564). Вынести
   `count_predict_rejects(env, staged/horizon, …)`.

## Мёртвый код

1. **`TrafficFlow::tail_to_goal_ref()`** (`traffic_flow.hpp:153-155`) — 0 вызовов по всему репо
   (grep `tail_to_goal_ref` — только определение; tests/tools/scripts пусто). Сам член
   `tail_to_goal_` жив (`get_dist_via_path`). Удалить аксессор.
2. **Kind::Lazy — production-мёртвый бэкенд** (см. Б1): в бинаре `lifelong` недостижим,
   живёт только в tests. Решение зафиксировать явно (test-only или удаление вместе с
   продовыми обвязками `sync_hm_targets`-вызовов — их 6, все no-op в проде). NB: удалять
   вызовы `sync_hm_targets` можно только вместе с решением по Lazy — иначе тихо сломается
   возврат Lazy.

## Устаревшие комментарии (код — истина)

1. `async_step_planner.hpp:62-64` — «если worker не успел … ждём короткое время (max
   ~exec_time_limit/5)». Ложь: код ждёт почти ПОЛНЫЙ период —
   `wait_budget_ms = max(exec_time_limit, period·action_time − 5)` (`executor_dispatch.cpp:3670-3677`).
2. `scheduler.hpp:76-81` и `scheduler_dispatch.cpp:509-511` — «main-поток (где идёт publish())
   копирует heatmap при submit». Ложь: submit исполняется на LoRR planner-потоке (T2), см. Б4.
3. `scheduler_dispatch.cpp:686-696` — обоснование `skip_first_tick` через «первый sync_hm_targets
   строит тысячи Lazy-строк HM и занимает 5+ секунд» — конфигурация не существует (Lazy
   недостижим); сам guard оставить (тяжёлый первый вызов реален по другим причинам), причину
   переписать.
4. `readme/guidance/heuristic_matrix.md:11-12` — «Lazy … Нужен для game/orz900d» — устарело
   (GAME → Precomputed, `heuristic_matrix.cpp:1735-1742`).
5. `planner_dispatch.cpp:692` (комментарий «paths_/traffic_ потом read-only из get_smart_dist
   (включая 30-thread portfolio…)») — неточен: `get_off_path_penalty` НЕ read-only (Б5).

## Перф

1. **П1 [flagship-hot]** `get_dynamic_hm().get(path.back(), target)` в `get_smart_dist_IMPL`
   (`epibtx_score.cpp:79`) берёт `rows_mtx_` на КАЖДЫЙ вызов — n_agents × ops × 2 пасса
   (~90k локов/boundary на dense, ~600k на fulfill при threads=16 → contended-мьютекс как
   точка сериализации init_smart_dist_dp). Хедер сам предписывает `get_row()`
   (`dynamic_heuristic_matrix.hpp:104-112`): поднять handle строки один раз на (r, target)
   в init-цикле и в score. Результат байт-идентичен (те же значения), меняется только locking.
2. **П2** `launch_threads` (`tools.hpp:12-27`) спавнит и джойнит сырые `std::thread` на каждый
   вызов; при `threads_num==1` тоже спавнит поток (вместо inline). На boundary это 2-3 вызова
   (EPIBTX init ×2 + DHM recompute) → ~50-200µs/boundary чистого thread-churn при threads=1
   и миллисекунды при 16. Минимум: ветка `threads_num == 1 → foo(0u)` inline (совместимо с
   thread_local-скретчами — они generation/size-gated). Максимум: персистентный пул — отдельный
   ресёрч, не в этот PR.
3. **П3** Spin-loop pacing в `Executor::next_command` (`executor_dispatch.cpp:4733-4737`)
   крутит `is_running()` (лок `mu_`) без паузы до ~95ms — миллионы lock/unlock на тик и
   выжранное ядро. Семантически эквивалентно `cv_main_.wait_until(deadline, state_!=RUNNING)`
   — добавить в AsyncStepPlanner метод `wait_not_running_until(deadline)` (cv уже есть).
   Wall-поведение то же (это pacing), CPU освобождается.
4. **П4** `TaskDataCache`: полная копия `task_pool`/`goal_locations` на каждый plan-round под
   мьютексом (`planner_dispatch.cpp:1865-1872`) + полная копия-out на boundary
   (`executor_dispatch.cpp:3290-3301`). На 10k-задачных картах — мегабайты × 2 на round и лок
   на всё время копии. Дёшево улучшить: хранить `shared_ptr<const TaskDataSnapshot>` и
   свопать указатель (читатели держат свой снапшот; лок сжимается до swap).
5. **П5** `AsyncScheduler::submit` копирует весь `SharedEnvironment` под `mutex_`
   (`scheduler_dispatch.cpp:508`) — воркер, желающий забрать результат/лок, ждёт копию
   (десятки мс на 10k агентов). Коалесинг ограничивает частоту, но копию можно делать в
   локальный буфер вне лока и свопать под локом.
6. `maybe_dump_congestion_profile` (`async_step_planner.cpp:136-165`) — файловый I/O из
   `launch()` под `mu_` (env-gated diag): вынести за лок при случае.

## План рефакторинга (шаги)

Порядок безопасный-первым; каждый шаг компилируем сам по себе. CMake: `utils/`, `environment/`,
`planner/*` — GLOB CONFIGURE_DEPENDS (новые файлы подхватятся); `executor/*.cpp`, `bridge/*.cpp`,
`scheduler/*.cpp` — ЯВНЫЕ списки (`CMakeLists.txt:173-187, 233-249`) → новые/переименованные
.cpp там требуют правки CMakeLists. Новые header-only файлы CMake не требуют. Переименований
публичных символов план не требует (tests/tools/scripts не затрагиваются, проверено grep'ом
по `sync_targets`/`tail_to_goal_ref`/`active_scheduler_metrics`).

1. **Init once-фикс (Б2)** — `std::once_flag` в `init_from_shared_env` + `ensure_backend`;
   `backend_ready` оставить для read-путей, писать после call_once.
   Файлы: `solution/src/bridge/shared_env_bridge.cpp`. Риск: low.
2. **Пиннинг порядка конструирования синглтонов (Б3)** — эагерные touch-вызовы в хвосте
   `ensure_backend` + комментарий-инвариант «все синглтоны, видимые воркерам, конструируются до
   первого воркера». Файлы: `solution/src/bridge/shared_env_bridge.cpp`. Риск: low.
3. **Heatmap-снапшот шедулера (Б4+Б8) + лживые комментарии** — mini-mutex в MovementHeatmap
   вокруг publish()/clone_published(); `submit` копирует `clone_published()`; TOPK-fallback в
   sync-режиме — тоже clone. Файлы: `solution/src/environment/movement_heatmap.{hpp,cpp}`,
   `solution/src/scheduler/scheduler_dispatch.cpp`, `solution/src/scheduler/scheduler.hpp`,
   `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`. Риск: medium
   (default-off фича; flagship байт-в-байт — publish-путь STEP не меняется).
4. **`off_path_cache_` → thread_local либо удалить (Б5)** + поправить комментарий
   `planner_dispatch.cpp:692`. Файлы: `solution/src/planner/traffic_flow/traffic_flow.{hpp,cpp}`.
   Риск: low (default-off).
5. **`g_epibtx_congestion` commit из solve → на границу вызова (Б6)**. Файлы:
   `solution/src/planner/epibtx/epibtx_solve.cpp`, `epibtx_internal.hpp`,
   `solution/src/executor/async_step_planner.cpp` (точка вызова). Риск: medium (default-off, но
   меняется момент commit'а при SYNC-режимах — сверить stamp-семантику).
6. **Snapshot-API для dispatch-метрик шедулера (Б7)**. Файлы:
   `solution/src/scheduler/scheduler_metrics.hpp`, `scheduler_dispatch.cpp`,
   `src/motion_metrics.cpp` (кастомный, правим осторожно). Риск: low.
7. **Перф: DHM row-handle hoist (П1)** — `get_row(target)` один раз на (r,target) в
   `init_smart_dist_dp`-цикле и score. Файлы: `solution/src/planner/epibtx/epibtx_score.cpp`,
   `solution/src/planner/epibtx/epibtx.cpp`. Риск: medium (hot path; значения идентичны,
   нужен flagship-смоук на random+warehouse).
8. **Унификация фоновых воркеров** — новый `solution/src/utils/background_worker.hpp`
   (header-only, GLOB не трогаем), перевод AsyncStepPlanner → на него (публикации heatmap/GG
   остаются доменными хуками), затем AsyncScheduler и EpibtxTrafficFlowService (закрывает Б10).
   Файлы: + `solution/src/executor/async_step_planner.{hpp,cpp}`,
   `solution/src/scheduler/scheduler_dispatch.cpp`,
   `solution/src/planner/traffic_flow/epibtx_tflow_service.{hpp,cpp}`. Риск: high (сердце
   STEP-пайплайна; делать последним, по одному классу за коммит, со смоуком после каждого).
9. **Spin→cv (П3) + `launch_threads(1)` inline (П2)**. Файлы:
   `solution/src/executor/executor_dispatch.cpp`, `solution/src/executor/async_step_planner.{hpp,cpp}`,
   `solution/src/utils/tools.hpp`. Риск: medium (pacing-семантика must-hold: wall-время
   ожидания не короче прежнего; для launch_threads(1) проверить все thread_local-скретчи —
   DHM buckets и TF g_score generation-gated, безопасно).
10. **Мёртвое/комментарии** — удалить `tail_to_goal_ref()`; починить 5 устаревших комментариев
    (список выше); решение по Kind::Lazy (test-only ASSERT либо тикет на COW). Файлы:
    `traffic_flow.hpp`, `async_step_planner.hpp`, `scheduler.hpp`, `scheduler_dispatch.cpp`,
    `readme/guidance/heuristic_matrix.md`, `heuristic_matrix.{hpp,cpp}`. Риск: low.

Шаги 1, 2, 6, 10 — поведенчески нейтральные и flagship-байт-в-байт; 3-5 — default-off фичи;
7, 9 — перф при неизменном выводе (нужен смоук); 8 — опциональный, последним.

## Требования к общим контрактам

- **Базовые классы Planner/Scheduler/Executor — изменений НЕ требуется.** Все фиксы зоны
  ортогональны иерархии. Просьба к зоне contracts: при переезде на make_*-фабрики НЕ менять
  контракт `Scheduler::Request` (поля `congestion_owner`, `refresh_signal`, `heatmap_snapshot` —
  несут threading-семантику; их доку поправит шаг 3) и сохранить `set_persistent()`.
- В док-комментарий базовых классов (planner_dispatch.hpp / scheduler.hpp) добавить раздел
  «владение потоками»: `Planner::get` вызывается с одного потока-владельца (ASP-worker в STEP,
  main в SYNC/TICK, T2 в DEFAULT); `Scheduler::get` — с потока-владельца (T4 в BACKGROUND,
  T2 в DEFAULT); реализации вправе спавнить внутренние `launch_threads`-пулы, но не вправе
  трогать чужие синглтоны-аккумуляторы без описанного handoff'а.
- Правило для будущих осей параметризации (зона params): новые фоновые фичи обязаны заявлять
  writer-поток и publish-точку в шапке класса (паттерн MovementHeatmap) — это единственное,
  что удержало текущую систему от большего числа гонок.
- `config` после `ensure_backend` должен считаться immutable: любые новые runtime-мутаторы
  (`set_*` в config.cpp) — только из init-фазы (закрепляется фиксом Б2).
