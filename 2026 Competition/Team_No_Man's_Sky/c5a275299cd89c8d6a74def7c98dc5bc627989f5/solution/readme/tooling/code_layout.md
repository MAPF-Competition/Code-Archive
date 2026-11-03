# Где лежит код моста и планировщиков

Корень `solution/src/` — всё, что специфично для Straple-решения; корень
репозитория — старт-кит LoRR. Конфиг runtime'а — единая точка истины
[`solution/src/utils/config.hpp`](../../src/utils/config.hpp), env-переменные
описаны в шапке этого файла.

## Мост LoRR ↔ Straple

`solution/src/bridge/` — общий слой конвертации LoRR ↔ Straple. Диспетчеры
планера и шедулера вынесены в `planner/` и `scheduler/` (см. ниже); в bridge
осталась только разделяемая обвязка, разбитая по модулям:

- [`shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp) — backend-init
  (graph / HM / operations), map/test-type гейтинг, `sync_hm_targets`,
  `TaskDataCache`, публичные entry'и `init/plan_paths/schedule/sync_hm_targets_from_shared_env`.
- [`bridge_state_convert.cpp`](../../src/bridge/bridge_state_convert.cpp) — LoRR
  `::State` → straple robot/state (`fill_robots_from_roll`, `planning_state`,
  `clamp_agent_on_grid`, `copy_planning_snapshot`, …).
- [`bridge_action_convert.cpp`](../../src/bridge/bridge_action_convert.cpp) —
  straple actions/horizon → LoRR `plan.actions` + temp `Grid`.
- [`bridge_logging.cpp`](../../src/bridge/bridge_logging.cpp) — geo/debug-логи планинга.
- [`signal_backtrace.cpp`](../../src/bridge/signal_backtrace.cpp) — обработчики
  `SIGSEGV` / `SIGABRT` / `std::terminate` (`LORR_CRASH_STACKTRACE=ON`).

## Планировщики

- [`solution/src/planner/planner_dispatch.cpp`](../../src/planner/planner_dispatch.cpp) —
  диспетчер планера: базовый `class Planner` + per-type обёртки в `namespace planners`,
  `get_planner(PlannerType)`, `plan_paths_impl` (вызывается из `plan_paths_from_shared_env`).
  Метрики — [`planner_metrics.hpp`](../../src/planner/planner_metrics.hpp).
- [`solution/src/planner/pibt/`](../../src/planner/pibt/) — классический PIBT
  (`LORR_PLANNER=PIBT`).
- [`solution/src/planner/causal_pibt/`](../../src/planner/causal_pibt/) — Causal
  PIBT и `PIBT_TF` (`LORR_PLANNER=CAUSAL_PIBT` / `PIBT_TF`).
- [`solution/src/planner/tfog_pibt/`](../../src/planner/tfog_pibt/) — TFOG_PIBT
  (`LORR_PLANNER=TFOG_PIBT`), сабмит #8 = 70330 tasks (★ best по абсолюту).
- [`solution/src/planner/epibt/`](../../src/planner/epibt/) — EPIBT, EPIBT_LNS,
  PEPIBT_LNS.
- Промежуточные варианты `epibt2/` … `epibt37/` (EPIBT2, EPIBT2_LNS,
  EPIBT5..EPIBT37) удалены из кодовой базы вместе с их доками; флагманское
  семейство — EPIBTX, обзор planner-направлений в
  [`planners/improve.md`](../planners/improve.md).
- [`solution/src/planner/epibtx/`](../../src/planner/epibtx/),
  [`epibtx2/`](../../src/planner/epibtx2/) — EPIBTX, EPIBTX_LNS, EPIBTX2, а
  также `PEPIBTX` (Parallel EPIBTX через DSU-based clustering: Phase 1
  собирает кластера по конфликтам resources с лимитом max_cluster_size,
  Phase 2 K_threads обрабатывают кластера round-robin с per-thread state).
- [`solution/src/planner/msepibtx/`](../../src/planner/msepibtx/) — MSEPIBTX
  и его LNS-обвязки: `MSEPIBTX_LNS`, `MSEPIBTX_LNS{2,3,allsteps}`,
  `PMSEPIBTX_LNS{,2..9}`, `MSEPIBTX_TICK` (per-tick reservation для
  warehouse-«паровозиков»). PMSEPIBTX_LNS — ядро сабмита #12 (room-B 🏆).

Включение планировщика — через env `LORR_PLANNER=<TYPE>` или явно через
`benchmark.py --planners <TYPE>(<depth>)`. Полный список доступных значений —
[`solution/src/environment/info.hpp`](../../src/environment/info.hpp), enum
`PlannerType`.

## Планировщики задач (task scheduler)

- LoRR default — [`default_planner/`](../../../default_planner/)
  (`LORR_SCHEDULER=DEFAULT`).
- [`solution/src/scheduler/scheduler_dispatch.cpp`](../../src/scheduler/scheduler_dispatch.cpp) —
  диспетчер: базовый `class Scheduler` ([`scheduler.hpp`](../../src/scheduler/scheduler.hpp),
  метрики — [`scheduler_metrics.hpp`](../../src/scheduler/scheduler_metrics.hpp)),
  `make_scheduler(SchedulerType)` (свежий инстанс на вызов), `schedule_impl`
  (из `schedule_from_shared_env`). Сами алгоритм-классы наследуют `Scheduler` и
  реализуют `get_impl`, разложены по семействам (`LORR_SCHEDULER=<TYPE>`):
  - [`greedy/`](../../src/scheduler/greedy/) — `greedy_scheduler` (`GREEDY`, heap,
    sw-параметр), `multi_task_greedy_scheduler` (`MULTI_GREEDY`, queue lookahead).
  - [`hungarian/`](../../src/scheduler/hungarian/) — `hungarian_greedy_scheduler`
    (`HUNGARIAN_GREEDY`, dense Kuhn-Munkres на N<300 + heap fallback, #13),
    `topk_hungarian_greedy_scheduler` (`TOPK_HUNGARIAN_GREEDY`, sparse Hungarian
    на top-K, **#14 flagship, total 6.834**).
  - [`ssp/`](../../src/scheduler/ssp/) — `ssp_greedy_scheduler` (`SSP_GREEDY`,
    min-cost-flow).
  - [`lns/`](../../src/scheduler/lns/) — `lns_scheduler` / `lns2_scheduler`
    (`LNS` / `LNS2`, persistent task→robot warm-start + top-K worst swap, #15/#16).

Подробности направления — [`scheduler/improve.md`](../scheduler/improve.md).

## Executor policy

- Старт-китовый исполнитель: [`src/Executor.cpp`](../../../src/Executor.cpp)
  (`LORR_EXECUTOR=DEFAULT`).
- [`solution/src/executor/`](../../src/executor/) — наши policies (включаются
  через `LORR_EXECUTOR=<TYPE>`):
  - `executor_dispatch.cpp` — runtime-диспетчер.
  - `executor_rolling_policy*.cpp` — `ROLLING` (TPG + chain-push depth=1).
  - `executor_chain_push_policy.cpp` — `CHAIN_PUSH` (то же ROLLING с
    `chain_push_max_depth=32`).
  - `executor_priority_tpg_policy.cpp` — `PRIORITY_TPG` (PIBT-style на
    executor-стадии, per-tick пере-сборка резерваций по приоритету).
    **Текущий kDefaults flagship** (`kDefaults.executor.type`).
  - `executor_smart_policy.cpp` — `SMART` (multi-step-aware MCP с
    TPG-инвариантами); экспериментальный, больше не flagship.
  - `executor_lookahead_policy.cpp`, `executor_micro_policy.cpp` —
    экспериментальные.
  - `async_step_planner.cpp` — async-pipeline для STEP-режима исполнителя.
  - `executor_trace.cpp` — NDJSON tracing (`LORR_EXECUTOR_TRACE=path`).
  - `predict_quality_sink.cpp` — sink для predict-quality диагностики
    (включается `LORR_PREDICT_QUALITY` через `executor_dispatch.cpp`).

Подробности направления — [`executor/improve.md`](../executor/improve.md).

## Окружение и вспомогательные модули

- [`solution/src/environment/`](../../src/environment/) — `graph.{cpp,hpp}`,
  `graph_guidance.{cpp,hpp}` (`set_random/room/maze/warehouse/game/city`),
  `heuristic_matrix.{cpp,hpp}` (см.
  [`guidance/heuristic_matrix.md`](../guidance/heuristic_matrix.md)),
  `robot.{cpp,hpp}`, `state.{cpp,hpp}`, `info.{cpp,hpp}` (enum'ы PlannerType /
  SchedulerType / ExecutorType / GraphGuidanceType / MapType), `task.{cpp,hpp}`,
  `position.{cpp,hpp}`, `map.{cpp,hpp}`, `action_model.{cpp,hpp}`.
- [`solution/src/utils/`](../../src/utils/) — `assert.{cpp,hpp}` (см.
  [`tooling/assert_exit_codes.md`](assert_exit_codes.md)),
  `config.{cpp,hpp}` (главная точка истины runtime-параметров),
  `time.{cpp,hpp}`, `randomizer.{cpp,hpp}`, `dsu.{cpp,hpp}`, `tools.{cpp,hpp}`.

## Тесты

- [`tests/multi_step_plan_test.cpp`](../../../tests/multi_step_plan_test.cpp),
  [`tests/delay_generator_test.cpp`](../../../tests/delay_generator_test.cpp),
  [`tests/heuristic_matrix_test.cpp`](../../../tests/heuristic_matrix_test.cpp),
  [`tests/heuristic_matrix_benchmark.cpp`](../../../tests/heuristic_matrix_benchmark.cpp),
  [`tests/pepibtx_lns_decomp_test.cpp`](../../../tests/pepibtx_lns_decomp_test.cpp),
  [`tests/python_interface_test.cpp`](../../../tests/python_interface_test.cpp).
  Собираются при `BUILD_TESTS=ON` (default), запуск — `ctest` из build-каталога.
