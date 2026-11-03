# metrics_viewer.html — per-tick визуализация метрик прогона

`scripts/metrics_viewer.html` — **self-contained** HTML-вьюер (canvas, без CDN,
работает через `file://`). Загружаешь `out_*.json` → видишь, как метрики менялись
**по тикам** (idle, пробки, predict-mismatch, рекурсия солвера, время scheduler'а…).

```bash
open scripts/metrics_viewer.html      # затем кнопкой выбрать out_*.json
```

- **Колесо** = зум по X (вокруг курсора), **drag** = пан, **2×клик** = сброс.
- **Hover** — вертикальный курсор + значения всех рядов на этом тике (в левой панели).
- Чекбоксы слева — вкл/выкл ряды (сгруппированы по компоненту), `all`/`none`.
- **`normalize`** (off по умолчанию) — Y в реальных значениях; включи, чтобы
  сравнивать **формы** рядов разного масштаба (каждый → 0..1).
- Нижняя таблица — min/avg/max/last + X-диапазон по каждому ряду.

## Откуда берутся ряды

Вьюер рекурсивно собирает **все числовые per-call массивы** из `out.json` и рисует
каждый на **своей оси реальных тиков** (это важно: ряды разной длины/каденции
выравниваются по тикам, а не по индексу). Источник X для ряда:

1. sibling-массив `tick` / `…Timestep` в том же объекте (per-series точная ось);
2. иначе корневой `predictSystemTimestep` (если длина совпадает);
3. иначе индекс точки (fallback).

Группировка по префиксу ключа: `planner` (+`stepPlanner`), `scheduler`,
`executor`, `motion`, `predict`, `other`.

## Метрики, которые читает вьюер

### `out.json["metrics"]` — иерархия (C++, см. ниже)
Считаются в C++ в конце прогона (`src/motion_metrics.cpp`, вызов из `driver.cpp`
после `saveResults`), **без python-analyze** (≈**108× быстрее**: на fulfill-B
151.6с → 1.4с; на iron python шёл часами). Развёрнуты и в `benchmark_results.csv`.

> **ВСЁ под `-DLORR_STATS`** (по дефолту ВКЛ; submission/`compile.sh` и `benchmark.py
> --no-stats` — OFF). Без флага `append_motion_metrics` — мгновенный no-op: out.json
> НЕ перечитывается, НИ одна метрика (включая motion/throughput/scheduler-из-событий)
> не считается и не дописывается. «Без LORR_STATS = никакой статистики».

| ветка | ключевые поля | смысл |
|---|---|---|
| `out.json["config"]` (top-level, не под `metrics`) | ПОЛНЫЙ снимок рантайм-конфига после env-override: `planner.{type,mode,epibt.*,epibtx.*,pepibtx_lns2.*}`, `scheduler.{type,mode,greedy…lns2}.*` (все `source_weight`), `guidance.type`, `executor.priority_tpg.*`, `heuristic_matrix.*`, `tests.*`, `threads` | источник истины «чем это гонялось» (baseline-протокол запрещает восстановление по памяти). benchmark.py разворачивает в CSV-колонки `config.*` автоматически; новое поле добавляется ТОЛЬКО в `config.hpp` + `build_config_json()` (`src/motion_metrics.cpp`). Пишется даже когда метрики посчитать не из чего. |
| `metrics.motion` | `dead_tick_fraction`, **`first_dead_tick`, `max_dead_run`**, `stuck_agent_pct_500t`, `congestion_share_of_wait`, `motion_ratio`, `rotation_overhead`, `util_avg/std` | как реально ходят агенты (из `actualPaths`). `first_dead_tick`/`max_dead_run` (эмитятся только при dead>0) = когда система впервые замерла и самая длинная серия «мёртвых» тиков — таймлайн застоя поверх суммарного `dead_tick_fraction` |
| `metrics.planner` | `motion_ratio`, `wait_share`, `rotate_share`, `f_reject_rate` | что солвер ЗАПЛАНИРОВАЛ (из `plannerPaths`) vs исполнилось |
| `metrics.planner.<тип>` | namespace = **ТОЧНЫЙ тип активного планера** в lowercase (один на прогон): `epibtx_lns` (флагман), `epibtx`, `pepibtx_lns2`, `epibt`, `epibt_lns`, `pibt`, `causal_pibt`, `tfog_pibt`, `msepibtx`, `epibtx_tick`, … Поле есть, только если этот солвер его отслеживает. **Ядро (у всех):** `calls`, `solve_time_ms_avg/max/p50/p95` (p50/p95 — по boundary'ям: avg прячет хвост), `planned_wait_share`. **op_* (EPIBT/EPIBTX/MSEPIBTX(+_TICK)/EPIBTX_TICK):** `op_considered_avg`, `op_accepted_avg`, `op_accept_rate`. **EPIBTX-цепочка:** `recursion_avg/max`, `chain_depth_max`, `lns_sweeps_avg/max`, `lns_sweeps_accepted_avg`, `lns_accept_rate`, `lns_recursion_avg`, `lns_solve_time_ms_avg` (только LNS; у PEPIBTX_LNS в MT-режиме нули — MT-LNS не крутит свипы, при single-thread fallback заполняются), `build_total_avg`, `build_reject_share`, `build_timeout_share`, `accept_first_try_share`, `accept_via_chain_share`, `push_chain_depth_avg`, `agents_wait_final_share`, **`agents_skipped_init_avg`** (агентов, брошенных солвером на init = forced-F не зарезервировался; серия `series.agents_skipped_init` — всплеск = локальный gridlock), `cleanup_time_ms_avg`, `init_smart_dist_time_ms_avg`. **PEPIBTX/PEPIBTX_LNS (MT, гейт `mt_workers`>0):** `mt_workers`, `mt_rounds_avg/max` (max==4 = construction всегда упирается в cap), `mt_iterations_avg`, `mt_chains_accepted_avg`, `mt_chain_accept_rate`, `mt_commits_ok/failed_avg`, `mt_commit_fail_share`, `mt_claim_busy_avg`, `mt_overlay_overflows_avg`, `mt_stale_aborts_avg`, `mt_committed_delta_avg` — потери параллелизма (отброшенный chain = выброшенная работа). | (под `-DLORR_STATS`) внутренности активного солвера. `build_reject_share`/`build_timeout_share` растут → солвер не справляется; `cleanup/init_smart_dist_time_ms` = где «горит» solve; `op_accept_rate` = эффективность перебора. Standalone-портфели `PMSEPIBTX_LNS*` op-счётчиков не имеют → у них только ядро. EPIBTX_TICK гоняет solve() дважды → `op_*_avg` = последний проход. |
| `metrics.planner.active` | те же поля, что и `planner.<тип>` активного планера | **стабильный mirror** namespace `planner.<тип>` — чтобы CSV-колонки (`planner.active.*`) не зависели от того, какой планер запущен. В out.json дублирует данные активного типа. |
| `metrics.scheduler` | `idle_agent_share`, `reassignment_rate`, `zero_task_pct`, `tasks_per_agent_avg/std/max`, `avg_service_ticks`, **`service_ticks_p50/p90/p99`**, `unfinished_task_pct` | как назначались задачи (из `actualSchedule`/`events`/`tasks`). `service_ticks_p*` = перцентили времени жизни задачи reveal→finish: среднее прячет правый хвост (p50≪avg≪p99 = большинство быстро, единицы голодают) |
| `metrics.scheduler.<тип>` + `.active` | namespace = **ТОЧНЫЙ тип активного шедулера** в lowercase (как у planner.<тип>): `topk_hungarian_greedy`, `greedy`, `multi_greedy`, `hungarian_greedy`, `ssp_greedy`, `lns`, `lns2`, `default`. **Ядро (все):** `calls`, `solve_time_ms_avg/max/p50/p95`, `agents_without_task_avg/max`, `n_agents_max`. **DpScheduler-семейство:** `free_tasks_avg/max`, `free_agents_avg/max`, `fixed_taken_avg`, `budget_remaining_time_ms_avg/min`, **`rdp_exit_deadline_sum/avg`, `rdp_robots_processed_avg`**. **TOPK:** `hungarian_share`, `refine_churn_avg` (гейт sum>0), `topk_unique_tasks_avg`, **`hungarian_dummy_share`, `hungarian_assigned_real/dummy_avg`, `topk_build_time_ms_avg`, `hungarian_solve_time_ms_avg`**. **LNS/LNS2:** `lns_iters_avg`, `lns_accepted_avg`. | диагностика активного шедулера (под `-DLORR_STATS`): `hungarian_share`<1 = TOPK сполз в greedy-fallback; **`hungarian_dummy_share`>0 = matcher не нашёл реальных задач → greedy step-4 (ТИХИЙ сполз при mode_used==1)**; `budget_remaining_time_ms_min`<0 = таймаут (теперь по реальным DP-run'ам, без tick0-артефакта); **`rdp_exit_deadline_sum`>0 = rebuild_dp бросил пересборку dp[r] по дедлайну → назначения на устаревших дистанциях; coverage = `rdp_robots_processed_avg`/`free_agents_avg`**; `free_tasks` растёт = затор очереди; `refine_churn` = thrash переназначений; `hungarian_solve_time_ms`/`topk_build_time_ms` = декомпозиция solve_phase; `lns_iters` = объём LNS-оптимизации. Поле есть, только если шедулер его отслеживает. `scheduler.active` = стабильный mirror для CSV (`scheduler.active.*`). |
| `metrics.executor.avg_ms` / `.max_ms` / `.p50_ms` / `.p95_ms` | `avg_ms`, `max_ms`, `p50_ms`, `p95_ms` | wall-время `executor->next_command` на тик (из `executorTimes`, универсально, всегда). Остаётся плоско на `metrics.executor`. |
| `metrics.executor.<тип>` + `.active` | namespace = **ТОЧНЫЙ тип executor'а** в lowercase (как у planner/scheduler.<тип>): `priority_tpg`, `rolling`, `chain_push`, `smart`, `default`. Поля: `calls`, `agents_go_avg/max`, `agents_stop_avg/max`, `n_agents_max`, **`headguard_rewrites_avg/max`, `agents_in_delay_avg/max`, `agents_stuck_avg/max`** (`go_share` убран — тривиально выводится `go/n_agents`) | поведение диспатча по тикам (под `-DLORR_STATS`): `headguard_rewrites` = GO→STOP, перебитых head-conflict guard'ом (давление); `agents_in_delay` = в симуляторном delay; `agents_stuck` = soft-deadlock (≥100 тиков без смены клетки). Диагностика считается на уровне `next_command` (поведение флота, не политики — форма одинакова по типам; в STEP-режиме политика executor'а вообще обходится). `executor.active` = стабильный mirror для CSV (`executor.active.*`). |
| `metrics.environment` | `agents_moving_avg/max`, `agents_waiting_avg/max` | физическое состояние карты по тикам (снимок `env->system_states`, под `-DLORR_STATS`). `occupied_cells` убран — всегда == `n_agents` (агенты не делят клетку), нулевая диагностичность + per-tick `unordered_set` overhead |
| `metrics.throughput` | `finished`, `q4_q1_ratio`, **`ramp_up_ticks`**, `series.{finished,cumulative}` | **сколько задач закрыто + динамика во времени**: `series.finished` = завершено за окно (темп), `cumulative` = накопительно; `q4_q1_ratio`<1 = замедлились к концу (застряли), >1 = разогнались (**эмитится nan на коротких прогонах, где q1<5% финишей — warm-up артефакт**); **`ramp_up_ticks`** = тик выхода на режим (первое окно с темпом ≥50% пика). (`backlog`-кривую убрали: в lifelong пул задач фиксирован reveal-on-finish → `раскрыто−завершено` ≡ const = размер пула, нулевая диагностичность.) ⚠ `finished` теперь == `numTaskFinished` (был баг off-by-one `seq==L-1` вместо `==L`, недосчитывал все завершённые задачи — особенно одно-локационные; фикс 2026-06 в `motion_metrics.cpp`) |

Полная справка по каждой метрике (пример-значение / смысл / зачем) — таблицы
ниже + в коде `src/motion_metrics.cpp`.

### Per-tick серии (массивы по planner-call)
- `plannerTimes`, `schedulerTimes`, `executorTimes` — **в миллисекундах**;
- `predictPosMiss` / `predictNodeMiss` / `predictManhattanAvg` … — точность
  predict_states по тикам (растёт = планер «слепнет»);
- `stepPlanner[]` — per-boundary STEP-планер: `async_solve_ms`, `sync_consume_ms`
  (блокировка main = «опоздание»), `agents_empty_staged`, `used_async`…
  (см. [`planners/planner_modes.md`](../planners/planner_modes.md));
- `metrics.planner.series.*` (под **`-DLORR_STATS`**, по дефолту ВКЛ; submission OFF) —
  внутренности EPIBTX по boundary: `tick`, `recursion`, `chain_depth`,
  `planned_forward`/`planned_wait`, `solve_time_ms`, **`build_rejected`,
  `build_timeout`, `op_considered`, `op_accepted`, `agents_wait_final`,
  `agents_skipped_init`**; у *_LNS дополнительно `lns_sweeps`, `lns_sweeps_accepted`,
  `lns_recursion`, `lns_solve_time_ms`; у MT (PEPIBTX/PEPIBTX_LNS) дополнительно
  **`mt_iterations`, `mt_chains_accepted`, `mt_commits_failed`, `mt_claim_busy`,
  `mt_overlay_overflows`, `mt_stale_aborts`, `mt_rounds`**. (`n_agents` — скаляр
  агрегата, не серия.)
  Реализация: [`solution/src/executor/epibtx_series.hpp`](../../src/executor/epibtx_series.hpp)
  (header-only sink, worker/sync пушит per-boundary) + EPIBTX-getter'ы
  (`get_build_total()`, `get_op_considered()`, `get_phase_solve_loop_us()` …).
- `metrics.scheduler.series.*` — по scheduler-run: `tick`, `solve_time_ms`,
  `agents_without_task`, **`mode_used`** (0 greedy / 1 Hungarian), **`refine_churn`**,
  **`free_tasks`**, **`free_agents`**, **`budget_remaining_time_ms`**. Sink:
  [`scheduler_series.hpp`](../../src/scheduler/scheduler_series.hpp) +
  виртуальный `last_diag_stats()` (TOPK override).
- `metrics.executor.series.*` — по sim-тику: `agents_go`, `agents_stop`, `n_agents`,
  **`headguard_rewrites`**, **`agents_in_delay`**, **`agents_stuck`**, `tick`. Sink:
  [`executor_series.hpp`](../../src/executor/executor_series.hpp).
- `metrics.environment.series.*` — по sim-тику: `agents_moving`, `agents_waiting`,
  `tick`. Sink: [`environment_series.hpp`](../../src/environment/environment_series.hpp).
- `metrics.predict.series.*` — по planning-round'у: `pos_miss`, `node_miss`, `ori_miss`,
  `manhattan_avg`, `worst_agent`, `tick` (= `predictSystemTimestep`). Точность
  `predicted_states` планера vs actual — растёт = планер работал от устаревшей картины
  (STEP-async stale). **Отдельная группа** (своя ось тиков, каденция ≠ planner/executor
  series). Источник — `predict_quality_sink.cpp` (sidecar NDJSON); зеркалится в
  `metrics.predict.series` python-кодом `benchmark.py` ПОСЛЕ прогона (в C++ массивов ещё
  нет), только при наличии metrics-блока (LORR_STATS-сборка). top-level `predict*` массивы
  по-прежнему есть и в submission/`--no-stats` (их читает `metrics_viewer.html`).

## Как получить серии EPIBTX

`metrics.planner.series` пишутся ПО УМОЛЧАНИЮ (дефолтная сборка и benchmark.py —
с `-DLORR_STATS=ON`). В сабмите (`compile.sh`, `-DLORR_STATS=OFF`) серии не
компилируются (ноль overhead). Обычный bench-прогон уже содержит серии:

```bash
./scripts/run_remote.sh --scenarios <scn> ...
# забрать out.json → открыть scripts/metrics_viewer.html
```

`stepPlanner` и `predict*`/`*Times` пишутся всегда (при `outputScreen<=2`, т.е.
дефолтный bench).

## viewer.html — те же кривые ПОВЕРХ движения агентов (синхронно с тиком)

`scripts/viewer.html` (вьюер ДВИЖЕНИЯ агентов по карте) теперь тоже показывает
эти `metrics.*.series` — **синхронно с проигрыванием тиков**, плюс слои-подсветки
поверх карты. Так видно «где затор» (на карте) и «когда просело» (на графике) ОДНОВРЕМЕННО.

- **Панель «Диагностика по тикам»** под картой: все `metrics.*.series` кривыми
  (downsample к ширине, `normalize` к своему max). Жёлтая вертикальная линия =
  текущий тик проигрывания (двигается синхронно с агентами); серая = под мышью.
  Легенда справа сгруппирована по компоненту (planner/scheduler/executor/
  environment/throughput) с **значением каждой кривой на курсоре**; клик по строке
  = вкл/выкл кривую; `все`/`ничего`; колесо/таскание по графику = zoom/pan по X;
  клик по графику = прыгнуть на тик.
- **Слои поверх карты** (тогглы в шапке, синхронно с тиком, из позиций агентов):
  `Congestion` (плотность агентов в клетке, синий→красный), `Wait` (клетки, где
  агенты ждут, жёлтым), `Stuck` (красное кольцо вокруг агентов без смены клетки
  за `stuck win` тиков).
- **Feature-detect:** если в `out.json` нет `metrics` (submission-сборка без
  `-DLORR_STATS`) — панель кривых скрыта, карта/агенты работают как раньше.
- **Авто-загрузка при сервинге:** `viewer.html?out=<url>&map=<url>` сам стянет
  файлы (fetch). Удобно: `python3 scripts/serve_viewer.py 8799 --directory <dir>`
  → `open http://localhost:8799/viewer.html?out=out.json&map=x.map`. На `file://`
  fetch заблокирован — грузи через input'ы.

## Где код

- Вьюер метрик (графики): [`scripts/metrics_viewer.html`](../../../scripts/metrics_viewer.html).
- Вьюер движения + кривые + слои: [`scripts/viewer.html`](../../../scripts/viewer.html)
  (`collectMetricSeries`/`drawMetricsChart`/`drawMapOverlays`).
- C++ метрики → out.json: [`src/motion_metrics.{hpp,cpp}`](../../../src/motion_metrics.cpp)
  (вызов из [`src/driver.cpp`](../../../src/driver.cpp) после `saveResults`).
- EPIBTX-серии: [`solution/src/executor/epibtx_series.hpp`](../../src/executor/epibtx_series.hpp),
  сбор в [`async_step_planner.cpp`](../../src/executor/async_step_planner.cpp).
- CSV-разворот: `scripts/benchmark.py` (`MOTION_METRIC_FIELDS`, читает
  `out.json["metrics"]`; python-analyze — только fallback, если метрик нет).

## Замечания

- `*Times` и `series.solve_ms` — **миллисекунды** (частая путаница: «118с» в
  логе scheduler'а — это 118 **мс** cold-start, не секунд).
- driver-hook (`append_motion_metrics`) — bench-only: `src/driver.cpp`
  затирается на eval, там метрики и не нужны. Логика — в modifiable
  `motion_metrics.cpp`, никогда не валит прогон (всё в try/catch).
