# Solution Documentation

Документация по нашему решению для **LoRR MAPF Competition 2026**. Этот файл —
индекс по подкаталогам `solution/readme/`. Верхнеуровневое оглавление с краткими
аннотациями — в [`solution/README.md`](../README.md).

Актуализировано 2026-06-06 после сабмита #30 (`76a8515`).

> 🤖 **AI-агент?** Сначала прочитай [`AGENTS.md`](AGENTS.md) — там карта
> «задача → какие `.md` читать», правила (один flagship на 11 карт, 3-run
> median) и список провальных экспериментов, которые повторять не нужно.

### Текущее состояние (live)

- **Flagship** (`solution/src/utils/config.hpp` `kDefaults`): `EPIBTX(3)` planner
  в режиме `STEP` + `TOPK_HUNGARIAN_GREEDY` scheduler + `PRIORITY_TPG` executor +
  guidance `DISABLE`. Последний сабмит — **#30** (`76a8515`, iron fix BlockPDB bs=6).
- **`.tests`** (`config.hpp` `.tests`): включены все 11 эваль-карт, КРОМЕ
  `.iron` (`.iron = false`). Флагман гоняется на всех картах кроме iron;
  iron по-прежнему отключён из-за OOM на CPU-инстансе eval (64GB RAM).
- **iron** исправлен (BlockPDB block_size 16→6 + `find_largest_component_first_cell`).
  Бывший orz-краш на eval был **OOM** (CPU-инстанс 64GB RAM vs GPU-инстанс 128GB),
  а не heap-fragmentation; orz больше не падает. Бюджет памяти — ≤64GB.

---

## Структура

```
solution/readme/
├── README.md                           — этот файл
├── AGENTS.md                           — гид для AI-агента: «задача → что читать»
├── todo.md                             — актуальные приоритеты по 11 картам
├── improve_fulfill.md                  — план атаки на warehouse fulfill-A/B/C (gap 2-4× к сопернику)
├── results.md                          — замеры planner mode × planner type × scenario family
├── refactoring_patterns.md             — паттерны чистоты кода: что агент проактивно предлагает переписать (DEBUG_LOG, constexpr, флаги, unmodifiable)
│
├── problem/                            — что мы решаем (задача и измерения)
│   ├── api_overview.md                 — архитектура two-rate loop, API Scheduler/Planner/Executor
│   ├── shared_environment.md           — что доступно через env (system_states, task_pool, ...)
│   ├── io_format.md                    — CLI-флаги lifelong, формат входного/выходного JSON
│   ├── timing_and_tracks.md            — таймбюджеты (preprocess/planning/executor) и 3 трека
│   ├── test_system.md                  — параметры 11 эваль-карт
│   ├── ticks_and_collisions.md         — семантика тиков, Counter, F/R/C/W
│   ├── submission.md                   — журнал сабмитов #1..#30, ★ best, LH 🏆
│   └── competitors.md                  — обзор конкурентов/SOTA (WPPL/EPIBT/GGO/MCMF/…)
│
├── planners/                           — наши MAPF-планировщики
│   ├── epibtx/                         — EPIBTX-семейство: delay, stuck, traffic, multi-conflict
│   ├── epibtx_vs_msepibtx.md           — code-level diff EPIBTX vs MSEPIBTX
│   ├── planner_modes.md                — PlannerMode (DEFAULT/STEP/TICK), бенчмарк
│   └── tick_dijkstra.md                — tick-Dijkstra
│
├── scheduler/                          — task scheduler (S-track, главное направление)
│   ├── schedulers.md                   — ★ разбор всех scheduler'ов (flagship TOPK_HUNGARIAN + 8 вариантов)
│   ├── improve.md                      — план улучшений S-track
│   └── greedy_vs_default_scheduler.md  — разбор GREEDY vs DEFAULT по 11 картам
│
├── executor/                           — executor (E-track)
│   ├── priority_tpg.md                 — ★ flagship-executor PRIORITY_TPG (алгоритм, 9 параметров, регрессии)
│   ├── improve.md                      — план улучшений E-track + NDJSON-trace анализ
│   ├── motion_metrics.md               — 15 planner-agnostic метрик движения
│   ├── motion_metrics_example.md       — пример интерпретации метрик
│   └── motion_metrics_executor_tuning.md — sweep ROLLING / CHAIN_PUSH с EPIBT
│
├── guidance/                           — graph guidance / heuristic matrix
│   ├── heuristic_matrix.md             — устройство HM (Precomputed/Lazy/Manhattan)
│   ├── heuristic_matrix_benchmark.md   — замеры build_row по картам
│   ├── improve.md                      — обзор GG-направлений (★ orz / warehouse / random / room)
│   ├── visualize_gg.md                 — LORR_DUMP_GG / LORR_LOAD_GG / editor.html / viewer.html
│   ├── iteration_loop.md               — ★ пошаговый loop: bench → visualize → analyze → edit → diff
│   ├── optimize_guidance_map_prompt.md — промпт для оптимизации legacy guidance_map_*.txt
│   └── optimize_set_function_prompt.md — промпт для оптимизации программных set_*() (GraphGuidance)
│
├── tooling/                            — инфраструктура и скрипты
│   ├── code_layout.md                  — карта каталогов solution/src/
│   ├── build_and_docker.md             — CMake-флаги, Docker, preprocessing, сабмит
│   ├── benchmark_scripts.md            — scripts/benchmark.py
│   ├── run_remote.md                   — scripts/run_remote.sh
│   ├── planviz.md                      — оффлайн-визуализация out_*.json (траектории)
│   ├── metrics_viewer.md               — scripts/viewer.html: per-tick графики метрик + metrics-инфра
│   ├── metrics_quickref.md             — шпаргалка: запуск viewer + команды тестирования
│   ├── assert_exit_codes.md            — ASSERT/FAILED_ASSERT и exit-коды
│   └── logging_levels.md               — карта всех LORR_*-env флагов для трассировки/логирования
```

---

## Быстрые ссылки

### Понять задачу и текущее место

- [`problem/api_overview.md`](problem/api_overview.md) — как вообще работает
  система (two-rate loop, API Scheduler/Planner/Executor, prefix-invariant).
- [`problem/shared_environment.md`](problem/shared_environment.md) — что
  лежит в `env`: `system_states` vs `curr_states`, `task_pool`, `goal_locations`.
- [`problem/io_format.md`](problem/io_format.md) — CLI-флаги `lifelong`,
  входной/выходной JSON, наши `LORR_*` env-переменные.
- [`problem/timing_and_tracks.md`](problem/timing_and_tracks.md) —
  таймбюджеты (preprocess/planning/executor) и три трека S/E/Combined.
- [`problem/test_system.md`](problem/test_system.md) — параметры 11 эваль-карт
  (N agents, plan budget, action cost, total plan calls, window_size).
- [`problem/ticks_and_collisions.md`](problem/ticks_and_collisions.md) — как
  работают тики, Counter, primitive_phase, физические коллизии.
- [`problem/submission.md`](problem/submission.md) — все 30 сабмитов с разбором
  каждого, актуализированными на момент #30 score'ами и сравнением E-track
  default vs конкурент.
- [`todo.md`](todo.md) — карта приоритетов: где какой gap до лидера, что улучшать.
- [`improve_fulfill.md`](improve_fulfill.md) — кросс-семейный план атаки на
  warehouse-карты (fulfill-A/B/C, gap 2-4× к сопернику). Идеи по
  scheduler/executor/planner/guidance + state-of-the-art (WPPL/EPIBT/GGO/MCMF)
  + open questions для замеров.

### Главные направления улучшения

- [`scheduler/improve.md`](scheduler/improve.md) — **главное направление** (по
  данным S-track лидеров +1.6 к total чисто за scheduler). 9 кастомных
  scheduler'ов уже в коде, текущий flagship — `TOPK_HUNGARIAN_GREEDY`.
- [`scheduler/schedulers.md`](scheduler/schedulers.md) — ★ разбор всех 8
  scheduler'ов (алгоритм, параметры с дефолтами, when-optimal, сравнение).
- [`executor/priority_tpg.md`](executor/priority_tpg.md) — ★ разбор
  flagship-executor `PRIORITY_TPG`: per-tick priority dispatch, формула
  приоритета, 9 параметров с дефолтами, сравнение DEFAULT/SMART, регрессии.
- [`executor/improve.md`](executor/improve.md) — E-track, цель догнать
  конкурента +10.7%. Текущий flagship — `PRIORITY_TPG`, gap до лидера ≈−7%.

### Планировщики

- [`planners/improve.md`](planners/improve.md) — обзор всех planner-направлений
  (EPIBTX_TICK / EPIBTX_TICK_MICRO, MSEPIBTX hot-path, EPIBT топ-10, cleanup
  PMSEPIBTX_LNS variants).
- [`planners/epibtx/epibtx_delay.md`](planners/epibtx/epibtx_delay.md) — обработка
  `in_delay` агентов в базовом EPIBTX (коммит `fbac5ef`): forced W для in_delay
  без primitive + stuck-F спецветка для in_primitive F + in_delay (одни и те же
  ресурсы на всех depth). Бенчмарк +2.8% simple / −1.9% maze-A/B+room-A/B+rand-A/B/C/D vs baseline.
- [`planners/epibtx/stuck_resolution.md`](planners/epibtx/stuck_resolution.md),
  [`planners/epibtx/multi_conflict_resolver.md`](planners/epibtx/multi_conflict_resolver.md),
  [`planners/epibtx/trafficflow_guide.md`](planners/epibtx/trafficflow_guide.md),
  [`planners/epibtx/improvement_backlog.md`](planners/epibtx/improvement_backlog.md) —
  расширения и бэклог по EPIBTX-семейству.
- [`planners/epibtx_vs_msepibtx.md`](planners/epibtx_vs_msepibtx.md) — code-level
  diff EPIBTX vs MSEPIBTX: reservation table index (depth vs global step),
  solve loop (1 pass vs sliding window), per-agent state, waypoint
  transitions, primitive_lock, LNS hooks, memory. Когда какой использовать.
- [`planners/planner_modes.md`](planners/planner_modes.md) — **PlannerMode**
  unification (DEFAULT/STEP/TICK), бенчмарк MSEPIBTX(3) DEFAULT vs
  EPIBTX(3) STEP vs EPIBTX(3) TICK на 16 сценах (simple-1..8 +
  maze/room/rand A..D). EPIBTX(3) STEP — +20% к MSEPIBTX(3) DEFAULT
  на TOTAL (41261 vs 34437). Сессия 2026-05-14.
- [`planners/tick_dijkstra.md`](planners/tick_dijkstra.md) — tick-Dijkstra.

В коде живут (см. [`tooling/code_layout.md`](tooling/code_layout.md)):

- **EPIBT-семейство** (`solution/src/planner/epibt*/`): EPIBT, EPIBT_LNS,
  PEPIBT_LNS — ядро. Промежуточные варианты EPIBT2..EPIBT37 удалены из
  кодовой базы (флагманское семейство — EPIBTX); их пер-вариантные логи
  экспериментов тоже удалены.
- **EPIBTX-семейство** (`solution/src/planner/epibtx/`, `epibtx2/`,
  `msepibtx/`, `tfog_pibt/`): EPIBTX, EPIBTX_LNS, EPIBTX2, MSEPIBTX,
  MSEPIBTX_LNS, MSEPIBTX_LNS{2,3,allsteps}, PMSEPIBTX_LNS{,2..9}, TFOG_PIBT.
  - ⚠️ **EPIBTX2 / EPIBTX2_LNS — слабый результат, НЕ флагман** (ресёрч
    planning-13, PR #12 `[negative]`). Коллизии-allowance (агенты налезают на
    занятые ресурсы со штрафом). Полный стек гейтов (score-gate + multi-strict +
    stuck-gate) выводит из катастрофы в **паритет-в-шуме** (часть ячеек чуть плюс,
    но в пределах дисперсии), но НЕ улучшает throughput — слабо/никак. Плюс
    tail-risk (одиночные каскады). **Default-off, под флагами `LORR_EPIBTX2_*`.**
    Разбор: [`planners/results.md`](planners/results.md) (секция EPIBTX2),
    [`loop_ideas/epibtx2_collision/campaign.md`](../loop_ideas/epibtx2_collision/campaign.md).

### Scheduler'ы

В коде живут (`solution/src/scheduler/greedy/`):

- `GREEDY` — heap (sw=2), исторический baseline.
- `MULTI_GREEDY` — queue lookahead (queue_depth, source_weight).
- `CONGESTION_GREEDY` — zone-stamp штрафы за пересечения.
- `HUNGARIAN_GREEDY` — dense Kuhn-Munkres на N<300 + heap fallback. Submission #13.
- `TOPK_HUNGARIAN_GREEDY` — sparse Hungarian на top-K кандидатах. **Текущий
  kDefaults flagship** (`kDefaults.scheduler.type`).
- `AUCTION_GREEDY` — Bertsekas + ε-scaling.
- `SSP_GREEDY` — min-cost-flow.
- `LNS` — persistent task→robot warm-start + smart top-K worst swap.
  Submission #15 (single-thread) и #16 (parallel, с регрессиями).

### Executor'ы

В коде живут (`solution/src/executor/`):

- `DEFAULT` — стартовый, через `DefaultPlanner::execute_*`.
- `ROLLING` — TPG + chain-push depth=1 + blocked-priority sort.
- `CHAIN_PUSH` — то же ROLLING с chain_push_max_depth=32.
- `PRIORITY_TPG` — TPG-based исполнитель под multi-step EPIBT-плановщики.
  **Текущий kDefaults flagship** (`kDefaults.executor.type`).
- `SMART` — порт `default_executor.cpp` под multi-step EPIBT-плановщики,
  +3.1% vs DEFAULT (n=3). Больше не flagship.
- `SMART_CHAIN`, `SMART_ADAPT`, `SMART_BEST` — экспериментальные варианты
  с chain-MCP / adaptive window. См.
  [`executor/improve.md`](executor/improve.md).

### Инфраструктура

- [`tooling/code_layout.md`](tooling/code_layout.md) — карта каталогов
  `solution/src/`.
- [`tooling/build_and_docker.md`](tooling/build_and_docker.md) — как собирать
  (`compile.sh`, наши CMake-флаги `LORR_THREADS` / `ENABLE_ASSERT` /
  `LORR_CRASH_STACKTRACE` и т.д.), Docker через `RunInDocker.sh`,
  preprocessing 30 минут на сервере, процедура сабмита.
- [`tooling/benchmark_scripts.md`](tooling/benchmark_scripts.md) — как запускать
  `scripts/benchmark.py` (планировщики × scheduler × guidance × executor).
- [`tooling/run_remote.md`](tooling/run_remote.md) — обёртка для прогона на
  сервере (`scripts/run_remote.sh bench / push / pull / ssh / bootstrap`).
- [`tooling/planviz.md`](tooling/planviz.md) — оффлайн-визуализация
  `out_*.json` (траектории агентов).
- [`tooling/viewer.md`](tooling/viewer.md) — **agent-replay viewer**
  (`scripts/view.sh` + `scripts/viewer.html`): реплей движения ВСЕХ агентов по
  тикам + overlay'и (Congestion/Wait/Stuck/heatmap) + панель `metrics.*.series`
  в одном окне. Авто-ужимает большие out.json (>400 MB) до lean-копии, чтобы
  влезть в лимит длины JS-строки браузера (иначе "Unexpected end of JSON input").
- [`tooling/metrics_viewer.md`](tooling/metrics_viewer.md) —
  `scripts/metrics_viewer.html`: интерактивные per-tick графики метрик
  (motion/planner/scheduler/executor + predict + EPIBTX-рекурсия), зум/пан.
  Плюс описание C++ metrics-инфры (`out.json["metrics"]`, ~108× быстрее
  python-analyze) и флаг `-DLORR_STATS` (per-tick серии по дефолту, submission OFF).
- [`tooling/assert_exit_codes.md`](tooling/assert_exit_codes.md) — пул
  `exit_status` для `ASSERT` / `FAILED_ASSERT`.
- [`tooling/logging_levels.md`](tooling/logging_levels.md) — карта всех
  LORR_*-env флагов для трассировки и логирования (CSV колонки,
  per-tick NDJSON, EPIBTX/MSEPIBTX stats, executor verbose trace).

### Guidance / HM

- [`guidance/improve.md`](guidance/improve.md) — обзор GG-направлений:
  ★ orz corridor/bottleneck penalty (текущий `set_game()` пустой), warehouse
  sweep, random center-peak sweep, room door-weight tweaks. План
  пилотирования + acceptance criteria.
- [`guidance/heuristic_matrix.md`](guidance/heuristic_matrix.md) — устройство
  HeuristicMatrix, режимы Precomputed/Lazy/Manhattan, пороги
  `HM_THRESHOLD_GIB` и `HM_MANHATTAN_FALLBACK_CELLS`.
- [`guidance/heuristic_matrix_benchmark.md`](guidance/heuristic_matrix_benchmark.md) —
  замеры `build_row` (1.7 µs на simple → 146 ms на iron).
- [`guidance/optimize_guidance_map_prompt.md`](guidance/optimize_guidance_map_prompt.md) —
  промпт для оптимизации legacy `solution/guidance_graphs/guidance_map_*.txt`.
- [`guidance/optimize_set_function_prompt.md`](guidance/optimize_set_function_prompt.md) —
  ★ промпт для оптимизации программных `set_*()` функций (текущая
  архитектура GG): команды бенча с зафиксированными параметрами, workflow
  с traffic-heatmap'ами, acceptance criteria.
- [`guidance/visualize_gg.md`](guidance/visualize_gg.md) — как сдампить
  GG (`LORR_DUMP_GG`) и визуализировать через `scripts/visualize_gg.py` (SVG +
  pixel-PNG + heatmap для всех 16 пар dir × action), плюс рендер и top-K анализ
  traffic-хитмапов (wait / visit / forward / rotate).

---

## Конвенции добавления документации

- **Один файл — одна тема**. Не складывай несколько идей в один `.md`.
- **Кладём в правильный подкаталог**:
  - параметры задачи / журналы сабмитов / общая аналитика → `problem/`;
  - описание конкретного планировщика / семейства → `planners/<family>/`;
  - идеи и логи по scheduler / executor → `scheduler/` / `executor/`;
  - guidance / HM → `guidance/`;
  - инструменты (скрипты, build, exit codes) → `tooling/`.
- **Прописываем здесь** новый файл строкой с ссылкой и 1–2 предложениями о
  содержимом.
- **Внутри `.md`** ссылки на код пишем относительно расположения этого `.md`,
  а не от корня репозитория — относительные пути ходят по подкаталогам и в
  GitHub, и в VS Code.
