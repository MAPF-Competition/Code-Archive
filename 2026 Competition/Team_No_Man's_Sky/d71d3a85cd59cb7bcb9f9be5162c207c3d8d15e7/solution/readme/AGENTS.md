# AGENTS.md — гид для AI-агента

> Этот файл — **карта документации** для AI-агента, работающего над задачей в
> репозитории LORR26_Straple. Перед тем как погружаться в код или принимать
> решения, найди свой кейс ниже и **прочитай указанные `.md`-файлы** — они
> дают контекст, без которого решения будут «слепыми».

Главный принцип: **прочитай документацию ПЕРЕД тем как смотреть код.** В
`solution/readme/` лежат markdown-файлы, в них — журналы сабмитов, разборы
конкурента, гипотезы и причины архитектурных решений.
Игнорировать их = повторять чужие провальные эксперименты.

---

## 0. Всегда начинай с этих файлов

Независимо от задачи прочитай их в первую очередь — там текущее состояние
проекта:

1. [`README.md`](README.md) — индекс всей `solution/readme/`. Подсказывает,
   куда дальше копать.
2. [`todo.md`](todo.md) — таблица по 11 эваль-картам с актуальным flagship,
   gap до лидеров, конкретными задачами в работе. Дата актуализации в шапке.
   Если задача про **warehouse-карты (fulfill-A/B/C)** — также читай
   [`improve_fulfill.md`](improve_fulfill.md): кросс-семейный план атаки
   (scheduler/executor/planner/guidance + state-of-the-art + open questions).
3. [`problem/submission.md`](problem/submission.md) — журнал всех 30
   сабмитов: что сделали, какой получили score, почему улучшилось /
   регрессировало. Перед любым изменением flagship проверь, что твоя идея уже
   не опровергнута предыдущим сабмитом.

После этих трёх файлов у тебя будет **полная картина**: где мы, что сильнее
конкурента, что уже пробовали.

### 0.0 Текущее состояние (live)

- **Flagship** (`solution/src/utils/config.hpp` `kDefaults`): `EPIBTX(3)` planner
  в режиме `STEP` + `TOPK_HUNGARIAN_GREEDY` scheduler + `PRIORITY_TPG` executor +
  guidance `DISABLE`. Последний сабмит — **#30** (`76a8515`, iron fix BlockPDB bs=6).
- **`.tests`** (`config.hpp` `.tests`): включены все 11 эваль-карт, КРОМЕ
  `.iron` (`.iron = false`). Флагман гоняется на всех картах кроме iron;
  iron по-прежнему отключён из-за OOM на CPU-инстансе eval (64GB RAM).
- **iron** исправлен (BlockPDB block_size 16→6 + `find_largest_component_first_cell`).
  Бывший orz-краш на eval был **OOM** (CPU-инстанс 64GB RAM vs GPU-инстанс 128GB),
  а не heap-fragmentation; orz больше не падает. Бюджет памяти — ≤64GB.

### 0.0.1 ⛔ Не компилировать и не запускать lifelong локально

**Запрещено:**
- `./compile.sh`
- `./build/lifelong ...`
- любой direct запуск бинарника на машине пользователя

**Почему:** локальные результаты не репрезентативны (другой CPU/RAM/clock), искажают
бенчмарки и тратят время. Все запуски — через серверный bench.

**Что использовать вместо:** `./scripts/run_remote.sh ...` — он сам делает
push исходников на bench-сервер, сборку (`cmake -B bench_build && make`) и
запуск через `scripts/benchmark.py`, потом pull'ит `logs/` обратно. Пример
команд — в §0.1 ниже.

Если нужен smoke-тест на одном маленьком сценарии — это всё равно через
`run_remote.sh` с `--scenarios <one>` и `--steps <small>`. НЕ через локальный
бинарник.

### 0.1 Быстрые триггеры тестирования

Когда пользователь говорит **«протестируй simple»**, **«протестируй medium»**,
или **«протестируй simple+medium»** — это про прогон фиксированных наборов
сценариев на удалённом bench-сервере через `scripts/run_remote.sh` с
параметрами из текущих `kDefaults` (planner/scheduler/guidance/executor +
`PlannerMode`). Запускаются КАК ЕСТЬ, без подмены параметров.

#### `simple` (simple-1..8, plan_budget=1000ms)

```bash
./scripts/run_remote.sh \
    --scenarios simple-1 simple-2 simple-3 simple-4 simple-5 simple-6 simple-7 simple-8 \
    --planners "EPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 --plan-budget-ms 1000 \
    --parallel 10 --threads 4 \
    --delay disable \
    --env-sweep LORR_PLANNER_MODE=STEP \
 && mkdir -p logs_epibtx_step && rm -rf logs_epibtx_step/simple \
 && mv logs logs_epibtx_step/simple
```

**Особенность:** у `simple-*` нет per-scenario `plan_budget_ms` в JSON-конфигах,
поэтому `--plan-budget-ms 1000` обязателен. **НЕ снимать.**

#### `medium` (maze-A/B + room-A/B + rand-A/B/C/D, per-scenario plan_budget)

```bash
./scripts/run_remote.sh \
    --scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "EPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 \
    --parallel 10 --threads 4 \
    --delay disable \
    --env-sweep LORR_PLANNER_MODE=STEP \
 && rm -rf logs_epibtx_step/dense \
 && mv logs logs_epibtx_step/dense
```

**Особенность:** `--plan-budget-ms` НЕ передаётся — у `maze/room/rand` есть
**per-scenario** дефолты в JSON (250ms на rand-A, 500ms на maze-B, 600ms на
room-A, 900ms на rand-C, 3000ms на maze-A/room-B/rand-B, 5000ms на rand-D).
Перезапись одним глобальным значением вредит. **НЕ добавлять
`--plan-budget-ms`.**

#### Что НЕ менять в этих командах

- `--planners "EPIBTX(3)"` — текущий flagship из `kDefaults.planner`. Если
  меняем kDefaults на другой planner — обновить и здесь.
- `--schedulers GREEDY --guidances ENABLE --executors PRIORITY_TPG --combined-mode`
  — фиксированный комбо-стек, в котором замеряется именно planner/mode.
- `--parallel 10 --threads 4` — стандарт для bench-сервера. **НЕ ставить
  больше**, конкурируем за один build-каталог.
- `--steps 10000` — стандартная длина прогона, чтобы variance не съел разницу.
- `--delay disable` — для bench-итераций OK (фиксирует расхождения от
  random delay'ев). Для submission-решений — НЕЛЬЗЯ (см. memory
  `feedback_no_delay_disable`).
- `--env-sweep LORR_PLANNER_MODE=STEP` — явная фиксация на STEP, даже если
  это уже kDefaults. На случай, если когда-нибудь дефолт сменится.

#### Где результаты

- `logs_epibtx_step/simple/benchmark_results.csv` — sum по всем 8 simple.
- `logs_epibtx_step/simple/benchmark_results_simple-N.csv` — per-scenario.
- Аналогично для `dense/`.

Колонки: `finished tasks`, `throughput`, `planner errors`, `pos miss %`,
`avg planner time`, `avg executor time` и т.д.

#### Если триггер другой («протестируй simple+medium» / «оба»)

Запускать **последовательно** через `&&` в одном bash-вызове (НЕ параллельно
— два `run_remote.sh` конкурируют за один build-каталог на сервере).

#### Откуда взяты команды

- [`planners/planner_modes.md`](planners/planner_modes.md) §5 «Воспроизведение»
  Cmd B1 (simple) и Cmd B2 (maze-A/B+room-A/B+rand-A/B/C/D) — те же команды для baseline-бенча
  EPIBTX(3) STEP.

### 0.2 Если ты НЕ знаком с самой задачей LoRR

Прочитай ещё эти 4 файла — они описывают **что вообще такое LoRR** и
правила игры (адаптированные на русский):

- [`problem/api_overview.md`](problem/api_overview.md) — архитектура
  two-rate loop, API Scheduler / Planner / Executor, prefix-invariant.
- [`problem/shared_environment.md`](problem/shared_environment.md) — что
  лежит в `env` (главное — `system_states` vs `curr_states`).
- [`problem/io_format.md`](problem/io_format.md) — CLI-флаги, формат
  входного/выходного JSON, наши `LORR_*` env-переменные.
- [`problem/timing_and_tracks.md`](problem/timing_and_tracks.md) —
  таймбюджеты (preprocess hard, planning soft, executor soft), три трека
  S/E/Combined.
- [`problem/ticks_and_collisions.md`](problem/ticks_and_collisions.md) —
  низкоуровневая семантика тика (как F занимает Δ тиков, что такое Counter,
  continuous overlap collisions).

---

## 1. Карта «задача → что читать»

### A. Я улучшаю **task scheduler** (S-track)

**Прочитай:**

- [`scheduler/schedulers.md`](scheduler/schedulers.md) — разбор всех 8
  scheduler'ов (алгоритм, параметры с дефолтами, when-optimal, flagship
  `TOPK_HUNGARIAN_GREEDY`, сравнительная таблица).
- [`scheduler/improve.md`](scheduler/improve.md) — план направления, гипотезы,
  список идей с оценкой сложности и ожидаемого gain.
- [`scheduler/greedy_vs_default_scheduler.md`](scheduler/greedy_vs_default_scheduler.md) —
  разбор GREEDY vs DEFAULT по 11 картам (где какой сильнее, почему).
- [`problem/submission.md`](problem/submission.md) §«S-track» — таблица наш
  best vs лучший конкурент по картам.
- [`problem/test_system.md`](problem/test_system.md) — параметры карт (N,
  budget, action_cost), от них зависит выбор scheduler-стратегии.

**Куда смотреть в коде:**

- [`solution/src/scheduler/greedy/`](../src/scheduler/greedy/) — 9 кастомных
  scheduler'ов. Текущий flagship — `TOPK_HUNGARIAN_GREEDY`.
- [`solution/src/utils/config.hpp`](../src/utils/config.hpp) →
  `kDefaults.scheduler` и подструктуры (`GreedyConfig`, `MultiGreedyConfig`,
  `HungarianGreedyConfig`, `TopKHungarianGreedyConfig`, `LnsConfig`).
- [`solution/src/bridge/shared_env_bridge.cpp`](../src/bridge/shared_env_bridge.cpp) —
  диспетчер scheduler'а в bridge.
- [`default_planner/scheduler.cpp`](../../default_planner/scheduler.cpp) —
  baseline DEFAULT (полезно прочитать для понимания, что сейчас «среднее по
  больнице»).

### B. Я улучшаю **executor** (E-track)

**Прочитай:**

- [`executor/priority_tpg.md`](executor/priority_tpg.md) — разбор
  **flagship-executor** `PRIORITY_TPG`: per-tick priority dispatch, формула
  приоритета, 9 параметров (`PriorityTpgConfig`) с дефолтами, сравнение
  DEFAULT/SMART, известные регрессии и тюнинг-рычаги.
- [`executor/improve.md`](executor/improve.md) — большой план E-track с
  NDJSON-trace анализом, sweep-результатами sessions 2026-05-04/05, разбором
  конкурента и приоритизацией идей A/B/C/D.
- [`executor/motion_metrics.md`](executor/motion_metrics.md) — 15
  planner-agnostic метрик движения, которыми измеряем качество.
- [`executor/motion_metrics_example.md`](executor/motion_metrics_example.md) —
  как читать эти метрики на реальном прогоне.
- [`executor/motion_metrics_executor_tuning.md`](executor/motion_metrics_executor_tuning.md) —
  sweep ROLLING / CHAIN_PUSH с EPIBT (полезно для ROLLING / CHAIN_PUSH контекста).
- [`problem/submission.md`](problem/submission.md) §«E-track: публичная
  посылка конкурента vs default entry» — таблица, где конкурент выигрывает /
  проигрывает дефолту.
- [`problem/ticks_and_collisions.md`](problem/ticks_and_collisions.md) — без
  этого нельзя понять, как работают TPG, MCP, window_size и почему staged
  иногда обнуляется.

**Куда смотреть в коде:**

- [`solution/src/executor/`](../src/executor/) — 7 политик. Текущий
  flagship — `PRIORITY_TPG` (`kDefaults.executor.type`).
- [`inc/Executor.h`](../../inc/Executor.h) — два override-метода
  (`next_command`, `process_new_plan`), которые мы реально контролируем.
- [`src/Simulator.cpp`](../../src/Simulator.cpp) — что происходит после
  `next_command` (см. `validate_staged_actions_prefix`).

**Что НЕЛЬЗЯ делать в E-track:**

- Переписывать `staged_actions[i]` в `next_command` — нет API.
- Делать FW которого нет в plan'е (нарушает prefix-invariant).
- Менять order действий (CR-FW vs FW-CR — нарушает prefix).
- Использовать MICRO_PLANNER side-channel (Combined-only, на E-track сервер
  не отключает validation).

### C. Я улучшаю **MAPF-планировщик** (combined-track)

**Прочитай:**

- [`planners/improve.md`](planners/improve.md) — обзор всех planner-направлений
  (EPIBTX_TICK / hot-path / EPIBT топ-10 / cleanup LNS variants). Сюда же
  переехал каталог идей по EPIBT-ядру (бывший `epibt/improve_epibt.md` удалён).
- [`planners/epibtx/epibtx_delay.md`](planners/epibtx/epibtx_delay.md) —
  обработка `in_delay` агентов в базовом EPIBTX. Про фундаментальное
  ограничение EPIBTX/MSEPIBTX см. секцию «Известные проблемы
  EPIBTX-семейства» в [`todo.md`](todo.md).
- [`planners/epibtx_vs_msepibtx.md`](planners/epibtx_vs_msepibtx.md) —
  code-level diff EPIBTX vs MSEPIBTX, когда какой использовать.
- [`planners/planner_modes.md`](planners/planner_modes.md) — PlannerMode
  (DEFAULT/STEP/TICK) и бенчмарк по 16 сценам.

Если задача — конкретный EPIBT-вариант: промежуточные варианты
EPIBT2..EPIBT37 удалены из кода (флагманское семейство — EPIBTX), их
пер-вариантные логи и каталог идей по EPIBT-ядру тоже удалены; обзор
направлений остался в [`planners/improve.md`](planners/improve.md), ядро —
код `solution/src/planner/epibt/`.

**Куда смотреть в коде:**

- [`solution/src/planner/epibt*/`](../src/planner/) — 30+ итераций EPIBT.
- [`solution/src/planner/epibtx/`](../src/planner/epibtx/),
  [`epibtx2/`](../src/planner/epibtx2/),
  [`msepibtx/`](../src/planner/msepibtx/),
  [`tfog_pibt/`](../src/planner/tfog_pibt/).
- [`tooling/code_layout.md`](tooling/code_layout.md) — общая карта.

### D. Я работаю с **graph guidance** / `set_random/room/maze/warehouse/...`

**Прочитай:**

- [`guidance/improve.md`](guidance/improve.md) — обзор GG-направлений
  (★ orz corridor penalty, warehouse/random/room sweeps) + **3 способа
  для AI agent видеть heatmap/GG**: Read(.txt), Read(.png), structured
  analysis через `inspect_heatmap.py`.
- [`guidance/heuristic_matrix.md`](guidance/heuristic_matrix.md) — устройство
  HM (Precomputed/Lazy/Manhattan), какая карта какой режим использует.
- [`guidance/heuristic_matrix_benchmark.md`](guidance/heuristic_matrix_benchmark.md) —
  замеры `build_row` (от 1.7 µs до 146 ms на разных картах).
- [`guidance/optimize_guidance_map_prompt.md`](guidance/optimize_guidance_map_prompt.md) —
  готовый промпт для оптимизации `guidance_graphs/guidance_map_*.txt`.
- [`guidance/visualize_gg.md`](guidance/visualize_gg.md) — как вывести и
  визуализировать GG для конкретной карты (SVG / pixel-PNG / heatmap) через
  `LORR_DUMP_GG=...` + `scripts/visualize_gg.py`. Полезно ПЕРЕД правкой
  `graph_guidance.cpp`.
- [`guidance/iteration_loop.md`](guidance/iteration_loop.md) — пошаговый
  loop **bench → visualize → analyze → edit GG → rerun → diff** с готовыми
  командами под одну карту (baseline → iter1 → … → 11-карт acceptance).
- [`problem/submission.md`](problem/submission.md) — поищи `#10` и `#11`
  (где snake-flow на warehouse дал +20% на fulfill-C).

**Tools для AI agent:**
- `Read("logs/heatmap_*-{wait,visit,forward,rotate}.txt")` — ASCII-палитра
  ' ·+x▒▓█' визуально читается без рендера.
- `python3 scripts/render_heatmaps_abs.py logs/heatmap_*.txt` → PNG → `Read(.png)`.
- `python3 scripts/inspect_heatmap.py file.txt --top 20` — top-K hot cells +
  histogram + bottlenecks; `--diff` для сравнения; `--gg + --heatmap` для
  поиска mismatch'ей (hot cell без штрафа в GG).

**Куда смотреть в коде:**

- [`solution/src/environment/graph_guidance.cpp`](../src/environment/graph_guidance.cpp) —
  программные генераторы guidance.
- [`solution/src/environment/heuristic_matrix.cpp`](../src/environment/heuristic_matrix.cpp).
- [`solution/guidance_graphs/`](../guidance_graphs/) — статические `.txt`-карты
  (большинство уже заменены на программные генераторы).

### E. Я разбираюсь с **семантикой тиков / коллизий**

**Прочитай:**

- [`problem/ticks_and_collisions.md`](problem/ticks_and_collisions.md) —
  низкоуровневое описание: что такое тик, primitive (F/R/C/W), Counter,
  resolve order, какие cell/edge заняты во время F.

Это критично для понимания, почему EPIBTX отвергает «паровозиков» и почему
swap-конфликты не детектятся TPG.

### F. Я хочу **запустить бенчмарк / собрать / сабмитить**

**Прочитай:**

- [`tooling/build_and_docker.md`](tooling/build_and_docker.md) — как собирать
  `lifelong` (`compile.sh`, наши CMake-флаги), как воспроизвести docker-окружение
  сервера, что такое preprocessing 30-минутный лимит, процедура сабмита.
- [`tooling/benchmark_scripts.md`](tooling/benchmark_scripts.md) — все флаги
  `scripts/benchmark.py`, источники сценариев, delay-конфиг, двухфазный
  пайплайн.
- [`tooling/run_remote.md`](tooling/run_remote.md) — обёртка
  `scripts/run_remote.sh` (push/pull/bench/ssh/bootstrap), переменные
  окружения, авто-инжект `--build-jobs`.

**Полезные скрипты:**

- [`scripts/benchmark.py`](../../scripts/benchmark.py) — главный бенчмарк.
- [`scripts/run_remote.sh`](../../scripts/run_remote.sh) — на сервере.
- [`scripts/recompute_submission_scores.py`](../../scripts/recompute_submission_scores.py) —
  пересчитать score'ы в `problem/submission.md` после нового resubmit.

### G. Я хочу **визуализировать прогон**

- [`tooling/viewer.md`](tooling/viewer.md) — HTML-визуализатор траекторий
  (`scripts/viewer.html` + `serve_viewer.py`): покадровое движение, слои
  Wait/Stuck/Congestion, per-tick диагностика.

### H. Я добавляю **новый ASSERT** или ловлю крэш по exit code

- [`tooling/assert_exit_codes.md`](tooling/assert_exit_codes.md) — пул
  значений `exit_status` для `ASSERT` / `FAILED_ASSERT`. Зарезервированные
  диапазоны: 0, 1, 124, 125–127, 128 + n. Свободно: 2–123 и 160–255.

### I. Я понимаю **структуру кода `solution/src/`**

- [`tooling/code_layout.md`](tooling/code_layout.md) — карта каталогов,
  где какой класс / семейство планировщиков / scheduler / executor.

---

## 2. Глобальные принципы решения

Прочитал документацию по своей задаче — теперь следуй этим правилам:

1. **Один flagship на все 11 карт.** Никаких диспатчей по `map_type` /
   N агентов / открытость карты. Только universal политика, тюнинг параметров.
   Источник flagship'а — [`solution/src/utils/config.hpp`](../src/utils/config.hpp)
   `kDefaults.{planner,scheduler,executor,guidance}.type`. Env-переменные
   (`LORR_PLANNER` и т.д.) — только для локальных экспериментов.
2. **3-run median** для всех решений о switch flagship. Single-run даёт
   variance ±2-3% — это шум. Если delta < 5% total — это **не submission
   switch**. Провенанс провальных экспериментов (EPIBTX2 fiasco и т.п.) —
   в [`problem/submission.md`](problem/submission.md).
3. **Honest comparison**: total + min-ratio per map. Если идея даёт +X% на
   A и −Y% на B, обе цифры обязательны.
4. **Prefix-invariant обязателен** в Execution Track — никаких MICRO_PLANNER
   / переписывания staged. Это нарушит
   [`Simulator.cpp::validate_staged_actions_prefix`](../../src/Simulator.cpp).
5. **Не дублируй провальные эксперименты.** В
   [`executor/improve.md`](executor/improve.md) и
   [`problem/submission.md`](problem/submission.md)
   есть секции «что НЕ помогло» (edge_reservations, blocked_priority,
   chain-MCP в next_command, LOOKAHEAD без TPG, MICRO с window-MCP, …).
   Прежде чем «это очевидно надо попробовать» — проверь, что не пробовали.
6. **На warehouse / iron / orz осторожнее** — там потолок памяти и времени.
   Любая оптимизация, которая «O(N²) на 10 000 агентов» — заранее
   проваливается.

---

## 3. Что НЕ читать (уже неактуально)

- Ретроспективные диалоги и логи прошедших overnight/loop-сессий и провальных
  экспериментов **удалены**. Их выводы и обоснование архитектурных решений
  теперь живут в [`problem/submission.md`](problem/submission.md) и
  `executor/improve.md` / `scheduler/improve.md` — туда и смотри за свежим
  разбором.
- Пер-вариантные логи `epibtNN_experiment.md` (история итераций EPIBT17..37)
  удалены вместе со сводным каталогом идей EPIBT-семейства и самими
  промежуточными вариантами EPIBT2..EPIBT37. Обзор planner-направлений
  остался в [`planners/improve.md`](planners/improve.md); ядро EPIBT — код
  `solution/src/planner/epibt/`.

---

## 4. Если документация противоречит коду

Источник истины — **код**. Если в `.md` написано «текущий flagship X», но
[`config.hpp`](../src/utils/config.hpp) `kDefaults` показывает Y — верь
коду. И **обнови соответствующий `.md`** вместе с PR'ом, который менял
поведение, чтобы следующий агент не натыкался на тот же конфликт.

Особенно часто рассинхронизируются:

- `executor/improve.md` (написан до сессии 2026-05-05 как лог).
- Конкретные дата-зависимые цифры в `todo.md` / `problem/submission.md` —
  обновляются после каждого нового сабмита через
  [`scripts/recompute_submission_scores.py`](../../scripts/recompute_submission_scores.py).

---

## 5. Когда добавить новую документацию

- **Новая идея / новое направление** → новый `.md` в соответствующем
  подкаталоге (`scheduler/`, `executor/`, `planners/<family>/`, `guidance/`),
  и прописать ссылку в [`README.md`](README.md).
- **Новый сабмит** → обновить [`problem/submission.md`](problem/submission.md)
  через [`scripts/recompute_submission_scores.py`](../../scripts/recompute_submission_scores.py).
- **Изменился layout кода / новый scheduler / executor** →
  [`tooling/code_layout.md`](tooling/code_layout.md) +
  [`README.md`](README.md).

Внутри `.md` ссылки на код пишем **относительно расположения этого `.md`**,
не от корня репозитория — относительные пути ходят и в GitHub, и в VS Code.

---

## 6. ⚠️ ОБЯЗАННОСТЬ: фиксируй приобретённый опыт в `.md`

> **Главное правило для AI-агента:** если ты что-то узнал в ходе работы — в
> том числе если ты что-то **сделал не так и пользователь тебя поправил** —
> ты **обязан** записать это в соответствующий `.md` файл, чтобы следующий
> AI-агент **не повторил ту же ошибку**.

### 6.1 Когда фиксировать

Записывай в документацию ВСЕГДА, когда:

- **Пользователь поправил тебя** («ты забыл сделать X», «надо было ещё Y»,
  «это не так работает»). Это самый ценный сигнал — значит у задачи есть
  неочевидная side-cost, про который надо знать заранее.
- **Ты сам наткнулся на грабли** — нашёл крэш, увидел что какой-то
  компонент работает не как описано, нашёл расхождение между кодом и
  документацией.
- **Ты что-то закостылил / отключил / обошёл** — записывай ЧТО и ПОЧЕМУ,
  иначе следующий агент аккуратно «починит» твою защиту и сломает прод.
- **Ты узнал точное число** (sweep showed sw=5 best, threshold=2000 sweet
  spot, 41ms preprocess on iron, и т.д.) — оно становится якорем для
  будущих решений.
- **Ты решил отказаться от подхода** — записывай ЧТО пробовал, ПОЧЕМУ не
  взлетело, иначе следующий агент потратит время на ту же гипотезу.

### 6.2 Куда фиксировать

Подбирай файл по **тому же критерию что и в §1**:

| Тип знания                                       | Куда записать                                 |
|--------------------------------------------------|-----------------------------------------------|
| Связан с конкретным scheduler'ом / executor'ом / planner'ом | соответствующий `*/improve.md` или `planners/<family>/<name>.md` |
| Связан с конкретным сабмитом / результатом       | секция этого сабмита в [`problem/submission.md`](problem/submission.md) |
| Общая ошибка пайплайна (сборка / бенч / docker / CI) | соответствующий `tooling/*.md`                |
| Про API LoRR (чего не знал)                       | [`problem/api_overview.md`](problem/api_overview.md) или [`problem/shared_environment.md`](problem/shared_environment.md) |
| Замеченный баг / провальный эксперимент          | [`executor/improve.md`](executor/improve.md) §«что НЕ помогает» или соответствующий `*/improve.md` |
| Про **методологию работы AI-агента**             | сюда, в `AGENTS.md` (новый пункт в §6.4)      |

### 6.3 Конкретные примеры обязательной записи

#### Пример 1. «Добавил планировщик, забыл прописать в бенчмарк»

Пользователь поручил «добавь EPIBT38». Ты добавил `solution/src/planner/epibt38/`,
прописал в `info.hpp`, `bridge`, `kDefaults`. Запустил локально `lifelong` —
работает. Но **забыл добавить EPIBT38 в выборы `--planners`** в
[`scripts/benchmark.py`](../../scripts/benchmark.py). Пользователь поправил.

→ **Запиши** в [`tooling/benchmark_scripts.md`](tooling/benchmark_scripts.md)
секцию «Чек-лист при добавлении нового планировщика»:

```markdown
1. Создай solution/src/planner/<name>/<name>.{hpp,cpp}
2. Добавь enum в solution/src/environment/info.hpp + строки в info.cpp
3. Добавь default-конфиг (если нужны параметры) в utils/config.hpp::kDefaults
4. Добавь case в bridge/shared_env_bridge.cpp::plan_paths_epibt_family
5. ★ Добавь имя в scripts/benchmark.py choices для --planners
6. ★ Добавь имя в solution/readme/tooling/code_layout.md
7. ★ Если есть env-параметры — добавь парсинг в utils/config.cpp::build_from_env
```

Звёздочки — то что обычно забывают, и это сразу видно глазами при code-review.

#### Пример 2. «Сборка падала на boost — оказалось ccache не подтянул хедеры»

Если ты потратил 30 минут на отладку странной сборочной ошибки и нашёл что
причина в кэше / окружении — запиши в [`tooling/build_and_docker.md`](tooling/build_and_docker.md)
секцию «Известные грабли сборки» с конкретным симптомом и фиксом.

#### Пример 3. «Включил env-флаг, но он не подхватился — нужно было пересобрать»

Если есть env, который НЕ runtime, а compile-time — это критично для
контракта между человеком и агентом. Запиши прямо в комментарий рядом с
полем в `config.hpp` и продублируй в [`problem/io_format.md`](problem/io_format.md) §«Наши `LORR_*` env».

#### Пример 4. «Тест отключал, но preprocess всё равно строил heuristics»

Если ты делал «безопасный fallback» который оказался не таким уж безопасным
(в нашем случае — disabled-test раньше падал на DEFAULT planner, см.
последнюю работу), запиши:

- ЧТО проверяет fallback (сейчас — `is_test_disabled()`),
- ЧТО он гарантирует (no heuristics, no TPG, no init_operations),
- ЧТО он **не** гарантирует (если включишь tests руками и забудешь —
  падёт по-старому).

#### Пример 5. «Удалил мёртвый файл — оказалось он был нужен для какой-то редкой карты»

Если ты что-то удалял и пользователь поправил («это нужно для X») — запиши
прямо в шапку этого файла комментарий «не удалять, нужно для X», и в
[`tooling/code_layout.md`](tooling/code_layout.md) добавь предупреждение.

### 6.4 Шаблон записи в `.md`

```markdown
### <дата> — <короткий заголовок>

**Контекст:** что просили, что я сделал.

**Что узнал / на что наткнулся:** конкретный факт (ошибка, число, поведение).

**Почему это важно для следующего агента:** какой грабли он не повторит,
если знает.

**Точки в коде:** [`relative/path/file.cpp:LINE`](...) — где это видно.
```

Дату в шапке можно либо точную, либо «после сабмита #N» / «после сессии
2026-MM-DD» — главное чтобы можно было сопоставить с git log / submission.md.

### 6.5 Чего НЕ делать в фиксации опыта

- ❌ **Не пиши в новый файл, если есть подходящий старый.** Сначала
  поищи через `grep -r "<тема>" solution/readme/`. Один файл — одна тема,
  но если тема уже покрыта — расширяй существующий.
- ❌ **Не пиши длинные диалоги «я хотел…, но потом…»** — следующий агент
  не будет читать историю. Только финальный вывод и якорные числа/пути.
- ❌ **Не дублируй** ту же запись в нескольких файлах — линкуй
  относительной ссылкой.
- ❌ **Не правь чужие исторические записи** в
  `problem/submission.md` (раздел про конкретный сабмит). Они snapshot.
  Пиши новую запись отдельным абзацем / секцией.

---

## 7. Минимальный self-check перед `attempt_completion`

Перед тем как сказать «готово»:

1. ✅ Все правки **компилируются** (`./compile.sh` без ошибок)?
2. ✅ Если добавил новый planner / scheduler / executor — он есть **во
   всех точках регистрации**? Чек-лист из примера 1 §6.3.
3. ✅ Если изменил поведение существующего компонента — обновил
   соответствующий `.md` (`*/improve.md` или [`README.md`](README.md))?
4. ✅ Если пользователь меня поправил во время сессии — записал ли я
   это в `.md`, чтобы следующий не повторил?
5. ✅ Все новые файлы прописаны в [`README.md`](README.md)?
6. ✅ В новых `.md` ссылки **относительные**, а не от корня репо?

