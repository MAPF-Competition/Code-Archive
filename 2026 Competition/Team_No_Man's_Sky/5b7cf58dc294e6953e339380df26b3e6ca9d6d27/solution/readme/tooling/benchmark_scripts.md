# Бенчмарк-скрипты и визуализация

Единственный скрипт — [`scripts/benchmark.py`](../../../scripts/benchmark.py) — принимает списки сценариев, планировщиков, schedulers и guidance флагами и прогоняет декартово произведение. Его же используй и для матрицы из десятков ячеек, и для одной-единственной конфигурации.

## Общие флаги

- **`--threads N`** — размер пула потоков *внутри* `lifelong` (runtime env `LORR_THREADS=N`, не CMake-флаг). Default 30.
- **`--parallel N`** — сколько ячеек строится/симулируется одновременно через `ThreadPoolExecutor`. **Независим** от `--threads`: реальная нагрузка ядер ≈ `parallel * threads`. Подбирайте под свою машину (например, сервер на 32 ядра — `--parallel 1 --threads 30` или `--parallel 8 --threads 4`).
- **`--sanitize-address`** — `-DLORR_SANITIZE_ADDRESS=ON`.
- **`--no-crash-stacktrace`** — `-DLORR_CRASH_STACKTRACE=OFF`.
- **`--no-debug`** — `-DLORR_DEBUG=OFF`: отключить `DEBUG_LOG`. **По умолчанию бенч собирает с `LORR_DEBUG=ON`** — вывод `DEBUG_LOG` (примитивы планера и LoRR-план из [`planner_dispatch.cpp`](../../src/planner/planner_dispatch.cpp) + verbose greedy-scheduler из [`scheduler_dispatch.cpp`](../../src/scheduler/scheduler_dispatch.cpp)) идёт в stderr → `logs/run_*.log`. Тихим (OFF) собирается только `compile.sh` (submission).
- **`--no-reassign`** — `-DLORR_SCHEDULER_ENABLE_REASSIGN=OFF`.
- **`--epibt-depth N`** — глубина EPIBT-макрооперации **по умолчанию** для планеров без явного суффикса. Передаётся в env `LORR_EPIBT_DEPTH` и читается в [`shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp) до `init_operations()`. Для конкретной ячейки глубину можно указать суффиксом: `EPIBT(4)`, `EPIBT2(5)` — тогда она переопределяет `--epibt-depth`.

## Универсальный прогон (`scripts/benchmark.py`)

Пишет `logs/benchmark_results.csv`, соседний `.md`, логи (`run_<tag>.log`) и результаты симуляции (`out_<tag>.json`) по каждой ячейке. Перед запуском **удаляет каталоги `logs/` и `results/`** (чистый прогон) — оба отключаются флагом `--keep-logs`. Выходной путь CSV переопределяется `--csv` (тогда `--csv`-папка не чистится — пользователь сам ей управляет).

### Обязательные флаги

- `--planners NAME [NAME ...]` — список MAPF-планировщиков (env `LORR_PLANNER` в симуляции). Выбор: `DEFAULT`, `PIBT`, `CAUSAL_PIBT`, `PIBT_TF`, `EPIBT`, `EPIBT_LNS`, `PEPIBT_LNS`, `EPIBT2`, `EPIBT2_LNS`, `EPIBT3`, `EPIBT5`, `EPIBT6`, `EPIBT7`. Для EPIBT-family можно указать глубину суффиксом: `EPIBT(4)`, `EPIBT2(5)`, `EPIBT7(3)` — значение уезжает в env `LORR_EPIBT_DEPTH=<N>` в момент запуска, без пересборки. Одна ячейка = одна глубина; можно смешивать в одном прогоне (`--planners EPIBT(3) EPIBT(4) EPIBT(5)` — свип).
- `--schedulers NAME [NAME ...]` — task scheduler (env `LORR_SCHEDULER`): `CONFIG`, `DEFAULT`, `GREEDY`, `MULTI_GREEDY`, `CONGESTION_GREEDY`, `HUNGARIAN_GREEDY`, `TOPK_HUNGARIAN_GREEDY`, `SSP_GREEDY`, `LNS`, `LNS2` (см. `ALL_SCHEDULERS` в [`scripts/benchmark.py`](../../../scripts/benchmark.py)).
- `--guidances NAME [NAME ...]` — graph guidance (env `LORR_GUIDANCE`): `DISABLE`, `ENABLE`.

Раньше эти значения прокидывались через `-DLORR_*_TYPE` в CMake — каждое сочетание требовало отдельной сборки. Теперь всё runtime через env: **одна сборка на весь прогон benchmark.py**, симуляции переключаются env-переменными. Дефолтов нет — всегда явно указывай измерения.

Executor задаётся флагом `--executors` (plural), env `LORR_EXECUTOR`. Можно перечислить несколько имён — добавит ось в матрицу. Без флага → `CONFIG` (kDefaults). Singular `--executor` НЕ существует. Полный список choices — в опциональных осях ниже.

### Опциональные оси

- `--executors NAME [NAME ...]` — env `LORR_EXECUTOR`: `CONFIG`, `ROLLING`, `DEFAULT`, `CHAIN_PUSH`, `SMART`, `PRIORITY_TPG` (плюс экспериментальные `SMART_CHAIN`, `SMART_ADAPT`, `SMART_BEST`, `LOOKAHEAD`, `MICRO`). Без флага → `CONFIG` (kDefaults; текущий флагманский executor — `PRIORITY_TPG`, см. `kDefaults.executor.type` в [`solution/src/utils/config.hpp`](../../src/utils/config.hpp)). Можно перечислить несколько — добавит ось в матрицу.- `--micro-planners NAME [NAME ...]` — env `LORR_MICRO_PLANNER`: `DISABLE`, `ENABLE`. Default `DISABLE`. **Combined-трек only.** При `ENABLE` `Executor::next_command` каждый тик прогоняет жадный 1-step lookahead по HM для каждого агента и перезаписывает первый элемент `staged_actions[i]`, если найдено действие, которое снижает HM-расстояние и не конфликтует с per-tick cell-reservation. Главный planner вызывается раз в `planCommTimeLimit`, executor — каждый тик. Bypass'ит default executor's TPG (значение `--executors` игнорируется при `ENABLE`). Реализация — `next_command_micro_planner` в [`solution/src/executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp). **ВАЖНО:** `ENABLE` требует `--combined-mode`, иначе Simulator падает на `validate_staged_actions_prefix`.
- `--combined-mode` — флаг (без значения). Прокидывает `--disableStagedActionValidation` в `lifelong`. Без него `Simulator::process_new_plan` проверяет `staged_actions ⊆ prefix(prev_staged + plan)` и кидает `runtime_error`, если executor самостоятельно перезаписывает план (см. [`src/Simulator.cpp`](../../../src/Simulator.cpp)). Использовать вместе с `--micro-planners ENABLE` или с любым другим custom executor'ом, который должен переписывать `staged_actions`.

### Источники сценариев (минимум один; можно комбинировать — дубликаты отбрасываются)

- `--scenarios NAME [NAME ...]` / `-S` — имена из `SCENARIOS` в скрипте. Полный список: `random-1`, `random-100` … `random-800`, `random64-1`, `random64-100` … `random64-800` (шаг 100) и `random64-1000` … `random64-3500` (шаг 500; карта имеет 3687 свободных клеток, поэтому 4000 не влезает), `simple-1` … `simple-9`, `city`, `warehouse-small`, `warehouse-large`, `sortation`, `game`, `room-1`, `room-100` … `room-800` (шаг 100, плюс `room-150`, `room-250`), `maze-1`, `maze-40`, `maze-50`, `maze-80`, `maze-120`, `maze-160`, `maze-200`, `maze-300`, `maze-400`, `maze-500`, `maze-600`, `iron-10000`. Сценарии с `-1` — single-agent smoke-тесты (~50 задач), удобно для проверки бинарника без конфликтов. Перегенерация random/random64/simple/room/maze: [`scripts/generate_random_domain_team_sizes.py`](../../../scripts/generate_random_domain_team_sizes.py), [`scripts/generate_random64_domain_team_sizes.py`](../../../scripts/generate_random64_domain_team_sizes.py), [`scripts/generate_simple_domain_team_sizes.py`](../../../scripts/generate_simple_domain_team_sizes.py), [`scripts/generate_room_domain_team_sizes.py`](../../../scripts/generate_room_domain_team_sizes.py), [`scripts/generate_maze_domain_team_sizes.py`](../../../scripts/generate_maze_domain_team_sizes.py).
- `--scenario-group GROUP [GROUP ...]` — пресеты:
  - `all` — все сценарии;
  - `high-load` — `room-250 maze-80 random64-500` (см. [optimize_guidance_map_prompt.md](../guidance/optimize_guidance_map_prompt.md));
  - `random-team` — `random-100 … random-800`;
  - `simple-team` — `simple-1 … simple-9`;
  - `room-team` — `room-100 … room-800` (шаг 100);
  - `random64-team` — `random64-100 … random64-800` (шаг 100) + `random64-1000 … random64-3500` (шаг 500).
- `--input PATH` — свой JSON (в CSV попадёт как `scenario=custom`).

### Симуляторные delays

- `--delay enable|disable` (default `enable`) — управляет полем `delayConfig.pDelay` входного JSON. `enable` использует JSON как есть. `disable` материализует копию каждого выбранного входа в `logs/inputs/<scenario>/<orig_name>.json` с `pDelay=0` и симлинками на соседние `maps/`/`agents/`/`tasks/` — относительные пути из JSON разрешаются через симлинки, оригинальные файлы не трогаются. Удобно для smoke-проверок без шума случайных задержек агентов.

> ⚠️ **НЕ использовать `--delay disable` для оценочных бенчей**. Eval-сервер
> запускает сценарии с **реальным `pDelay`** из JSON (e.g. `pDelay=0.01`
> Bernoulli на random64). Без delay скрываются race conditions с
> `simulate_delay()`, которые на eval ломают submission. Реальный пример:
> старый `head_conflict_guard` (до commit `24483c0`) проходил локально с
> `--delay disable` (SUM 35539 на rand-A..D) и падал на eval с ASSERT 68
> head-on F deadlock — `simulate_delay()` снимал delay у агента ПОСЛЕ
> guard'ового view → action=F вместо W → race с другим free-F агентом →
> permanent stuck.
>
> Используй `--delay disable` ТОЛЬКО для smoke-debug без шума, никогда для
> сравнения throughput'ов или принятия submission-решений.

### Двухфазный пайплайн

1. **Phase 1/2** — **одна** сборка общего `lifelong` (в `bench_build/`). Её длительность логируется с `configure=Xs, build=Ys`. Если сборка упала — скрипт заполняет все ячейки матрицы `note=build_failed` и сразу завершается с кодом `1`.
2. **Phase 2/2** — параллельные симуляции одного и того же бинарника с разными env (`LORR_PLANNER`, `LORR_SCHEDULER`, `LORR_GUIDANCE`, `LORR_EXECUTOR`) по числу ячеек (до `--parallel` одновременно). Каждая пишет `logs/run_<tag>.log` и `logs/out_<tag>.json`.

Прогресс виден в stdout: `[phase 1/2] done in N.Ns (configure=..., build=..., log: logs/build.log)` / `[phase 2/2] simulated K/N (scenario planner/scheduler/guidance, thr=..., wall=...)`. Финальный блок — агрегаты (`sim wall: sum=... median=... min=... max=...`) и `parallelism ≈` коэффициент.

> CMake-флаги сборки `lifelong` описаны в
> [`build_and_docker.md`](build_and_docker.md). CMake-option'ы (`ENABLE_ASSERT`,
> `LORR_CRASH_STACKTRACE`, `LORR_SANITIZE_ADDRESS`, `LORR_DEBUG`) проще
> искать прямо в [`CMakeLists.txt`](../../../CMakeLists.txt). Размер пула
> потоков (`LORR_THREADS`) — теперь runtime env, а не CMake-флаг (дефолт в
> `kDefaults`, см. `--threads` выше).

Код возврата: `0`, если все симуляции прошли; `1`, если есть `build_failed`/`sim_crashed` строки (удобно падать в CI). `bench_build/` на сервере не чистится между прогонами — следующий запуск инкрементально пересобирает только изменившиеся файлы (ccache даёт дополнительный hit на «неизменившиеся с позиции препроцессора»).

### ⚠ Тяжёлые карты (iron): benchmark.py тратит ЧАСЫ на пост-анализ, не на sim

**Симптом (2026-05-29):** прогон `iron` (10000 агентов, 3.4M клеток) на 10k тиков шёл
**>2 часов на ячейку**, при этом **сама sim ~481s и НЕ падает** — время ест
**пост-sim `analyze_run`** ([`scripts/analyze_run.py`](../../../scripts/analyze_run.py)):
однопоточный Python считает per-agent motion-метрики (stuck%, congestion, detour…) на
огромном `out_<tag>.json` (10000 агентов × тики) → 6+ GB RSS, десятки минут на ячейку.

**Усугубляет:** стартер-кит [`src/ActionModel.cpp:779`](../../../src/ActionModel.cpp:779)
**безусловно** (нет флага-гарда) делает `std::cout` по строке на каждого waiting-агента
каждый тик (`"Agent i's state: … reason for waiting: …"`). На iron это **~113 MB
stdout-лог** за прогон (sim-I/O + раздутый `run_<tag>.log`).

**Как НЕ терять часы на iron:**
- **Не гонять iron через benchmark.py на полных тиках** (eval=60k → часы анализа). Чтобы
  проверить «не падает ли планер», хватает короткого прогона: sim быстрая, краш виден сразу.
- **✅ РЕШЕНО (2026-06): motion-метрики считаются в C++** в конце прогона
  (`src/motion_metrics.cpp`, вызов из `driver.cpp`) и пишутся в
  `out.json["metrics"]` (motion/planner/scheduler/executor). benchmark.py читает
  их оттуда, **python-analyze не запускается** (он остался fallback'ом, если
  `metrics` нет). Ускорение ~**108×** (fulfill-B 151.6с→1.4с; iron — часы→секунды).
  Флаг `--no-analyze` тоже есть. Per-tick графики — `scripts/metrics_viewer.html`
  (см. [`metrics_viewer.md`](metrics_viewer.md)).
- Для bench-скорости можно локально заглушить `cout` в `src/ActionModel.cpp:779` (только
  bench; на eval свой ActionModel — на сабмит НЕ влияет).

**Вывод по планеру:** iron у plain `EPIBTX` **не крашится** (в отличие от `PEPIBTX_LNS2`);
медленный именно bench-анализ, а не планирование.

### Примеры

Одна ячейка:

```bash
python3 scripts/benchmark.py \
  --scenarios random-1 \
  --planners EPIBT --schedulers GREEDY --guidances DISABLE \
  --steps 800
```

Все планировщики против `DEFAULT`/`DISABLE` на одном сценарии:

```bash
python3 scripts/benchmark.py \
  --scenarios city \
  --planners DEFAULT PIBT CAUSAL_PIBT PIBT_TF EPIBT EPIBT_LNS EPIBT2 EPIBT2_LNS EPIBT3 EPIBT5 \
  --schedulers DEFAULT --guidances DISABLE \
  --steps 2000 --parallel 2
```

Два сценария × два планировщика × оба scheduler:

```bash
python3 scripts/benchmark.py \
  --scenarios room-150 random-400 \
  --planners EPIBT2_LNS PIBT_TF \
  --schedulers DEFAULT GREEDY --guidances DISABLE \
  --steps 500 --parallel 4
```

Все встроенные сценарии подряд (много строк в CSV; уменьшайте `--parallel`, если не хватает CPU/RAM):

```bash
python3 scripts/benchmark.py \
  --scenario-group all \
  --planners DEFAULT EPIBT EPIBT2 --schedulers DEFAULT --guidances DISABLE \
  --steps 2000 --parallel 2
```

Только random32.domain с 100…800 агентами:

```bash
python3 scripts/benchmark.py \
  --scenario-group random-team \
  --planners DEFAULT EPIBT EPIBT2 EPIBT2_LNS --schedulers DEFAULT --guidances DISABLE \
  --steps 2000 --parallel 2
```

Только simple.domain (3×3), агенты 1…9:

```bash
python3 scripts/benchmark.py \
  --scenario-group simple-team \
  --planners DEFAULT PIBT EPIBT --schedulers DEFAULT --guidances DISABLE \
  --steps 500 --parallel 2
```

Свой JSON:

```bash
python3 scripts/benchmark.py \
  --input path/to/problem.json \
  --planners EPIBT2 --schedulers DEFAULT --guidances DISABLE \
  --steps 2000 --parallel 4
```

В CSV колонка `scenario` будет `custom`.

Быстрая проверка первых ячеек матрицы (`--limit-cells` отрезает список после раскрытия сценариев, сам по себе **не** подменяет источник):

```bash
python3 scripts/benchmark.py \
  --scenarios random-1 --planners DEFAULT EPIBT EPIBT2 --schedulers DEFAULT --guidances DISABLE \
  --limit-cells 2 --parallel 1
```

Пример с `--no-debug` (тихий прогон без `DEBUG_LOG`; по умолчанию логи включены):

```bash
python3 scripts/benchmark.py \
  --scenarios random-1 --planners EPIBT --schedulers DEFAULT --guidances DISABLE \
  --steps 200 --parallel 1 --no-debug
```

## Чек-лист при добавлении нового планировщика / scheduler'а / executor'а

Если ты добавляешь новую реализацию (например `EPIBT38`, новый `XYZ_GREEDY` или
свой executor) — НЕ ЗАБУДЬ пройти ВСЕ точки регистрации. Это сводится к
одному месту, потому что иначе бенч просто не примет имя в `--planners`, и
сабмит не будет понимать что выбрано на сервере.

### Новый планировщик (`EPIBT*`, `MSEPIBTX*`, новое семейство)

1. **Код** — `solution/src/planner/<name>/<name>.{hpp,cpp}`. Если EPIBT-семейство
   — наследуйся от `EPIBT` / `EPIBT_LNS` и т.д. как остальные.
2. **Enum** — `solution/src/environment/info.hpp` добавь в `enum PlannerType` +
   string-mapping в [`info.cpp`](../../src/environment/info.cpp)
   (`planner_type_to_string` и `string_to_planner_type`).
3. **Bridge dispatch** — `solution/src/bridge/shared_env_bridge.cpp`:
   - если EPIBT-семейство → добавь в `planner_is_epibt_family()`,
   - добавь `case PlannerType::<NAME>:` в `plan_paths_epibt_family()`.
4. **Config** — `solution/src/utils/config.hpp`: если есть параметры,
   создай `EpibtNNConfig`, добавь поле в `PlannerConfig`, заполни в
   `kDefaults`. Зарегистрируй env-парсинг в `config.cpp::build_from_env()`.
5. ★ **Бенчмарк** — [`scripts/benchmark.py`](../../../scripts/benchmark.py):
   добавь имя в список `choices=` для `--planners`. **Это самое
   часто-забываемое место** — без него бенч откажет на cell.
6. ★ **Документация** — [`code_layout.md`](code_layout.md) (карта src),
   и если есть полезные результаты sweep — отдельный
   `solution/readme/planners/<family>/<name>.md` с описанием.

### Новый scheduler

1. **Код** — `solution/src/scheduler/greedy/<name>_scheduler.{hpp,cpp}`.
2. **Enum** — `info.hpp` `enum SchedulerType` + mapping.
3. **Config** — `kDefaults.scheduler.<name>` если есть параметры.
4. **Bridge dispatch** — `shared_env_bridge.cpp::schedule_impl()`: добавь
   `is_<name>_greedy` флаг + `run_<name>_schedule()` функция.
5. ★ **Бенчмарк** — `scripts/benchmark.py` choices `--schedulers`.
6. ★ **Документация** — [`scheduler/improve.md`](../scheduler/improve.md)
   секция «Что у нас уже есть» + [`code_layout.md`](code_layout.md).

### Новый executor

1. **Код** — `solution/src/executor/executor_<name>_policy.{hpp,cpp}`.
2. **Enum** — `info.hpp` `enum ExecutorType` + mapping.
3. **Bridge dispatch** — `solution/src/executor/executor_dispatch.cpp`:
   `Executor::initialize/process_new_plan/next_command/mcp` — добавь
   case для нового типа.
4. ★ **Бенчмарк** — `scripts/benchmark.py` choices `--executors`.
5. ★ **Документация** — [`executor/improve.md`](../executor/improve.md) +
   [`code_layout.md`](code_layout.md).

### Общие правила

- ★ **Per-test fallback** — если новая реализация может падать на конкретной
  карте (как PMSEPIBTX_LNS на iron), убедись что `is_test_disabled()` уже
  работает (см. [`utils/config.hpp::TestsConfig`](../../src/utils/config.hpp)).
  Если нет — добавь карту в default `false` в `kDefaults.tests`.
- ★ **Логи sweep'а** — если ты делал sweep параметров (3-run или больше) и
  получил конкретные числа, ОБЯЗАТЕЛЬНО запиши их в комментарий рядом с
  default-значением в `kDefaults`, ИЛИ в соответствующий `*/improve.md`.
  Иначе следующий агент через 2 недели не найдёт sweet spot и сделает
  заново.

---

## PlanViz

Каждая ячейка пишет `logs/out_<tag>.json` — это и есть план-лог для PlanViz. Установка зависимостей, таблица соответствий сценарий → `.map` и полезные флаги — в [planviz.md](./planviz.md). Минимальный пример:

```bash
python3 PlanViz/script/run.py \
  --map example_problems/random64.domain/maps/random-64-64-10.map \
  --plan logs/out_random64-400_00_DEFAULT_DEFAULT_DISABLE_ROLLING.json
```
