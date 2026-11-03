# Формат входа / выхода `lifelong`

Адаптированный перевод
[`Input_Output_Format.md`](../../../Input_Output_Format.md) с дополнениями
про наши env-переменные (`LORR_*`) и как читать `out_*.json` после прогона
`benchmark.py`.

---

## 1. CLI-аргументы `lifelong`

Большинство параметров можно посмотреть через `./build/lifelong --help`.

### 1.1 Обязательные / часто используемые

| Флаг                          | Тип        | Что делает                                         |
|-------------------------------|------------|----------------------------------------------------|
| `--inputFile` / `-i`          | path       | **Обязателен.** Path к input JSON (см. §2).         |
| `--output` / `-o`             | path       | Куда писать output JSON (default `./output.json`). |
| `--simulationTime` / `-s`     | int (ticks)| Сколько тиков симулировать (planning horizon).     |
| `--planCommTimeLimit` / `-t`  | int (ms)   | Минимальный интервал между планингами (default 1000). На сервере фиксируется по карте — см. [`test_system.md`](test_system.md). |
| `--actionMoveTimeLimit` / `-a`| int (ms)   | Длительность одного тика (default 100). На сервере = 100. |
| `--initialPlanTimeLimit` / `-n` | int (ms) | Бюджет первого планинга (default 1000).            |
| `--executorProcessPlanTimeLimit` / `-x` | int (ms) | Бюджет `Executor::process_new_plan()` (default 100). |
| `--preprocessTimeLimit` / `-p`| int (ms)   | Жёсткий лимит на preprocess (default 30 минут на сервере; превышение → exit code 124). |

### 1.2 Output verbosity

| Флаг                          | Тип        | Что делает                                         |
|-------------------------------|------------|----------------------------------------------------|
| `--outputScreen` / `-c`       | int        | `1` = всё; `2` = только summary + actual paths + task events; `3` = только summary. По умолчанию `1`. Для бенчей лучше `2` (меньше JSON). |
| `--prettyPrintJson`           | bool       | Pretty-print output JSON (default `false`).        |
| `--logFile` / `-l`            | path       | Куда писать лог-файл (опционально).                |
| `--logDetailLevel` / `-d`     | int        | Уровень логирования: `1`=всё, `2`=warn+fatal, `3`=fatal only. |

### 1.3 Path output compression

| Флаг                          | Тип        | Что делает                                         |
|-------------------------------|------------|----------------------------------------------------|
| `--outputActionWindow` / `-w` | int (ticks)| Размер сегмента в `actualPaths`/`plannerPaths` (default 1000). |

### 1.4 Python interface (combined / scheduling / execution)

| Флаг                  | Тип   | Что делает                                                           |
|-----------------------|-------|----------------------------------------------------------------------|
| `--plannerPython`     | bool  | Использовать Python `MAPFPlanner` вместо C++ (default `false`).      |
| `--schedulerPython`   | bool  | Использовать Python `TaskScheduler` (default `false`).               |
| `--executorPython`    | bool  | Использовать Python `Executor` (default `false`).                    |

Подробности — в [`Python_Interface.md`](../../../Python_Interface.md).

### 1.5 Validation toggle (Combined-only)

| Флаг                                    | Что делает                                                |
|-----------------------------------------|-----------------------------------------------------------|
| `--disableStagedActionValidation`       | Отключить prefix-validation в `Simulator::process_new_plan`. **Только для Combined-трека.** Без этого флага сервер бракует executor, который переписывает staged. |

### 1.6 Evaluation mode

| Флаг                          | Тип        | Что делает                                         |
|-------------------------------|------------|----------------------------------------------------|
| `--evaluationMode` / `-m`     | bool       | Заэвалить уже готовый output JSON (для тулинга / эваль-скриптов). |
| `--fileStoragePath` / `-f`    | path       | Куда смотреть large file storage. Если не задан, читает env `LORR_LARGE_FILE_STORAGE_PATH`. |

---

## 2. Наши `LORR_*` env-переменные

Это уже **наша** система runtime-конфига — официальная документация о них
не знает. Полный список — в шапке
[`solution/src/utils/config.hpp`](../../src/utils/config.hpp).

| Env                                | Что переопределяет                                  |
|------------------------------------|-----------------------------------------------------|
| `LORR_PLANNER`                     | `kDefaults.planner.type` (DEFAULT/PIBT/EPIBT/EPIBT2/.../MSEPIBTX/PMSEPIBTX_LNS/TFOG_PIBT/...). |
| `LORR_SCHEDULER`                   | `kDefaults.scheduler.type` (DEFAULT/GREEDY/MULTI_GREEDY/.../TOPK_HUNGARIAN_GREEDY/LNS). |
| `LORR_GUIDANCE`                    | `kDefaults.guidance.type` (DISABLE/ENABLE).         |
| `LORR_EXECUTOR`                    | `kDefaults.executor.type` (DEFAULT/ROLLING/CHAIN_PUSH/SMART/...). |
| `LORR_EPIBT_DEPTH`                 | Глубина EPIBT-семейства, default из `kDefaults.planner.epibt.depth`. |
| `LORR_GREEDY_SOURCE_WEIGHT`        | sw для GREEDY scheduler.                            |
| `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT` / `LORR_TOPK_HUNGARIAN_THRESHOLD` / `LORR_TOPK_HUNGARIAN_K` | Параметры TOPK_HUNGARIAN_GREEDY (source_weight / threshold / k). |
| `LORR_EXECUTOR_*`                  | Параметры executor'ов (chain push depth, blocked priority, window override и т.д.). |
| `LORR_THREADS`                     | Размер пула потоков внутри `lifelong` (для PMSEPIBTX_LNS-портфолио, parallel LNS scheduler). |
| `LORR_EXECUTOR_TRACE`              | Путь к NDJSON-trace файлу (см. [`../executor/improve.md`](../executor/improve.md)). По умолчанию OFF. |

Per-tick micro-planner НЕ управляется bare-env'ом из `config.cpp` — его
включает `scripts/benchmark.py --micro-planners DISABLE|ENABLE` (требует
`--combined-mode`); benchmark.py сам прокидывает значение в run-env.

Эти переменные читаются один раз при старте процесса (см.
[`config.cpp::build_from_env()`](../../src/utils/config.cpp)). Если на
сервере env не выставлен — берутся `kDefaults`. Поэтому **источник истины
flagship'а — `kDefaults`**, env только для локальных экспериментов.

---

## 3. Входной JSON

### 3.1 Главный файл

```json
{
    "mapFile":          "maps/random-32-32-20.map",
    "agentFile":        "agents/random_32_32_20_400.agents",
    "taskFile":         "tasks/random_32_32_20_500.tasks",
    "teamSize":         400,
    "numTasksReveal":   1.0,
    "agentSize":        1.0,
    "agentCounter":     10,
    "delayConfig":      { ... }
}
```

| Поле              | Тип     | Что                                                  |
|-------------------|---------|------------------------------------------------------|
| `mapFile`         | string  | Относительный путь к `.map`-файлу (см. §3.4).        |
| `agentFile`       | string  | Относительный путь к файлу start-локаций. Первая строка — `n` (число роботов), затем `n` строк со стартами. |
| `taskFile`        | string  | Относительный путь к файлу задач. Первая строка — `m` (число задач), затем `m` строк, каждая = последовательность errand-локаций (через пробел). |
| `teamSize`        | int     | Количество роботов в симуляции.                      |
| `numTasksReveal`  | float   | Множитель пула. Всегда поддерживается `numTasksReveal × teamSize` раскрытых задач. На каждый завершённый task в пул добавляется новый. |
| `agentSize`       | float   | Размер safety-square агента (default 1.0). Должен быть `> 0`. |
| `agentCounter`    | int     | Сколько тиков занимает FW/CR/CCR (default 10). На карты сервера разный (см. [`test_system.md`](test_system.md)). |
| `delayConfig`     | object  | См. §3.2.                                            |

### 3.2 `delayConfig`

```json
{
    "seed":            42,
    "minDelay":        2,
    "maxDelay":        10,
    "eventModel":      "bernoulli",
    "pDelay":          0.05,
    "durationModel":   "uniform",
    "gaussMeanRatio":  0.5,
    "gaussStdRatio":   0.15
}
```

| Поле               | Тип    | Что                                                                       |
|--------------------|--------|---------------------------------------------------------------------------|
| `seed`             | int    | Детерминированный seed для генератора задержек.                          |
| `minDelay`/`maxDelay` | int | Диапазон длительности задержки (в тиках).                                 |
| `eventModel`       | string | `bernoulli` (per-agent независимо) или `poisson` (rate = `teamSize × pDelay`). |
| `pDelay`           | float  | Вероятность задержки на агента (для `bernoulli`) либо база для Poisson rate. |
| `durationModel`    | string | `uniform` (равномерно в `[minDelay, maxDelay]`) или `gaussian` (центр и σ из ratio-полей). |
| `gaussMeanRatio`   | float  | Относительная позиция среднего внутри `[minDelay, maxDelay]`.            |
| `gaussStdRatio`    | float  | Относительная σ внутри `[minDelay, maxDelay]`.                            |

⚠️ **Важно.** Численные параметры `delayConfig` НЕ доступны runtime через
`SharedEnvironment` — только названия моделей (`delay_event_distribution`,
`delay_time_distribution`). См.
[`shared_environment.md`](shared_environment.md) §3.

Для smoke-тестов без шумов задержек используй
`scripts/benchmark.py --delay disable` — он материализует копию входа с
`pDelay=0` (см. [`../tooling/benchmark_scripts.md`](../tooling/benchmark_scripts.md)).

### 3.3 Линеаризация координат

`(row, col)` ↔ `loc = row × cols + col`. row растёт **вниз** от 0
(сверху), col — **вправо** от 0 (слева).

Графика — в `image/coordination_system.pdf`.

### 3.4 Формат `.map`

Стандартный octile-формат. Шапка:

```
type octile
height H
width W
map
```

Затем `H` строк по `W` символов:

| Символ | Что                                                              |
|--------|------------------------------------------------------------------|
| `@`    | Препятствие (стена).                                             |
| `T`    | Препятствие (визуально «дерево» на game-картах). Эквивалент `@`. |
| `.`    | Свободная клетка.                                                |
| `E`    | Emitter (delivery-цель). **Проходим**, но смысловая роль — finish. |
| `S`    | Service (pickup-цель). **Проходим**.                              |

---

## 4. Выходной JSON

### 4.1 Структура верхнего уровня

| Поле                 | Тип    | Что                                                                         |
|----------------------|--------|-----------------------------------------------------------------------------|
| `actionModel`        | string | Всегда `"MAPF_T"` (MAPF with Turnings: F/CR/CCR/W).                           |
| `teamSize`           | int    | Количество роботов.                                                          |
| `agentMaxCounter`    | int    | `agentCounter` использованный в этом прогоне.                                |
| `outputSegmentSize`  | int    | Длина окна сжатия путей (= `--outputActionWindow`).                          |
| `start`              | list   | Стартовые локации, длина `n`.                                                |
| `numTaskFinished`    | int    | **Главная метрика throughput** — сколько задач завершено за `simulationTime` тиков. |
| `sumOfCost`          | int    | Сумма затрат (см. оригинал).                                                 |
| `makespan`           | int    | Длина симуляции в тиках.                                                     |
| `actualPaths`        | list   | `n` строк (см. §4.2). Только при `outputScreen <= 2`.                         |
| `plannerPaths`       | list   | `n` строк планнерских путей. Только при `outputScreen <= 1`.                  |
| `plannerTimes`       | list   | Время каждого планинг-вызова в секундах.                                     |
| `errors`             | list   | Action errors `[task_id, robot1, robot2, t, "msg"]`. `robot2 = -1` если один. |
| `actualSchedule`     | list   | `n` строк, каждая — история назначений первой задачи: `"t1:task1,t2:task2,..."`. |
| `plannerSchedule`    | list   | Аналогично, но что предложил наш scheduler (валидное+невалидное).             |
| `events`             | list   | События задач `[t, agent, task, sequence_id]`.                                |
| `scheduleErrors`     | list   | Schedule errors (формат как `errors`).                                        |
| `tasks`              | list   | `[task_id, release_t, [loc1, loc2, ...]]`.                                    |
| `numPlannerErrors`   | int    | Количество action-error'ов.                                                  |
| `numScheduleErrors`  | int    | Количество schedule-error'ов.                                                |
| `numEntryTimeouts`   | int    | Количество таймаутов `Entry::compute()`.                                     |
| `delayIntervals`     | list   | Per-agent список интервалов задержки `[[start_t, end_t], ...]`. Только при `outputScreen <= 2`. |

### 4.2 Формат сжатого пути

Один сегмент:

```
[(t, row, col, ori, counter):(A1 d1, A2 d2, ...)]
```

- `t` — стартовый timestep сегмента;
- `(row, col, ori, counter)` — снапшот состояния на начало сегмента;
- каждая пара `(A d)` означает действие `A` повторено `d` тиков подряд.

Пример: `FW10` — `FW` подряд 10 тиков (то есть полный одиночный FW при
`agentCounter=10`).

Пути просто конкатенируются в одну строку при склейке сегментов.

### 4.3 Формат `delayIntervals`

```
[[], [[12,15],[40,42]], [[7,9]]]
```

Робот 0 — без задержек. Робот 1 — задерживался на тиках 12-15 и 40-42. Робот
2 — на тиках 7-9.

---

## 5. Что мы делаем с `out_*.json`

### 5.1 Бенчмарк

`scripts/benchmark.py` пишет `logs/out_<scenario>_<NN>_<PLANNER>_<SCHEDULER>_<GUIDANCE>_<EXECUTOR>.json`
для каждой ячейки. Из них извлекается `numTaskFinished` для CSV. См.
[`../tooling/benchmark_scripts.md`](../tooling/benchmark_scripts.md).

### 5.2 PlanViz

[`PlanViz/script/run.py --map ... --plan logs/out_*.json`](../../../PlanViz/script/run.py) —
визуализирует `actualPaths` + `actualSchedule`. См.
[`../tooling/planviz.md`](../tooling/planviz.md).

### 5.3 Motion-метрики

Скрипты в `scripts/` (`analyze_run.py`, `analyze_executor_traces.py`,
`metric_relevance.py`, `per_tick_action_mix.py`) парсят `actualPaths` и
считают 15 planner-agnostic метрик качества движения. См.
[`../executor/motion_metrics.md`](../executor/motion_metrics.md).

### 5.4 Отладка

Что смотреть в `out_*.json` для отладки планировщика:

- **`numPlannerErrors > 0` или `numScheduleErrors > 0`** — что-то сгенерило
  невалид. Прочитай `errors` / `scheduleErrors` — там описание.
- **`plannerTimes`** — где планнер тормозит (выбросы относительно `time_limit`).
- **`actualPaths` vs `plannerPaths`** — где executor отверг плановое
  действие (лишний `W` в actual).
- **`numEntryTimeouts > 0`** — `compute()` стабильно не укладывается в
  `time_limit`. Срочно профилировать.

---

## 6. Связанные документы

- [`api_overview.md`](api_overview.md) — как симулятор вызывает Scheduler /
  Planner / Executor.
- [`shared_environment.md`](shared_environment.md) — что доступно через `env`.
- [`test_system.md`](test_system.md) — параметры серверных карт.
- [`ticks_and_collisions.md`](ticks_and_collisions.md) — низкоуровневая
  семантика тика.
- [`timing_and_tracks.md`](timing_and_tracks.md) — таймбюджеты и три трека.
