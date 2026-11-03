# epibtx_replay — оффлайн-стенд скоринга семейства EPIBTX

Стенд для итеративного улучшения планировщиков **EPIBTX / EPIBTX_LNS /
PEPIBTX_LNS2**: один прогон симуляции дампит вход планера на сэмплированных
тиках в `.json`, а отдельный бинарь `epibtx_replay` пересобирает ровно то же
состояние и гоняет планер, печатая `get_score()` и сверяя его с эталоном.

Так можно менять код EPIBTX (resource-model, backtracking, smart_dist, multi-pass)
и видеть дельту score на фиксированном наборе реальных тиков — без полного
прогона симуляции.

## Быстрый старт (полный цикл одной командой)

```bash
python3 scripts/epibtx_snapshot_bench.py                    # все группы: simple tunnel maze-A/B+room-A/B+rand-A/B/C/D
python3 scripts/epibtx_snapshot_bench.py --scenario maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D   # только maze-A/B+room-A/B+rand-A/B/C/D
python3 scripts/epibtx_snapshot_bench.py --regen            # перегенерировать снимки заново
python3 scripts/epibtx_snapshot_bench.py --planner EPIBTX_LNS --budget-ms 50
# Сравнение планеров/таймингов одной командой (EPIBTX vs EPIBTX_LNS@каждый бюджет):
python3 scripts/epibtx_snapshot_bench.py --lns-budgets 10 50 200 --parallel 16
# Throughput-коррелирующие метрики (доп-колонки в per-snapshot CSV, см. ниже):
python3 scripts/epibtx_snapshot_bench.py --scenario tunnel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --metrics --parallel 16
```

Параллелизм — два независимых уровня:
- **`--parallel N`** — сколько **тиков** решать одновременно. Внутри одного
  процесса `epibtx_replay --dir` HM строится один раз, дальше N тиков идут в
  thread-pool (тики независимы, общие graph/HM read-only). Это основной рычаг
  ускорения.
- **`--threads N`** — worker-потоки **внутри планера** на один тик (использует
  только `PEPIBTX_LNS2`; `EPIBTX`/`EPIBTX_LNS` однопоточны).

Итоговая нагрузка = `parallel × threads` — держи ≤ числа ядер (replay предупредит
про oversubscription, который исказил бы wall-clock-бюджет LNS). Для крупного
`fulfill` снижай `--parallel` (на тик нужна память под Robots).

Прочее: `--lns-budgets N…` — режим сравнения (EPIBTX + EPIBTX_LNS@каждый бюджет по
одним снимкам → `compare.txt`); `--gen-only` — только сгенерировать снимки.

### На сервере (как `run_remote.sh`, но для этого стенда)

```bash
./scripts/run_remote_snapshot_bench.sh --lns-budgets 10 50 200 --parallel 16
```

`scripts/run_remote_snapshot_bench.sh` — rsync кода → сборка в изолированный
`snap_build` → запуск `epibtx_snapshot_bench.py` → pull логов. По умолчанию
ОТКАЗЫВАЕТСЯ стартовать, если на сервере идёт любой прогон (включая чужой
`benchmark.py`) — не нагружает CPU поверх работающего. Снимки (`agents_snapshots/`)
не пушатся (сервер генерит свои); pull жмёт логи и не тянет тяжёлые трассы.

Группы (`--scenario`; default — `simple tunnel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D`, `fulfill` opt-in):

| группа | сценарии | карта | агентов |
|--------|----------|-------|---------|
| `simple`  | simple_1 … simple_8 | 3×3 | 1…8 |
| `tunnel`   | tunnel_2,4,8,10,12,14,16,18,20,22,24,26,28 | 5×8 | 2…28 |
| `maze-A/B+room-A/B+rand-A/B/C/D`   | maze-A, room-A, rand-A | 32×32 / 64×64 | 50 / 200 / 1500 |
| `fulfill` | fulfill-A, fulfill-B | warehouse 140×500 | 10000 / 5000 |

Скрипт компилирует `lifelong`+`epibtx_replay`, для каждого сценария гоняет
симуляцию в **STEP**-режиме на `-s 10000` тиков с дампом снимка **каждые ~100
тиков** (→ ~100 снимков/сценарий в `agents_snapshots/<group>/<scenario>/`), затем
реплеит сценарий **одним процессом** и печатает таблицу **по каждому тесту**.
Подробные логи (per-snapshot CSV со score и `solve_ms`, summary) — в
`logs/epibtx_replay_<timestamp>/`.

Снимки компактны: на сценарий пишется **один** `env.json` (map / GG / config —
статика; для warehouse GG ~3 МБ) + по `snap_t<tick>.json` (только `robots[]` +
`ref_score`), всё gzip. Так map+GG не дублируются ×100, а replay строит Graph+HM
**один раз на сценарий** (sync union целей всех тиков) — иначе HM пересобиралась
бы на каждый тик. `simple+tunnel+maze-A/B+room-A/B+rand-A/B/C/D` ≈ 12 МБ, `fulfill` крупнее (много агентов).

`get_score()` EPIBTX — это `Σ_r (smart_dist(r,0) − smart_dist(r, desired_r))·robot_power[r]`:
насколько суммарно агенты продвинулись к целям относительно «стоять на месте».
Больше — лучше.

## 1. Дамп снимков (ручной, если не через скрипт)

Хук в путях, где реально вызывается EPIBTX **внутри executor'а**
(`async_step_planner` для `mode=STEP` — флагман, и `run_micro_solver` для
`SYNC_STEP`/`TICK`; плюс `planner_dispatch` для P/S-треков). Env-gated, по
умолчанию **выключен → flagship байт-в-байт**.

```bash
LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=STEP \
  LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_EPIBTX_STUCK_LAMBDA=0 LORR_EPIBTX_OP_INHERIT=0 \
  LORR_EPIBTX_SNAPSHOT_DUMP=1 \
  LORR_EPIBTX_SNAPSHOT_DIR=agents_snapshots/dense \
  LORR_EPIBTX_SNAPSHOT_EVERY=100 LORR_EPIBTX_SNAPSHOT_MAX=120 \
  ./build/lifelong -i example_problems/maze.domain/maze-A.json -o /tmp/out.json -s 10000
```

Env-флаги дампа:

| Флаг | Смысл | Default |
|------|-------|---------|
| `LORR_EPIBTX_SNAPSHOT_DUMP` | включить дамп | off |
| `LORR_EPIBTX_SNAPSHOT_DIR` | каталог вывода | `agents_snapshots` |
| `LORR_EPIBTX_SNAPSHOT_EVERY` | один снимок на каждые N тиков (bucket) | 50 |
| `LORR_EPIBTX_SNAPSHOT_TICKS` | явный список тиков `a,b,c` (перекрывает EVERY) | — |
| `LORR_EPIBTX_SNAPSHOT_MAX` | максимум файлов за процесс | 50 |

**Bucket-семантика** EVERY: один снимок на каждое `EVERY`-тиковое окно (первый
solve, попавший в окно). В STEP-режиме солвер зовётся на step-boundary (не каждый
тик), поэтому `EVERY` означает «окно», а не точное `tick%EVERY==0` — это даёт
ровно `steps/EVERY` снимков (≈100 при `-s 10000`, `EVERY=100`).

Что пишется в каталог сценария:
- **`env.json`** (один раз, статика): `map` (rows/cols/grid), `map_type`,
  сериализованный GraphGuidance, `guidance_enabled`, захваченные `LORR_*` env
  (для точного конфига), `planner_type`, `num_agents`.
- **`snap_t<tick>.json`** (на каждый снимок): `tick`, `budget_ms`, `ref_score`,
  и `robots[]` — все поля каждого робота (cell/dir/target/targets/priority/
  move_phase/primitive/in_delay).

## 2. Replay

Основной режим — **batch по каталогу сценария**: один процесс грузит `env.json`,
строит Graph+HM ОДИН раз (sync union целей всех тиков), затем прогоняет все
`snap_t*.json`, печатая строку `REPLAY` на тик (init-лог тоже в stdout — `grep`):

```bash
./build/epibtx_replay --dir agents_snapshots/dense/rand-A --planner EPIBTX --quiet | grep '^REPLAY'
# REPLAY  tick  agents  map_type  ref_planner  replay_planner  ref_score  replay_score  rel_diff_pct  solve_ms
./build/epibtx_replay --dir agents_snapshots/dense/rand-A --planner EPIBTX_LNS    --budget-ms 50
./build/epibtx_replay --dir agents_snapshots/dense/rand-A --planner PEPIBTX_LNS2 --budget-ms 50 --threads 8
```

Один тик (для отладки; `env.json` берётся из того же каталога) — подробный вывод:

```bash
./build/epibtx_replay agents_snapshots/dense/rand-A/snap_t100.json
```

Флаги: `--dir <каталог>` ИЛИ `<snap_t.json>`, `--planner EPIBTX|EPIBTX_LNS|PEPIBTX_LNS2`,
`--budget-ms N` (для LNS/MT; для EPIBTX score от бюджета не зависит), `--threads N`,
`--quiet`.

EPIBTX детерминирован → `replay_score == ref_score` бит-в-бит (verdict
`OK (exact match)`). LNS/MT — рефайнят score до дедлайна (MT ещё и
недетерминирован), поэтому совпадение с EPIBTX-эталоном не ожидается; их
сравнивают **между собой** на одних снимках с равным бюджетом.

## 3. Что воспроизводится точно, а что — нет

Пайплайн тестирования **простой, на чистой HM**. Эти кросс-тиковые/динамические
слои в replay **принудительно выключены** (их нельзя восстановить из одного тика):

- **DHM** (`dijkstra_lambda`, congestion-Дейкстра поверх movement-heatmap),
- **stuck** (`stuck_lambda`, movement-heatmap),
- **op-inheritance** (`op_inherit`, план прошлого boundary).

Поэтому снимки дампятся с этими тремя в `0`/off → `ref_score` тоже чисто по HM,
и replay совпадает бит-в-бит. Если снимок снят с активными слоями (flagship),
replay честно пометит, что точное совпадение не требуется.

Воспроизводится точно (детерминированы из одного тика): модель резервирования
рёбер EPIBTX, backtracking/multi-conflict, базовый `smart_dist` (HM), **concave
`dist_compress`** (на RANDOM), **multi-pass** (`solve_passes`, score-gated),
`robot_power_exponent`. Проверено: `abs_diff=0` на MAZE и RANDOM.

> ⚠️ Реальный flagship (`kDefaults`) НЕ «чистый HM»: `dijkstra_lambda=6.0`,
> `stuck_lambda=3.0` (оба активны на не-RANDOM тоже), `op_inherit=true`,
> `solve_passes=4`, `mode=STEP` (async-воркер), `guidance=ENABLE`. Комментарии
> в `epibtx.cpp` про «default OFF → flagship» описывают дефолты класса EPIBTX,
> а не submission-конфиг — источник истины по flagship-значениям —
> `solution/src/utils/config.hpp::kDefaults`.

## Throughput-коррелирующие метрики (`--metrics`)

`get_score()` — одношаговый и ГЕЙМАБЕЛЬНЫЙ прокси (consider-gate задрал его в +1.8M на
fulfill-A, а throughput рухнул −93%; iter1). Чтобы найти метрику, монотонно
коррелирующую с реальным `numTaskFinished`, `epibtx_replay` умеет печатать БАТАРЕЮ
метрик доп-колонками (см. `loop_ideas/epibtx_snap/iter2/METRIC_SPEC.md`).

Включение: env `LORR_EPIBTX_REPLAY_METRICS=1` (или `epibtx_snapshot_bench.py --metrics`).
**Default OFF → REPLAY-строка байт-в-байт прежняя** (10 полей, `parse_replay` не ломается).
При ON после `solve_ms` дописываются (TAB-разделённые, фиксированный порядок):

| колонка | смысл |
|---|---|
| `old_score` | = `replay_score` (anchor — прокси, который надо побить) |
| `motion_ratio_free` | доля FREE-агентов с `op[0]==FORWARD` (iter1: 0.80↔высокий throughput, 0.087↔коллапс) |
| `free_cnt` | \|FREE & reachable\| (вес для down-weight тиков с малым FREE) |
| `forward_commit_ratio` | доля шагов горизонта = HM-сокращающий FORWARD ∈[0,1] |
| `path_progress_forward` | Σ HM-reduction по FORWARD-шагам, clamp≥0 (sacrificial→0, не negative) |
| `path_progress_forward_mean` | то же / число активных |
| `goal_arrival_count` | # агентов, чей op-путь попадает в target-клетку за горизонт |
| `goal_arrival_credit` | Σ (depth − arrive_step) (раньше прибыл — больше) |
| `unproductive_wait_share` | доля FREE-reachable, выбравших WAIT при наличии FORWARD-альтернативы (NEG corr) |
| `proximity_weighted_progress` | signed one-step прогресс × вес близости `1/(1+hm/10)` |
| `spin_share` | доля FREE-reachable, вращающихся на месте без прогресса |

Все метрики считаются ОДНИМ `O(N·depth)` проходом в `compute_replay_metrics`
(tools/epibtx_replay.cpp), читая публичные getter'ы солвера + read-only глобалы
(`get_hm`/`get_operations`/`get_operations_map`/`get_graph`); каждый `hm.get` защищён
от `kInvalidDist`. Колонки пишутся в per-snapshot CSV (`replay_*.csv`).

### Anti-gaming: `LORR_EPIBTX_SCORE_GATE`

`LORR_EPIBTX_SCORE_GATE=1` (или `_WAREHOUSE=1`) восстанавливает consider-gate в базовом
`build_impl` (free-leaf accept; default OFF → байт-в-байт). Это **gameable-конфиг**:
задирает `old_score`, но рушит throughput (запрещает sacrificial backward-ходы). Метрика
считается прошедшей anti-gaming, если ранжирует gate-ON НИЖЕ base.

### Корреляция с throughput

`scripts/epibtx_metric_correlation.py` (stdlib-only):
```bash
# 1) усреднить per-snapshot CSV каждого конфига по тикам → stand_metrics.csv:
python3 scripts/epibtx_metric_correlation.py aggregate \
    logs/epibtx_replay_<ts>/replay_tunnel_tunnel_10_EPIBTX.csv --config base --scenario tunnel_10
# 2) Spearman+Pearson каждой метрики vs реальный throughput (config,scenario,throughput):
python3 scripts/epibtx_metric_correlation.py correlate \
    --stand stand_metrics.csv --throughput throughput.csv --base-config base --bad-config gate
```
Решающее число — средний PER-SCENARIO Spearman (ранжирование конфигов на фиксированной
карте); pooled через разные agent-count'ы доминируется масштабом. `throughput.csv` —
`numTaskFinished` из реального сима (`run_remote.sh`, 10000 тиков).

## Файлы

- `scripts/epibtx_snapshot_bench.py` — полный цикл (compile + generate + replay + таблица + логи).
- `scripts/epibtx_metric_correlation.py` — корреляция стенд-метрик с throughput (aggregate + correlate).
- `scripts/run_remote_snapshot_bench.sh` — тот же цикл на сервере (rsync → snap_build → run → pull).
- `tools/epibtx_replay.cpp` — бинарь replay (CMake target `epibtx_replay`).
- `solution/src/planner/epibtx_snapshot/epibtx_snapshot.{hpp,cpp}` — дамп/загрузка/
  реконструкция глобалов (общий код дампа и replay).
- хуки дампа: `planner_dispatch.cpp`, `executor/executor_dispatch.cpp`
  (`run_micro_solver`), `executor/async_step_planner.cpp`.
