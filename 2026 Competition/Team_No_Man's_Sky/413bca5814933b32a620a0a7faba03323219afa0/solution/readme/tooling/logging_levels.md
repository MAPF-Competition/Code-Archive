# Логирование и трассировка — карта env-флагов

> Сессия 2026-05-15. Полный реестр LORR_* env-переменных, которые
> включают логирование/трассировку компонентов. Активируются на лету
> через `--env-sweep LORR_FOO=1` в `run_remote.sh`.

---

## 0. Compile-time логирование: `LOG(CAT, LVL, ...)` (основное)

Для обычного логирования по подсистемам — макрос `LOG` из
[`solution/src/utils/log.hpp`](../../src/utils/log.hpp). Гейтится **на этапе
компиляции** (не env): выключенные записи не попадают в бинарник вообще.

```cpp
LOG(SCHED, DEBUG, "assign r=", r, " -> t=", t);          // stderr: [SCHED/DEBUG] assign r=7 -> t=42
LOG(EXEC,  WARN,  "fallback at tick ", tick);            // stderr: [EXEC/WARN] fallback at tick 250
LOG(PLAN,  TRACE, "seed row ", agent, ": ", seed_vec);   // stderr: [PLAN/TRACE] seed row 3: [0, 3, 1]
```

Формат: `[CATEGORY/LEVEL] ` + аргументы подряд (разделители только из строковых литералов —
авто-пробелов нет) + `\n`. `std::vector` печатается как `[a, b, c]`, если у элемента есть
`operator<<`; для `vector<ActionType>`/enum его нет — выводите через `action_to_char`.

- **Категории:** `SCHED` `PLAN` `EXEC` `BRIDGE` `ENV` `GENERAL`.
- **Уровни:** `OFF(0) < ERROR < WARN < INFO < DEBUG < TRACE(5)`.
- **Порог** задаётся при сборке; запись компилируется только если её уровень ≤ порога
  категории, иначе разворачивается в `((void)0)` (аргументы не вычисляются — zero overhead).
  - `-DLORR_LOG_LEVEL=<0..5>` — общий порог всех категорий;
  - `-DLORR_LOG_{SCHED,PLAN,EXEC,BRIDGE,ENV,GENERAL}=<0..5>` — порог одной категории;
  - не задано → берётся из `LORR_DEBUG`: обычный `cmake` (ON) = `DEBUG` по всем категориям;
    `compile.sh`/submission (`OFF`) = всё выключено и не компилируется.
- `DEBUG_LOG(...)` (`utils/debug_log.hpp`) — это `LOG(GENERAL, DEBUG, ...)`.
- `benchmark.py` наследует dev-дефолт (логи идут в `logs/run_*.log`); `--no-debug` выключает;
  гранулярно — `cmake -DLORR_LOG_PLAN=5` на ячейку.

Env-флаги в разделах ниже (`LORR_*_TRACE` / `LORR_*_STATS`) — отдельная **runtime**-трассировка
для тяжёлой диагностики (NDJSON/метрики); к compile-time `LOG` отношения не имеют, остаётся как есть.

---

## TL;DR — что использовать когда

| Сценарий | Что включить |
|---|---|
| Сколько работал planner/scheduler/executor (per-tick) | **ничего — в `benchmark_results.csv` есть колонки `avg planner time (ms)`, `avg scheduler time (ms)`, `avg executor time (ms)`** |
| Per-tick распределение действий / mid-primitive / rejF | `LORR_MICRO_TRACE_AGGR=1` (sync STEP/TICK) или `LORR_STEP_TRACE=stepname` (async STEP) |
| Per-agent state-vs-predicted diff на boundary | `LORR_STEP_TRACE=name LORR_STEP_TRACE_AGENTS=1` (TOP 64 mismatched) |
| Внутренние счётчики EPIBTX/MSEPIBTX (build accept rate, F/R/W histogram) | `LORR_STRAPLE_PLAN_STATS=1` (one-line summary per planner round) |
| **Per-tick** серии EPIBTX (рекурсия число+глубина / LNS-свипы / planned F-W / solve_ms по boundary) | по дефолту (под `-DLORR_STATS`; submission/compile.sh OFF) → `out.json["metrics"]["planner"]["series"]` |
| Графики любых метрик «в движении» (motion/planner/scheduler/executor/predict по тикам) | `scripts/metrics_viewer.html` — загрузить `out_*.json` (см. [`metrics_viewer.md`](metrics_viewer.md)) |
| Подробный лог решений operations selection | `LORR_STRAPLE_OP_SELECT_STATS=1` |
| Полный per-tick verbose trace executor'а | `LORR_EXECUTOR_TRACE=path` (BIG output) |
| Per-agent debug staged actions | `LORR_EXECUTOR_DEBUG_STAGED=1` |

---

## 1. Что уже есть в стандартном CSV (бесплатно)

`logs/benchmark_results.csv` после любого `run_remote.sh` содержит:

| колонка | смысл |
|---|---|
| `avg step time (ms)` | wall-time одного simulator tick'а |
| `avg scheduler time (ms)` | средний tick scheduler.compute() |
| `avg planner time (ms)` | средний tick planner.compute() |
| `avg executor time (ms)` | средний tick executor.next_command() |
| `planner errors` | сколько раз planner вернул invalid action |
| `pos miss %` | % агентов, чьи pos != expected |
| `node miss %` | то же для node |
| `finished tasks`, `throughput`, `F/R/C/w/T` | task / per-action counters |
| `tst_p90`, `path_subopt_p90`, `stuck_agent_pct_500t`, ... | derived motion metrics |

**Это первое что смотрят** — не нужно никакого верboard'а.

---

## 2. Per-tick трассировка (NDJSON) — для глубокого debugging

### 2.1 `LORR_MICRO_TRACE_AGGR=1` — sync STEP/TICK

[`solution/src/executor/executor_dispatch.cpp::next_command_micro_planner`](../../src/executor/executor_dispatch.cpp).

Пишет `logs/micro_trace.PID.ndjson`. Per-tick aggregate:

```json
{
  "tick": 250,
  "n": 1500,
  "free": 1348, "midF": 124, "midR": 14, "midC": 14, "inDelay": 0,
  "F_to_W_overwrite": 47, "W_to_F_overwrite": 12,
  "will_F": 920, "will_F_rejected": 23,
  "horizon_dist": {...}, "solver_ms": 14
}
```

Использовать для: **анализа mid-primitive %, rejF, overwrite паттернов** — это то, что мы анализировали для TICK vs STEP в planner_modes.md §10.2.

### 2.2 `LORR_STEP_TRACE=stepname` — async STEP

[`solution/src/executor/executor_dispatch.cpp::next_command_step_planner`](../../src/executor/executor_dispatch.cpp).

Пишет `logs/{stepname}.PID.ndjson`. Per-boundary aggregate:

```json
{
  "ev": "boundary",
  "tick": 5, "boundary_idx": 1, "action_cost": 5, "n": 1500,
  "got_async": 1, "used_cold_sync": 0,
  "async_solve_wall_ms": 14, "sync_consume_ms": 2,
  "predict_states_ms": 3, "fill_robots_ms": 1,
  "after_guard_total_ms": 5,
  "horizon_n": 1500,
  "pred_loc_mismatch": 136, "pred_ori_mismatch": 89,
  "pred_in_delay": 0, "pred_in_mid_primitive": 124,
  "will_F": 920, "will_be_rejected": 23
}
```

Используется для: **predict mismatch анализа**, async pipeline performance,
sync_hm/fill_robots timings.

### 2.3 `LORR_STEP_TRACE_AGENTS=1` (модификатор для §2.2)

Добавляет per-agent события для top-64 агентов с mismatch:
```json
{"ev": "agent", "tick": 5, "a": 247,
 "actual_loc": 3930, "actual_ori": 2, "actual_cnt": 0, "actual_cur": -1,
 "actual_in_delay": 0,
 "pred_loc": 3931, "pred_ori": 2,
 "loc_mismatch": 1, "ori_mismatch": 0}
```

⚠ объём: ~64 строки на boundary × N boundaries. На rand-A 10k тиков ac=5 →
~128k строк. **Не оставлять включённым в проде.**

---

## 3. Per-planner stats — короткие summary

### 3.1 `LORR_STRAPLE_PLAN_STATS=1` (one-line)

[`solution/src/planner/epibt/plan_stats.{hpp,cpp}`](../../src/planner/epibt/plan_stats.hpp).

Активно для **MSEPIBTX-family** (MSEPIBTX, MSEPIBTX_TICK,
MSEPIBTX_LNS, MSEPIBTX_TICK_LNS, PMSEPIBTX_LNS, PMSEPIBTX_TICK_LNS).

Пишет 1 строку в stderr на planner round:
```
[plan_stats MSEPIBTX_TICK tick=250]
  builds=1500 accepts=1280 (85.3%) ops_avg=18.7
  walk_dist_avg=14.3 stuck=37 (2.5%)
  per_cell {F:9234 R:2811 C:1903 W:5832}
```

Для EPIBTX (наш submission planner) **не активно** — `PlanStats` в EPIBTX
не подключён. Если нужно — портировать из MSEPIBTX (5-10 строк кода).

### 3.2 `LORR_STRAPLE_OP_SELECT_STATS=1`

[`solution/src/planner/epibtx/epibtx.cpp::log_opsel_stats_if_enabled`](../../src/planner/epibtx/epibtx.cpp).

Активно для **EPIBTX-family** (включая наш submission planner).

Один stderr на solve():
```
[opsel run] considered=24536 accepted=22841 (93.1%) multi_conflict_skip=312
[opsel cum] considered=2453600 accepted=2284100 (93.1%) multi_conflict_skip=31200
```

Метрики:
- `considered` — сколько раз build_impl рассматривал operation.
- `accepted` — сколько раз без конфликта.
- `multi_conflict_skip` — сколько раз пропустили из-за многократного занятия cell другим агентом.

Полезно для: **оценки квalitета poolа operations**, насколько часто
solver проваливается.

### 3.3 `LORR_MICRO_SOLVER_STATS=1`

Аналог OP_SELECT_STATS, но для run_micro_solver — суммирует по типам
решателей.

### 3.4 `LORR_TD_STATS=1` — TICK_DIJKSTRA

Per-planner-round summary для TICK_DIJKSTRA. Не активно для EPIBTX.

### 3.5 `LORR_OPPOOL_STATS=1`

Logging для operations pool generation (init phase). Один раз в preprocessing.

---

## 4. Specific component traces

### 4.1 `LORR_EXECUTOR_TRACE=path` (BIG output)

[`solution/src/executor/executor_trace.{hpp,cpp}`](../../src/executor/executor_trace.cpp)
(env читается в `executor_trace::enabled()`, подключается из
[`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp)).

Полный verbose trace executor'а: каждый tick — что планер сказал, что
backend выбрал, какие конфликты разрешены. **Используй только для
конкретного debug-кейса** (1-2 ticks). На 10k тиков размер логов >> 1GB.

### 4.2 `LORR_EXECUTOR_DEBUG_STAGED=1`, `LORR_EXECUTOR_DEBUG_AGENTS=...`

Per-agent debug — на конкретных агентах. Selective verbose, меньше шум
чем `LORR_EXECUTOR_TRACE`.

### 4.3 `LORR_VERBOSE_TRACE=path` + `LORR_VERBOSE_TRACE_AGENT_CAP=N`

Verbose trace в `priority_tpg_executor::process_new_plan` —
planner-input snapshot, plan returned, staged_actions before/after.

### 4.4 `LORR_PREDICT_QUALITY=1` + `LORR_PREDICT_NDJSON=path`

[`solution/src/executor/predict_quality_sink.{hpp,cpp}`](../../src/executor/predict_quality_sink.hpp).

Логирует quality of predicted resolution → actual outcome. Для
diagnostic'а executor предиктов в PRIORITY_TPG.

---

## 5. Crash / state diagnostics

### 5.1 `LORR_CRASH_STACKTRACE` (compile-time, не env)

Не runtime env-флаг, а CMake-опция `option(LORR_CRASH_STACKTRACE ... ON)`
в [`CMakeLists.txt`](../../../CMakeLists.txt) (default **ON**). При сборке
с ней линкуется `signal_backtrace.cpp` и при ASSERT/abort печатается stack
trace через backtrace_symbols(). Отключается на этапе конфигурации
(`-DLORR_CRASH_STACKTRACE=OFF`), а не `--env-sweep`.

### 5.2 `LORR_STRAPLE_DEBUG_STATE=1`

[`solution/src/bridge/shared_env_bridge.cpp::straple_debug_state`](../../src/bridge/shared_env_bridge.cpp).

При desync между `env->curr_states` и `env->system_states` — печатает
полное состояние агентов (loc, ori, move_phase, counter, delay) для
обоих snapshot'ов. **Только для debug LoRR pipeline edge cases.**

### 5.3 `LORR_STRAPLE_STATE_CLAMP_LOG=1`

Логирует caseы, когда `clamp_agent_on_grid` хотя бы раз сработал
(невалидная позиция → корректировка).

---

## 6. Guidance / GG debug

### 6.1 `LORR_DUMP_GG=path`

[`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp).

Пишет `<path>.txt` с матрицей GG cell-by-cell. Используется
`scripts/visualize_gg.py` для рендера SVG/PNG/HTML editor.

### 6.2 `LORR_LOAD_GG=path`

Загружает GG из готового файла (override генератора). Для experiments
с custom GG layouts.

---

## 7. Скрипты-обёртки на наших трассах

| Что считать | Скрипт |
|---|---|
| Cross-map summary из executor-трасс (`LORR_EXECUTOR_TRACE` `*.ndjson`) | `scripts/analyze_executor_traces.py` (читает `/tmp/trace_batch/*.ndjson`) |
| Per-scenario aggregate из micro_trace | ⚠ готового скрипта нет (`analyze_micro_trace.py` отсутствует) — парсить `jq`/самому |
| Per-boundary stats из step_trace | ⚠ готового скрипта нет (`analyze_step_trace.py` отсутствует) — парсить `jq`/самому |
| Heatmaps из logs/out/out_*.json | `scripts/render_heatmaps_abs.py` |
| GG visualize | `scripts/visualize_gg.py` |
| Inspect heatmap (hot cells, mismatch с GG) | `scripts/inspect_heatmap.py` |

---

## 8. Best practice для submission-prep bench

Команда без env флагов (для submission timing analysis):
```bash
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B \
    --steps 10000 --parallel 2 --threads 30 --delay disable
```

`logs/benchmark_results.csv` уже содержит:
- `finished tasks`, `throughput` (главные метрики)
- `avg planner time (ms)`, `avg scheduler time (ms)`, `avg executor time (ms)`
- `planner errors`, `pos miss %`, `node miss %`
- timing breakdown по типам действий: `F/R/C/w/T dur`

Дополнительных трассировок не нужно для submission-ready bench.

Если хочется per-tick detail для одного из сценариев:
```bash
./scripts/run_remote.sh --scenarios rand-A \
    --steps 10000 --parallel 1 --threads 4 --delay disable \
    --env-sweep LORR_STEP_TRACE=step_trace
```

Файл `logs/step_trace.<PID>.ndjson` — анализ через `jq`.
