# Эвристики и расстояния (HM / GG / DHM)

Как движок считает расстояние «клетка → цель», на чём оно держится, и как поверх
накладывается congestion (заторы). Источник истины — код; ссылки ниже на конкретные
функции. Числа экспериментов — [`results.md`](results.md).

Три слоя, снизу вверх:

```
HeuristicMatrix (HM)   базовое расстояние node→target по графу (статично, preprocess)
   ↑ читает веса
GraphGuidance (GG)     edge-веса графа (геометрия карты + опц. вшитый congestion)
   ↑ поверх (рантайм, отдельное хранилище)
DynamicHeuristicMatrix congestion-взвешенное расстояние (адаптивно, пересчёт в рантайме)
   (DHM)               питается movement_heatmap (прошлое) и/или TrafficFlow (будущее)
```

---

## 1. HeuristicMatrix — базовое расстояние

`get_hm().get(source_node, target_pos)` → расстояние в graph-узлах. Узел = `(клетка,
ориентация)`; `nodes = 1 + 4·F` (F — свободные клетки). Хранение `matrix[target][source]`,
элементы `uint16_t` (`kInvalidDist = 0xFFFF` = недостижимо). Подробно про память/режимы —
[`../guidance/heuristic_matrix.md`](../guidance/heuristic_matrix.md).

**Как строится строка** — `build_row` ([`heuristic_matrix.cpp`](../../src/environment/heuristic_matrix.cpp))
= backward-Дейкстра (Dial's bucket-ring) от target по reverse-графу: `new_dist = cur_dist +
graph.get_weight(v_node, action)`. **Ключевое: дистанции считаются по GG-весам графа** (см. §2) —
значит всё, что вшито в GG, автоматически попадает в HM.

**Backend'ы** (`Kind`, выбор в `init_hm()` по размеру F):
- **Precomputed** — все F клеток на preprocess (random/dense/warehouse/Boston). Память ≈ `F·4F·2B`.
- **Lazy** — только активные цели задач, `sync_targets()` достраивает/эвиктит за такт (orz/game).
- **BlockPDB / ClusterPDB** — iron (F=2.2M): партиционный walls-only BFS, admissible. НЕ читает
  GG-веса. Свип block/cluster-size, повороты (тупик), gotchas — [`iron_hm.md`](iron_hm.md).
- **GoalRows** (iron, **ДЕФОЛТ с 2026-07-10**; откат `LORR_HM_GOAL_ROWS=0`) — точный НАПРАВЛЕННЫЙ
  per-goal cell-BFS: полная строка на активную цель (уважает GG one-way через FW-рёбра Graph),
  scheduler при нём на Manhattan. DISABLE +15.7%, user-GG +19.2% над ClusterPDB, one-way ×28 —
  [`iron_hm_goal_rows.md`](iron_hm_goal_rows.md), [`results.md`](results.md) §0c.
- **ALT** / **Manhattan** — admissible lower-bound fallback для гигантов.

**Жизненный цикл — статичен.** GG→Graph→HM строятся РОВНО ОДИН РАЗ в `ensure_backend()`
([`shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp), preprocess, до первого тика).
Рантайм-API пересборки HM нет; `get()` — read-only, дёргается сотнями тысяч раз/такт из
planner/scheduler/executor (потому без virtual — инлайнится в один indexed-load). Менять HM в live —
небезопасно (worker+scheduler читают конкурентно). `Kind::Lazy` поддерживает только набор активных
строк (`sync_targets` за такт), сами дистанции в строке статичны.

## 2. GraphGuidance — edge-веса графа

`get_gg()` хранит `graph[pos][dir][action]` (`uint32_t`); `Graph::Graph(map, gg)` копирует
`gg.get(p,action)` → `weight[node][action]`, который читает `build_row`. Sentinel `BLOCKED_WEIGHT`
(=UINT32_MAX) → ребро не создаётся.
- **GG DISABLE** — все веса 1 (`set_default`).
- **GG ENABLE** — map-профиль из ГЕОМЕТРИИ (`set_random`/`set_warehouse`/`set_game`/…): per-cell bumps
  по расстоянию от центра / плотности / коридорам. Это статический congestion-прокси из формы карты.
- Веса целочисленные, малые (единицы-сотни). На длинных путях большой вес → риск uint16-overflow в HM
  (ASSERT в build_row) — почему DHM (§3) держит congestion ОТДЕЛЬНО, а не в GG.

Эксперимент «вшить ИЗМЕРЕННЫЙ congestion в GG и построить HM один раз» (вместо рантайм-DHM) —
регрессировал, см. [`results.md`](results.md) §static-HM.

## 3. DynamicHeuristicMatrix — congestion-расстояние (адаптивно)

`get_dynamic_hm().get(source_node, target_pos)` → congestion-взвешенное расстояние. **Отдельное
хранилище** (НЕ трогает `HM::get` — там admissible lower-bound для iron/orz). Реализация
[`dynamic_heuristic_matrix.cpp`](../../src/environment/dynamic_heuristic_matrix.cpp).

**Как считается** — `build_row`: backward-Дейкстра от цели по reverse-графу, edge-cost =
`graph.get_weight(v,action) + penalty(node.cell)`, где penalty добавляется ТОЛЬКО к FORWARD-rev
ребру (вход в клетку; rotate/counter — без штрафа). `penalty(cell) = round(λ · norm(signal[cell]) ·
scale)`, `norm` = MAXNORM (`signal/field_max ∈ [0,1]`), опц. `threshold`/`cap`. dists в `uint32`
(нет uint16-overflow). `max_edge_weight = graph_max_weight + max_penalty` задаёт Dial bucket-ring.

**Адаптивность** — `recompute()` пересчитывает строки в рантайме на worker-потоке
([`async_step_planner.cpp`](../../src/executor/async_step_planner.cpp)) раз в `dijkstra_recompute_every`
boundary (амортизация), приоритет `importance × staleness`, параллельно `launch_threads`. Строит строки
под АКТИВНЫЕ цели (Lazy-подобно), deadline-bounded. Это и есть ключевое отличие от статического HM:
поле следует за движущимися заторами.

**Потребление** — `EPIBTX::get_smart_dist_IMPL` ([`epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp)):
`base = dyn` (REPLACE, apply_mode 0) — congestion-дистанция полностью заменяет HM. Не построено /
недостижимо → fallback на HM (graceful). Гейт по типу карты (iron hard-off).

**Два источника congestion-сигнала (penalty считается из одного или суммы):**
- **reactive / «прошлое»** — `movement_heatmap` (per-cell аккумулятор «где агенты УЖЕ застревали»,
  decay-EMA, presence/WAIT). Вес `dijkstra_lambda`. Это shipped-флагман (λ=6).
- **anticipatory / «будущее»** — `traffic_at(cell)` из `TrafficFlow` (число guide-путей через клетку =
  предсказанный будущий трафик). Вес `dijkstra_anticipatory_lambda`. Развязаны: каждый слой включается
  своим lambda независимо (`dijkstra_lambda=0` + `anticipatory_lambda>0` → ТОЛЬКО будущее).

**partition-DHM** — `dijkstra_partition`: congestion на ГРАФЕ ПАРТИЦИЙ (P≪4F узлов) вместо cell-узлов —
дешевле по времени/памяти, всё ещё адаптивно. Отдельный инстанс `get_partition_dynamic_hm()`.

**Отдельный scheduler-инстанс** — `get_scheduler_dynamic_hm()` (TOPK_HUNGARIAN congestion-cost; цели =
waypoint'ы задач, не цели агентов; свой поток-владелец).

## 4. movement_heatmap — reactive-сигнал

`get_movement_heatmap()` ([`movement_heatmap.cpp`](../../src/environment/movement_heatmap.cpp)):
per-cell `float`-аккумулятор, decay-EMA (`begin_commit` затухание + `accumulate`). Что копится —
`stuck_signal_mode` (PRESENCE плотность / WAIT застревания / MOVEMENT). Double-buffer (race-free):
main копит в `badness_`, worker читает `published_` через `get()`; `publish()` копирует когда worker
idle. `read_max()` — нормализатор. Тюнинг сигнала (spread/cap/decay/post-compress) — [`results.md`](results.md).

## 5. Конфиг (env / kDefaults)

`utils/config.hpp` блок `kDefaults.planner.epibtx` (dijkstra_*) + `kDefaults.heuristic_matrix`:
- HM: `LORR_HM_THRESHOLD_GIB`, `LORR_HM_MANHATTAN_FALLBACK_CELLS`, `LORR_HM_BLOCK_SIZE`.
- DHM reactive: `LORR_EPIBTX_DIJKSTRA_{LAMBDA,SCALE,RECOMPUTE_EVERY,RANDOM_ONLY,BUDGET_MS,...}`
  (shipped λ6 scale4 every5, on на всех картах кроме iron).
- DHM anticipatory: `LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_{LAMBDA,SCALE,RADIUS,RANDOM_ONLY}` (default-off).
- static-HM bake (экспериментальный, two-pass): `LORR_HM_CONGESTION_{LAMBDA,SCALE,CAP,DUMP,LOAD}`.
- heatmap: `LORR_EPIBTX_STUCK_{LAMBDA,SIGNAL_MODE,DECAY,SPREAD_MODE,RADIUS,...}`.

## Связанные доки
- [`iron_hm.md`](iron_hm.md) — iron BlockPDB/ClusterPDB: свип block/cluster-size (+36% bs4, +4.2% cluster10), повороты (тупик), gotchas.
- [`../guidance/heuristic_matrix.md`](../guidance/heuristic_matrix.md) — память HM по картам, выбор backend'а.
- [`../guidance/heuristic_matrix_benchmark.md`](../guidance/heuristic_matrix_benchmark.md) — бенч HM `get()`.
- [`../planners/epibtx/dynamic_heuristic_matrix_task.md`](../planners/epibtx/dynamic_heuristic_matrix_task.md) — исходная DHM-задача (формулы congestion).
- [`results.md`](results.md) — результаты всех congestion/DHM-экспериментов.
- Итерационная история — `loop_ideas/{heatmap,dynamic_hm,anticipatory_congestion,static_congestion_hm}/` в корне репо.
- Реестр baseline — [`../../../BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).
