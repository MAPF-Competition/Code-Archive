# Iron HM — BlockPDB / ClusterPDB (findings, 2026-06-13)

> **2026-07-10: ДЕФОЛТ iron теперь GoalRows** (точный направленный per-goal cell-BFS,
> `goal_rows=true` в kDefaults; откат `LORR_HM_GOAL_ROWS=0`): DISABLE +15.7% (21181 vs
> 18312), user-GG +19.2% (21837), one-way полосы ×28 (задача 40). См.
> [`iron_hm_goal_rows.md`](iron_hm_goal_rows.md) и [`results.md`](results.md) §0c.
> Ниже — прежние findings по BlockPDB/ClusterPDB (теперь fallback `LORR_HM_GOAL_ROWS=0`).

Как поднимался throughput на карте **iron** (IRON_HARVEST) через эвристическую матрицу
расстояний (HM). Iron слишком большой для точного Precomputed (F≈2.2M, полная матрица
37 ТБ), поэтому использует партиционный backend — расстояния между разбиениями карты
(**BlockPDB**), либо адаптивные кластеры (**ClusterPDB**). Обзор подсистемы —
[`README.md`](README.md); числа прочих congestion-экспериментов — [`results.md`](results.md).

Код: [`heuristic_matrix.{hpp,cpp}`](../../src/environment/heuristic_matrix.cpp), конфиг
[`config.{hpp,cpp}`](../../src/utils/config.hpp). BlockPDB/ClusterPDB-бэкенд гейчен на
`mt == IRON_HARVEST` (`heuristic_matrix.cpp:1696`) — iron-only, другие карты не затрагивает.

Тест-стенд (всё через `scripts/run_remote.sh`): сценарий **iron**, 10000 тиков,
planner EPIBTX, scheduler TOPK_HUNGARIAN_GREEDY, guidance DISABLE, `--threads 16
--parallel 1`. preprocess-бюджет 30 мин, eval RAM 128 ГБ (сервер И тест-система —
подтверждено 2026-06-13; прежняя заметка про 64 ГБ устарела).

---

## ★ Текущий дефолт iron: ClusterPDB cluster_size=10 (+4.2% над block bs4)

Свип `cluster_size` (naive BFS-grow), iron 10k, метрика `numTaskFinished`. Полные данные —
`loop_ideas/iter1_results.md` (в корне репо).

| конфиг | партиций | матрица | пик RAM | finished | vs bs4 |
|---|---|---|---|---|---|
| block bs4 | 215100 | 44 ГБ | ~74 ГБ | 17822 | baseline |
| cluster16 | 146737 | 21 ГБ | ~51 ГБ | 17259 | −3.2% |
| cluster12 | 192214 | 34 ГБ | ~64 ГБ | 18055 | +1.3% |
| **cluster10** | 234032 | 51 ГБ | ~81 ГБ | **18571** | **+4.2%** |
| cluster8 | ~292k | 85 ГБ | 115 ГБ | 19160 | +7.5% |

**Решение:** дефолт iron → **ClusterPDB `cluster_size=10`**. Тренд «тоньше = выше»
монотонен, но cluster8 (+7.5%) ест 115 ГБ (9 ГБ свободно из 125) → нешипабелен (нет
запаса + memory-pressure тормозит step). cluster10 — безопасный sweet spot. bs4
(`kBlockSize=4`) остаётся блочным fallback. Добавлен guard в `get()` (cluster-путь
крэш-safe при стрипнутых asserts).

**Подтверждено по коду (2026-06-22, `config.hpp:1841-1842`, `heuristic_matrix.hpp:86`):**
`cluster_pdb = true`, `cluster_size = 10`, `kBlockSize = 4` — дефолты совпадают с
текстом выше. (Status: current.)

---

## Главный рычаг: меньший block_size → выше скор (+36%)

| конфиг | finished | zero_task | память | build |
|---|---|---|---|---|
| bs6 (старый дефолт) | 13146 | 18.8% | 18 ГБ | 195s |
| bs5 | 15818 | 10.8% | 19 ГБ (триангл) | 278s |
| **bs4** | **17834** | **7.0%** | 46 ГБ (триангл) | 434s |

**bs4 = +36% над исходным bs6.** `kBlockSize` менялся 6→4 (`heuristic_matrix.hpp`).
bs3 (триангл 146 ГБ) не влезает в 128 ГБ → bs4 — пол для геометрических блоков.

### Почему меньше блок = лучше
`block_dist[A][B] = min` walls-only BFS-дистанции по всем парам клеток (a∈A, b∈B) —
корректная admissible нижняя граница ХОДОВ (валидировано на random — бага нет). Но она
РЫХЛАЯ (min-over-pairs «схлопывает» обходы стен) и даёт много НИЧЬИХ. Меньший блок →
тоньше граница, меньше ничьих → лучше градиент навигации → агенты доезжают → zero_task
падает (18.8 → 7%), throughput растёт.

---

## Оптимизации, которые это позволили

1. **Треугольное хранилище block_dist** (`block_dist_index(a,b)` в hpp). Дистанция
   СИММЕТРИЧНА (walls-only undirected) → храним только верхний треугольник → **вдвое
   меньше памяти** → bs4 влез в 46 ГБ вместо 92 ГБ. Build пишет только B≥A (без гонок).
   Верифицировано на rand-C: ANOMALIES pdb>exact=0, pdb>grid=0 (индексация верна).

2. **ClusterPDB** (`LORR_HM_CLUSTER_PDB`, `LORR_HM_CLUSTER_SIZE`) — разбивает карту не на
   геометрическую сетку, а на **КЛАСТЕРЫ**: BFS-выращенные компактные регионы достижимых
   соседних клеток (≤ `cluster_size` каждый). Кластеры **уважают стены** (клетки близки по
   ПУТИ, не геометрически) → min-over-pairs между кластерами осмысленнее, меньше
   wall-collapse, чем у блоков, прорезающих стену. И **меньше памяти** (кластеры ровно по
   size клеток, без пустых блоков). `cell_cluster_[pos]` → id кластера (lookup в `get()`
   вместо row/col). Реализован, валидирован: rand-C sanity (force-BlockPDB) block bs4=16888
   vs cluster16=17052 (+1%, exit 0); на iron см. свип выше.

---

## Тупик: повороты НЕ помогают iron (отвергнуто, флаги default-off)

Попытка поднять точность HM **поворотами** (rep-to-rep build, start_rotation_cost,
L_turn). На random валидация показала рост точности (within 32%→2.3%, between 11%→0.22%),
**НО на iron всё регрессировало**. Корневые причины:
- **★ Block-size конфаунд (важно!):** rotation-aware режим брал свой `block_size`
  (`blockpdb_rotation_block_size` = **12**), а grid — bs6. Iron гиперчувствителен к
  block_size → «−72% от поворотов» оказались эффектом bs12, а НЕ логики. ЧЕСТНАЯ изоляция
  (обе bs6, `LORR_HM_BLOCKPDB_ROTATION_BLOCK_SIZE=6`): grid bs6=13314, grid+L_turn
  bs6=12039 → повороты вредят лишь **−9.6%**.
- Планер EPIBTX (PIBT-семейство, жадный ранкер по h без g) **гиперчувствителен к ЛЮБОМУ
  возмущению значений HM** — даже +1 (L_turn) роняет на 9.6%. Ориентационно-зависимые
  термы (start_rot) ещё хуже (поощряют развороты на месте → over-rotation).
- Вывод: планер хочет **чистые move-дистанции** (ориентационно-независимые, admissible).
  Тоньше MOVES (меньший блок / лучше кластеры) — помогает; добавка поворотов — вредит.

Лечить только MOVES-границу (тоньше разбиение), повороты не трогать.

---

## Критичные gotchas (не наступать повторно)

1. **`zero_task_pct` — обманчивое имя.** Это «% агентов, завершивших НОЛЬ задач»
   (`analyze_run.py:611`: `zero = агенты с per_agent==0`), а НЕ «нет назначенной задачи».
   Реальная «нет задачи» = `scheduler.idle_agent_share` (на iron ~1%, scheduler назначает
   всех 10000, `assigned_agents_avg=10000`). Высокий zero_task = агенты НЕ ДОЕЗЖАЮТ до
   задач (навигация), не «scheduler не даёт».

2. **Конфаунд block_size при сравнении rotation/режимов** — всегда фиксируй block_size
   явно (`LORR_HM_BLOCK_SIZE`, `LORR_HM_BLOCKPDB_ROTATION_BLOCK_SIZE`,
   `LORR_HM_CLUSTER_SIZE`) при A/B, иначе разные режимы возьмут разный block_size.

3. **random НЕ воспроизводит iron-чувствительность.** rand-A: BlockPDB grid/rotation
   ≈ Precomputed (−2%, zero_task ~0). Iron-просадки эмерджентны (масштаб 10000 агентов +
   коридоры + дистанции в тысячи). Точность HM на random — ОБМАНЧИВЫЙ прокси для iron-скора.

4. **Поллинг прогона:** run_remote.sh-поллер и task-notification могут залипнуть
   (SSH-столлы) → активно поллить сервер ssh-циклом (читать `.bench_runs/<id>.exit` + логи),
   read-only мониторинг REMOTE_HOST разрешён.

---

## Состояние кода (флаги, env)

- `kBlockSize = 4` (дефолт, `heuristic_matrix.hpp:86`).
- `cluster_pdb = true`, `cluster_size = 10` (дефолт iron, `config.hpp:1841-1842`).
- `block_dist_` ТРЕУГОЛЬНЫЙ, индекс `block_dist_index(a,b)`.
- `LORR_HM_BLOCK_SIZE` — block_size grid-режима (clamp [2,64], default `kBlockSize=4`).
- `LORR_HM_CLUSTER_PDB=0/1` + `LORR_HM_CLUSTER_SIZE` — ClusterPDB.
- `LORR_HM_FORCE_BLOCKPDB=1` — форс BlockPDB на любой карте (для отладки на random).
- `LORR_HM_BLOCKPDB_VALIDATE=1` — диагностики: `validate_blockpdb_against_exact`
  (на Precomputed-картах: BlockPDB vs точный HM, per-orientation) +
  `run_blockpdb_diraware_diagnostics` (на iron: diraware-BFS на лету).
- `LORR_HM_BLOCKPDB_ROTATION_AWARE` / `_ROTATION_BLOCK_SIZE` — повороты (ОТВЕРГНУТО, off).

⚠ `validate_blockpdb_against_exact` строит `block_cells` ГЕОМЕТРИЧЕСКИ → для cluster-режима
неверно (нужно через `cell_cluster_`). Сейчас валидирует только block-режим.

---

## Открытые направления (рычаги, ещё не дожатые)

- **Sparse near-store** — хранить `block_dist` только для БЛИЗКИХ пар (где стены важны),
  manhattan для далёких → cluster4-6 при безопасной памяти (больший рычаг, чем cluster10;
  набросок в `loop_ideas/iter1_memory_partitions.md`).
- **`LORR_HM_CLUSTER_COMPACT_GROW`** (центроид-фронтир, минимизирует диаметр кластера →
  tighter `block_dist` при той же памяти) — реализован, компилируется, код-ревью SHIP, но
  A/B naive↔compact ПРЕРВАН (kill при interrupt) → score-эффект неизвестен. Default-off.
- **Улучшить кластеризацию** — текущий BFS-grow от raster-seed'ов грубый (форма зависит от
  порядка): farthest-point seeds / центроидальные / сбалансированные / recursive-bisection
  → компактнее, точнее повторяют коридоры.
- **Within-cluster точность** — сейчас within-cluster `get()` = manhattan (wall-blind); на
  iron within-cluster маленький, но можно точнее (мини-BFS / |c2r diff|).
- **clusterPDB validate на random** — научить `validate_blockpdb_against_exact` работать с
  `cell_cluster_` (сейчас геометрический), чтобы померить точность кластеров vs exact.

## Связанные доки
- [`README.md`](README.md) — обзор HM/GG/DHM (§1 backend'ы, BlockPDB).
- [`results.md`](results.md) — congestion/DHM-эксперименты.
- [`../guidance/heuristic_matrix.md`](../guidance/heuristic_matrix.md) — память HM по картам, выбор backend'а.
- Память: `project_blockpdb_rotation_iron`.
- Реестр baseline — [`../../../BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).
