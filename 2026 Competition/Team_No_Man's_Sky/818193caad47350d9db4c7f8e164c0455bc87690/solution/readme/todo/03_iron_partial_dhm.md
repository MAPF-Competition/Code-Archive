# Partial (block-level) DHM на iron — и убедиться, что улучшает

**Контекст.** Congestion-aware DynamicHeuristicMatrix (DHM) уже реализован и в сабмите для
малых/warehouse/random: аддитивный stuck-heatmap (`stuck_lambda=3`, +7.6%) + congestion-Дейкстра
(`dijkstra_lambda=6`, RANDOM-only, full per-cell перестроение дистанции). **Но на iron DHM
hard-off** — per-cell матрица не влезает: node-level строка = `stride=4F+1` узлов × 4B, iron
F=2.2M → stride≈8.9M → **~35 MB/строка × тысячи целей ≈ 354 GB**. Поэтому обычная Precomputed-HM
на iron уже = **BlockPDB** (см. `HeuristicMatrix::Kind::BlockPDB`, `heuristic_matrix.{hpp,cpp}`).

iron — самая тяжёлая карта и главный источник очков, и congestion-сигнала там сейчас нет.

**Задача.** Сделать **partial / block-level DHM** на iron (зеркалить существующий `HM::BlockPDB`)
и **замерить, реально ли он улучшает iron** vs static-BlockPDB baseline. Под флагом, default-off.

## Как сделать (block-level congestion-Дейкстра)
1. Бить карту на блоки `block_size×block_size` (iron: bs=6 → ~95700 блоков, как в HM BlockPDB).
2. Агрегировать congestion по блоку: `block_badness[B] = Σ/mean movement_heatmap[cell ∈ B]`
   (heatmap уже есть — `get_movement_heatmap()`, execution-side сбор).
3. Дейкстра по **коарс-графу блоков** (рёбра block↔block, `cost = base + λ·norm(block_badness)`),
   per-target block-row'ы. Память: `#целей × num_blocks × 4B ≈ 3.8 GB` (10k × 95700) — влезает
   (полная `num_blocks²×2B ≈ 18 GB` тоже ок, как HM BlockPDB bs6).
4. `get(node, target) = block_dist[block(node)][block(target)]` (+ within-block manhattan,
   congestion-free) — ровно как `HM::get` для BlockPDB (`heuristic_matrix.hpp:130-171`).
5. Пересчёт амортизировать (раз в N boundaries, как `dijkstra_recompute_every`) + многопоточить
   (`launch_threads(config.threads)`, как cell/node-level recompute сейчас).
6. Читать в `get_smart_dist` как REPLACE (`base = dyn`), под отдельным флагом
   (напр. `LORR_EPIBTX_DIJKSTRA_BLOCKPDB` / `dijkstra_partition` уже есть — проверить).
   iron-gate: включать ТОЛЬКО на `MapType::IRON_HARVEST`, прочие карты — прежний путь.

**Переиспользовать, не дублировать.** Уже есть `environment/dynamic_heuristic_matrix.{hpp,cpp}`
(`get_dynamic_hm()`, full per-cell Дейкстра) и `dijkstra_partition` (congestion на графе партиций
— см. memory `project_partition_dhm`: dense +7%, iron-feasible). **Сначала проверить по коду**, не
покрывает ли `dijkstra_partition` уже этот кейс (partition-граф ≈ block-граф) — тогда задача
сводится к «включить partition-DHM на iron + замер», а не писать новую структуру.

## Критерий готовности (главное — ЗАМЕР)
- Чистый A/B на **iron** (p1×t16, 10000 тиков, реальный pDelay) под флагом on/off:
  `finished` (numTaskFinished) с partial-DHM **выше** static-BlockPDB baseline **вне шума**
  (iron 1-run ~1-3%), **без краша/OOM** (целить ≤128 GB), recompute не съедает бюджет.
- Сверка с `BENCHMARK_BASELINES.md` (строка iron) + запись в `readme/heuristics/results.md`.
- ⚠ **Gain НЕ гарантирован:** iron узкий/многокомпонентный (как maze) → dijkstra-reroute может
  **регрессить** (на maze/tunnel full-DHM REPLACE коллапсил). Block-уровень ещё грубее (within-block
  congestion игнорится) → сигнал менее точный. Поэтому задача = «реализовать + **честно замерить**»,
  и если не улучшает — закрыть как негатив (block-DHM на iron не окупается).

**Приоритет:** средний — 1 карта, но самая тяжёлая (главный eval-скор).
