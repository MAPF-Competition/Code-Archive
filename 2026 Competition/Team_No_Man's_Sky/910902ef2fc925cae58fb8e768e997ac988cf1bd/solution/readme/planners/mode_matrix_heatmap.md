# Mode-матрица heatmap-прогон + heatmap pipeline (2026-06-04)

> Консолидировано из корневого `MODE_MATRIX_HEATMAP_RESULTS.md`. **Числовая
> mode-матрица этого прогона** (EPIBTX/MSEPIBTX × DEFAULT/STEP/SYNC_STEP/TICK на
> simple/tunnel/maze-A/B+room-A/B+rand-A/B/C/D, `--parallel 32`) **дублирует** секцию «Re-run 2026-06-04
> (`--parallel 32`)» в [`results_mode_campaign.md`](results_mode_campaign.md) и
> там же интерпретирована — здесь она НЕ повторяется. Эта страница хранит то,
> чего нет в mode-campaign: **heatmap-конвейер** (C++ → out.json → PNG) и его
> раскладку логов/оговорки.

Прогон через `scripts/run_remote.sh` (rsync → build → run → pull) на bench-сервере.
GG включён (`--guidances ENABLE`). Threading `--parallel 32 --threads 1`,
`--heatmaps png`. Семейства: simple-1..8, tunnel-2..24, maze-A/B+room-A/B+rand-A/B/C/D (maze-A/B,
room-A/B, rand-A/B/C/D). Планеры: `EPIBTX(3)`, `MSEPIBTX(3)` (production flagship +
multi-step вариант). Итого: simple 8×2×4=64, tunnel 11×2×4=88, maze-A/B+room-A/B+rand-A/B/C/D 8×2×4=64 ячеек.

> Колонки в `results_mode_campaign.md`: **STEP** там = `SYNC_STEP` (синхронный),
> **ASYNC STEP** = `STEP` (async worker). kDefaults флагман-режим = `STEP`
> (async), см. [`config.hpp:1378`](../../src/utils/config.hpp) — бенч-победитель
> SYNC_STEP не shipped (STEP≈SYNC на maze-A/B+room-A/B+rand-A/B/C/D/fulfill, async не блокирует main).

## Команды прогона

```bash
# simple-1..8  (обычные сценарии → --steps/--plan-budget-ms обязательны)
./scripts/run_remote.sh bench \
  --scenarios simple-1 simple-2 simple-3 simple-4 simple-5 simple-6 simple-7 simple-8 \
  --planners "EPIBTX(3)" "MSEPIBTX(3)" \
  --schedulers GREEDY --guidances ENABLE --executors PRIORITY_TPG --combined-mode \
  --delay enable --steps 10000 --plan-budget-ms 1000 \
  --env-sweep LORR_PLANNER_MODE=DEFAULT,STEP,SYNC_STEP,TICK \
  --heatmaps png --parallel 32 --threads 1

# tunnel-2..24  (то же, --plan-budget-ms 1000)
# maze-A/B+room-A/B+rand-A/B/C/D maze/room/rand  (--steps 10000 БЕЗ --plan-budget-ms: табличные бюджеты сценариев)
#   --scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D
```

## Heatmap pipeline

C++ пишет поле `out.json["heatmap"]`, `benchmark.py` рендерит из него PNG.

- **C++** (`src/heatmap.cpp`, хук в `src/driver.cpp` после `saveResults`, гейт по
  env `LORR_HEATMAP`): реконструирует траекторию каждого агента из `start[]` +
  `actualPaths` по модели ActionModelWithRotate (counter/max_counter — как
  `scripts/analyze_run.py`), накапливает per-cell счётчики
  `visit / wait / forward / rotate` (+ `walls` из Grid) размера rows×cols, кладёт
  в `out.json["heatmap"] = {rows, cols, agents, makespan, max_counter, names,
  walls, visit, wait, forward, rotate}`.
- **benchmark.py** (`render_heatmap_pngs_from_field`): при `--heatmaps png`
  выставляет `LORR_HEATMAP=1`, после прогона рендерит 4 PNG на ячейку из
  `out.json["heatmap"]` (percentile-палитра: ≤P5 green→P5-20 yellow→P20-50
  orange→P50-80 red→P80-100 purple, стены чёрные, colorbar с границами бинов).
- **Корректность подтверждена**: `Σ visit == makespan × agents` точно (simple-1
  10000×1=10000; rand-A 10000×1500=15 000 000) — реконструкция совпадает с
  по-тиковой моделью клетка-в-клетку.
- Heatmap-PNG на ячейку: `*-visit.png`, `*-wait.png`, `*-forward.png`,
  `*-rotate.png`. Всего: simple 256, tunnel 352, maze-A/B+room-A/B+rand-A/B/C/D 256.

> При `--heatmaps png` объёмные сырые дампы `actualPaths`/`plannerPaths`/`errors`
> убираются из стянутого out.json (пространственная инфа уже в поле `heatmap`),
> т.к. на rand/dense они десятки MB, а на патологическом MSEPIBTX-TICK — гигабайты
> (делали rsync-pull неподъёмным). Метрики/throughput/heatmap/schedules остаются.

## Раскладка логов

```
logs_modematrix_simple/   — simple-1..8         64 out.json + 256 PNG + CSV + runs  (полный)
logs_modematrix_tunnel/   — tunnel-2..24        88 out.json + 352 PNG + CSV + runs  (полный)
logs_modematrix_dense/    — maze/room/rand-A..D  17 out.json + 256 PNG (все 64 ячейки) + CSV
```

Каждая папка: `out/out_<scn>_<i>_<planner>_..._planner_mode=<MODE>.json`,
`heatmaps/heatmap_<...>-{visit,wait,forward,rotate}.png`, `runs/*.log`,
`benchmark_results.csv` (+ per-scenario CSV).

**maze-A/B+room-A/B+rand-A/B/C/D out.json — 17/64 (heatmap'ы и CSV полны для всех 64):** вырожденная
связка **MSEPIBTX × TICK на rand** (per-tick replan, 1500 агентов, 10000 тиков)
пишет ~1.5GB `actualPaths` — каждый тик иное действие, run-length-кодировка не
сворачивается. Такой файл не грузится ни C++-хуком (heatmap), ни `json.loads`
(slim), и душит `rsync`-pull (ETA часы), блокируя файлы после себя в порядке
mirror'а. Это свойство мёртвого режима (throughput MSEPIBTX-TICK maze-A/B+room-A/B+rand-A/B/C/D = 14361,
худший в матрице), а не баг heatmap-кода. **Heatmap-PNG (рендерятся на сервере) и
throughput (CSV) для этих ячеек есть; недостаёт только их громоздких сырых
out.json.** Остальные семейства (simple/tunnel) и не-вырожденные maze-A/B+room-A/B+rand-A/B/C/D-ячейки
стянуты полностью.

## Примечания

- Heatmap-хук в `driver.cpp` — bench-only (на eval `driver.cpp` затирается, там
  `LORR_HEATMAP` не выставлен). Файлы `src/heatmap.{hpp,cpp}` подхватываются
  `file(GLOB src/*.cpp)` автоматически.
- Работа велась в session-копии репо (`_test/LORR26_Straple`, HEAD 92ae4bf) — она
  соответствует эпохе задокументированной planner-mode матрицы, поэтому числа
  сопоставимы. Heatmap-код самодостаточен и тривиально переносится в основной репо.
