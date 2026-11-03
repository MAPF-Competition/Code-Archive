# Результаты замеров — индекс

Результаты разнесены по компонентам — каждый в `results.md` своей папки. Этот файл — только оглавление.

- **Planner** — режимы STEP/SYNC_STEP/DEFAULT/TICK × EPIBTX/MSEPIBTX, EPIBTX_LNS в STEP
  (adaptive worker-budget), SIM_SYNC oracle, fulfill-матрица, depth-свип EPIBTX/EPIBTX_LNS ×3-6
  (LNS +20.5%, best depth 3; depth 6 — мина на maze-A/B+room-A/B+rand-A/B/C/D), backlog идей.
  → [`planners/results.md`](planners/results.md)
- **Scheduler** — тюнинг LNS на maze-A/B+room-A/B+rand-A/B/C/D (objective SUM / source_weight / full_budget+abort-on-fresh,
  +8.3%), concurrency-фикс LNS/LNS2, step_stretch (вреден), reassign on/off по всем шедулерам.
  → [`scheduler/results.md`](scheduler/results.md)
- **Executor** → [`executor/results.md`](executor/results.md)
- **Guidance** → [`guidance/results.md`](guidance/results.md)
- **Heuristics / DHM** — как считаем расстояния (HM backends, GG-веса) и congestion поверх
  (reactive movement_heatmap, anticipatory TrafficFlow, static-HM). Reactive DHM +14…23% на warehouse;
  anticipatory-only +0.83% на maze-A/B+room-A/B+rand-A/B/C/D но −13…−15% на warehouse (map-split); static-HM регрессирует.
  Обзор подсистемы — [`heuristics/README.md`](heuristics/README.md).
  → [`heuristics/results.md`](heuristics/results.md)

Конвенции бенча (threading по размеру карты, budget, метрика finished) — §«Методология бенча» в
[`planners/results.md`](planners/results.md). Реестр baseline'ов — [`baselines.md`](baselines.md)
(методология, шум, flagship-дефолты + оглавление per-component baselines-файлов; таблицы — в
`<component>/baselines*.md` рядом с results.md). Детальная итерационная история
экспериментов — `loop_ideas/` в корне репо.
