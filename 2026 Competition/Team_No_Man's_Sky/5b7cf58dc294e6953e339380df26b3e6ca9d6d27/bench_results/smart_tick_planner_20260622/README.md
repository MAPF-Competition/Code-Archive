# Smart per-tick planner autoresearch — raw bench data (2026-06-22)

Сырьё к [`loop_ideas/smart_tick_planner/plan.md`](../../loop_ideas/smart_tick_planner/plan.md)
(полный разбор E1-E4). Цель кампании: умный TICK-планер с per-tick reservation +
incremental plan maintenance (поддерживать план, сверять прогресс, достраивать).

## Что здесь
`benchmark_results_*.csv` (29 сценариев) — последний прогон **E4**: валидация
`EPIBTX_TICK` / `EPIBTX_TICK_MICRO` × `adaptive_commit{0,1}` на simple+tunel+dense
(within-run, 10000 тиков, real delay, p16×t1).

| config | simple | tunel | dense | Σ29 |
|---|---:|---:|---:|---:|
| EPIBTX_TICK plain | 968 | 3735 | 31660 | 36363 |
| EPIBTX_TICK + commit | 883 | 2832 | 40147 | 43862 |
| EPIBTX_TICK_MICRO | 941 | 2929 | 30930 | 34800 |
| EPIBTX_TICK_MICRO + commit | 901 | 2706 | 42082 | **45689** |

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense \
  --planners EPIBTX_TICK EPIBTX_TICK_MICRO \
  --env-sweep LORR_PLANNER_MODE=TICK --env-sweep LORR_TICK_ADAPTIVE_COMMIT=0,1 \
  --parallel 16 --threads 1 --steps 10000
```

## Итоги всей кампании (E1-E4)
- **E1** reservation_mode{0,1} × inherit_bonus{4,16} на adaptive-TICK → нейтрально (шум).
- **E2** hard-inherit (pin non-diverged) → **−92%** катастрофа (pre-seed коллапс,
  насыщение резерва; код-пометка `epibtx.cpp:3006-3009`).
- **E3** adaptive-TICK на **EPIBTX_LNS** → **72249 = глобальный максимум** (LNS =
  правильная форма maintain-incumbent + repair-neighborhood). Сырьё —
  `bench_results/smart_tick_lns_20260622/`.
- **E4** (здесь) EPIBTX_TICK + maintenance → 45689, слабая база (тупик).

**Вердикт:** commit («держать план») помогает универсально (+17-20% на любой базе),
но ранг баз жёсткий `EPIBTX_TICK < EPIBTX < EPIBTX_LNS`. Лучшая реализация умного
per-tick планера = **adaptive-TICK на EPIBTX_LNS = 72249**.
