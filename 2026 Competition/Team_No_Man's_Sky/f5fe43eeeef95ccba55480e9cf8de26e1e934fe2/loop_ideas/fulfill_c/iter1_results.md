# fulfill-C iter1 — diagnosis + decisive STEP vs SYNC_STEP bench

## Задача
Флагман #36 (EPIBTX STEP) набирает fulfill-C = 9023/0.517 на eval — вдвое ниже
конкурента (17454). Цель — поднять fulfill-C, оставаясь на EPIBTX.

## Корневая причина (подтверждена бенчем)
STEP применяет план, построенный по состоянию, **предсказанному на `action_cost`
тиков вперёд**, и держит его open-loop весь интервал без per-tick resync.
fulfill-C имеет **action_cost=10** — самое глубокое предсказание (vs 5 у
fulfill-A, 3 у fulfill-B). На плотном warehouse 10000 агентов мис-предсказанные
агенты падают в W и стоят весь интервал.

## Бенч #2026-06-12 (тот же бинарник, dijkstra HM, отличие только PlannerMode)
`run_remote.sh --scenarios fulfill-C --parallel 2 --threads 16
 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --env-sweep LORR_PREDICT_QUALITY=1`
(⚠ 10000 тиков — дефолт run_remote переопределяет табличные 25000; относительный
сигнал валиден, eval-абсолют ~2.5× выше.)

| mode | finished (10k тиков) | throughput | wait_share | f_reject | dead_tick | stuck_500t |
|---|---:|---:|---:|---:|---:|---:|
| **STEP** (baseline) | 4399 | 0.440 | 0.378 | 4.8% | 0.108 | **90%** |
| **SYNC_STEP** | **8689** | **0.869** | 0.207 | 1.8% | 0.0002 | 7% |

**SYNC_STEP = +97.5%.** Подтверждает: prediction — единственная причина.

## PRED divergence (STEP fulfill-C)
`loc 14-16% · ori 12% · delay 1.5% · mid-primitive 66% · общий div ≈ 36%`
`got_async=1.00, worker_ms avg/max=82/122 ≪ 980ms` → воркер НЕ голодает.

## План фикса
`LORR_STEP_SYNC_RESOLVE_DIV=N` / `LORR_STEP_SYNC_RESOLVE_REJ=N` — на грязных
boundary (div>N% / reject>N%) горизонт воркера отбрасывается, план считается
синхронно на actual state (= здоровый путь SYNC_STEP). Default off. Map-agnostic
(гейт по divergence/reject, НЕ по типу карты) → безопасно для флагмана.

- DIV=25-35 на fulfill-C сработает почти каждый boundary (div≈36%) → ~SYNC.
- Безопасность: НЕ должен срабатывать на fulfill-A (action_cost=5, SYNC там −8%).
  Нужен порог выше fulfill-A's div% → измерить.
- REJ принципиальнее (срабатывает по «план плох», не по «позиции сдвинулись») →
  на fulfill-A плохих планов нет (STEP≈SYNC) → REJ там дремлет. Кандидат №1.

## Отвергнуто (история, iter1_history_mining.md)
RESYNC=1 (−99.5%), HOLD (−3.2%), SMALLMAP (forbidden hybrid), wholesale
STEP→SYNC (−8% fulfill-A, −5.5% bos, −3.9% rand-A).
