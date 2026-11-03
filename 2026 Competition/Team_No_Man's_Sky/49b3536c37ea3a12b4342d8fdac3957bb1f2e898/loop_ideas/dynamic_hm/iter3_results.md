# iter3 — SYNC_STEP determinism FAIL + noise root cause

## SYNC_STEP тоже НЕ детерминирован
2 реплики идентичных конфигов в SYNC_STEP расходятся до **18.3%**. Значит шум НЕ
от async-deadline-гонки (её в SYNC_STEP нет).

## Root cause шума (по коду)
EPIBTX — anytime-solver: бэктрекает до `get_now() >= end_time` (epibtx.cpp:1301,
2580, 2608, 2613, 2620 — wall-clock дедлайн). Timing-jitter (cache/turbo/sched,
даже на 64 ядрах idle) → разная глубина бэктрекинга → разные desires → ~15-18%
throughput-шум. Есть в ОБОИХ режимах. `max_iters`=100000 — только для LNS, не для
base backtracking. Детерминированного (iteration-capped) режима нет.

## Следствие
- Эффект фичи (~5%) < шумовой пол (~15%). Single-run и даже 2-rep бесполезны.
- Для детекта 5% нужно ~8-12 реплик + медиана (SE ≈ 7%/√n).
- SYNC_STEP ≠ STEP: в SYNC_STEP maze +22%@λ1, в STEP maze −16%@λ1 (разные знаки) →
  SYNC_STEP НЕ прокси, мерить на STEP (target flagship).

## SYNC_STEP λ-хинты (2 rep, шумно — НЕ verdict)
λ=1 в SYNC_STEP широко положительный: maze-A +6.5, maze-B +32, rand-A +9.4,
room-A +9.1; минусы rand-C −2.5, rand-D −2.2, room-B −2.7. Group λ1: MAZE +22,
RANDOM +1, ROOM +5. Хинт что эффект МОЖЕТ быть реальным — нужен replicated STEP.

## Дефинитивный тест (запущен)
STEP (default), λ={0,1}, 8 реплик, карты rand-A/C/D + room-A + maze-B (все с
позитивными/контрольными хинтами). Медиана 8 → SE~2.5% → детект 5% эффекта.
Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios rand-A rand-C rand-D room-A maze-B \
    --threads 1 --parallel 16 --planners CONFIG CONFIG CONFIG CONFIG CONFIG CONFIG CONFIG CONFIG \
    --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,1
```
