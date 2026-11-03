# E2 — LORR_EPIBTX_ZERO_PREDICT на fulfill (2026-06-22)

Контр-эксперимент: async STEP-worker планирует от РЕАЛЬНОГО state (zero_predict=1)
vs predicted (zero_predict=0). Цель — отделить «async/tax/budget спасает» от
«predicted-state нужен». zero_predict убирает ОБА конфаунда SYNC: нет move_all_wait
tax (solve в фоновом worker'е) + полный worker-budget (480/280ms, double-solve досчитан).

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_EPIBTX_ZERO_PREDICT=0,1 \
  --parallel 2 --threads 16 --steps 10000
```

## Результаты (finished)
| config | fulfill-A | fulfill-B | solve_ms | wait_share | motion |
|---|--:|--:|--:|--:|--:|
| STEP (predicted) | **19135** | **29516** | 161/60 | 0.18/0.10 | 0.58/0.78 |
| STEP zero_predict (real-state) | 12824 (−33%) | 24683 (−16%) | 197/62 | 0.36/0.21 | 0.42/0.67 |

## Вердикт: predicted-state — ГЛАВНАЯ причина SYNC<STEP (НЕ бюджет)
- Real-state теряет −16%…−33% **даже без budget-starvation и без move_all_wait tax**
  (async, full budget, double-solve досчитан: solve_ms 197/62ms).
- **fulfill-B — чистый тест:** budget non-binding (63<80ms), tax=0. zero_predict-B
  24683 ≈ SYNC-80ms-B 25100 (E1) — оба −16% vs STEP. ⇒ этот −16% = ЧИСТЫЙ
  predicted-vs-real, без конфаундов бюджета/tax/sync.
- Механизм: EPIBTX полагается на speculative forward-predict для reservation-
  координации (резерв клеток «агент уедет → сосед займёт»). Real-state близоруко.
  Совпадает с SIM_SYNC (−10%, results_step_lns.md) и SYNC≈TICK.
- zero_predict-A (12824) даже хуже SYNC-80ms-A (14991) — re-sync handoff на fulfill-A
  патчит часть агентов в W (wait 0.36, w 4.1M). Но обе ≪ STEP.

## Связка E1+E2 — финальный вывод
Все real-state режимы (SYNC, TICK, SIM_SYNC, zero_predict) садятся в −16%…−34%
независимо от sync/async, budget, tax, частоты. Только predicted-committed STEP
даёт 19135/29516. **Рабочего рычага SYNC≥STEP НЕ существует**: synchronous
execution structurally ограничен 100ms move_time_limit (tax, E1), а real-state
структурно хуже predicted (E2). Лекарство = predicted-committed async = STEP
(текущий флагман). Подтверждает выбор STEP для eval. Ресёрч `planning-1`.
