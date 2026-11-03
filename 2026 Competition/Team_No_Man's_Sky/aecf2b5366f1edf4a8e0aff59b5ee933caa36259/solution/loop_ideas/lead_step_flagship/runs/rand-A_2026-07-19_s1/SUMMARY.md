# rand-A LEAD X-свип — сэмпл 1 (2026-07-19)
Команда: PULL_JSON=1 run_remote --scenarios rand-A --env-sweep LORR_PLANNER_MODE=LEAD_STEP
  --env-sweep LORR_STEP_LEAD_TICKS=0..5 --env-sweep LORR_PREDICT_DELAY_MODEL=SMART
  --steps 10000 --parallel 16 --threads 1. Флагман STEP·d4+knobs, ac=5. Run 20260719T193319Z_67084.

| X | finished | thr | node_miss | pos | dir | manhattan | block_ms |
|--:|--:|--:|--:|--:|--:|--:|--:|
| 0 SYNC | 3107 | 0.31 | — | — | — | — | — |
| 1 | 14323 | 1.43 | 0.8% | 0.5% | 0.3% | 0.005 | 82 |
| 2 | 12222 | 1.22 | 1.5% | 1.0% | 0.5% | 0.010 | 84 |
| 3 | 13155 | 1.32 | 2.4% | 1.5% | 0.8% | 0.015 | 86 |
| 4 | 19337 | 1.93 | 3.5% | 2.4% | 1.1% | 0.024 | 88 |
| 5 STEP | 19109 | 1.91 | 4.5% | 3.0% | 1.5% | 0.030 | 0 |

Вывод s1: нет freeze (block<move_tl везде). Пик X=4≈5 (budget-bound). X=0 SYNC=3107 — SYNC·d4-коллапс (config.hpp:3079), не freeze. LEAD low-X НЕ бьёт STEP. Divergence монотонный низкий (макс 4.5%). Рекомендация (pending s2): STEP, LEAD-override не нужен.
