# E1 — LORR_SYNC_STEP_FULL_BUDGET на fulfill (2026-06-22)

Контр-эксперимент: дать SYNC_STEP полный period-бюджет (`boundary_period ×
action_time` = 500ms A / 300ms B) вместо per-tick 80ms (0.8×exec_time_limit=100).
Тест гипотезы «SYNC budget-starved → дай бюджет → догонит STEP».

Команда:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners EPIBTX \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --env-sweep LORR_SYNC_STEP_FULL_BUDGET=0,1 \
  --parallel 2 --threads 16 --steps 10000
```
10000 тиков, real delay, p2×t16. STEP×{0,1} (1 = no-op для STEP → noise-check).

## Результаты (finished)
| config | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP (budget no-op) | **19155** / 19022 | **29408** / 29427 |
| SYNC_STEP (80ms) | 14991 | 25100 |
| **SYNC_STEP + FULL_BUDGET** | **9902 (−34% vs SYNC!)** | 24394 (−2.8%, шум) |

## Вердикт: РЫЧАГ ПРОВАЛИЛСЯ (делает хуже). Default-off, не включать.
- **A: full budget = катастрофа** (14991→9902). q4_q1_ratio=1.07 (≈flat-low:
  симуляция почти не прогрессирует), w=16.1M (vs 2.9M), total_actions=33.7M (vs
  9.7M) — раздуто вставками `move_all_wait`.
- **Причина — move_all_wait tax** (Simulator.cpp:127,146-155, unmodifiable):
  `next_command` > move_time_limit(100ms) → `while(diff>0){move_all_wait(1);
  diff−=100}`, `move_all_wait{timestep+=steps}` → синхронный solve 400ms СЪЕДАЕТ
  ~3 тика/boundary из бюджета 10000. STEP прячет solve в async-worker → per-tick
  next_command bounded → tax не платит.
- **Парадокс качества:** full budget ПОЧИНИЛ план (stuck 6.2%→0.02% на A — полный
  double-solve развёл заторы), НО throughput всё равно рухнул из-за tax. Т.е.
  budget-starvation реальна, но НЕ чинится бюджетом (synchronous tax > выигрыш).
- **B (budget non-binding, 63ms<80ms):** SYNC_FULL ≈ SYNC (шум) → подтверждает,
  что B-deficit (−16%) — НЕ бюджет, а качество (real-state myopia).

Вывод: budget-гипотеза РЕФУТИРОВАНА как fixable-рычаг. SYNC structurally не может
заюзать больший бюджет (synchronous tax). Единственный путь дать solver'у время
без tax — async (= STEP). Следующий тест: E2 `LORR_EPIBTX_ZERO_PREDICT` (async +
real-state, без tax) — отделяет «async спасает» от «predicted-state нужен».
