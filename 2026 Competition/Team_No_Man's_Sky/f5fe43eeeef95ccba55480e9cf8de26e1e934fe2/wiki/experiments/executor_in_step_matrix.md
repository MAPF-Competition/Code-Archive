# Experiment: Executor × PlannerMode {STEP, SYNC_STEP} × Map

> Сессия 2026-06-08. Вопрос: нужен ли вообще executor-policy (PRIORITY_TPG /
> LOOKAHEAD / …) в STEP и SYNC_STEP режимах, или планер уже отдаёт готовый план.

## Source

- `loop_ideas/executor_in_step/research_executor_in_step.md` — полный лог.
- CSV: `loop_ideas/executor_in_step/run_step_full_fixed.csv` (STEP),
  `run_syncstep_full.csv` (SYNC_STEP).
- Код: `solution/src/executor/executor_dispatch.cpp` (флаг
  `LORR_STEP_USE_EXECUTOR`, делегат в `Executor::next_command`).

## Setup

- Метрика: сумма finished tasks (1 полный прогон на режим).
- `scripts/run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 16
  --executors <...> --env-sweep LORR_STEP_USE_EXECUTOR=0,1` (+ `LORR_PLANNER_MODE=
  SYNC_STEP` для второй таблицы).
- Planner = EPIBTX(3) (kDefaults). `NONE` = `LORR_STEP_USE_EXECUTOR=0` (executor
  policy не вызывается; step-planner ставит «GO всем», конфликты ловит только
  `head_conflict_guard`). Остальные строки = `=1` + соответствующий `LORR_EXECUTOR`.
- Все executor'ы предварительно починены для безопасного вызова в STEP/SYNC_STEP
  (Rolling pnp bounds-guard, SMART ASSERT→graceful, per-tick clear+seed tpg; см.
  research-лог). DEFAULT-executor не поддержан (глобальный tpg + first_execution).

## Results

### STEP (finished tasks)
| executor | simple | tunel | dense | **ALL** | vs NONE |
|---|---:|---:|---:|---:|---:|
| **NONE** | 828 | 3845 | 26959 | **31632** | — |
| LOOKAHEAD | 165 | 3628 | 26754 | 30547 | −3.4% |
| CHAIN_PUSH | 93 | 2149 | 24264 | 26506 | −16.2% |
| MICRO | 177 | 2252 | 23577 | 26006 | −17.8% |
| ROLLING | 67 | 1888 | 23883 | 25838 | −18.3% |
| SMART | 116 | 1148 | 21912 | 23176 | −26.7% |
| PRIORITY_TPG | 103 | 931 | 20555 | 21589 | −31.7% |

### SYNC_STEP (finished tasks)
| executor | simple | tunel | dense | **ALL** | vs NONE |
|---|---:|---:|---:|---:|---:|
| **NONE** | 1070 | 4736 | 27431 | **33237** | — |
| LOOKAHEAD | 1079 | 4685 | 26717 | 32481 | −2.3% |
| PRIORITY_TPG | 1055 | 4642 | 25362 | 31059 | −6.6% |
| MICRO | 1068 | 4380 | 24844 | 30292 | −8.9% |
| SMART | 1034 | 4067 | 24136 | 29237 | −12.0% |
| CHAIN_PUSH | 1061 | 1845 | 14784 | 17690 | −46.8% |
| ROLLING | 1056 | 1058 | 11930 | 14044 | −57.7% |

## Finding

**`NONE` (executor выключен) — лучший в обоих режимах.** В STEP/SYNC_STEP планер
(EPIBTX) планирует **со всеми учётами сразу** — выдаёт согласованный бесконфликтный
horizon примитивов на depth шагов. Это позволяет применять **ровно тот план,
который отдал планер** (Simulator консьюмит horizon), а единственная нужная
executor-стадия — лёгкий `head_conflict_guard` (safety-net на рассинхрон
prediction/delay). Любой полноценный executor-policy поверх лишь **повторяет
координацию хуже** (1-шаговый lookahead vs полный horizon) и зря STOP'ает агентов.

Детали:
- **STEP бьёт по `simple`** у всех executor'ов (165 vs 828 NONE) — async-worker
  строит horizon на *predicted* состоянии, а executor решает GO/STOP по *actual*
  → prediction mismatch, особенно острый на малых картах. В SYNC_STEP (horizon
  синхронный на actual) `simple` ровный.
- **LOOKAHEAD** — наименее вредный (STEP −3.4%, SYNC −2.3%), но всё равно LOSS.
- **ROLLING/CHAIN_PUSH коллапсируют в SYNC_STEP** (−47/−58% на tunel+dense): их
  chain-push конфликтует с плотным sync-horizon.
- **SYNC_STEP NONE (33237) > STEP NONE (31632)** на +5% — это про сам режим, не
  про executor (ср. [planner_mode_matrix.md](planner_mode_matrix.md)).

**Вывод: flagman остаётся executor = NONE (в смысле «GO-всем + head_guard») для
STEP/SYNC_STEP. Executor-делегация — под флагом `LORR_STEP_USE_EXECUTOR`,
default OFF.**

## Follow-Up

- Prediction mismatch в STEP неустраним единообразно (RESYNC=1 → −99.5%, HOLD=1 →
  −3.2% net; size-based switch STEP→SYNC = гибрид, отвергнут). Убрать = sync.
- Открытый mode-вопрос (НЕ про executor): SYNC_STEP > STEP на simple+tunel+dense
  +5% — перепроверить STEP-edge на warehouse `fulfill-A/B/C` прежде чем менять
  flagman-mode целиком.
