# STEP vs SYNC_STEP на fulfill — EPIBTX и EPIBTX_LNS (2026-06-22)

Прямое сравнение planner mode **STEP** (async-воркер) vs **SYNC_STEP** (синхронный
на boundary) на warehouse-картах fulfill-A/B, для не-LNS EPIBTX и LNS-флагмана
EPIBTX_LNS. Все прогоны: 10000 тиков, реальный delay, depth 3, scheduler/exec/guid
= CONFIG, threading **`--parallel 2 --threads 16`**, budget = config-дефолт
(fulfill-A 5000ms / fulfill-B 900ms), `PULL_JSON=0`.

Сырьё + полные дампы метрик (~35 колонок на ячейку):
`bench_results/fulfill{A,B}_{epibtx,epibtxlns}_step_sync_20260622/` (CSV +
`full_metrics.md`). Реестр — [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).

## Матрица finished (8 ячеек)
| | EPX·STEP | EPX·SYNC | **LNS·STEP** | LNS·SYNC |
|---|--:|--:|--:|--:|
| **fulfill-A** (10000 аг) | 19248 | 13827 | **21419** | 13993 |
| **fulfill-B** (5000 аг) | 29540 | 25020 | **34546** | 26888 |

| сравнение | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP vs SYNC (EPIBTX) | **+39.2%** | **+18.1%** |
| STEP vs SYNC (EPIBTX_LNS) | **+53.1%** | **+28.5%** |
| LNS vs EPIBTX (STEP) | +11.3% | +16.9% |
| LNS vs EPIBTX (SYNC) | +1.2% | +7.5% |

## Выводы
1. **STEP выигрывает у SYNC_STEP во ВСЕХ конфигурациях.** Разрыв шире с LNS
   (A +39→+53%, B +18→+28%) и у́же с меньшим числом агентов.
2. **Глобальный максимум на fulfill = `EPIBTX_LNS·STEP`** (B 34546, A 21419).
   Рекомендация для fulfill: **EPIBTX_LNS·STEP**.
3. **LNS окупается всегда в STEP** (+11–17% над EPIBTX·STEP). В SYNC — только при
   меньшем N (A +1.2% → B +7.5%).
4. **Краша/OOM нет ни в одной из 8 ячеек** (включая рискованный SYNC·LNS с
   блокировкой 5000ms/boundary — `dead_tick≈0`). RAM ≤27/125GB.

## Почему STEP лучше (по полному дампу метрик — НЕ таймаут, НЕ executor-idle)
Разрыв — в **качестве плана**, не во времени:
- **Бюджет не лимитирует**: solver A=170ms (LNS 378ms) из 5000ms, B=63ms (LNS
  239ms) из 900ms → простаивает >70% бюджета. `dead_tick≈0`, `idle_agent_share`
  одинаков у STEP/SYNC → **executor НЕ голодает**.
- **SYNC застревает**: на fulfill-A `stuck_agent_pct_500t` **12.91% (SYNC) vs
  0.09% (STEP)**; везде ниже `motion_ratio` и выше `planner.wait_share` (планер
  чаще пасует в WAIT, не развёл затор). С меньшим N (fulfill-B) stuck падает
  (2.74% LNS·SYNC vs 9.09% на A) → SYNC приближается, но не обгоняет.
- **Гипотеза** (прямо не измерено — telemetry-пробел owned-инстанса, см.
  [`results_internals.md`](results_internals.md) / planner_metrics): async
  STEP-воркер крутит solver не блокируя executor и непрерывно разруливает заторы,
  синхронный SYNC получает меньше эффективного solve-времени → застревает.

## КОРРЕКЦИЯ (2026-06-22): «бюджет не лимитирует» — ОШИБКА доки, по коду
Утверждение выше «Бюджет не лимитирует ... из 5000ms/900ms» **спутало два разных
бюджета** (проверено по коду):
- `5000ms/900ms` = `plan_budget_ms` → CLI-флаг **`-t planCommTimeLimit`** = бюджет
  **planner-потока** (DEFAULT-режим). К executor-side SYNC отношения НЕ имеет.
- `exec_time_limit`, который реально приходит в `Executor::next_command` (а оттуда
  в `next_command_micro_planner`), = `simulator_time_limit` = CLI **`-a
  actionMoveTimeLimit`** = **100ms** (driver.cpp default; benchmark.py его не
  трогает). `env->action_time = 100ms`.

Реальные бюджеты solver'а на boundary (`executor_dispatch.cpp`):
- **SYNC**: `next_command_micro_planner:1189-1193` → `solver_ms = 0.8 × exec_time_limit
  = 0.8 × 100 = `**`80ms`**.
- **STEP worker**: `launch_async_step_solve_after_guard:3092` → `boundary_period ×
  action_time − 20` = **480ms (A, ac=5)** / **280ms (B, ac=3)**. Разрыв **6× / 3.5×**.

Измеренный EPIBTX double-solve (owned STEP-инстанс): **A 170ms, B 63ms**. На
fulfill-A 80ms НЕ покрывает даже один проход (~85ms) → SYNC отдаёт partial-план +
reject-guard (`:1286`, finish > 160ms → `solver_ok=false`) роняет stale staged.
Доковое «простаивает >70% бюджета» считало от planner-бюджета 5000ms, а не от
реальных 80ms → **вывод об отсутствии budget-лимита неверен.** Сам же ниже doc
гипотезирует «SYNC получает меньше solve-времени» — это и есть budget-гипотеза.

**SYNC ≈ TICK** (A 13584≈13452; B 24755≈24528) — оба real-state, оба с 80ms-бюджетом
per-tick → одинаково плохи. **SIM_SYNC** (planner, real-позиции, полный planner-бюджет
~98ms, [`results_step_lns.md`](results_step_lns.md) §SIM_SYNC) тоже −10% → predicted-state
несёт ценность сверх бюджета. Итог-гипотеза: deficit = budget-starvation (80ms режет
double-solve) + real-state myopia. Доли разделяет контр-эксперимент
`LORR_SYNC_STEP_FULL_BUDGET` (full period-бюджет для SYNC).

### E1 — LORR_SYNC_STEP_FULL_BUDGET: рычаг ПРОВАЛИЛСЯ (делает хуже)
Контр-эксперимент (2026-06-22, сырьё `bench_results/sync_fullbudget_e1_20260622/`):
SYNC получает полный period-бюджет (500ms A / 300ms B) вместо 80ms.

| config | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP | 19155 | 29408 |
| SYNC_STEP (80ms) | 14991 | 25100 |
| **SYNC + FULL_BUDGET** | **9902 (−34% vs SYNC)** | 24394 (−2.8%, шум) |

**Бюджет-гипотеза РЕФУТИРОВАНА как fixable-рычаг.** Полный бюджет ПОЧИНИЛ план
(stuck 6.2%→0.02% на A — double-solve развёл заторы), НО throughput рухнул:
q4_q1=1.07 (симуляция не прогрессирует), w=16.1M (vs 2.9M), total_actions=33.7M
(vs 9.7M). **Причина — move_all_wait tax** (`Simulator.cpp:127,146-155`,
unmodifiable): `next_command > move_time_limit(100ms)` → `while(diff>0){
move_all_wait(1); diff−=100 }`, `move_all_wait{ timestep += steps }` → синхронный
solve 400ms СЪЕДАЕТ ~3 тика/boundary из бюджета 10000. **STEP прячет solve в
async-worker'е** → per-tick `next_command` остаётся bounded → tax не платит. SYNC
structurally не может заюзать больший бюджет synchronously. Итог: budget-starvation
реальна (80ms режет double-solve), но НЕ чинится бюджетом — единственный способ
дать solver'у время без tax = async (= STEP). B (budget non-binding, 63ms<80ms):
FULL≈SYNC → B-deficit (−16%) = качество (real-state), не бюджет.

### E2 — LORR_EPIBTX_ZERO_PREDICT: predicted-state ПОДТВЕРЖДЁН как главная причина
async STEP-worker, планирующий от РЕАЛЬНОГО state (zero_predict), vs predicted STEP.
Убирает оба конфаунда SYNC: НЕТ move_all_wait tax (solve в фоне) + ПОЛНЫЙ budget
(480/280ms, double-solve досчитан). Сырьё `bench_results/sync_zeropredict_e2_20260622/`.

| config | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP (predicted) | 19135 | 29516 |
| STEP **zero_predict** (async real-state, full budget, no tax) | **12824 (−33%)** | **24683 (−16%)** |

**Real-state теряет −16%…−33% ДАЖE без budget-starvation и без tax.** На fulfill-B
(budget non-binding 63<80ms, tax=0) zero_predict 24683 ≈ SYNC-80ms 25100 — оба −16%
vs STEP. ⇒ **этот −16% — ЧИСТЫЙ вклад predicted-vs-real**, не бюджет, не tax,
не async. EPIBTX полагается на speculative forward-predict для reservation-
координации (резерв клеток «агент уедет → сосед займёт»); real-state-planning
близоруко (совпадает с SIM_SYNC −10% и SYNC≈TICK). solve_ms zero_predict 197/62ms
(полный double-solve) → дело НЕ в недосчёте.

## ИТОГ: почему SYNC < STEP на fulfill и можно ли починить
**Причина — КАЧЕСТВО плана (predicted-vs-real state), бюджет вторичен и нечиним.**
Все real-state режимы садятся в −16%…−34% (SYNC, TICK, SIM_SYNC, zero_predict) —
независимо от частоты пересчёта, бюджета, sync/async, tax. Только predicted-
committed STEP даёт 19135/29516.
- **Budget (Hyp 1):** реален, но ВТОРИЧЕН и НЕ fixable. 80ms режет double-solve
  (A stuck 6.2%); но больший synchronous budget backfire'ит (E1 −34%, move_all_wait
  tax). На fulfill-B budget вообще не binding.
- **Quality (Hyp 2):** ГЛАВНАЯ. Predicted forward-state нужен EPIBTX для speculative
  reservation; real-state теряет −16% (B, чисто) … −33% (A) даже async+full budget+no tax.
- **Рабочий рычаг для SYNC≥STEP: НЕ НАЙДЕН (доказанный негатив).** Synchronous
  execution structurally ограничен 100ms move_time_limit (tax), а real-state planning
  структурно хуже predicted независимо от бюджета. Лекарство = predicted-committed
  async = **STEP, текущий флагман**. Это подтверждает выбор STEP флагман-режимом для eval.

## Точка паритета по числу агентов
SYNC отстаёт от STEP: **−28% (10000 аг) → −15% (5000 аг) → ≈0 (≤1500 аг)** — на
мелких картах (simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D, см. [`results_mode_campaign.md`](results_mode_campaign.md))
SYNC_STEP ≈ STEP. То есть STEP-преимущество — феномен крупных congested-карт, что
и обосновывает выбор STEP флагман-режимом для eval.

## EPIBTX vs EPIBTX_LNS ВНУТРИ SYNC_STEP (2026-06-24, lns_debug-абляция)
Прямой A/B чистого `LORR_PLANNER_MODE=SYNC_STEP` (env-override гейта), 10000 тиков, real delay,
`--parallel 2 --threads 16`, CONFIG-флагман, depth=3, `LORR_LNS_DEBUG=1`. Вопрос: почему на больших
warehouse-картах EPIBTX_LNS не обгоняет EPIBTX в SYNC_STEP.

| Карта | агентов | budget_ms | EPIBTX | EPIBTX_LNS | Δ LNS |
|---|---|---|---|---|---|
| fulfill-A | 10000 | 5000 | **14223** | 13098 | **−7.9%** |
| fulfill-B | 5000 | 900 | 24429 | **26420** | **+8.2%** |

**Знак зависит от плотности агентов.** lns_debug-агрегаты (per-boundary, EPIBTX_LNS):
- fulfill-A: boundaries=2000, **LNS активен лишь 28%** (iters_avg 0.28, max 2) — один baseline solve
  на 10000 агентов исчерпывает budget; EPIBTX-путь крутит до `solve_passes=4` полных re-solve
  (без consider-гейта, sacrificial-friendly; LNS-путь solve_passes НЕ читает, `config.hpp:734`).
- fulfill-B: boundaries=3334, **LNS активен 100%** (iters_avg 3.37, max 8) — budget хватает.
- Оба: `wait_delta` ВСЕГДА ≤0 → LNS НИКОГДА не добавляет планируемый WAIT, только убирает.

**Механизм вреда на fulfill-A (CSV motion):** LNS жадно убирает план-WAIT (one-step score↑), но на
высокой congestion это раскоординирует флот — `stuck_500t` 3.5%→**17.9%** (×5), `motion_ratio`
0.46→0.40, агрегатный `planner.wait_share` 0.34→0.40 (план-wait вниз, реальные заторы вверх). На
fulfill-B (вдвое меньше агентов) та же жадность безвредна (stuck 1.9%) и окупается +8.2%.

**Опровергнуто данными:** ранняя гипотеза «LNS consider() откатывает sacrificial-ходы = добавляет
план-WAIT». lns_debug: wait_delta≤0 всегда. Вред — не от добавления ожидания, а от близорукой
per-agent оптимизации `cur_score` (Σ weighted progress-to-goal за depth=3), рассогласующей плотный
флот; baseline `build_impl` ходы не гейтит (`epibtx.cpp:1807`, sacrificial-friendly). orz/bos в этом
прогоне не трогали.
