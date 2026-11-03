# SYNC_STEP < STEP на fulfill — Phase 1 (механизм) + Phase 2 (данные)

Задача: почему SYNC_STEP проигрывает STEP на fulfill-A/B и можно ли починить.
Дата: 2026-06-22. Всё ниже — по КОДУ (file:line) и извлечённым цифрам.

## Phase 1 — механизм (file:line)

Диспатч режимов — `Executor::next_command` (`src/executor/executor_dispatch.cpp`):
- STEP → `next_command_step_planner` (:3392) + `launch_async_step_solve_after_guard`
  (:3062, вызывается из :4557 на boundary).
- SYNC_STEP → `next_command_sync_step_planner` (:3258) → `next_command_micro_planner`
  (:1169) синхронно в main-thread.
- TICK → `next_command_micro_planner` каждый тик (:4373).

Общий solver для всех трёх — `run_micro_solver` (:782): EPIBTX-семейство идёт через
`make_planner(pt)->get({robots, end_time, ...})` (default-case :1059-1069) — ТОТ ЖЕ
инстанс/код, что у STEP-worker'а. **Единственная разница режимов — `end_time`.**

### Бюджет (КЛЮЧ)
`exec_time_limit`, приходящий в `Executor::next_command`, = `simulator_time_limit`
= `-a actionMoveTimeLimit` (driver.cpp default **100ms**). benchmark.py его НЕ
переопределяет (только `-t planCommTimeLimit` = `plan_budget_ms` = 5000/900, это
бюджет PLANNER-потока в DEFAULT-режиме, не executor'а). `env->action_time = 100ms`
(подтверждено комментом launch_async: «295ms = ac(3)×at(100)−5» :3514).

- **SYNC**: `next_command_micro_planner` (:1189-1193): `safe=100`, `hm=10`,
  **`solver_ms = 100×0.8 = 80ms`**, `solver_end_time = now+80ms`.
- **STEP worker**: `launch_async` (:3092): `cap = boundary_period×action_time − 20`
  = **480ms (A, period=5)** / **280ms (B, period=3)**. deadline = now+budget.
- Разрыв бюджета **6× (A) / 3.5× (B)**.

EPIBTX делает double-solve (`solve()` дважды — 2-й проход рефайнит по reservation
1-го). `solve()` time-bounded (`get_now()>=end_time` :1739), на timeout вернёт
best-so-far (partial). Измеренный double-solve (owned STEP-инстанс): **A=170ms,
B=63ms** (full_metrics). → На A 80ms НЕ влезает даже в один проход (≈85ms) →
SYNC отдаёт partial/недокоординированный план. Плюс reject-guard (:1286):
`finished > solver_end_time + solver_ms` (=160ms на A) → solver_ok=false → staged
НЕ переписывается (stale plan).

### Состояние (real vs predicted)
- STEP планирует от forward-rolled PREDICTED state (`predict_states_after_action_cost_multitick`
  :2801): агенты прокатаны на period тиков, counter→0 (примитивы завершены),
  collision-resolved (head_conflict_guard + predict_resolve внутри). Чистый slate.
  Применяется через period (re-sync offset) — план «свежий» к моменту применения.
- SYNC планирует от РЕАЛЬНОГО `env->system_states` (:1249-1263), counter/current_action
  НЕ чистятся для EPIBTX (clean_state только для msepibtx, :1247) → mid-primitive
  агенты залочены primitive_lock, delayed → forced W. Применяется немедленно.

## Phase 2 — данные (fulfill, 10k тиков, real delay, p2×t16)

action_cost: A=5, B=3 (agentCounter из JSON; epibtx.calls 2000/3334 = 10000/period ✓).

| config (A) | finished | wait_share | motion_ratio | stuck_500t | errors |
|---|--:|--:|--:|--:|--:|
| EPIBTX·STEP | **19294** | 0.179 | 0.584 | 0.06% | 1.47M |
| EPIBTX·SYNC | 13584 | 0.367 | 0.422 | 16.4% | 1.10M |
| EPIBTX·TICK | 13452 | 0.369 | 0.420 | 15.5% | 1.10M |
| EPIBTX_LNS·STEP | **21420** | 0.235 | 0.550 | 0.65% | 1.68M |
| EPIBTX_LNS·SYNC | 13993 | 0.364 | 0.419 | 9.09% | 1.00M |

| config (B) | finished | wait_share | motion_ratio | stuck |
|---|--:|--:|--:|--:|
| EPIBTX·STEP | **29550** | 0.101 | 0.778 | 0% |
| EPIBTX·SYNC | 24755 | 0.168 | 0.699 | 0% |
| EPIBTX·TICK | 24528 | 0.170 | 0.682 | 0% |
| EPIBTX_LNS·STEP | **34546** | 0.129 | 0.794 | 0% |
| EPIBTX_LNS·SYNC | 26888 | 0.214 | 0.659 | 2.74% |

Дельта STEP→SYNC: A −30%, B −16%.

### Два независимых сигнала, тянущих в разные стороны
1. **Бюджет реален** (80ms vs 480/280ms) и старый вердикт doc'а («бюджет не
   лимитирует, 170ms из 5000») ОШИБОЧЕН — спутал planner `-t`-бюджет (5000) с
   executor-бюджетом SYNC (80ms); doc сам признаёт «solve-время SYNC не измерить».
2. **SYNC ≈ TICK** (A 13584≈13452; B 24755≈24528): real-state план одинаков и при
   per-tick, и при per-period пересчёте → частота/коммит не причина.
3. **SIM_SYNC** (results_step_lns.md:5-26): planner с РЕАЛЬНЫМИ позициями и полным
   planner-бюджетом (~98ms) ВСЁ РАВНО −10%/−8.6% vs predicted, errors −95%. →
   predicted-state имеет ценность сверх бюджета (speculative reservation).

Гипотеза: deficit = budget-starvation (80ms режет double-solve) + real-state
myopia (нет speculative reservation координации). Доля каждого — измеряет E1.

## move_all_wait tax (Simulator.cpp, unmodifiable) — КЛЮЧЕВОЙ нюанс
`Simulator::move` (:138-157): `diff = next_command_ms − move_time_limit(100)`;
`while(diff>0){ move_all_wait(1); diff−=100 }`. `move_all_wait(steps){ timestep+=steps }`
(:127) → **синхронный solve T ms СЪЕДАЕТ floor((T−1)/100) тиков из бюджета 10000**
(все агенты W). STEP прячет solve в фоновом worker'е (busy-wait до готовности ≈ solve_ms,
но это тот же tax) — однако SYNC платит tax на КАЖДОМ boundary на полный synchronous solve.

Следствие — разный режим бюджет-лимита на A и B:
- **fulfill-B**: double-solve 63ms < 80ms бюджета → SYNC УЖЕ досчитывает (НЕ starved),
  boundary-tick ~73ms < 100ms → tax = 0. ⇒ B-deficit (−16%) = **ЧИСТОЕ КАЧЕСТВО**
  (real-state myopia), бюджет ни при чём. SYNC_FULL_BUDGET на B не должен помочь.
- **fulfill-A**: double-solve 170ms > 80ms → starved (один проход не влезает). SYNC_FULL даёт
  400ms, но платит ~3 tax-тика/boundary. Бюджет-выигрыш vs tax — противонаправлены.

Это разделяет вклад: B изолирует quality (budget не бьёт), A = quality + budget-starvation.
async STEP структурно выигрывает: единственный способ дать solver'у >100ms без tax —
фоновый worker (worker всё равно ждётся, но STEP получает period×at окно и double-solve влезает).

## E1 — контр-эксперимент (запущен)
Флаг `LORR_SYNC_STEP_FULL_BUDGET=1` (default-off, :next_command_sync_step_planner):
SYNC получает `boundary_period × action_time` (500/300ms) вместо 80ms.
Sweep: LORR_PLANNER_MODE=STEP,SYNC_STEP × LORR_SYNC_STEP_FULL_BUDGET=0,1 на fulfill-A/B.
- SYNC(full)≈STEP → причина = бюджет (рычаг найден).
- SYNC(full) всё ещё ≪STEP → причина = real-state quality → E2 (predicted state).

## E1 РЕЗУЛЬТАТ (2026-06-22): рычаг ПРОВАЛИЛСЯ — бюджет НЕ fixable
| | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP | 19155 | 29408 |
| SYNC (80ms) | 14991 | 25100 |
| SYNC + FULL_BUDGET | **9902 (−34%)** | 24394 (−2.8% шум) |

- A: full budget = катастрофа. q4_q1=1.07 (sim не прогрессирует), w 2.9M→16.1M,
  totA 9.7M→33.7M — раздуто `move_all_wait`. НО stuck 6.2%→0.02% (план ПОЧИНЕН!).
- ⇒ Парадокс: budget-starvation реальна (полный double-solve развёл заторы), но НЕ
  чинится бюджетом — synchronous solve >100ms платит move_all_wait tax > выигрыша.
- B: FULL≈SYNC (budget не binding 63<80) → B-deficit = качество, не бюджет. ✓
- **Вывод**: budget РЕФУТИРОВАН. SYNC structurally не использует больший бюджет
  (tax). Единственный способ дать solver'у время без tax = async (=STEP).

## E2 (запущен): LORR_EPIBTX_ZERO_PREDICT — async + real-state, БЕЗ tax
STEP × ZERO_PREDICT={0,1}. Отделяет «async спасает (tax был всё)» от «predicted-state
нужен (real-state теряет даже async)»:
- zero_predict-STEP ≈ STEP → real-state OK при async+budget; fix SYNC = async-ify.
- zero_predict-STEP ≈ SYNC (хуже) → predicted-committed нужен; SYNC нечинимо без =STEP.

## E2 РЕЗУЛЬТАТ (2026-06-22): predicted-state = ГЛАВНАЯ причина
| | fulfill-A | fulfill-B |
|---|--:|--:|
| STEP (predicted) | 19135 | 29516 |
| STEP zero_predict (async real-state, full budget, no tax) | 12824 (−33%) | 24683 (−16%) |

- Real-state теряет −16%…−33% ДАЖE async+full budget+no tax (solve_ms 197/62 = double-solve досчитан).
- fulfill-B чисто: zero_predict-B 24683 ≈ SYNC-80ms-B 25100 → −16% = ПУРЕ predicted-vs-real
  (budget non-binding, tax=0). ⇒ **Hyp 2 (quality) ПОДТВЕРЖДЕНА как главная.**
- zero_predict-A 12824 < SYNC-80ms-A 14991 (re-sync handoff патчит в W), но обе ≪ STEP.

## ФИНАЛЬНЫЙ ВЫВОД
Причина SYNC<STEP на fulfill = predicted-vs-real **качество плана**; бюджет вторичен
и нечиним (E1 backfire от move_all_wait tax). Все real-state режимы (SYNC/TICK/
SIM_SYNC/zero_predict) = −16%…−34%; predicted-committed STEP = единственный, кто
держит throughput. EPIBTX нужен speculative forward-predict для reservation-coord.
**Рабочий рычаг SYNC≥STEP НЕ найден — доказанный негатив.** Лекарство = STEP (флагман).
Ветка planning-1, статус: отрицательный.
