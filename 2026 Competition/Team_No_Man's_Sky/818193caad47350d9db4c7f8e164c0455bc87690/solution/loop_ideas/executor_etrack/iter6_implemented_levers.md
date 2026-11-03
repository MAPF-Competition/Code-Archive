# Iter6 — реализованные executor-рычаги (default-off, ждут серверного A/B)

> Все под env-флагами, OFF по умолчанию (byte-identical). Ветка
> `execution-2/predicted-states-calibration`. Тест — в РЕАЛЬНОМ E-track-фрейме
> (`--planners DEFAULT --schedulers DEFAULT --guidances DISABLE --executors
> PRIORITY_TPG --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep
> LORR_SCHEDULER_MODE=DEFAULT`) на fulfill-A/B + rand-A (регресс-чек).
> baseline = всё OFF = #42.

## Реализовано

| # | рычаг | env-флаг (вкл) | дефолт | где в коде | гипотеза |
|---|---|---|---|---|---|
| 1 | **Flow-gate** degree-gated softening | `LORR_PRIORITY_TPG_FLOW_GATE=1..100` (+`_FLOW_DEGREE`=2 `_FLOW_RADIUS`=1 `_FLOW_OCC_CAP`=4) | 0 (OFF) | `cell_degree_cache`, `compute_flow_attenuation`, `compute_priorities` attenuation | в узких структурных зонах ослабить near-goal-first → сохранить TFOG aisle-flow (приз −0.42) |
| 2 | **Conditional-flow** pass-through вне конфликта | `LORR_PRIORITY_TPG_COND_FLOW=1..100` (+опц. `_COND_FLOW_DEGREE=2` гейт по узким клеткам — снижает rand-регресс) | 0 (OFF) | `compute_flow_attenuation` (cond ветка) | если next_loc свободен — идти в plan-order, priority только в заторе |
| 3 | **Predicted-states calibration** | `LORR_EXECUTOR_PREDICT_HORIZON=N` | 0 (OFF) | `predict_horizon_value`, `project_states_along_plan` | честная forward-projection позиции для планера (pos_miss 50-90% → меньше) |
| 4 | **Conservative append** (empty_staged) | `LORR_EXECUTOR_CONSERVATIVE_APPEND=N` | 0 (OFF) | staging cap, `conservative_append_value` | append realistic+1 вместо window → меньше MCP-trim в 0 (45% empty_staged) |
| 5 | **EXEC-16 blocked-cap** | `LORR_PRIORITY_TPG_BLOCKED_CAP=N` | 0 (OFF/unbounded) | `compute_priorities` age-член | cap blocked_count → анти-инфляция age у долго-стоящих |
| 6 | **EXEC-17 orient-bonus** | `LORR_PRIORITY_TPG_ORIENT_BONUS=N` | 0 (OFF) | `compute_priorities` (orient) | бонус если orientation → цель (по доминантной оси) |
| 7 | **EXEC-37 conditional-delay** | `LORR_PRIORITY_TPG_COND_DELAY=1` | false (OFF) | `compute_priorities` delay-член | delay-penalty только если next_loc занят |
| 8 | **EXEC-10 trim_mode=4 keep-one** | `LORR_EXECUTOR_TRIM_MODE=4` | 0 (OFF) | trim switch | держать ≥1 действие НОВОГО плана (не stale prev как mode1=−48%) |
| 9 | **EXEC-25 early MCP abort** | `LORR_EXECUTOR_MCP_EARLY_ABORT=1` | OFF | MCP subtick loop | 2 субтика без прогресса → прервать (все застряли) |
| 10 | **BT-4 conservative predict для застрявших** | `LORR_EXECUTOR_PREDICT_BLOCKED_REAL=N` | 0 (OFF) | predicted finalize | blocked≥N → планеру реальная позиция (перепланирует раньше; «середина» между proj и zero-predict −98%) |
| 11 | **BT-2/3 adaptive max_passes** | `LORR_PRIORITY_TPG_ADAPTIVE_PASSES=N` (+`_ADAPTIVE_THRESH`=40) | 0 (OFF) | next_command fixpoint | при заторе (доля агентов в узких клетках ≥ thr%) +N passes на тик; локальный, не глобальный бамп (тот регрессил fulfill-B) |
| 12 | **L4 degree-gated swap-check** | `LORR_PRIORITY_TPG_SWAP_DEGREE=N` | 0 (OFF) | next_command fixpoint | head-on swap-detection только на узких клетках (degree≤N); global swap давал −3% на open |
| 13 | **near-goal bonus** | `LORR_PRIORITY_TPG_NEAR_GOAL_BONUS=N` (+`_NEAR_GOAL_DIST`=3) | 0 (OFF) | compute_priorities | резкий бонус агентам у цели (dist≤K) → быстрее доставляют |
| 14 | **EXEC-20 re-promote stopped** | `LORR_PRIORITY_TPG_REPROMOTE=1` | OFF | next_command fixpoint | между passes поднять не-done агентов в начало order (второй шанс) |
| 15 | **L3 per-agent congestion window** | `LORR_PRIORITY_TPG_CONGESTION_WINDOW=N` | 0 (OFF) | staging | агенты в узких клетках стейджат ≤N новых действий (меньше стейла в проходах) |
| 16 | **density-adaptive softening** | `LORR_PRIORITY_TPG_DENSITY_SOFTEN=1..100` (+`_DENSITY_THRESH`=100‰) | 0 (OFF) | next_command attenuation | глобальный floor ослабления dist при плотности ≥ порога (orz/bos-класс) |
| 17 | **momentum bonus** | `LORR_PRIORITY_TPG_MOMENTUM_BONUS=N` | 0 (OFF) | compute_priorities | агенты в потоке (blocked==0, FW) — бонус непрерывности (анти-stop-start; антагонист age) |
| 18 | **jam-avoidance** | `LORR_PRIORITY_TPG_JAM_AVOID=N` (+`_JAM_THRESH`=5) | 0 (OFF) | compute_priorities | впереди застрявший (blocked≥thr) → понизить приоритет (не лезть в затор) |
| 19 | **dead-end avoidance** | `LORR_PRIORITY_TPG_DEADEND=N` | 0 (OFF) | compute_priorities | вход FW в тупик (degree≤1), не цель → penalty (не загонять себя в угол) |
| 20 | **lookahead-occupancy** | `LORR_PRIORITY_TPG_LOOKAHEAD_PEN=N` (+`_LOOKAHEAD_CELLS`=3) | 0 (OFF) | compute_priorities | penalty за агентов в N клетках впереди по курсу (анти-затор-впереди, шире jam) |
| 21 | **anti-oscillation** | `LORR_PRIORITY_TPG_OSC_PENALTY=N` | 0 (OFF) | next_command (2-tick history) | вернулся в клетку 2-тиковой давности (A→B→A) → penalty (разрыв livelock); единств. рычаг про осцилляцию |

## Тест-план (когда юзер разрешит сервер)
- **Каждый рычаг — отдельный on/off A/B** на fulfill-A/B (+ rand-A регресс-чек), p2×t16.
- Свипать ключевой параметр: flow-gate strength {30,60,100}, cond-flow {50,100}, predict-horizon {2,3,5},
  conservative-append {2,3}, blocked-cap {30,50}, orient-bonus {5,20}, trim_mode=4.
- Порог сигнала >2.5% single-run ИЛИ 2-run среднее. baseline=OFF=#42.
- Адверсариальный фокус: не сломать rand-A edge (flow-gate/cond-flow должны быть ~no-op на open).

## Тест-пресеты (комбо рычагов для синергии — гонять как отдельные ячейки)
Каждый пресет = набор env-флагов, бьющий конкретную гипотезу. baseline = всё OFF = #42.
Сначала **single-lever sweeps** (изолировать эффект каждого), потом **комбо** (синергия).

- **P1 warehouse-flow** (главный приз −0.42): `FLOW_GATE=60 COND_FLOW=50` → ослабить near-goal в aisle.
  Сильнее: `+ADAPTIVE_PASSES=2 +CONGESTION_WINDOW=2`. Цель: fulfill-A/B↑ без rand-A↓.
- **P2 plan-quality**: `PREDICT_HORIZON=2` (затем 3) ± `PREDICT_BLOCKED_REAL=20`. Цель: меньше pos_miss.
- **P3 empty_staged**: `CONSERVATIVE_APPEND=2` ± `TRIM_MODE=4`. Цель: меньше STOP'ов на open.
- **P4 priority-tune**: `BLOCKED_CAP=50 / ORIENT_BONUS=20 / NEAR_GOAL_BONUS=500 / MOMENTUM_BONUS=300` —
  по одному, потом лучшие вместе.
- **P5 structured-global** (orz/bos): `DENSITY_SOFTEN=50 DENSITY_THRESH=80` ± `SWAP_DEGREE=2`.
- **P6 fixpoint**: `REPROMOTE=1`, `ADAPTIVE_PASSES=2`, `MCP_EARLY_ABORT=1` — по одному.

## Статус
- **17 рычагов** (18 env-полей) реализованы, default-OFF, byte-identical. 4 агент-ревью пройдено
  (per-batch + холистический compile-sanity): 1 реальный баг (L3 resize overflow) пойман+исправлен;
  field-order/includes/cross-lever взаимодействия чистые.
- НЕ реализовано (с причиной): EXEC-23 fast-exit (дублирует #2 conditional), EXEC-01 fixpoint-timeout
  (дублирует max_passes guard), EXEC-27 rotation-out (moot — non-FW front уже GO), EXEC-15 staged-gradient
  (logic error: staged_left=далеко от цели), anti-oscillation EXEC-39 (research low-value + false-positive
  риск), open-window-extension (риск нарушить predicted≈staged invariant), flow-gate-in-MCP (stale-signal,
  дублирует #1 через слабый канал).
