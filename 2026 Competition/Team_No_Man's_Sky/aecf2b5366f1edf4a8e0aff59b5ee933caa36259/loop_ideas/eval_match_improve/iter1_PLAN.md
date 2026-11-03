# Iter1 — финальный ранжированный sweep-план (maze/room, plain EPIBTX SYNC_STEP d3, eval-ticks)

Цель: поднять `finished` на maze-A/B + room-A/B. Все идеи env-gated, default-off, reversible, БЕЗ пересборки.
Ранг = impact × confidence / cost. Все имена флагов сверены `grep` по `solution/src/utils/config.cpp`.

Отброшено (не тестируем): DHM/Dijkstra ungate (no-op в SYNC_STEP — recompute живёт только в STEP async-воркере), planner op-shape knobs (momentum/terminal_facing/f_streak/gait — негатив на eval-ticks), dist_compress, active_nearest_fraction (track-гейт SCHEDULER → no-op на Combined), obj_uniform_power=1 (designed-negative на тесных maze/room), admission (митигатор WAIT сломан standalone), GG_ROOM_*/set_maze env (мёртвы — room грузит GG из файла), hindrance_tiebreak как «tiebreak» (на деле перекраивает primary sort-key → риск).

---

## 1. Scheduler anti-thrash core: ping-pong guard + min-hold cooldown  [ЗАПУСКАТЬ ПЕРВОЙ]
- **env_sweep:** `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD=0,1` × `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS=0,10,20,30`
- **scenario_groups:** both (room надёжнее, N=200; maze N=50 ±22%)
- **confidence:** 0.7
- **Верификация по коду:** pingpong деф false (config.hpp:3704, parse config.cpp:574), min_hold деф 0 (config.hpp:3701, parse config.cpp:571). Оба в BACKGROUND apply-pass (scheduler_dispatch.cpp:1112 / 1093), внешние гейты is_straple_scheduler+mode==BACKGROUND+enable_reassign — все выполнены на флагмане. НЕ track/map-гейчены. warehouse-margin и bg_guard_random на maze/room = no-op (map!=WAREHOUSE/RANDOM). Трекер (previous_task/assignment_age) наполняется безусловно на planner-track.
- **Ожидание:** reassign_rate↓ вне шума; бьёт крупнейшую измеренную боль (reassign 49-66%, room plan_err 26-46k); два ОРТОГОНАЛЬНЫХ механизма (осцилляция/время) vs уже-плоский switch-margin. НЕ трогает cost-objective (где op-shape провалились) → минимальный риск регресса.
- **Риск:** switch-margin (родственный guard) был near-flat по throughput → reassign% может быть симптомом, не горлышком. min_hold в ДЕЙСТВИЯХ (×action_cost): 20-30 тиков = room-A(ac3)~7-10 окон, maze-A/room-B(ac10)~2-3 окна; значение <action_cost пинит лишь 1 окно.
- **Follow-up:** поверх best добавить `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW=2,3` (деф 0, config.cpp:575).

## 2. Executor flow-gate: размягчить dist-приоритет в узких занятых клетках (maze chokepoints)
- **env_sweep:** `LORR_PRIORITY_TPG_FLOW_GATE=0,20,40,60`
- **scenario_groups:** maze-ab
- **confidence:** 0.55
- **Верификация по коду:** flow_gate_strength деф 0 (config.hpp:3812, parse config.cpp:621), early-return из compute_flow_attenuation если strength==0 (executor_priority_tpg_policy.cpp:594-598) → байт-в-байт off. Гейт degree(cell)≤2 — ТОПОЛОГИЧЕСКИЙ, НЕ map/track/random. compute_priorities крутится каждый tick в флагмане PRIORITY_TPG. maze = сплошь коридоры degree≤2 → адресно бьёт главную боль (congestion 68-69%) на уровне ИСПОЛНЕНИЯ (occupancy-aware, вне planner op-shape негатива).
- **Ожидание:** в загруженном узком проходе dist-приоритет слабеет на strength% → порядок к plan/id-order → меньше драки за клетку, ровнее дренаж очереди.
- **Риск:** свежий механизм, конверсия неизвестна; может лишь переставить приоритет без разрыва emergent-train. При плюсе уточнить degree{2,3}/radius{1,2}.

## 3. Executor near-goal completion bonus (room errand turnover)
- **env_sweep:** `LORR_PRIORITY_TPG_NEAR_GOAL_BONUS=0,50,100,200`
- **scenario_groups:** room-ab
- **confidence:** 0.5
- **Верификация по коду:** near_goal_bonus деф 0 (config.hpp:3827, parse config.cpp:632), near_goal_dist деф 3. Гейт executor_priority_tpg_policy.cpp:508 = bonus>0 && has_goal && dist≤near_goal_dist — чистый cfg.X>0, НЕТ map/track/random гейта, флагман PRIORITY_TPG. НЕ в списке негативов (тот про PLANNER op-shape, не executor priority-policy).
- **Ожидание:** быстрое завершение near-goal задач снимает часть reassign-churn у источника (завершённую задачу нечего переназначать) и разгружает потолок недоезжающих (room едет лишь 44-50%). Комплементарен flow-gate.
- **Риск:** boost может подрезать поток проезжающих в тесных room-дверях; держать near_goal_dist=3 первым.

## 4. obj_stuck_flatten_thr: точечный анти-паровозик (вес застрявшего хвоста → 1.0)
- **env_sweep:** `LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR=0,16,24,40`
- **scenario_groups:** both
- **confidence:** 0.5
- **Верификация по коду:** obj_stuck_flatten_thr деф 0 (config.hpp:3455, parse config.cpp:477), obj_stuck_flatten_random_only деф FALSE (config.hpp:3456) → fires на ВСЕХ картах вкл maze/room БЕЗ снятия гейтов (единственная planner-идея без ungate). Гейт epibtx.cpp:935 = thr>0 && (!random_only||RANDOM). Сигнал consec_wait_per_agent наполняется безусловно каждый solve (compute_deadlock_force_rotate, epibtx_solve.cpp:311). Меняет robot_power → влияет и на greedy build-order, и на LNS-objective Σ(progress·power) — прямой PIBT-push рычаг под «97% congestion эмерджентны из push».
- **Ожидание:** застрявший хвост получает вес 1.0 → LNS ценит его разблокировку → рвёт train, БЕЗ полного uniform-уплощения. maze finished↑ при thr 16-24.
- **Риск:** consec_wait в единицах SOLVE-вызовов (не тиков), при solve_passes=4 инкремент ×2-4/тик → порог грубый, брать с запасом. Механизм может не конвертироваться в throughput (урок task-53). thr=8 риск over-flatten (пропущен), 40≈no-op.

## 5. congestion_lambda EMA path-penalty (самый чистый — гейта нет вообще; λ МЕЛКАЯ)
- **env_sweep:** `LORR_EPIBTX_CONGESTION_LAMBDA=0,0.02,0.05,0.1,0.2`
- **scenario_groups:** both
- **confidence:** 0.4
- **Верификация по коду:** congestion_lambda деф 0.0 (config.hpp:3211, parse config.cpp:358), read epibtx_score.cpp:224 = `if(λ>0)` — ГЕЙТА НЕТ (ни map, ни random_only). Fill epibtx_solve.cpp:326 planner-side в solve(), stamp по g_epibtx_debug_tick, который двигается в SYNC (в STEP async-воркере — нет), а maze/room=SYNC_STEP → работает.
- **Ожидание:** мягкий global re-route от исторически загруженных клеток (реальный EMA проходов, не badness-эвристика).
- **Риск (КОРРЕКТНОСТЬ):** g_epibtx_congestion НЕ нормирован (+1/клетку/тик, decay 0.99 → steady-state ≈ visits·100 = сотни vs HM~десятки) → λ ДОЛЖНА быть крошечной, иначе раздавит HM-градиент; сигнал на грани шума. Аддитивная стоимость (тот же класс, что hindrance −25..−46%). Опц. `LORR_EPIBTX_CONGESTION_DECAY=0.9,0.95` уменьшить амплитуду. Тестировать после 1-4.

---

### Резерв (если 1-5 исчерпаны, не в первой волне)
- `LORR_EPIBTX_ROBOT_POWER_EXPONENT=2,3,4,5` (both) — деф 3.0 уже валидированный 3-run пик, низкий EV.
- `LORR_EPIBTX_INHERIT_BONUS=2,4,6,8,12` (room-ab) — план-инерция vs room plan_err; гнать ПОСЛЕ анти-thrash.
- `LORR_GG_VERTEX_DELAY=0,4,8,16` (both) — junction metering, единственный топо-пасс живой на room.
- `LORR_EPIBTX_F_EDGE_MASK_DENSE=51,31,15` (both) — reservation parallelism; +1.86% был на PEPIBTX_LNS, перепроверить.
- `LORR_PRIORITY_TPG_JAM_AVOID=0,20,50,100` (maze-ab) — executor jam-avoid, тестировать раздельно от momentum.
