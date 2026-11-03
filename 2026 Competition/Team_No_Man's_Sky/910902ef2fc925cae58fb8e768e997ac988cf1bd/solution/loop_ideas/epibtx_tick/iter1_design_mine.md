# iter1 — per-tick reservation inside EPIBTX (my independent design, to cross-check vs workflow synthesis)

Дата: 2026-06-21. Цель: режим резервации ресурсов по ТИКАМ внутри EPIBTX под флагом
(default-off, byte-identical), чтобы юзать всю машинерию флагмана (STEP worker, clear/reuse,
op_inherit, solve_passes, snapshot). A/B на simple/tunel/dense p16×t1 vs baseline EPIBTX.

## Почему режим внутри EPIBTX, а не standalone EPIBTX_TICK
- `async_step_planner.cpp` worker_loop обрабатывает только EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/
  PEPIBTX_LNS2 → `default` ASSERT(720). EPIBTX_TICK упадёт в STEP (флагман).
- У EPIBTX_TICK нет clear()/reuse, op_inherit, solve_passes, multi_conflict, snapshot.
- Правило проекта: один flagship, гейт флагом, не map-type dispatch.

## Config
- `EpibtxConfig::reservation_mode` (uint32_t, default 0). 0 = per-depth/step (тек.), 1 = per-tick
  (op-pool fork). Резерв 2 под будущий A*-fork. config.hpp:348-район; env
  `LORR_EPIBTX_RESERVATION_MODE` через `parse_nonneg_uint_env` (config.cpp ~291+); kDefaults.

## EPIBTX members (epibtx.hpp)
- `uint32_t reservation_mode_ = 0;` (кэш из config в обоих ctor, рядом с multi_conflict_enabled_).
- `uint32_t action_cost_ = 1;`, `uint32_t time_slots_ = 0;`.
- `[[nodiscard]] uint32_t infer_action_cost() const;` (порт из epibtx_tick.cpp:95 — max primitive_duration, >=1).
- private шаблон-хелпер `for_each_tick_reservation(r, desired, VertexFn, EdgeFn)` — порт free-функции
  epibtx_tick.cpp:127 (F: prev на [base,base+Δ-2], next на base+Δ-1, edges на base+Δ-1; Δ=1 degenerate;
  R/C/W: prev на [base,base+Δ-1]; base=d*action_cost_; guard last_slot<time_slots_).

## Точки правки (всё mode 0 = байт-в-байт; ветка только при mode==1)
1. **get_used** (533): после старта `if (reservation_mode_==1) return get_used_tick(r);` — обход по
   for_each_tick_reservation, та же логика -1/-2 (один/несколько разных owner'ов).
2. **add_path** (1263): после 2 ASSERT'ов — `if (reservation_mode_==1){ add_path_tick(r); update_score(r,desires[r],+1); return; }`.
   Tick-версия ASSERT'ит slot==-1 (инвариант 315/317).
3. **remove_path** (1323): после 2 ASSERT'ов — `if (reservation_mode_==1){ remove_path_tick(r); update_score(r,desires[r],-1); return; }`.
   ASSERT slot==r (321/323).
4. **init_used_pos_edge_and_order** (2333): `if(mode==1){action_cost_=infer; time_slots_=depth*action_cost_;
   assign_shape_fill(.., time_slots_, vacant);} else {…depth… как было}`.
5. **clear()** (2739): tick-режим — action_cost меняется от тика к тику → НЕ cleanup, а полный re-init:
   - обернуть `cleanup_used_via_prev_paths()` в `if (reservation_mode_!=1)`;
   - заменить одиночный `recompute_order_and_power()` (2810) на
     `if(mode==1){init_used_pos_edge_and_order();} else {recompute_order_and_power();}`.
   На малых картах полный fill дёшев (map_size × ≤depth*10).
6. **init_seed_desires** (2346): Pass1/Pass2 идут через get_used/add_path (уже mode-aware ✓). НО
   2 лямбды пишут used_pos(..,depth) напрямую → сделать mode-aware:
   - `reserve_skipped_full`: tick force-or-skip (порт epibtx_tick.cpp:422 reserve_skipped_full).
   - `reserve_stuck_in_primitive_F`: в tick — те же ресурсы (curr+next+edges6) на ВСЕХ тиках [0,time_slots).
     ⚠ только если `enable_delay_handling` (проверить default; вероятно off во флагмане).
7. **cleanup_used_via_prev_paths** (2250): в tick не вызывается (см. clear) → не трогаем.

## Hard questions (мои ответы)
- **multi_conflict**: depth-индексное журналирование (journal_used_pos/edge, collect_conflicts,
  build_multi_conflict) НЕсовместимо с tick-слотами. multi_conflict default-OFF. → в ctor при mode==1
  форсить `multi_conflict_enabled_=false` (и bargaining), задокументировать. Флагман не затронут.
- **action_cost меняется по тикам** → tick-режим clear() = полный re-init (см. п.5), не cleanup.
- **byte-identical off**: все ветки гейтнуты `reservation_mode_==1`; mode 0 пути нетронуты;
  time_slots_/action_cost_ не используются при mode 0.
- **memory**: time_slots = depth×action_cost (×~3-10 cols). simple/tunel/dense малы → ок. (iron вне scope.)
- **snapshot/inheritance**: общие (get_desires/get_action_horizon/score) — без изменений, работают.

## Scope iteration 1
op-pool fork (вариант 2 из TODO) — переиспользует пул операций, меняет только индексацию резервации.
A*-fork (вариант 1) — отдельный больший планер, отложить до подтверждения, что tick-модель полезна.

## A/B
`./scripts/run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 16 \
   --planners EPIBTX --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1`
within-run (off-ячейка mode=0 в том же прогоне гасит between-run шум). Вердикт по finished:
dense Σ8 / tunel Σ13 / simple Σ8 vs mode=0. Порог: dense <2.5% single-run = шум → ≥3-run если близко.
Baseline: EPIBTX d3 simple812/tunel4189/dense51491 (BENCHMARK_BASELINES.md 2026-06-20).
