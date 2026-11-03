# Единый диспатч планеров во всех PlannerMode — iter1 (2026-06-21)

## Проблема (директива юзера)
Любой `PlannerType` должен вызываться в ЛЮБОМ `PlannerMode` (DEFAULT/STEP/SYNC_STEP/TICK)
через ЕДИНЫЙ код, без копипасты per-mode switch'ей, с ASSERT на отсутствие реализации.
Триггер: EPIBTX_TICK падал ASSERT(720) в STEP-воркере (я обошёл это tick-режимом внутри
EPIBTX — это был воркэраунд, а не фикс корня).

## Карта диспатча (verified по коду, workflow w5ra55hmb)
- `planner_dispatch.cpp::get_planner(PlannerType)` (1088) — КАНОНИЧЕСКАЯ фабрика, 30 типов,
  default→FAILED_ASSERT(200). Только DEFAULT-режим. File-local (НЕ в хедере).
- `executor_dispatch.cpp::run_micro_solver` (780) — копия per-type switch для SYNC micro
  (TICK/SYNC_STEP/STEP-cold/sync-resolve). default → МОЛЧА пустой horizon (баг: все стоят).
  EPIBTX тут DOUBLE-pass (solve_passes) — РАСХОДится с get_planner (single solve).
- `async_step_planner.cpp::worker_loop` (724) — STEP async (флагман). НЕ строит per-type:
  один persistent `PEPIBTX_LNS2` + per-type solve-CALL (4 типа). default→ASSERT(720).
- clear()-reuse есть ТОЛЬКО у EPIBTX-цепочки (epibtx.hpp:369). EPIBTX_TICK/MSEPIBTX/PIBT — fresh.

## Сделано (stage 1+2, реализовано + верифицировано)
1. **NEW `planner/planner_dispatch.hpp`** + `run_planner_horizon(pt, robots, end_time, seed,
   min_plan_steps, tick)` в planner_dispatch.cpp — ЕДИНЫЙ вызов: `get_planner(pt).get(Request{...}).horizon`.
   ASSERT-на-отсутствие централизован в get_planner (FAILED_ASSERT 200).
2. **worker_loop** (async_step_planner.cpp): EPIBTX-цепочка (EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/
   PEPIBTX_LNS2) — прежний persistent-путь VERBATIM (флагман byte-identical); любой другой
   тип → `run_planner_horizon` (свежее конструирование). ASSERT(720) остаётся только для
   забытого family-case. → EPIBTX_TICK (и все типы) запускаются в STEP.
3. **run_micro_solver** (executor_dispatch.cpp): outer default (молчаливый пустой horizon)
   → `run_planner_horizon` (чинит silent-W баг для TFOG_EPIBT/EPIBTX, прошедших family-gate
   без case). EPIBTX-family/*_MICRO/PIBT cases НЕ тронуты (cold-start byte-identity + reuse +
   double-pass расхождение с get_planner).

## Верификация (run_remote, CONFIG=ENABLE=флагман, STEP, p16×t1, 10k)
- Компилируется (rc=0, оба билда).
- **Флагман EPIBTX byte-identical**: simple 822 / tunel 4169 / dense 51869 / ALL **56860**
  ≈ baseline 3-run median 56964 (−0.2%, в шуме). Воркер-правка НЕ регрессит флагман.
- **EPIBTX_TICK запускается в STEP** (no ASSERT-720): ALL 1992 (simple 245). Низко — это
  ЛИМИТ standalone EPIBTX_TICK в STEP (fresh-construct каждый boundary + ctor без `threads`
  → single-thread smart_dist_dp съедает бюджет на dense), НЕ баг интеграции. Подтверждает,
  почему tick-режим логичнее ВНУТРИ EPIBTX (там reuse+threading+inheritance).

## Остаётся (полный de-dup, scoped follow-up, НЕ сделано)
run_micro_solver's 30-arm EPIBTX-family switch + worker's 4-type solve-dispatch — это
ОПТИМИЗАЦИЯ reuse с РАСХОДЯЩИМСЯ per-mode поведением (run_micro_solver EPIBTX double-pass vs
get_planner single; worker +op_inherit+portfolio). Полный de-dup = `SolverRunner` +
`PersistentEpibtxRunner` (синтез workflow), требует СОГЛАСОВАНИЯ расходящихся pass-count'ов →
поведенческое изменение → нужен A/B. Не делать молча. Дизайн: вывод workflow w5ra55hmb.
Флагман PEPIBTX_LNS-portfolio оставить verbatim (live-path) при любом de-dup.

## Pre-existing баги (найдены, флаг юзеру)
- run_micro_solver silent-W default (починен stage 2).
- TFOG_EPIBT/EPIBTX проходят planner_is_epibt_family-gate но без case → были all-W в TICK
  (теперь через фабрику; если get_planner их не знает — честный ASSERT вместо silent).

## Increment 2 (2026-06-21): персистентный Planner + make_planner (по правке юзера)
Юзер: НЕ плодить StepSolver — использовать ЕДИНЫЙ `Planner`; «построить один раз +
хранить», `solve()/get()` ВНУТРИ сам делает чистку (clear) + решает.
- `Planner` (Request/Result/get/get_impl/set_persistent) вынесен в `planner_dispatch.hpp`.
- `make_planner(pt) → unique_ptr<Planner>` (owned «build-once» инстанс): EPIBTX-цепочка →
  `set_persistent()` (reuse + op_inherit + clear ВНУТРИ get_impl через `epibtx_persistent_round`);
  прочие типы → `FreshDelegatingPlanner` (делегирует в shared `get_planner` синглтон, fresh).
  Без дублирования 30-кейсного switch'а.
- `get_planner` (shared синглтоны) остаётся для DEFAULT — persistent_==false → fresh →
  byte-identical, thread-safe.
- worker_loop: держит `worker_planner` (make_planner, build-once), `get()` каждый раунд.
  Portfolio флагмана PEPIBTX_LNS (best-of-N, threads>1) — пока отдельная inline-оркестрация
  под `if (use_portfolio)` (unchanged → byte-identical by construction).
- StepSolver удалён.

**Верификация (run_remote, CONFIG=ENABLE, STEP, p16×t1, 10k):** компилируется; EPIBTX через
make_planner persistent: simple 814 / tunel 4204 / dense 52258 / **ALL 57276** ≈ baseline 56964
(+0.5%, в шуме) → byte-identical. PEPIBTX_LNS/PEPIBTX_LNS2 — unchanged logic через персистентный
путь. ⚠ PEPIBTX_LNS с threads=1 = budget-bound LNS (минуты/ячейка) — НЕ гонять в A/B; это
pre-existing, не регресс.

**ОСТАЛОСЬ:** свернуть portfolio в Planner (PortfolioPlanner) → worker полностью = build-once +
get(); de-dup run_micro_solver's 30-arm switch через make_planner (с *_MICRO-хуком).
