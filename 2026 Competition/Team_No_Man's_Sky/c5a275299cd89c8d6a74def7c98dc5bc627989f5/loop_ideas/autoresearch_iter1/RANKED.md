# Autoresearch iter1 — ранжированный синтез (26 агентов, 19 находок, 13 подтверждено)

Мульти-агентный sweep (6 линз → adversarial verify по коду → synthesis).
Линз-файлы рядом: zp-autopsy / step-bugs / epibtx-ideas / scheduler-ideas /
fulfill-cheap / broad-bugs. Бенчи агенты не гоняли (только анализ кода+данных).

## Топ-кандидаты (по impact/effort, verified по коду)

1. **[idea] LORR_STEP_PERIOD {0,1,2} свип — 0 кода.** `step_boundary_period`
   (executor_dispatch.cpp:2914) — единая шкала consume/launch/predict/budget/wait;
   unset(=0) байт-в-байт флагман. iter6: fulfill-C 4437→p1 8326 (+87.6%, 95.8% от
   SYNC 8689, div 36%→1.08%), p2 6421 (+44.7%). period=1 — ОПТИМУМ, не period=2.
   Единственная дыра — регрессия на dense/large (НЕ замерена). **ДЕЙСТВУЮ: замер
   регрессии на simple/tunel/dense.** Если паритет → period=2 = бесплатный
   shippable +44.7% на fulfill. Риск на ac=3/5 large (budget=period*100-20 сжимается).
   → СТАТУС: бенч запущен (b7jgrq20n).

2. **[BUG confirmed] LORR_ASYNC_STEP_LNS default mismatch.** dispatch
   (executor_dispatch.cpp:2007) хардкодит `true` при unset; worker
   (async_step_planner.cpp:41) → `type==EPIBTX_LNS` = FALSE на флагмане (type=EPIBTX).
   Коммент :2003 «зеркалит worker» — ЛОЖЬ. Dispatch включает adaptive-budget controller
   + heartbeat, хотя worker гоняет double-pass EPIBTX (не LNS). Adaptive budget кормит
   local_deadline воркеру → гейтит и solve, и dijkstra pre-solve sub-budget. Фикс: 1
   строка (`type==EPIBTX_LNS`) + коммент. Throughput ~0, но чинит latent
   deadline-truncation + eval stderr noise. → next.

3. **[idea] CONGESTION_GREEDY zone-load в greedy-heap.** solve_greedy_heap
   (topk_hungarian_greedy_scheduler.cpp:812) пайчит из FROZEN dp (congestion-blind,
   ASSERT:839). Reference impl congestion_greedy_scheduler.cpp:148-206. Flag
   LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT default 0. Риск overhead@n=10000, magnitude
   на EPIBTX-флагмане непроверена. → prototype после #1.

4. **[idea] scheduler-DHM как RANDOM-only.** recompute_every=2/4 + finite max_targets
   + lambda{3,6,10} + 3-run median на dense. env-knobs уже вшиты. Default-off,
   RANDOM_ONLY-gated. → env-свип, low risk.

5. **[idea] adaptive STEP period latch** — НЕ строить, пока #1 не покажет регресс
   large. high risk/medium cost.

6. **[bug] стейл doc-комменты** config.hpp:618 (solve_passes '1'→факт 2), :1356
   (dijkstra rollback читается как default). Comment-only, 0 throughput.

## Отброшено (verify→rejected/dedup)
- zero-predict кластер — архитектурный dead-end (−38..−41% dense), keep default-off,
  не спасать (см. ../fulfill_c/iter7_results.md).
- DIV/REJ/smallmap гейты — потолок ~5957 < SYNC 8689, smallmap = forbidden size-dispatch.
- power_exponent — orz на S-track гоняет DEFAULT planner, этот EPIBTX-код там не живёт.

## План итераций
iter1: #1 period-свип (регрессия) → если паритет, ship period=2. Затем #2 (bug).
iter2+: #4 (DHM RANDOM свип), #3 (zone-load prototype) по результатам.
