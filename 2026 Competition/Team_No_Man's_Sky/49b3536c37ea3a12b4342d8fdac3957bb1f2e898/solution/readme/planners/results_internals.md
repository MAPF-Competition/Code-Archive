# Solver-внутренности: per-tick reservation + унификация диспатча планеров

> Вынесено из [`results.md`](results.md) (раздел разросся). Индекс и краткие итоги — там.

## EPIBTX per-tick reservation (`reservation_mode` 0 vs 1) — 2026-06-21

**Идея (todo.md #6):** EPIBTX резервирует ресурсы по op-DEPTH (`used_pos(pos,depth)`),
один reservation на всё окно действия. Per-TICK режим раскладывает резервирование
по тикам (`used_pos(pos,tick)`, tick∈[0, depth×action_cost), action_cost=max
primitive_duration) — теоретически больше параллелизма (поток через bottleneck в
разные тики). Семантика портирована из standalone `EPIBTX_TICK` (который НЕ
STEP-интегрирован → ASSERT(720) во флагмане; нет clear/inheritance/solve_passes).
Реализовано как режим ВНУТРИ EPIBTX под `EpibtxConfig::reservation_mode` (env
`LORR_EPIBTX_RESERVATION_MODE`, default **0**=per-depth, byte-identical флагман):
`for_each_tick_reservation` хелпер + tick-ветки в get_used/add_path/remove_path/
init_seed_desires/clear/init_used_pos_edge_and_order; ctor force-off
multi_conflict/bargaining (depth-индексный undo-журнал); pepibtx_lns2 solve_mt
fallback. clear() в tick делает полный re-init (action_cost = per-tick state, 0 для
FREE, меняется boundary-to-boundary).

**Команда:** `./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1
--parallel 16 --planners EPIBTX --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1`
(scheduler/executor/guidance = **CONFIG** = TOPK_HG·BG / PRIORITY_TPG / **GG ENABLE**,
10000 тиков, p16×t1, реальный pDelay). 3-run median (per-cell),
`bench_results/epibtx_tick_iter1_enable_20260621/run{1,2,3}/`.

| group | mode0 (depth, =baseline) | mode1 (tick) | Δ% |
|-------|---:|---:|---:|
| simple Σ8 | 818 | 812 | −0.7% |
| tunel Σ13 | 4178 | 4166 | −0.3% |
| **maze-A/B+room-A/B+rand-A/B/C/D Σ8** | **51968** | **52248** | +0.5% |
| ALL Σ29 | 56964 | 57226 | +0.5% |

**Вердикт: НЕЙТРАЛ** (всё в ±0.7%, внутри ~2.5% between-run шума). mode0 maze-A/B+room-A/B+rand-A/B/C/D median
51968 ≈ depth-sweep baseline 51491 → byte-identical correctness-gate пройден. Прогон
single-run давал ложный «tunel +7.7%» из-за одной ячейки tunnel-24 (mode0 [95,268,268]
— один near-deadlock; median=268 → 0%); 3-run median его убрал.

**Почему не работает (по данным):** safe over-reservation (prev держится на всём окне
действия — необходима против ActionModel sweep-collision; EPIBTX_TICK откатывал
сокращение Δ_0 = −40%) убивает потоковость; а фиксированный op-pool не может
эксплуатировать освобождённые tick-слоты. Это ровно то, на что указывал todo.md:
granularity резервации НЕ рычаг; новизна = **A\*-fork** (вариант 1: per-agent
SIPP-поиск пути в per-tick reservation table вместо op-pool — снимает op-pool
ограничение). Op-pool tick fork (вариант 2) = нейтрал, оставлен default-off как
foundation для A*-fork.

⚠ **Доки-баг (по ходу):** kDefault guidance = **ENABLE** (config.hpp:1782), не DISABLE
как пишут `/test`/run_remote.md «= флагман CONFIG». `--guidances DISABLE` даёт maze-A/B+room-A/B+rand-A/B/C/D
~43k vs CONFIG(ENABLE) ~52k. Флагман тестировать БЕЗ `--guidances`.

---

## Унификация диспатча планеров (2026-06-21)

Цель — «любой PlannerType вызывается в любом PlannerMode через ЕДИНЫЙ код, без
копипасты, ASSERT на отсутствие реализации». Базовый класс `Planner` (Request→Result
через `get()/get_impl`) в `planner/planner_dispatch.hpp`; два пути: `get_planner(pt)`
(shared singleton, fresh, DEFAULT) и `make_planner(pt)` (owned persistent build-once,
STEP/micro). EPIBTX-цепочка persistent = `epibtx_persistent_round` (clear-reuse +
double-pass + op_inherit warm-start).

**Phase 1 (коммит df85e813):** async STEP-worker хардкодил `Request.min_plan_steps=1`
→ MSEPIBTX-семейство в STEP планировало depth=1 (DEFAULT/TICK дают `compute_min_plan_steps`).
Прокинут через `launch()`. EPIBTX-семейство (флагман) параметр игнорирует (depth op-based)
→ byte-identical. + 2 stale-коммента. ⚠ `PlannerDispatchMetrics`/`active_planner_metrics`
НЕ мёртвый — читается `src/motion_metrics.cpp:533` (planner.dispatch.* колонки).

**Phase 2 — де-дуп `run_micro_solver` (коммит — этот):** ~400-строчный per-type switch
(+ свой `g_epibtx_solver` БЕЗ op_inherit + `g_pepibtx_lns2_solver`) заменён единым
`make_planner`-диспатчем (default-case). EPIBTX-цепочка → persistent + op_inherit;
EPIBT/MSEPIBTX/PMSEPIBTX → fresh. Явными остались micro/tick-inheritance (EPIBTX_MICRO/
PEPIBTX_MICRO_LNS/EPIBTX_TICK/EPIBTX_TICK_MICRO/TICK_DIJKSTRA/TICK_OPPOOL — уникальная
per-tick логика). −173 строки. `run_micro_solver` = TICK + SYNC_STEP + STEP
cold-start/timeout fallback.

Бенч `--planners EPIBTX --parallel 16 --threads 1 --steps 10000`, реальный pDelay.
Флагман EPIBTX·STEP **57650 ≈ 57302** (within noise — STEP normal path = async worker,
не run_micro_solver; fallback op_inherit no-op на tick 0). A/B на изменённом пути
(`--env-sweep LORR_PLANNER_MODE=TICK`):

| group | Phase-1 before | op_inherit=0 | **op_inherit=1 (default)** |
|---|---:|---:|---:|
| simple Σ8 | 1030 | 1046 | 1071 |
| tunel Σ13 | 4126 | 4164 | 4503 |
| maze-A/B+room-A/B+rand-A/B/C/D Σ8 | 40122 | 40596 | **47707** |
| **ALL Σ29** | **45278** | 45806 | **53281** |
| planner errors | 1.17M | 1.16M | **0.44M** |

**Вердикт — работает (чистая победа).** Де-дуп byte-preserving (op_inherit=0 ≈ before,
+1.17% noise); унификация даёт TICK **+17.7%** (53281 vs 45278) + **−62% planner errors**
— TICK теперь получает op_inherit warm-start, которого не было (старый g_epibtx_solver
его игнорировал), как DEFAULT/STEP. Меньше кода + консистентность режимов + прирост на
TICK/SYNC. Default — единый make_planner-путь.

---
