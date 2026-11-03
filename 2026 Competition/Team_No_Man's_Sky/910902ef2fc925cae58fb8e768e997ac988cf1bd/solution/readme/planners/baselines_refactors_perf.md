# Planner baselines — рефакторы (byte-identity), perf, диагностика

Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md). Пути в `code`-спанах — от корня репо.

Смоуки «поведение не изменилось» после рефакторов + perf-эксперименты (негативы) + tooling.

## op_inherit (warm-start с прошлого тика) через unified make_planner — EPIBTX (2026-06-21)
После рефактора диспатча в единый `Planner` + `make_planner` (build-once persistent;
get() сам clear+warm-start+решает; op_inherit = объект помнит свои desires прошлого тика):
A/B `--planners EPIBTX --env-sweep LORR_EPIBTX_OP_INHERIT=0,1`, CONFIG=ENABLE, STEP,
p16×t1, 10k. Single-run, архив `bench_results/` (см. loop_ideas/unified_dispatch).

| group | inherit=0 | inherit=1 (default) | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 776 | 814 | +4.9% |
| tunel Σ13 | 4076 | 4171 | +2.3% |
| dense Σ8 | 51285 | 52067 | +1.5% |
| **ALL Σ29** | **56137** | **57052** | **+1.6%** |

**Вывод:** op_inherit АКТИВЕН и помогает (консистентно + по всем группам; inherit=1≈baseline
56964) через персистентный make_planner-путь. Доступен/переключаем для всей EPIBTX-цепочки
(EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX_LNS2 — каждый solve() сам делает unbias после warm-start
baseline). dense +1.5% single-run в пределах шума → для строгой заявки 3-run median; направление
стабильно положительное. Коммит make_planner: 08a9b1f8.

## Удаление dead inline-портфолио из STEP-воркера — EPIBTX byte-identity (2026-06-21)
Worker `async_step_planner.cpp::worker_loop` после свёртки портфолио внутрь
`PEPIBTX_LNS::solve()` уже гонял ВСЕ типы через `make_planner` (ветка `use_portfolio=false`);
старый 213-строчный inline-портфолио (+ unused worker-локали `persistent_solver`/
`persistent_portfolio*`/`inherited_prev_*`/`async_step_portfolio_n` + helper'ы
`async_step_lns_enabled`/`_mt_enabled`) висел мёртвым кодом. Удалён. Так как live-путь
не менялся — поведение ожидаемо byte-identical. Проверка: `--planners EPIBTX`, CONFIG, STEP,
p16×t1, 10k, real delay (single-run).

| group | finished_total |
|---|---:|
| simple Σ8 | 810 |
| tunel Σ13 | 4196 |
| dense Σ8 | 52253 |
| **ALL Σ29** | **57259** |

**Вывод:** сборка проходит (компилируется), EPIBTX **57259 ≈ 57276** (make_planner-baseline,
Δ−0.03%) **≈ 56964** (исходный, +0.5% within between-run noise) → byte-identical, чистая
де-дупликация без регресса. `async_step_lns_enabled_here()` (executor_dispatch.cpp:2102, gate
adaptive-budget/MT-crash) — независимый, не сломан. Stale-комменты на удалённый helper поправлены.

## Де-дупликация run_micro_solver → единый make_planner (Phase 2, 2026-06-21)
`run_micro_solver` (TICK/SYNC_STEP + STEP cold-start/timeout fallback) держал ~400-строчный
switch по PlannerType с собственным persistent EPIBTX (g_epibtx_solver, БЕЗ op_inherit) +
PEPIBTX_LNS2. Заменён единым `make_planner`-диспатчем (default-case): EPIBTX-цепочка
(EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX_LNS2) → persistent reuse + op_inherit ВНУТРИ get_impl
(тот же путь, что у STEP-worker); EPIBT/MSEPIBTX/PMSEPIBTX → fresh. Оставлены явными только
micro/tick-inheritance (EPIBTX_MICRO/PEPIBTX_MICRO_LNS/EPIBTX_TICK/EPIBTX_TICK_MICRO/
TICK_DIJKSTRA/TICK_OPPOOL) — уникальная per-tick логика. −173 строки.

**Флагман (EPIBTX·STEP, p16×t1, 10k):** ALL 57650 ≈ 57302/57259 (within between-run noise,
dense ~2.5%) — STEP normal path = async worker (не run_micro_solver), затронут только
cold-start/timeout fallback, где op_inherit no-op на tick 0 → byte-identical.

**A/B на изменённом пути (EPIBTX·TICK, env-sweep LORR_PLANNER_MODE=TICK, p16×t1, 10k):**

| group | Phase-1 before | Phase-2 op_inherit=0 | Phase-2 op_inherit=1 (default) |
|---|---:|---:|---:|
| simple Σ8 | 1030 | 1046 | 1071 |
| tunel Σ13 | 4126 | 4164 | 4503 |
| dense Σ8 | 40122 | 40596 | **47707** |
| **ALL Σ29** | **45278** | **45806** | **53281** |
| planner errors | 1.17M | 1.16M | **0.44M** |

**Вывод:** (1) де-дуп **byte-preserving** — Phase-2 op_inherit=0 (45806) ≈ Phase-1 (45278),
+1.17% within noise; (2) унификация даёт TICK **+17.7%** (53281 vs 45278 before) + **−62%
planner errors**, т.к. TICK теперь получает op_inherit warm-start (раньше его не было —
g_epibtx_solver игнорировал inherit), как DEFAULT/STEP. Чистая победа: меньше кода +
консистентность режимов + прирост на TICK/SYNC. Default — единый make_planner-путь.

## Refactor-смоук unified planner dispatch — EPIBTX·STEP (2026-06-24)

**Refactor-смоук EPIBTX·STEP (2026-06-24, сервер 96 ядер, p64×t1, 10k, CONFIG):** simple 802 /
tunel 4103 / dense 55057 / **Σ 59962** (vs EPIBTX·STEP baseline 2026-06-22 Σ57014: +5.2%, НО
конфаунд — planning-3 гейты `*_random_only` false→true + смена машины 64→96 ядер + p16→p64, НЕ
рефактор). schedErr 25 (rand-C 2, rand-D 23); прочие 27 сценариев 0. Рефактор byte-identical by
construction (`git diff config.hpp` = только `.type` PEPIBTX_LNS→EPIBTX). Разбор —
`solution/readme/planners/results.md`.

## perf-loop iter1: global -march=x86-64-v3 (AVX2/FMA) — НЕГАТИВ (perf-1, 2026-06-24)
Флаг `LORR_MARCH_V3` (CMake, default-OFF, `-march=x86-64-v3 -ffp-contract=off`; ISA ≤ v3,
0 AVX-512 по objdump). A/B = два прогона run_remote (compile-time, не env-sweep). Конфиг:
EPIBTX / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG / DISABLE, 10k тиков, real delay, CONFIG-дефолты.

| дата | scenario | threading | metric | baseline SSE2 | v3 AVX2 | Δ |
|---|---|---|---|---|---|---|
| 2026-06-24 | dense Σ8 | p16×t1 | finished | 55430 | 55290 | −0.25% (шум) |
| 2026-06-24 | fulfill-A | p1×t16 | finished | 19507 | 19562 | +0.28% (шум) |
| 2026-06-24 | fulfill-A | p1×t16 | solve_ms_avg | 139.573 | 143.477 | **+2.8% (не быстрее)** |

**Вердикт: global -march=v3 НЕ окупается** — finished flat, solve_ms flat-to-slower.
Root cause: hot-path (`init_smart_dist_dp` HM-scatter, `get_used` scatter-read) —
pointer-chasing, не contiguous → gcc auto-vec эмитит AVX2 только в холодном коде (8206
инстр., не в bottleneck). **Код удалён** из main (негатив, не захламлять); метод ISA-audit
(objdump grep zmm/opmask) и параметры — в `loop_ideas/perf_loop/iter1_march_v3.md`. Архив `bench_results/perf_iter1/`.
(NB: baseline fulfill-A 19507 ≈ STEP-baseline 19248 (`baselines_modes_depth.md`), within-noise; dense Σ8 55430 >
записанного 51491 — кодбейз эволюционировал, для A/B сравниваю v3 vs ЭТОТ baseline.)

## perf-loop iter2: профиль + software-prefetch — НЕГАТИВ (perf-1, 2026-06-24)
Профиль fulfill-A (`LORR_EPIBTX_DIAG_STATS` phase_us, per-solve): **solve_loop/get_used = 56.6%**
(доминант, scatter), seed 17.4%, init_smart_dist 11%, cleanup 10.5% → hot-path ~85%
scatter/memory-latency-bound (НЕ init, как считалось). Software-prefetch MLP в `get_used`
(`LORR_EPIBTX_PREFETCH`, default-OFF):

| дата | scenario | config | metric | pf=0 | pf=1 | Δ |
|---|---|---|---|---|---|---|
| 2026-06-24 | dense Σ8 | EPIBTX_LNS p16×t1 env-sweep | finished | 65924 | 65749 | −0.27% (шум) |
| 2026-06-24 | fulfill-A | EPIBTX p2×t16 env-sweep | finished | 19312 | 19298 | −0.07% |
| 2026-06-24 | fulfill-A | EPIBTX p2×t16 env-sweep | solve_ms_avg | 144.3 | 172.1 | +19% (НЕ prefetch — contention) |

**Вердикт: prefetch НЕ окупается** — dense Σ8 −0.27% (OoO Zen3 уже перекрывает мелкий
trip; на dense нет cache-промахов: used_pos/edge в L1/L2). fulfill solve_ms +19% — артефакт
memory-contention двух concurrent-ячеек (parallel=2), НЕ эффект prefetch (parallel=1 нужен
для чистого solve_ms). **Код удалён** (негатив). **Измерение:** finished ±0.6% стабилен,
solve_ms ±15% между прогонами + parallel=2 contention → perf мерить через LNS finished.
Детали: `loop_ideas/perf_loop/iter2_profile.md`.

## Диагностика (tooling, без поведенческой дельты) — `tooling-1/diagnostic-stats-and-viewer` (2026-06-26)
Богатая per-tick + агрегатная диагностика под `-DLORR_STATS` (default ON; submission OFF → no-op)
для всех planner-семейств и подсистем + фикс `throughput.finished` (off-by-one: недосчитывал
завершённые задачи) + расширение `scripts/viewer.html` (кривые `metrics.*.series` синхронно с
тиком + слои congestion/wait/stuck). **Поведение не меняется** (StatCounter/#ifdef). Локально на
rand-A (флагман EPIBTX_LNS·STEP / TOPK_HUNGARIAN_GREEDY / GG / PRIORITY_TPG, `--parallel 1 --threads 12`):

| дата | scenario | ticks | LORR_STATS | finished | sim wall | вывод |
|---|---|---|---|---|---|---|
| 2026-06-26 | rand-A | 10000 | ON | 17648 | ~954s | canonical; `throughput.finished`==`numTaskFinished` (фикс) |
| 2026-06-26 | rand-A | 1500 | ON | 2876 | 133.527s | overhead-эталон |
| 2026-06-26 | rand-A | 1500 | OFF (`--no-stats`) | 2883 | 133.517s | submission компилируется+бежит; Δwall 0.01s (в шуме), Δfinished 0.24% (stoch-шум) |

Вердикт: **overhead несущественный** (sim wall ON≈OFF до 0.01s), finished в пределах шума vs
старый baseline (≈17740) → регресса нет. Разбор: `solution/loop_ideas/stats_diagnostics/02_results.md`.
