# Scheduler baselines

Эталоны и A/B scheduler-экспериментов. Методология, шум и расшифровка «CONFIG» —
[`../baselines.md`](../baselines.md); подробные разборы — [`results.md`](results.md). Пути в `code`-спанах — от корня репо.

## LNS scheduler — dense Σ8 (objective/full_budget тюнинг, 2026-06-18)
threading: `--parallel 16 --threads 1` (мелкие карты). dense = maze-A/B + room-A/B + rand-A/B/C/D,
10000 тиков, реальный pDelay. planner=EPIBTX·STEP, executor=PRIORITY_TPG, guidance=GG ENABLE,
scheduler=`LNS`·BACKGROUND. finished = Σ по 8 картам.

| дата | LNS config | finished Σ8 | Δ vs baseline | прим. |
|---|---|---|---|---|
| 2026-06-18 | objective=P95, sw=1, full_budget=0 (старый дефолт) | 47578 | baseline | — |
| 2026-06-18 | full_budget=1 БЕЗ abort-on-fresh | 42057 | −11.6% | worker жрёт весь бюджет на 1 снапшоте → calls↓6-100×, idle↑ 4%→23-94% (staleness) |
| 2026-06-18 | **SUM, sw=5, full_budget=1 + abort-on-fresh (новый дефолт)** | **51548** | **+8.34%** | 3 сэмпла: 51269 / 51571 / 51548 |

**Разложение выигрыша:** objective P95→SUM **+6%**, source_weight 1→5 **+1.9%**, full_budget(+abort) **+1%**.
**abort-on-fresh** (`Request.refresh_signal`): BACKGROUND-worker прерывает destroy/repair, когда
main-поток засабмитил свежий снапшот → не коллапсит частоту планирования (calls/idle к норме);
устранил −11.6% деградацию full_budget. swap_fraction в шуме (оставлен 10). Старые P95/sw=1
тюнились под MSEPIBTX; для EPIBTX-флагмана оптимум иной. step_stretch (executor ждёт scheduler) —
валидирован вредным (−2.4% Σ8, LNS2 −16.5%), default-off.

## LNS scheduler — congestion-aware objective, fulfill-C-D2H [NEGATIVE] (2026-07-14)
threading: `--parallel 2 --threads 16` + `LORR_LNS_FORCE_SEQUENTIAL=1` (все ячейки sequential — чистый A/B).
planner=EPIBTX(3)·SYNC_STEP (per-map FULFILL_C override), executor=PRIORITY_TPG, guidance=GG ENABLE,
scheduler=`LNS`·BACKGROUND, delay disable, 10000 тиков. Стенд D2H = distance-based короткие задачи (B20).
objective = `Σ dist + λ·Σ_b block_load²` (block-A* по сетке 4×4), env `LORR_LNS_CONGESTION_WEIGHT`.

| дата | LNS config | finished | Δ vs baseline | прим. |
|---|---|---|---|---|
| 2026-07-14 | congestion_weight=0.0 (plain LNS, baseline) | 39471 | baseline | sched 8.5ms, calls 342, lns_iters 13 |
| 2026-07-14 | congestion_weight=0.1 | 29752 | −24.6% | block-A* оверхед: lns_iters 13→1, calls→103 |
| 2026-07-14 | congestion_weight=0.5 | 30923 | −21.7% | sched 17.7ms; motion_ratio flat (не разгружает) |
| 2026-07-14 | congestion_weight=1.0 | 32013 | −18.9% | лучший из congestion, всё равно −19% |

**Негатив:** congestion-оценка per-кандидат (block-A* + Σload²) в 2-opt на 10000 агентов убивает LNS
(1 итерация вместо 13, BG-calls ÷3.3), и даже так не разгружает fulfill (motion_ratio flat, congestion_share=1.0).
Разбор — [`results.md`](results.md) §2026-07-14. Флаг `LORR_LNS_CONGESTION_WEIGHT` default-off (байт-в-байт).

**Follow-up parallel-islands** (`--parallel 2 --threads 16`, congestion в `lns_loop_parallel`, per-island CongestionState):
| дата | LNS config | finished | Δ vs base | прим. |
|---|---|---|---|---|
| 2026-07-14 | congestion=0.0 (parallel baseline) | 29798 | baseline | LNS iters 193 (16 islands), motion_ratio 0.486 |
| 2026-07-14 | congestion=0.1 parallel | 22013 | −26.1% | iters→16 (block-A* душит и ×16) |
| 2026-07-14 | congestion=0.5 parallel | 17756 | −40.4% | motion_ratio 0.357 (congestion УХУДШАЕТ движение) |
| 2026-07-14 | congestion=1.0 parallel | 18678 | −37.3% | — |

Параллелизм не спасает: congestion негатив в обоих threading-режимах (~−25% seq, −26..−40% parallel).
Побочно: parallel-islands LNS baseline (29798) < sequential baseline (39471, −24%) — острова тут проигрывают.

## Scheduler campaign 2026-06-19 — frozen-config baseline (Iter 0)
Замороженный конфиг кампании: planner **EPIBTX**, guidance **GG ENABLE**, executor **PRIORITY_TPG**,
scheduler mode BACKGROUND, 10000 тиков, real pDelay. Цель — улучшать ТОЛЬКО scheduler
(`numTaskFinished` на dense Σ8 и fulfill-A). См. `loop_ideas/scheduler_throughput_loop_PROMPT.md`.
Raw CSV: `loop_ideas/scheduler_throughput_2026-06-19/iter0_dense.csv`.

### dense Σ8 (`--parallel 16 --threads 1`) — TOPK vs LNS под frozen config
| scheduler | dense Σ8 | per-scenario (maze-A/B · room-A/B · rand-A/B/C/D) |
|---|--:|---|
| **TOPK_HUNGARIAN_GREEDY (флагман, baseline)** | **52307** | 408 / 779 · 1435 / 773 · 12565 / 5558 / 20103 / 10686; rc=0; rand-D 4 sched-err |
| LNS (reference) | 51739 | 391 / 874 · 1409 / 782 · 12582 / 5383 / 19889 / 10429; rc=0; rand-D 4 sched-err |

**Вывод:** под frozen config (GG ENABLE, BACKGROUND) **TOPK 52307 ≥ LNS 51739, Δ +1.1% (в пределах
between-run шума ~2.5%)** — LNS НЕ обгоняет TOPK; прежний «LNS +8% dense» был на другом конфиге (GG
DISABLE/иной mix: ср. persist-dp DISABLE TOPK 42953 → GG ENABLE +21.8% к dense). **Флагман остаётся
TOPK.** LNS лидирует только на maze-B (+12%). dense Σ8 на 71% — это rand-C+rand-A+rand-D (43354/52307),
туда и копать throughput.

### fulfill-A (`--parallel 1 --threads 16`) под frozen config
| scheduler | fulfill-A finished | прим. |
|---|--:|---|
| **TOPK_HUNGARIAN_GREEDY (флагман, baseline)** | **19806** | 273 sched-err; rc=0; wall 644s; sched 13.8ms/call |
| LNS (reference) | 19621 | 145 sched-err; rc=0; wall 680s; sched 13.9ms/call |

**Вывод:** TOPK 19806 ≥ LNS 19621 (Δ +0.94%, в пределах fulfill ~1-3% шума) — флагман остаётся TOPK
и на крупной карте. **Sched ~13.8ms/call**, НЕ 216ms как в persist-dp (p2×t16) секции ниже: там per-call
ms раздут CPU-oversubscription (parallel2×threads16=32 потока на ~16 ядрах); под чистым p1×t16 scheduler
быстр и НЕ латентный боттлнек fulfill-A. DHM (RANDOM_ONLY) на fulfill-A неактивен по коду (topk:209,
map_type=WAREHOUSE≠RANDOM) → λ-sweep его байт-в-байт не тронет.

### Iter 1: scheduler-DHM congestion λ-sweep — REJECTED (dense, frozen config)
`LORR_TOPK_HUNGARIAN_DHM_LAMBDA={0,3,6,9,12}` (RANDOM_ONLY → активна только на rand-A/B/C/D). Один
прогон, 40 ячеек, p16×t1, 10k, real delay. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter1_dhm_sweep.csv`.

| λ | 0 (off) | 3 | 6 | 9 | 12 |
|---|--:|--:|--:|--:|--:|
| dense Σ8 | **52298** | 52140 | 51883 | 51629 | 52016 |
| Σrand4 | **48803** | 48707 | 48489 | 48255 | 48674 |
| Σ8 vs λ0 | — | −0.30% | −0.79% | −1.28% | −0.54% |

**Вердикт: REJECT.** Все λ>0 ≤ λ0 на Σ8 и Σrand4; rand-A монотонный штраф (−1.1…−2.3%); анкер «rand-C
+6.45%» (1-run, §7) НЕ воспроизвёлся (rand-C λ6 −0.1%). dhm_lambda=0 остаётся дефолтом (без правок кода,
без регрессии). Под EPIBTX+GG-ENABLE+BACKGROUND DHM-congestion для scheduler — не выигрыш, не пере-предлагать.
**Шум-замер (бонус):** λ-неактивные maze/room дали 5 i.i.d. сэмплов того же конфига → within-run шум от
async-воркера: maze-B 763–876 (±7%!), room ±2.5–5%, rand-карты много тише. Малые dense-Σ8 дельты (<~1.5%) — шум.

### Iter 2: LNS-refine pass на TOPK (REFINE_ITERS sweep) — NO WIN, parked default-off
`LORR_TOPK_HUNGARIAN_REFINE_ITERS={0,5,20,50}` (refine_k=0=all-worst). Bounded swap/replacement
local-search в конце solve(), abort-on-fresh, default-off (refine_iters=0 → не зовётся, байт-в-байт).
Один прогон, 32 ячейки, dense, p16×t1, 10k. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter2_refine_sweep.csv`.

| REFINE_ITERS | 0 (off) | 5 | 20 | 50 |
|---|--:|--:|--:|--:|
| dense Σ8 | **52195** | 51890 | 52309 | 51916 |
| vs it0 | — | −0.58% | +0.22% | −0.53% |

**Вердикт: NO WIN, parked default-off.** Ни один REFINE_ITERS не двигает Σ8 за шум; maze-B +12% (LNS-паритет)
не воспроизвёлся (it20 768→809 в пределах ±7% async-шума maze-B). Причина: TOPK-Hungarian уже даёт
near-optimal min-SUM матчинг → local-search сверху находит мало. Код корректен/компилируется/reversible,
оставлен под флагом (refine_iters=0 default). Преимущество LNS на maze-B — не от local-search (вероятно
objective / cross-window warm-start, который графтить запрещено §7).

### Iter 3-5: source_weight sweep (LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT) — WITHIN NOISE, sw=5 retained
sw=5 — унаследованный дефолт старого MSEPIBTX no-reassign свипа; ре-тюнинг под текущий стек. dense
p16×t1, fulfill-A p1×t16, 10k. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter{3,4,5}_*.csv`.

dense Σ8 кривая (within-run, Iter4): sw5 51499 / **sw9 52304** / sw13 51601 / sw17 51392 — пик на sw=9.
**3 within-run сэмпла sw9 vs sw5 на dense: +1.04% / +1.56% / +0.05%** (разброс 0.05-1.56%, драйвер-карта
меняется каждый прогон rand-C/D→rand-A→maze-B = ШУМ). fulfill-A sw9 19870 vs sw5 19700 = +0.86% (меньше
sched-ошибок 167 vs 187, в пределах шума).

**Вердикт: WITHIN NOISE, НЕ адоптировано.** sw=9 — слабый позитивный lean (4/4 замера ≥0), но дельта
sub-noise и нестабильна → флагман остаётся **sw=5** (откат явный). Пик кривой = sw=9, если когда-нибудь
поднимать — то до 9, и с dedicated multi-run median (≥5 прогонов).

### Iter 6-9: bg_reassign_guard → RANDOM-gated guard=3 ADOPTED (kDefaults bg_reassign_guard_random=3)
about-to-open Manhattan guard (default 6). dense p16×t1, fulfill-A p1×t16, 10k. Raw:
`loop_ideas/scheduler_throughput_2026-06-19/iter{6,7,8,9}_*.csv`.

**dense guard sweep (iter6/7, within-run, guard=6=baseline):** монотонный пик на guard=3 —
g12 50535 < g9 51329 < g6 51688 < **g3 52722/52832** (выше всего исторического диапазона дефолта ≤52307);
ниже 3 не лучше + sched-errors взрываются (g3 165 → g2 634 → g1 3716 → g0 17028).

**fulfill-A guard gate (iter8):** g3 19467 vs g6 19667 = **−1.02% + 9× sched-errors (2063 vs 230)** →
guard=3 ГЛОБАЛЬНО нельзя (low guard на 10k агентов = reassign уже-открывающихся → "task opened" reject).

**Решение — RANDOM-gate (iter9):** `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM=3` (guard=3 только на
RANDOM-картах, global=6 на warehouse/iron/maze/room). dense gr0→gr3: **Σrand4 +0.88%** (rand-A/B/C/D
все + : +0.7/+0.6/+1.1/+0.8%, rand-C robust +1.1% в 2 прогонах); maze/room — конфиг не тронут (их свинги
= async-шум); **fulfill/iron байт-в-байт** (≠RANDOM). **АДОПТ kDefaults bg_reassign_guard_random=3** —
первый реальный выигрыш кампании (~+0.8-0.9% dense через rand, zero downside; reversible env=0).

## persist-dp (LORR_SCHEDULER_PERSIST_DP) A/B — все шедулеры, dense Σ8 (2026-06-19)
Конфиг: planner EPIBTX, scheduler=<each> mode=CONFIG(BACKGROUND), executor PRIORITY_TPG, guidance
**DISABLE**, dense = maze-A/B+room-A/B+rand-A/B/C/D (Σ8), 10000 тиков, real pDelay, `--parallel 16
--threads 1`, per-scenario plan-budget из test_system. 112 ячеек, rc=0, 0 крашей. persist-dp =
переиспользование строк dp[r] при неизменном узле робота (хелпер `scheduler/dp_reuse.hpp`).

| scheduler | OFF (persist=0) | ON (persist=1) | Δ | Δ% |
|---|--:|--:|--:|--:|
| GREEDY | 42406 | 42116 | −290 | −0.68% |
| MULTI_GREEDY | 42922 | 42859 | −63 | −0.15% |
| HUNGARIAN_GREEDY | 42436 | 41965 | −471 | −1.11% |
| TOPK_HUNGARIAN_GREEDY (флагман) | 42953 | 43236 | +283 | +0.66% |
| SSP_GREEDY | 40971 | 40884 | −87 | −0.21% |
| LNS | 42584 | 42446 | −138 | −0.32% |
| LNS2 | 40153 | 40398 | +245 | +0.61% |

**Вывод: persist-dp на dense — ШУМ** (все дельты в пределах ±1.1% < 2.5% between-run; per-map
дельты разнознаковые, крупнейшие свинги на high-variance rand-D). Причина по коду: на мелких dense
картах rebuild_dp дёшев → экономии от reuse нет, а scheduler.solve_ms почти не падает (TOPK
15.96→17.39мс). Выигрыш (если есть) — только на КРУПНЫХ картах (fulfill/iron, p1×t16), где rebuild
дорог и бюджет тугой; здесь НЕ тестировалось. **Дефолт-off обоснован.** Прогон также подтвердил:
весь changeset (9 багфиксов + persist-dp хелпер в 7 шедулерах + удаление CONGESTION_GREEDY)
компилируется и работает без крашей/регрессий (LNS2/LNS no-op фиксы — без падений).

### persist-dp на КРУПНОЙ карте fulfill-A (флагман TOPK, 2026-06-19)
Конфиг: planner EPIBTX, scheduler TOPK_HUNGARIAN_GREEDY·CONFIG(BACKGROUND), executor PRIORITY_TPG,
guidance DISABLE, fulfill-A (10k агентов, WAREHOUSE), 10000 тиков, real pDelay, `--parallel 2
--threads 16`, plan-budget из дефолта сценария. 2 ячейки, rc=0, 0 крашей (wall ~698s/cell).

| persist_dp | finished | throughput | sched_ms avg | sched_ms max | sched errors |
|---|--:|--:|--:|--:|--:|
| OFF (0) | 19196 | 1.9196 | 222.4 | 2503 | 170 |
| ON (1) | 19129 | 1.9129 | 230.4 | 2511 | 241 |
| Δ | −67 (−0.35%) | | +8.0 (хуже) | | +71 (хуже) |

**Вывод (node-gate версия): persist-dp НЕ помог** (Δ −0.35% в шуме); `sched_ms` вырос. Node-gate
почти не срабатывал (free-роботы двигаются). Заменён на DHM-style capped refresh (ниже).

### DHM-style capped rebuild_dp — fulfill-A, флагман TOPK (2026-06-19)
Замена node-gate: `rebuild_dp` обновляет строки oldest-first под суб-бюджетом
`persist_dp_rebuild_budget_ms`, остальные остаются stale. + новые тайминги фаз в CSV
(`scheduler.dispatch.{update,rebuild_dp,solve_phase}_ms_avg`). fulfill-A, p2×t16, 10k, DISABLE.

| budget_ms | finished | sched_ms avg | sched_ms max | update/rebuild_dp/solve (мс) | sched_err |
|---|--:|--:|--:|--:|--:|
| 0 (off, baseline) | **19631** | 216.2 | 2483 | 7.3 / **78.5** / 61.9 | 210 |
| 30 (capped) | **15598** | 192.0 | 368 | 9.6 / **33.0** / 78.2 | 38 |

**Split фаз (budget=0) подтвердил: rebuild_dp — самая большая фаза (78.5мс из 216; prepare ≈68мс
вне фаз, solve 62мс).** Интуиция про дороговизну rebuild_dp ВЕРНА. НО кэп (budget=30) обвалил
throughput **−20.5%**: rebuild упал 78→33мс и max-спайки ушли (2483→368мс), но stale-дистанции в
dp → плохие назначения → −20%. **Вердикт: DHM-style staleness для dp НЕ работает** — в отличие от
DHM (congestion — ВТОРИЧНЫЙ сигнал, slight-stale ОК), dp = ПЕРВИЧНАЯ стоимость назначения, любая
несвежесть дистанций бьёт по throughput ~пропорционально. Плюс scheduler не budget-bound (216мс <
1000мс worker-бюджета) → экономия rebuild-времени не даёт и прироста частоты. Дефолт budget_ms=0 (byte-identical, 19631 ≈
прежний baseline 19196 в шуме). Тайминги фаз — оставить (полезная диагностика).

#### Свип бо́льших таймингов (2026-06-19) — кривая budget→throughput
| budget_ms | finished | vs baseline | sched_ms avg | sched_ms max | rebuild_dp_ms |
|---|--:|--:|--:|--:|--:|
| 0 (off) | 19631 | — | 216 | 2483 | 78.5 |
| 300 | 19314 | −1.6% (шум) | 231 | 509 | 83.7 |
| 100 | 18752 | −4.5% | 224 | 487 | 71.1 |
| 30 | 15598 | −20.5% | 192 | 368 | 33.0 |

**ОКОНЧАТЕЛЬНЫЙ ВЫВОД: кэп rebuild_dp НИКОГДА не даёт плюса.** Throughput монотонно падает с
ужесточением кэпа (300≈baseline → 100 −4.5% → 30 −20.5%); лучший случай (большой budget) = baseline
= ноль выигрыша, дальше только хуже от staleness. КЛЮЧЕВОЕ: spike-protection РАБОТАЕТ (sched_ms_max
2483→~490) но throughput НЕ вырос → **scheduler-compute НЕ является боттлнеком throughput на
fulfill-A** (216мс ≪ 1000мс worker-бюджета; быстрее scheduler ≠ больше finished). Это подрывает и
todo #11 (background rebuild) для throughput на fulfill-A: быстрее/свежее scheduler здесь не
конвертится в задачи (узкое место — planner/executor/доступность задач, не scheduler). **Persist-dp
/ оптимизация rebuild_dp — тупик для throughput.** Ценность сессии по этой ветке: тайминги фаз (A)
показали split (rebuild_dp 78мс — большая фаза, НО scheduler не bottleneck). Рекомендация: откатить
capped-refresh (B), оставить тайминги фаз (A) + багфиксы + удаление congestion.

<!-- review-note 2026-06-19 (data-impact lens, iter1 ideas review): iter0_dense.csv volume
shares recomputed: dense Σ8 TOPK=52307; rand-C+A+D = 43354 = 82.9% (NOT 71% as PROMPT stated);
rand-C alone 38.4%, rand-A 24.0%, rand-D 20.4%, rand-B 10.6%; narrow maps (maze-A/B+room-A/B) =
3395 = 6.5% total. reassignment_rate: HIGH on low-volume narrow maps (maze-A 0.489/maze-B 0.576/
room-A 0.587/room-B 0.523) but LOW on high-volume randoms (rand-A 0.296/rand-C 0.294/rand-D 0.182/
rand-B 0.221). scheduler.dispatch.solve_ms_avg rand-C=34/rand-D=51 « 1000ms BG budget (big unused
headroom for a refine pass). solve_ms_max spikes rand-A/C=1271/1276, rand-D=668 (cold rebuild_dp).
idle_agent_share max on rand-D=0.101. -->

## S-track frame — локальные якоря #14-профиля (2026-07-02, scheduling-16)

Фрейм S-track: planner **DEFAULT** (+`LORR_PLANNER_MODE=DEFAULT` — ОБЯЗАТЕЛЕН, без него
dev-сборка крашится: async-STEP worker + DEFAULT-планер = пустой horizon → SIGSEGV),
scheduler **TOPK_HUNGARIAN_GREEDY**, executor **DEFAULT**, guidance **DISABLE**, 10000
тиков, real pDelay, plan-budget из test_system (fulfill-A 5000ms / orz 3000ms).
Репликация профиля лидерборд-сабмита #14: scheduler mode=DEFAULT (sync) + reassign OFF.

| дата | карта | mode | reassign | threading | finished | прим. |
|---|---|---|---|---|--:|---|
| 2026-07-02 | fulfill-A | DEFAULT (sync) | off | p2×t16 | **3761** | eval #14 = 8370 (масштаб eval≠local); plan 4096ms/call, 200 sched-вызовов, GREEDY только старт (5/200), hungarian_share 0.975 |
| 2026-07-02 | orz | DEFAULT (sync) | off | p2×t16 | **2110** | eval #14 = 2825; plan 2864ms/call, GREEDY 14/334, RAM 72GB (DEFAULT-планер) |

Эмпирически подтверждена code-verified поправка §4 (strack_gap_2026-07-02.md): при
reassign-off greedy-ветка живёт только на tick-0 mass-assign; steady-state — Hungarian
на n≈19-69 свободных роботов.

### 2×2 mode×reassign (scheduling-16, 2026-07-02) — профиль ОПРОВЕРГНУТ

Тот же S-track фрейм (+LORR_PLANNER_MODE=DEFAULT). `--env-sweep
LORR_SCHEDULER_MODE=DEFAULT,BACKGROUND × LORR_SCHEDULER_REASSIGN=0,1`. fulfill p4×t16,
orz p2×t16.

| карта | sync+off | sync+re | BG+off | BG+re (kDefaults) |
|---|--:|--:|--:|--:|
| fulfill-A | 3805 | 3789 | 886 🔴 | **3904** |
| fulfill-C | 166 🔴 | 1665 | 172 🔴 | **2014** |
| orz | 2037 | **2114** | 2094 | 2042 (всё в 3.8% шуме) |

**Вывод: strack_scheduler_override (рычаг #1) НЕГАТИВ/no-op на текущем коде.** Профиль
шлёт fulfill в sync+off — локально ХУДШУЮ ячейку (fulfill-C ×12 хуже kDefaults);
на orz mode×reassign плоско. Обещанный «+0.19 задаром» (strack_gap §5, из eval #35 vs
#14) не воспроизводится: #35-регрессия fulfill была артефактом старого кода эпохи,
уже исправленного (stability_bonus/delta-apply/guard=6, project_background_scheduler_state).
reassign критичен на fulfill-C (off → ×10 в обоих mode). Лучшая база везде =
kDefaults BG+reassign. Флаг LORR_SCHEDULER_STRACK_PROFILE остаётся (reversible,
default-off), таблица профиля к адопту НЕ рекомендуется.

Малые (p64×t1): rand-A sync+off 6408 / sync+re 991🔴 / BG+off 6108 / **BG+re 7975** (+24%);
room-B 549/555/525/**562** (в room-шуме). Свод по 5 картам: BG+re = лучший-или-в-шуме везде.

**Throttle (LORR_SCHEDULER_ACTIVE_FRACTION, рычаг #4) — code-verified no-op под reassign:**
`assign_budget = ceil(af·N) − fixed_taken`; под reassign `fixed_taken`=только
about-to-complete (мал) → budget велик → все free назначаются даже при af=0.5. Под
reassign-off `fixed_taken`≈все → budget=0 при af<0.99 → заморозка. Либо no-op, либо обвал.
**min_dirs (рычаг #5)** — только multi-target задачи (fulfill в основном one-target) → ~0.

### Congestion-зонд (рычаг #2) — ПЕРВЫЙ сигнал, подтверждается (2026-07-02)

fulfill-A, S-track фрейм, kDefaults BG+re, `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT` (zone=16),
within-run:

| cong_weight | 0 | 2 | 8 |
|---|--:|--:|--:|
| fulfill-A finished | 4011 | 4045 (+0.85%) | **4132 (+3.0%)** |

Монотонный рост, within-run; solve_ms растёт. На грани fulfill-шума → 2-й прогон.

**2-й прогон (fulfill-A/B, w=0,8,16) — +3% ОПРОВЕРГНУТ, ШУМ:** fulfill-A cong=0/8/16 =
4255/4173/3937 (теперь монотонно ВНИЗ), fulfill-B 10626/9893/11220 (некогерентно). cong=0
между прогонами 4011→4255 = +6% between-run шум (DEFAULT+BG очень шумно). **Вердикт:
congestion (рычаг #2) = WITHIN NOISE, не рычаг.** Все 5 S-track рычагов опровергнуты
(профиль негатив / congestion шум / zone-stamp+throttle+min-dirs code-verified no-op).
Лучшая S-track база = kDefaults BG+reassign без рычагов. scheduling-16 [negative].

## Fleet-throttle v2 (active_nearest_fraction) на orz — КРУПНЫЙ ПЛЮС (2026-07-05)

⚠ Опровергает вывод scheduling-16 «throttle no-op» — но тот был про **v1
`active_fraction`** (budget−fixed_taken, code-verified no-op под reassign) И только на
**fulfill** (warehouse, productive-throughput). **v2 `active_nearest_fraction`** (явный
nearest-active-set отбор, anti-flap, совместим с reassign-on) на **orz** (GAME, 4000
агентов, congestion-bound) — большой рычаг.

S-track фрейм (`--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT
--guidances DISABLE --env-sweep LORR_PLANNER_MODE=DEFAULT`), kDefaults BG+re, 10000 тиков,
plan-budget 3000ms, `--parallel 2 --threads 16`, single-run каждый. Свип
`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`:

| ANF | 1.0 | 0.9 | 0.8 | 0.7 | 0.6 | 0.5 | 0.45 | 0.4 | 0.35 | 0.3 | 0.25 | 0.2 |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| orz finished | 2228 | 2030 | 2297 | 2561 | 2800 | 3301 | 3042 | 3325 | **3604** | 3273 | 3589 | 3415 |

Пик — плато **0.25–0.35** (~3590–3604, +61%); baseline 1.0=2228 воспроизводит прежний
orz-якорь (~2042–2110). Single-run на orz шумит ~±10% (0.45=3042 выпал ниже соседей).
Механика: −1-агент на S-track → stock-планер ведёт его к стартовой клетке (dummy_goals),
из заторов → меньше интерференции в коридорах game-карты (зеркало Pikachu «disabling
agents»). **Закреплено per-map:** `test_config_override` case ORZ →
`active_nearest_fraction=0.35` (не глобальный дефолт — проверено только на orz).
Override-подтверждение (env не задан): config-дамп 0.35, finished **3358 vs 2228 = +50.7%**.
Сырьё — `loop_ideas/strack_disabling_agents/orz_throttle_experiments.md`.

### Расширено на ВСЕ карты (2026-07-05): throttle помогает почти везде

Тот же S-track фрейм, свипы active_nearest_fraction по каждой карте (крупные p4×t16 /
iron p2×t16 / мелкие p64×t1, 10000 тиков). Вшито per-map в `test_config_override`
(env-precedence, verified compile). Сырьё —
`loop_ideas/strack_disabling_agents/{fulfillA,fulfillB,other_maps}_throttle_experiments.md`.

| карта (тип) | baseline off | throttle | **ANF** | Δ | форма кривой |
|---|--:|--:|:--:|--:|---|
| orz (GAME) | 2228 | 3358 | **0.35** | +50% | широкое плато 0.25–0.35 |
| fulfill-A (WH) | 4530 | 6382 | **0.5** | +41% | knife-edge (0.4=обвал −89%) |
| fulfill-B (WH) | 10037 | 11952 | **0.65** | +19% | гладкое плато 0.6–0.8, без обрыва |
| fulfill-C (WH) | 1885 | ~3281 | **0.65** | +74% | резкий обрыв на 0.55 (146) |
| iron (IRON) | 3903 | 6124 | **0.6** | +57% | гладкое плато 0.5–0.6 |
| bos (CITY) | 8875 | 10097 | **0.9** | +14% | мягкий пик, city менее чувствит. |
| rand-A (RAND) | 8353 | 9696 | 0.6\* | +16% | чистый пик; \*рекоменд., в код НЕ вшито |

simple/tunnel — throttle ВРЕДИТ (монотонный спад) → off. room-A/B, maze-A/B — числа
крошечные (100–750), 1-сэмпл шумит, 0.6 проваливается → оставлены off (replicate прерван
юзером). **Вывод: v2 nearest-throttle («disabling agents») — крупный рычаг на S-track под
сток-планером на КРУПНЫХ картах (+14…+74%); оптимум сильно per-map (0.35–0.9). Форма кривой
двух типов: гладкое плато (orz/fulfill-B/iron/bos) vs knife-edge с gridlock-обрывом
(fulfill-A/C) — на последних выбрано значение с запасом до обрыва.** Механика: −1-агент →
stock-планер уводит его к стартовой клетке (dummy_goals), меньше интерференции в узких местах.

## scheduling-14: regret-ordered greedy heap — within-noise (2026-06-27)

**2026-06-27 (scheduling-14, ещё один в копилку «не рычаг»):** regret-ordered greedy heap matching
(`greedy_regret_order`, default-off env `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`) — high-regret роботы
назначаются первыми в `solve_greedy_heap` (RMCA-style). EPIBTX(3) STEP, BACKGROUND+reassign, GG ENABLE,
10k, p4×t16: fulfill-A 20556→20590 (+0.17%), fulfill-B 30542→30579 (+0.12%) — **within-noise**. Флаг
ПОДТВЕРЖДЁННО активен (scheduler solve_ms_avg ниже: A 187.5→174.7, B 48.4→45.8), но throughput не двигает:
жадная миопия назначения не bottleneck — reassign её уже корректирует. Качество назначения = не рычаг
fulfill. Default-off, [negative]. Детали `readme/scheduler/results.md`.

## ★ Spatial-spread active set на orz S-track (2026-07-11, scheduling-21) — +9-10%

S-track фрейм (`--planners CONFIG --schedulers CONFIG --guidances DISABLE --env-sweep
LORR_TRACK=SCHEDULER --env-sweep LORR_PLANNER_MODE=DEFAULT`), TOPK BG+reassign, orz GAME 4000 агентов,
10k, plan 3000ms, real delay, p2×t16, PULL_JSON=0. Флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE` (default-off).

| ANF | spread_zone | finished | заметка |
|---|---:|---:|---|
| 0.35 | 0 (off) | ~3520 | baseline throttle-only (сэмплы 3472/3511/3531/3778/3826) |
| 0.35 | 48 | **~3850** | spatial-spread on (сэмплы 3849/3884/3875/3912/3821) = +9-10% |
| 0.35 | 64 | ~3770 | 2-run 3825/3714 |
| 0.50 | 64 | 3299 | spread НЕ масштабирует ANF (≈throttle-only 3301) |

Механика: throttle держал F·N БЛИЖАЙШИХ (кучкуются в коридорах) → spread держит РАЗНЕСЁННЫЙ набор
(round-robin по зонам) → параллельные коридоры → +throughput при том же active-count. Вшито per-map
orz (test_config_override spread=48). Плато: zone[32-64], key/capacity/выше-ANF нейтральны. Единственный
рычаг сверх throttle-потолка (reroute/confinement мертвы — orz коридоры безальтернативны). Детали —
`readme/scheduler/results.md`, `loop_ideas/strack_orz/results.md`.

## bos throttle re-свип с капом (2026-07-11, scheduling-22)
S-track, cap=300 default, p4×t16. ANF 0.8=9264 / **0.85=10466** / 0.9=10009 / 0.95=10230.
Пик 0.85 = текущий override (оптимум подтверждён). hung_share=1.0 (венгерка идеальна),
rebuild_dp 6-12ms (кап не биндит, 2k агентов — нет коллапса). bos открытый city →
spread/SJF no-op. Scheduler оптимален, throughput movement-bound. Рычага нет (мы уже впереди конк.).

## fulfill-C D2H-стенд (distance-based задачи) × шедулер-ручки (2026-07-13)
Конфиг: scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND (kDefaults) + planner EPIBTX(3)
SYNC_STEP (пин) + executor PRIORITY_TPG + guidance ENABLE, track COMBINED, карта
fulfill-C-D2H (distB20-задачи сегмент 37 клеток + delay 40% pDelay 0.033 mag 6-18,
teamSize 10000, ac=10), 10000 тиков, plan-budget 3000ms, real delay, p1×t30,
2026-07-13. Метрика finished:
- база (все ручки дефолт): **16033 / 16208** (2 прогона, разброс 1.1%)
- `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT` 2/8/16/32: 15875 / 16406 / 16006 / 16057 — шум
- `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE=0`: 16540 / 16068 (mean 16304) — шум
- `LORR_SCHEDULER_BG_FRESH_WAIT_MS=1300` (D1H-версия стенда): ноль
- `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` 1.0/0.7/0.5 (fleet-throttle, env bypass track-gate):
  **16171 / 14063 / 10532** (−13.0% / −34.9%) — РЕГРЕСС; cong_share растёт 0.348→0.395→0.429
  (throttle УХУДШАЕТ кластеризацию: на COMBINED parked-агенты не уводятся к dummy_goals, стоят
  обстакалами). anf=1.0 = база 16171 ≈ 16120. Throttle мёртв и на fulfill-C (ср. planner-throttle-dead).
Вывод: шедулер-оси на distance-based warehouse исчерпаны — не рычаг (см.
scheduler/results.md 2026-07-13). STEP-пары того же стенда — planners/baselines_modes_depth.md.

## World Phase 2 — continuous hard-commit idx-correction, fulfill-A/B [WALL] (2026-07-16)
threading: `--parallel 2 --threads 16`, 10000 тиков, real pDelay, `--steps 10000 --build-jobs 32`.
Flagship kDefaults: planner **PEPIBTX_LNS**·STEP, scheduler **TOPK_HUNGARIAN_GREEDY**·BACKGROUND,
executor **PRIORITY_TPG**, guidance **GG ENABLE**. Flag `scheduler.continuous_hard_commit` /
`LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT` (default-off; ON auto-forces `world.observe=true`).
Branch `combined-1/world-per-tick-substrate`, task 59.

| дата | scenario | config | finished | Δ vs OFF | прим. |
|---|---|---|--:|--:|---|
| 2026-07-16 | fulfill-A | OFF (flagship, baseline) | 22412 | — | byte-identical, no metrics.world |
| 2026-07-16 | fulfill-A | LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=1 | 22527 | +0.513% | within fulfill noise |
| 2026-07-16 | fulfill-B | OFF (flagship, baseline) | 36612 | — | — |
| 2026-07-16 | fulfill-B | LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=1 | 36561 | −0.139% | within fulfill noise |

**WALL — harness-redundant, default-off.** finished ON ≈ OFF (A +0.5%, B −0.1%, mixed sign, both
< 0.6% ≪ ≥2% keep threshold); `metrics.scheduler.reassign.*` counters OFF≈ON; dense within noise.
Root cause (code-verified): the unmodifiable harness `validate_task_assignment`
(`src/TaskManager.cpp:46-50`) already force-pins idx>0 agents on live idx → the committed-schedule
correction is redundant; only a worker-solve residual was testable, and it is within noise. Flag kept
default-off (byte-identical flagship). Detail — [`results.md`](results.md) §World Phase 2 +
`solution/loop_ideas/world/phase2_*.md`.

## COMPONENT_TOPK_HUNGARIAN — граф компонент, maze-группа (2026-07-17, scheduling-23)

Фрейм: planner EPIBTX(3) STEP-family kDefaults, scheduler mode BACKGROUND+reassign, executor
CONFIG, guidance ENABLE, 10k тиков, real delay, p16×t1, поле
`guidance_graphs/maze-32-32-2_component.txt` (117 комп / 116 рёбер). Полный разбор —
[results.md](results.md) §2026-07-17; сырьё `bench_results/component_scheduler_maze_2026-07-17/`.

| дата | scenario | config | finished Σ2run | Δ | прим. |
|---|---|---|--:|--:|---|
| 2026-07-17 | maze (Σ13 сцен) | TOPK_HUNGARIAN_GREEDY (baseline) | 21945 | — | per-run 10980/10965, разброс 0.1% |
| 2026-07-17 | maze (Σ13 сцен) | COMPONENT_TOPK_HUNGARIAN λ=300 | 23191 | **+5.68%** | вне шума; N=120 +83%, N=160 +136%; maze-50 −49% |
| 2026-07-17 | maze-A (PEPIBTX_LNS-фрейм) | TOPK ×3 (λ-плацебо) | 470-483 | — | шумовая полоса ±1.4% |
| 2026-07-17 | maze-A (PEPIBTX_LNS-фрейм) | COMPONENT λ=30/100/300 | 485/481/491 | +2..+3% | все выше baseline-полосы |

## maze-ab-sys: тюнинг component_lambda под eval maze-A/B (2026-07-17)

Фрейм: EPIBTX(3), scheduler BG+reassign, guidance ENABLE, `--eval-ticks` (A 5000/B 4000),
`--delay-scale 20`, p16×t1, группа maze-ab-sys (16 сценариев). Разбор — [results.md](results.md).

| дата | scenario | config | finished Σ | Δ | прим. |
|---|---|---|--:|--:|---|
| 2026-07-17 | maze-ab-sys Σ16 | TOPK (10 плацебо-сэмплов) | avg 5374 | — | полоса ±0.45% (5352..5400) |
| 2026-07-17 | maze-ab-sys Σ16 | COMPONENT λ=10 (3 сэмпла) | 5453/5418/5454 | **+1.15..+1.75%** | все выше всех TOPK; ШИПНУТ per-map |
| 2026-07-17 | maze-ab-sys Σ16 | COMPONENT λ=30 (2 сэмпла) | 5412/5413 | +0.72% | |
| 2026-07-17 | maze-ab-sys Σ16 | COMPONENT λ=300 | 5310 | −1.19% | большой λ перебивает дистанцию на N=50 |
| 2026-07-17 | maze-ab-sys Σ16 | COMPONENT λ=10 (6 сэмплов, финал) | mean 5430 | **+1.03%** | стабильно; type+λ вшиты per-map (MAZE_A/B) |
| 2026-07-17 | maze-ab-sys Σ16 | + headon 20/40 / time_hops 2/4 | — | −0.3..−1.6% | ❌ обе оси негатив, default-off |
| 2026-07-17 | maze Σ13 10k | CONFIG(COMPONENT λ300) + headon300 | 22802 vs 21539 | −5.54% | ❌ run2 коллапс — дестабилизирует |
| 2026-07-17 | room-ab Σ10 (eval-ticks) | TOPK (6 плацебо-сэмплов) | avg 8499 | — | полоса ±0.28% |
| 2026-07-17 | room-ab Σ10 (eval-ticks) | COMPONENT λ=100 weighted (5 сэмплов) | mean 8696 | **+2.32%** | ШИПНУТ ROOM_A/B; room-B +4.55%, B-2 гридлок 796→1013 |
| 2026-07-17 | room-ab Σ10 (eval-ticks) | + headon 600 (2 прогона) / time_hops 2/4 | — | −0.4% / −1.3..−0.4% | ❌ обе оси и на room негатив/нейтрал |
| 2026-07-17 | room-ab-sys Σ16 (eval-ticks) | TOPK (9-10 плацебо-сэмплов) | avg 19029 | — | полоса ±0.66% |
| 2026-07-17 | room-ab-sys Σ16 (eval-ticks) | COMPONENT λ=10 weighted (3 сэмпла) | 19338/19229/19072 | **+0.97%** | ПЕРЕШИТ ROOM_A/B (был λ100: +0.12% на широкой суите); room-B +2.1%, room-A +0.4% |
| 2026-07-17 | orz Combined 10k | TOPK (3 плацебо) / COMPONENT λ10-1200 | 8114 / 7988-8164 | нейтрал | все в orz-шуме ±0.5-1%; lane-GG планер уже роутит |
| 2026-07-17 | orz S-track 10k | TOPK throttle0.4+spread48 (полоса) | 3684/3523 | — | mean 3604 ±2.2% |
| 2026-07-17 | orz S-track 10k | COMPONENT λ100 / λ300 | 3345 / 3576 | **−7.2% / −0.8%** | ❌ не рычаг: дублирует spread, ORZ НЕ вшит |
| 2026-07-18 | orz S-track 10k throttle-sweep | TOPK ANF 0.4/0.5/0.6/0.8/1.0 | 3604/3315/2859/2422/1932 | пик 0.4 | подъём throttle обваливает |
| 2026-07-18 | orz S-track 10k throttle-sweep | COMPONENT λ300 ANF 0.4/0.5/0.6/0.8/1.0 | 3576/3260/3045/2580/1966 | пик 0.4 | +6% над TOPK при ANF≥0.6, но < baseline 0.4; ORZ не вшит |
