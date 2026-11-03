# Planner baselines — mode (STEP/SYNC_STEP/TICK/DEFAULT) × depth

Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md). Пути в `code`-спанах — от корня репо.

Состав: кампании mode × planner-family на малых картах, deep-dive TICK и adaptive-TICK,
STEP vs SYNC_STEP на fulfill (+ E1/E2 root-cause), depth-свипы EPIBTX/EPIBTX_LNS.

## Кампания mode × исправленный World::predict — dense-50 (2026-07-17)

Baseline-ряд ПОСЛЕ рефакторинга предиктора (todo/57: mid-primitive oracle безусловно,
guard-реплика ON, stale-flush-реплика ON, delay-модель `world.predict_delay`,
`World::validate()` ON). Оси: planner **EPIBTX(3)** + scheduler/executor/guidance **CONFIG
(kDefaults)** + dense-группа (50 сценариев: simple+tunnel+maze+room+rand) + 10k тиков +
real delay + p16×t1 + plan-budget per-config default + single-run. Источник —
`bench_results/world_predict_2026-07-17/`, разбор в [results.md](results.md).

| config (env поверх kDefaults) | finished Σ | заметка |
|---|---:|---|
| LORR_PLANNER_MODE=DEFAULT | 49219 | контроль (без предиктора) |
| LORR_PLANNER_MODE=TICK | 83941 | контроль |
| LORR_PLANNER_MODE=SYNC_STEP | 83649 | контроль |
| LORR_PLANNER_MODE=STEP | 96821 | новый предиктор, PESSIMISTIC |
| LORR_PLANNER_MODE=LEAD_STEP, X=1 | 85609 | |
| LORR_PLANNER_MODE=LEAD_STEP, X=3 | 92680 | |
| **LORR_PLANNER_MODE=LEAD_STEP, X=5** | **98176** | лучший; X кламплен по ac карты |
| LORR_PLANNER_MODE=LEAD_STEP, X=7 | 96852 | нулей/коллапсов нет |
| STEP + LORR_PREDICT_DELAY_MODEL=SMART | 97927 | +1.1% ≈ шум, нужен 2-й прогон |
| STEP + LORR_PREDICT_DELAY_MODEL=OPTIMISTIC | 97603 | +0.8% ≈ шум |
| STEP + LORR_WORLD_OBSERVE=1 + FULL_STATE=1 | 97441 | validate_failures=0 на 500k тиков |

Ранжирование против кампании 2026-06-22 (ниже, ДРУГОЙ состав сценариев — сравнивать
только знак): STEP−SYNC было −4.8% → стало **+15.7%**; предиктор из пассива стал активом.

## Кампания mode × EPIBTX-family (без LNS) — simple/tunel/dense (2026-06-22)
Верификация: все режимы × семейство, проверка по логам (вызовы/дедлайн/простой). Single-run,
p16×t1, 10k, реальный delay, depth=3, PULL_JSON=0. Полный разбор —
[`loop_ideas/planner_mode_campaign/results.md`](../../../loop_ideas/planner_mode_campaign/results.md),
парсер `scripts/parse_planner_sweep.py`. **ALL Σ29 finished**:

| planner | DEFAULT | STEP | SYNC_STEP | TICK | bad_exit |
|---|---:|---:|---:|---:|---|
| **EPIBTX** (op_inherit=1) | 40723 | 57014 | **59878** | 51857 | 0 |
| EPIBTX (op_inherit=0) | 40551 | 56468 | 58798 | 48399 | 0 |
| MSEPIBTX | 40051 | 37860 | 40743 | 22961 | 0 |
| EPIBTX_TICK | 33559 | 40521 | 46035 | 36016 | 0 |
| MSEPIBTX_TICK | 39301 | 32795 | 41685 | 24436 | **1 (SIGSEGV simple-7·TICK)** |
| **EPIBTX_LNS** (op_inherit=1) | 51147 | 68225 | **72285** 🏆 | 64578 | 0 |

EPIBTX_LNS vs EPIBTX (op_inherit=1): DEFAULT +25.6%, STEP +19.7%, SYNC_STEP +20.7%, TICK +24.5% —
**LNS поднимает каждый режим.** Полный ранг: **SYNC_STEP (72285) > STEP (68225) > TICK (64578) >
DEFAULT (51147)**; SYNC_STEP = глобальный максимум. **SYNC_STEP — лучший режим у ВСЕХ 5 планеров**
(TICK худший только у MSEPIBTX-семейства; у EPIBTX-семейства худший DEFAULT). Дедлайн: SYNC_STEP/STEP/
TICK budget_viol≈0; DEFAULT имеет ~979ms solve-floor → вылезает на бюджетах <1s (rand-A 250→979=3.9×,
планер крутится || executor'у с окном ~1s). EPIBTX_LNS·TICK НЕ падает (в отличие от MSEPIBTX_TICK·TICK).
Для строгого дедлайна → SYNC_STEP.

**Выводы:** (1) лучший инструмент = **EPIBTX·SYNC_STEP·op_inherit=1 = 59878**; EPIBTX ≫ MSEPIBTX
(+47%) на мелких. (2) Для EPIBTX предиктивные режимы (SYNC_STEP/STEP) дают +45% к DEFAULT;
TICK — худший везде. (3) op_inherit помогает только EPIBTX-цепочке (не MSEPIBTX), max на
TICK +7%. (4) Дедлайн: EPIBTX budget_viol=0; MSEPIBTX переполняет (solve 2.3–3.0 s vs
rand-A 250 ms). (5) Краш MSEPIBTX·STEP исправлен (`84a936b2`); найден новый MSEPIBTX_TICK·TICK
SIGSEGV (follow-up задача). STEP(N)-свип: N=action_cost ≈ оптимум, N>1 только вредит.

### Deep-dive «почему TICK < SYNC_STEP»: commitment, не частота (2026-06-22)
Полный разбор — [`solution/readme/planners/planner_mode_deep_dive.md`](planner_mode_deep_dive.md).
Контр-эксперимент period-ladder (EPIBTX, op_inherit=1, Σ29; данные
`bench_results/epibtx_step_period_20260622/` + `epibtx_modes_inherit_20260622/`):

| режим | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| SYNC_STEP·N=1 (каждый тик) | 1089 | 4451 | 45787 | **51327** |
| **SYNC_STEP·N=action_cost** (commit, default) | 976 | 4752 | **54150** | **59878** |
| **TICK** (каждый тик) | 1085 | 4491 | 46281 | **51857** |

**`TICK ≡ SYNC_STEP(period=1)`** (51857≈51327) → дело **не в частоте**, а в
commitment'е многотактового горизонта: `SYNC_STEP(period=action_cost)`=+17% над
period=1. На dense commitment решает (+18%), на крошечной simple (3×3, до 89%
занятости — НЕ «разрежено», а гипер-плотно) ПЕРЕВОРОТ из-за размера карты (TICK
лучший). Механизм TICK-дефицита = **rotation-thrashing**: trace-run
`bench_results/epibtx_planner_mode_trace_20260622/` (tunnel-12 + rand-A, ac=5):

| scenario | TICK | SYNC_STEP | rot_overhead T/S | rot/fwd (сырьё) T/S |
|---|---:|---:|---:|---:|
| rand-A | 11745 | 12934 (+10.1%) | 0.861 / 0.707 | 0.88 / 0.73 |
| tunnel-12 | 496 | 513 (+3.4%) | 0.928 / 0.872 | 0.93 / 0.89 |

TICK ждёт меньше (wait 0.165<0.191) но крутится больше (меньше forward) → меньше
финишей. Новый инструмент `LORR_MICRO_AGENT_TRACE` (буферизованный per-agent json,
без I/O в горячем цикле; default OFF).

### Улучшение TICK: adaptive whole-fleet commitment → +14.5% ≈ SYNC (2026-06-22)
Кампания `loop_ideas/tick_improve/` (iter1-5). Флаги (default-off у флагмана STEP):
`LORR_TICK_ADAPTIVE_COMMIT=1` — в TICK-режиме коммитим joint-план как SYNC
(re-solve всего флота на primitive boundary, между — GO по staged), `STALE_FLUSH`
default-on под ним. Within-run на EPIBTX, simple+tunel+dense, 10k, p16×t1:

| режим | simple | tunel | dense | **Σ29** | vs plain TICK |
|---|---:|---:|---:|---:|---:|
| plain TICK | 1085 | 4469 | 45771 | 51325 | — |
| commit-TICK (boundary) | 998 | 4312 | 49935 | 55245 | +6.5% |
| **commit-TICK + STALE_FLUSH** | 994 | 4784 | 53621 | **59399** | **+14.5%** |
| SYNC_STEP (same-build ref) | ~1004 | ~4790 | ~54256 | **~60049** | +15.8% |

**commit-TICK+STALE_FLUSH = 59399 ≈ SYNC (~60049) в пределах шума.** Дефицит TICK
был = отсутствие whole-fleet commitment (НЕ частота). Провалы по пути: executor
carryover stable_plan −23% (iter1), solver freeze committed −5% (iter2), early-
resolve тупик (iter4) — все ломают/убирают joint-opt. Победа — whole-fleet commit
без per-agent cherry-pick. Потолок commit-подхода = SYNC-уровень.

**Подтверждение (clean within-run A/B, один флаг `LORR_TICK_ADAPTIVE_COMMIT=1`,
STALE_FLUSH default-on):**

| config | simple | tunel | dense | **Σ29** | vs plain |
|---|---:|---:|---:|---:|---:|
| plain TICK | 1085 | 4429 | 45737 | 51251 | — |
| **adaptive-TICK** (1 флаг) | 1000 | 4776 | **54330** | **60106** | **+17.3%** |

Сырьё: `bench_results/tick_adaptive_commit_20260622/`. **TICK поднят 51251→60106
(+17.3%, dense +19%), совпадает с SYNC.** Включение: `LORR_PLANNER_MODE=TICK
LORR_TICK_ADAPTIVE_COMMIT=1` (всё default-off у флагмана STEP → байт-в-байт).
`LORR_EPIBTX_FREEZE_COMMITTED` (iter2) — негатив, оставлен default-off.

**fulfill-A/B верификация** (`--parallel 2 --threads 16`, config-budget, 10k):

| scenario | adaptive-TICK | STEP (flagship) | SYNC_STEP |
|---|---:|---:|---:|
| fulfill-A (10000 аг) | 13452 | **19294** | 13584 |
| fulfill-B (5000 аг) | 24528 | **29550** | 24755 |

adaptive-TICK ≈ SYNC на fulfill (в пределах шума) — режим **работает на больших
картах без крашей**, но STEP (async, multi-tick budget) бьёт оба (−30%/−17%, как
обычно на fulfill). Итог: adaptive-TICK = SYNC везде → лучший на мелких (+17% над
plain TICK), на fulfill уступает async-STEP. Сырьё:
`bench_results/tick_adaptive_commit_fulfill_20260622/`.

**adaptive-TICK на EPIBTX_LNS → 72249 = глобальный максимум** (autoresearch
`loop_ideas/smart_tick_planner/`, within-run):

| EPIBTX_LNS | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| **adaptive-TICK·LNS** | 1166 | 5474 | 65609 | **72249** |
| SYNC·LNS (ref) | 1180 | 5418 | 64447 | 71045 |

Прогресс TICK: plain EPIBTX 51857 → adaptive EPIBTX 60106 → **adaptive LNS 72249
(+39%)** = уровень лучшего инструмента (кампания LNS·SYNC 72285). LNS = правильная
форма «поддерживать план + чинить изменившееся» (maintain incumbent + repair
neighborhood, не резервирует весь флот → не коллапсирует как pre-seed −77% /
hard-inherit −92%). Включение: `--planners EPIBTX_LNS LORR_TICK_ADAPTIVE_COMMIT=1`.

**EPIBTX_TICK + maintenance — слабая база (E4, 2026-06-22)**, within-run
simple+tunel+dense, сырьё `bench_results/smart_tick_planner_20260622/`:

| config | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| EPIBTX_TICK plain | 968 | 3735 | 31660 | 36363 |
| EPIBTX_TICK + commit | 883 | 2832 | 40147 | 43862 |
| EPIBTX_TICK_MICRO (inherit) | 941 | 2929 | 30930 | 34800 |
| EPIBTX_TICK_MICRO + commit | 901 | 2706 | 42082 | 45689 |

`EPIBTX_TICK` (per-tick reservation) = слабая база (36363 ≪ EPIBTX·TICK 51857);
commit помогает и тут (+20%), но лучшая EPIBTX_TICK-конфигурация (45689) ≪
adaptive-TICK·EPIBTX (60106) ≪ adaptive-TICK·EPIBTX_LNS (72249). Ранг баз:
`EPIBTX_TICK < EPIBTX < EPIBTX_LNS`; commit («держать план») — универсальный +17-20%.

## non-LNS EPIBTX-family × planner mode × op_inherit — best combo (2026-06-21)
Матрица 6 планеров × {DEFAULT,STEP,SYNC_STEP,TICK} × op_inherit{0,1} × simple/tunel/dense, 10k,
p16×t1, real delay, CONFIG (TOPK_HG·BG/PRIORITY_TPG/GG ENABLE). Полный разбор —
[`solution/readme/planners/results.md`](results.md). finished_total Σ29.

| планер | лучший режим | finished Σ29 |
|---|---|--:|
| **EPIBTX (лучший)** | **SYNC_STEP, op_inherit=1** | **60003** |
| EPIBTX_MICRO | SYNC_STEP, op_inherit=1 | 57976 |
| EPIBTX | STEP, op_inherit=0 | 56048 |
| MSEPIBTX | SYNC_STEP | 41732 |
| EPIBT | SYNC_STEP | 43650 |

**Лучшая non-LNS комбинация: EPIBTX·SYNC_STEP·op_inherit=1 = 60003.** Для EPIBTX режимы:
SYNC_STEP(59-60k) > STEP(56k) > TICK(55k,op1) > DEFAULT(41k). op_inherit помогает EPIBTX в
DEFAULT/SYNC_STEP/TICK (TICK +27%), нейтрал STEP. ⚠ MSEPIBTX/MSEPIBTX_TICK/EPIBTX_TICK
**сегфолтят в STEP** (worker-ctor, multi-agent; не флагман — см. results.md).

**STEP(N)/SYNC_STEP(N) свип периода (LORR_STEP_PERIOD, EPIBTX op_inherit=1):** дефолт N=0
(=action_cost) лучший в обоих режимах (STEP 57017 / SYNC 59854); малый фикс. N только хуже
(N=2 худший, −24..29%; период должен совпадать с action-примитивом). Фича работает, но не окупается.

### EPIBTX vs EPIBTX_LNS · форсированный SYNC_STEP · fulfill (2026-06-24)

A/B `LORR_PLANNER_MODE=SYNC_STEP` (env-override map-гейта; fulfill-A/B по дефолту async STEP),
10000 тиков, real delay, `--parallel 2 --threads 16`, scheduler/guidance/executor = флагман CONFIG,
depth=3, `LORR_LNS_DEBUG=1`. Budget per-scenario (A=5000ms, B=900ms, НЕ override).

| Карта | агентов | EPIBTX | EPIBTX_LNS | Δ LNS |
|---|---|---|---|---|
| fulfill-A | 10000 | **14223** | 13098 | **−7.9%** (EPIBTX лучше) |
| fulfill-B | 5000 | 24429 | **26420** | **+8.2%** (LNS лучше) |

Знак LNS-эффекта в SYNC_STEP зависит от плотности агентов. **fulfill-A (плотная): EPIBTX_LNS ХУЖЕ.**
Механизм по `lns_debug`+CSV: (1) LNS активен лишь в 28% boundary (1 baseline solve@10k аг съедает
budget; iters_max=2), а EPIBTX-путь крутит до `solve_passes=4` полных re-solve без consider-гейта.
(2) Где LNS активен — жадно убирает планируемый WAIT (`wait_delta` ВСЕГДА ≤0, никогда не добавляет),
что на высокой congestion раскоординирует флот: `stuck_500t` 3.5%→17.9% (×5), `motion_ratio`
0.46→0.40, агрегатный `wait_share` 0.34→0.40 (план-wait вниз, реальные заторы вверх). **fulfill-B
(свободнее): LNS активен 100% (iters_avg 3.37), окупается +8.2%, stuck лишь 1.9%.** Опровергнута
гипотеза «LNS откатывает sacrificial = добавляет план-WAIT» — LNS наоборот его убирает; вред идёт от
близорукой per-agent раскоординации на плотной карте. Разбор:
[step_vs_sync_fulfill.md](step_vs_sync_fulfill.md).

## STEP vs SYNC_STEP на флагмане EPIBTX_LNS (kDefault) — simple/tunel/dense (2026-06-25)
Свежее A/B на ТЕКУЩЕМ дефолте (`planner.type=EPIBTX_LNS`, резервация mask=51, depth=3,
scheduler TOPK_HUNGARIAN_GREEDY, executor PRIORITY_TPG, guidance ENABLE — всё `CONFIG`/kDefault;
меняется только `LORR_PLANNER_MODE`). 10k тиков, реальный pDelay, сервер 96 ядер / 188 GB.
Single-run, `--parallel 64 --threads 1` (юзер просил p64; на 96 ядрах load≈57, не oversubscribe).
Команда: `run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 64 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.
Архив CSV: `logs/benchmark_results_*.csv` (run `20260625T...`).

| группа | STEP finished | SYNC_STEP finished | Δ% | STEP wall | SYNC_STEP wall |
|---|---:|---:|---:|---:|---:|
| simple | 983 | **1184** | **+20.4%** | ~895 s | **~81 s** |
| tunel | 4808 | **5278** | **+9.8%** | ~938 s | **~161 s** |
| dense | 72838 | **76037** | **+4.4%** | ~900–966 s | **~82–311 s** |
| **ALL Σ29** | 78629 | **82499** | **+4.9%** | — | — |

Per-scenario крайности: simple-8 STEP 3 → SYNC **48** (STEP-коллапс на 3×3/8 агентов);
tunnel-24 192 → **304** (+58%); tunnel-26 70 → **122** (+74%); rand-B +9.0%, rand-C +4.2%.
Регрессий вне шума нет (room-B −0.9% = шум). tunnel-28 0/0 (известный deadlock).

**Вывод: на мелких/средних SYNC_STEP доминирует STEP по обеим осям** — и throughput (+5…+20%),
и wall-time (в 3–11× быстрее). Причина двойная и согласуется с E2 (predicted-state) ниже:
(1) STEP async-worker считает горизонт на ПРЕДСКАЗАННОМ состоянии — с реальными delays
`[predict] pos_miss=95–100%` (видно в run-логах) → горизонт под неверный мир → ниже finished;
(2) `EPIBTX_LNS` **budget-bound** (выжигает весь plan-budget каждый solve) — в async-worker это
крутится непрерывно (avg step time STEP **89 ms** vs SYNC **8 ms** на simple-1), wall взрывается;
SYNC LNS выходит рано, когда план не улучшается. Подтверждает кампанию 2026-06-22 (выше:
EPIBTX_LNS SYNC_STEP 72285 > STEP 68225) и orz (SYNC_STEP +33%). Зеркальный кейс — fulfill,
где STEP > SYNC (E1/E2: predicted-committed async = качество плана). **Map-гейт: SYNC_STEP на
не-warehouse (simple/tunel/dense/orz), STEP на fulfill.**

### depth=4 — ПЕРЕВОРОТ знака на dense (2026-06-25)
Тот же A/B + `--env-sweep LORR_EPIBT_DEPTH=4`. Команда:
`run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 64 --env-sweep LORR_EPIBT_DEPTH=4 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.
rc=0, wall 972s.

| группа | STEP d4 | SYNC d4 | Δ (SYNC vs STEP) | STEP d3 | SYNC d3 | лучший из 4 |
|---|---:|---:|---:|---:|---:|---|
| simple | 1028 | **1265** | **+23.1%** (SYNC) | 983 | 1184 | **SYNC·d4 1265** |
| tunel | 5555 | **6484** | **+16.7%** (SYNC) | 4808 | 5278 | **SYNC·d4 6484** |
| dense | **78101** | 68997 | **−11.7%** (STEP!) | 72838 | 76037 | **STEP·d4 78101** |
| **ALL Σ29** | **84684** | 76746 | −9.4% (STEP) | 78629 | 82499 | — |

**depth=4 vs depth=3 по режиму:** STEP +7.7% ALL (simple +4.6%, tunel +15.5%, **dense +7.2%** — depth-4
помогает STEP везде); SYNC +6.8%/+22.8% на simple/tunel, но **dense −9.3%** (depth-4 ВРЕДИТ SYNC на
dense → ALL −7.0%). Все 4 rand на d4 в пользу STEP (rand-A +9.9%, rand-D +17.8%, rand-C +11.8%,
rand-B +7.6% — консистентно, не шум). simple-8: STEP d3=3 → d4=23; SYNC d4=85. tunnel-28 0/0 (deadlock).

**Вывод:** **режим взаимодействует с глубиной.** На simple/tunel SYNC_STEP лучший на ОБЕИХ глубинах
(и d4>d3). На dense ПЕРЕВОРОТ: d3→SYNC лучший, **d4→STEP лучший** (STEP·d4 78101 = глобальный
максимум dense, обгоняет даже SYNC·d3 76037 на +2.7%, хотя это уже на грани шума ~2.5%; STEP·d4 vs
SYNC·d4 +13.2% — вне шума). Механизм согласуется с depth-sweep 2026-06-20: LNS budget-bound любит
МЕЛКУЮ глубину (в SYNC d4 EPIBT-solve дороже → меньше LNS-итераций → dense −9%), тогда как STEP
async-worker от глубокого горизонта на плотных rand выигрывает (исторический «EPIBTX STEP +20% dense»).
**Уточнённый гейт:** simple/tunel → SYNC_STEP (depth 3-4); dense → если depth=3 то SYNC, если depth=4
то STEP (и d4·STEP — лучший dense-вариант, но +900s wall — practical-риск для eval-таймлимита).
dense-дельты d4·STEP vs d3·SYNC на грани шума → для submission-решения 3-run median.

## fulfill-A/B (warehouse.domain) — STEP vs SYNC_STEP (2026-06-22)
EPIBTX, 10000 тиков, реальный pDelay, budget config-дефолт (A=5000ms, B=900ms), depth 3,
scheduler/exec/guid = CONFIG. Threading **`--parallel 2 --threads 16`** (по запросу — обе ячейки разом;
OOM нет, RAM ≤27/125GB). Архивы: `bench_results/fulfill{A,B}_epibtx_step_sync_20260622/`.

| дата | scenario | mode | finished | throughput | wait_share | stuck% | прим. |
|---|---|---|---|---|---|---|---|
| 2026-06-22 | fulfill-A (10000 аг) | **STEP** | **19248** | 1.925 | 0.181 | 0.09 | ≈ прежний baseline ~19700, шум |
| 2026-06-22 | fulfill-A (10000 аг) | SYNC_STEP | 13827 | 1.383 | 0.367 | 12.91 | **−28.2% vs STEP** |
| 2026-06-22 | fulfill-B (5000 аг) | **STEP** | **29540** | 2.954 | 0.101 | 0.0 | |
| 2026-06-22 | fulfill-B (5000 аг) | SYNC_STEP | 25020 | 2.502 | 0.167 | 0.0 | **−15.3% vs STEP** |
| 2026-06-22 | fulfill-A · **EPIBTX_LNS** | **STEP** | **21419** | 2.142 | 0.235 | 0.65 | **+11.3% vs EPIBTX·STEP**; +53.1% vs LNS·SYNC |
| 2026-06-22 | fulfill-A · **EPIBTX_LNS** | SYNC_STEP | 13993 | 1.399 | 0.364 | 9.09 | **+1.2% vs EPIBTX·SYNC** — LNS в SYNC НЕ окупается |
| 2026-06-22 | fulfill-B · **EPIBTX_LNS** | **STEP** | **34546** | 3.455 | 0.129 | 0.0 | **+16.9% vs EPIBTX·STEP**; +28.5% vs LNS·SYNC |
| 2026-06-22 | fulfill-B · **EPIBTX_LNS** | SYNC_STEP | 26888 | 2.689 | 0.214 | 2.74 | **+7.5% vs EPIBTX·SYNC** — LNS в SYNC начал окупаться |
| 2026-06-25 | fulfill-A · LNS **d3** | **STEP** | **22997** | 2.300 | — | — | sched_err=1; **+30.5% vs SYNC·d3**; ≈эталон 21419 (+7%, mask=51) |
| 2026-06-25 | fulfill-A · LNS **d3** | SYNC_STEP | 17627 | 1.763 | — | — | **sched_err=581** (нестабилен); ↑ vs 13993 (mask=51) |
| 2026-06-25 | fulfill-A · LNS **d4** | STEP | 20123 | 2.012 | — | — | sched_err=3; **d4 −12.5% vs d3** (глубина не окупается) |
| 2026-06-25 | fulfill-A · LNS **d4** | SYNC_STEP | 12650 | 1.265 | — | — | sched_err=335; d4 −28% vs d3 |
| 2026-06-25 | fulfill-B · LNS **d3** | STEP | 35042 | 3.504 | — | — | sched_err=0; **+13.7% vs SYNC·d3**; ≈эталон 34546 |
| 2026-06-25 | fulfill-B · LNS **d3** | SYNC_STEP | 30822 | 3.082 | — | — | sched_err=0; ↑ vs 26888 (mask=51) |
| 2026-06-25 | fulfill-B · LNS **d4** | **STEP** | **35193** | 3.519 | — | — | sched_err=0; **d4≈d3** (+0.4% шум); +20.7% vs SYNC·d4 |
| 2026-06-25 | fulfill-B · LNS **d4** | SYNC_STEP | 29157 | 2.916 | — | — | sched_err=0; d4 −5.4% vs d3 |
| 2026-06-26 | fulfill-B · LNS d3 **+TrafficFlow** combo, **GG ENABLE** | STEP | 34910–35094 | — | — | — | base(f0,n=6)=35170 шум0.36%; prefix-свип {10..200} ВСЕ −0.2…−0.7% (R8, negative) |
| 2026-06-26 | fulfill-B · LNS d3 **+TrafficFlow** congest-only, **GG ENABLE** | STEP | 35113 (λ0.5) | — | — | — | base(f0,n=4)=35111 шум0.49%; congest λ0.5=+0.01%, λ4=−4.33% (R9, ортог-GG рычаг тоже негатив) |

**2026-06-25 (depth × mode, p4×t16, 10k, реальный delay):** подтверждает STEP-доминирование на fulfill
(A STEP·d3 **+30.5%**, B **+13.7%**) и добавляет: **depth=4 на fulfill НЕ окупается** (A d4 хуже d3 на
12–28%; B d4≈d3); **SYNC даёт schedule-errors на fulfill-A** (581/335 vs STEP 1–3) — синхронный solve
не успевает за 10000 агентов. Лучший fulfill-конфиг = **STEP·d3**. Полный разбор:
`solution/readme/planners/step_sync_depth_matrix_2026-06-25.md`.

**Вывод: STEP выигрывает на ОБЕИХ fulfill** (A +39.2%, B +18.1%), обратно мелким картам (≤1500 аг:
SYNC≈STEP). **Тренд по числу агентов** (гипотеза «меньше агентов → SYNC успеет» направленно верна, но
не дотягивает до победы): SYNC отстаёт −28.2% (10000 аг) → −15.3% (5000 аг) → ≈0 (≤1500). На fulfill-A
SYNC замораживает 12.91% агентов; на fulfill-B stuck исчезает (0%), но STEP всё равно лучше за счёт
routing (motion_ratio 0.78 vs 0.69, wait_share 0.10 vs 0.17). **Бюджет не лимитирует** (solver A=170ms/
5000, B=63ms/900; dead_tick≈0, executor не голодает) — дело в КАЧЕСТВЕ плана. Гипотеза почему: async
STEP-воркер крутит solver не блокируя executor и разруливает заторы; SYNC получает меньше эффективного
solve-времени (прямо не измерено — telemetry-пробел owned-инстанса). [[project_step_vs_sync_verdict]].

**EPIBTX_LNS (fulfill-A, 2026-06-22):** STEP 21419 vs SYNC 13993 = **STEP +53.1%** (разрыв ШИРЕ, чем
у не-LNS +39.2%). **LNS окупается ТОЛЬКО в STEP** (+11.3% над EPIBTX·STEP 19248), а в SYNC почти ноль
(**+1.2%** над EPIBTX·SYNC) — синхронный blocking стартвит LNS: 9.09% агентов застряли (vs 0.65% у
STEP), LNS-итерации не успевают развести. bad_exit=0, OOM нет, dead_tick≈0 (краш-риска SYNC·LNS не
реализовался). Архив `bench_results/fulfillA_epibtxlns_step_sync_20260622/`.

**EPIBTX_LNS fulfill-B (5000 аг, budget 900ms):** STEP **34546** vs SYNC **26888** = STEP +28.5%
(уже не +53% — разрыв сужается с меньшим числом агентов, как и у не-LNS). **Глобальный максимум
fulfill = EPIBTX_LNS·STEP** (B 34546, A 21419). Ключевое: **LNS·SYNC прирост растёт A→B** (+1.2% →
**+7.5%** над EPIBTX·SYNC) — на fulfill-B SYNC меньше стартвится (stuck 2.74% vs 9.09% на A), LNS
успевает помочь. Но STEP·LNS прибавляет больше (+16.9%) → **связка LNS+STEP оптимальна на обеих**.
bad_exit=0, OOM нет. Архив `bench_results/fulfillB_epibtxlns_step_sync_20260622/`.

### E1: LORR_SYNC_STEP_FULL_BUDGET — рычаг ПРОВАЛИЛСЯ (2026-06-22, default-off)
Гипотеза «SYNC budget-starved (80ms vs STEP 480/280ms) → дай period-бюджет → догонит».
EPIBTX, 10k, real delay, p2×t16. Архив `bench_results/sync_fullbudget_e1_20260622/`.

| дата | сценарий | planner mode | finished | throughput | заметка |
|---|---|---|--:|--:|---|
| 2026-06-22 | fulfill-A | STEP | 19155 | 1.916 | baseline (this build) |
| 2026-06-22 | fulfill-A | SYNC_STEP (80ms) | 14991 | 1.499 | −22% vs STEP |
| 2026-06-22 | fulfill-A | SYNC_STEP + **FULL_BUDGET** | **9902** | 0.990 | **−34% vs SYNC** ❌ tax-killed |
| 2026-06-22 | fulfill-B | STEP | 29408 | 2.941 | baseline (this build) |
| 2026-06-22 | fulfill-B | SYNC_STEP (80ms) | 25100 | 2.510 | −15% vs STEP |
| 2026-06-22 | fulfill-B | SYNC_STEP + **FULL_BUDGET** | 24394 | 2.439 | −2.8% (шум; budget non-binding) |

**Вывод:** бюджет-гипотеза РЕФУТИРОВАНА как fixable-рычаг. Full budget починил план
(stuck A 6.2%→0.02%) НО throughput рухнул (q4_q1=1.07, w 2.9M→16.1M) из-за
**move_all_wait tax** (`Simulator.cpp:127,146-155`: синхронный solve >100ms съедает
тики из бюджета 10000; STEP прячет solve в async-worker → tax не платит). SYNC
structurally не может заюзать больший бюджет synchronously. **FULL_BUDGET default-off.**

### E2: LORR_EPIBTX_ZERO_PREDICT — predicted-state = ГЛАВНАЯ причина (2026-06-22)
async STEP-worker от РЕАЛЬНОГО state (zero_predict) vs predicted. Нет tax + полный
budget. EPIBTX, 10k, real delay, p2×t16. Архив `bench_results/sync_zeropredict_e2_20260622/`.

| дата | сценарий | config | finished | throughput | заметка |
|---|---|---|--:|--:|---|
| 2026-06-22 | fulfill-A | STEP (predicted) | 19135 | 1.914 | baseline |
| 2026-06-22 | fulfill-A | STEP **zero_predict** | **12824** | 1.282 | **−33% (real-state, async, no tax)** |
| 2026-06-22 | fulfill-B | STEP (predicted) | 29516 | 2.952 | baseline |
| 2026-06-22 | fulfill-B | STEP **zero_predict** | 24683 | 2.468 | −16% (≈SYNC-80ms 25100 → чисто quality) |

**ИТОГ SYNC<STEP на fulfill:** причина = КАЧЕСТВО плана (predicted-vs-real), бюджет
вторичен и нечиним. Real-state теряет −16% (B, без budget/tax-конфаундов) … −33% (A)
ДАЖЕ async+full budget+no tax. EPIBTX нужен speculative forward-predict для
reservation-координации. **Рабочий рычаг SYNC≥STEP НЕ найден (доказанный негатив):**
все real-state режимы (SYNC/TICK/SIM_SYNC/zero_predict) = −16%…−34%; лекарство =
predicted-committed async = STEP (текущий флагман). Ресёрч-ветка `planning-1`.

### LEAD_STEP mid-period gridlock ИСПРАВЛЕН sync-fallback — fulfill-A EPIBTX d3 (2026-07-18/19, planning-53)
Свип `LORR_STEP_LEAD_TICKS`=0..5 (action_cost=5), EPIBTX d3, kDefaults scheduler/executor/guidance,
**p1×t30** (eval-режим), 10k, real delay, budget 5000, PULL_JSON=0. Коммит `88b7175c`
(`LORR_STEP_LEAD_SYNC_FALLBACK` default ON).

⚠ **Баг был МЕТАСТАБИЛЬНЫЙ / timing-чувствительный** (память [[project_lead_step_midperiod_gridlock_fix]]):
на **p1×t30** без фикса LEAD mid-period (X=2,3,4) = **0 (тотальный gridlock, 2/2 прогона)** — async
worker промахивается мимо consume-дедлайна → пустой staged → congestion spiral. На **p2×t16** (прошлый
прогон 2026-07-16 ниже) тот же X=2 давал 14276 — threading сдвигал гонку worker↔main и МАСКИРОВАЛ баг
(как `LORR_STEP_TRACE`). Оттого прошлый sweep не увидел нулей. Фикс = sync-solve на actual при
worker-miss (только mid-period).

| lead | baseline p1×t30 (без фикса) | **fix p1×t30** | verdict |
|--:|--:|--:|---|
| 0 (≡SYNC) | 9691 | 9454 | byte-identical (SYNC не тронут) |
| 1 | 15378 | 15443 | unchanged (worker редко промахивается) |
| 2 | **0** | **14817** | 🔧 FIXED |
| 3 | **0** | **15655** | 🔧 FIXED |
| 4 | **0** | **22929** | 🔧 FIXED |
| 5 (≡STEP) | 23148 | 23176 | byte-identical (STEP флагман не тронут) |

**Итог:** кривая монотонная SYNC→STEP без нулей (9454→15443→14817→15655→22929→23176) — цель задачи 57
достигнута. На fulfill-A **STEP (X=5) остаётся лучшим** (23176), LEAD mid-period ≈15-23k не бьёт STEP.
Endpoints byte-identical → флагман (STEP) безопасен. Фикс reversible (`LORR_STEP_LEAD_SYNC_FALLBACK=0`
откат). lead=2 ×3 повтора: 14605/15172/15460 (3/3 all>0, надёжно, не lottery).

### LEAD_STEP интерполяция SYNC↔STEP — fulfill-A EPIBTX d3 (2026-07-16)
Свип `LORR_STEP_LEAD_TICKS`=0..10 (LEAD_STEP) + опорные SYNC_STEP/STEP. Config: scheduler
TOPK_HUNGARIAN_GREEDY (BACKGROUND), planner **EPIBTX d3**, executor PRIORITY_TPG, guidance ENABLE
(program v2-GG — вырожден на fulfill-A [[project_program_gg_broken_fulfill_a]]: абсолюты занижены,
относительное сравнение режимов валидно), p2×t16, 10k, real delay, plan_budget nominal 5000,
collision-finalizer OFF. Архив `bench_results/2026-07-16_fulfillA_mode_sweep/`.

⚠ **КЛАМП: на fulfill-A `action_cost=5` (agentMaxCounter=5), а `step_lead_ticks` режет lead в
[0, action_cost]** (`return std::max(0, std::min(ac, raw))`). Значит **`LORR_STEP_LEAD_TICKS`=5,6,7,8,9,10
— ФИЗИЧЕСКИ ОДИН И ТОТ ЖЕ ПРОГОН (=STEP)**; разброс X=5..10 (22165–22450, ~1.3%) — чисто run-to-run
шум на STEP, НЕ разные точки. Различимых точек 6: X=0..5.

| режим | реально | finished | throughput | sched_err |
|---|--:|--:|--:|--:|
| SYNC_STEP | — | 7733 | 0.77 | 1078 |
| LEAD X=0 | 0 (≡SYNC) | 7595 | 0.76 | 1161 |
| LEAD X=1 | 1 | 14269 | 1.43 | 93 |
| LEAD X=2 | 2 | 14276 | 1.43 | 33 |
| LEAD X=3 | 3 | 15681 | 1.57 | 24 |
| LEAD X=4 | 4 | 22450 | 2.25 | 15 |
| LEAD X=5..10 | **5 (кламп ≡ STEP)** | 22165–22450 (шум) | ~2.24 | ~20 |
| **STEP** | 5 | 22083 | 2.21 | 17 |

**Наблюдения:** (1) интерполяция чистая — LEAD X=0≈SYNC (7595 vs 7733), X=5(≥5)≈STEP (~22.4k vs 22083).
(2) **«Плато X=4..10» — АРТЕФАКТ клампа**, а не насыщение координации: X≥5 идентичны STEP. Настоящая
кривая = SYNC(0)→STEP(5): 7595→14269→14276→15681→22450→~22.4k. «Колено X≈4» = lead дорос до
period−1 (action_cost=5). Т.е. **колено ПРИВЯЗАНО к action_cost** (на fulfill-C с ac=10 было бы у X≈10) —
это и есть ответ «сдвигается ли колено с периодом»: да. (3) **Причина рампы X=1→5 — НЕ время и НЕ
точность:** solve 38–79ms ≪ бюджет `(X+1)·action_time−20` (EPIBTX не anytime, :3398/3409 «LNS off →
бюджет неважен»); `pos miss %` РАСТЁТ с lead (0→3%), т.е. больше lead = ХУЖЕ предсказание, но ЛУЧШЕ
throughput. **Механизм — качество predicted-committed состояния (доказано E2):** STEP+`zero_predict`
(план из РЕАЛЬНОГО state) = −33% vs forward-predicted. Больше lead = больше forward-роллинга закоммиченного
плана = агенты раскатаны/де-congested → EPIBTX находит больше непротиворечивых ходов (`op_considered`
220k→375k, `op_accepted` 17k→31k, idle-агенты 3.1%→1%). X=1..3 катят 1-3 тика из 5 → состояние близко
к текущему (congested) → как SYNC. НЕ баг: low-lead = ожидаемый SYNC-конец, «чинится» только бóльшим lead.
(4) **X=7 gridlock (todo/57) на fulfill-A не существует** — X=7≡STEP (кламп); тот баг был fulfill-C-D2H
(distance-based+delay); collision-finalizer тут мерить нечего. (5) Budget-телеметрия: SYNC solve 36ms
(кэп `0.8×exec_time_limit`, :3660), STEP 61ms (запас до `period×action_time`, :3412) — симптом, не рычаг
(E1: FULL_BUDGET −34%, move_all_wait tax). [[project_step_vs_sync_verdict]].

## EPIBTX depth-sweep — simple/tunel/dense group totals (2026-06-20)
planner **EPIBTX** (`LORR_EPIBT_DEPTH` ∈ {3,4,5,6}), scheduler TOPK_HUNGARIAN_GREEDY,
executor PRIORITY_TPG, guidance DISABLE (= флагман CONFIG; depth 3 = дефолт), 10000 тиков,
`--parallel 16 --threads 1`, реальный pDelay, plan-budget per-scenario. Прогон
`20260620T121502Z`, rc=0, schedule errors ≈ 0. Агрегатор `scripts/epibtx_depth_sweep.py`,
архив `bench_results/epibtx_depth_sweep_20260620/`.

| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | прим. |
|------:|----------:|----------:|---------:|--------:|------|
| 3 (CONFIG) | 812 | 4189 | 51491 | 56492 | дефолт; dense Σ8 ≈ low-end baseline-шума (51499–52307) |
| 4 | 811 | **4413** | 51819 | **57043** | tunel **+5.4%** (вне шума); dense/ALL d3↔d4 в пределах ~2.5% between-run шума |
| 5 | 757 | 4384 | 46102 | 51243 | dense **−10.5%** (solve_ms ↑, солвер не укладывается в budget) |
| 6 | 717 | 4149 | 26247 | 31113 | dense **−49%** (solve_ms/call 14→154мс на dense) |

**Вывод:** depth 3 (дефолт) ≈ оптимум. Реальны только: tunel +5.4% на depth 4, и коллапс
dense на depth 5/6 (солвер слишком дорогой → теряет throughput; rand-A −82%, rand-D −77% на d6,
а rand-C/maze-B, наоборот, любят глубину). d3↔d4 на dense/ALL (+0.6/+1.0%) — within-noise, не вывод.
solve_ms/call (ALL) растёт ×11.3 от d3 к d6 — цена глубины. EPIBTX_LNS на тех же группах
budget-bound (см. ниже). ⚠ **УСТАРЕЛО для EPIBTX-вывода:** на текущем коде оптимум сместился d3→**d4**
(см. секцию 2026-06-26 ниже — dense d3 вырос 51491→61469, d4 теперь +5.5% вне шума).

## EPIBTX_LNS depth-sweep + vs EPIBTX (simple/tunel/dense, 2026-06-20)
Тот же конфиг/группы/threading, что EPIBTX-свип выше, planner **EPIBTX_LNS** (одношаговый LNS
destroy/repair поверх EPIBTX). `PULL_LOGS=0` + точечный scp CSV (иначе 13 ГБ out.json). Прогон
`20260620T124457Z`, rc=0, schedule errors = 4. Wall ≈ 100 мин (LNS budget-bound: solve_ms/call ≈
**633 мс** на всех глубинах — жжёт почти весь per-tick budget; EPIBTX = 3-32 мс). Архив
`bench_results/epibtx_lns_depth_sweep_20260620/`.

finished_total по группам (EPIBTX_LNS), и Δ% к EPIBTX той же глубины:

| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | Δ_ALL vs EPIBTX |
|------:|----------:|----------:|---------:|--------:|----------------:|
| 3 | 941 | 5020 | **62734** | **68695** | **+21.6%** |
| 4 | **1031** | 5625 | 59848 | 66504 | +16.6% |
| 5 | 984 | 5564 | 54631 | 61179 | +19.4% |
| 6 | 961 | **5895** | 16162 | 23018 | −26.0% (d6 коллапс) |

**Вывод:** EPIBTX_LNS **обгоняет EPIBTX по throughput на ~+20%** (best: LNS-d3 **68695** vs
EPIBTX-d4 57043 = **+20.5%**; вне шума). LNS любит МЕЛКУЮ глубину (d3 best на dense/ALL) — уже
рефайнит сам, лишняя EPIBT-глубина съедает budget (dense d4 −4.6%, d5 −13%, d6 −74%). depth 6 рушит
обоих. Выигрыш концентрирован на плотных rand (LNS-d3 vs EPX-d4: rand-A +33.6%, rand-D +23.7%,
rand-C +17.1%, rand-B +15.8%, maze-B +21%; maze-A/room ±шум). Цена — solve ×20…×224 (LNS budget-bound;
на eval бюджет всё равно есть, так что это чистый плюс throughput). Согласуется с историческим
«EPIBTX_LNS +17% над EPIBTX» (fulfill-B STEP, `baselines_maps.md`).

### iter-deepening «докрутка» depth-4 (EPIBTX, 2026-06-20)
Идея: EPIBTX(N) строит base на коротких операциях (длина ≤ START), затем
постепенно разрешает длиннее — при таймауте глубокого прохода остаётся хорошее
короткое решение → depth-4 не регрессирует. Флаг `LORR_EPIBTX_ITER_DEEPENING=1`
(был) + добавлен `LORR_EPIBTX_ITER_DEEPENING_START=K` (epibtx.cpp, default 1).
A/B `EPIBTX(4)` × `--env-sweep ITER_DEEPENING=0,1 START=1,3`, CONFIG, 10k, 16×1,
rc=0. finished_total ALL: plain-d4 56733 (dup 57262, шум 0.9%), **iter d3→4 57291**
(+1.0% vs plain, +1.4% vs arch-d3), iter d1→4 55436 (−2.3% — старт с 1 ХУЖЕ).
По группам iter d3→4: simple 824 / tunel **4519** (+7.9% vs d3, вне шума) / dense
51948 — нигде не ниже лучшего plain. Цена: solve_ms 6.45→7.41 (+15%). Вывод:
`ITER_DEEPENING=1 + START=3` делает EPIBTX(4) безопасным (≥ depth-3 везде); старт
с ≤3 критичен. Архив `bench_results/epibtx_iterdeepen_d4_20260620/`. Dense-дельта в
шуме → 3-run median для уверенности.

**Перенос на целевой EPIBTX_LNS(4)** (A/B plain vs iter d3→4, 58 ячеек, rc=0,
`bench_results/epibtx_lns_iterdeepen_d4_20260620/`): finished_total ALL plain-d4
66037 → **iter d3→4 66845** (+1.2%), НО **arch LNS-d3 = 68695** → iter d3→4
**−2.7% vs d3** (вне шума). **idea для LNS НЕ окупается**: LNS budget-bound
(solve_ms=632.9 у ОБОИХ вариантов, iter-deepening не меняет расход бюджета); при
depth-4 EPIBT-solve дороже → меньше LNS-итераций → меньше рефайна, base-passes
лишь отъедают бюджет. depth-4 выигрывает на tunel (+10.8%) и rand-C (+8.4%), но
тонет на rand-A/D (−16…−19%). **Флагман остаётся EPIBTX_LNS depth-3.** Флаги
default-off (no-op). Для уверенности по dense — 3-run median.

## EPIBT depth-sweep на ТЕКУЩЕМ коде — EPIBTX + EPIBTX_LNS (2026-06-26, planning-5)
Перепрогон depth-свипа: STEP mode (флагман), sched TOPK_HUNGARIAN_GREEDY·BG, exec PRIORITY_TPG,
guidance ENABLE, f_edge_mask=51, op_inherit=1, solve_passes=4; 10000 тиков, реальный pDelay,
`--parallel 64 --threads 1` (small) / `--parallel 4 --threads 16` (fulfill), PULL_JSON=0; within-run
`--env-sweep LORR_EPIBT_DEPTH=...`. EPIBTX small ×2, LNS small ×(STEP+SYNC) 1 прогон/режим, fulfill ×1.
Архивы `bench_results/depth_{epibtx_small_run1,run2,lns_small_run1,lns_small_sync,epibtx_fulfill}/`.
Разбор: [`readme/planners/epibt_depth_research_2026-06-26.md`](epibt_depth_research_2026-06-26.md).

**EPIBTX (plain) small — Σ finished (среднее 2 прогонов; d6 1 прогон; between-run dense 0.04%):**
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | solve_ms(dense) | вывод |
|------:|----------:|----------:|---------:|--------:|----------------:|------|
| 3 | 797 | 4258 | 61469 | 66524 | 14 | старый дефолт |
| **4** | 795 | **4580** (+7.6%) | **64829** (+5.5%) | **70204** (+5.5%) | 26 | **оптимум, ВНЕ шума** |
| 5 | 778 | 4501 | 64411 | 69690 | 63 | ≈d4 не окупается (×2.4 solve) |
| 6 | 732 | 4329 | 58804 (−4.3%) | 63865 | 161 | коллапс + wall-explosion |

**EPIBTX_LNS small — Σ finished (1 прогон/режим; воспроизводит 2026-06-25 в 0.4%):**
| depth | dense STEP | dense SYNC | ALL STEP | ALL SYNC | tunel STEP/SYNC |
|------:|-----------:|-----------:|---------:|---------:|----------------:|
| 3 | 73025 | **75740** | 77981 | **82404** | 4005/5473 |
| **4** | **77823** (+6.6%) | 67229 (−11%) | **84469** | 74971 | 5630/6452 |
| 5 | 66408 (−9%) | 27888 (−63%) | 73198 | 35442 | 5784/6280 |
| 6 | 17575 (−76%) | 3602 (−95%,SIGSEGV rand-C) | 24644 | 11809 | **6116/6983** |

**fulfill EPIBTX (p4×t16, 1-run):** A d3 19800/d4 19977/d5 18488 (d4≈d3 +0.9% шум, d5 −6.6%, d4 режет
schErr 448→191); B d3 30051/d4 30624/d5 30680 (плоско ±2%). Depth НЕЙТРАЛЕН на warehouse.
**fulfill EPIBTX_LNS (p4×t16, 1-run, `bench_results/depth_lns_fulfill/`):** A d3 **22931**/d4 20203
(−11.9%)/d5 17275 (−24.7%) — **глубина ВРЕДИТ монотонно, d3 best** (budget-bound: глубже base морит
LNS-свипы; воспроизводит 2026-06-25 d4 −12.5% в 0.6%); B d3 35166/d4 35325/d5 35579 (плоско +1.2%).
solve_ms ~const по глубине (LNS выжигает budget). **Лучший fulfill = d3** (LNS строго, EPIBTX d3-4).

**ВЫВОД (best depth):** малые карты — **d4** (EPIBTX dense +5.5%/tunel +7.6%; LNS dense +6.6% STEP;
simple нейтрал); LNS tunel любит макс глубину (d6 +52.7%); **fulfill нейтрален (d3-d4)**, LNS fulfill→d3.
mode×depth: LNS dense STEP→d4, SYNC→d3. d5 нигде не оптимум; d6 коллапс+краш. **Дефолт d3 субоптимален
на малых** (кандидат d3→d4, нужно eval-подтверждение orz/iron + wall ×1.9). LNS·d4 = лучший small (ALL 84469).

## rand-A × planner × mode × depth — task-sampled (2026-07-06)
Цель: лучший планер+режим+глубина именно для **rand-A** (eval-задача random-64-64-10, N=1500).
4 независимых task-сэмпла `rand-A{,-2,-3,-4}` (одна карта, разные RNG-потоки задач) → усреднение
шума. Флагманские дефолты (scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND, executor PRIORITY_TPG,
guidance ENABLE), track COMBINED (rand S-throttle 0.6 НЕ применяется — гейт track==SCHEDULER),
10k тиков, plan_budget 250ms, реальный delay, `--parallel 16 --threads 4`. PEPIBTX_LNS = ALNS on
(дефолт) + MT-LNS (threads=4). Архив: `logs_rand-A/` (4 CSV + summary.md). Разброс между 4
сэмплами у топ-конфигов ~1-1.4% → выводы вне шума.

**finished tasks (mean по 4 сэмплам):**
| config | rA | rA-2 | rA-3 | rA-4 | MEAN | solve_ms |
|---|---:|---:|---:|---:|---:|---:|
| **EPIBTX_LNS(4) STEP** 🏆 | 17713 | 17456 | 17708 | 17953 | **17708** | 2.9 |
| PEPIBTX_LNS(4) STEP | 16997 | 17012 | 17004 | 17015 | 17007 | 447 |
| EPIBTX_LNS(3) STEP | 16369 | 16261 | 16431 | 16357 | 16354 | 1.4 |
| PEPIBTX_LNS(3) SYNC_STEP | 15806 | 16481 | 16323 | 16286 | 16224 | 79 |
| PEPIBTX_LNS(3) STEP (флагман) | 16027 | 15930 | 16191 | 16069 | 16054 | 450 |
| EPIBTX_LNS(3) SYNC_STEP | 15284 | 15996 | 16168 | 16034 | 15870 | 1.8 |
| EPIBTX(4) STEP | 14712 | 14456 | 14626 | 14722 | 14629 | 15.7 |
| PEPIBTX_LNS(4) SYNC_STEP | 13885 | 14010 | 14079 | 14210 | 14046 | 83 |
| EPIBTX(3) SYNC_STEP | 13980 | 13849 | 13880 | 14017 | 13932 | 7.5 |
| EPIBTX(3) STEP | 13924 | 13777 | 13636 | 13827 | 13791 | 7.1 |
| EPIBTX_LNS(4) SYNC_STEP | 11973 | 13473 | 12423 | 13004 | 12718 | 4.9 |
| EPIBTX(4) SYNC_STEP | 12457 | 11200 | 12323 | 12288 | 12067 | 17.1 |

**ВЫВОД (rand-A):** лучший = **EPIBTX_LNS d4 STEP (17708)** — обгоняет флагман PEPIBTX_LNS(3) STEP
(16054) на **+10.3%** и PEPIBTX_LNS(4) STEP (17007) на +4.1%. Находки: (1) **STEP≫SYNC на d4** —
rand·SYNC на d4 коллапсит (EPIBTX_LNS SYNC d4 12718 vs STEP d4 17708, −28%), подтверждает
map-override «rand·SYNC валиден только d3»; d3 STEP≈SYNC. (2) **d4 помогает в STEP, вредит в SYNC**
(в STEP d4>d3, в SYNC d4<d3 везде). (3) **Флагманский ALNS/MT НЕ окупается на rand-A**: PEPIBTX_LNS
solve≈450ms пробивает budget 250ms → морит итерации; plain EPIBTX_LNS solve~3ms успевает ~130
LNS-свипов и выигрывает +4%. (4) EPIBTX без LNS слабейший (LNS +18-28%). Согласуется с общим
depth-выводом (LNS dense STEP→d4), но здесь **PEPIBTX_LNS уступает EPIBTX_LNS** — MT-построение при
малом budget контрпродуктивно.

## fulfill-C faithful-стенд: distance-based задачи × mode (2026-07-13)
Цель: воспроизвести eval-сигнатуру fulfill-C **SYNC>STEP** (#71/#72: STEP 9678 / SYNC 11368,
ratio 1.17), которую все delay/threads/throttle-оси давали инвертированной. Ось-разгадка —
**СТРУКТУРА ЗАДАЧ**: distance-based errand-цепочки (бакет-механика официального генератора
Benchmark-Archive 2024, веса 1/2^i; `scripts/generate_test_system_inputs.py::sample_tasks_distance_buckets`).
Конфиг: EPIBTX(3), djl=6 (дефолт), scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND, executor
PRIORITY_TPG, guidance ENABLE, track COMBINED, **10k тиков**, plan_budget 3000ms, реальный delay,
`--parallel 1 --threads 30` (eval-threading). Клоны: D1H = distB8 (сегмент 93 BFS-клеток) +
delay 40% (pDelay 0.033, mag 6-18); D2H = distB20 (сегмент 37) + тот же delay; C-7 = random
(сегмент 215) + тот же delay (контроль). База кода 7cb734f7 + fresh-wait (default-off).
Сырьё: `bench_results/20260713_fulfillC_taskdist_stand/` + кампейн-док
`solution/loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md`.

**finished tasks @10k:**
| клон | задачи (сегмент) | STEP | SYNC_STEP | SYNC/STEP |
|---|---|---:|---:|---:|
| fulfill-C-7 | random (215) | 3206 | 3411 | 1.06 |
| fulfill-C-D1H | distB8 (93) | 7916 / 7927 / 7933* | 9028 / 8754* / 9049* / 9052** | **1.13** (mean) |
| fulfill-C-D2H | distB20 (37) | 13498 | 16208 | **1.20** |

\* повторы из A/B fresh-wait (WAIT=0/1300 — эффект НОЛЬ, ±0.14% STEP / ±1.7% SYNC шум);
\** повтор из prefix-свипа (prefix на SYNC не влияет).

**Ре-прогон на текущем main `77517a2c` (2026-07-15, запрос юзера, ТОТ ЖЕ рецепт:
EPIBTX(3) GG ENABLE real-delay 10k p1×t30, throttle НЕ применён — D2H=UNDEFINED
test-type, `active_nearest_fraction=1.0` подтверждён по CSV):**
| планер | STEP | SYNC_STEP | SYNC/STEP | заметка |
|---|---:|---:|---:|---|
| EPIBTX(3) | 11605 | 15591 | **1.34** | vs 7cb734f7: SYNC −3.8% (~шум), STEP −14.0% (вне шума) |
| **PEPIBTX_LNS(3)** (флагман) | 13120 | **15870** | **1.21** | LNS vs plain: STEP +13.1% (вне шума), SYNC +1.8% (шум) |

Знак SYNC>STEP **воспроизведён на обоих планерах** (EPIBTX 1.34, PEPIBTX_LNS 1.21; eval 1.17)
→ валидирует per-map `FULFILL_C = PEPIBTX_LNS + SYNC_STEP`. LNS бьёт plain в STEP (async-воркер
крутит MT-LNS на полном бюджете), в SYNC — в шуме (~80ms main-thread, LNS-луп почти не работает
→ портфель ≈ best-of-N + SYNC ≈ plain-SYNC; ровно как коммент config.hpp:2867). Лучшая ячейка —
**PEPIBTX_LNS + SYNC_STEP = 15870**. EPIBTX-абсолют ниже 5-недельного 7cb734f7-baseline (16208/13498)
— эволюция кода (конфиг идентичен, throttle не срабатывает: D2H=UNDEFINED, `active_nearest_fraction=1.0`).
STEP на D2H — диагностика, не сабмит-путь. Сырьё: `bench_results/20260715_fulfillC_D2H_{epibtx,pepibtx_lns}_modes/`.

**Доп. оси на D1H (STEP):** `LORR_PREDICT_DELAY_PREFIX=-1` → 7649 (**дефолт -3 лучше на +3.5%**);
`LORR_EPIBTX_DIJKSTRA_LAMBDA=0` → 7627 (**DHM-вклад на дистанс-задачах всего +3.8%** vs
+10-33% на random-стендах).

**ВЫВОД:** знак SYNC>STEP растёт с концентрацией задач (1.06→1.13→1.20; eval 1.17 внутри
D1H..D2H) → **eval fulfill-C = Distance-based task distribution**; random-стенды для C — не тот
тест. SYNC-edge = решение из факта каждые 10 тиков против слепого 10-тикового окна STEP при
быстром обороте errands. По стенду вкоммичен per-map override FULFILL_C = EPIBTX+SYNC_STEP
(config.hpp test_config_override, planning-46).

## A/B variant-датасет — plain EPIBTX depth × (STEP vs SYNC_STEP), ЛОКАЛЬНО (2026-07-13)

Focused-ресёрч вокруг **maze-A/B, room-A/B**. Variant-датасет (`scripts/generate_ab_variants.py`):
на эталон 4 варианта (-1/-2 uniform·seed, -3 short-haul BFS≤R, -4 multi-stop 3..5 errand),
меняется только taskFile → те же MAZE_A/B, ROOM_A/B per-test config. Группа `ab` (20 сценариев).
Прогон ЛОКАЛЬНО через benchmark.py (по запросу; не run_remote). Конфиг: **plain EPIBTX** d3/4/5,
mode из `--env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`, scheduler/executor/guidance = kDefaults
(TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG / guidance ENABLE), sim_ticks/budget эталонные, реальный delay,
p10×t1. 120 ячеек exit 0. Сырьё+разбор: `bench_results/ab_epibtx_step_vs_sync/` (+ `analyze_ab_step_sync.py`).

**SYNC_STEP > STEP на всех 4 картах.** Per-(scenario,depth) победы: **SYNC 38 / STEP 15 / tie 7** (из 60).
Средняя дельта SYNC−STEP: **d3 +5.2%, d4 +3.3%, d5 +1.1%** (raw Σfinished: d3 +3.9 / d4 +5.2 / d5 +4.3%).

Нормир. эффективность (finished/best-в-сценарии): **d4·SYNC 0.974 ≈ d3·SYNC 0.970** ≫ d4·STEP 0.946 >
d5·SYNC 0.945 > d5·STEP 0.934 > d3·STEP 0.926. **Лучшая единая политика — depth 4 (или 3) + SYNC_STEP.**

Заметки: (1) **depth 5 не окупается** — solve ×5 (room-A d5 avg 5.1ms vs d3 1.0ms) при том же budget
(budget_remaining_min ~284/600ms, НЕ упор в бюджет), finished ≤ d3/d4; у d5 SYNC-плюс схлопывается +
злые выбросы (room-B-4 −22%). (2) **maze-B эталон — STEP-коллапс на d3**: STEP 639 vs SYNC 889 (+39%),
варианты дают 840-960; текущий флагман держит maze-B в STEP (flip 2026-07-12) — локально худший угол.
(3) solve ≪ budget везде → plain EPIBTX недоиспользует бюджет; рост — через LNS-рефайнмент, не depth.
⚠ Вывод на PLAIN EPIBTX; перенос на STEP-флагман PEPIBTX_LNS требует отдельного mode-свипа.

### EPIBTX(4) SYNC_STEP — база на СЕРВЕРЕ (run_remote), 2026-07-13, planning-47

Первый **серверный** замер базы задачи 53 (прежние цифры выше — локальный benchmark.py).
Команда: `run_remote.sh --scenario-group ab --planners "EPIBTX(4)" --env-sweep
LORR_PLANNER_MODE=SYNC_STEP --parallel 8 --threads 2 --build-jobs 32`. 10000 тиков (стандарт,
`--steps` дефолт переопределяет табличные), реальный delay, budget per-scenario (maze-A 3000 /
maze-B 500 / room-A 600 / room-B 3000). 20/20 exit 0, schedule errors=0. Сырьё:
`bench_results/task53_epibtx4_sync_ab_20260713/` (CSV + 20 out.json + cell_logs).

| ячейка | finished | | ячейка | finished | | ячейка | finished | | ячейка | finished |
|---|--:|---|---|--:|---|---|--:|---|---|--:|
| maze-A | 445 | | maze-B | 891 | | room-A | 1672 | | room-B | 807 |
| maze-A-1 | 460 | | maze-B-1 | 936 | | room-A-1 | 1465 | | room-B-1 | 699 |
| maze-A-2 | 471 | | maze-B-2 | 974 | | room-A-2 | 1532 | | room-B-2 | 701 |
| maze-A-3 | 1963 | | maze-B-3 | 4983 | | room-A-3 | 17675 | | room-B-3 | 4917 |
| maze-A-4 | 169 | | maze-B-4 | 332 | | room-A-4 | 572 | | room-B-4 | 237 |
| **Σ** | **3508** | | **Σ** | **8116** | | **Σ** | **22916** | | **Σ** | **7361** |

Σ all 20 = **41901**. Диагностика (эталоны): maze motion 69-70% / cong_share_of_wait 96-97% /
planned_wait 8-11% / reassign 51-62%; room motion 36-46% / cong_share 46-53% / planned_wait 19-27% /
rot_oh 0.63 (room-A) / reassign 59-67% / plan_err 34k-72k (per-tick F-reject churn, не падения).
maze-B SYNC=891 ≈ локальный §2 (889) → перенос local→server совпал. Сверка с флагманом
(PEPIBTX_LNS STEP): эталоны maze-A 445 vs 407 (+9%), room-A 1672 vs 1365 (+22%), maze-B 891 vs 931
(−4%), room-B 807 vs 815 (−1%) — 1-run, шумит. **Это baseline-якорь для не-LNS свипов задачи 53.**

### LEAD_STEP по картам ПОСЛЕ sync-fallback фикса — orz/fulfill-B/bos/iron (2026-07-19, planning-53)
После фикса mid-period gridlock (коммит `88b7175c`) — свип `LORR_STEP_LEAD_TICKS`=0..3 (все карты
кроме fulfill-A имеют **action_cost=3** → lead=3≡STEP, lead=1,2 mid-period). EPIBTX d3, kDefaults
scheduler/executor/guidance, **p1×t30** (eval-режим), 10k, real delay, PULL_JSON=0. Все прогоны
БЕЗ единого нуля/коллапса → фикс держит mid-period на всех типах карт (warehouse/game/city/iron).

| карта (ac) | lead0 ≡SYNC | lead1 | lead2 | lead3 ≡STEP | best | LEAD>STEP? |
|---|--:|--:|--:|--:|---|---|
| orz (3, GAME) | 8107 | 8116 | 8216 | **8285** | STEP | нет (монотонно →STEP) |
| fulfill-B (3, WH) | 28727 | 33103 | **34356** | 33943 | lead2 | **+0.7%** (3 замера: lead2 34356/34113/34164 avg 34211 vs STEP 33943/33975/34002 avg 33973; min-lead2 34113 > max-STEP 34002 → вне within-run шума, но малый) |
| bos (3, CITY) | 15776 | **15988** | 15967 | 15760 | lead1 | +1.4% (плоско, шум) |
| iron (3, IRON) | 2163 | 2535 | **21964** | 21906 | lead2 | +0.3% (шум; SYNC/l1 коллапс-подобны — forward-roll нужен) |

fulfill-A (ac=5, отдельная секция выше): STEP(23176) лучший, LEAD не бьёт.

**Вывод:** (1) 🔧 **фикс sync-fallback универсален** — нулей нет ни на одной карте (без него p1×t30
mid-period коллапсировал бы, как на fulfill-A). (2) **LEAD mid-period НЕ даёт стабильного выигрыша
над STEP**: fulfill-B lead=2 +1.2% (единственный кандидат вне явного шума, нужен 2-й замер);
bos/iron — в пределах шума; orz/fulfill-A — STEP строго лучший. (3) iron: SYNC/lead=1 катастрофичны
(2163/2535 vs 22k) — forward-предсказание критично на iron (де-congest), порог резкий на lead=2.
Согласуется с fulfill-A-механизмом (больше lead = больше forward-роллинга = меньше congestion).

### LEAD_STEP(X) флагман PEPIBTX_LNS post-AIMD-removal + SMART + div-метрики (2026-07-19, planning-54)
После удаления AIMD budget-контроллера (`31e765ae`, корень low-X freeze) — свежий свип
`LORR_STEP_LEAD_TICKS`=0..ac на **флагмане PEPIBTX_LNS** (не plain!), предиктор **SMART** (зафиксирован),
10k, real delay, per-scenario budget, threading по карте, `PULL_JSON=1`. divergence-метрики
(node/pos/dir_miss, manhattan, block_ms) из per-boundary stepPlanner out.json (steady, skip 20 warmup
boundary) через `scripts/extract_step_metrics.py`. 2 сэмпла/карту (freeze стохастический). ⚠ Числа
НЕ сравнимы с §planning-53 выше (там plain EPIBTX d3; здесь LNS-флагман + per-map knobs). Дополняется
по картам инкрементально; сырьё — `loop_ideas/lead_step_flagship/runs/<map>_<date>/`.

| карта (ac, threading) | X0 SYNC | X1 | X2 | X3 | X4 | X5 STEP | best | node_miss@best | freeze? |
|---|--:|--:|--:|--:|--:|--:|---|--:|---|
| rand-A (5, p16t1) | 3191 | 13848 | 12100 | 13342 | 19377 | **19048** | STEP (X4≈5) | 3.5–4.5% | нет (block<move_tl) |
| bos (3, p2t16) | 16552 | **16730** | 16672 | 16331/6369❄️ | n/a | n/a | **X1** | 1.0% | STEP **ДА 1/2** |
| iron (3, p1t30) | 2135 | 2551 | **22314** | 6113❄️/21577✓ | n/a | n/a | **X2** | 0.3% | STEP **~50% стох** |
| orz (3, p1t30, SYNC-флагм) | **8006** | 7598 | 8326 | 2225❄️ | n/a | n/a | **SYNC (X0)** | 0.5% | STEP **ДА** |

**rand-A** (avg 2 сэмпла): STEP-эндпоинт пик (X4≈X5 budget-bound), LEAD low-X НЕ бьёт STEP (как
fulfill-A). X0 SYNC=3191 — SYNC·d4-коллапс (config.hpp:3079 «SYNC·d4 −28%»), НЕ freeze (throughput
0.31≠0). divergence монотонный низкий (0.8→4.5% node_miss с ростом X), block 82–89ms < move_tl(100)
везде → dead-tick нет. **Рекомендация: rand-A остаётся STEP (X=5=ac), LEAD-override не нужен.**

**bos** (2 сэмпла): **STEP-эндпоинт (X=3) стохастически ЗАМЕРЗАЕТ** — s1 здоров 16331, s2 dead-tick
collapse 6369 (node_miss 4.6%→**39.7%**, block 0→200ms>move_tl). X=1/2 детерминированно стабильны
(node_miss 1.0/2.6%). Throughput-плато 16.5–16.8k на X=0..2 (LEAD-выигрыш над SYNC маргинален ~1.5%;
главная ценность = устранение STEP-freeze). **Рекомендация: bos → LEAD X=1** (мин divergence 1.0% =
макс запас до срыва, throughput ≥ SYNC/STEP, не мёрзнет). Вторая карта (после fulfill-B) с этим паттерном.

**iron** (2 сэмпла свипа + 2 диагностики): **STEP мёрзнет СТОХАСТИЧЕСКИ ~50%** (свип 6111/6115 замёрзли;
диагностика 21577/22262 здоровы). **X=2 = золото** (22.3k, node_miss 0.3%, стабилен 2/2). X=0/1
structural-коллапс (iron нужен forward-roll de-congest — block здоров, планы валидны но congested; НЕ
freeze). **Рекомендация: iron → LEAD X=2**. ⚠ Диагностика X=3 (per-boundary серия): worker план ОТДАЁТ
(used_async=true, staged≈2.9), block≈110>move_tl но в здоровом прогоне freeze НЕТ → block>move_tl не
фатален сам по себе; node_miss 99%↔0.2% осцилляция = фазовый артефакт (manhattan_max=1, iron primitive=3).
Корень freeze — стохастический congestion/timing срыв, НЕ worker-miss. Третья карта с mid-X-оптимумом.

## Deadline-модель worker'а (planning-54/step-deadline-model, 2026-07-20)

Budget-система STEP/LEAD-worker'а удалена: worker останавливает ТОЛЬКО cooperative
`planner_solve_deadline` (arm на boundary-harvest = tick_entry+80ms; `LORR_STEP_COOP_YIELD`
default ON, =0 — легаси budget-ветка), `planner_deadline_reached()` во всех solve-циклах всех
планеров, launch STEP уехал с boundary на phase-1 тик (lead_override=period−1, mid-period
freeze-предикт). Детали/сырьё: `loop_ideas/lead_step_flagship/campaign_results.md` +
`bench_results/{fulfillB,bos,iron}_STEP_deadline_2026-07-20/` (корень репо).

Флагман CONFIG (PEPIBTX_LNS STEP + TOPK BACKGROUND + PRIORITY_TPG + GG ENABLE/PriorityField
PROGRAM), 10k тиков, real delay (SMART), форс LORR_PLANNER_MODE=STEP + нейтральная ось
LORR_SMOKE_SAMPLE (сэмплы):

| карта (threading) | сэмплы finished | dead_frac | used_async | block mean/p95 | вердикт |
|---|--:|--:|--:|--:|---|
| fulfill-B (p2t16) | **36456 / 36379 / 36551** | ≤0.0006 | 99.9% | 79-80 / ≤83 | freeze 0/3 (был ~50%); ≈LEAD2 36.7k |
| bos (p2t16) | **16711 / 16658** | ≤0.0006 | 99.9% | 79 / ≤80 | freeze 0/2 (был 1/2); ≈LEAD1 16.7k |
| iron (p1t30) | **22249 / 22300** | 0.0012 | 99.9% | 79 / ≤81 | freeze 0/2 (был ~50%); =LEAD2 22.3k. ⚠ aux-окно должно включать +80ms до arm (иначе GoalRows-слайс ×0.5 → −50% throughput без freeze, см. campaign) |

## Полный mode/X-свип на deadline-модели (planning-55/mode-x-sweep-deadline-model, 2026-07-20/21)

Кампания `loop_ideas/lead_step_flagship/next_campaign_mode_x_sweep.md` (журнал + вердикты),
сырьё `bench_results/modex_sweep_2026-07-20/` (корень репо). Конфиг всех ячеек: флагман
CONFIG (PEPIBTX_LNS + TOPK_HUNGARIAN_GREEDY BACKGROUND + PRIORITY_TPG + GG ENABLE /
PriorityField PROGRAM), per-map TestConfigOverride активны (throttle/tflow/d4/inherit),
10k тиков, real delay (SMART), per-scenario plan-budget; mode/X — env-ось
`LORR_PLANNER_MODE × LORR_STEP_LEAD_TICKS`. Threading: малые p16×t1, fulfill/bos p2×t16,
iron/orz p1×t30 серийно. Даты 2026-07-20/21.

### До фикса catch-up (код merge 380cca0d + 87a08c00)

| карта (ac) | SYNC | LEAD X1 | X2 | X3 | X4 | X6 | X8 | STEP |
|---|--:|--:|--:|--:|--:|--:|--:|--:|
| maze-A (10) | **487.5** ×4 (482-494) | 469/473 | 460+467/474 | 460/464 | 470 | 463 | 432 | 464.5 ×4 |
| maze-B (5) | **697.8** ×4 | 562 | 576 | 574 | 692 | — | — | 692.5 ×4 |
| room-A (3) | **1639.5** ×2 | 1655 | 1460 | — | — | — | — | 1475.0 ×2 |
| room-B (10) | 851.3 ×4 (829-873) | 853/851 | 896+831/789 | 842/846 | 803 | 833 | 789 | 797.3 ×4 |
| rand-A (5) | 2968-3088 ×4 (d4-коллапс) | 13542 | 13244 | 13441 | **19274** | — | — | **19274.3** ×4 |
| fulfill-A (5) | 9192/9298 | 12527 ❄0.19 | 15021 ⚠0.04 | 15421 | 6669 ❄0.20 | — | — | **24659** ×2 |
| fulfill-B (3) | 33327/33298 | 35701 | 17986 ❄0.33 | — | — | — | — | **36462** ×3 |
| bos (3) | 16621/16641 | 16742 | 10997 ❄0.33 | — | — | — | — | **16684.5** ×2 |
| iron (3) | 19452 ⚠0.035 | 2558 | **22313** | — | — | — | — | **22274.5** ×2→3 (22300) |
| orz (3) | 8117 | 7360 | 529 ❄0.33 | — | — | — | — | **8270** |

❄ = X=period−1 cold-start-замок (dead=1/period, worker не запущен ни разу; механизм и фикс —
в журнале кампании); ⚠ = fallback-штормы / sync-переливы. maze-A X2 «460+467/474» = прогон
1.1 + два refinement-сэмпла.

### После фикса (catch-up launch ON + sync-fallback OFF + World-MT), валидация

| ячейка | до | после | вердикт |
|---|--:|--:|---|
| fulfill-B LEAD X2 (p2t16) | 17986 ❄ | **36415** dead=0 | вылечен, ≈STEP |
| bos LEAD X2 (p2t16) | 10997 ❄ | **16549** | вылечен, ≈STEP |
| fulfill-A LEAD X2 (p2t16) | 15021 ⚠ | **15356** dead=0.001 | штормы ушли |
| fulfill-A STEP (p2t16) | 24659 | **25053** | без регрессии |
| fulfill-B STEP (p2t16) | 36462 | 36363 | в шуме |
| bos STEP (p2t16) | 16684.5 | 16662 | в шуме |

**Вердикты per-map (сабмит-конфиг):** малые (maze-A/B, room-A/B) — SYNC_STEP остаётся
(приор «STEP вернёт +7..27%» опровергнут); rand-A — LEAD X4 ≡ STEP (override валидирован);
fulfill-A/B, iron — STEP; bos — откат LEAD X2 → STEP (коллапс до фикса, паритет после);
orz — откат LEAD X1 → STEP (X1 −11% vs STEP 8270). fulfill-C — LEAD X3 сохранён
(probe-выбор, не перемерялся — 25k-правило).

### Пост-фикс дозамеры (финальный код planning-55: catch-up + fallback-off + World-MT + flat)

| ячейка (threading) | finished | dead | заметка |
|---|--:|--:|---|
| orz LEAD X2 (p1t30) | 8284 | 0.0003 | было 529 — вылечен |
| iron LEAD X2 (p1t30) | 22279 | 0.0009 | здоров и после фикса |
| orz STEP (p1t30) | 8278 | 0.0003 | регрессии нет |
| iron STEP (p1t30) | 22298 | 0.0009 | регрессии нет |
| rand-A LEAD X1/X2/X3/X4 (p16t1) | 12782/13376/13990/**19277** | 0 | X4 ≡ STEP; сабмит подтверждён |
| maze-B LEAD X1..X4 (p16t1) | 562/576/574/697 | 0.0005 | байт-в-байт pre-fix |
| maze-A LEAD X1/X2 (p16t1) | 475/468 | 0.001 | < SYNC 487.5 |
| room-A LEAD X1/X2 (p16t1) | 1586/1556 | 0.0003 | X2 1460→1556 от фикса; < SYNC |
| room-B LEAD X1/X2 (p16t1) | 854/807 | 0.001 | X1 ≈ SYNC (паритет) |
| fulfill-A STEP финал (p2t16) | **25139** | 0.0001 | лучший сэмпл; predict 20.9ms/36max, fill 1.0ms |
