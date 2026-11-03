# Planner baselines — эталоны по картам (fulfill / orz / iron)

Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md). Пути в `code`-спанах — от корня репо.

## fulfill-B (warehouse.domain, 5000 агентов)
threading: `--parallel 1 --threads 16` (крупная карта). Все ниже — 10000 тиков, реальный pDelay,
scheduler/executor/guidance = CONFIG-дефолты (TOPK_HUNGARIAN_GREEDY·BACKGROUND / PRIORITY_TPG /
GG ENABLE), planner mode STEP, depth 3.

| дата | planner | sched | exec | guid | mode | ticks | threading | finished | throughput | прим. |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-06-15 | EPIBTX | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | 29668 | 2.97 | baseline plain EPIBTX |
| 2026-06-15 | EPIBTX_LNS | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | 34712 | 3.47 | +17% над EPIBTX |
| 2026-06-16 | EPIBTX_LNS | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | **34789** | 3.48 | повтор (±шум vs 34712); baseline для MT-фикса |
| 2026-06-15 | PEPIBTX_LNS2 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | CRASH | — | SIGSEGV (adaptive-budget gate, ДО фикса) |
| 2026-06-16 | PEPIBTX_LNS2 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | **34732** | 3.47 | ✅ ПОСЛЕ ФИКСА: краша нет, ≈ EPIBTX_LNS (−0.16% = в пределах шума) |

**Заметки:** EPIBTX_LNS = одношаговый LNS destroy/repair + op_inherit warm-start (STEP async).
PEPIBTX_LNS2 = shared-main MT-LNS (threads=8 воркеров). До 2026-06-16 MT падал segfault'ом
(не был в `async_step_lns_enabled_here` → adaptive-бюджет off → dead-tick overflow). **ФИКС
2026-06-16** (executor_dispatch.cpp:2154, +`PEPIBTX_LNS2` в gate): краша нет, MT=34732 ≈
EPIBTX_LNS=34789 (−0.16%, шум) → цель «MT не хуже EPIBTX_LNS» ДОСТИГНУТА.

### depth=3 vs depth=4 A/B (2026-07-08, проверка глобального depth=4)
Флагман-конфиг (sched TOPK_HUNGARIAN_GREEDY·BACKGROUND / PRIORITY_TPG / GG ENABLE + PriorityField
PROGRAM), planner EPIBTX mode STEP, 10000 тиков, реальный pDelay, `--parallel 4 --threads 16`.
Мотив — todo/41: влезает ли dense-рычаг depth=4 в budget на больших картах.

| дата | map | depth | budget ms | finished | throughput | solve_avg ms | solve_max ms | vs depth3 |
|---|---|---|---:|---:|---:|---:|---:|---:|
| 2026-07-08 | fulfill-A | 3 | 5000 | **23249** | 2.325 | 61.6 | 99.1 | — |
| 2026-07-08 | fulfill-A | 4 | 5000 | 21269 | 2.127 | 118.7 | 200.2 | **−8.5%** |
| 2026-07-08 | fulfill-B | 3 | 900 | 33206 | 3.321 | 18.8 | 53.3 | — |
| 2026-07-08 | fulfill-B | 4 | 900 | **33620** | 3.362 | 30.3 | 76.6 | +1.25% (шум) |

Тот же A/B на флагман-планере **PEPIBTX_LNS** (mode STEP, MT):

| дата | map | depth | budget ms | finished | throughput | solve_avg ms | solve_max ms | dead_tk | vs depth3 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| 2026-07-08 | fulfill-A | 3 | 5000 | **25804** | 2.580 | 376.1 | 461.5 | 0.0039 | — |
| 2026-07-08 | fulfill-A | 4 | 5000 | 20254 | 2.025 | 356.0 | 489.5 | 0.0138 | **−21.5%** |
| 2026-07-08 | fulfill-B | 3 | 900 | 35908 | 3.591 | 216.6 | 269.3 | 0 | — |
| 2026-07-08 | fulfill-B | 4 | 900 | **35945** | 3.595 | 206.2 | 259.8 | 0.0034 | +0.1% (flat) |

**Вердикт: depth=4 глобально — НЕ сабмит (подтверждено на обоих планерах).** fulfill-A регресс
−8.5% (EPIBTX) / −21.5% (PEPIBTX_LNS, ещё хуже) на 10k агентов; fulfill-B flat/шум. Упор НЕ в
budget (solve_max << budget, dead_tick мал) — depth=4 честно даёт хуже throughput на плотной
координации (как tunnel на dense). Sanity: LNS d3 (25804) > EPIBTX d3 (23249) на fulfill-A = +11%,
подтверждает флагман-LNS. depth=4 остаётся гейтом только для dense-мелких (ROOM/RANDOM per-tick,
`LORR_STEP_PERIOD_SMALL_MAPS`).

### LNS-плато хвосты wake-queue A/B (2026-07-13, задача 29, ветка planning-46)
Флагман PEPIBTX_LNS mode **STEP** (форс `LORR_PLANNER_MODE=STEP`), within-run A/B,
10000 тиков, `--parallel 2 --threads 16`, per-scenario budget. Флаг
`LORR_PEPIBTX_LNS_WAKE_QUEUE` (default-off, коммит 4c7e698): будит depth-0 соседей
освобождённых клеток в follow_up. finished = `numTaskFinished`.

| дата | map | budget ms | wake0 | wake1 | Δ wake | прим. |
|---|---|---:|---:|---:|---:|---|
| 2026-07-13 | fulfill-A | 5000 | 24531 | **25470** | +3.83% | run1 (anchor=0) |
| 2026-07-13 | fulfill-A | 5000 | 25196 | 25344 | +0.59% | run2 (anchor=0) |
| 2026-07-13 | fulfill-B | 900 | 35414 | 35409 | −0.01% | flat |

**Вердикт: в пределах шума, default-off.** fulfill-A wake 2-run avg +2.2% но разброс
0.6-3.8% перекрывает fulfill MT-шум; fulfill-B flat. `noop_share` растёт, не падает
(механизм = больше коммитов, не меньше пустых). Разбор:
`loop_ideas/night_2026-07-13_campaign/task29_lns_plateau_tails.md`,
`readme/planners/results.md`.

## fulfill-C (warehouse.domain, 10000 агентов, action cost 10)
Первые локальные строки fulfill-C (до 2026-07-04 карта локально НЕ бенчилась — слепая зона).
Все ниже — 10000 тиков, реальный pDelay, plan-budget 3000ms (табличный), EPIBTX depth 3,
scheduler/executor/guidance = CONFIG (TOPK_HUNGARIAN_GREEDY sw=5 / PRIORITY_TPG / GG ENABLE),
PriorityField PROGRAM (дефолт). DHM: djl=`LORR_EPIBTX_DIJKSTRA_LAMBDA`; stl=3 на C неактивна
(stuck random-only гейт). Сырьё: `bench_results/fulfillC_mode_dhm_20260704/`.

| дата | planner | sched | exec | guid | mode | ticks | threading | finished | throughput | прим. |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-07-04 | EPIBTX djl=0 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p4×t16 | 10161 | 1.02 | DHM off |
| 2026-07-04 | EPIBTX djl=6 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p4×t16 | 11280 | 1.13 | DHM on = прод #54; **+11.0%** vs djl=0 |
| 2026-07-04 | EPIBTX djl=0 | CONFIG | CONFIG | CONFIG | SYNC_STEP | 10000 | p4×t16 | 10156 | 1.02 | паритет со STEP djl=0 |
| 2026-07-04 | EPIBTX djl=6 | CONFIG | CONFIG | CONFIG | SYNC_STEP | 10000 | p4×t16 | 9827 | 0.98 | DHM на SYNC вредит |
| 2026-07-04 | EPIBTX_LNS djl=6 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p4×t16 | 12173 | 1.22 | LNS ест бюджет (lns_avg 637ms/boundary); +7.9% vs plain |
| 2026-07-04 | **PEPIBTX_LNS+ALNS djl=6** | CONFIG | CONFIG | CONFIG | STEP | 10000 | p4×t16 | **12277** | 1.23 | **лучшая ячейка C; +8.8% vs plain** = флагман без override |
| 2026-07-04 | EPIBTX_LNS djl=6 | CONFIG | CONFIG | CONFIG | SYNC_STEP | 10000 | p4×t16 | 9437 | 0.94 | в SYNC LNS не итерирует (lns_avg 9.8ms) |
| 2026-07-04 | PEPIBTX_LNS+ALNS djl=6 | CONFIG | CONFIG | CONFIG | SYNC_STEP | 10000 | p4×t16 | 9987 | 1.00 | худший мод для всех типов |

**Заметки:** SYNC-гипотеза (#54, исторические +89..+135% эпохи #32/#40-#44) НЕ воспроизводится
на текущем коде — STEP догнал/обогнал SYNC после прокачек #47+ (f_edge51, lazy opmap,
PriorityField, DHM stuck-тюнинг); в SYNC LNS-луп структурно не получает окна (per-tick дедлайн).
Plain solve 30-65ms из 3000ms бюджета (1-2%) — и БЮДЖЕТ КОНВЕРТИРУЕТСЯ: LNS-семейство в STEP
+8-9% над plain → «plain > LNS на C» (основание override #52) опровергнут; кандидат — убрать
FULFILL_C из test_config_override. Подробно: [`results.md`](results.md) секции 2026-07-04
fulfill-C. Сырьё: `bench_results/fulfillC_mode_dhm_20260704/` + `fulfillC_planner_mode_20260704/`.

### fulfill-C-D2H «пчёлы» / oscillation (2026-07-13/14, planning-48, NO-DELAY p1×t30)
⚠ Отдельный режим: **`--delay disable`, p1×t30** (иначе, чем delay-enabled p4×t16 выше →
абсолюты НЕ сравнивать). EPIBTX(3) SYNC_STEP, GG ENABLE. Метрика bee = холостое кружение
(`scripts/bee_metric.py`). Between-run дисперсия ~7.5% → выводы по WITHIN-run дельтам.
Полный разбор iter0-9: [`epibtx/bee_fulfillc_research.md`](epibtx/bee_fulfillc_research.md).

| дата | конфиг (EPIBTX(3) SYNC_STEP) | finished | bee% | вердикт |
|---|---|---:|---:|---|
| 2026-07-13 | baseline (djl=6, op_type_neutral=0, inherit=24) | 45.5–46.1k | 6.1–6.2 | эталон; кружение 6× > loiter (1%) |
| 2026-07-13 | `op_type_neutral=1` | **502** | — | 💥 −99% (движ-bias критичен) |
| 2026-07-13 | DHM off (`dijkstra_warehouse=0`) | =base | =base | нейтрал (не драйвер пчёл) |
| 2026-07-13 | osc-priority boost (`OSC_BOOST_THR>0`) | −12..16% | ↑ | negative (boost пчеле backfire) |
| 2026-07-13/14 | `FREEZE_COMMITTED=1` + `INHERIT_BONUS=48` (plan-stability) | +0.07..+8.9% | ±шум | ⚠ В ШУМЕ (4 прогона: +1.78/+8.89/+0.81/+0.07%, load-артефакт SYNC_STEP; НЕ шипнуто) |

### fulfill-C delay-ladder (STEP vs SYNC_STEP, 2026-07-12)
Delay-стресс клоны fulfill-C (та же карта/старты/задачи, отличие — `delayConfig`).
frac агентов в delay ≈ pDelay×avg_dur (подтверждено). EPIBTX(3), 10000 тиков, real delay,
p4×t16, djl=6 (warehouse default). Сырьё: `bench_results/20260712_fulfillC_delay_ladder/`.

| сценарий | delayConfig | ~delay% | STEP | SYNC_STEP | Δ(SYNC−STEP) |
|---|---|---:|---:|---:|---:|
| fulfill-C | 0.003, 2–8 | 1.5% | **10438** | 10026 | −3.9% |
| fulfill-C-1 | 0.005, 6–18 | 6% | **9300** | 8392 | −9.8% |
| fulfill-C-2 | 0.009, 10–30 | 18% | **6137** | 5764 | −6.1% |
| fulfill-C-3 | 0.013, 12–40 | 34% | **4054** | 3507 | −13.5% |

**Вердикт:** STEP > SYNC_STEP на ВСЕХ уровнях delay (djl=6), SYNC относительно ХУЖЕ под
тяжёлым delay. Гипотеза «SYNC_STEP под delay = рычаг fulfill-C» ОПРОВЕРГНУТА локально.
⚠ Прежние клоны (C-1 0.01/50-100, C-2 0.02/100-200) ОБНУЛЯЛИ throughput (75-100% агентов
заморожены → 657/0 finished) — пересобраны 2026-07-12. Разбор: `loop_ideas/fulfill_c_delay/`.

## orz (game.domain orz900d, ~4000 агентов) — planner × mode × scheduler.mode (2026-06-24)
orz = единственная MapType::GAME, HM ~69 GiB → гонять **СЕРИЙНО** `--parallel 1 --threads 16`
(2 инстанса = ~120 GB = OOM-грань; см. память `project_orz_ram_serial`). 10000 тиков,
реальный pDelay, scheduler=TOPK_HUNGARIAN_GREEDY, executor=PRIORITY_TPG, guidance=ENABLE,
source_weight=5, dijkstra_lambda=6, stuck_lambda=3 (дефолты). Прогон `20260623T222700Z`.
Ячейка orz @10k ≈ 15 мин (LNS ~21 мин). ⚠ Локальные orz-числа НЕ равны eval (#25 eval=12015),
но КОРРЕЛИРУЮТ — меряем относительную дельту над main.

**2026-07-04 — 2×2 после снятия orz-override (p2×t16, сервер 193GB — две orz-ячейки ok):**

| дата | planner | mode | ticks | threading | finished | прим. |
|---|---|---|---|---|---|---|
| 2026-07-04 | PEPIBTX_LNS+ALNS | STEP | 10000 | p2×t16 | 5681 | флагман (прод после снятия override) — ХУДШАЯ ячейка; solve 318ms > окна 295ms; коллапс к концу (см. bench_results/orz_flagship_matrix_20260704/) |
| 2026-07-04 | PEPIBTX_LNS+ALNS | SYNC_STEP | 10000 | p2×t16 | 6161 | |
| 2026-07-04 | EPIBTX | STEP | 10000 | p2×t16 | 6140 | |
| 2026-07-04 | **EPIBTX** | **SYNC_STEP** | 10000 | p2×t16 | **6303** | = старый override-конфиг, лучший (+9.9% над флагманом); ≈6264 из #52-валидации ✓ |

**Вердикт: снятие orz-override −9.9% локально; рекомендация — вернуть (EPIBTX+SYNC_STEP).**

| planner | planner.mode | scheduler.mode | finished | vs baseline |
|---|---|---|--:|--:|
| **EPIBTX** | **SYNC_STEP** | **DEFAULT** | **5620** | **+33.5%** |
| EPIBTX | SYNC_STEP | BACKGROUND | 5575 | +32.4% |
| EPIBTX | STEP | BACKGROUND | 4672 | +11.0% |
| EPIBTX | STEP | DEFAULT | 4656 | +10.6% |
| PEPIBTX_LNS | STEP | DEFAULT | 4266 | +1.3% |
| PEPIBTX_LNS | STEP | BACKGROUND | **4210** | **baseline = текущий main (CONFIG)** |

**Вывод Exp1:** на orz **mode SYNC_STEP = доминирующий рычаг (+20%)**, plain EPIBTX > LNS
(+9%), scheduler.mode нейтрален (шум ~1%).

**Exp2-3 (ablation+sweep на EPIBTX+SYNC_STEP+DEFAULT):** dijkstra_lambda=0 (+1.5%) +
stuck_lambda=0 (+2.4%) → both-off **5805** (post-#25 фичи, тюненные на RANDOM/dense, мягко
вредят orz). source_weight sweep: sw=5 оптимум (sw1=5526<sw3=5607<**sw5=5801**>sw7=5674).
sw=5 повторил both-off (5801≈5809) → разброс 0.1% (SYNC_STEP+DEFAULT низкошумный).

### ⭐ orz-ОПТИМУМ: `EPIBTX + SYNC_STEP + scheduler.mode=DEFAULT + DIJKSTRA_LAMBDA=0 + STUCK_LAMBDA=0 + sw=5` = **5805 = +37.9% над main (4210)**
Env: `LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=SYNC_STEP LORR_SCHEDULER_MODE=DEFAULT LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_EPIBTX_STUCK_LAMBDA=0`.
Реконструирует #25 (eval 12015 = EPIBTX+SYNC_STEP до post-#25 stuck/dijkstra-регрессий).

**Exp4 (minimal-gate):** LNS+SYNC_STEP=4420 (лишь +5% над main) ≪ EPIBTX+SYNC_STEP=5620 →
полный выигрыш требует planner=EPIBTX (не только mode-flip). ⚠ **Конфликт с флагманом
(orz→EPIBTX+SYNC_STEP vs fulfill→LNS+STEP) по planner+mode → решение юзеру по map-гейту.**

### ✅ SHIPPED (planning-3, коммит 6ba7247f): stuck/dijkstra random_only=true
Флагман-совместимый кусок выигрыша БЕЗ гейта: stuck_lambda+dijkstra_lambda были post-#25,
тюнились на RANDOM/dense, активны на orz и вредили. Флип `random_only` false→true
(config.hpp:1514,1557) выключает их на non-RANDOM (dijkstra — non-RANDOM-non-warehouse, gate
сохраняет fulfill). **Флагман orz: 4210 → 4690 = +11.4% (подтверждено новыми дефолтами, без env).**
Регрессия: dense Σ8 +0.06%, fulfill-B ±0.07%, simple нейтрал. iron дефолт крашит Signal11
(pre-existing). Откат env. **Остаётся финальный full test-system (fulfill-A/C, bos, tunel).**
Разбор: `solution/readme/planners/results_orz.md`, `loop_ideas/orz_improvement/`.

### ⭐ INFINITY-кампания iter6 (2026-06-28) — SHIPPED orz→SYNC + DHM-off override
Конфиг базы: planner **EPIBTX d3** (flagship `.type`), scheduler **TOPK_HUNGARIAN_GREEDY +
mode=BACKGROUND** (flagship), executor PRIORITY_TPG, guidance **GG ENABLE**, map orz900d (GAME,
~4000 агентов), **10000 тиков**, реальный pDelay, threading `--parallel 2 --threads 16` (within-run
A/B) либо `--parallel 1` (RAM-serial). source_weight=1 (TOPK flagship).

**Рычаг = mode SYNC_STEP, +8%.** 4 within-run A/B (mode подтверждён bridge-логом): STEP→SYNC
Exp A 5787→6251 (+8.0%), Exp G 5759→6228 (+8.1%), Exp H 5874→5833 (−0.7% выброс), Exp I
5909→6428 (+8.8%). SYNC выигрывает 3/4. Независимое подтверждение — **eval-рекорд #25
(EPIBTX+SYNC=12015 orz = all-time Line Honours)**. ⚠ orz-шум **BETWEEN-run ~9%**, within-run
~0.4% → A/B мерить в ОДНОМ benchmark.py-ране; pull через **`PULL_JSON=0`** (finished в CSV).

**SHIPPED** (config.hpp `test_config_override(ORZ)`): `{.planner_mode=SYNC_STEP,
.disable_congestion=true}`. Гейт по `TestType::ORZ` (не GAME) → **bos НЕ тронут** (STEP, #43-best).
Флагман `.type=EPIBTX` (plain, не LNS) → override воспроизводит #25-конфиг (EPIBTX+SYNC). bos/iron/
fulfill остаются STEP. `disable_congestion` зануляет epibtx dijkstra/stuck/anticipatory-лямбды для
orz **явно** (env-precedence: только если LORR_EPIBTX_*_LAMBDA не задан). NB: на текущих дефолтах
DHM на orz и так off (reactive λ=6.0/stuck λ=3.0 гейтятся `*_random_only=true` → orz≠RANDOM;
anticipatory/hm_congestion/scheduler-DHM λ=0 глобально) → правка **no-op для нынешнего сабмита**,
её ценность = робастность к флипу `dijkstra_random_only=false`.

**Отрицательное знание (вычеркнуто):** DHM на orz — любой λ>0 рушит −61% (heatmap: congestion
уводит scheduler ОТ нужных коридоров-чокпойнтов); scheduler-swap (MULTI/LNS/GREEDY бьют TOPK +8%
в DEFAULT, но в флагман-BACKGROUND TOPK≥MULTI — mode-зависимо, не переносится); source_weight/
lookahead_pct/queue_depth/stability_bonus — within-run шум ~0.4%; **f_edge_mask=59** +6% orz но
−4.8% малые (rand −6÷9%) → orz-специфичен, юзером отброшен. Разбор: `results_orz.md`,
`loop_ideas/orz_improvement/iter6_infinity.md`.

## iron — lazy OperationsMap fix (2026-06-27)

Сабмит #49 (lazy OperationsMap, OOM-fix) перестраивал per-agent строки КАЖДЫЙ solve →
iron plan>budget → **0 задач** (на eval). Фикс: кэш строк между solve'ами +
FIFO-cap по `LORR_OPMAP_LAZY_BUDGET_MB` (default 8192). Разбор —
[`solution/readme/planners/results.md`](results.md).

| дата | карта | planner | mode | sched | exec | guid | ticks | threading | budget | finished | RAM peak | заметка |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-06-27 | iron | EPIBTX d3 | STEP | CONFIG (TOPK_HUNG_GREEDY) | CONFIG (PRIORITY_TPG) | CONFIG (ENABLE) | 10000 | p1×t16 | 3000 (таб.) | **18241** (thr 1.82) | 73 ГБ | фикс lazy opmap; 0→18241; exit 0; lazy auto (est 19.9GB), eviction активно (pop 3.82M<cap), fallback=0; sched_err 44, planner_err 343864 (норм F-reject churn) |
| (сабмит #49) | iron | depth 4 | STEP | — | — | — | — | eval | — | **0** | OOM/0 | broken lazy (per-solve rebuild) |

Шум: 1-run крупная карта ~1-3%, но 0→18241 — далеко вне шума. Прогон depth 3 (bench
default); сабмит depth 4 (cap так же держит opmap ≤8ГБ, RAM safe) — depth-4 iron не прогонялся.
