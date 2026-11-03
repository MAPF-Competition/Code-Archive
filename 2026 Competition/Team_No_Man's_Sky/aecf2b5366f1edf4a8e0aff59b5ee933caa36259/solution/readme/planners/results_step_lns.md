# STEP-pipeline, EPIBTX_LNS dead-ticks/adaptive, fulfill-замеры

> Вынесено из [`results.md`](results.md) (раздел разросся). Индекс и краткие итоги — там.

## SIM_SYNC oracle на fulfill (delay enable, 10k, threads 32)

Эксперимент «что если planner видит реальные позиции» (SIM_SYNC) против
baseline SYNC_STEP (shipped-режим — STEP, см. [`results_mode_campaign.md`](results_mode_campaign.md); SYNC_STEP здесь как
синхронный baseline сравнения). **Вывод: perfect sync проигрывает по throughput.**

| | fulfill-A (10000 агентов) | fulfill-B (5000 агентов) |
|---|---|---|
| **SYNC_STEP tasks** | **15897** | **21201** |
| **SIM_SYNC tasks** | 14270 (−10.2%) | 19379 (−8.6%) |
| SYNC_STEP planner errors | 1 189 186 | 530 297 |
| SIM_SYNC planner errors | 62 092 (−95%) | 26 059 (−95%) |
| SYNC_STEP pos_miss% | 92 | 92 |
| SIM_SYNC pos_miss% | 78 | 86 |
| SYNC_STEP avg planner ms | 0.74 | 0.65 |
| SIM_SYNC avg planner ms | 98 | 33 |

**Интерпретация:** EPIBTX полагается на speculative predict для
reservation-координации (резервирует будущие клетки «агент уедет → сосед
займёт»). Реальное-сейчас планирование близоруко → −10% задач на плотном
warehouse, хоть planner errors и падают в ~20×. Eval-скор = throughput,
invalid actions не штрафуются → **рассинхрон НЕ главная проблема fulfill**.

Точки роста fulfill (по данным): W% ~30% (idle reduction), planner quality
под warehouse-топологию, scheduler matching на 10000 агентов.

## fulfill SYNC_STEP baseline (10k)

| | delay enable | delay disable |
|---|---|---|
| fulfill-A (10000) | 15897 | 16182 |
| fulfill-B (5000) | 21201 | 21750 |

Delays режут throughput всего −2%, но раздувают planner errors ×5 (источник
`[Invalid Actions]`).

### fulfill-A/B EPIBTX STEP vs SYNC_STEP (2026-06-22, CONFIG-флагман, `--parallel 2 --threads 16`)
10k тиков, budget config (A=5000ms/B=900ms), реальный delay. Архивы
`bench_results/fulfill{A,B}_epibtx_step_sync_20260622/`, реестр — BENCHMARK_BASELINES.md.

| scenario | mode | finished | throughput | wait_share | motion_ratio | stuck% | solve_ms avg |
|---|---|--:|--:|--:|--:|--:|--:|
| fulfill-A (10000 аг) | **STEP** | **19248** | 1.925 | 0.181 | 0.58 | 0.09 | 170 ms |
| fulfill-A (10000 аг) | SYNC_STEP | 13827 | 1.383 | 0.367 | 0.42 | 12.91 | (n/a) |
| fulfill-B (5000 аг) | **STEP** | **29540** | 2.954 | 0.101 | 0.78 | 0.0 | 63 ms |
| fulfill-B (5000 аг) | SYNC_STEP | 25020 | 2.502 | 0.167 | 0.69 | 0.0 | (n/a) |

**STEP выигрывает на ОБЕИХ** (A +39.2%, B +18.1%). **Тренд по числу агентов**: SYNC
отстаёт −28.2% (10000) → −15.3% (5000) → ≈0 (≤1500 аг, см. mode-campaign) — меньше
агентов → SYNC ближе, но не обгоняет. На fulfill-A SYNC замораживает 12.91% агентов,
на fulfill-B stuck=0, но STEP всё равно лучше за счёт routing (motion_ratio +, wait_share −).

**Механизм (по полному дампу метрик — НЕ таймаут и НЕ executor-idle):** разрыв = в
КАЧЕСТВЕ плана, не во времени. **Бюджет не лимитирует** — solver A=170ms (max 241)
из 5000, B=63ms из 900 → простаивает >90% бюджета; `dead_tick≈0`, `idle_agent_share`
одинаков → executor НЕ голодает. SYNC строит хуже: на fulfill-A замораживает 12.91%
агентов (vs 0.09%), везде ниже motion_ratio и выше planner.wait_share (планер чаще
пасует в WAIT). **Гипотеза почему:** async STEP-воркер крутит solver не блокируя
executor и разруливает заторы, синхронный SYNC получает меньше эффективного
solve-времени → застревает. Прямо solve-время SYNC не измерить — telemetry-пробел
owned-инстанса. STEP=19248 на fulfill-A ≈ прежний baseline ~19700 (шум ~1-3%).
bad_exit=0, OOM нет (RAM ≤27/125GB).

### Полный дамп метрик fulfill-A/B × STEP/SYNC_STEP (2026-06-22)
Сырьё: `bench_results/fulfill{A,B}_epibtx_step_sync_20260622/`. budget A=5000ms / B=900ms.

| метрика | A·STEP | A·SYNC | B·STEP | B·SYNC |
|---|--:|--:|--:|--:|
| finished | 1.925e+04 | 1.383e+04 | 2.954e+04 | 2.502e+04 |
| throughput | 1.925 | 1.383 | 2.954 | 2.502 |
| F | 4.187e+06 | 3.436e+06 | 2.416e+06 | 2.642e+06 |
| R | 2.136e+06 | 1.933e+06 | 8.626e+05 | 1.047e+06 |
| C | 9.608e+05 | 9.584e+05 | 4.683e+05 | 6.36e+05 |
| w (WAIT) | 2.987e+06 | 2.778e+06 | 1.447e+06 | 1.826e+06 |
| total actions | 1.027e+07 | 9.106e+06 | 5.194e+06 | 6.151e+06 |
| avg step time ms | 73.37 | 46.67 | 51.65 | 43.33 |
| avg planner time ms | 0.7989 | 0.6941 | 0.5206 | 0.5023 |
| avg executor time ms | 0.2494 | 0.2803 | 0.1427 | 0.14 |
| planner errors | 1.472e+06 | 1.103e+06 | 4.924e+05 | 5.798e+05 |
| pos miss % | 91.07 | 80.76 | 93.73 | 90.07 |
| node miss % | 96.9 | 85.86 | 97.33 | 94.89 |
| motion.dead_tick_fraction | 0.0011 | 0.0027 | 0 | 0.0001 |
| motion.stuck_agent_pct_500t | 0.09 | 12.91 | 0 | 0 |
| motion.congestion_share_of_wait | 0.9233 | 0.9604 | 0.8647 | 0.9158 |
| motion.motion_ratio | 0.5825 | 0.4234 | 0.7781 | 0.6892 |
| motion.rotation_overhead | 0.3811 | 0.4682 | 0.1425 | 0.1921 |
| motion.util_std | 0.03412 | 0.03997 | 0.01407 | 0.04316 |
| planner.motion_ratio | 0.5961 | 0.4345 | 0.7877 | 0.7008 |
| planner.wait_share | 0.1808 | 0.3673 | 0.1011 | 0.1668 |
| planner.f_reject_rate | 0.0228 | 0.02538 | 0.0121 | 0.01655 |
| planner.epibtx.calls | 2000 | — | 3334 | — |
| planner.epibtx.planned_wait_share | 0.1907 | — | 0.08847 | — |
| planner.epibtx.solve_ms_avg | 170 | — | 63.19 | — |
| planner.epibtx.solve_ms_max | 241 | — | 127 | — |
| scheduler.idle_agent_share | 0.02753 | 0.02474 | 0.01687 | 0.01541 |
| scheduler.unfinished_task_pct | 43.8 | 52.03 | 20.25 | 23.06 |
| scheduler.avg_service_ticks | 3415 | 3764 | 1788 | 1884 |
| scheduler.reassignment_rate | 0.646 | 0.6035 | 0.6765 | 0.6549 |
| executor.avg_ms | 0.2494 | 0.2803 | 0.1427 | 0.14 |
| executor.max_ms | 0.8355 | 5.657 | 5.604 | 0.2345 |
| exit code | 0 | 0 | 0 | 0 |
| wall time s | 733.7 | 466.7 | 516.5 | 433.3 |

### EPIBTX_LNS fulfill-A × STEP/SYNC_STEP (2026-06-22, budget 5000ms, p2×t16)
Архив `bench_results/fulfillA_epibtxlns_step_sync_20260622/` (+ full_metrics.md).

| mode | finished | throughput | wait_share | motion_ratio | stuck% | solve_ms avg |
|---|--:|--:|--:|--:|--:|--:|
| **STEP** | **21419** | 2.142 | 0.235 | 0.55 | 0.65 | 378 ms |
| SYNC_STEP | 13993 | 1.399 | 0.364 | 0.42 | 9.09 | (n/a) |

**STEP +53.1%** — разрыв ШИРЕ не-LNS (+39.2%). Главное: **LNS окупается ТОЛЬКО в STEP**
(LNS·STEP 21419 = **+11.3%** над EPIBTX·STEP 19248), а в SYNC почти ноль (LNS·SYNC 13993 =
**+1.2%** над EPIBTX·SYNC 13827). Причина та же: синхронный SYNC стартвит LNS — 9.09% агентов
застряли (vs 0.65% у STEP), LNS-итерации не успевают развести заторы. solve_ms·STEP вырос
170→378 ms (LNS жрёт больше бюджета, всё ещё <5000). bad_exit=0, OOM нет, dead_tick≈0 —
краш-риск SYNC·LNS (blocking 5000ms/boundary) не реализовался.

### EPIBTX_LNS fulfill-B × STEP/SYNC_STEP (2026-06-22, budget 900ms, p2×t16)
Архив `bench_results/fulfillB_epibtxlns_step_sync_20260622/` (+ full_metrics.md).

| mode | finished | throughput | wait_share | stuck% | vs EPIBTX·mode |
|---|--:|--:|--:|--:|--:|
| **STEP** | **34546** | 3.455 | 0.129 | 0.0 | **+16.9%** (29540) |
| SYNC_STEP | 26888 | 2.689 | 0.214 | 2.74 | **+7.5%** (25020) |

**STEP +28.5%** (уже не +53% как на fulfill-A — разрыв сужается с меньшим числом агентов).
**LNS·SYNC прирост растёт A→B: +1.2% → +7.5%** — на fulfill-B SYNC меньше стартвится (stuck
2.74% vs 9.09% на A), LNS успевает помочь. Но STEP·LNS прибавляет больше (+16.9%).

### Сводка fulfill A/B × EPIBTX/EPIBTX_LNS × STEP/SYNC (2026-06-22)
| | EPX·STEP | EPX·SYNC | LNS·STEP | LNS·SYNC |
|---|--:|--:|--:|--:|
| fulfill-A (10000) | 19248 | 13827 | **21419** | 13993 |
| fulfill-B (5000) | 29540 | 25020 | **34546** | 26888 |

**Выводы:** (1) **STEP выигрывает у SYNC всегда** (gap A +39→+53%, B +18→+28% — шире с LNS, у́же с
меньшим N). (2) **Глобальный максимум fulfill = EPIBTX_LNS·STEP.** (3) **LNS окупается всегда в STEP**
(+11–17%), а в SYNC — только при меньшем N (A +1.2% → B +7.5%). (4) Краша/OOM нет ни в одной из 8
ячеек. **Рекомендация для fulfill: EPIBTX_LNS·STEP.**

---

# Backlog идей улучшения STEP+EPIBTX (2 агента, 2026-06-01)

Ключевой факт: **planner простаивает >99% бюджета** (0.74ms из 900-5000ms) →
горизонт/скоринг почти бесплатны. **W%~30% idle** — главный источник потерь.

## Solver-внутренности (агент A)
| # | Идея | Где | Эффект | Risk |
|---|------|-----|--------|------|
| ⭐ | depth 3→4 (бюджет пустой, +1 примитив горизонта) | config.hpp:1108 / LORR_EPIBT_DEPTH | +3-8% fulfill/maze | низкий (проверить iron RAM) |
| ⭐ | idle-tail penalty в smart_dist (порт epibt23, param есть, не подключён) | epibtx.cpp:544 | +2-5% maze-A/B+room-A/B+rand-A/B/C/D+fulfill | низкий |
| ⭐ | op_weight λ-sweep per-карта (λ=1 хорош fulfill, room −32/41%) | epibtx.cpp:557 / LORR_MSEPIBTX_OP_WEIGHT_LAMBDA | обнулить room-регрессию | низкий |
| | early-hit bonus (порт epibt18) | epibtx.cpp:544 | +1-3% warehouse | низкий |
| | congestion-EMA cross-tick (порт epibt15) | epibtx.cpp:531 + bridge state | +2-6% maze-A/B+room-A/B+rand-A/B/C/D | средний |
| | STUCK_TIEBREAK=1 (anti-starvation, env-gated OFF) | epibtx.cpp:1317 | +1-3% fulfill | низкий |
| | WAIT_RETRY_STUCK_SORT=1 + passes↑ | epibtx.cpp:2118,2137 | +1-2% maze-A/B+room-A/B+rand-A/B/C/D | низкий |

## STEP-pipeline (агент B)
Важно: **в STEP/SYNC_STEP PRIORITY_TPG выключен** (next_command_step_planner ставит GO всем,
predict_resolve не зовётся); коллизии чистят только head_conflict_guard + STEP_STALE_FLUSH.

| # | Идея | Где | Эффект | Risk |
|---|------|-----|--------|------|| ⭐ | STEP_STALE_FLUSH лаг 1 тик + пустой staged до boundary → reanimate greedy-1-step | executor_dispatch.cpp:3181 | -idle/-errors fulfill+maze-A/B+room-A/B+rand-A/B/C/D | средний |
| ⭐ | resync-divergent → greedy-1-step вместо пустого staged (pos_miss 92% → массовый idle) | executor_dispatch.cpp:2865 (LORR_ASYNC_STEP_RESYNC) | +2-5% fulfill | низкий |
| | boundary теряет 1 sim-tick (wait_until>action_time→move_all_wait) | executor_dispatch.cpp:2833 | +1/ac throughput | средний |
| | scheduler: на N≥2000 (fulfill) падает на чистый GREEDY, Hungarian off | config.hpp:1294 topk_hungarian | +1-4% fulfill | средний |

Поправки агентов: scheduler уже TOPK_HUNGARIAN_GREEDY (не nearest); на N≥2000 fallback на GREEDY.

---

# EPIBTX_LNS в STEP (LORR_ASYNC_STEP_LNS), delay enable, 10k

EPIBTX_LNS : public EPIBTX (наследует WAIT_RETRY/chain push); solve(seed) =
EPIBTX::solve() baseline + LNS-loop до end_time.

| family | LNS off | LNS on | Δ |
|---|---:|---:|---|
| simple-1..8 | 805 | 171 | **−79% ☠** |
| tunnel-2..24 | 3911 | 4682 | **+20% ✓** |
| maze-A/B+room-A/B+rand-A/B/C/D | 33297 | 36452 | +9.5% (rand +11-16%, НО maze-A −96%, room-B −72%) |

**Диагноз коллапса (НЕ качество планов):** dead_tick=0.495 на maze-A/room-B
LNS-on (агенты заморожены половину тиков) vs 0.000 на rand-A LNS-on. LNS
жрёт весь plan-budget каждый раунд → на maze-A/room-B (короткий boundary-
интервал) async-worker отдаёт план с опозданием → каждый 2-й раунд staged
пустой → idle-коллапс. На rand (1500 агентов, длинный интервал) LNS успевает
→ +16%. **Фикс: ограничить дедлайн LNS в async-worker boundary-интервалом**
(async_step_planner.cpp), не полным budget. Тогда LNS-gains без коллапса.

## 2026-06-01 — реальный диагноз коллапса (НЕ «опоздание плана», а dead ticks) + adaptive-фикс

> ⚠️ Предыдущий «фикс» («ограничить дедлайн boundary-интервалом») **уже был
> реализован** ([executor_dispatch.cpp `launch_async_step_solve_after_guard`](../../src/executor/executor_dispatch.cpp))
> — бюджет worker'а = `action_cost*action_time-20` (boundary-интервал), а не
> полный plan-budget. И коллапс мерился УЖЕ с этим + с busy-wait
> (commit 4ab218d). Значит, корень другой.

**Корень (подтверждён логом heartbeat, см. ниже):** симулятор не спит; main
блокируется в `wait_until` на boundary, ожидая worker. С LNS worker крутится
~весь бюджет (979мс при ac=10) → `block_ms` (sync_consume) огромен → каждое
превышение `move_time_limit`=100мс (`Simulator::move`, src/Simulator.cpp:141)
режет в dead ticks (все агенты W). На sparse-картах (maze-A 50 аг., room-B 200)
`block_ms≈599` → **~5 dead ticks/boundary** → idle-коллапс. На dense (rand-C
1500 аг.) δ (реальное wall-время paced-цикла) велик → worker оверлапит →
`block_ms≈0` → 0 dead ticks → LNS-выигрыш виден.

`dead_tick=0.495` из старого диагноза — это смесь timeout-W (тайминг) и plan-W;
старый текст приписал всё «опозданию плана». Реальный механизм — **dead ticks
от блокировки main-потока**, не пустой staged (`got_async=1.00` всегда!).

**Логирование** (env-gated, авто-on при LNS): heartbeat в stderr →
`logs/runs/*.log`: `got_async`, `worker_ms` (когда worker завершился),
`block_ms` (насколько main блокировался = «опоздание»), `dead_ticks~`.
Env `LORR_STEP_PLANNER_LOG=1`, `LORR_STEP_PLANNER_LOG_PERIOD=N`.

**Adaptive worker-бюджет** ([executor_dispatch.cpp](../../src/executor/executor_dispatch.cpp)
`step_lns_budget_controller`, env `LORR_ASYNC_STEP_LNS_ADAPTIVE`, авто-on при
LNS): AIMD держит `block_ms` ниже `move_time_limit` → ~0 dead ticks. На dense
бюджет растёт до cap (worker оверлапит paced-цикл, full LNS); на sparse сжимается.

**Diag bench v1 (5000 ticks, delay enable, --parallel 6, контроллер target=80):**

| карта | LNS off | LNS on (broken) | LNS on + adaptive | block_ms on/adapt | dead~/100b on/adapt |
|---|---:|---:|---:|---:|---:|
| maze-A (ac=10, 50)  | 185 | **8** (−96%) | 130 | 599 / 73 | 500 / 51 |
| room-B (ac=10, 200) | 331 | **77** (−77%) | 300 | 597 / 67 | 500 / 48 |
| rand-C (ac=3, 1500) | 7515 | 8568 (+14%) | 8298 (+10%) | 0 / 0 | 0 / 0 |

Adaptive убирает катастрофу (8→130, 77→300) и держит dense-выигрыш. Остаток на
maze-A (130<185) — от residual dead ticks (block max 274>100). v2 контроллер:
target≈move_tl/5≈20мс + AIMD cut ×0.7 при block>move_tl → загнать dead→0.

**Diag bench v2 (5000 ticks, delay enable, --parallel 6, AIMD target≈20):**

| карта | LNS off | LNS on (broken, adaptive=0) | LNS on + adaptive-v2 | block_ms adapt | dead~/100b adapt |
|---|---:|---:|---:|---:|---:|
| maze-A (ac=10, 50)  | 175–180 | **6** (−97%) | **192** (≥baseline) | avg 19 / max 62 | **0** |
| room-B (ac=10, 200) | 331 | **63** (−81%) | **337** (≥baseline) | avg 18 / max 61 | **0** |
| rand-C (ac=3, 1500) | 7037–7350 | 8592 (+18%) | **8205** (+12%) | 0 / 0 | 0 |

**Итог фикса:** adaptive-v2 (AIMD, авто-on при LNS) **полностью устраняет
коллапс** (maze-A 6→192, room-B 63→337) и держит dense-выигрыш (rand-C +12%).
0 dead ticks (block max <100 на sparse, =0 на dense, где worker оверлапит
paced-цикл и budget держится на cap). На sparse worker всё равно получает
~940мс LNS (block≈19) → LNS-on теперь **≥ LNS-off** везде. EPIBTX_LNS стал
шиппабельным в STEP.

**Дефолты env:** `LORR_ASYNC_STEP_LNS_ADAPTIVE` авто-on при `LORR_ASYNC_STEP_LNS=1`
(=0 → broken baseline для сравнения). `LORR_ASYNC_STEP_LNS_BUDGET_MS=N` —
жёсткий override. `LORR_ASYNC_STEP_LNS_TARGET_MS=N` — целевой block (default
move_tl/5). `LORR_STEP_PLANNER_LOG=1` + `LORR_STEP_PLANNER_LOG_PERIOD=N` — лог.

> **УСТАРЕЛО (2026-07-20, planning-54/step-deadline-model):** вся budget-система
> (AIMD-контроллер, `LORR_ASYNC_STEP_LNS_BUDGET_MS`, cap-формулы) удалена —
> worker останавливает только cooperative-дедлайн `planner_solve_deadline`
> (`LORR_STEP_COOP_YIELD`, default ON; =0 — компактная легаси budget-ветка).
> См. [`loop_ideas/lead_step_flagship/campaign_results.md`](../../loop_ideas/lead_step_flagship/campaign_results.md).

**Broad maze-A/B+room-A/B+rand-A/B/C/D validation (run 3, 5000 ticks, delay enable, --parallel 8):**
plain EPIBTX (LNS off) vs EPIBTX_LNS + adaptive-v2 (авто-on). Один и тот же
binary, env-sweep `LORR_ASYNC_STEP_LNS=0,1`.

| карта | LNS off | LNS on + adaptive | Δ |
|---|---:|---:|---:|
| maze-A | 170 | 192 | **+13%** |
| maze-B | 330 | 387 | **+17%** |
| room-A | 809 | 789 | −2.5% (parity, variance) |
| room-B | 331 | 344 | **+4%** |
| rand-A | 4453 | 4890 | **+10%** |
| rand-B | 2481 | 2828 | **+14%** |
| rand-C | 7254 | 8202 | **+13%** |
| rand-D | 4874 | 5687 | **+17%** |
| **Σ maze-A/B+room-A/B+rand-A/B/C/D** | **20702** | **23319** | **+12.6%** |

**7/8 карт улучшены, коллапсов нет нигде** (бывшие −96/−72/−77% устранены).
room-A — единственная на parity (−2.5%, в пределах variance). Fixed
EPIBTX_LNS в STEP теперь устойчиво > plain EPIBTX на maze-A/B+room-A/B+rand-A/B/C/D.

**Канон: maze-A/B+room-A/B+rand-A/B/C/D @ 10000 ticks (run 5, delay enable, --parallel 8).** Числа выше
(run 3) были на --steps 5000 (≈половина задач). Стандартная длина — 10000:

| карта | off (plain) | on + fix | Δ |
|---|---:|---:|---:|
| maze-A | 369 | 380 | +3.0% |
| maze-B | 686 | 729 | +6.3% |
| room-A | 1250 | 1202 | −3.8% |
| room-B | 581 | 573 | −1.4% |
| rand-A | 8140 | 8695 | +6.8% |
| rand-B | 4456 | 5133 | +15.2% |
| rand-C | 11169 | 12258 | +9.8% |
| rand-D | 7902 | 9831 | +24.4% |
| **Σ maze-A/B+room-A/B+rand-A/B/C/D** | **34553** | **38801** | **+12.3%** |

off=34553 совпадает с историческим EPIBTX STEP maze-A/B+room-A/B+rand-A/B/C/D (~34854 в planner_mode
matrix). Выигрыш тянут rand (+7..+24%); maze ~паритет-плюс; **room слегка в
минусе** (room-A −3.8%, room-B −1.4%) — на длинных прогонах LNS там нечего
оптимизировать (мало агентов, открытая карта). Это единственная слабая зона.

**simple + tunnel @ 10000 (run 6, delay enable, budget 1000ms):**

| family | off (plain) | on + fix | Δ |
|---|---:|---:|---:|
| simple-1..8 | 814 | 961 | **+18.1%** |
| tunnel-2..24 | 3903 | 4718 | **+20.9%** |

simple off Σ=814 ≈ исторический 805; раньше on=171 (−79% коллапс) → теперь
**+18%**. tunnel +20.9% (10/11 карт вверх, только tunnel-20 −3%). Полный
per-map CSV — [`epibtx_lns_fix_offvson.csv`](../../../bench_results/epibtx_lns_fix_offvson.csv).

**fulfill @ 10000 (run 7, --parallel 2 --threads 16, per-scenario budgets):**

| карта | off (plain) | on + fix | Δ |
|---|---:|---:|---:|
| fulfill-A (10000 аг.) | 11544 | 11482 | −0.5% (parity) |
| fulfill-B (5000 аг.) | 19536 | 23786 | **+21.8%** |

fulfill-A parity (worker ~394мс почти весь на baseline solve 10000 агентов → на
LNS-цикл места нет). fulfill-B **+21.8%** (5000 агентов → baseline быстрее →
~130мс на LNS). LNS на fulfill **не падает** (краша на 10000 агентов нет,
0 dead ticks, worker оверлапит).

**Сводка по всем семействам (fix vs plain EPIBTX, 10000 ticks):**
maze-A/B+room-A/B+rand-A/B/C/D **+12.3%** (34553→38801), simple **+18.1%** (814→961), tunnel **+20.9%**
(3903→4718), fulfill-B **+21.8%**, fulfill-A parity. Коллапсов нет нигде;
слабые зоны — room (−1..−4%), fulfill-A (parity).

⚠️ Это сделало EPIBTX_LNS рабочим, и с submission 2026-06-04 он **включён по
умолчанию** в STEP-worker'е (`async_step_lns_enabled()` в
`solution/src/executor/async_step_planner.cpp` возвращает `true`;
`LORR_ASYNC_STEP_LNS=0` принудительно выключает → plain EPIBTX для A/B).
Полная 11-карт валидация (включая fulfill/iron/orz/bos), см. AGENTS.md §2.
TODO: fulfill/iron/orz/bos @ eval-budgets, 3-run median, sweep depth(4)/best_incumbent.
→ depth-свип частично закрыт в [`results_depth.md`](results_depth.md) (§«Depth-свип EPIBT-солвера»).
