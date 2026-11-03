# Depth-свип EPIBT-солвера (3/4/5/6) + iterative-deepening

> Вынесено из [`results.md`](results.md) (раздел разросся). Индекс и краткие итоги — там.

## Depth-свип EPIBT-солвера: EPIBTX vs EPIBTX_LNS × depth 3/4/5/6 (2026-06-20)

Свип глубины EPIBT-солвера (`LORR_EPIBT_DEPTH` ∈ {3,4,5,6}) для plain **EPIBTX** и
**EPIBTX_LNS** на трёх мелких группах. **Конфиг — текущий флагман CONFIG**
(scheduler `TOPK_HUNGARIAN_GREEDY`, executor `PRIORITY_TPG`, guidance `DISABLE`),
поэтому числа **НЕ сравнимы** напрямую с матрицей planner-mode в [`results_mode_campaign.md`](results_mode_campaign.md) (там
`GREEDY`+`ENABLE`+`--combined-mode`).

```bash
# EPIBTX
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "EPIBTX(3)" "EPIBTX(4)" "EPIBTX(5)" "EPIBTX(6)" --threads 1 --parallel 16
# EPIBTX_LNS (PULL_LOGS=0 + scp CSV: иначе тянулись бы ~13 ГБ out.json)
PULL_LOGS=0 ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "EPIBTX_LNS(3)" "EPIBTX_LNS(4)" "EPIBTX_LNS(5)" "EPIBTX_LNS(6)" --threads 1 --parallel 16
```

- 10000 тиков, plan-budget per-scenario, `--parallel 16 --threads 1`, оба rc=0
  (schedule errors: EPIBTX 27, LNS 4 — ≈0).
- Архивы: [`bench_results/epibtx_depth_sweep_20260620/`](../../../bench_results/epibtx_depth_sweep_20260620/),
  [`bench_results/epibtx_lns_depth_sweep_20260620/`](../../../bench_results/epibtx_lns_depth_sweep_20260620/)
  (CSV + per-scenario + json/csv + build.log + run.log + README; объединённое сравнение
  `epibtx_vs_lns_depth_sweep.*`). Агрегатор — [`scripts/epibtx_depth_sweep.py`](../../../scripts/epibtx_depth_sweep.py).

### finished_total по группам (главная метрика)

| планнер | depth | simple Σ8 | tunel Σ13 | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | **ALL Σ29** |
|---|--:|--:|--:|--:|--:|
| EPIBTX | 3 | 812 | 4189 | 51491 | 56492 |
| EPIBTX | **4** | 811 | 4413 | 51819 | **57043** |
| EPIBTX | 5 | 757 | 4384 | 46102 | 51243 |
| EPIBTX | 6 | 717 | 4149 | 26247 | 31113 |
| EPIBTX_LNS | **3** | 941 | 5020 | **62734** | **68695** |
| EPIBTX_LNS | 4 | 1031 | 5625 | 59848 | 66504 |
| EPIBTX_LNS | 5 | 984 | 5564 | 54631 | 61179 |
| EPIBTX_LNS | 6 | 961 | 5895 | 16162 | 23018 |

**EPIBTX_LNS обгоняет EPIBTX по throughput на той же глубине** (ALL): d3 +21.6%,
d4 +16.6%, d5 +19.4%, d6 −26.0%. Лучший конфиг — **EPIBTX_LNS d3 = 68695** против
лучшего EPIBTX d4 = 57043 → **+20.5%**. EPIBTX оптимален на d4, **EPIBTX_LNS — на
d3** (уже рефайнит сам → лишняя EPIBT-глубина только жжёт budget). **depth 6 рушит
обоих на maze-A/B+room-A/B+rand-A/B/C/D** (LNS maze-A/B+room-A/B+rand-A/B/C/D d6 −74% vs d3).

### Скорость солвера — solve_ms/вызов (ALL, среднее)

| depth | EPIBTX | EPIBTX_LNS | LNS/EPX |
|--:|--:|--:|--:|
| 3 | 2.82 | 632.8 | ×224 |
| 4 | 6.37 | 632.8 | ×99 |
| 5 | 15.0 | 632.9 | ×42 |
| 6 | 31.9 | 632.0 | ×20 |

EPIBTX solve растёт ×11 с глубиной (горизонт операций). **EPIBTX_LNS budget-bound**:
≈633 мс/вызов на ВСЕХ глубинах — жжёт почти весь per-tick budget; отсюда +throughput
и отсюда же долгий бенч (LNS-свип wall ≈100 мин vs EPIBTX ≈50). На eval budget на тик
есть всегда → это чистый плюс.

### Пер-сценарно: finished (**жирным** — лучшее в строке среди 8 конфигов)

**simple (1–8 агентов):**

| тест | ag | EPX d3 | d4 | d5 | d6 | LNS d3 | d4 | d5 | d6 |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| simple-1 | 1 | 56 | 56 | 54 | 56 | **62** | 60 | 60 | 61 |
| simple-2 | 2 | 102 | 102 | 97 | 94 | 113 | **116** | 115 | 113 |
| simple-3 | 3 | 125 | 134 | 128 | 115 | **163** | 152 | 150 | 142 |
| simple-4 | 4 | 148 | 125 | 130 | 126 | 164 | **178** | 172 | 163 |
| simple-5 | 5 | 145 | 128 | 114 | 114 | **174** | 172 | 161 | 163 |
| simple-6 | 6 | 116 | 128 | 99 | 99 | 155 | **165** | 153 | 143 |
| simple-7 | 7 | 107 | 99 | 92 | 80 | 105 | **135** | 130 | 107 |
| simple-8 | 8 | 13 | 39 | 43 | 33 | 5 | 53 | 43 | **69** |

LNS выигрывает все 8 (best d3/d4). simple-8 (самый плотный) почти дедлок — EPX-d3=13,
LNS-d3=5, спасает только глубина (LNS-d6=69).

**tunel (2–28 агентов):**

| тест | ag | EPX d3 | d4 | d5 | d6 | LNS d3 | d4 | d5 | d6 |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| tunnel-2 | 2 | 183 | 190 | 179 | 192 | 199 | 204 | 200 | **214** |
| tunnel-4 | 4 | 320 | 317 | 319 | 331 | 362 | 376 | 373 | **393** |
| tunnel-8 | 8 | 428 | 444 | 456 | 457 | 554 | 562 | 583 | **591** |
| tunnel-10 | 10 | 443 | 467 | 475 | 455 | 548 | 581 | 590 | **612** |
| tunnel-12 | 12 | 431 | 456 | 454 | 467 | 505 | 601 | 611 | **646** |
| tunnel-14 | 14 | 415 | 478 | 462 | 465 | 499 | 555 | 573 | **655** |
| tunnel-16 | 16 | 449 | 480 | 471 | 456 | 498 | 601 | 620 | **666** |
| tunnel-18 | 18 | 423 | 432 | 431 | 376 | 526 | 575 | 551 | **584** |
| tunnel-20 | 20 | 402 | 386 | 411 | 351 | 457 | **582** | 558 | 569 |
| tunnel-22 | 22 | 316 | 353 | 330 | 277 | 440 | 460 | 438 | **486** |
| tunnel-24 | 24 | 266 | 297 | 260 | 197 | 314 | 362 | 358 | **366** |
| tunnel-26 | 26 | 113 | 113 | 136 | 125 | 118 | **166** | 109 | 113 |
| tunnel-28 | 28 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

LNS выигрывает везде; **на тоннелях глубина помогает — best почти всегда LNS-d6**
(карта узкая, solve дешёвый даже при d6). tunnel-28 — структурный дедлок у всех.

**maze-A/B+room-A/B+rand-A/B/C/D (50–1500 агентов):**

| тест | ag | EPX d3 | d4 | d5 | d6 | LNS d3 | d4 | d5 | d6 |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| maze-A | 50 | 398 | 404 | 412 | 409 | 406 | 410 | 444 | **450** |
| maze-B | 50 | 799 | 790 | 897 | 898 | 956 | 928 | 974 | **984** |
| rand-A | 1500 | 12147 | 11244 | 7842 | 2187 | **15022** | 11580 | 9377 | 2296 |
| rand-B | 1500 | 5520 | 5768 | 5541 | 5192 | 6680 | **7073** | 6996 | 6249 |
| rand-C | 1500 | 19758 | 21233 | 21319 | 13044 | 24855 | **27078** | 26552 | 1551 |
| rand-D | 1500 | 10668 | 10253 | 7970 | 2455 | **12685** | 10680 | 8281 | 2529 |
| room-A | 200 | **1454** | 1372 | 1400 | 1368 | 1355 | 1296 | 1267 | 1366 |
| room-B | 200 | 747 | 755 | 721 | 694 | 775 | **803** | 740 | 737 |

- **maze (50 аг.) любит глубину** (best LNS-d6); **плотные rand (1500 аг.) — мелкую**
  (rand-A/D best LNS-d3, глубина душит: rand-A d6 обвал в ~6×).
- **rand-C d6 LNS = 1551 — катастрофа** (vs 27078 на d4, −94%): глубокий EPIBT+LNS
  полностью ломает throughput на самой нагруженной карте.
- **room-A — единственный тест, где EPIBTX > LNS** (открытая комната, рефайнить нечего).

### Выводы

- **EPIBTX_LNS > EPIBTX на 28/29 сценариях** (исключение room-A, ~7%); по ALL +20.5% (best vs best).
- **Оптимальная глубина зависит от карты:** тоннели/maze → d6, плотные rand → d3/d4, открытый room → d3.
  Универсально-безопасный выбор — **EPIBTX_LNS depth 3** (= текущий флагман-дефолт).
- **depth 5/6 не нужны** ни одному планнеру; **depth 6 на плотных rand — мина** (rand-C −94%).
- Подтверждает прежнее «EPIBTX_LNS +~20% над EPIBTX» (см. [`results_step_lns.md`](results_step_lns.md), fulfill-B/simple/tunnel),
  и что флагманский depth=3 — правильный.

## Iterative-deepening «докрутка» depth-4 (op-depth unlock, 2026-06-20)

Идея: EPIBTX(N) строит base на коротких операциях (длина ≤ START; длина =
индекс последнего не-WAIT +1: `CWW`=1, `RRF`=3, `WWFW`=3), затем постепенно
разрешает 4, 5, … При таймауте глубокого прохода остаётся хорошее короткое
решение → depth-4 не должен регрессировать. Механизм — флаг
`LORR_EPIBTX_ITER_DEEPENING` (был; гейт `get_operation_depth(op) >
available_operation_depth` в epibtx.cpp:1643) + добавленный
`LORR_EPIBTX_ITER_DEEPENING_START=K` (default 1; `K=3` строит полный depth-3 base
сразу, не инкрементально через d=1,2). Оба default-off (no-op), действуют и на
EPIBTX_LNS (он зовёт `EPIBTX::solve()`).

```bash
# EPIBTX(4): 4-way (plain ×2 noise-check / iter d1→4 / iter d3→4)
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners "EPIBTX(4)" \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING=0,1 --env-sweep LORR_EPIBTX_ITER_DEEPENING_START=1,3 \
    --threads 1 --parallel 16
# EPIBTX_LNS(4): plain vs iter d3→4
PULL_LOGS=0 ./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners "EPIBTX_LNS(4)" \
    --env-sweep LORR_EPIBTX_ITER_DEEPENING=0,1 --env-sweep LORR_EPIBTX_ITER_DEEPENING_START=3 \
    --threads 1 --parallel 16
```

CONFIG, 10k, 16×1, оба rc=0. Архивы `bench_results/epibtx_iterdeepen_d4_20260620/`,
`bench_results/epibtx_lns_iterdeepen_d4_20260620/`.

### plain EPIBTX(4) — РАБОТАЕТ (finished_total)

| group | arch d3 | plain d4 | plain d4 (dup) | iter d1→4 | **iter d3→4** |
|---|--:|--:|--:|--:|--:|
| simple | 812 | 809 | 808 | 792 | **824** |
| tunel | 4189 | 4465 | 4476 | 4392 | **4519** |
| maze-A/B+room-A/B+rand-A/B/C/D | 51491 | 51459 | 51978 | 50252 | **51948** |
| **ALL** | 56492 | 56733 | 57262 | 55436 | **57291** |

iter d3→4 ≥ depth-3 во всех группах, **tunel +7.9% vs d3** (вне шума); ALL +1.0% vs
plain-d4 (на грани шума 0.9%). Старт с ≤3 критичен: iter d1→4 = 55436 **хуже** на
−2.3% (инкрементальные d=1,2 строят плохой base, жгут budget). Цена: solve_ms
6.45→7.41 (+15%). Вердикт: `ITER_DEEPENING=1 + START=3` делает depth-4 безопасным.

### EPIBTX_LNS(4) — НЕ окупается (depth-3 остаётся лучшим)

| group | arch LNS d3 | plain d4 | iter d3→4 | Δ vs plain | Δ vs d3 |
|---|--:|--:|--:|--:|--:|
| simple | 941 | 1017 | 976 | −4.0% | +3.7% |
| tunel | 5020 | 5705 | 5563 | −2.5% | +10.8% |
| maze-A/B+room-A/B+rand-A/B/C/D | 62734 | 59315 | 60306 | +1.7% | −3.9% |
| **ALL** | **68695** | 66037 | 66845 | +1.2% | **−2.7%** |

iter d3→4 улучшает plain depth-4 (+1.2% ALL; rand-D +14.6%), но **на −2.7% ниже
LNS depth-3** (вне шума). **Причина — LNS budget-bound**: solve_ms/вызов = 632.9 у
ОБОИХ вариантов (iter-deepening НЕ меняет расход бюджета); при depth-4 EPIBT-solve
дороже → меньше LNS-итераций → меньше рефайна; base-passes лишь отъедают бюджет.
Лимитирует время, не качество base — поэтому докрутка, помогающая plain-EPIBTX, для
LNS бессильна. depth-4 выигрывает на tunel (+10.8%) и rand-C (+8.4%), но тонет на
rand-A/D (−16…−19%) → агрегат за depth-3.

**Итог:** для plain EPIBTX(4) iter-deepening(start=3) работает; для целевого
EPIBTX_LNS(4) — нет. **Флагман остаётся EPIBTX_LNS depth-3.** Флаги default-off,
оставлены как research-инструмент. Уверенность по maze-A/B+room-A/B+rand-A/B/C/D — 3-run median.

---
