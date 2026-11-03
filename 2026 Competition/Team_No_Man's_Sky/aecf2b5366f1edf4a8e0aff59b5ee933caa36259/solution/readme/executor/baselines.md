# Executor baselines

Эталоны и A/B executor-экспериментов. Методология, шум и расшифровка «CONFIG» —
[`../baselines.md`](../baselines.md); подробные разборы — [`results.md`](results.md). Пути в `code`-спанах — от корня репо.

## E-track baseline-якоря все 7 eval-карт + fleet-квота park_top_fraction (2026-07-06) — ❌ НЕГАТИВ ВЕЗДЕ

**E-track-фрейм**: planner **DEFAULT** (stock TFOG) · planner_mode **DEFAULT** (pin
`LORR_PLANNER_MODE=DEFAULT`) · scheduler **DEFAULT** (stock) · scheduler_mode DEFAULT · executor
**PRIORITY_TPG** · guidance **DISABLE** · **10k тиков** · real pDelay. Threading: orz p2t16 ·
fulfill-A/B/C+bos p4t16 · rand-A p8t1 · iron p2t16. Эксперимент: executor-side fleet-квота
«disabling agents» `LORR_PRIORITY_TPG_PARK_TOP_{FRACTION,STUCK,HOLD}` (ранжирование по остаточной
дистанции до финиша, топ f·N ходят, прочие forced STOP c транзитивным «толкают — уступи»).
Разбор трёх версий механики — [`results.md`](results.md) §2026-07-06; сырьё —
[`etrack_park_experiments.md`](etrack_park_experiments.md).

| карта | **baseline f=1.0 (finished)** | лучшая квота (f=0.9×stuck=16) | Δ |
|---|---:|---:|---:|
| orz | **1435** | 1143 | −20% |
| fulfill-A | **3924 / 3855** (дубль, шум 1.8%) | 1427 | −64% |
| fulfill-B | **13886** | 1011 | −93% |
| fulfill-C | **3174** | 313 | −90% |
| bos | **8276** | 4998 | −40% |
| rand-A | **8318** | 3576 | −57% |
| iron | **4017** | 3855 | −4% |

Вердикт: **квота — универсальный негатив, ось закрыта** (executor умеет только veto, stock-планер
о veto не знает → рушатся координированные потоки; S-track ANF выигрывал именно scheduler-стороной).
Baseline-колонка = первые E-track якоря всех 7 карт в одном фрейме — реюзать для будущих
executor-экспериментов. fulfill-A baseline здесь 3924/3855 согласуется с GG-прогонами 2026-06-30
(3887/4010 p2t16). Флаги остаются default-off (byte-identical).

## E-track: aisle admission metering (локальный spacing-throttle) — fulfill A/B + orz (2026-07-18) — ❌ НЕГАТИВ

**E-track-фрейм** тот же (planner/scheduler DEFAULT, PRIORITY_TPG, GG DISABLE, 10k, real delay).
Ветка `execution-5/aisle-admission-metering`. Эксперимент: `LORR_PRIORITY_TPG_AISLE_METER`
(saturation %, 0=OFF) — держим агента на ШИРОКОЙ junction, если FW-вход в УЗКИЙ насыщенный aisle;
тело позади затора. **Threading: `--parallel 1`** (fulfill p4 → OOM 128806/128806 MB, урок).
In-build baseline = AISLE=0 (byte-identical #42).

| карта | baseline AISLE=0 | AISLE=90 | AISLE=100 | Δ лучшее |
|---|---:|---:|---:|---|
| fulfill-A | **3750** | 3598 | 3555 | −4.1% (негатив, монотонно) |
| fulfill-B | **14772** | 14464 | 14046 | −2.1% (негатив, монотонно) |
| orz run1 | 1364 | 1318 | 1521 (+11.5%) | шум |
| orz run2 | 1489 | 1479 | 1427 | +11.5% НЕ воспроизвёлся (baseline сам ±9%) |

Вердикт: **негатив во всех формах.** Механизм работает (planner errors/f_reject/moving_avg ↓ =
меньше движения и коллизий), но finished падает: fulfill motion-bound (`dead_tick_fraction≈0`,
gridlock'а нет для расшивки) → veto режет движение сильнее, чем экономит. orz — сигнал в пределах
±10% шума (2 прогона, знак дельты перевернулся). Класс executor-side throttle на E-track закрыт
полностью (глобальная quota + локальный spacing). Разбор — [`etrack_park_experiments.md`](etrack_park_experiments.md)
§Итерация 2, [`../../loop_ideas/etrack_throttle/iter1_results.md`](../../loop_ideas/etrack_throttle/iter1_results.md).
Флаги default-off (byte-identical).

## E-track: low-density inverted softening (Рычаг 1) — structured maps (2026-07-18) — ✅ ПОЛОЖИТЕЛЬНО, ДЕФОЛТ

**E-track-фрейм** (planner/scheduler DEFAULT, PRIORITY_TPG, GG DISABLE, 10k, real delay).
Ветка `execution-5`. `LORR_PRIORITY_TPG_DENSITY_LOW_SOFTEN` (%, дефолт теперь 50) + `_DENSITY_LOW_THRESH`
(‰, 150): при плотности агентов <= thresh (sparse structured) софтить near-goal-first (dist_weight) на
soften%, сдвигая порядок разрешения contention к plan-order планера. Гейт density чисто отделяет rand
(366‰, edge) от structured (orz 4‰, bos ~107‰, room/maze низкие). Мотив — competitor-разбор: our
near-goal-reorder ломает traffic-flow на structured (−0.67 суммарно). Threading по карте.

| карта | soften=0 (base) | soften=50 | Δ | гейт |
|---|---:|---:|---:|---|
| room-A | 572 | 622 | **+8.7%** | ON |
| room-B | 289 | 471 | +63% (шум) | ON |
| bos | 6749 | 6967 | **+3.2%** | ON |
| orz (2 run) | 1401/1387 | 1454/1401 | +3.8%/+1.0% | ON |
| maze-B | 552 | 565 | +2.4% | ON |
| maze-A | 322 | 285/352 | шум ±14% | ON |
| rand-A | 8532 | 8474 | −0.68% (шум) | **OFF** edge |
| iron | 4032 | 4024 | −0.2% no-op | ON nav-limited |

soften=70 переедает (bos −6.8%) → пик soften=50. Вердикт: **чистый плюс на structured, rand-edge и
iron защищены → `density_low_soften=50` компилируемый дефолт.** Во флагмане (planner STEP) executor-
policy не зовётся → no-op, влияет только на E-track. Caveat: малые карты шумны + 10k≠eval-горизонт →
абсолют требует eval-подтверждения; знак твёрдый. Разбор — [`../../loop_ideas/etrack_throttle/iter2_flow_order_results.md`](../../loop_ideas/etrack_throttle/iter2_flow_order_results.md),
рычаги — [`../../loop_ideas/etrack_throttle/lever_investigation.md`](../../loop_ideas/etrack_throttle/lever_investigation.md).

## E-track: GG (guidance) ENABLE vs DISABLE для PRIORITY_TPG — fulfill A/B 10k (2026-06-30) — ❌ НЕГАТИВ
**E-track-фрейм** (НЕ combined): planner **DEFAULT** (stock TFOG) · planner_mode **DEFAULT** · scheduler
**DEFAULT** (stock) · scheduler_mode DEFAULT · executor **PRIORITY_TPG** (= submit #42) · 10k тиков · real
pDelay. Ось = `--guidances DISABLE ENABLE`. baseline = DISABLE (#42 компилируемый дефолт). На E-track GG
влияет ТОЛЬКО на executor через HM в priority-distance (planner/scheduler stock GG не читают; подтверждено
`executor.active.calls=10000`, `planner.active` пусто). `--parallel 2 --threads 16` (p4 дал OOM на ENABLE,
RAM 193/193GB — GG=ENABLE дороже: GraphGuidance+weighted-Dijkstra HM vs plain-BFS).

| прогон | fulfill-A DISABLE | fulfill-A ENABLE | Δ_A | fulfill-B DISABLE | fulfill-B ENABLE | Δ_B |
|---|---:|---:|---:|---:|---:|---:|
| run2 (p2) | **3887** | 3780 | −2.75% | **14794** | 14645 | −1.01% |
| run3 (p2) | **4010** | 3904 | −2.64% | **14432** | 14311 | −0.84% |
| run1 (p4, грязный) | 3751 | 3818 | +1.79% | 13829 | OOM | — |

Вердикт: **GG=ENABLE стабильно ухудшает PRIORITY_TPG — fulfill-A AVG −2.70%, fulfill-B AVG −0.92%** (within-run
Δ воспроизвелась в обоих чистых p2; абсолюты шумят ±2.5-3.2% между прогонами, но разница ENABLE−DISABLE
устойчива). run1 (+1.79% A) — артефакт грязного p4 (неравная нагрузка плеч + OOM). **GG executor'у НЕ нужен,
DISABLE (#42) правилен; не включать GG на E-track.** Причина: GG-biased HM искажает priority-distance (порядок
по «traffic-lane», а не по близости к цели). Разбор — [`solution/readme/executor/results.md`](results.md).

## Скрининг 10 executor-типов на fulfill A/B — dev-фрейм MSEPIBTX(3)+GG (2026-06-30) — PRIORITY_TPG ПОБЕДИТЕЛЬ
Фрейм (быстрый dev, ради скорости вместо TFOG): planner **MSEPIBTX** d3 mode=DEFAULT (executor активен) ·
scheduler **TOPK_HUNGARIAN_GREEDY** · GG **ENABLE** · `LORR_TEST_OVERRIDES=0` · 10k · real pDelay · **p3×t16**
(RAM 39GB — MSEPIBTX+GG ≪ TFOG). baseline = **DEFAULT** (starter executor). Архив `bench_results/exec_screen_fulfill_20260630/`.

| executor | fulfill-A | Δ vs DEFAULT | fulfill-B | Δ vs DEFAULT |
|---|---:|---:|---:|---:|
| **PRIORITY_TPG** | **7993** | **+10.4%** | **18002** | **+45.6%** |
| SMART_ADAPT | 7518 | +3.9% | 12549 | +1.5% |
| DEFAULT | 7239 | — | 12368 | — |
| SMART | 7237 | −0.0% | 12411 | +0.3% |
| SMART_BEST | 7103 | −1.9% | 12131 | −1.9% |
| SMART_CHAIN | 6804 | −6.0% | 12358 | −0.1% |
| ROLLING | 1552 | −78.6% | 8576 | −30.7% |
| CHAIN_PUSH | 1481 | −79.5% | 8643 | −30.1% |
| LOOKAHEAD / MICRO | crash (exit 85) | — | crash | — |

Вердикт: **PRIORITY_TPG доминирует** (+10.4% A, +45.6% B над starter); SMART_ADAPT слабый 2-й; SMART≈DEFAULT;
ROLLING/CHAIN_PUSH −78/−30% (chain-push×multi-step); LOOKAHEAD/MICRO крашат (assert 85). Flagship подтверждён.
⚠ dev-фрейм MSEPIBTX: относительный порядок надёжен, абсолюты на E-track/TFOG другие (PRIORITY_TPG там слабее
на structured vs competitors — `eval_competitor_analysis.md`). Разбор — [`solution/readme/executor/results.md`](results.md).

## World substrate Phase 1 — observe-only tracker (dense, flagship frame) — 2026-07-16 — ✅ VALIDATED, default-off
**Flagship frame** (НЕ E-track): scheduler **TOPK_HUNGARIAN_GREEDY** (BACKGROUND) · planner **PEPIBTX_LNS** (STEP) ·
executor **PRIORITY_TPG** · guidance **ENABLE** + PriorityField PROGRAM · **10k тиков** · real pDelay · **p16×t1**.
Ось = `LORR_WORLD_OBSERVE=0,1` (task 59 Phase 1 observe-only World substrate; default-off → byte-identical).
dense = Σ small-map set (50 scenarios × {off,on}). Разбор — [`results.md`](results.md) §2026-07-16; сырьё —
`solution/loop_ideas/world/phase1_*.md`.

| map/scenario | config | finished | note |
|---|---|---|---|
| dense (Σ small-map set) | flagship kDefaults + World observe-only (`LORR_WORLD_OBSERVE=1`), 10k, real delay, p16×t1 | = flagship within noise (byte-identical when off; +0.31% Σ when on = noise) | observe-only substrate (task 59 P1); detection validated (done_total≈numTaskFinished residual 0.017%, event-join 99.99–100% FP≈0) |

Вердикт: **observe-only substrate валидирован, default-off (byte-identical flagship)**; throughput не меняется
(by design); detection совпадает с harness ground truth. Feeds phases 2–5.
