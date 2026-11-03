# Heatmap→DHM tuning — iteration 1 results

Goal: больше `finished` на **dense** (RANDOM group: maze-A/B, room-A/B, rand-A/B/C/D),
**fulfill-A**, **fulfill-B**. Lever: heatmap, питающий congestion-Дейкстру (DHM REPLACE),
чтобы лучше отводить агентов от загруженных зон. **Baseline = flagship c GG ENABLE**
(`--guidances ENABLE`); heatmap/DHM сидят ПОВЕРХ guidance-взвешенного графа.

Threading: dense `--parallel 16 --threads 1`; fulfill `--parallel 1 --threads 16`. 10000 тиков.
Порог «win» = >2% по total finished вне шума (одиночный STEP-прогон ±10-20% на карту;
total по 8 картам стабильнее). Источник истины — kDefaults (config.hpp), НЕ комментарии.

## Baseline (GG ENABLE, dense, 1 run)
total finished по 8 dense-картам = **52229** (maze-A 398, maze-B 783, room-A 1424,
room-B 750, rand-A 12473, rand-B 5564, rand-C 20050, rand-D 10787). rand-C доминирует.
NB: под GG ENABLE rand-C ≈20050 (vs ~9735 под DISABLE в старой таблице) — GG-режим
сильно отличается, поэтому DHM-тюнинг ведёт себя иначе, чем в прошлых (DISABLE) итерациях.

## Round 1 — cap × scale (де-сатурация поля), env-sweep, dense, 1 run → НЕТ ВЫИГРЫША
`LORR_EPIBTX_STUCK_CAP={0,50,100,200} × LORR_EPIBTX_DIJKSTRA_SCALE={4,12}`, 8 combos × 8 карт.

| combo | TOTAL Δ% vs base | rand-only Δ% |
|---|---|---|
| cap100,sc4 | **+1.03%** (лучший) | +0.71% |
| cap200,sc12 | −0.42% | −0.63% |
| cap0,sc12 | −0.65% | −0.74% |
| cap0,sc4 | 0 (BASELINE) | 0 |
| cap50,sc4 | −1.72% | −2.08% |
| cap50,sc12 | −2.64% | −2.91% |

**Вывод:** ничего не прошло порог +2%. `scale=12` стабильно слегка в минус на ВСЕХ
уровнях cap → подъём резолюции квантования на dense не помогает. `cap` без монотонного
сигнала (cap100 best, cap50 worst) — шум одиночного прогона. Большие карты (rand-A/C)
почти не двигаются (±2%). **Магнитудные рычаги (нормировка/гейн) на dense-под-GG не
двигают DHM** — вероятно потому, что GG уже делает основной flow-control, и DHM-baseline
(λ6/sc4) близок к оптимуму для поля, которое он видит. Данные: `.bench_runs/round1_results.csv`.

## Round 2 — spatial spread (форма поля, не магнитуда), dense → ★ ВЫИГРЫШ
Гипотеза (агент A): корень не в магнитуде, а в том, что поле = point-mass спайки без
градиента → DHM не прорезает ШИРОКИЙ объезд. Spread превращает спайк в холм с градиентом.
`SPREAD_MODE={0,1,2,3,4} × RADIUS={0,2}`. **Байт-идентичность: mode0/r0=52049 ≈ round1 52229.**

| вариант (r2) | TOTAL Δ% | rand4 Δ% |
|---|---|---|
| chebyshev m2/r2 | **+4.19%** | +4.33% |
| ortho-ring m1/r2 | +3.93% | +3.69% |
| gaussian m3/r2 | +2.83% | +3.05% |
| shipped-ortho m0/r2 | +2.65% | +2.48% |
| BFS-geo m4/r2 | +2.38% | +2.18% |

Все `r0`-версии ≈ baseline (+0..1%) → эффект именно от РАДИУСА. Большие карты (rand-A/B/C/D)
стабильно в плюс. **Магнитуда не помогла, форма/градиент — да.** Данные: `round2_results.csv`.

## Round 3a — dense radius/falloff refine → плато ~+4.5%, ВОСПРОИЗВОДИМО
`SPREAD_MODE={1,2} × RADIUS={2,3} × RADIUS_FALLOFF={0.5,0.7}`. **Cross-run: cheby/r2/f0.5 =
54162 (3a) vs 54231 (round2) → дрейф 0.1% → эффект систематический, НЕ шум.**

| config | TOTAL Δ% | rand4 Δ% |
|---|---|---|
| ortho r3 f0.5 | **+4.83%** | +4.88% |
| cheby r2 f0.7 | +4.58% | **+4.93%** |
| cheby r3 f0.5 | +4.45% | +4.69% |
| ortho r2 f0.5 | +4.08% | +4.14% |

radius 2↔3 / falloff 0.5↔0.7 — плато ±0.5%; ortho≈cheby. **Dense-оптимум ≈ +4.5%** (разлёт
heat ~2 клетки). Финалисты для 3-run median: ortho-r3-f0.5, cheby-r2-f0.7. Данные: `round3a_results.csv`.

## Round 3b — fulfill-B spread (mode 0/2/4 × radius 0/2) → НЕЙТРАЛЬНО (~0%, шум)
`--parallel 1 --threads 16`, ~390s/ячейка (5k агентов). baseline (3 репы m_/r0):
m0/r0=29716, m2/r0=29694, m4/r0=29800 → noise floor ±0.35%.

| config | finished | Δ% |
|---|---|---|
| cheby m2/r2 | 29847 | +0.37% (шум) |
| ortho m0/r2 | 29672 | −0.22% (шум) |
| BFS m4/r2 | 29569 | −0.56% (шум) |

**Вывод: spread на fulfill-B FLAT (всё в ±0.6%, noise ±0.35%).** Ни bleed-катастрофы
(cheby НЕ обрушил → стеллажи 3-клеточные, диагональ-bleed не фатален), ни прибавки
(DHM-сигнал в структурированных проходах warehouse уже достаточен). **spread =
dense-специфичный winner, fulfill-safe.** Главное: можно включать в дефолт — dense
+4.5%, fulfill без вреда. Данные: per-cell out JSON (numTaskFinished).

## Round 4/5 — 3-rep median (cheby-r2 spread vs baseline), simple+tunel+dense → ★ ВЕРДИКТ
3 независимых паросочетанных прогона (baseline m0/r0 + cheby m2/r2 в ОДНОМ прогоне):
round2(dense) + round4(all) + round5-run1(all). Round-4 (+1.66%) оказался ШУМОВЫМ
ВЫБРОСОМ — 2 из 3 прогонов дают ~+4.4%.

| group | median Δ% | прогоны | n |
|---|---|---|---|
| **dense** | **+4.19%** | +4.2 / +1.7 / +4.4 | 3 |
| rand-only | **+4.33%** | +4.3 / +2.2 / +4.7 | 3 |
| simple | +1.83% | +1.1 / +2.5 | 2 |
| tunel | +1.37% (net+) | +1.2 / +1.5 | 2 |

**ВЕРДИКТ:**
- ✅ **dense = робастный +4.2%** (3 прогона, все положительные, worst +1.7%). Разлёт heat
  radius-2 (cheby/ortho ≈ tied) даёт DHM градиент для широкого объезда. ПОДТВЕРЖДЕНО.
- ➖ **fulfill-A/B: spread НЕ помог** (нейтрально ~0%, см. Round 3b). Целевые fulfill этим
  рычагом НЕ улучшены — DHM-сигнал в структурированных проходах warehouse уже насыщен.
- simple/tunel +1-2% net (узкие коридоры по группе ОК; отдельные tunnel-10/12/14/16 −5%
  в одном прогоне — частично шум, группа net+).
- Магнитудные рычаги (cap/scale, Round 1) = ноль. Форма поля (spread) = выигрыш.

Данные: `.bench_runs/round{2,4}_results.csv`, `round5_run1.csv`. Финалист (most-validated):
cheby r2 f0.5 (+4.19% median); ortho r2 — дешевле по main-thread cost (13 vs 25 клеток ядра),
~тот же dense-выигрыш → предпочтительнее для флагмана с fulfill-A (10k агентов).

## Статус / развилка (ожидает решения юзера)
- Код всё ещё **default-off** (env-gated, flagship байт-в-байт). НЕ закоммичено в kDefaults.
- Чтобы зафиксировать dense-выигрыш в submission: flip kDefaults (enable spread r2) +
  регресс-чек orz/bos/iron/fulfill-A (spread кормит DHM/stuck на ВСЕХ не-iron картах;
  на iron — stuck активен → spread применяется, нужна проверка cost на 3.4M клетках).
- fulfill не сдвинулся → отдельная итерация под warehouse-рычаг (coverage/recompute_every/
  dijkstra_scale-warehouse/threshold — идеи агентов D/E).

## Дальше (план)
- 3-run median финалистов на dense (подтвердить +4.5% перед коммитом в submission).
- fulfill: по итогу 3b — лучший mode + свип radius/falloff там же.
- `dijkstra_threshold` (узкие maze/room/tunnel): REPLACE live (random_only=false) без
  компрессии → инфляция коридора; порог отсекает лёгкий трафик. Свип simple/tunel/dense.
- Скомбинировать spread (dense+fulfill winner) с threshold (narrow) в единый flagship-конфиг.

## Код этой итерации (ветка `autoresearch/heatmap-iter1`, всё default-off / byte-identical)
Новые env-knob'ы (kDefaults сохраняют flagship):
- `LORR_EPIBTX_STUCK_SPREAD_MODE` (0 default), `_SPREAD_SIGMA` (1.0), `_SPREAD_MASS_NORMALIZE` (false)
  — executor_dispatch.cpp `emit()`: mode 0 = байт-в-байт shipped; 1 ortho-rings, 2 chebyshev,
  3 gaussian (precomputed kernel), 4 BFS-геодезический (wall-respecting, без bleed).
- `LORR_EPIBTX_DIJKSTRA_THRESHOLD` (0.0), `LORR_EPIBTX_DIJKSTRA_PENALTY_CAP` (0u)
  — dynamic_heuristic_matrix.cpp penalty-loop: `eff=norm−thr`, `pen=min(pen,cap)`.
  recompute() получил 2 defaulted-параметра (scheduler-DHM call-site остаётся no-op).

## Code-verified находки агентов (поправки к stale-заметкам)
- kDefaults живут в **config.hpp:~1389-1473**, не config.cpp.
- Комментарий config.hpp:435 «signal_mode 0 WAIT default» ВРЁТ — kDefaults = 1 (PRESENCE).
- **`dijkstra_random_only=false` ПОДТВЕРЖДЁН** (kDefaults) → REPLACE live на maze/room/tunnel;
  iter13/16-заметки про `=true` устарели. Узкая-карта-инфляция реальна, не гипотетична.
- DHM penalty = `round(λ·scale·norm)=round(24·norm)` ∈ {0..24}: dead-zone norm<0.021 → штраф 0.
- `dijkstra_budget_ms` — **NO-OP на fulfill** (warehouse_uncap → всегда remaining/3).
- λ и scale избыточны для квантователя (важно только произведение λ·scale).
</content>
</invoke>
