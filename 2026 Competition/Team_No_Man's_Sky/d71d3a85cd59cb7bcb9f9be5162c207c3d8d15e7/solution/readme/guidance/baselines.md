# Guidance baselines

Эталоны и A/B guidance-экспериментов (GraphGuidance). Методология, шум и расшифровка «CONFIG» —
[`../baselines.md`](../baselines.md); подробные разборы — [`results.md`](results.md). Пути в `code`-спанах — от корня репо.

## orz lane-GG v2 (ручная раскраска) — cross-penalty = рычаг, +44% (2026-07-05)

EPIBTX(3) STEP, sched TOPK_HUNGARIAN_GREEDY(BACKGROUND), exec PRIORITY_TPG, DHM djl=6/stl=3,
sw=5, 10000 тиков, p2×t16, plan-budget 3000ms (табличный), реальный pDelay. GG = ручное
поле направлений `scripts/lane_gg2.py`→`lane_dirs.py`→`lane_gg_dump.py` (стрелки правлены
вручную в `gg_editor.html`), грузится через `LORR_LOAD_GG`. Сырьё: `logs_orz/W*_orz.csv`.

| вариант | along | cross | against | finished | vs DISABLE |
|---|--:|--:|--:|--:|--:|
| baseline DISABLE (guidance off) | — | — | — | 4941 | — |
| W0 | 1 | 1 | 8 | 5452 | +10.3% |
| W2 | 1 | 1 | 100 | 5405 | +9.4% |
| W3 | 1 | 1 | 1000 | 5426 | +9.8% |
| **W1 oneway100** | **1** | **100** | **100** | **7122 / 7020** | **+44.1%** |
| W4 oneway100 + rotate-penalty | 1 | 100 | 100 | 6682 | +35.2% |

W1 повтор 7020 (разброс 1.4% vs 7122 → +44% вне шума, реален). W4 = W1 + штраф
поворота, УВОДЯЩЕГО от along-ориентации (--w-rotate-against=100, разворот к потоку
дешёвый): 6682 < W1 ~7071 = **−5.5%, нейтрально-отрицательный** (на границе orz-шума
~9%, тренд вниз). Штраф разворотов не окупается — жёсткой FW-канализации достаточно,
а дорогие повороты мешают манёврам на перекрёстках. Сырьё: `logs_orz/W4_rotpen_orz.csv`.

**Danger-зоны (ручные, gg_editor.html):** в danger-клетке FW против/поперёк блокируется
('x'), FW-вдоль/повороты/wait свободны. NB: блок ПОВОРОТОВ или danger на клетке, чья
along-стрелка упирается в тупик → over-block (клетка недостижима ни в какой ориентации)
→ краш HeuristicMatrix ASSERT 178. lane_gg_dump + gg_editor «Валидация (V)» ловят over-block
на графе (pos×ориентация) ДО прогона. D1 = danger(40) + oneway100 = 7989. **D3 = danger(212)
+ oneway100 = 8107, D4 = danger(554) + oneway100 = 8120** — лучший orz (+64% над baseline
4941, +14% над W1 ~7071). Кривая danger: 0→40→212→554 = 7122→7989→8107→8120 — **плато после
~212** (554 ≈ 212 в пределах шума ~9%, +0.16%). Основной эффект ловят danger в ключевых узких
местах/перекрёстках; дальнейшее расширение не окупается. D2 = danger(40) + rotate-penalty = 7355
< D1 (rotate-penalty вредит). Траектории: `logs_orz/D{1,2,3,4}_*_trajectory.json`.

**Флагман PEPIBTX_LNS+ALNS + danger554-GG (P1) = 8369** (wall 1191s, mode STEP, alns on) — лучший
orz-результат (+69% над baseline 4941, +3.1% над EPIBTX(3)+тот же GG = 8120). Важно: БЕЗ guidance
на orz флагман PEPIBTX_LNS < EPIBTX (4210 vs 4672), а С сильным danger-GG флагман ОБГОНЯЕТ EPIBTX
— сильный guidance меняет расклад planner-типа на orz. Сырьё/траектория:
`logs_orz/P1_pepibtxlns_alns_danger554_*`.

**Сделан дефолтом orz:** danger554-GG положен в `solution/guidance_graphs/orz900d.txt`
(auto-path, читается при guidance ENABLE = kDefaults). Чистый kDefaults БЕЗ env
(PEPIBTX_LNS+ALNS, guidance ENABLE, auto-path) = **8517** (≈ P1 8369, шум; tag=CONFIG,
не load_gg — грузится авто-путём, как на eval). Старый orz900d.txt (программный ~4210)
заменён. Другие карты не затронуты (свой auto-path по имени). `logs_orz/DEFAULT_autopath_orz.csv`.

**Вывод:** рычаг — `cross` (штраф за движение ПОПЕРЁК стрелки), а не `against` (встречка).
W1 vs W2 (различие только cross 100 vs 1) = +31.8%; усиление against при cross=1 насыщено
(8/100/1000 → 5452/5405/5426, всё в within-run шуме). Жёсткая канализация в полосы
(поперёк дорого) бьёт мягкий bias. **W1 попал в исторический orz-диапазон 7k.** ⚠ 1-run,
orz between-run шум ~9% — W1 нужен повтор для подтверждения; against-градиент в шуме
надёжно (3 точки плоские). Дальше: cross-sweep (50/200), + PROGRAM-baseline на текущем билде,
+ SYNC_STEP mode (orz-оптимум, ещё +20% рычаг). [dirs=orz900d_sides_manual_dirs_manual.flow]

## orz lane-GG раунд 2 (guidance-3, задача 38) — структурные one-way полосы +14% (2026-07-04)

Фрейм: planner **EPIBTX d3**, mode **SYNC_STEP** (env), scheduler/executor CONFIG, guidance
DISABLE + `LORR_LOAD_GG=<дамп>`, orz 10k, real delay, p2×t16, build-jobs 64. Разброс чемпиона
between-run 0.5-0.6%. Полный свип (9 раундов) — [`results.md`](results.md) и
`loop_ideas/38_lane_gg_orz/log.md`.

| GG | finished | vs FILE 6303 |
|---|--:|--:|
| FILE (shipped orz900d.txt; матрица задачи 37) | 6303 | — |
| PROGRAM set_game (guidance-1, 2-run) | ~6420 | +1.9% |
| lane vor (soft, веса 1/1/8/1) | 6553 | +4.0% |
| lane vor_cross2 (w-cross 2) | 6677 | +5.9% |
| **lane vor_against0 ('x'-блок против полосы, 2-run)** | **7202** | **+14.3%** |
| lane vor_against0 v2-дамп (2-run) | 7155 | +13.5% |
| **lane spotfix = ЭТАЛОН (диаг. + spot-нейтрализация 3690 нарушителей, 2-run)** | **7313** | **+16.0%** |
| lane cardinal-семейство (чистая сетка, р.14-16) | 6324-6445 | +0.3..+2.3% |

Канарейки чемпиона: fin/win 4Q 27.1 (vor 18.6), q4/q1 0.571 (0.381), planner_errors 385k
(планка FILE: 425k). Мертвые оси: median-neutral, вес w-against (HM-обход), random-chirality
×hard, narrow-oneway, flow-smooth×hard, brake (объезда нет), op_weight. Потолок static-GG
≈7.2k; дальше — admission/metering (задача 37).

## bos lane-GG (guidance-2, задача 23) — file GG отличен, lane не бьёт (2026-07-03)

EPIBTX d3 STEP (флагман bos), 10k, p4×t16. Baselines: DISABLE 7976 / **ENABLE(file
Boston_0_256.txt) 14460** / PROGRAM(set_city) 8090. **Файловый GG = +81% над DISABLE, +79%
над set_city** — отлично захэндкрафчен. Lane-GG (lane_gg.py wall-on-right): vor 10977 /
vor_rnd_s1 10702 — **бьют set_city +36%, но проигрывают file −24%**. Флагман ships file →
lane не вин. Паттерн (как orz): generic lane ≈ хорош без map-GG, но проигрывает
специализированному. set_city (CITY PROGRAM) = слепой grid, плох. [negative]

## GG warehouse: manual «sides» flow-GG vs DISABLE/ENABLE (2026-07-07) [negative]

fulfill-A/B (warehouse_long_corridor_large 140×500), **EPIBTX(3)** / scheduler
TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign / executor PRIORITY_TPG (kDefaults), **10k**
тиков, real delay, **p4×t16**, 1-run. GG три источника: DISABLE (off) / ENABLE (авто-файл
`guidance_graphs/warehouse_long_corridor_large.txt`) / FILE (`LORR_LOAD_GG=` дамп
`lane_gg.py --flow-in warehouse_long_corridor_large_sides_manual.flow`).

| GG | fulfill-A | fulfill-B |
|---|---:|---:|
| DISABLE | 8639 | 12877 |
| **ENABLE (committed)** | **23266** | **33122** |
| flow soft (баг: DANGER проигнорен, 0 hard-блоков) | 16846 | 29500 |
| flow one-way (корректный, 37350 `x`-блоков) | 15428 | 30121 |

**ENABLE 23266/33122** — новая эталон-строка на текущем main (выше записанного cols=6
20596/30561 на +13%/+8.4%: ENABLE авто-грузит committed-файл, не программный set_warehouse).
**DISABLE 8639/12877** — честный guidance-off (после фикса 2026-06-30). **flow (manual)**
бьёт DISABLE, но сильно проигрывает committed ENABLE в обеих версиях. **⚠ Баг конвертера:**
первый flow гнался через `lane_gg.py --flow-in` — он НЕ читает DANGER-секцию → 0 hard-блоков
(one-way не соблюдался). Корректный конвертер `lane_gg_dump.py` (читает DANGER, 37350 `x`)
дал flow one-way 15428/30121 — на fulfill-A даже ХУЖЕ soft (−8.4%: жёсткий one-way
переусложняет). Разбор: [`results.md`](results.md) 2026-07-07.

## GG warehouse: col_sections и penalty — FLAT / within-noise (2026-06-27)

**2026-06-27 (GG warehouse col_sections — FLAT, дефолт тюнингован):** `LORR_GG_WAREHOUSE_COL_SECTIONS=2,4,6,8`
на fulfill (EPIBTX d3, BACKGROUND+reassign, GG ENABLE, 10k, p4×t16). Дефолт cols=6 (A=20596/B=30561 ≈ known).
Все в шуме, нет когерентного знака: A cols=2 +0.14%/4 −1.22%/8 −0.86%; B cols=2 −0.27%/4 −0.06%/8 +0.06%.
**col_sections=6 уже оптимален** — GG-warehouse snake-grid настроен (несмотря на то, что НИКОГДА не свипался —
hard-coded 6 удачен). Детали `loop_ideas/gg_warehouse/iter1_results.md`.

## orz lane-GG (guidance-1, задача 18) — локальные baselines (2026-07-02)

EPIBTX d3, SYNC_STEP, orz p1×t16 серийно, 10k, real delay, scheduler/executor CONFIG.
Локальные эталоны для lane-GG свипа (масштаб eval≠local, ср. таблица юзера todo/18):

| guidance | local finished | user-таблица |
|---|--:|--:|
| DISABLE | 5043 | 5239 |
| **PROGRAM (set_game)** | **6439** | 6307 |
| FILE (guidance_graphs/orz900d.txt) | 6039 | 6276 |

Порядок совпал (program>file>disable). Бар для lane-вариантов (scripts/lane_gg.py,
`LORR_LOAD_GG`) = **PROGRAM 6439**. На нашей машине PROGRAM > FILE (у юзера паритет).

**Lane-варианты (voronoi + random chirality, 2-run) — ПАРИТЕТ с PROGRAM:**
default 6108 / vor 6448→6211 / **vor_rnd_s1 6692→6517** (лучший) / s2 6292 / s3 6249 /
s4 6251. s1 = +1.2% над PROGRAM (в 3% between-run шуме); сиды s2-s4 −2..−3%. ВСЕ бьют
FILE 6039 на +3..+8%. Первый +10.8% раздут шумом. **Вывод: generic wall-on-right lane-GG
≈ PROGRAM, не бьёт. Простой orz-вин = ENABLE→PROGRAM (убрать guidance_graphs/orz900d.txt,
6439 vs FILE 6039 +6.6%).** Дальше — data-driven GG по wait-heatmap. [guidance-1]

## GG warehouse: col_sections и penalty — FLAT / within-noise (2026-06-27)

**2026-06-27 (GG warehouse PENALTY one-way-bias — within-noise, 2-run; rep1 +2.26% БЫЛ ШУМ):** `LORR_GG_WAREHOUSE_PENALTY`
(сила one-way bias, дефолт 90 = 4.5x). Тест гипотезы GG-highway. rep1: fulfill-A penalty=40 **+2.26%** (единственный
borderline-сигнал сессии!) → rep2 НЕ воспроизвёл (+0.19%). Свинг 2.26%→0.19% = классический BACKGROUND-шум.
penalty=20/200/400 нейтр/нег обе карты. **Правило 2 прогонов поймало шумовой спайк ДО ложного шипа.** GG исчерпан
на ОБЕИХ осях (col_sections+penalty); GG-highway-редизайн теперь LOW-EV (proxy опроверг обе стороны). Дефолт 90
остаётся. Детали `loop_ideas/gg_warehouse/iter2_penalty_results.md`.
