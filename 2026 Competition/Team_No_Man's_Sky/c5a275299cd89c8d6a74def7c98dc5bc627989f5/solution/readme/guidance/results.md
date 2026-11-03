# Guidance — результаты замеров

Замечание: во всех scheduler/planner-замерах 2026-06 guidance = **GG ENABLE** (флагман-дефолт),
если не оговорено иное. Детали по guidance — в соседних доках папки `guidance/`.

## 2026-07-12 — направляющая решётка (crisscross one-way) на iron через HM [negative]

Гипотеза (юзер): поверх manual iron GG (90 точечных one-way блоков) наложить **решётку
направлений** — строки чередуют предпочтение влево/вправо, столбцы вверх/вниз (ширина полосы
`W`); ход FORWARD против полосы = мягкий штраф (вес `P`∈{2,3}), вдоль = 1. Канал — **HM**
(не op_weight-score). Т.к. iron HM = GoalRows unit-BFS (слеп к весам рёбер) и `op_weight_lambda=0`,
мягкий вес сам по себе no-op → добавлен патч `LORR_HM_GOAL_ROWS_GG_WEIGHTS` (default-off):
GoalRows строит строки направленным Dial-Дейкстрой по forward-весам рёбер GG
(`build_goal_row_gg_weighted`, `edge_cost` предпосчитан в ctor). Генератор — `scripts/lattice_gg.py
--width W --penalty P` (сохраняет 90 блоков/стены, переписывает 4 FORWARD-плоскости).

Фрейм: iron 10k, EPIBTX(3)/STEP, sched/exec CONFIG, GoalRows, p1×t30, real delay,
`--guidances DISABLE --env-sweep LORR_HM_GOAL_ROWS_GG_WEIGHTS=1 --env-sweep LORR_LOAD_GG=<gg>`.

| GG | finished (1–2 запуска) | Δ vs baseline |
|---|---:|---:|
| **baseline** (90 блоков, unit-BFS) | 21376 / 21425 | — |
| w1_p2 (ширина 1, штраф 2) | 19988 | −6.5% |
| w1_p3 (ширина 1, штраф 3) | 18995 | −11.1% |
| w2_p2 | 19723 | −7.9% |
| w3_p2 (ширина 3, штраф 2) | 21287 / 19851 | −0.4% / **−7.2%** |
| w4_p2 / w6_p2 (шире) | не измерены (прогон прерван) | — |

**Вердикт: negative.** Решётка вредит во всех вариантах (−7…−11%). w3_p2 при повторе
21287→19851 (разброс ~7%) — первый «−0.4%» оказался выбросом; сам большой run-to-run разброс
weighted-GoalRows тоже минус. Причина: iron почти-открытая карта, навязанные one-way детуры
против назначения стоят агенту больше, чем выигрыш на анти-конфликте (та же болезнь: ковровый
one-way −2.5% в heuristics §iron-GoalRows, «гребёнка» −45% на warehouse ниже). Патч работает
корректно (решётка реально меняет маршрут через HM — иначе не было бы −11%), но как рычаг мёртв.
Флаг остаётся default-off. Артефакты: `gg_viz/iron_lattice/w*_p*.{txt,flow}`, out.json
`logs/out/out_iron_0[012]_*gg_weights=1*.json` (реплей — `scripts/view.sh`).

## 2026-07-07 — manual «sides» flow-GG на fulfill: > DISABLE, но < committed ENABLE [negative]

> **⚠ ПОПРАВКА (баг конвертера flow→GG).** Первый прогон гнался через
> `scripts/lane_gg.py --flow-in`, который **НЕ читает DANGER-секцию** `.flow` (24900
> one-way-клеток) → сгенерённый GG имел **0 hard-блоков** (против потока лишь soft-штраф 8),
> т.е. поле БЕЗ one-way. В viewer это видно: агент разворачивается в danger-зоне и идёт против
> потока. Правильный конвертер — **`scripts/lane_gg_dump.py`** (его порт использует
> `gg_editor.html`): читает DANGER, блокирует FW против/поперёк в `x` (37350 блоков),
> connectivity OK. Перегон с корректным GG (`..._sides_manual_gg.txt`):
> **fulfill-A 16846 → 15428 (−8.4%), fulfill-B 29500 → 30121 (+2.1%)**. Вывод не меняется
> (оба flow << ENABLE 23266/33122), НО жёсткий one-way на fulfill-A даже вредит
> (переусложнение — нет срезок против потока). Траектории:
> `viz_results/fulfillA_flow_16846.json` (soft, баг) и `fulfillA_flow_oneway_15428.json` (one-way).
> Числа ниже (16846/29500) — от бажного soft-поля, оставлены для контекста.

Ручной lane-field `warehouse_long_corridor_large_sides_manual.flow` (правлен в
`scripts/gg_editor.html`) сконвертирован в GG-дамп через `scripts/lane_gg.py --flow-in`
(`solution/guidance_graphs/warehouse_long_corridor_large_lanes__sides_manual.txt`, маркер GG,
140×500) и загружен через `LORR_LOAD_GG` под `--guidances FILE`. Фрейм: **планировщик
EPIBTX(3)** (plain, depth 3), scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign, executor
PRIORITY_TPG (kDefaults), fulfill-A/B, **10k тиков**, real delay, **p4×t16**. Сырьё:
`bench_results/fulfill_gg_sides_manual_20260707/`.

| Сценарий | DISABLE | ENABLE (committed GG) | flow (manual sides) | flow vs ENABLE |
|---|---:|---:|---:|---:|
| fulfill-A | 8639 | **23266** | 16846 | **−27.6%** |
| fulfill-B | 12877 | **33122** | 29500 | **−10.9%** |

**Вывод [negative для manual flow]:** ручной «sides»-field резко бьёт no-guidance (A +95%,
B +129% vs DISABLE) — направленные полосы душат встречный гридлок warehouse-коридоров. НО он
проигрывает существующему committed-GG (`guidance_graphs/warehouse_long_corridor_large.txt`):
−27.6% fulfill-A, −10.9% fulfill-B — вне шума. Причина по данным: конвертация пометила поле
грязным (report-only: **rogue=1860, left_feed=1068** при head_on=0/cross_dump=0/vortex=0) —
~1.9k rogue-клеток (перпендикулярный клин в полосе) + 1k left-feed создают трение, которого
нет в вылизанном committed-GG. Ручной sides-раскрас в текущем виде — НЕ замена production-GG.

**Sanity:** ENABLE 23266/33122 выше записанного эталона baselines (cols=6: A=20596/B=30561) на
+13.0%/+8.4% — вероятно committed GG-файл лучше программного cols=6 (ENABLE авто-грузит файл, не
set_warehouse), либо дрейф; вывод не блокирует (все три конфига — в одном бинаре/прогоне).

Команды:
```
python3 scripts/lane_gg.py --map example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map \
  --flow-in gg_viz/warehouse_long_corridor_large_lanes2/warehouse_long_corridor_large_sides_manual.flow \
  --out solution/guidance_graphs --tag _sides_manual --zoom 10,10,120,400
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners "EPIBTX(3)" --guidances DISABLE ENABLE --parallel 4 --threads 16
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners "EPIBTX(3)" --guidances FILE \
  --env-sweep LORR_LOAD_GG=solution/guidance_graphs/warehouse_long_corridor_large_lanes__sides_manual.txt --parallel 4 --threads 16
```

## 2026-07-04 — orz lane-GG раунд 2 (задача 38, guidance-3): СТРУКТУРНЫЕ one-way полосы +14%

Полный лог 9 раундов / 22 ячеек: [`loop_ideas/38_lane_gg_orz/log.md`](../../../loop_ideas/38_lane_gg_orz/log.md);
сырьё: `bench_results/lane_gg_orz_20260704/`. Фрейм: **EPIBTX d3 + SYNC_STEP**, orz 10k, real delay,
p2×t16, `--guidances DISABLE` + `LORR_LOAD_GG=<дамп lane_gg.py>`. Канарейки коллапса: fin/win 4Q =
средний finished за 50-тиковое окно в последней четверти, q4/q1 = отношение четвертей.

**Чемпион: `vor_against0` = 7202 (2-run 7221/7183; v2-дамп 7132/7178)** — voronoi-полосы
right-хиральности, **'x'-блок движения против полосы** (ребро физически отсутствует в Graph:
graph.cpp:42-48) + minimal-repair связности (231-523 клапана весом 8). vs шипнутый FILE 6303
**+14.3%**, vs PROGRAM set_game ~6420 **+12.2%** — далеко вне шума (разброс чемпиона 0.5-0.6%).
Канарейки: fin/win 4Q 18.6→27.1, q4/q1 0.381→0.571 — снежный ком коридорного гридлока задушен
структурой (лобовой скрежет невозможен by construction).

Лестница осей (все прочие хуже чемпиона или в шуме): FILE 6303 → PROGRAM ~6420 → vor (soft
полосы) 6553 → vor_cross2 6677 (+канарейки раньше тоталов) → **vor_against0 7202**. Закрытые
оси: median-neutral (5526/6006 — нейтральная осевая стягивает встречку), w-against 32≈8
(**HM обходит against-рёбра за 2 поворота+cross ≈ +3 — вес не работает, подтверждено A/B**),
random-chirality×hard −16% (сходящиеся поля = двойные блоки), narrow-oneway span 4/12/16
(−7..−12%, orz не one-way'ится: 42-124k repair-рёбер), flow-smooth r2/r3 (−9..−12%: у
диагонального потока «против» = два кардинала → hard-блок душит манёвр; **hard-блокам нужны
кардинальные потоки**), brake/congestion-pricing (тормоз 1→3 южной полосы ствола col986 НЕ
сдвинул поток: параллель cols 1049-1070 ведёт на ЮВ, не к ЮЗ-целям — коридоры безальтернативны,
согласуется с DHM −61%), against-fallback 32, op_weight_lambda 0.3/1.0 (per-op канал ≈ HM).

**Потолок static-GG ≈ 7.2k.** Остаток до 9-10k (ранний темп 47/окно ≈ 9.4k/прогон) — demand-side:
воронка выхода ствола = merge-горло, статические веса не расшивают → admission/metering на входах
коридоров (задача 37). Полосный субстрат — enabler (очереди чистые, направленные).

Флагман-контроль (v2-дамп, STEP-мода): **PEPIBTX_LNS+STEP = 7023 vs 5681 ENABLE/FILE = +23.6%**
(критерий задачи 38 «флагман ≥ планки EPIBTX+SYNC 6303» перекрыт: +11.4%); EPIBTX+STEP = 6758 vs
6140 = +10.1%. Все 4 ячейки матрицы задачи 37 подняты двузначно.

**Раунд юзер-дизайна (визуальный co-design, раунды 12-16): ЭТАЛОН = `spotfix` 7313 (2-run
7339/7286, ±0.7%)** — диагональное поле + hard-против + точечная нейтрализация 3690 клеток с
нарушениями валидатора (диагноз юзера «пересечения потоков = коллизии» подтверждён: +2.3% над
чемпионом, br4Q −39%). Cardinal-ветка (идеальные кардинальные ленты, валидация 0/0/0) доведена
до визуально чистой сетки, но перф −10% (6324/6445): **визуальная чистота ≠ скорость — свобода
манёвра диагонального поля несущая**; halo-нейтрализация −25% (покрытие директивами несущее).
Инструментарий `scripts/lane_gg.py` этой кампании: `--field-mode diagonal|snap|cardinal`,
валидатор полей (head_on/rogue/cross_dump/left_feed) + перекраска/карманы/заливка/нейтрализация,
minimal-repair связности (`--against-fallback`), `--flow-smooth`, `--brake`,
`--left-feed-penalty`, `--zoom-dpi`.

## 2026-06-30 — GG ENABLE vs DISABLE ablation + баг DISABLE (исправлен)

Конфиг: planner **EPIBTX(3)**, scheduler/executor = CONFIG (флагман), **DHM off**
(`--dhm DISABLE`), 10000 тиков, real delay. fulfill/orz/bos p4×t16, dense p64×t1.
Сырьё (траектории + run-логи + CSV) — `gg_logs/{fulfill,dense,orz,bos}/`.

| карта/группа | GG off | GG on | Δ |
|---|---|---|---|
| fulfill-A (warehouse) | 6430 | **17134** | +166% |
| fulfill-B (warehouse) | 10389 | **25865** | +149% |
| orz (game) | 4855 | **6442** | +33% |
| dense·maze | 9309 | **12650** | +36% |
| dense·rand | 40701 | **53074** | +30% |
| dense·room | 17253 | **20286** | +18% |
| dense·tunnel | 4671 | **4873** | +4% |
| dense·simple | 1016 | **1045** | +3% |
| bos (city) | **8225** | 8078 | −1.8% (шум) |

**Вывод:** GG критичен на warehouse (×2.5), заметен на game/dense (maze/rand/room),
почти инертен на simple/tunnel, нейтрален/слегка негативен на city.

### ⚠️ Баг: `LORR_GUIDANCE=DISABLE` не выключал GG на картах с GG-файлом
До 2026-06-30 `guidance.type=DISABLE` НЕ выключал GG на картах, у которых есть
`solution/guidance_graphs/<map_basename>.txt` (**warehouse, orz, room**): бридж
([`shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp)) авто-грузил файловый GG
в `get_gg()` независимо от `guidance.type`. Гейт по `guidance.type` стоял только на
ПРОГРАММНОМ дефолт-GG (`set_warehouse/set_game/...`), т.е. работал лишь для карт БЕЗ
файла (simple/tunnel/maze/rand/bos).

**Фикс:** под `guidance.type==DISABLE` пропускаем авто-load файла (явный `LORR_LOAD_GG`
уважается всегда) → `get_gg()` остаётся нейтральным default'ом → GG реально off.
Флагман (`ENABLE`) байт-в-байт. Проверка: в DISABLE-run-логах исчезает строка `loaded GG`.

**Следствие:** прежние A/B «GG ENABLE vs DISABLE» на **warehouse/orz/room** сравнивали
идентичные конфиги (GG всегда вкл) — выводы по GG-ablation на этих картах невалидны,
перепроверить при необходимости.

## Зональный GG-билдер warehouse (fulfill-A, PROGRAM) — 2026-07-07

`set_warehouse` (graph_guidance.cpp) — программный код-билдер warehouse-GG. Реверс
ENABLE-файла `warehouse_long_corridor_large.txt` (hand-tuned v9) подтвердил: PROGRAM
(set_warehouse с дефолтными `WarehouseZoneWeights`) == файл **байт-в-байт по free-клеткам**
(стены 1 vs 0 — косметика, вес непроходим). Зоны `build_warehouse_layout` ↔ компоненты:
склад = `H_TUNNEL/V_TUNNEL/CROSS/OPEN`; ямки = `BAY`+`POCKET` (бордюрные тупики);
between = `HIGHWAY_HORIZONTAL/VERTICAL` (открытое кольцо).

**Baseline PROGRAM fulfill-A = 23252** (≈ ENABLE 23266). Шум: повторы 23252/23258 =
**0.03%** (fulfill-A стабилен within-run, ловим мелкие дельты).

**Тюнинг весов (уже существующие `LORR_GG_WH_*_AGAINST`, within-run на fulfill-A):**
усиление штрафа «против потока» в узких коридорах помогает — 1-клеточные проходы при
слабом штрафе дают head-on клинчи. Лучший стек (чистый 2×2 vs ENABLE=h100/v100):

| against (h / v) | fulfill-A | vs ENABLE |
|---|---:|---:|
| 100 / 100 (ENABLE) | 23210 | — |
| 200 / 100 | 23362 | +0.7% |
| 100 / 500 | 23634 | +1.8% |
| **200 / 500** | **24036** | **+3.6%** |

`cross_against` добавляет ещё ~+1.5% (пик 600; 1200 уже вредит); `v_tunnel_against`
выходит на плато к ~500 (2000 не лучше). Итог: **h=200 / v=500 / cross=600 ≈ +3-5%** к
ENABLE. Между-ран разброс ~1-2% → сравнивать ТОЛЬКО within-run (within-run шум 0.03%).

**Схемы потоков (экспериментальные флаги, ПОСЛЕ теста откачены):** пробовали заменить
змейку (чередующиеся односторонние ряды) на:
- **гребёнка** (все aisle в одну сторону): **−45%** (12942 vs 23790);
- **двусторонние aisle** (поток NEUTRAL): **−44%** (13368).

Причина: aisle тут **1-клеточные**, любой двусторонний / однонаправленный 1-клеточный
коридор = лобовые и дедлоки (симуляция шла в 1.4× дольше — планировщик захлёбывался).
**Змейка структурно единственная жизнеспособная** для этого склада.

**Ямки (pocket flow-out, экспериментально, откачено):** поток «наружу» из BAY/POCKET не
окупается (−0.4..−1.1%) — ямки не узкое место.

**Решение: дефолт GG оставлен = v9/ENABLE** (тюнинг весов НЕ зашит в дефолт, доступен через
env `LORR_GG_WH_*`); экспериментальные флаги схем/ямок откачены из `graph_guidance.{cpp,hpp}`.

## Строгий one-way "flow-lane" GG (hard block) — ❌ РЕГРЕСС (2026-07-15, запрос юзера)

Гипотеза: внутри прямоугольной зоны склада ЗАПРЕТИТЬ (hard `x`) движение и ротацию против
потока; junctions (CROSS, 3/4 соседа) — только along-flow выходы. Генератор
`scripts/flow_lane_gg.py` (воспроизводит `build_warehouse_layout`; flow в H/V-туннелях + CROSS;
периметр нейтрален как возвратная петля; **сильно-связно verified в python**). Скормлен через
`LORR_LOAD_GG` (загрузка подтверждена в run-логе). fulfill-C-D2H, EPIBTX(3), 10k, p1×t30.

| planner_mode | flow-lane GG | v2-GG baseline | Δ |
|---|---:|---:|---:|
| SYNC_STEP | 6833 | 15591 | **−56.2%** |
| STEP | 9269 | 11605 | **−20.1%** |

**Вывод:** hard one-way — тупик. `against` как **BLOCKED** заставляет агентов на длинные объезды
через периметр (связность есть, но кружная) → обвал throughput; знак SYNC>STEP переворачивается.
Рычаг GG = ТОНКИЙ contraflow-**penalty** (v2: against=100, разрешено но дорого), не запрет.
Направленная ротация — доп. вред. Сырьё: `bench_results/20260715_fulfillC_D2H_flowlane_gg/`.
