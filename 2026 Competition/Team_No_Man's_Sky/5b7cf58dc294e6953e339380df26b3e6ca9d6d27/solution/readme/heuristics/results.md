# Эвристики / DHM — результаты замеров

Канонические результаты экспериментов с congestion-эвристикой (DHM, movement_heatmap, anticipatory
TrafficFlow, static-HM). Iron BlockPDB/ClusterPDB-свип (block/cluster-size, повороты) вынесен в
[`iron_hm.md`](iron_hm.md). Обзор подсистемы — [`README.md`](README.md). Детальная итерационная история —
`loop_ideas/{heatmap,dynamic_hm,anticipatory_congestion,static_congestion_hm}/` в корне репо. Реестр
флагман-baseline — [`../../../BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md).

## Методология

- Бенч через `./scripts/run_remote.sh` (rsync→build→run→pull). Флагман CONFIG: planner EPIBTX·STEP,
  scheduler TOPK_HUNGARIAN_GREEDY·BACKGROUND, executor PRIORITY_TPG, guidance GG ENABLE. 10000 ticks,
  реальный pDelay.
- **Threading по размеру карты:** maze-A/B+room-A/B+rand-A/B/C/D (maze/room/rand, ≤1500 агентов) — `--parallel 16 --threads 1`;
  fulfill (warehouse 5000-10000) — `--parallel 1 --threads 16` (или `--parallel 2` по запросу).
- Метрика — `finished` (= `numTaskFinished`). Шум: maze-A/B+room-A/B+rand-A/B/C/D rand-C ~0.5% within / ~2.5% between-run;
  warehouse 1-run ~1-3%.
- Главная ось эксперимента — `dijkstra_lambda` (reactive DHM) и `dijkstra_anticipatory_lambda`
  (anticipatory). λ=0 на обоих → чистый HM (без congestion).

---

## 1. Reactive DHM ablation (главный результат — DHM это драйвер warehouse)

Чистый A/B `dijkstra_lambda` 0 (off) vs 6 (on), флагман. Источник: `loop_ideas/heatmap/dhm_ablation.md`.

| карта | DHM off | DHM on | Δ |
|---|---|---|---|
| fulfill-B (warehouse 5000) | 24082 | 29652 | **+23.1%** |
| fulfill-A (warehouse 10000) | 17169 | 19597 | **+14.1%** |
| simple | — | — | +5.7% |
| maze-A/B+room-A/B+rand-A/B/C/D Σ8 | — | — | +1.8% (rand-A +5.1%, room-B +7.1%) |
| tunnel-16 (узкий коридор) | 460 | 84 | **−81.7%** ⚠ REPLACE инфлирует единственный коридор |

**Вывод:** reactive DHM — главный драйвер на warehouse (+14…23%), скромный плюс на maze-A/B+room-A/B+rand-A/B/C/D, опасен на
узких single-corridor (REPLACE без обхода загоняет в detour-stuck). Shipped: λ6 на всех картах кроме
iron (hard-off, OOM).

## 2. movement_heatmap tuning — ФОРМА важнее магнитуды

Источник: `loop_ideas/heatmap/`, `loop_ideas/dynamic_hm/iter10_post_compress_breakthrough.md`.

- **Магнитудные рычаги** (cap × scale, scale=12) на maze-A/B+room-A/B+rand-A/B/C/D — **0%** (всё в шуме). Поднятие силы поля
  не помогает.
- **Spatial-spread** (форма: point-spike → холм с градиентом, chebyshev r2) на maze-A/B+room-A/B+rand-A/B/C/D — **+4.2%**
  (3-rep median). DHM прорезает ШИРОКИЙ объезд, когда у поля есть градиент. На fulfill spread нейтрален.
- **POST-COMPRESS аддитивный штраф** (stuck, iter10): maze-A/B+room-A/B+rand-A/B/C/D **+9.6%** total — драйвер TIGHT-budget
  random (rand-A 250ms +8.5%, rand-C 900ms +25.9%); LOOSE-budget (rand-B/D) слегка минусуют. Вывод:
  heatmap-сигнал ценен когда планер compute-starved (pre-compress log1p раздавливал штраф → потолок +1.4%).

## 3. Anticipatory congestion (TrafficFlow «будущее»)

Идея: штрафовать клетки предсказанного будущего пути (guide-русла TrafficFlow), а не накопленного
прошлого. Источник: `loop_ideas/anticipatory_congestion/`. Реализация — penalty из `traffic_at(cell)`,
суммируется/заменяет reactive в DHM (развязка по lambda).

- **Фаза 1 (anticipatory ПОВЕРХ reactive)** — maze-A/B+room-A/B+rand-A/B/C/D нейтрально (в пределах шума). Сумма коррелированных
  сигналов = двойной счёт.
- **Фаза 2 (изоляция, развязка reactive/anticipatory)** — maze-A/B+room-A/B+rand-A/B/C/D 2D `dijkstra×anticipatory`. ant-only(0,4)
  **+0.56%** над чистым HM ≈ reactive-only(6,0) +0.53% (изолированно работают одинаково). НО стэк
  both(6,ant) деградирует МОНОТОННО (−0.39 → −0.50 → −1.18% с ростом anticipatory) — двойной счёт: на
  стабильной загрузке будущее≈прошлому, штрафуют одни зоны.
- **Фаза 3 (anticipatory-only, прошлое выключено)** — maze-A/B+room-A/B+rand-A/B/C/D 3D `dijkstra×anticipatory×radius`:

| режим (dj, ant, r) | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | Δ vs flagship | Δ vs HM |
|---|---|---|---|
| pure HM (0,0,0) | 62592 | +0.11% | — |
| flagship reactive (6,0,0) | 62525 | baseline | −0.11% |
| **ant-only (0,6,0)** | **63043** | **+0.83%** | **+0.72%** |
| ant-only + radius2 (0,6,2) | 62469 | −0.09% | — |
| both (6,6,0) | 62802 | +0.44% | — |

**Выводы:** (1) ant-only(0,6,0) бьёт и reactive, и HM (+0.83%), per-map согласованно (все random
+0.3…+1.0%, room-B +3.7%, maze-A +7.8%; теряет maze-B −2.0%). (2) **radius ВРЕДИТ** anticipatory (r2
хуже) — ПРОТИВОПОЛОЖНО heatmap (где spread +4.2%): guide-русло уже линейно-распределено, доп. spread
размывает. radius=0 оптимален. (3) both хуже ant-only — добавление прошлого мешает (двойной счёт).

## 4. 3-way: без DHM / reactive DHM / anticipatory-only — maze-A/B+room-A/B+rand-A/B/C/D + fulfill (MAP-SPLIT)

Главный итог: congestion-сигнал нужен РАЗНЫЙ по типу карты. `loop_ideas/anticipatory_congestion/iter4_3way_dense_fulfill.md`.

| режим (dj, ant) | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | fulfill-B (5000) | fulfill-A (10000) |
|---|---|---|---|
| без DHM (0,0) | 62592 | 28011 | 18253 |
| **обычный DHM (6,0)** | 62525 | **34539** | **21033** |
| **ant-only (0,6)** | **63043** | 29876 | 17792 |
| both (6,6) | 62802 | 31816 | 19144 |
| reactive-DHM прирост vs без | −0.1% | **+23.3%** | **+15.2%** |
| ant-only vs reactive-DHM | **+0.83%** | **−13.5%** | **−15.4%** |

**Вывод:**
- **warehouse: reactive DHM ДОМИНИРУЕТ** (+23%/+15%, вне шума). anticipatory сильно хуже (−13…−15%),
  both хуже чистого reactive. Reactive heatmap точно ловит реальные bottleneck-заторы (узкие проходы
  между стеллажами); guide-русла TrafficFlow идеализированы (кратчайшие пути без конфликтов).
- **maze-A/B+room-A/B+rand-A/B/C/D/random: ant-only лучший** (+0.83%, per-map согласованно). На open-картах reactive heatmap
  шумный, guide-русла чище.
- Текущий flagship (reactive λ6 на всех) ОПТИМАЛЕН для warehouse, чуть subopt на maze-A/B+room-A/B+rand-A/B/C/D. ant-only имеет
  смысл только под `*_RANDOM_ONLY`-гейтом (random/maze-A/B+room-A/B+rand-A/B/C/D), reactive на warehouse.

## 5. Static congestion-HM (heatmap → GG → один build HM, без DHM) — РЕГРЕССИЯ

Идея: накопить heatmap, вшить congestion в GG-веса, построить HM один раз → убрать рантайм-DHM.
Реализация two-pass (профиль в /tmp; bake в preprocess). Источник: `loop_ideas/static_congestion_hm/iter1_results.md`.

| режим (rand-C) | finished | Δ vs adaptive DHM |
|---|---|---|
| adaptive DHM (flagship) | 24611 | baseline |
| static congestion-HM, cap=8 | 24394 | −0.88% |
| static congestion-HM, cap=0 (градиент) | 24328 | −1.15% |

**Вывод:** механика работает (bake чистый, congestion в HM, без DHM/concurrency/uint16-overflow), но
**регрессирует** — статический HM теряет темпоральную адаптивность (заторы движутся, DHM пересчитывается
— в этом выигрыш; статика проверена косвенно: магнитуда статичного поля = 0% на maze-A/B+room-A/B+rand-A/B/C/D). Градиент не спас.
Подтверждает: ценность congestion-эвристики — в АДАПТИВНОМ поле, не в статическом backbone. Фича default-off.

## 6. DHM λ-curve на fulfill — λ насыщена, магнитуда не рычаг (iter1A, 2026-06-26)

EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY, GG=ENABLE, 10k, реальный pDelay, p4×t16. Источник out_*.json.
`--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12`. (scheduler mode=BACKGROUND, недетерминирован →
мелкие дельты шумят, но λ-эффект сильно выше шума.)

| λ | fulfill-A (10000) | fulfill-B (5000) |
|---|---|---|
| 0 (DHM off) | 16942 | 25653 |
| 3 | 19870 | **30248** |
| 6 (default) | **20038** | 30017 |
| 9 | 19955 | 29994 |
| 12 | 19671 | 29515 |

DHM = **+18.3%** (A) / **+17.0%** (B) над off (подтверждает раздел 1 ablation). λ-оптимум — широкое
плато [3,6] (±0.8%); λ12 пере-штрафует (−1.8% A / −2.4% B) и заметно медленнее (congestion-detours).
**Магнитуда штрафа насыщена — λ НЕ рычаг.** → улучшение искать в содержании heatmap (signal_mode),
форме затухания, нормализации (threshold/cap) и reward (obj_path_progress / tflow). iter1B свипает
это. Детали: `loop_ideas/dhm_fulfill/`.

## 7. WAIT signal — DHM-рычаг на warehouse; магнитуда/decay/reward — нет (planning-10, 2026-06-26)

Кампания на fulfill (EPIBTX d3, GG ENABLE) систематически прощупала DHM. Вклад DHM огромен (+17-18%,
разделы 1/6), но его ТЮНИНГ-knobs в основном насыщены — единственный рычаг = ЧТО heatmap измеряет:
- **λ (dijkstra_lambda): насыщена** — плато [3,6] ±0.8%, λ12 пере-штраф (iter1A).
- **decay (stuck_decay): насыщена** — 0.99 (дефолт) оптимум на обеих; быстрее ВРЕДИТ разрежённому
  WAIT-сигналу (iter1B-decay).
- **reward (obj_path_progress): НЕГАТИВ** — монотонно −4..−16%; награда за прямоту к цели бьётся с
  congestion-detour назначением DHM (iter2). tflow_reward — вероятно тот же антагонизм.
- **signal_mode (ЧТО штрафовать): РЫЧАГ.** WAIT(0) > PRESENCE(1) > MOVEMENT(2), чистый порядок на обеих.
  WAIT = штрафовать реальные заторы (агент застрял), не присутствие (все агенты) и не поток (движущиеся).

| signal_mode | fulfill-A | fulfill-B | maze-A/B+room-A/B+rand-A/B/C/D/random Σ |
|---|---|---|---|
| 2 MOVEMENT | 18916 (−6.0%) | 29747 (−1.3%) | — |
| 1 PRESENCE (старый дефолт) | 20122 | 30129 | 57852 |
| **0 WAIT (НОВЫЙ дефолт)** | **~20570 (+2.4%)** | **~30520 (+1.5%)** | 57750 (−0.2%, нейтр.) |

**Флагман-валидация (iter7+8, 2 репа):** EPIBTX_LNS(4) — fulfill-B +1.3% (стабильно), fulfill-A +0.8%
(в пределах шума; rep1 −1.2% был шум, rep2 +2.7%), net положительный, БЕЗ регресса. WAIT помогает И
research-vehicle EPIBTX(3), И сабмит-планеру LNS.

**SHIP:** компилируемый дефолт `stuck_signal_mode` 1→0 (config.hpp). Warehouse: EPIBTX(3) +1.5-2.4% /
LNS +0.8-1.3%, random нейтрально, инертно везде ещё (DHM off). Откат `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.
Детали: `loop_ideas/dhm_fulfill/`.

## Сводка по направлениям
- **reactive DHM** — драйвер warehouse (+14…23%), shipped λ6. Узкие single-corridor опасны (REPLACE).
- **anticipatory-only** — лучший на maze-A/B+room-A/B+rand-A/B/C/D/random (+0.83%), но проваливается на warehouse (−13…−15%). Map-split.
- **static-HM** — не работает (теряет адаптивность).
- **heatmap форма** (spread +4.2%, post-compress +9.6%) — рабочие рычаги, важнее магнитуды.
- **signal_mode = WAIT** (что копить в heatmap) — warehouse +1.5-2.4%, ШИПНУТ дефолтом (planning-10);
  магнитуда (λ, decay) насыщена, reward (goal-directness) антагонистичен DHM.
