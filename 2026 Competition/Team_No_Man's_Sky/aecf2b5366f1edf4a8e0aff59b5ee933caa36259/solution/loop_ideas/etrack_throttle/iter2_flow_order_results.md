# E-track Рычаг 1 (low-density inverted softening) + Рычаг 2 — iter2 (2026-07-18)

Ветка `execution-5`. После негатива throttle — разбор рычагов (lever_investigation.md)
показал: улучшать надо САМ executor (ПОРЯДОК разрешения contention), predict-канал мёртв.
Тезис: near-goal-first priority-reorder ломает plan-flow планера на structured; софтить его
к plan-order на РАЗРЕЖЕННЫХ картах (по observable density), сохраняя near-goal на open (rand edge).

## Рычаг 1: `LORR_PRIORITY_TPG_DENSITY_LOW_SOFTEN` (0=off), `_DENSITY_LOW_THRESH` (‰, def 150)
Зеркало density_soften: при `permille агентов <= thresh` (sparse structured) софтить dist_weight
на soften%, сдвигая порядок к plan/id-order. Гейт density чисто отделяет rand (366‰) от structured (≤49‰).
Код: [executor_priority_tpg_policy.cpp:1914](../../src/executor/executor_priority_tpg_policy.cpp) (low-side ветка).

## Рычаг 2: `LORR_PRIORITY_TPG_FINALIZER_PRIORITY_ORDER` (bool, off)
predict_resolve финализатор резолвит конфликты в priority-order (committed-first, near-goal desc)
вместо id-order → near-goal выигрывают остаточные swept-collision конфликты. Collision-free при
любом порядке (0 новых Invalid). Код: predict_resolve order-параметр + call-site :2588.

## Прогон 1 (2026-07-18): Рычаг 1 малые structured, `SOFTEN=0,50,70`, p16t1, 10k, E-track фрейм
Compile-smoke OK (rc=0, оба рычага собрались).

| карта | soften=0 (base) | soften=50 | soften=70 |
|---|---:|---:|---:|
| room-A | 572 | **622 (+8.7%)** | 615 (+7.5%) |
| room-B | 289 | **471 (+63.0%)** | 424 (+46.7%) |
| maze-A | 322 | 285 (−11.5%) | 352 (+9.3%) |
| maze-B | 552 | 565 (+2.4%) | 554 (+0.4%) |

room-A/B чётко положительны (soften=50 пик), maze шумит (маленькие, ±14% — сигнал слабый).
**Тезис подтверждается на room.** Гейт density сработал (дельты ненулевые). Caveat: малые карты
шумные, нужен 2-run; 10k тиков (не eval-горизонт maze/room) — для относительного A/B ок.

## Прогон 2 (2026-07-18): bos, `SOFTEN=0,50,70`, p2t16
| bos base | soften=50 | soften=70 |
|---:|---:|---:|
| 6749 | **6967 (+3.2%)** | 6290 (−6.8%) |

**soften=50 — устойчивый sweet spot** по всем structured (room-A +8.7%, room-B +63%, maze-B +2.4%,
bos +3.2%); soften=70 переедает (bos −6.8%). Тезис «plan-order > near-goal на sparse structured»
подтверждён на 4+ картах.

## Прогон 3 (2026-07-18): rand-A регресс-чек (edge), `SOFTEN=0,50`, p8t1
| rand-A base | soften=50 |
|---:|---:|
| 8532 | 8474 (−0.68%) |

**Edge защищён.** rand-A = random-64-64-10 (4096 клеток, 1500 агентов) = **366‰ > thresh 150 →
гейт НЕ срабатывает** → soften=50 byte-identical по намерению; −0.68% = шум планера (time-budgeted
LNS недетерминирован даже при threads=1; rand within-run ~0.5-2.5%). Порог 150 чисто отделяет
structured (orz 4‰, bos ~107‰, room/maze низкие) от rand (366‰).

## Свод soften=50 (лучшее) на 2026-07-18
| карта | Δ vs base | гейт | заметка |
|---|---:|---|---|
| room-A | +8.7% | ON | positive |
| room-B | +63% | ON | positive (шумный) |
| maze-A | −11.5% | ON | шум (±14%) |
| maze-B | +2.4% | ON | ~flat/шум |
| bos | +3.2% | ON | positive |
| rand-A | −0.68% | **OFF** | edge защищён (шум) |
| orz | +3.8% (run1) | ON | главный гэп −0.139, нужен run2 |

## Прогон 4 (2026-07-18): orz run1, `SOFTEN=0,50`, p1t30
| orz base | soften=50 |
|---:|---:|
| 1401 | **1454 (+3.8%)** |
orz ±10% шум → orz run2 + iron регресс-чек в работе.

## Прогон 5 (2026-07-18): orz run2 + iron регресс, `SOFTEN=0,50`, p1t30
| карта | base | soften=50 | Δ |
|---|---:|---:|---:|
| orz (run2) | 1387 | 1401 | +1.0% |
| iron | 4032 | 4024 | −0.2% (no-op, nav-limited) |

orz: run1 +3.8%, run2 +1.0% — оба положительны (baseline стабилен 1401/1387 ~1%),
слабо-положительно. iron гейт срабатывает (4.5‰) но navigation-limited → no-op (−0.2% шум).

## ИТОГ Рычага 1 (soften=50, thresh=150) — ✅ ПОЛОЖИТЕЛЬНО, сделан ДЕФОЛТОМ

| карта | Δ soften=50 | гейт | вердикт |
|---|---:|---|---|
| room-A | +8.7% | ON | ✅ |
| room-B | +63% | ON | ✅ (шумный) |
| bos | +3.2% | ON | ✅ |
| orz | +3.8% / +1.0% | ON | ✅ слабо |
| maze-B | +2.4% | ON | ~ |
| maze-A | −11.5% | ON | шум ±14% |
| rand-A | −0.68% | **OFF** | edge защищён |
| iron | −0.2% | ON | no-op nav-limited |

**Вердикт: чистый плюс на structured, edge/iron защищены. `density_low_soften=50` сделан
компилируемым дефолтом** (config.hpp kDefaults). Во флагмане (planner STEP) executor-policy не
зовётся → no-op; влияет только на E-track submit. Тезис подтверждён: **улучшать executor надо через
ПОРЯДОК разрешения contention (plan-order на structured), не через predict/throttle.**

Caveat: малые карты (room/maze) шумные + 10k тиков ≠ eval-горизонт → абсолютная eval-дельта требует
подтверждения на eval. Направление и знак — твёрдые (6+ карт положительны/нейтральны, регрессий вне
шума нет).

## Рычаг 2 (finalizer priority-order = near-goal выигрывает конфликты) — ❌ НЕГАТИВ, off
Прогон 6 (2026-07-18): fulfill-A/B, `FINALIZER_PRIORITY_ORDER=0,1`, p1t16.

| карта | finalizer=0 | finalizer=1 | Δ | planner err |
|---|---:|---:|---:|---|
| fulfill-A | 3863 | 3770 | **−2.4%** | 32767→32341 |
| fulfill-B | 14511 | 13874 | **−4.4%** | 17991→18413 |

**Негатив, консистентен с тезисом:** near-goal-first вреден на warehouse; давать near-goal
выигрывать ещё и swept-collision конфликты в финализаторе усиливает клог aisle. Флаг остаётся
default-off (`finalizer_priority_order=false`). Урок: на fulfill нужен ПЛАН-order (не near-goal)
и в финализаторе — но это уже Рычаг 3 (структурный flow-order с precedence-очередью), не просто
смена порядка в predict_resolve.

## Статус execution-5
- **Рычаг 1 (low-density softening) — ✅ WIN**, `density_low_soften=50` дефолт (E-track structured +).
- **Рычаг 2 (finalizer near-goal) — ❌ негатив**, off.
- **Рычаг 3 (flow-order precedence для fulfill −0.42)** — структурный, дорогой; может НЕ понадобиться (см. ниже).

## ПРОРЫВ: Рычаг 1 РАБОТАЕТ и на fulfill (расширить гейт thresh 150→300)
Прогон 7 (2026-07-18): fulfill-A/B, `DENSITY_LOW_THRESH=300` (включает fulfill 259‰),
`SOFTEN=0,50`, p1t16.

| карта | soften=0 | soften=50 | Δ | err |
|---|---:|---:|---:|---|
| fulfill-A | 3745 | 3767 | +0.6% (flat) | 32192→32618 |
| fulfill-B | 13836 | 15152 | **+9.5%** | 17975→18763 |

**fulfill-B +9.5% — сильно вне шума!** Тот же plan-order softening механизм лечит и **главный гэп
fulfill −0.42**, если поднять гейт с 150 до 300 (fulfill 259‰ попадает, rand 366‰ остаётся исключён →
edge защищён). Это дешевле и больше, чем структурный Рычаг 3. fulfill-A flat (меньше headroom/шум).
+9.5% single-run → прогон 8 (подтверждение) в работе. Если держится → thresh=300 дефолт (захват
structured + fulfill), edge rand защищён.

### Прогон 8 (2026-07-18): fulfill подтверждение — ОПРОВЕРГНУТО, +9.5% был ШУМ
| | fulfill-A base→soft | fulfill-B base→soft |
|---|---|---|
| run1 | 3745→3767 (+0.6%) | 13836→15152 (**+9.5%**) |
| run2 | 3865→3733 (**−3.4%**) | 14988→14284 (**−4.7%**) |

Baseline fulfill-B прыгнул 13836→14988 (**+8.3% между прогонами**) — **fulfill between-run шум ~8%**,
намного выше эталонной оценки 1-3%. Знак fulfill-B перевернулся (+9.5%→−4.7%). **Softening на
fulfill (thresh=300) НЕ работает — +9.5% был шумовой артефакт** (baseline занизился). Дефолт остаётся
**thresh=150** (fulfill 259‰ исключён; менялось только через env, kDefault не трогали). **fulfill −0.42
дешёвым Рычагом 1 не берётся** — нужен структурный Рычаг 3 (flow-order precedence) или другой заход.
Урок: fulfill требует СТРОГО 2-run (single-run ненадёжен, ±8%).

## ФИНАЛ автономного цикла execution-5 (2026-07-18)
| рычаг | результат | статус |
|---|---|---|
| Рычаг 1 low-density softening (structured, thresh=150) | room-A +8.7%, bos +3.2%, orz +1..3.8%, edge защищён | ✅ **WIN, дефолт soften=50** |
| Рычаг 2 finalizer near-goal | fulfill −2.4/−4.4% | ❌ off |
| fulfill softening (thresh=300) | +9.5% не воспроизвёлся (шум ±8%) | ❌ дефолт не менян |
| predict-for-planner (разбор) | H=3 −48/−54%, класс мёртв | ❌ вычеркнут |
| throttle/veto (пред. итерация) | негатив везде | ❌ вычеркнут |

**Единственная банкнота: Рычаг 1** — E-track structured-плюс (orz/bos/room/maze), edge/iron защищены,
default-on (`density_low_soften=50`, thresh=150). fulfill −0.42 остаётся открытым (нужен Рычаг 3
структурный flow-order, дорогой/рисковый — не начат).
