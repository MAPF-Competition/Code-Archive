# E-track Рычаг 3: flow-order precedence gate (2026-07-18)

Ветка `execution-5`. Цель — главный гэп **fulfill −0.42** (конкурент +74% задач на
идентичном сток-плане → достижимо только executor'ом). Тезис (из Рычага 1
подтверждён): near-goal-first reorder ломает traffic-flow планера на structured;
Рычаг 3 возвращает plan-order **жёстким гейтом** в узких клетках (не мягким
attenuation, как Рычаг 1).

## Механизм (env-gated default-off)
Порт TPG-precedence из stock DEFAULT-executor (`default_planner/default_executor.cpp`:
tpg[cell] = очередь агентов, планово входящих; FW разрешён только `tpg[next].front()==i`).

`LORR_PRIORITY_TPG_FLOW_ORDER_DEGREE` (N, 0=off) + `_FLOW_ORDER_AGE` (K, def 8):
- Каждый тик строим `flow_front[cell]` = plan-order-front (ПЕРВЫЙ агент, входящий FW
  в клетку при forward-симуляции staged_actions окна; храним только front — дёшево).
- В cell-fixpoint ([executor_priority_tpg_policy.cpp:2177](../../src/executor/executor_priority_tpg_policy.cpp)):
  агент i с FW в клетку `next_loc`, где `degree(next_loc) <= N` (узкая) и
  `blocked[i] < K` (не aged), уступает (STOP), если `flow_front[next_loc] != i`.
  → в узкие aisle входят в plan-order планера, а не near-goal-reorder.
- **Anti-deadlock:** aged агент (`blocked >= K`) обходит гейт (head-of-line не вечен).
- В open клетках (degree > N) — старое priority-поведение (rand edge сохранён).

degree=0 (default) → build+gate пропущены, byte-identical с текущим (Рычаг 1 soften=50).

## Отличие от мёртвого throttle
Throttle держал агентов АРБИТРАРНО (планер не знал). Здесь гейт = plan-order,
который планер САМ построил → flow не рушится, десинка нет. Уступает только тот, кто
ВКЛИНИВАЕТСЯ в aisle вне планового порядка.

## Тест-план
Свип `FLOW_ORDER_DEGREE={0,2,3}` × `AGE={8}` (потом {6,12}). Карты:
- room/maze (p16t1) — быстрый сигнал + compile-smoke + freeze-чек.
- **fulfill-A/B (p1t16, 2-run обязательно — шум ±8%)** — главный таргет.
- rand-A (p8t1) регресс-чек edge. orz/bos (p1t30/p2t16).

## Прогон 1 (2026-07-18): малые structured, `FLOW_ORDER_DEGREE=0,2,3`, p16t1 (compile-smoke)
Compile OK (rc=0), freeze нет (12 ячеек за 16 мин как обычно). На фоне Рычаг1 soften=50.

| карта | deg=0 | deg=2 | deg=3 |
|---|---:|---:|---:|
| room-A | 687 | 586 (−14.7%) | 590 (−14.1%) |
| room-B | 370 | 356 (−3.8%) | 504 (+36.2% шум) |
| maze-A | 309 | 305 (−1.3%) | 350 (+13.3% шум) |
| maze-B | 575 | 568 (−1.2%) | 546 (−5.0%) |

Смешанно-негативно: **room-A чётко −14.7%** (жёсткий гейт переконстрейнит — стопорит клетку в
ожидании plan-front слишком часто; мягкий Рычаг 1 там давал +8.7%). maze/room-B шумят. Малые
карты — не таргет; главное — fulfill (прогон 2 в работе).

## Прогон 2 (2026-07-18): fulfill таргет, `FLOW_ORDER_DEGREE=0,2,3`, p1t16 — ✅ ПОЛОЖИТЕЛЬНО (run1)
| карта | deg=0 | deg=2 | deg=3 |
|---|---:|---:|---:|
| fulfill-A | 3765 | **3877 (+3.0%)** | 3769 (+0.1%) |
| fulfill-B | 13883 | **14214 (+2.4%)** | 14604 (+5.2%) |

deg=2 положителен на ОБОИХ fulfill (+3.0%, +2.4%). Но fulfill between-run шум ~8% → в полосе шума,
ОБЯЗАТЕЛЬНО 2-run. Прогон 3 (подтверждение deg=0,2) в работе. Перф: build+gate добавили ~overhead
(84 мин vs 50), но dead ticks/OOM нет (mem 56GB, cpu 50%). Контраст с малыми structured (room −14.7%):
Рычаг 3 помогает warehouse-aisle, вредит room → нужен density/topology-гейт (не только degree), если
подтвердится.

## Прогон 3 (2026-07-18): fulfill подтверждение — ОПРОВЕРГНУТО, ШУМ
| | fulfill-A deg=0→2 | fulfill-B deg=0→2 |
|---|---|---|
| run1 | 3765→3877 (**+3.0%**) | 13883→14214 (**+2.4%**) |
| run2 | 3878→3850 (**−0.7%**) | 14848→14380 (**−3.2%**) |

Baseline прыгнул (fulfill-B 13883→14848 = +7%) — та же **±8% fulfill between-run дисперсия**. Знак
deg=2 перевернулся (+2.4%→−3.2%). **Рычаг 3 на fulfill не даёт реального выигрыша (шум).**

## ВЕРДИКТ Рычага 3: ❌ НЕ ОКУПАЕТСЯ, default-off
- **fulfill (таргет −0.42): ШУМ** — deg=2 +3.0/+2.4% (run1) → −0.7/−3.2% (run2), в полосе ±8%.
- **room (sparse structured): РЕГРЕСС** −14.7% (жёсткий plan-order гейт переконстрейнит узкие клетки,
  где мягкий Рычаг 1 давал +8.7%).
- **Перф**: build+gate добавили ~70% wall (84 vs 50 мин) на fulfill.
- Механизм корректен (компилируется, freeze нет, collision-free), но структурный порт plan-order
  precedence в узкие клетки НЕ бьёт noise на fulfill и вредит room. Флаг остаётся default-off
  (`flow_order_degree=0`). fulfill −0.42 executor-рычагами (throttle/softening/finalizer/flow-order)
  НЕ взят — вероятно, требует смены пути планера (недоступно в E-track) или иного захода.

**Урок (повторно): fulfill between-run шум ~8% — single-run fulfill дельты бесполезны, только 2-run.**
Дважды обожглись: softening (+9.5%→−4.7%) и flow-order (+2.4%→−3.2%).
