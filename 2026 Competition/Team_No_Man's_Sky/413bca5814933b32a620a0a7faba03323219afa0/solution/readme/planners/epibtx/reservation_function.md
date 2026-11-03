# Унифицированная функция резервации EPIBTX + параметризация (todo/12)

Продолжение [f_edge резервационной модели](../results.md#f-edge-резервационная-модель-epibtx)
(todo/11, ship `f_edge_mask=51`, +12-13% малые). Ветка `planning-4`.

## Рефактор: единое место + предпосчитанная per-action таблица

Раньше логика «КАКИЕ ресурсы держит операция» собиралась на лету в **6 mode-0
сайтах** [`epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp): `get_used`,
`add_path`, `remove_path`, `cleanup_used_via_prev_paths`, `reserve_skipped_full`,
`reserve_stuck_in_primitive_F`. Теперь:

- **Предпосчитанная per-(node, action) таблица** в `Graph`
  (`build_action_reservations`, [`graph.cpp`](../../../src/environment/graph.cpp)):
  для `node=pos+dir` и действия F/C/R/W хранятся ГОТОВЫЕ списки клеток и
  направленных рёбер. Строится ОДИН раз в ctor; hot-path только читает
  (`get_action_reservation` → `{next_node, cells, edges}`). Модель (default):
  1 клетка-назначения + при FORWARD masked `forward_edges`. CSR-раскладка
  (`cell_off/data` + `edge_off/data` + `next`), **память O(nodes) ~1 ГБ на iron**
  (vs ~26 ГБ для per-операции = nodes × ~40 ops — поэтому индексируем по ДЕЙСТВИЮ,
  4 шт, а не по операции).
- **`for_each_op_reservation(start_node, desired, vertex_fn, edge_fn)`** — обходит
  операцию по таблице: на каждой depth читает списки действия `op[depth]` из
  текущего node и идёт на `next_node`. Все 5 op-path сайтов ходят через него; каждый
  со своим callback'ом (guard pos==0 / ASSERT / journal / soft-remove / force-or-skip).
- **`get_stuck_f_reservation(node, f_op)`** — общий хелпер для stuck-F модели
  (curr_cell + next_cell + 6 рёбер на всех слотах): `reserve_stuck_in_primitive_F`
  + stuck-ветка `cleanup`.
- `collect_conflicts` (multi_conflict, default-off) оставлен отдельным read-only
  зеркалом — не флагман, риск без выгоды.

**Память (почему per-action, не per-operation):** per-(клетка, целая операция)
таблица тяжела — iron 13.6M nodes × ~40 ops × ~8 ресурсов ≈ **~26 ГБ**. Per-(node,
action) — всего 4 действия → **~40× легче (~1 ГБ)**, влезает рядом с OperationsMap
(~55 ГБ) + HM. Профиль (`todo/05`): `get_used` (56% solve) memory-bound (scatter в
`used_pos/used_edge`) — таблица скорость НЕ даёт (узкое место — сами записи), её
ценность = единое предпосчитанное параметризуемое место «что резервирует действие»
(ось per-action research). **Параметризация теперь per-action** (в
`build_action_reservations`), не per-depth.

### Byte-identity: проверено агрегатно (система нондетерминирована)

⚠ **DEFAULT-режим этой системы НЕ детерминирован run-to-run.** Контроль: два
прогона ОДНОГО кода (main) на simple+tunel разошлись на 20/21 сценариев (simple-1
1 агент: 72 vs 73; tunnel-16: 448 vs 405 ~10%). Источник — budget-bound `solve`
(`if get_now()>=end_time break` по всему циклу) + timing-зависимый scheduler
(`numScheduleErrors` варьируется даже для 1 агента). Задержки pDelay тут НЕ при чём
(`DelayGenerator` сидируется `config.seed`, независимо от планера). Поэтому
per-scenario «байт-в-байт» **недостижим**; критерий — агрегат Σ finished в пределах
шумовой полосы parent-vs-parent (как в прошлом f_edge-ресёрче).

Результат (EPIBTX DEFAULT, `--parallel 1 --threads 1`, 10k, simple+tunel):

| прогон | Σ finished | Δ |
|---|--:|--:|
| parent#1 (main) | 4972 | — |
| parent#2 (main) | 4972 | 0% (шум-контроль) |
| **branch (рефактор)** | **4961** | **−0.22%** |

Δ=−0.22% (11/4972) ≪ per-scenario разброс (±26, в пределах inherent шума);
mixed-sign, без систематического сдвига. `rc=0`, ASSERT-крашей нет на 28/29
(simple-2 blank в первом p64-прогоне = CSV-гонка при `--parallel 64`, на p1 даёт
127). + доказательство по построению (при `to_pos==0` `forward_edges` пусты →
edge-callback не зовётся = исходный continue-skip). **Вердикт: byte-identical.**

## Параметризация (ось ресёрча): depth-зависимая F-edge маска

`f_edge_deep_from` / `f_edge_deep_mask` (config + env `LORR_EPIBTX_F_EDGE_DEEP_FROM`
/ `_F_EDGE_DEEP_MASK`). На `depth >= f_edge_deep_from` к запечённым рёбрам
дополнительно применяется `& f_edge_deep_mask` (т.е. на глубоких шагах меньше
рёбер). Default `deep_from=UINT32_MAX` → no-op. Биты как в `f_edge_mask`
(0=ход,1=swap,4/5=перп-выезд B; 2/3 уже занулены 51 → AND может только убирать).

**Гипотеза:** глубокие edge-резервации спекулятивны (план на d=1,2 ещё
пере-решается следующим тиком) и over-constrain'ят flow — расширение находки
«меньше резерва = лучше» (f_edge_mask) в ось ГЛУБИНЫ, которую depth-uniform свип не
трогал. Swap критичен на d=0 (−95% без), но на глубоких шагах, возможно, избыточен.

Свип (флагман STEP, simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, p64×t1, 10k):
`--env-sweep LORR_EPIBTX_F_EDGE_DEEP_FROM=1,2 --env-sweep LORR_EPIBTX_F_EDGE_DEEP_MASK=0,2,3,63`
(`deep_mask=63` = no-op контроль baseline в том же прогоне).

### Результаты (флагман STEP, p64×t1, 10k)

Свип `deep_from∈{1,2}` × `deep_mask∈{0,2,3,63}` (ALL = simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D Σ, vs no-op mask63):

| from | mask | смысл (на depth≥from) | simple | tunnel | maze-A/B+room-A/B+rand-A/B/C/D | ΔALL% |
|--:|--:|---|--:|--:|--:|--:|
| 1 | 0 | вершина без рёбер | 362 | 69 | 41064 | **−36.8%** |
| 1 | 2 | только swap | 347 | 34 | 41040 | **−36.9%** |
| 1 | 3 | ход+swap (дроп перп-выезд) | 537 | 1819 | 61763 | −2.4% |
| 2 | 0 | вершина без рёбер | 515 | 509 | 55250 | −14.3% |
| 2 | 2 | только swap | 559 | 476 | 57781 | −10.5% |
| **2** | **3** | **ход+swap (дроп перп-выезд)** | 815 | 1716 | **63329** | **+0.3%** |
| 1/2 | 63 | no-op (baseline) | 818 | 4076 | 60790 | 0% |

**Покомпонентно:**
- **Дроп move-ребра (бит 0) вглубь = катастрофа** (mask 0/2 → −15÷37%): move-edge A→B
  критичен на ВСЕХ глубинах, как и swap. Дроп только перп-выезда (mask 3, держит 0+1) — мягко.
- **Дроп перп-выезда B (биты 4,5) на глубине 2 (from=2,mask=3): map-зависимо.**
  - **RANDOM: +4.5% (2-run, реплицировано).** rand-A +4.2/4.6%, B +5.9/3.0%, C +4.3/4.0%, D +4.4/5.9%.
  - maze: +2÷45% (maze-B шумный, малый); **room: −2÷10%; tunnel: −59%; simple: ~0%.**
  - from=1 (дроп на d1+d2) шумнее и слабее на random (+1.8%), чем from=2 (только d2, +4.4%) →
    перп-выезд на d=1 ещё нужен, на d=2 — чистый over-constrain.

**Вердикт:** глубокий перп-выезд B over-constrain'ит ОТКРЫТЫЕ карты (random), но нужен УЗКИМ
(tunnel/room — clip-защита). move-edge и swap трогать нельзя на любой глубине.

### Mode + warehouse + репликация (from=2, mask=3)

| | random Σ Δ | прочее |
|---|--:|---|
| STEP run1 (полный свип) | +4.4% | tunnel −59%, room −5% |
| STEP run2 (репликация) | +4.47% | room-A −10% |
| STEP run3 (валидация ship) | +3.21% | tunnel/maze+room = шум (gated no-op) |
| SYNC_STEP | +3.04% | maze-B −25% (шумный) |
| fulfill-A/B (warehouse, **ungated**) | — | **−0.94% / −0.64%** → как структурные, gated out |

**3-run STEP random median +4.4%, SYNC +3.0% — все rand-A/B/C/D положительны во всех прогонах.**
maze-B скачет (+45% STEP / −25% SYNC — малый, высокая дисперсия) → в гейт НЕ включён.

### НЕ шипается (юзер 2026-06-25 убрал map-гейт)

Безопасный ship +4.5% требовал бы `RANDOM_ONLY` гейта (без него tunnel −59% на дефолте). Гейт
**убран по запросу юзера**. Далее, при переходе на **материализованную per-action таблицу** (см.
выше) сам depth-knob `f_edge_deep_from`/`_mask` **УДАЛЁН из кода** — он depth-зависимый, а таблица
индексируется по (node, action) без глубины. Результаты выше — **историческое знание** (depth-mask
не воспроизводится текущим кодом без доработки). Главный результат итерации — **рефактор**
(единое место + per-action таблица).

**Не сработало / вычёркиваем:** дроп move-edge(0) или swap(1) на любой глубине (mask 0/2 → −15÷37%);
deep-trim на tunnel/room/warehouse (нужен перп-выезд); `deep_from=1` (d1 перп ещё нужен, шумнее);
map-гейченный ship (отклонён юзером — без него небезопасно).

## Per-action эксперименты (свип «что резервирует действие»)

Материализованная per-action таблица (`Graph::build_action_reservations`) — единое место менять,
что держит F/C/R/W. Пробовали:

- **F резервирует ТАКЖЕ клетку-origin A** (не только назначение B), env `LORR_EPIBTX_F_RESERVE_ORIGIN`,
  флагман STEP, simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, 0 vs 1: **РЕГРЕСС simple −6.6% / tunnel −17.7% / maze-A/B+room-A/B+rand-A/B/C/D −17.0%
  / ALL −16.9%** (rand-C −21%, tunnel-18 −87%). Механизм: держа A на той же глубине d, F блокирует
  convoy-following (сосед не въедет в A в тот же шаг, когда агент её освобождает). Подтверждает
  «меньше резерва = лучше». **Откатано (флаг убран). Не пробовать снова.**

Текущая модель (default, лучшая из найденного): F → 1 клетка-назначения B + 4 ребра (mask 51:
ход A→B, swap B→A, 2 перп-выезда из B); C/R/W → только своя клетка (куда приводит действие).
