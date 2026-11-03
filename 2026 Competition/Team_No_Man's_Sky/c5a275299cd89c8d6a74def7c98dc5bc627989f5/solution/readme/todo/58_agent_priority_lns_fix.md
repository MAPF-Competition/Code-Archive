# 58. Починить AgentPriority на флагмане (LNS-цель) — снять регресс fulfill-A/C/orz, НЕ откатывая

> **Флаг юзера 2026-07-16.** «continuous=true норм работает, проблема в другом; НЕ хочу
> откатывать — выяснить почему именно это ухудшило и улучшить.» Т.е. чиним механизм, не
> выключаем. Гейтит strongest-submit (~10.30 — см. [52](52_competitor_score_gap.md)).

## Диагноз (measured eval + code-grounded)

Сабмит **#76** (`d71d3a85`, 2026-07-15) = #75 + мои GG-правки + унаследованные пост-#75
default-on globals (**AgentPriority** `85ef6e5f` + **continuous** `18453548`). Total **293950 /
9.886 — −0.284 vs #75 (10.170)**. Регресс локализован покарточно:

| карта | #75 | #76 | Δ | причина |
|---|---:|---:|---:|---|
| fulfill-C | 11829 | 8465 | **−28.4%** | per-map конфиг + GG (v2) + SYNC — **байт-в-байт #75** → дельта ТОЛЬКО globals |
| fulfill-A | 27314 | 25481 | −6.7% | конфиг = #75 (`active_nearest_fraction=0.5`, v2) → globals |
| orz | 19949 | 18408 | −7.7% | конфиг = #75 (SYNC+throttle 0.4+spread) → globals / orz-шум ±10% |
| room-A | 981 | 865 | −11.8% | λ2 (dev +9.8% не перенёсся) **или** globals — не разделено |
| fulfill-B | 65093 | **73244** | **+12.5%** | мой v9 (🏆 NEW LH, отдельная победа — не трогать) |
| maze-A | 192 | **206** | +7.3% | λ1 (🏆 забрали LH) |

**Атрибуция fulfill-A/C/orz = globals доказана:** `test_config_override` этих карт байт-в-байт
`49b3536c`(#75)→HEAD (проверено `git show`), GG для A/C — тот же программный v2, F-в-стену
нейтрален (graph.cpp дропает ребро в стену). По указанию юзера (continuous OK) → корень в
**AgentPriority**.

## Корневая причина (что именно сломалось)

Коммит `85ef6e5f` сделал AgentPriority единственным источником `robot_power`, **заменив**
rank-градиент и **выбросив** scheduler-приоритет (с anti-starvation aging):

| | robot_power[r] | свойства |
|---|---|---|
| **Было** (#75) | `((N−rank)/N)^exp`, rank = позиция в `robots[].priority` (scheduler TOPK-Hungarian + deviation-aging, `planner_dispatch.cpp:390`), **exp=2** на warehouse/game | уникальный, крутой, tie-free, aging-aware |
| **Стало** (#76) | `dist_lambda·(1−d/dmax)` = `1·(1−d/dmax)`, d=HM до цели | near-goal→1, дальний→**≈0**, линейный, одинаковый на всех картах |

`robot_power` кормит **два** пути:
- **(a) порядок сборки** (DESC by power): `epibtx.cpp:1139-1141`, `epibtx_build.cpp:61` — PIBT conflict-winner.
- **(b) LNS-цель** `Σ progress·robot_power`: `epibtx_score.cpp:1096-1097` (`cur_score += diff·robot_power[r]`), `epibtx_build.cpp:562-563` (collision score-gate).

**Механизм регресса (почему бьёт плотные/delay/bottleneck, а не мелкие):**
- **H1 — старвейшн дальнего поля:** на 10k-агентной карте `dmax`≈диаметр, большинство агентов
  далеко → вес ≈0 → в цели (b) их прогресс не считается, в порядке (a) всегда проигрывают →
  застревают в аислах. На мелких разброс сжат — всех обслуживают.
- **H2 — ломает конвой в коридорах:** near-goal агент вглубине коридора обгоняет всю линию за
  собой. Коммит сам признаёт tunnel **−8%** «near-goal ломает convoy-порядок».
- **H4 — delay усиливает (fulfill-C −28% ≫ A −6.7%):** action_cost=10 → задавленный агент
  отстаёт в 10×, забивает фидеры pickup/dropoff; near-goal-пул опустошается, дальние фидеры
  (что пополнили бы) — ровно с весом ≈0.
- **H5 — выброшен scheduler-aging:** исчезла anti-starvation защита отстающих.
- Взаимодействие с throttle: `active_nearest_fraction` уже держит активными БЛИЖАЙШИХ агентов →
  distance-power биасит тот же near-набор второй раз (двойной near-bias на dense).

## 🔑 Разоблачение — почему не поймали до сабмита

`bench_results/20260715_dense_agent_priority_sweep/` (4 CSV): **фичу валидировали ТОЛЬКО на
plain `EPIBTX(3)`, НИ РАЗУ на флагмане `PEPIBTX_LNS`** (0 строк с PEPIBTX_LNS во всех файлах).
На plain EPIBTX луча MT-LNS нет → **путь (b) неактивен** → замер fulfill-C-D2H дал **+1.6%**
(работал только безобидный путь (a)). На флагмане активны ОБА, и (b) — где коллапс дальнего
поля в 0 губит саму цель оптимизации — даёт **−28%**. Сам коммит: «regress likely on large
maps, needs a run before submit» — run не сделали.

**Никогда не мерены с фичей:** fulfill-A, orz, iron, bos, room-A. fulfill-C — только plain
EPIBTX. Нет ни строки в `readme/planners/results.md`/`baselines*.md` (фича недокументирована).

## Ручки (формула `priority = dist_lambda·dist_score + stuck_boost`; env `LORR_EPIBTX_AGENT_PRIORITY_*`)

| поле | дефолт | env | роль | пригодность |
|---|---|---|---|---|
| `agent_priority_enable` | true | `_ENABLE` | мастер (off = старый rank-градиент) | инструмент A/B-локализации |
| `agent_priority_dist_lambda` | 1.0 | `_DIST_LAMBDA` | вес distance | →0 обнуляет всех (не uniform) — сам не фикс |
| `agent_priority_near_high` | true | `_NEAR_HIGH` | near=high / far=high | far=high dev-катастрофа — не трогать |
| `agent_priority_full_task` | false | `_FULL_TASK` | дистанция по всей задаче | fulfill-C-D2H +3.9% с ft1 — кандидат |
| `agent_priority_stuck_lambda` | 0.0 | `_STUCK_LAMBDA` | boost застрявшим (анти-старвейшн) | лечит H1/H5 в теории; dev-dense вредит — проверять |
| `agent_priority_stuck_thr` | 5 | `_STUCK_THR` | consec-WAIT тиков до boost | — |
| `agent_priority_stuck_scale` | 10.0 | `_STUCK_SCALE` | тиков до сатурации boost | — |

## План (ресёрч → фикс, всё под флагом, НЕ откат)

**Шаг 0 — Локализация (env-only A/B).** Флагман PEPIBTX_LNS, real delay, 10k, per-map threading:
fulfill-C / fulfill-A / orz с `LORR_EPIBTX_AGENT_PRIORITY_ENABLE=0` vs `1` (continuous ON в
обоих). Подтверждает виновника (AgentPriority vs continuous) и даёт ПЕРВЫЙ замер фичи на
флагмане. Ожидаемо enable=0 → возврат к #75.

**Шаг 1 — Дешёвые env-эксперименты (флагман fulfill-C, параллельно Шагу 0):** `full_task=1`
(dev +3.9% на C-D2H), `stuck_lambda={0.3,1}` (рескью старвейшн). Низкая уверенность — коллапс
(b) структурный — но дёшево исключить.

**Шаг 2 — Код-фикс (главная ставка; НЕ сейчас — в дереве работает LEAD_STEP-агент, задачи
[56](56_dynamic_task_state_propagation.md)/[57](57_fix_step_predictor_lead_step.md)).** Целить
путь (b), т.к. dev показал (a) на fulfill-C нейтрально-плюс. Под флагом, от точечного к общему:
- **2a. Развязать LNS-цель от AgentPriority** — оставить distance-power для порядка (a),
  вернуть rank-power в `epibtx_score.cpp:1096`/`epibtx_build.cpp:562`. Снимает −28%, сохраняет
  плюс порядка. Самый хирургический.
- **2b. Пол дистанции** — `robot_power = floor + (1−floor)·dist_score` (floor ~0.1-0.3): дальние
  не 0 → LNS их двигает (лечит H1). Новая ручка `_DIST_FLOOR`.
- **2c. Бленд rank+distance** — `power = rank_power·(1 + dist_lambda·dist_score)`: сохраняет
  уникальный крутой rank + aging (H3/H5), distance как модулятор. Ближе всего к «улучшить».

**Шаг 3 — Валидация** каждого фикса: fulfill-C/A/orz (возврат к #75) + регресс-гард
tunnel/room/rand (где фича хоть что-то давала) + fulfill-B (НЕ сломать v9-рекорд 73244) +
maze-A (не потерять LH). Записать в `readme/planners/results.md` + baselines (фича сейчас
недокументирована).

**Критерий успеха:** AgentPriority включён и fulfill-A/C/orz ≥ #75 → Total ~10.30 с работающей
фичей (а не выключенной).

Родня: [60](60_priority_objective_redesign.md) (умбрелла — качественный редизайн формулы
приоритета + многокомпонентная LNS-метрика; эта задача 58 = её узкий env-фикс/локализация),
[51](51_fulfill_c_delay_robustness.md) (fulfill-C delay), [52](52_competitor_score_gap.md)
(strongest-submit), [57](57_fix_step_predictor_lead_step.md) (тоже флагман-фикс).

> **⚠ Нумерация сабмита.** Ниже «#76» = коммит `d71d3a85` — в журнале `problem/submission.md`
> этой ветки он переномерован в **#77** (отскорен ПОСЛЕ `2df09cd`=#76). Замеры —
> [../problem/submission/77-program-gg-per-fulfill.md](../problem/submission/77-program-gg-per-fulfill.md).
> Итог диагноза подтверждён eval: #79 (`190d466`) откатил AgentPriority (enable=false) →
> **новый флагман 10.179**, fulfill-C +25% / fulfill-A +12.8% восстановлены.
