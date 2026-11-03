# 57. Починить STEP-family предсказатель (+ STEP) → протестировать и засабмитить LEAD_STEP

> **Приоритет: высокий (флаг юзера 2026-07-16).** Цель — чтобы forward-предсказатель
> `predict_states_after_action_cost_multitick` работал КОРРЕКТНО и давал качественные
> результаты во всех STEP-family режимах (STEP / LEAD_STEP), после чего LEAD_STEP
> протестировать по всем картам и заслать в тест-систему (eval).

## Контекст: что уже сделано (сессия 2026-07-15/16)

Реализован **`PlannerMode::LEAD_STEP`** (env `LORR_STEP_LEAD_TICKS=X`, X∈[0,action_cost]) —
интерполяция SYNC_STEP↔STEP по lead-time: async worker стартует за X тиков до boundary,
предсказывает на X вперёд, планирует горизонт boundary. X=0 ≡ SYNC_STEP, X=action_cost ≡ STEP.
Код: [`environment/info.hpp`](../../src/environment/info.hpp) (enum),
[`executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp)
(`step_lead_ticks`, `planner_has_async_step_worker`, дисп./launch-гейт, `launch_async_step_solve_after_guard`).
STEP оставлен byte-identical (все правки гейчены на LEAD_STEP / worker-aware).

**Найден и исправлен ГЛАВНЫЙ баг предсказателя** — delayed-mid-primitive freeze:
предикт при дефолте (`LORR_PREDICT_DELAY_PREFIX=-1`) **инкрементил counter агента, стоящего
в delay** («доезжал» замороженных), хотя реально counter заморожен (Simulator: in-delay → W).
Бьёт LEAD (mid-period launch → весь флот mid-primitive, delayed из них ложно завершают
примитив), почти не бьёт STEP (boundary launch → агенты свободны, counter=0). Фикс —
параметр `freeze_delayed_primitives` (для LEAD_STEP `frozen = in_delay_now` всегда;
`executor_dispatch.cpp`, строка `const bool frozen = ...`).

**Данные fulfill-C-D2H (v2 GG `LORR_GG_WH_FLOWLANE=0`, EPIBTX(3), 10k, real delay, p1×t30):**
| X (lead) | ДО frozen-фикса | ПОСЛЕ | |
|---:|---:|---:|---|
| 0 (=SYNC) | 16237 | 16351 | реф SYNC |
| 1 | 7124 | **14910** | +109% |
| 3 | 4719 | **11798** | +150% |
| 5 | 4456 | **9221** | +107% |
| 7 | 0 | **0** | ⚠ отдельный баг |
| 10 (corrected-STEP) | 11843 | 11738 | |

Подтверждение бага: LEAD5 × `delay_prefix` = −1:4547 / −2:9431 / −3:8964 (заморозка удваивает).
Verify на simple (лёгкий delay): LEAD интерполирует чисто (SYNC>LEAD>STEP) — коллапса нет,
т.е. баг именно delay-magnitude-driven. Сырьё — `bench_results/*` этой сессии, ветка main.

## Что осталось починить (this task)

1. **X=7 = 0 — тотальный gridlock (pErr=0, план весь-W).** Пережил frozen-фикс → ОТДЕЛЬНЫЙ
   баг на конкретном lead. Воспроизвести (fulfill-C-D2H, LEAD X=7), трассировать: воркер
   отдаёт пустой/весь-W горизонт? предсказанное состояние невалидно (overlap)? Проверить и
   соседние X=6,8,9 — где ещё zeros/провалы. Начать с out.json (numPlannerErrors, stepPlanner,
   avg_staged_size) и, если надо, DEBUG-дамп predicted roll на мелком делейном сценарии.
2. **X=5 = 9221 проседает ниже X=10 (11738).** Небольшой остаток немонотонности — доисследовать
   (ещё неточности предсказания на mid-period).
3. **Прочие неточности предсказателя (найдены при разборе, НЕ исправлены):**
   - **mid-primitive completion обходит оракул коллизий** (строки ~3050-3068): форсированное
     завершение двигает агента в `dest`, проверяя только препятствие `map[dest]==0`, но НЕ
     занятость клетки другим агентом (у свободных агентов ход гейтит `chose` оракула) → на
     mid-period возможен overlap двух+ агентов в клетке → воркер решает на невалидной
     конфигурации. Проверить вклад (счётчик overlap в predicted roll) и, если значим, чинить.
   - **free-агент предсказывается по-разному в зависимости от X** (staged потреблён на разное
     число тиков на launch-тике 10−X) — должно сходиться к тому же tick-boundary состоянию,
     но при баге сходимости расходится. Проверить.
4. **Заморозку delayed-primitive распространить на STEP** (сейчас гейчено только на LEAD_STEP
   ради byte-identity #68). Проверить A/B на eval-фрейме (fulfill-A/B/C real delay): помогает /
   нейтрально / вредит; если не вредит — сделать корректное поведение дефолтом и для STEP
   (более физически верный предсказатель = качественнее план во ВСЕХ STEP-family режимах).
   ⚠ threading-конфаунд (сравнивать при одном `p×t`, память [[project_threading_plan_budget_throughput]]).

## Цель-выход

- Предсказатель даёт **монотонную качественную кривую** LEAD_STEP (без нулей/провалов),
  интерполирующую SYNC↔STEP; понять, есть ли X, бьющий SYNC/STEP (на D2H пока SYNC=16351
  лучший, X=1=14910 ближайший — «больше времени» не перекрывает штраф предсказания на
  delay-карте, но это после ЧАСТИЧНОГО фикса — доделать и перемерить).
- **Прогнать LEAD_STEP по ВСЕМ картам** (simple/tunnel/dense/fulfill-A/B/C/iron/orz/bos),
  найти карты, где lead-time выигрывает, подобрать X (возможно per-map — но помнить правило
  «один флагман на все карты», память [[feedback_no_hybrid_planner]] — либо единый X).
- **Заслать в тест-систему (eval)** валидированную конфигурацию; сверить с baselines.

## Якоря по коду

- Предсказатель: [`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp)
  `predict_states_after_action_cost_multitick` (mid-primitive apply, `frozen`, оракул),
  `launch_async_step_solve_after_guard` (predict_depth / budget_ticks / freeze flag),
  `next_command_step_planner` (harvest), диспатч в `Executor::next_command`.
- Delay-модель: `predict_delay_prefix_param` / `predict_delay_left_from_state`
  (`LORR_PREDICT_DELAY_PREFIX`, default −1).
- Enum: [`environment/info.hpp`](../../src/environment/info.hpp) / `.cpp`.

## Связь

- Родня: [56](56_dynamic_task_state_propagation.md) (динамическое состояние задач — свежие
  цели/расписание тоже улучшат предсказание), [51](51_fulfill_c_delay_robustness.md)/[52](52_competitor_score_gap.md)
  (fulfill-C delay-robustness — прямой бенефициар качественного предсказателя),
  [project_step_vs_sync_verdict], [project_fulfillc_signflip_delay_campaign].
