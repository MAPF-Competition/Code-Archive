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

1. ~~**X=7 = 0 — тотальный gridlock (pErr=0, план весь-W).**~~ **✅ ИСПРАВЛЕНО 2026-07-18/19
   (planning-53, коммит `88b7175c`).** Настоящий корень — НЕ overlap: при LEAD mid-period
   (0<X<period) async worker периодически промахивается мимо consume-дедлайна на dense
   warehouse (miss/stuck); без fallback пустой staged → весь флот W → congestion →
   self-reinforcing spiral → **метастабильный** gridlock. Проявлялся как lottery: fulfill-A
   lead=2 (action_cost=5) давал **0 без `LORR_STEP_TRACE` и ~15k с ним** (trace I/O per
   boundary сдвигал гонку worker↔main → 4/4 корреляция). Диагностика: 10k trace → got_async
   публикует весь прогон (finished 15037); 10k без trace → `calls=1`, `used_async=0`,
   `agents_empty_staged=10000` (worker никогда не публикует). Фикс — sync-solve на ACTUAL при
   worker-miss (`LORR_STEP_LEAD_SYNC_FALLBACK`, default ON, только mid-period;
   `next_command_step_planner`, else-ветка после cold-start). Валидация fulfill-A 10k p1xt30
   EPIBTX: baseline lead=2 = 0 (2/2) → fix 14605/15172/15460 (3/3, all>0). STEP/SYNC
   byte-identical. Отброшенные гипотезы: mid-primitive overlap + cell-финализатор (не помог,
   оба 10k=0 с ним и без); budget_ms под-провижн (solve 138ms<budget, не он).
   **UPDATE 2026-07-17 (после рефакторинга предиктора):** на dense-50 (EPIBTX) LEAD-кривая
   здорова — X=1:85609 → X=3:92680 → **X=5:98176 (бьёт STEP 96821)** → X=7:96852, нулей нет;
   validate_failures=0. (Замечание: dense-50 не воспроизводил баг т.к. лёгкие карты — worker
   не промахивается; баг именно на плотном warehouse с тяжёлым solve.)
2. **X=5 = 9221 проседает ниже X=10 (11738).** Небольшой остаток немонотонности — доисследовать
   (ещё неточности предсказания на mid-period).
3. **Прочие неточности предсказателя — ИСПРАВЛЕНЫ 2026-07-17 (аудит + рефакторинг
   `World::predict`). ⚠ Дефолтный предикт БОЛЬШЕ НЕ байт-в-байт #68 — нужен полный
   бенч до сабмита. Откат к легаси-поведению: `LORR_PREDICT_GUARD=0
   LORR_PREDICT_STALE_FLUSH=0 LORR_WORLD_VALIDATE=0` (пауза отвергнутого
   mid-primitive continuation env'ом НЕ откатывается — безусловный correctness-фикс).**
   - ✅ **`predict_one_tick()` → `World::predict(ticks = 1)`** — единый вход предиктора
     (без аргумента — один тик); multitick-обёртка зовёт `world.predict(action_cost)`.
   - ✅ **mid-primitive completion обходил оракул коллизий** — теперь вердикт оракула
     уважается БЕЗУСЛОВНО: отвергнутый continuation ПАУЗИТ примитив (реплика
     `result_state` при decided W) вместо безусловного завершения в занятую клетку.
     Предсказанный мир валиден by construction; cell-level финализатор
     `LORR_PREDICT_COLLISION_FINALIZE` удалён за ненадобностью. Главный
     кандидат-корень LEAD X=7 = 0 (overlap → невалидный мир → весь-W план).
   - ✅ **`World::validate()`** (config `world.validate`, default ON, env
     `LORR_WORLD_VALIDATE`) — зовётся на КАЖДОМ изменении World: вход предикта,
     каждый предсказанный тик, full-state капчер реального тика (observe_tick —
     свежие агенты + новые/обновлённые задачи). Физика: клетки/ориентации/counter
     в диапазонах, нет двух агентов в клетке, нет box-пересечений (целочисленная
     реплика sanity_check ActionModel: паровозик валиден при counter въезжающего ≤
     counter освобождающего), нет head-conflict пар (два mid-FW в одну цель /
     взаимный swap). Задачи: строгая сортировка пула по task_id, waypoint'ы в
     карте, crossed_idx∈[0,size] согласован с hard_committed/done, симметрия
     связки агент↔задача с обеих сторон. Нарушение → capped WARN-лог + false +
     счётчик `metrics.world.validate_failures` (observe-сторона).
   - ✅ **head_conflict_guard-реплика в предикте default ON** (config
     `world.predict_guard`, env `LORR_PREDICT_GUARD`; был default OFF) — реальный
     executor гоняет guard каждый тик, предикт стопает head-on так же.
   - ✅ **stale-flush-реплика default ON** (config `world.predict_stale_flush`, env
     `LORR_PREDICT_STALE_FLUSH`): отвергнутый non-W front → W → съедается, агент идёт
     дальше по плану (раньше предикт ретраил отвергнутое действие до конца горизонта).
   - ✅ **Три delay-стратегии из config** — `world.predict_delay` = `PESSIMISTIC`
     (default; delayed стоит дольше горизонта) / `OPTIMISTIC` (сразу едет) / `SMART`
     (условное E[remaining|age] по бракету), env `LORR_PREDICT_DELAY_MODEL`; легаси
     `LORR_PREDICT_DELAY_PREFIX` маппится (-1→PESSIMISTIC, -2/-3→SMART, ≥0→OPTIMISTIC).
   - ✅ **frozen-агент подавался оракулу как continuation-движение** — теперь при
     заморозке requested=W (wait-box); соседи не получают одобрение в занятое им
     пространство. Заморозка = LEAD mid-period ИЛИ delay-модель ≠ PESSIMISTIC.
   - ✅ **LEAD X=action_cost НЕ был байт-в-байт STEP**: freeze передавался при любом
     lead>0. Теперь `freeze_delayed_primitives = 0 < lead < period` — X=period ≡ STEP
     строго (launch/depth/budget и раньше совпадали).
   - ✅ **OPTIMISTIC не гасил `inDelay`** → стейл-флаг утекал в roll
     (`fill_robots_from_roll` W-префиксил «разбуженного»), `delay_age` рос вечно.
     Теперь нулевой префикс гасит inDelay в ленивой инициализации.
   - ✅ **SMART-математика**: точные границы условного E[remaining|age]
     (age≤lo → (lo+hi)/2−age; age==hi → 0, конец детерминирован; age>hi → 1),
     убран клэмп max(1,…), завышавший остаток на границах.
   - **free-агент предсказывается по-разному в зависимости от X** — по аудиту НЕ баг:
     первый предсказанный тик = launch-тик, каждая глубина самосогласованна (roll на X
     тиков даёт ровно state boundary-тика при том же staged-снимке); расхождения между
     X — разные информационные множества, а не ошибка сходимости.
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
