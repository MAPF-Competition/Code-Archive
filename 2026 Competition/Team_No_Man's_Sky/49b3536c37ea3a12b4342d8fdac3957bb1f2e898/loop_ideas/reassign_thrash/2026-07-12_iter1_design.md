# Reassign anti-thrash — итерация 1 (дизайн + реализация)

**Дата:** 2026-07-12. **Задача:** [todo/47](../../solution/readme/todo/47_reassign_task_switch_penalty.md).
**Ветка (план):** `scheduling-<N>`. **Статус:** реализовано, НЕ протестировано (сервер не гоняли).

## Гипотеза (юзер)
На fulfill-A (warehouse, 10k агентов) при reassign=ON агент слишком часто меняет
назначенную цель → «кружит» туда-сюда → потерянный travel. Reassign в целом полезен
(+56.6% на fulfill-A, `readme/scheduler/results.md`), нужно сделать его грамотнее, а не
выключать.

## Что выяснили по коду и истории (ДО реализации)

Механика thrash (по коду, не по комментариям):
- Флагман: `TOPK_HUNGARIAN_GREEDY` в `BACKGROUND`, `enable_reassign=true`, `reassign_cap=3000`,
  `bg_reassign_guard=6`, `stability_bonus=0` ([config.hpp](../../solution/src/utils/config.hpp) kDefaults).
- Задача reassignable, пока владелец не прошёл 1-й waypoint (`idx_next_loc==0`) и стоит
  далеко (Manhattan>2). BACKGROUND-воркер каждый цикл переоптимизирует Hungarian/greedy
  на снапшоте → у далёкого-неоткрытого владельца задачу может забрать другой агент, а ему
  дать другую → цель «дрожит» окно-в-окно.
- На fulfill-A n(free_robots) обычно ≥ threshold(2000) → путь `solve_greedy_heap`
  (nearest-first), не Hungarian.

Ключевой факт из истории (agent-review `readme/scheduler/loop/background_iter_results.md`,
`ideas.md`):
- **`stability_bonus>0` = REFUTED.** Bench6 (dense-8, reassign-ON): stab {0,500,2000,8000}
  → errors 16k→4k, но **throughput монотонно тает** (stab8000 ≈ reassign-off). Причина:
  bonus — это **cost-discount на всю задачу в матрице**, душит выгодный reassign вместе с
  churn. Свипа под fulfill/warehouse не было, но механизм тот же → ждать монотонной потери.
- **Вредный thrash данными НЕ подтверждён** — счётчика смен задачи в коде НЕТ; часть
  `reassignment_rate` (0.3–0.6) — доброкачественный finish→reassign. → **сначала диагностика.**
- Вывод ревью: если делать switch-margin, это **порог на APPLY (last-committed), а не
  cost-discount** (иначе повтор refuted stability_bonus). Калибровать под sw=1 (cost ~10²–10³).

## Идеи (сгенерированы, отфильтрованы по истории)

| # | Идея | Класс | Вердикт |
|---|------|-------|---------|
| A | Абсолютный switch-penalty в `get_dist` воркера | cost-discount | ❌ = refuted stability_bonus (зеркало) |
| B | Relative `stability_bonus_pct` (доля cost) в `get_dist` | cost-discount | ❌ тот же refuted-класс; душит win |
| C | **min-hold temporal apply-lock** (cooldown: не трогать задачу моложе N тиков) | порог на APPLY | ✅ реализовано |
| D | Direction-aware штраф за разворот (orientation) | cost-shape | отложено (риск, меняет первичные назначения) |
| E | **ping-pong guard** (не возвращать на предыдущую задачу) | порог на APPLY | ✅ реализовано |
| F | **switch-margin %** (применять смену, только если HM-выигрыш ≥ N%) | порог на APPLY | ✅ реализовано (юзер: 1-5%) |
| G | **частотный лимит** (≤ K смен за окно W на агента) | порог на APPLY | ✅ реализовано |

**Ключевое различие A/B (❌) vs F (✅):** A/B = cost-discount в матрице ВОРКЕРА (искажает
глобальную оптимизацию, душит выгодный reassign — refuted). F = фильтр на APPLY на
main-thread: воркер считает как считал, а мы точечно отклоняем предложенную смену, если
она даёт < N% выигрыша по HM (расстояние агент→цель). Это ровно юзер-формулировка «если
меняем, но не сильно улучшает — не нужно».

**Выбор:** диагностика (обязательно) + 4 порог-на-APPLY рычага (C/E/F/G), все default-off /
reversible, комбинируются, флагман байт-в-байт. Ни один не cost-discount (не повтор refuted).

## Реализация (default-off, reversible)

### 1. Диагностика thrash (live, main-thread) — zero-risk, всегда считается
`ReassignThrashTracker` в [scheduler_dispatch.cpp](../../solution/src/scheduler/scheduler_dispatch.cpp)
(анонимный namespace, single-writer planner-track). `observe(env)` в начале `schedule_impl`,
гейт по `env->system_timestep`. Сравнивает `env->curr_task_schedule` тик-к-тику:
- `switch_before_open` — сменили НЕначатую (`idx_next_loc==0`) живую задачу = **истинный thrash**;
- `switch_after_gone` — прежняя задача исчезла = легитимный оборот (finish→reassign);
- `agents_ever_thrashed`, `max_switches_before_open`, `committed_switch_total`,
  `switch_before_open_per_tick` (нормировка).

Экспорт агрегатов: `active_reassign_thrash_metrics()` ([scheduler_metrics.hpp](../../solution/src/scheduler/scheduler_metrics.hpp))
→ `out.json["metrics"]["scheduler"]["reassign"]` ([src/motion_metrics.cpp](../../src/motion_metrics.cpp))
→ CSV `scheduler.reassign.*` (whitelist [scripts/benchmark.py](../../scripts/benchmark.py)).
Метрика «как работал шедулер» → под `scheduler` (рядом с `scheduler.dispatch`/`scheduler.series`).
Не меняет расписание → флагман байт-в-байт.

**Per-tick series (кривые для viewer, под -DLORR_STATS).** `active_reassign_thrash_series()`
→ `metrics.scheduler.reassign.series` = SoA-массивы `{tick, switch_before_open, committed_switch,
switch_after_gone, agents_with_task}` (дельты за scheduler-call, ось X = sim-tick). Т.к.
[scripts/viewer.html](../../scripts/viewer.html) `collectMetricSeries` раньше читал `metrics.<comp>.series`
на ОДИН уровень — **доработан** (вынесена `processSeries`, теперь подхватывает и вложенный
`metrics.<comp>.<sub>.series`, напр. `scheduler.reassign.series`, кривые остаются в группе
`scheduler`). Кривые **лягут на `metrics.throughput.series` по общей оси tick**.
`switch_before_open` включена дефолтно (regex `METRIC_DEFAULT_ON`). Смотреть: пики
`switch_before_open` ↔ провалы `throughput.finished` = reassign мешает в эти моменты;
высокий `committed_switch` при высоком `finished` = помогает. Это и есть инструмент калибровки
`min_hold` (крутить, пока пики thrash падают без потери throughput). `metrics_viewer.html`
(рекурсивный) подхватывает без правок.

### 2. Анти-агрессивные рычаги (порог на APPLY, все default-off)
Все в pass-1 BACKGROUND-apply `schedule_impl` (main-thread): ставят `must_keep=true` (пин cur
за владельцем) вместо предложенной воркером смены. Комбинируются, ортогональны guard/cap.

- **min-hold cooldown** — `reassign_min_hold_ticks` (env `…MIN_HOLD_TICKS`, default 0). Агент
  владеет задачей `< N` тиков (возраст из трекера `assignment_age`) → держим. Ловит дальних
  молодых, которых about-to-open guard пропускает.
- **switch-margin %** — `reassign_switch_margin_pct` (env `…SWITCH_MARGIN_PCT`, default 0). Воркер
  предлагает сменить cur→new; считаем `HM(agent→cur_wp)` vs `HM(agent→new_wp)` (min по 4 dirs);
  если new улучшает дистанцию `< N%` → держим cur. Относительный (масштаб-инвариантный), HM
  (реальный путь). Юзер-формулировка «не сильно улучшает — не менять» (1-5%).
- **ping-pong guard** — `reassign_pingpong_guard` (env `…PINGPONG_GUARD`, default false). Воркер
  возвращает агента на задачу, которую он держал НЕПОСРЕДСТВЕННО перед текущей
  (`previous_task` из трекера) → держим cur. Рвёт осцилляцию T1→T2→T1.
- **частотный лимит** — `reassign_max_switches_per_window` / `reassign_switch_window_ticks`
  (env `…MAX_SWITCHES_PER_WINDOW` / `…SWITCH_WINDOW_TICKS`, default 0 / 50). Агент, сменивший
  задачу `≥ K` раз в скользящем окне `W` тиков (`switches_in_window` из трекера), заморожен на
  cur до конца окна. Жёсткая страховка от разгона thrash сверх margin+hold.

Guards F/E/G срабатывают только когда воркер РЕАЛЬНО предлагает смену (`w_out != cur && w_out
!= w_in`) — иначе HM не считается (экономия на fulfill). Все 0/false → байт-в-байт флагман.

## Почему min-hold, а не stability_bonus
`stability_bonus` = постоянный минус к cost задачи → чем сильнее давишь churn, тем сильнее
душишь выгодный reassign (bench6 монотонная потеря). min-hold временной: даёт агенту
доехать первые N тиков, затем reassign снова свободен → выгодные дальние переназначения
сохраняются, убивается только сверх-частое дрожание (осцилляция каждый цикл).

## Риски / что помнить
- min-hold в системных тиках → требует растущего `system_timestep` (на main-thread растёт).
- baseline-тик ставит возраст 0 всем → первые N тиков прогрева все залочены (одноразово, мелко).
- Ожидание: диагностика может показать, что thrash НЕ высокий (reassignment частью
  доброкачественный) → тогда ось закрыть, min-hold не поможет. Это тоже результат (шаг 1).
