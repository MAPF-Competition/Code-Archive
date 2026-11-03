# S-track: закрыть gap −1.813 (resubmit + SJF-вес + small-блок)

**Приоритет P0 — противник убегает** (07-03: 102068 задач / 6.322 vs наши 70138 / 4.509;
за день +5847 их задач). Полный ресёрч механики трека по коду —
[`scheduler/strack_research_2026-07-03.md`](../scheduler/strack_research_2026-07-03.md)
(что перезатирает eval, тайминг «мс шедулера = минус FW планера», правила TaskManager,
что легально, параметры инстансов).

⚠ Контекст: пакет scheduling-15 **уже верифицирован и отвергнут** (scheduling-16,
merged 02-07: профиль — негатив, kDefaults BG+reassign доминирует; congestion — шум;
throttle/min-dirs — не-рычаги; лог
[`campaign_2026-07/22_strack_log.md`](../../../loop_ideas/campaign_2026-07/22_strack_log.md)).
Задача [22](22_strack_package_testing.md) закрыта негативом.

## Декомпозиция gap (07-03)

orz **33%** (−0.590, ×3.5 нас), small-блок maze+room **31%** (−0.570 — всего **+375
задач** до паритета, дешевейшие очки), fulfill-блок **30%** (−0.546), iron 4%, bos 2%,
rand-A паритет.

## Шаг 1 — resubmit-кандидат (самый дешёвый кусок gap)

Eval-сабмит #14 — код старой эпохи sync+reassign-off; **текущий main (kDefaults
BG+reassign + фиксы stability_bonus/delta-apply/guard=6) локально доминирует профиль
#14 на каждой карте 2×2** (fulfill-C ×12!). План: локальная сверка main по всем 11
картам в S-track фрейме (`--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY
--executors DEFAULT --guidances DISABLE` + пин `LORR_PLANNER_MODE=DEFAULT`) vs
#14-якоря (fulfill-A 3761 / orz 2110 local) → S-track сабмит. Ожидание ≈
best-of(#14,#35) ≈ +0.6-0.8 score (вернуть orz +13%, rand +4.7%, room +5-6%, bos
+3.7% от #35 без fulfill-регресса).

## Шаг 2 — SJF-вес (новый код, S)

**Гипотеза №1 (нет в прошлых 17 идеях): occupancy-blindness.** Длины задач разбросаны
×6 (orz p10=138/медиана 437/p90 816; fulfill 100/301/584 Manhattan), а `get_dist`
([topk:91-115](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp))
минимизирует сумму дистанций, игнорируя оккупацию агента задачей. Surplus пула 0.5N
(везде кроме iron: reveal=1.0). Объясняет профиль противника: orz ×3.4 стока (макс.
разброс), iron — слабейший их прирост (surplus 0), rand-A паритет (короткие однородные).

Реализация: `dist = d2p·source_weight + task_metric·task_metric_weight`
(`LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT`, config+дамп, default 1 = байт-в-байт).
**РЕАЛИЗОВАНО 2026-07-03** (ветка `scheduling-17`, вместе с disabling-agents —
[задача 35](35_disabling_agents.md)); не тестировано.
Свип tmw {1,2,4,8} × sw {1,5} на orz + fulfill-C + room-A; iron-контроль (ждём flat);
база — BG+reassign (kDefaults). Следить за free_tasks (старение длинных задач в пуле;
при необходимости aging-член λ·(tick−t_revealed)).

## Шаг 3 — small-блок (+375 задач = +0.57 score)

refine_iters/refine_k свип + tmw на maze-A/B + room-A/B (`--parallel 64 --threads 1`).
У нас Hungarian там оптимален по matching → добирать выбором задач (SJF) и порядком.

## Шаг 4 — big bets только по результатам зондов

Self-heat DHM / zone-Hungarian / region-cap / «движенческий» throttle (глушить движение
через -1→dummy-goal, НЕ бюджет назначений — та механика опровергнута)
([strack_improvement_ideas.md §3](../scheduler/strack_improvement_ideas.md)) — только
если шаги 1-3 покажут, что orz вообще двигается шедулером.

## Инварианты

- Фрейм: см. шаг 1; пин `LORR_PLANNER_MODE=DEFAULT` ОБЯЗАТЕЛЕН (dev-SIGSEGV без него).
- Смена цели агента сбрасывает его PIBT-приоритет и жжёт flow-бюджет планера →
  reassign редкий и с margin (guard=6 уже в kDefaults).
- «Фиктивные задачи» невозможны (пул системный); легальны: -1 (агент едет к tick-0
  старту), withhold, переназначение до pickup.
- Per-map scheduler-профиль МЁРТВ (scheduling-16) — единый конфиг на все карты.
