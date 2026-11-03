# 56. Динамическое (per-tick) распространение состояния задач в планер и шедулер

> **Приоритет: ВАЖНАЯ (флаг юзера 2026-07-15).** Кросс-подсистемная инфраструктура —
> влияет на КАЖДЫЙ режим (STEP/SYNC_STEP/LEAD_STEP), обе подсистемы (planner + scheduler),
> все warehouse/задачно-плотные карты (в первую очередь fulfill-C delay-robustness, задачи
> [51](51_fulfill_c_delay_robustness.md)/[52](52_competitor_score_gap.md)).

## Проблема

Изменения состояния задач доходят до планера и шедулера **с задержкой ~30 тиков**, а не
динамично:

- **TaskDataCache** (`goal_locations` / `curr_task_schedule` / `task_pool`) обновляется ТОЛЬКО
  в `bridge::plan_paths_impl` ([`planner_dispatch.cpp:1648-1654`](../../src/planner/planner_dispatch.cpp)),
  которую харнесс дёргает раз в `min_planner_communication_time` — в fulfill-C-фрейме это
  `ticks_per_call=30` (334 вызова на 10к тиков). Executor-путь (worker'ов launch, sync-solve)
  берёт цели ИЗ этого кэша → планер планирует под цели ~30-тиковой давности.
- **Scheduler** в BACKGROUND+`continuous=true` получает свежие ПОЗИЦИИ на каждом boundary
  (раз в `action_cost`=10 тиков, `next_command_step_planner` → `async_scheduler_submit_fresh`,
  [`executor_dispatch.cpp:3656`](../../src/executor/executor_dispatch.cpp)), но task-данные
  (расписание/пул) — из того же 30-тикового кэша.

### Что уже есть (частично)

- `scheduler.continuous_releases` (**default-OFF**, [`config.hpp:2044`](../../src/utils/config.hpp)):
  инферит **завершение** задачи — если агент дошёл до *последнего* waypoint
  (`env->curr_states[a].location == task.locations.back()`), ставит `curr_task_schedule[a] = -1`
  → шедулер может переназначить. Реализация — [`executor_dispatch.cpp:3686-3700`](../../src/executor/executor_dispatch.cpp).
  Ограничения: (1) **только boundary** (раз в 10 тиков, не per-tick); (2) только «завершено»,
  НЕ «дошёл до первого waypoint» (hard-commit); (3) кормит только scheduler-снапшот, НЕ планер.

## Чего хотим (идея юзера)

Быстрая **локальная симуляция состояния задач на нашей стороне**, которая по фактическим
позициям агентов детектит события и НЕМЕДЛЕННО (в идеале per-tick, не дожидаясь 30/10 тиков)
пробрасывает их и в **шедулер**, и в **планер**:

1. **Агент дошёл до первого waypoint задачи → hard-commit.** Задача жёстко закреплена за
   агентом; шедулер НЕ пытается её отобрать/переназначить и НЕ выдаёт агенту другую задачу
   (снижает reassign-thrash, родня задаче [47](47_reassign_task_switch_penalty.md)).
2. **Агент завершил задачу (последний waypoint) → свободен.** Шедулер сразу может выдать новую
   задачу, не теряя тики до следующего plan-call. (Расширение `continuous_releases` до per-tick
   + подача в планер.)
3. **Планер получает то же динамично** — свежие цели/расписание без 30-тикового лага кэша
   (обновлять TaskDataCache или отдельный fresh-канал каждый тик, когерентно со снапшотом
   шедулеру).

## Почему важно

- **Меньше stale-планирования:** планер на fulfill-* строит горизонт под цели, которые уже
  устарели (агент мог дойти/завершить за прошедшие тики). Особенно бьёт по LEAD_STEP/STEP,
  где предсказание и так на грани.
- **Меньше thrash шедулера:** без hard-commit BACKGROUND-reassign «дёргает» цель до первого
  waypoint (диагноз юзера в задаче [47](47_reassign_task_switch_penalty.md)).
- **Быстрее оборот на delay-картах:** fulfill-C delay-bound (задача 51) — быстрый релиз
  завершивших + мгновенная выдача новым = прямой апсайд на throughput errands.

## Шаги (черновик)

1. **Локальный per-tick task-state трекер** (executor-side, дёшево O(N)): по `env->system_states`
   отслеживать для каждого агента прогресс по `task.locations` — индекс достигнутого waypoint,
   флаг «дошёл до first» (hard-commit), флаг «дошёл до last» (done). Источник истины позиций —
   `system_states` (реальные), сверять с `task_pool[task_id].locations`.
2. **Проброс в шедулер:** расширить continuous-снапшот — (а) `continuous_releases` до per-tick
   и до first-waypoint hard-commit (не только last); (б) передавать set закреплённых
   (hard-committed) агентов, чтобы reassign/steal их пропускал. Гейт под флагом (default-off,
   reversible).
3. **Проброс в планер:** обновлять TaskDataCache (или отдельный fresh-goal канал) каждый тик из
   трекера, чтобы worker'ов launch / sync-solve брал свежие цели. Когерентно с шедулер-снапшотом
   (один источник, без гонки — учесть, что worker читает snapshot by-value на launch).
4. **Валидация:** lifelong fulfill-A/B/C (+ dense-регрессия), сверка с baseline; метрики thrash
   (`scheduler.reassign.*`, задача 47) + throughput. Threading-конфаунд — сравнивать при одном
   `p×t` (память [[project_threading_plan_budget_throughput]]).

## Якоря по коду

- Кэш: [`planner_dispatch.cpp:1640`](../../src/planner/planner_dispatch.cpp) (`plan_paths_impl`,
  populate 1648-1654), читатели — [`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp)
  `next_command_micro_planner` / `launch_async_step_solve_after_guard` (swap-in cache).
- Continuous-снапшот + releases: [`executor_dispatch.cpp:3656-3702`](../../src/executor/executor_dispatch.cpp),
  флаги `scheduler.continuous` / `continuous_releases` ([`config.hpp:2036,2044`](../../src/utils/config.hpp)).
- Scheduler reassign: [`scheduler_dispatch.cpp`](../../src/scheduler/scheduler_dispatch.cpp).

## Связь

- Родня: [47](47_reassign_task_switch_penalty.md) (анти-thrash reassign), [51](51_fulfill_c_delay_robustness.md)
  (fulfill-C delay-bound — прямой бенефициар), [52](52_competitor_score_gap.md) (fulfill-C gap).
- Всплыло при ресёрче LEAD_STEP planner mode (2026-07-15): 30-тиковый лаг кэша найден при
  разборе, почему mid-period launch мог бы страдать; юзер уточнил — это общее узкое место,
  чинить для planner+scheduler.
