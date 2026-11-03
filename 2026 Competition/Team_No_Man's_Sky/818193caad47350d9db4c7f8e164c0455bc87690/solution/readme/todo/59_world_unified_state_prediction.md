# 59. World — единая per-tick модель мира (substrate для scheduler-FPS + предсказателя + LEAD_STEP)

> **Флаг юзера 2026-07-16.** Umbrella над [56](56_dynamic_task_state_propagation.md) (динамическое
> состояние задач → scheduler) и [57](57_fix_step_predictor_lead_step.md) (предсказатель + LEAD_STEP).
> Идея: одна bridge-side структура `World` — единый источник истины (агенты + задачи + позиции +
> delay + пул), обновляется КАЖДЫЙ тик в executor'е, детектит события, кормит и scheduler
> (чаще/свежее), и предсказатель (predict-one-tick-forward), и LEAD_STEP.

## Жёсткие ограничения (дизайн строится ВОКРУГ них — проверено по коду)

1. **Немодифицируемы** (eval перезапишет, `Evaluation_Environment.md:9-40`): `inc/SharedEnv.h`,
   `inc/Tasks.h`, `inc/States.h`, `src/Simulator.cpp`, `src/CompetitionSystem.cpp`,
   `src/TaskManager.cpp`, `src/Executor.cpp`, `default_planner/*`. ⇒ **World НЕ добавляет поля в
   `SharedEnvironment`/`Task`** — это отдельный bridge-singleton (как `TaskDataCache`,
   `shared_env_bridge_internal.hpp:49-55`), обновляемый в executor-dispatch TU, читаемый
   scheduler/planner bridge TU (все они модифицируемы).
2. **`system_states` = РЕАЛЬНЫЕ позиции, `curr_states` = ПРЕДСКАЗАННЫЕ** (`Simulator.cpp:378-382`).
   Единственный источник истины позиций для World — **`system_states`** (continuous-путь уже
   делает `curr_states←system_states` перед использованием).
3. **🧱 ПОТОЛОК: назначения задач коммитятся ТОЛЬКО раз в `min_planner_communication_time`
   (=30 тиков на fulfill-C, харнесс-фикс из сценария, `env->min_planner_communication_time` —
   поле немодифицируемого env).** `task_manager.set_task_assignment` (`CompetitionSystem.cpp:237`)
   — единственный commit назначений, внутри немодифицируемого файла. **Наш continuous scheduler
   может СЧИТАТЬ per-tick, но ОФИЦИАЛЬНО закоммитить назначение — только на 30-тиковом гейте.**
   Движение, наоборот, коммитится per-boundary (action_cost=10) через side-channel
   `g_simulator_staged_ptr`.

### Что из этого следует для «FPS scheduler» (пункт 1 юзера — честно)

Официальный оборот назначений **нельзя** ускорить ниже 30 тиков. НО выигрыш реален и берётся
иначе: continuous scheduler решает A→T2 на тике 5 → World это фиксирует → **наш planner
пре-позиционирует A к T2 с ближайшего boundary (тик 10), читая World, а НЕ 30-тиковое официальное
назначение** → к тику-30-commit агент уже в пути → мгновенное завершение после commit. Т.е. 30-тик
задерживает КРЕДИТ, но не ДВИЖЕНИЕ; пре-позиционирование возвращает потерянное travel-time. Плюс:
(а) каждый 30-тик-commit решается на СВЕЖЕМ task-state (не 30-тик-стейл), (б) hard-commit душит
thrash. ⚠ Пре-позиционирование БЕЗ hard-commit = усиленный thrash (scheduler «передумал» →
A мечется) → hard-commit обязателен.

## World — модель данных (bridge-singleton, per-agent + per-task)

Per-agent: `pos` (из `system_states`), `task_id`, `waypoint_idx` (пройденный waypoint),
`hard_committed` (прошёл 1-й waypoint), `in_delay` + `delay_age` + бракет `[minDelay,maxDelay]`,
`counter`/`orientation`. Per-task (`task_pool`): `locations`, `idx_next_loc`, состояние
{unassigned / assigned / picked-up(hard) / done}. Assignment agent↔task. Обновляется каждый тик,
O(N).

**Переиспользовать существующее (НЕ с нуля):** `idx_next_loc`/`is_finished()` семантика
(`Tasks.h:12,30`); `is_taken ⇔ idx_next_loc>0` + reassign-защита «пока не прошёл 1-й waypoint»
уже есть в `scheduler_dispatch.cpp:67-136`; сбор waypoint'ов + (agent→task)→curr_states в
`shared_env_bridge.cpp:960-1034`; `TaskDataCache` как образец singleton'а.

## Per-tick обновление + детект событий (задача 56, ядро)

В continuous-блоке executor'а (`executor_dispatch.cpp:3691-3738`, крутится КАЖДЫЙ тик при
`worker_idle`): по `system_states` для каждого агента:
- **дошёл до 1-го waypoint → hard-commit** (сейчас НЕ детектится нигде — `continuous_releases`
  только last-waypoint; ground-truth `idx_next_loc`-инкремент в немодифицируемом
  `TaskManager.cpp:137`). Проброс: set закреплённых → scheduler reassign/steal их пропускает.
- **дошёл до last waypoint → release** (расширить `continuous_releases`,
  `executor_dispatch.cpp:3716-3731`, с last-only на события + per-tick + в планер, не только снапшот).
- **delay-бракет** из `State.delay.{minDelay,maxDelay}` + `step_delay_age` (реальные данные).

## Consumer A — scheduler (пункт 1): свежий task-канал вместо 30-тик-кэша

Сейчас scheduler-снапшот = полный `SharedEnvironment` by-value (`scheduler_dispatch.cpp:880`) со
СВЕЖИМИ позициями, но **30-тик-стейл task-данными** (goals/schedule/pool из `TaskDataCache`,
`plan_paths_impl` populate `planner_dispatch.cpp:1640-1655`, читается `executor_dispatch.cpp:3700-3712`).
Worker уже skip-guard'ит по `system_timestep==last_processed_tick_` (`scheduler_dispatch.cpp:826`)
— «re-run только если тик сменился» ЕСТЬ. **Фикс: заменить 30-тик-кэш-чтение на World-канал**
(свежие goals/schedule/pool + hard-commit set + releases) → scheduler решает на свежем состоянии
каждый тик; commit — на 30-тик-гейте (потолок), но вход свежий + planner пре-позиционирует.
Всё под флагом (`continuous` уже default-on; новый World-канал — отдельный флаг default-off).

## Consumer B — предсказатель `World::predict_one_tick_forward` (пункт 2)

Функция `predict_advance_one_tick` (`executor_dispatch.cpp:2945-3097`) — **уже** нужный per-tick
шаг (multitick = N-кратный цикл над ней, `:3138`); legacy single-shot
`predict_states_after_action_cost` (`:2731-2836`) — расходящийся путь, который унификация
поглотит. World-предсказатель = чистый per-tick степпер, знающий:
- **delay честно бракетом:** `in_delay` + `[1 .. maxDelay−age]` (реальные данные из `State.delay`);
  **точный остаток и распределение (pDelay/duration) в рантайме НЕИЗВЕСТНЫ** (живут Simulator-side
  `DelayGenerator`, либо в scenario-JSON на диске) → оценщик `-3` домысливает uniform (может не
  совпасть). frozen: `frozen = in_delay_now` (`:3029`, unconditional после `8d074a72`) — верно.
- **закрыть 2 дыры корректности:** (1) **mid-primitive completion в обход оракула коллизий**
  (`:3035-3042` — форс-FW проверяет только `map[dest]==0`, НЕ занятость клетки → overlap 2+
  агентов → воркер решает на невалидной конфиге) → прогнать форс-завершение через occupancy-оракул;
  (2) **staged-divergence free-агента по X** (`:3077-3084`) — должно сходиться к tick-boundary.
- **X=7=0 gridlock** — отдельный НЕлокализованный баг (pErr=0, весь-W); трассировать
  launch-predict (`:3346-3370`) → harvest (`:3869+`), проверить X=6,8,9.

Корректный per-tick предсказатель = качественнее план во ВСЕХ STEP-family (STEP + LEAD_STEP).

## Consumer C — LEAD_STEP (пункт 3): доделать на World + тест

LEAD_STEP готов (`step_lead_ticks` `:459`, `planner_has_async_step_worker` `:476`,
`launch_async_step_solve_after_guard` `:3275`, dispatch `:4740`, launch-gate `:4951`). После
World-предсказателя: **прогнать по всем картам** (simple/tunnel/dense/**fulfill-A/orz/bos/iron**),
подобрать X (единый — правило «один флагман», [[feedback_no_hybrid_planner]]; per-map только если
вынудят данные), найти карты где lead выигрывает, засабмитить. Данные D2H после frozen-фикса:
X=1 14910 / X=3 11798 / X=5 9221 (SYNC=16351 пока лучший — «больше времени» не перекрывает штраф
предсказания на delay; доделать предсказатель → перемерить).

## Фазы (инкрементально, под флагом, reversible)

1. **World-struct + per-tick tracker** (observe-only, 0 изменений поведения) — валидация: события
   (pickup/done/delay) совпадают с ground-truth `TaskManager`? метрики в out.json.
2. **hard-commit → scheduler** (пропуск reassign/steal закреплённых) — синергия анти-thrash
   [47](47_reassign_task_switch_penalty.md); A/B на fulfill.
3. **Свежий task-канал → scheduler + planner** (замена 30-тик-кэша) + пре-позиционирование.
4. **Унификация предсказателя + фикс 2 дыр + X=7.**
5. **LEAD_STEP: тюнинг X по всем картам + сабмит.**

## Тест-план (threading по размеру карты, real delay, 10k)

dense (p16×t1) → fulfill-A (p2×t16) → orz (p1×t30) → bos → iron (p1×t30). fulfill-C — целевой
delay-прокси (10k как GG-тест). Каждая фаза: сверка с baseline + `readme/executor/results.md` +
метрики thrash (`scheduler.reassign.*`, задача 47) + throughput. Threading-конфаунд — один `p×t`
([[project_threading_plan_budget_throughput]]).

## Открытые вопросы / риски

- **Потолок 30-тик commit** — движим ли хоть частично? (наш planner-путь пре-позиционирует, но
  официальный кредит — харнесс). Проверить: даёт ли пре-позиционирование измеримый throughput на
  fulfill-C, или thrash съедает.
- **Точный delay неизвестен** — бракет-оценка может не совпасть с реальным duration-моделью;
  честно оценивать, не «знать».
- **Когерентность/гонки:** worker читает snapshot by-value на launch; World-обновление и чтение —
  без гонок (один источник, executor-thread пишет, snapshot копирует).
- **Координация:** задачи 56/57 уже в работе (LEAD_STEP-агент, коммит `8371ea1a`) — World это
  substrate ПОД них, не переписывание; согласовать точки вставки (continuous-блок 3691-3738,
  predict_advance_one_tick 2945-3097).

Родня: [56](56_dynamic_task_state_propagation.md), [57](57_fix_step_predictor_lead_step.md),
[47](47_reassign_task_switch_penalty.md), [51](51_fulfill_c_delay_robustness.md),
[52](52_competitor_score_gap.md).
