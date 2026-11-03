# SharedEnvironment — что доступно планировщику

`SharedEnvironment` (он же `env` в коде) — единая структура, через которую
наш planner / scheduler / executor получают всё что знает симулятор. Описана
в [`inc/SharedEnv.h`](../../../inc/SharedEnv.h).

Адаптированный перевод соответствующей секции
[`Prepare_Your_Submission.md`](../../../Prepare_Your_Submission.md), с
аннотациями про то, как мы это используем.

---

## 1. Статика среды

| Поле                 | Тип               | Что              |
|----------------------|-------------------|------------------|
| `num_of_agents`      | `int`             | Количество роботов (фиксированно на всю задачу). |
| `rows`, `cols`       | `int`             | Размеры карты. Линеаризация: `loc = row*cols + col`. |
| `map_name`           | `std::string`     | Имя карты (мы используем для определения `MapType` в `solution/src/environment/info.cpp`). |
| `map`                | `std::vector<int>`| Размер `rows*cols`, `1` = obstacle, `0` = free. |
| `file_storage_path`  | `std::string`     | Куда смотреть large file storage (см. оригинал — `Working_with_Preprocessed_Data`). У нас не используется. |

---

## 2. Тайминг

| Поле                                | Тип       | Что                                                        |
|-------------------------------------|-----------|------------------------------------------------------------|
| `plan_start_time`                   | `time_point` | Когда система вызвала `Entry::compute()`. Используй для проверки `time_limit`. |
| `min_planner_communication_time`    | `int` (ms) | = CLI `-t` / `planCommTimeLimit`. Минимум между планингами. |
| `action_time`                       | `int` (ms) | = CLI `-a` / `actionMoveTimeLimit`. Длина одного тика. **На сервере фиксировано 100ms.** |
| `max_counter`                       | `int`     | = JSON `agentCounter`. Сколько тиков занимает `FW/CR/CCR`. |
| `system_timestep`                   | `int`     | Текущий execution tick (растёт даже во время `compute()`). |
| `curr_timestep`                     | `int`     | Стартовый timestep для **predicted_states**, всегда 0 (т.е. predicted считается «от текущего момента»). |

Из этих чисел можно вычислить остальные параметры теста (см.
[`test_system.md`](test_system.md) — формулы `Ticks per call`,
`Actions per call`, `Total plan calls`).

---

## 3. Модель задержек

| Поле                          | Тип             | Что                                          |
|-------------------------------|-----------------|----------------------------------------------|
| `delay_event_distribution`    | `std::string`   | `bernoulli` или `poisson` (только название). |
| `delay_time_distribution`     | `std::string`   | `uniform` или `gaussian` (только название).  |

⚠️ **Только названия.** Числовые параметры (`pDelay`, `minDelay`, `maxDelay`,
`gaussMeanRatio`, `gaussStdRatio`, `seed`) **не экспонируются**. Узнать
вероятность задержки агентов нельзя — приходится либо игнорировать, либо
оценивать эмпирически из истории.

Полная JSON-структура `delayConfig` описана в
[`io_format.md`](io_format.md).

---

## 4. Состояния роботов: два разных «view»

Это **главная путаница**, на которой ловятся новички. Есть два разных
вектора состояний, и они **не одинаковые**.

### 4.1 `system_states`

«Реальное физическое состояние» в **fast loop**. Меняется тик-в-тик
симулятором. Это то, что есть «прямо сейчас». В частности — содержит
актуальный `Counter.count` (сколько тиков прошло с начала текущего primitive).

### 4.2 `curr_states`

«Снимок для планинга», отдаётся в **slow loop** в качестве стартовых
позиций для `MAPFPlanner::plan()`. По умолчанию это **predicted_states**,
которые executor вернул из `process_new_plan()` в прошлый раз.

То есть planner планирует **не от physical-now**, а от того места, где
executor предсказал быть агентов после исполнения `staged_actions`.

**Практическое следствие.** Если executor возвращает predicted_states ≠
system_states (например, обнуляет staged для какого-то агента → predicted =
system), то planner на следующем round'е увидит этого агента «застрявшим» в
своей текущей позиции и сможет перепланировать. Это **soft hint** для
плановщика — единственный legal способ сказать ему «у этого агента не
получится двигаться».

См. идею C4 в [`../executor/improve.md`](../executor/improve.md).

---

## 5. Задачи и расписание

| Поле                  | Тип                              | Что                                          |
|-----------------------|----------------------------------|----------------------------------------------|
| `curr_task_schedule`  | `std::vector<int>`               | `agent_id → task_id` (`-1` если нет задачи). Текущее расписание, которое выполняется. |
| `task_pool`           | `std::unordered_map<int, Task>`  | Задачи, которые **раскрыты, но не закончены**. Сюда добавляются `numTasksReveal × teamSize` штук, всегда поддерживается этот пул. |
| `new_tasks`           | `std::vector<int>`               | Какие task_id раскрылись на этом round'е (`task_pool` уже включает их). |
| `new_freeagents`      | `std::vector<int>`               | Какие агенты только что закончили задачу (на этом round'е, для scheduler'а). |
| `goal_locations`      | `std::vector<...>`               | Per-agent next goal (вычисляется `Entry::update_goal_locations()` из текущего расписания). Это то, на что планировщик ориентируется. |

Структура самой задачи `Task` — в [`inc/Tasks.h`](../../../inc/Tasks.h).
Ключевые поля:

- `task_id` — глобальный.
- `agent_assigned` — `-1` если свободна.
- `idx_next_loc` — индекс следующей errand-локации. Если `> 0` — задача
  **открыта** и переназначению не подлежит.
- `locations` — последовательность errand-локаций, которые надо посетить по
  порядку.

---

## 6. План и staged actions

| Поле               | Тип                                       | Что                            |
|--------------------|-------------------------------------------|--------------------------------|
| `staged_actions`   | `std::vector<std::vector<Action>>`        | Текущая очередь действий per-agent. Read-only из планировщика. |

Это «то что executor приготовил выполнять до следующего планинга». При
старте round'а планировщик видит ровно эту очередь, чтобы понять, чем
агенты заняты.

---

## 7. Главные ловушки

1. **`system_timestep` растёт во время `compute()`.** Не считай что время
   заморожено. Если планируешь дольше `min_planner_communication_time` —
   следующий планинг отложится.

2. **`curr_states` ≠ `system_states`.** Planner работает от
   `curr_states` = predicted (через executor). Если executor вернёт
   неточный predicted — planner увидит несогласованную картину.

3. **`max_counter` (= `agentCounter`) разный на разных картах.** На
   `iron`/`bos` — 3, на `fulfill-A`/`maze-B`/`rand-A` — 5, на
   `fulfill-C`/`maze-A`/`room-B` — 10. Ваши формулы window_size и
   horizon должны это учитывать (см. [`test_system.md`](test_system.md)).

4. **`agentSize`.** Default 1.0 (square 1×1). Если организаторы поставят
   меньше — изменится swept-collision behaviour. Не зависьте от
   жёсткой grid-логики «cell == agent».

5. **`agentCounter == 1` (simple-domain)** — особый случай: каждый
   primitive занимает 1 тик, и per-action и per-tick reservations
   совпадают. EPIBTX_TICK становится эквивалентен EPIBTX. См.
   [`ticks_and_collisions.md`](ticks_and_collisions.md) §8.1.

---

## 8. Где смотреть в коде

- [`inc/SharedEnv.h`](../../../inc/SharedEnv.h) — определение структуры.
- [`inc/Tasks.h`](../../../inc/Tasks.h) — структура `Task`.
- [`inc/States.h`](../../../inc/States.h) — структура `State` (что внутри
  `system_states[i]`).
- [`solution/src/environment/info.{cpp,hpp}`](../../src/environment/info.cpp) —
  как мы дешифрируем `map_name` в свой `MapType`.
- [`solution/src/bridge/shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp) —
  основной мост, который читает `env` и кормит наши планировщики.
