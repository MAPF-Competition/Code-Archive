# Архитектура и API: Scheduler / Planner / Executor

Адаптированный и дополненный перевод
[`Prepare_Your_Submission.md`](../../../Prepare_Your_Submission.md) под нашу
терминологию. Если хочешь оригинал — он там, на английском.

Связанные документы:

- [`shared_environment.md`](shared_environment.md) — что лежит в `env`.
- [`io_format.md`](io_format.md) — CLI-флаги, формат входного / выходного JSON.
- [`ticks_and_collisions.md`](ticks_and_collisions.md) — низкоуровневая
  семантика тика, primitive (F/R/C/W), Counter, физические коллизии.
- [`timing_and_tracks.md`](timing_and_tracks.md) — таймбюджеты и 3 трека
  (Scheduling / Execution / Combined).

---

## 1. Главная идея: две петли (two-rate loop)

Симулятор крутит **две независимые петли**:

| Петля                   | Частота                            | Что вызывается                                               |
|-------------------------|------------------------------------|--------------------------------------------------------------|
| **Slow** (planning)     | каждые `planCommTimeLimit` ms      | `Entry::compute()` → `TaskScheduler::plan()` → `MAPFPlanner::plan()` → `Executor::process_new_plan()` |
| **Fast** (execution)    | каждый тик (≈100ms = `actionMoveTimeLimit`) | `Executor::next_command()` → симулятор шагает |

Ключевое:

- **Slow** вызывается **раз в N тиков**, где N = `⌈planCommTimeLimit / actionMoveTimeLimit⌉`.
  Например при `-t 250 -a 100` — каждые 3 тика.
- **Fast** работает **постоянно**. Пока planner думает, executor продолжает
  выполнять последние принятые `staged_actions`.
- Если `Entry::compute()` опоздал — следующий планинг просто отложится на
  один цикл, симуляция не замораживается.

Из этого следует, что **`env->system_timestep` может расти прямо во время
`Entry::compute()`** — нельзя считать, что время «остановилось» пока ты
планируешь.

См. диаграммы в `image/system_overview.png` и `image/sequence_diagram.png`.

---

## 2. Что мы реально контролируем

Три класса с фиксированными API. Имена методов / сигнатуры менять нельзя
(сервер их подменит на свои unmodifiable-версии).

### 2.1 `TaskScheduler` ([`inc/TaskScheduler.h`](../../../inc/TaskScheduler.h))

```cpp
void initialize(int preprocess_time_limit);
void plan(int time_limit, std::vector<int>& proposed_schedule);
```

Назначение робота на задачу. На выходе вектор:
`proposed_schedule[i] = task_id` или `-1` (нет задачи).

**Что считается невалидным расписанием:**

- одна задача назначена на нескольких роботов;
- задача завершена / не раскрыта / не существует;
- переназначение **уже открытой** задачи (робот сделал хотя бы одну
  локацию-errand) на другого робота;
- `-1` для робота, у которого уже открыта задача.

Если scheduler вернул невалидное расписание или таймаутнул — система
сохраняет **прошлое валидное** расписание.

### 2.2 `MAPFPlanner` ([`inc/MAPFPlanner.h`](../../../inc/MAPFPlanner.h))

```cpp
void initialize(int preprocess_time_limit);
void plan(int time_limit, Plan& plan);
```

На выходе `plan.actions[i]` — последовательность действий для агента `i`,
закодированных как `int` (`Action::FW=0, CR=1, CCR=2, W=3`).

**Multi-step плановщик поддерживается и приветствуется.** Если у агента
кончились staged actions, он будет STOP-нут до следующего планинга.

### 2.3 `Executor` ([`inc/Executor.h`](../../../inc/Executor.h))

Два override-метода:

```cpp
// Принять новый Plan, превратить его в staged_actions для каждого агента.
// Возвращает predicted_states.
void process_new_plan(int sync_time_limit,
                      Plan& plan,
                      std::vector<std::vector<Action>>& staged_actions);

// Каждый тик: для каждого агента — GO или STOP.
void next_command(int exec_time_limit,
                  std::vector<ExecutionCommand>& agent_command);
```

После `next_command` симулятор:

- **GO**  → берёт `staged_actions[i].front()` и применяет (если пусто → `W`);
- **STOP** → ставит `actions[i] = W`, **не consume** staged_actions.

То есть **STOP — бесплатная пауза**: агент стоит, очередь действий не
тратится, на следующем GO продолжит с того же места.

---

## 3. Жёсткие инварианты

### 3.1 Validation для `process_new_plan` (E-track обязателен)

[`Simulator.cpp::validate_staged_actions_prefix`](../../../src/Simulator.cpp)
после возврата проверяет:

```
normalize(staged_actions[i])  ⊆  prefix(  normalize(previous_staged[i] + plan[i])  )
```

где `normalize` дропает все `W`-actions.

Что **МОЖНО**:

- Не брать всё из плана (`Plan = [FW,FW,FW] → staged = [FW]`).
- Дропать `W` свободно (`[FW,W,W,FW] → [FW,FW]`).
- Per-agent variable window (один агент длинный prefix, другой короткий).
- Сделать staged пустым (`[FW,CR,FW] → []`) — пустая последовательность это
  prefix чего угодно.
- Использовать `predicted_states` как «soft hint» планировщику. То что
  вернёшь, попадёт в `env->curr_states` для следующего round'а.

Что **НЕЛЬЗЯ**:

- Записать FW которого нет в плане (нарушает prefix).
- Поменять order действий (`CR-FW` vs `FW-CR` — нарушает prefix).
- Подменить CR на FW и т.п.
- В `next_command` записать в `staged_actions` (нет API).
- Использовать MICRO_PLANNER side-channel — он работает только в Combined-треке
  под флагом `--disableStagedActionValidation`.

Эти ограничения отключаются ТОЛЬКО в Combined-треке через
`--disableStagedActionValidation`, см. [`io_format.md`](io_format.md).

### 3.2 Multi-tick actions

`FW`, `CR`, `CCR` занимают по `agentCounter` тиков (см.
[`test_system.md`](test_system.md) и
[`ticks_and_collisions.md`](ticks_and_collisions.md)). Прогресс в State.counter.

Если у агента `count > 0`, его текущее действие **не отменяется** — любая
команда GO/STOP в течение оставшихся `Δ - count` тиков либо продолжает
primitive, либо ставит `W`. Поменять in-progress F на R нельзя — симулятор
доделает F.

### 3.3 Continuous overlap collisions (НЕ vertex/edge)

Безопасность движения проверяется **геометрически**:

- агенты — оси-aligned квадраты со стороной `agentSize` (default 1.0);
- препятствия — твёрдые квадраты;
- swept-collision check на каждом тике.

Если запрошенное движение пересекается со swept-volume другого агента или
препятствием — симулятор **может вернуть `W` для этого агента** (per-agent,
не «все wait»).

Практически: planner может выдать grid-level плановой план без коллизий, но
**executor / симулятор — последняя инстанция**. Из-за delay'ев и continuous
overlap часть агентов всё равно будет stop-нута. На это нужно закладываться
(например через chain-push в next_command, см.
[`../executor/improve.md`](../executor/improve.md)).

---

## 4. `Plan` и `staged_actions` — как они связаны

```
[plan.actions[i]]  ──process_new_plan──▶  [staged_actions[i]]  ──next_command──▶  [actions[i]]
   список Action                          очередь Action                      одна Action
   (что хочет планер)                     (что готово выполнять)              (что ушло в Simulator на этот тик)
```

- `plan.actions[i]` — наш output из `MAPFPlanner::plan()`.
- `staged_actions[i]` — что executor решил поставить в очередь. **Доступно
  через `env->staged_actions`** на чтение.
- `actions[i]` — финальная команда на тике, после применения GO/STOP и
  override'ов от ActionModel.

В Combined-треке мы можем кастомизировать `Plan` (например в EPIBT-семействе
`plan.actions[i]` хранит сжатые macro-действия), но executor **обязан**
конвертировать их в стандартные `Action`-ы для `staged_actions` —
симулятор принимает только `FW/CR/CCR/W`.

---

## 5. На какие три трека выбирать

См. подробнее [`timing_and_tracks.md`](timing_and_tracks.md) §«Три трека».

| Трек         | Что реализуем           | Что фиксировано                       |
|--------------|-------------------------|---------------------------------------|
| Scheduling   | свой `TaskScheduler`    | DEFAULT planner + DEFAULT executor    |
| Execution    | свой `Executor`         | DEFAULT planner + DEFAULT scheduler   |
| Combined     | всё (planner+sched+exec)| ничего, можно даже править `Entry`    |

Наш текущий flagship — Combined-стэк (`EPIBTX` planner +
`TOPK_HUNGARIAN_GREEDY` scheduler + `PRIORITY_TPG` executor), заданный в
`kDefaults` (`solution/src/utils/config.hpp`). Последний сабмит — #30.
См. [`submission.md`](submission.md).
