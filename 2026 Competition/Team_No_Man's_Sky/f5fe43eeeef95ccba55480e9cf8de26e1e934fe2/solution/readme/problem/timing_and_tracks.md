# Таймбюджеты и три трека (S / E / Combined)

Адаптированный перевод соответствующих секций
[`Prepare_Your_Submission.md`](../../../Prepare_Your_Submission.md) с
дополнениями: какие наши flagship'ы в какой трек идут.

---

## 1. Таймбюджеты

В системе несколько бюджетов времени, важно понимать что **soft**, что
**hard**.

### 1.1 Preprocessing — **HARD** лимит

`Entry::initialize(preprocess_time_limit)` и
`Executor::initialize(preprocess_time_limit)` вызываются **до** начала
симуляции.

- На сервере default = **30 минут на карту**.
- Превышение → процесс убивается, **exit code 124**.
- Время preprocess'а тратится на: построение HM (heuristic matrix), загрузку
  large file storage, инициализацию data structures.

В нашем коде самый дорогой preprocess — `init_hm()` для iron (Manhattan
fallback включается автоматически, см.
[`../guidance/heuristic_matrix.md`](../guidance/heuristic_matrix.md)).

### 1.2 Planning update — **SOFT** лимит

`Entry::compute(time_limit, ...)` ограничен по времени. Если опаздывает:

- Executor продолжает тикать на последних принятых `staged_actions`.
- Следующий планинг **откладывается** до завершения текущего.

То есть запоздалый планинг не приводит к ошибке, но **уменьшает частоту
обновления планов**. Симуляция не замораживается.

`time_limit` для `Entry::compute()` приходит как параметр (зависит от карты,
см. [`test_system.md`](test_system.md)). Внутри его делят между scheduler и
planner — обычно пополам, но это под нашим контролем.

### 1.3 Executor per-tick — **SOFT** лимит

`Executor::next_command(exec_time_limit)` вызывается **каждый** execution
тик. Если он медленный — система продолжает тикать, и часть агентов
эффективно теряет свой тик («safe waiting» fallback).

**Держи `next_command` лёгким.** Тяжёлые вычисления (chain-push, MCP,
window-MCP) — на грани, надо мерять.

### 1.4 Executor process_new_plan — **SOFT** лимит

`Executor::process_new_plan(sync_time_limit, ...)` тоже soft — если
опаздывает, ведёт себя как опоздавший планинг (executor дотикивает на
старых `staged_actions`).

CLI флаг `--executorProcessPlanTimeLimit` / `-x` (default 100ms).

---

## 2. Параметры по картам

Реальные числа `planCommTimeLimit` (от 250ms до 5000ms) и `agentCounter` (3,
5 или 10) для всех 11 эваль-карт перечислены в
[`test_system.md`](test_system.md). Там же формулы:

- `Ticks per call` = `⌈Plan budget / 100ms⌉`
- `Actions per call` = `Ticks per call / Action cost`
- `Total plan calls` = `⌈Sim ticks / Ticks per call⌉`

### 2.1 «Туго по бюджету» карты (важны hot-path оптимизации)

| Карта      | Budget | Total calls | Что критично                        |
|------------|-------:|------------:|--------------------------------------|
| `rand-A`   | 250ms  | 8334        | Каждый μs × 8334. Init overhead bites. |
| `maze-B`   | 500ms  | 800         | На 50 агентах быстрая reschedule.    |
| `room-A`   | 600ms  | 500         | 200 агентов, узкие двери.            |
| `fulfill-B`| 900ms  | 2223        | 5000 агентов на 180μs/agent.         |

### 2.2 «Щедрые» карты (anytime-солверы выигрывают)

| Карта      | Budget | Total calls | Что критично                        |
|------------|-------:|------------:|--------------------------------------|
| `fulfill-A`| 5000ms | 600         | LNS успевает много итераций.         |
| `iron`     | 3000ms | 2000        | Но N=10000 — память в первую очередь.|
| `fulfill-C`| 3000ms | 834         | 1000ms/действие — max на борде; наша слабейшая карта (0.537), рецепт SYNC_STEP — см. submission/54. |
| `orz`      | 3000ms | 1334        | 4000 агентов, открытая большая.      |

---

## 3. Три трека: что реализуем, что фиксированно

### 3.1 Scheduling Track

**Что мы делаем:** свой `TaskScheduler`. Default planner + default executor.

**Зачем:** наша гипотеза (подтверждена данными конкурентов) — умный
scheduler сам по себе даёт +1.6 к total на default-стэке. См.
[`../scheduler/improve.md`](../scheduler/improve.md) §«Почему это самое
жирное направление».

**Наши сабмиты:**

- #5 GREEDY w=2 (`bfdff21`) → 6.148.
- #13 HUNGARIAN_GREEDY (`a48b735`) → 6.731.
- #14 TOPK_HUNGARIAN_GREEDY (`6fffb44`) → 6.834.
- #15 LNS single-thread (`dc7f44e`) → 6.538.
- #16 PARALLEL_LNS (`dbe6941`) → 6.389.

Текущий flagship — **не S-track**, а Combined-стэк `EPIBTX` planner +
`TOPK_HUNGARIAN_GREEDY` scheduler + `PRIORITY_TPG` executor (`kDefaults`).
Последний сабмит — #30. См. подробный разбор в [`submission.md`](submission.md).

### 3.2 Execution Track

**Что мы делаем:** свой `Executor`. Default planner + default scheduler.

**Зачем:** конкурент в E-track достиг +0.660 (+10.7%) к default только за
счёт executor'а. Подробности — в
[`../executor/improve.md`](../executor/improve.md).

**Наши сабмиты:** #17 PRIORITY_TPG (`cd0ba88`) — executor-сабмит. Сейчас
`kDefaults.executor.type = PRIORITY_TPG`, и он же используется в текущем
Combined-flagship'е.

В коде есть ready-to-go executor'ы (DEFAULT/ROLLING/CHAIN_PUSH/SMART/PRIORITY_TPG) +
экспериментальные (SMART_CHAIN/SMART_ADAPT/SMART_BEST/LOOKAHEAD/MICRO).

### 3.3 Combined Track

**Что мы делаем:** всё (planner + scheduler + executor + при желании
`Entry`).

**API не меняем** — только реализации.

**Наши сабмиты в этом формате:**

- #6 EPIBT(3)+GREEDY (`5476318`) → 3.892. Катастрофа на iron, но
  технически Combined.
- #7 EPIBTX_LNS(4)+GG+GREEDY (`024d038`) → 5.567.
- #8 TFOG_PIBT+GREEDY (`8b59290`) → **6.622** (★ best по абсолютному
  числу tasks: 70330).
- #9, #10, #11, #12 — MSEPIBTX-семейство.

### 3.4 Что для какого трека модифицировать

```
Scheduling: src/TaskScheduler.cpp + (твой scheduler)
            ↑
            default planner + default executor берутся как есть.

Execution:  src/Executor.cpp + (твой executor)
            ↑
            default planner + default scheduler берутся как есть.

Combined:   src/MAPFPlanner.cpp + src/TaskScheduler.cpp + src/Executor.cpp
            + опционально src/Entry.cpp (но API сигнатуры сохранять).
```

API-сигнатуры (см. [`api_overview.md`](api_overview.md) §2) **трогать
нельзя** — сервер их подменит на canonical-версии.

### 3.5 Unmodifiable файлы (что сервер перезаписывает на каждом треке)

> **Источник истины** — [`Evaluation_Environment.md` §"Unmodified Files"](../../../Evaluation_Environment.md). Сервер делает шаг 2 evaluation:
> «overwrite the set of unmodifiable files from the start-kit». То есть **на сервере**
> наши локальные правки в этих файлах **исчезают**, заменяются canonical
> start-kit-версиями. Любые внешние модули, которые читали наши доп. поля или
> функции из этих файлов, не скомпилируются (если только они тоже не unmodifiable).

#### 3.5.1 Any track (всегда unmodifiable)

Эти файлы перезаписываются на любом треке (Combined / Scheduling / Execution):

- **`src/`**: `ActionModel.cpp, Evaluation.cpp, Logger.cpp, States.cpp, driver.cpp,
  CompetitionSystem.cpp, Grid.cpp, common.cpp, TaskManager.cpp, Simulator.cpp,
  DelayGenerator.cpp`
- **`inc/`**: `ActionModel.h, Evaluation.h, Logger.h, SharedEnv.h, Tasks.h,
  CompetitionSystem.h, Grid.h, States.h, common.h, TaskManager.h, Simulator.h,
  DelayGenerator.h, Counter.h, Delay.h, Plan.h, nlohmann/json.hpp,
  nlohmann/json_fwd.hpp`
- **`default_planner/*`** — все: `Memory.h, heap.h, pibt.cpp, search_node.h,
  planner.h, search.cpp, utils.cpp, TrajLNS.h, flow.cpp, heuristics.cpp,
  pibt.h, scheduler.cpp, search.h, utils.h, Types.h, flow.h, heuristics.h,
  planner.cpp, scheduler.h, default_executor.cpp, default_executor.h, const.h`
  (⚠️ `const.h` в Evaluation_Environment.md значится unmodifiable, несмотря на
  то что в timing_and_tracks v1 мы писали «можно менять» — verify before edit)
- **`python/`**: `__init__.py`, `common/MAPFbinding.cpp`, `common/opaque_types.h`,
  `common/pyEntry.hpp`, `common/pyExecutor.{cpp,hpp}`, `common/pyMAPFPlanner.{cpp,hpp}`,
  `common/pyTaskScheduler.{cpp,hpp}`

#### 3.5.2 Executor track — дополнительно unmodifiable

К списку из 3.5.1 добавляются:

- `inc/MAPFPlanner.h`, `src/MAPFPlanner.cpp`
- `inc/TaskScheduler.h`, `src/TaskScheduler.cpp`
- `inc/Entry.h`, `src/Entry.cpp`
- `inc/Plan.h` (повтор из 3.5.1)

То есть **только executor — наша территория**: `inc/Executor.h`, `src/Executor.cpp`,
`solution/src/executor/*` сохраняются.

#### 3.5.3 Scheduler track — дополнительно unmodifiable

К списку из 3.5.1 добавляются:

- `inc/MAPFPlanner.h`, `src/MAPFPlanner.cpp`
- `inc/Entry.h`, `src/Entry.cpp`
- `inc/Executor.h`, `src/Executor.cpp` ⚠️ — на S-track наш extended Executor.h
  ИСЧЕЗНЕТ → CMake-detect (`process_plan_type` marker) не сработает →
  `executor_*_policy.cpp` не подключатся → линковка падает на наших
  member-зависимостях. **CMakeLists.txt уже handles это**: при отсутствии
  marker'а подключается stock `src/Executor.cpp`, наш executor выключен.
- `inc/Plan.h`

То есть **только scheduler — наша территория** на S-track.

#### 3.5.4 Combined track

Combined = full submission. Unmodifiable только список 3.5.1. Можем менять
`inc/Executor.h`, `src/Executor.cpp`, `inc/MAPFPlanner.h`, `src/MAPFPlanner.cpp`,
`inc/TaskScheduler.h`, `src/TaskScheduler.cpp`, `inc/Entry.h`, `src/Entry.cpp` —
у нас есть наш bridge dispatch в этих файлах.

#### 3.5.5 Что МОЖНО трогать на любом треке

- **`solution/src/*`** — целиком наша территория. Любые planner / scheduler /
  executor / utils / bridge структуры.
- **`CMakeLists.txt`, `compile.sh`** — наши; сервер собирает по нашему CMake.
- **`apt.txt`, `pip.txt`** — добавляем зависимости.
- **`inc/Executor.h`, `src/Executor.cpp`** — на C-track и **E-track**.
- **`inc/MAPFPlanner.h`, `src/MAPFPlanner.cpp`** — на C-track.
- **`inc/TaskScheduler.h`, `src/TaskScheduler.cpp`** — на C-track.
- **`inc/Entry.h`, `src/Entry.cpp`** — на C-track.

> Раньше в этом разделе писали что `default_planner/const.h` можно менять.
> На самом деле он в any-track unmodifiable — verify before edit.

#### 3.5.6 Наши модификации в overwritten файлах (что исчезает на сервере)

| Файл | Наша модификация | Что исчезнет на E/S-track | Compensation |
|--|--|--|--|
| `src/MAPFPlanner.cpp` | `if (use_straple_planner) init_from_shared_env(); else DefaultPlanner::initialize()` + `is_test_disabled` early return | bridge switch исчезнет → всегда `DefaultPlanner::*` | На E/S-track планер должен быть DEFAULT — корректное поведение |
| `src/TaskScheduler.cpp` | То же (bridge switch для scheduler) | Всегда `DefaultPlanner::schedule_*` | На E-track scheduler должен быть DEFAULT |
| `src/Entry.cpp` + `inc/Entry.h` | timing fields `last_scheduler_ms`, `last_planner_ms` | Поля и assignments исчезнут | `src/CompetitionSystem.cpp` тоже перезатрётся → читателей этих полей не останется (consistent) |
| `default_planner/default_executor.cpp` | bugfix commit `1898ba1` (reset `predicted_states`) | DEFAULT executor вернётся к buggy upstream | Используем PRIORITY_TPG / SMART, не DEFAULT — нас не касается |

#### 3.5.7 Цепочка вызова нашего executor (verified для E-track)

1. **Server overwrite (шаг 2 evaluation)**: stock `src/Executor.cpp`, наш
   `inc/Executor.h` (extended) сохранён.
2. **CMake configure** ([CMakeLists.txt:155-187](../../../CMakeLists.txt)):
   `file(STRINGS inc/Executor.h ... REGEX "process_plan_type")` → match →
   STATUS `STRAPLE: extended inc/Executor.h detected → linking custom executor_*.cpp`
   → REMOVE_ITEM `src/Executor.cpp`, APPEND `executor_dispatch.cpp` + все
   `executor_*_policy.cpp`.
3. **Linker**: `Executor::initialize / process_new_plan / next_command / mcp`
   разрешаются в `executor_dispatch.cpp`.
4. **Runtime**: `kDefaults.executor.type` (или `LORR_EXECUTOR` env) выбирает
   ветку диспатча — DEFAULT / ROLLING / CHAIN_PUSH / SMART / SMART_CHAIN /
   SMART_ADAPT / SMART_BEST / LOOKAHEAD / MICRO / **PRIORITY_TPG**.
5. **Sanity check** перед submission'ом: локально `./compile.sh | grep STRAPLE`
   должно содержать `extended inc/Executor.h detected`. Если вместо этого
   `stock inc/Executor.h detected (S-track build)` — линковка пройдёт, но
   все наши кастомные executor'ы будут отключены, при `LORR_EXECUTOR=PRIORITY_TPG`
   будет вызываться stock `DefaultPlanner::execute_*`.

#### 3.5.7a HeuristicMatrix — когда строится / не строится

`get_hm()` ASSERT'ит `g_hm != nullptr` ([heuristic_matrix.cpp:606](../../src/environment/heuristic_matrix.cpp:606)).
HM создаётся в **`bridge::detail::ensure_backend()`** через `init_hm(get_graph())`
([shared_env_bridge.cpp:616](../../src/bridge/shared_env_bridge.cpp:616)).
Единственный публичный wrapper, вызывающий `ensure_backend` — это
`straple::init_from_shared_env(env, ...)` ([:3889](../../src/bridge/shared_env_bridge.cpp:3889)).

`init_from_shared_env` вызывается из **двух** мест в start-kit'овских файлах:

| Файл | Условие | Что происходит на E-track |
|--|--|--|
| [`src/MAPFPlanner.cpp::initialize`](../../../src/MAPFPlanner.cpp) | `straple::use_straple_planner(env)` (= `planner.type != DEFAULT && is_test_enabled`) | сервер overwrite'ит файл на stock → этот вызов исчезает |
| [`src/TaskScheduler.cpp::initialize`](../../../src/TaskScheduler.cpp) | `straple::use_straple_scheduler(env)` (= `scheduler.type != DEFAULT && is_test_enabled`) | то же |

**Итог:**
- Combined-track / P-track (planner=MSEPIBTX и т.п.) → `use_straple_planner = true`
  → `init_from_shared_env` → `init_hm` → HM построен ✅.
- S-track (planner=DEFAULT, scheduler=наш) → `use_straple_scheduler = true`
  → HM построен ✅.
- **E-track (planner=DEFAULT, scheduler=DEFAULT)** — stock `MAPFPlanner.cpp` /
  `TaskScheduler.cpp` НЕ вызывают `init_from_shared_env`. **Bootstrap HM из
  нашего Executor::initialize** (см. §3.5.7b) гарантирует HM построен ✅.

**Инвариант:** к моменту любого `get_hm().get(...)` HM построен — либо
из MAPFPlanner / TaskScheduler initialize (P/S/Combined), либо из
priority_tpg_executor::initialize_policy (E-track). Никаких runtime guard'ов
на инициализацию.

#### 3.5.7b E-track HM bootstrap из Executor::initialize

`Entry::initialize(preprocess_time_limit)` (stock на E-track) последовательно
зовёт `scheduler->initialize` → `planner->initialize` → `executor->initialize`.
Все три получают **полный** preprocess budget (30 минут на сервере) — каждый
сам должен учитывать elapsed. На E-track stock scheduler+planner используют
DefaultPlanner-овые heuristics, **наш `init_from_shared_env` не зовётся**.

`Executor::initialize` на E-track — наша территория (см. §3.5.2). Внутри
[`priority_tpg_executor::initialize_policy`](../../src/executor/executor_priority_tpg_policy.cpp)
мы вызываем `straple::init_from_shared_env(env, preprocess_time_limit)`,
который строит graph + GG + HM (плюс init_operations если planner — EPIBT-семейство).

Идемпотентность: на P/Combined-треках `MAPFPlanner.cpp::initialize` уже вызвал
`init_from_shared_env` → `backend_ready = true`. Повторный вызов из executor
вернёт сразу (early return по `backend_ready` флагу).

Для **Lazy HM** (большие карты — iron, orz, fulfill) дополнительно нужен
`sync_hm_targets_from_shared_env(env)` перед `get_hm().get(...)`. Делается в
`priority_tpg_executor::process_new_plan` раз в planning round.

**Что построит bootstrap на E-track:**
1. `get_map().load_from_lorr_grid` — загружает карту.
2. `get_gg() = GraphGuidance(rows, cols)` — пустая GG (т.к. `guidance.type=DISABLE`).
3. `get_graph() = Graph(get_map(), get_gg())` — направленный граф (без guidance-весов).
4. `init_hm(get_graph())` — Precomputed/Lazy/Manhattan по `config.heuristic_matrix.threshold_gib`.
5. `init_operations()` — **skip** (planner=DEFAULT не EPIBT).

#### 3.5.8 Симуляция overwrite локально (рекомендуется перед submission)

Чтобы убедиться, что собирается **ровно так же, как на сервере** — временно
откатываем unmodifiable файлы к canonical-версии start-kit (initial commit
`4757d5a`), компилируем, прогоняем smoke. Затем восстанавливаем:

```bash
# Откатываем перезаписываемые на E-track файлы к stock
git stash push -- src/MAPFPlanner.cpp src/TaskScheduler.cpp src/Entry.cpp \
    inc/Entry.h default_planner/default_executor.cpp src/CompetitionSystem.cpp
git checkout 4757d5a -- src/MAPFPlanner.cpp src/TaskScheduler.cpp src/Entry.cpp \
    inc/Entry.h default_planner/default_executor.cpp src/CompetitionSystem.cpp

./compile.sh && ./build/lifelong --inputFile <smoke> -o /tmp/sanity.json -s 1000

# Восстанавливаем
git checkout HEAD -- src/MAPFPlanner.cpp src/TaskScheduler.cpp src/Entry.cpp \
    inc/Entry.h default_planner/default_executor.cpp src/CompetitionSystem.cpp
git stash pop
```

Если шаг с stock-файлами падает на сборке или ASSERT — submission тоже упадёт
там же.

---

## 4. Default planner / scheduler / executor — краткое описание

Чтобы понимать, против чего мы соревнуемся в S- и E-треках:

### 4.1 Default scheduler

[`default_planner/scheduler.cpp`](../../../default_planner/scheduler.cpp).
Жадный алгоритм:

- Каждый вызов `schedule_plan()` итерируется по роботам без задачи.
- Для каждого выбирает task с минимальным **makespan'ом** (то есть
  расстоянием робот → first errand → all errands).
- Использует общую с default planner'ом таблицу heuristic distances.

См. наш разбор в
[`../scheduler/greedy_vs_default_scheduler.md`](../scheduler/greedy_vs_default_scheduler.md).

### 4.2 Default planner

[`default_planner/planner.cpp`](../../../default_planner/planner.cpp).
Это **TFOG-PIBT** — Traffic Flow Optimised Guided PIBT (Chen et al., AAAI
2024). Anytime:

- Сначала оптимизирует traffic flow assignments;
- Потом считает collision-free actions через PIBT по этому потоку;
- Чем больше времени дано — тем лучше план (incrementally re-computes guide
  paths).

Соответственно: **чем меньше времени scheduler'а — тем лучше план**. Если
наш scheduler возвращается быстро, default planner лучше работает.

`TFOG_PIBT` мы портировали в свой
[`solution/src/planner/tfog_pibt/`](../../src/planner/tfog_pibt/) — это
ядро сабмита #8 (`8b59290`), который дал ★ best по абсолютному числу task'ов
(70330).

### 4.3 Default executor

[`src/Executor.cpp`](../../../src/Executor.cpp).

- **process_new_plan**: использует **TPG (Temporal Dependency Graph)** —
  per-cell reservation queues отражающие порядок посещения по плановой
  траектории.
- **next_command**: каждый тик каждый агент решает GO/STOP по правилу
  «можно идти если я на TPG-front'е целевой клетки».

См. наш разбор и SMART-port в
[`../executor/improve.md`](../executor/improve.md).

---

## 5. Что важно держать в голове

1. **Если scheduler возвращается быстро, default planner работает лучше.**
   Заставь scheduler tight-budget (например через `time_limit/2` deadline).
2. **`compute()` опоздал → следующий планинг отложен**, но симуляция не
   падает. Так что 99% случаев лучше «вернуть результат вовремя» чем
   «вернуть идеальный план».
3. **`next_command` обязан быть быстрым.** Тяжёлые вещи делай в
   `process_new_plan`.
4. **Preprocessing — единственный hard timeout** (exit 124). Тестируй
   локально на iron — там HM Manhattan-fallback должен срабатывать
   автоматически.
5. **Combined-трек = свобода, но и ответственность**: ты пишешь и
   planner, и executor — убедись что они согласованы (executor умеет
   читать твой `Plan` и конвертить в `Action`-ы).
