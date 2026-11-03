# Анализ зоны «Utils + Bridge» (glue к стартер-киту)

Дата: 2026-07-02. Ветка `refactor-1/oop-hierarchy-and-params`. Аналитик: read-only, без сборки.
Зона: `solution/src/utils/**` (кроме `config.{hpp,cpp}` — зона params) + `solution/src/bridge/**`.
Все утверждения проверены чтением кода и grep по всему репо (src/, solution/, tools/, tests/, inc/, scripts/, CMakeLists.txt). C++ стандарт: **C++20** (CMakeLists.txt:4) — `std::once_flag`, magic statics, `std::atomic` доступны.

---

## Карта архитектуры

### CMake-подключение (важно для плана)
- `utils/*.cpp` — **GLOB CONFIGURE_DEPENDS** (CMakeLists.txt:195, `SOLUTION_EPIBT_UTILS`); линкуется в `lifelong`, `epibtx_replay`, `heuristic_matrix_test`, `heuristic_matrix_benchmark`. Добавление/удаление .cpp в utils/ правок CMake не требует.
- `bridge/*.cpp` — **ЯВНЫЙ список** (CMakeLists.txt:244-247: shared_env_bridge, bridge_state_convert, bridge_action_convert, bridge_logging). Любой новый/переименованный bridge-файл = правка CMakeLists.
- `bridge/signal_backtrace.cpp` — добавляется через `option(LORR_CRASH_STACKTRACE)` (дефолт ON, submission compile.sh его НЕ выключает) в **6 таргетов**: lifelong:308, epibtx_replay:348, multi_step_plan_test:383, delay_generator_test:397, heuristic_matrix_test:418, heuristic_matrix_benchmark:439.

### utils/ — состав и статус
| Файл | Что | Статус |
|---|---|---|
| `assert.{hpp,cpp}` | `ASSERT/FAILED_ASSERT` (гейт `LORR_ENABLE_ASSERT`, в submission ON), `my_assert_failed` → stderr + backtrace + `_exit(code)` | живой; `print_assert_backtrace_stderr` — external-linkage глобал вне namespace (assert.cpp:10), клон хелпера из signal_backtrace |
| `debug_log.hpp` | `DEBUG_LOG` = `LOG(GENERAL, DEBUG, ...)` | живой, тонкая обёртка |
| `log.hpp` | `LOG(CAT,LVL,...)`: 6 категорий × 5 уровней = 30 руками написанных gate-макросов; `emit()` пишет в `std::cerr` покусочно | живой; перф/interleaving замечания (см. Перф P2) |
| `dsu.{hpp,cpp}` | DSU (union-find) | **МЁРТВ** (см. Мёртвый код D1) |
| `head_conflict_guard.hpp` | inline `apply_head_conflict_guard` — пост-валидация плана, блок F-в-занятую-D | живой: executor_dispatch.cpp:2984, 4681 |
| `head_on_f_deadlock.hpp` | inline `check_head_on_F_deadlock` — ASSERT(68) на уже сформированный deadlock | живой: src/Simulator.cpp:209 (unmodifiable! на eval вызов исчезает вместе с stock-файлом) + executor_dispatch.cpp:4385 |
| `matrix.hpp` | `Matrix<T>` row-major, ручные new[]/placement-new | живой, единственный юзер — epibtx.hpp:157,160 (`used_edge`/`used_pos`, флагман) |
| `randomizer.{hpp,cpp}` | mt19937_64-обёртка (`get()`, `get(l,r)`) | живой (все LNS-планеры); инстанс-на-поток, гонок нет; детерминизм при данном seed на данной stdlib (`uniform_int_distribution` non-portable между libstdc++/libc++ — не проблема: бенчи только remote) |
| `stats.hpp` | `LORR_STAT(...)` + `StatCounter<T>` (гейт `LORR_STATS`) | живой; `StatCounter` объявлен в ГЛОБАЛЬНОМ namespace (stats.hpp:35-52) — загрязнение, но переезд в straple:: требует правки юзеров (planner_dispatch, epibtx.hpp, epibtx_lns.hpp) |
| `time.{hpp,cpp}` | `TimePoint`/`Timer` (steady_clock) | живой (64 файла) |
| `tools.{hpp,cpp}` | `split()` (2 юзера: environment/robot.cpp:59, task.cpp:72), `launch_threads` (повсеместно) | живой |

### bridge/ — состав и потоки
Публичный API (`shared_env_bridge.hpp`) — 9 функций, вызываются из unmodifiable `src/MAPFPlanner.cpp` (initialize:29-37, plan:58-68) и `src/TaskScheduler.cpp` (initialize:30-38, plan:61-76): `is_test_disabled` → `use_straple_planner/scheduler(env)` → `init_from_shared_env` / `plan_paths_from_shared_env` / `schedule_from_shared_env`.

`shared_env_bridge_internal.hpp` — внутренний grab-bag из ~30 деклараций, **определения размазаны по 6 TU**:
- bridge/shared_env_bridge.cpp: `env_flag`, `get_task_data_cache`(+mutex), `ensure_backend`, `sync_hm_targets`, `planner_is_epibt_family`, `planner_is_msepibtx_family`, `compute_min_plan_steps`, `backend_straple_stub`;
- bridge/bridge_state_convert.cpp: `lorr_state_to_move_phase`, `delay_prefix_ticks_from_state`, `planning_state`, `clamp_cell_index`, `clamp_agent_on_grid`, `copy_planning_snapshot`, `fill_robots_from_roll`;
- bridge/bridge_action_convert.cpp: `action_model_agent_size`, `temp_grid_from_shared_env`, `assert_epibt_robots_graph_ok`, конвертеры actions/plan;
- bridge/bridge_logging.cpp: `log_curr_vs_system_if_debug`, `log_geo_snapshot`, `log_wait_replacements_if_enabled`;
- **planner/planner_dispatch.cpp**: `plan_paths_impl` (:1857);
- **scheduler/scheduler_dispatch.cpp**: `schedule_impl`, `build_straple_task_pool` (:74), `prepare_robots_and_task_pool` (:205), `async_scheduler_wait_ready` (:669), `step_stretch_budget_ms` (:653 — вопреки комментарию в internal.hpp:128-129, НЕ в executor_dispatch).

`ensure_backend` (shared_env_bridge.cpp:366-739): map ← lorr grid → GG (файл/программный/нейтральный; приоритет LORR_LOAD_GG > авто-файл `solution/guidance_graphs/<map>.txt` > `GraphGuidance(map_type)`) → topology-passes → PriorityField → LORR_DUMP_GG (exit 0) → congestion-bake (LORR_HM_CONGESTION_LOAD) → `Graph` → `init_hm` → `init_operations()` если `planner_is_epibt_family(config.planner.type)`. **Инстансы Planner в bridge НЕ создаются** — создание живёт в planner_dispatch.cpp (`make_planner`, `epibtx_persistent_round`, STEP-worker) и executor_dispatch (кэш unique_ptr).

Выбор planner-режима: `config.planner.mode` (kDefaults STEP) + `apply_test_config_overrides` (shared_env_bridge.cpp:176-223) флипает STEP→SYNC_STEP на малых картах и planner.type per-map; вызывается один раз из `ensure_test_type_initialized` (:870) под мьютексом. Потребители mode — executor_dispatch (early-out STEP/TICK) и plan_paths_impl.

### Потоковая модель (ключ к багам)
- **Init-фаза**: `BaseSystem::initialize` (unmodifiable CompetitionSystem.cpp:271-360) спавнит `init_td` = `Entry::initialize` → **последовательно** scheduler->initialize, planner->initialize; **параллельно** на main-потоке крутится `simulator.initialise_executor` (:321) → `Executor::initialize` (executor_dispatch.cpp:4307) → `PriorityTpgExecutor::initialize_policy` → `init_from_shared_env` (executor_priority_tpg_policy.cpp:1276). То есть **два потока конкурентно входят в `init_from_shared_env` / `is_test_disabled` на флагманском конфиге** (executor=PRIORITY_TPG).
- **Run-фаза**: task_td (planner), BACKGROUND-scheduler-worker, STEP-worker, main (executor) — все зовут bridge-конвертеры (`fill_robots_from_roll` из scheduler_dispatch:230, executor_dispatch:1374,3327, planner_dispatch) конкурентно.

---

## Нарушения наследования

В зоне нет классовых семейств — это процедурный glue, и это правильно. Нарушения здесь — контрактные:

1. **`shared_env_bridge_internal.hpp` — реверс-зависимость bridge → все три семейства.** Bridge-заголовок декларирует функции, определённые в planner_dispatch.cpp / scheduler_dispatch.cpp (список выше). Это скрытые межзонные контракты: точка входа шедулеров (`schedule_impl`, `prepare_robots_and_task_pool`), планера (`plan_paths_impl`), STEP-stretch (`step_stretch_budget_ms`, `async_scheduler_wait_ready`). При введении честных базовых классов эти декларации должны переехать в контрактные заголовки семейств (scheduler.hpp / planner_dispatch.hpp), а internal.hpp сжаться до bridge-собственного: конвертеры state/action, clamp, task-cache, ensure_backend, sync_hm_targets.
2. **`ensure_backend` знает о семействах планеров** (shared_env_bridge.cpp:732: `if (planner_is_epibt_family(config.planner.type)) init_operations();`). При честной фабрике bridge не должен знать, какому подклассу нужны operations. Варианты: (а) минимальный — предикаты `planner_is_epibt_family`/`planner_is_msepibtx_family` переезжают в `environment/info.{hpp,cpp}` как свойство enum-оси (таблица/X-macro зоны params), bridge зовёт свойство; (б) полный — фабрика создаёт Planner в момент init, и виртуальный `Planner::initialize_backend()` сам делает `init_operations()`. Рекомендую (а) как шаг этого PR (не двигает время создания инстанса), (б) — на усмотрение зоны planner-core.
3. **`use_straple_planner/scheduler(env)`** — уже корректная граница (bridge отвечает «наш стек или DEFAULT», unmodifiable-файлы не знают типов). Оставить; безаргументные версии мертвы (D2).

Анти-паттерна «класс X держит другой X и делегирует» в зоне нет.

---

## Баги

### R1 (HIGH, race) — гонка одноразовой инициализации backend'а
`init_from_shared_env` (bridge/shared_env_bridge.cpp:801-818) защищён `static bool init_called;` check-then-set **без синхронизации**. Конкурентный вход доказан структурой unmodifiable-кода: CompetitionSystem.cpp:319 спавнит `init_td` (→ TaskScheduler::initialize → init_from_shared_env), а строкой ниже (:321) main-поток зовёт `simulator.initialise_executor` → `Executor::initialize` (executor_dispatch.cpp:4307) → PriorityTpg `initialize_policy` → `init_from_shared_env` (executor_priority_tpg_policy.cpp:1276). Это флагманский конфиг (executor=PRIORITY_TPG).

Цепочка отказа: оба потока читают `init_called == false` → оба зовут `ensure_backend` → двойной `init_operations()` / конкурентные записи в глобальные `get_map()/get_gg()/get_graph()/init_hm` → ассерт «invalid action» в graph::get_to_node. Именно этот симптом зафиксирован в комментарии там же (:804-807: «внутренний backend_ready в ensure_backend по каким-то причинам не блокирует») — «какие-то причины» и есть эта гонка: `backend_ready` (:111) — такой же plain bool check-then-act, а `ensure_backend` зовётся ещё из 4 TU в рантайме (planner_dispatch.cpp:1873, scheduler_dispatch.cpp:674, executor_dispatch.cpp:1241,1296). Добавленный `init_called` сузил окно, но не закрыл, и хуже: `init_called = true` ставится **до** `ensure_backend` (:815-816) — второй поток может вернуться из init мгновенно при ещё недостроенном backend'е.

**Фикс** (в `ensure_backend`, чтобы закрыть все 5 точек входа): `static std::once_flag` + `std::call_once` вокруг тела после bootstrap map_type (паттерн уже есть в этом же файле — `bootstrap_map_type_from_shared_env_once`, :225-258, там аналогичную гонку уже ловили и чинили call_once). `backend_ready`/`backend_straple_stub` → `std::atomic<bool>` (extern-декл internal.hpp:120 меняет тип; читатели planner_dispatch.cpp:1892, scheduler_dispatch.cpp:682 синтаксически не меняются). `init_called` удалить, комментарий :801-810 переписать. call_once дополнительно даёт правильную семантику «второй поток ЖДЁТ готовности», а не «проскакивает мимо стройки».

### R2 (LOW, race/UB) — сломанный DCLP на test_type
`ensure_test_type_initialized` (shared_env_bridge.cpp:832-891): fast-path `if (get_test_type() != UNDEFINED) return;` — незащищённое чтение plain-глобала (info.cpp:418), запись `get_test_type() = inferred` (:868) под мьютексом в другом потоке. Формальный data race (классический broken double-checked locking); практически — aligned enum, на x86/ARM не рвётся. Фикс: хранение test_type сделать атомарным (правка environment/info.{hpp,cpp} — согласовать с зоной environment). Fast-path нужен (зовётся из `use_straple_planner` на каждом plan). Той же природы: `apply_test_config_overrides` пишет `config.planner.mode/type` (под мьютексом), пока main-поток в init-фазе конкурентно читает config (по разным полям — не UB; контракт «config после init read-only» зафиксировать письменно — зона params).

### R3 (LOW, race, benign) — ленивые статики `static bool inited; static T v;`
Ручная ленивая инициализация без magic static: `delay_prefix_ticks_from_state` (bridge_state_convert.cpp:67-79), `action_model_agent_size` (bridge_action_convert.cpp:39-51), `wait_repl_stats_enabled` (bridge_logging.cpp:129-136). `fill_robots_from_roll` зовётся конкурентно из BACKGROUND-scheduler-worker (scheduler_dispatch.cpp:230→:205) и planner/executor-потоков → конкурентный первый вызов реален. Оба потока запишут одно значение (benign), но формально UB. Фикс-однострочник: `static const int v = []{ ... }();`.

### R4 (LOW, api-inconsistency) — три семантики парсинга bool-env
`env_flag` (shared_env_bridge.cpp:84-90): false ⇔ ровно `"0"`; `"00"`, `"0x"`, `"false"` → **true**. `env_bool_impl` (executor_rolling_policy_common.cpp:48-74): false для `"0"` и `f/F/n/N`-префиксов, + кэш под мьютексом. Плюс парсеры config.cpp (зона params). `LORR_STRAPLE_WAIT_REPLACE_STATS=false` ВКЛЮЧИТ статистику. Фикс: один утилитный хелпер с одной семантикой; env_flag — алиас.

### R5 (MEDIUM, async-signal-safety) — `backtrace()` в signal handler без прогрева
`on_fatal_signal` (bridge/signal_backtrace.cpp:65-77) зовёт `::backtrace()`. На glibc **первый** вызов backtrace лениво загружает libgcc (dlopen→malloc) — не async-signal-safe: если сигнал пришёл внутри malloc → deadlock/повторный крэш вместо трейса. `backtrace_symbols_fd`/`write`/`_exit`/`fsync` — безопасны. Фикс: прогрев в конструкторе (`straple_signal_backtrace_ctor`, :189-191): `void *dummy[1]; ::backtrace(dummy, 1);` до установки хендлеров. Актуально и для eval: compile.sh НЕ выключает LORR_CRASH_STACKTRACE (дефолт ON). Остальное корректно: `SA_RESETHAND` + reentry-guard (sig_atomic_t), `on_terminate` (не signal-контекст) легально использует fprintf/backtrace_symbols, `classify_bad_alloc_site` обрабатывает NULL при malloc-фейле (:117-120).

### R6 (report-only) — некорректный фолбэк `planning_state`
bridge_state_convert.cpp:94-96: если агент за пределами и curr_states, и system_states, но curr_states непуст — возвращается `curr_states[0]`, т.е. **состояние чужого агента №0** как состояние агента i. Практически недостижимо (размеры == num_of_agents), но как фолбэк — ложь; честнее `k_fallback`. Менять только с компиляционной проверкой (поведенчески мёртвая ветка).

### Подтверждено из cleanup_audit (не переоткрытие; статус актуален)
- `sync_hm_targets`: операнд `target_1based == 0` (shared_env_bridge.cpp:782) мёртв — `raw >= 0` отфильтрован, `uint32_t(raw)+1 >= 1`, переполнение невозможно (raw ≤ INT_MAX). Верхняя граница `>= map_size` корректна (Map::get_size() = rows*cols+1, map.cpp:17-19; валидные 1-based ячейки = [1, rows*cols]).
- Неиспользуемые include в bridge: в shared_env_bridge.cpp не используются `<atomic>`(:13), `<type_traits>`(:15), `<unordered_set>`(:75), `<random>`(:73), `<climits>`(:65) и **все ~25 планерных заголовков** (:29-57) кроме `planner/epibt/operations.hpp` (нужен для `init_operations()`, :736) — планеры в этом TU не инстанцируются (grep по телу: только enum-кейсы PlannerType). Аналогично в трёх остальных bridge-.cpp. Снятие — большой выигрыш времени компиляции TU; подтверждать компилятором (транзитивные зависимости).

### Не баг, но проверить при имплементе (уверенность < 8)
`apply_head_conflict_guard` Pass 1 (head_conflict_guard.hpp:122-138) считает owner'ами только `0 < count < maxCount`. Агент, наблюдаемый с `count == maxCount` (если такое состояние видимо в момент next_command), не попадает ни в owner'ы, ни во free-планеры — теоретическое окно пропуска. Зависит от жизненного цикла counter в Simulator (вне зоны); guard тюнен бенчами — **не «чинить» без прогона**.

---

## Клоны

### C1 — backtrace-хелпер ×2 + external-linkage глобал
`print_assert_backtrace_stderr` (utils/assert.cpp:10-17) ≡ `print_backtrace_stderr` (bridge/signal_backtrace.cpp:56-63) — одна логика байт-в-байт. Первый — глобальная функция ВНЕ namespace, без static и без декларации в .hpp → межу-TU коллизионный риск + клон. Минимум: `static` в assert.cpp (+ комментарий о намеренном дубле: utils не должен зависеть от bridge). Объединять слои не стоит.

### C2 — series-квартет (согласовано смотрит зона environment)
`environment/environment_series.hpp`, `scheduler/scheduler_series.hpp`, `executor/executor_series.hpp`, `executor/epibtx_series.hpp` — идентичный скелет: `<X>_series_mutex()` + `<X>_series_data()` (vector) + `<X>_aggregate()` (function-local statics) + `observe(const Info&)` = lock → fold в агрегат → push_back, всё под `#ifdef LORR_STATS`. Доменные Info/Aggregate-структуры и fold-логика РАЗНЫЕ (scheduler фолдит ~20 полей с гейтами) и не обобщаются. Дедуп — шаблон-скелет `utils/series_sink.hpp`:
```cpp
template <class Info, class Aggregate>
class SeriesSink {
    std::mutex mutex_; std::vector<Info> data_; Aggregate aggregate_;
public:
    template <class Fold> void observe(const Info &s, Fold &&fold); // lock → fold(aggregate_, s) → push_back
};
template <class Tag, class Info, class Aggregate> SeriesSink<Info, Aggregate> &series_sink();
```
Домены сохраняют структуры + fold-лямбду; выигрыш ~30 строк/файл + единая дисциплина локов. Header-only → CMake не трогается. Риск: `src/motion_metrics.cpp` (кастомный, менять можно) читает `<X>_series_data()` — сохранить имена-обёртки или обновить его call-sites. Делать ПОСЛЕ основных шагов, синхронно с зоной environment.

### C3 — include-блок ×4 bridge .cpp
Все четыре bridge-.cpp начинаются одинаковым блоком ~20 include (весь environment/* + LoRR-хедеры), большинство не нужно конкретному TU. Дедуп-направление — не общий «мега-хедер», а МИНИМИЗАЦИЯ per-TU. Подтверждается только компиляцией.

### C4 — env-хелперы (см. R4)
`env_flag` (bridge) / `env_bool_impl`+`env_int_impl` (executor) / парсеры config.cpp — три реализации одного. Целевое место — utils (или config, решает зона params): один `env_bool(name, default)` с кэшем; bridge/executor переезжают на него.

### C5 — log.hpp: 30 gate-макросов
6×5 одинаковых `#if/#define` блоков (log.hpp:133-293). Можно сгенерить X-macro'м, но препроцессорная магия ухудшит диагностики компилятора. Рекомендация: **оставить как есть** (низкая ценность).

### C6 — загрузчики блоков GG/PRIORITY из одного файла
`try_load_gg` (shared_env_bridge.cpp:454-495) и PRIORITY-блок (:531-599) — один скелет «найти маркер → прочитать → сверить размеры → exit/нейтрально». Вынести локальный хелпер в том же TU. Косметика, риск низкий.

---

## Мёртвый код (с доказательствами)

### D1 — `utils/dsu.{hpp,cpp}` целиком
Grep по всему репо (включая tools/, tests/, scripts/): единственные вхождения `dsu`/`DSU` — сам модуль, **устаревший** `#include <utils/dsu.hpp>` в environment/map.cpp:4 (в теле map.cpp ни одного использования DSU — проверено чтением) и упоминание в readme/tooling/code_layout.md:118. Удалить: dsu.hpp, dsu.cpp, include в map.cpp (координация с зоной environment — 1 строка их файла), строку в code_layout.md. CMake — GLOB, правок не нужно.

### D2 — безаргументные `use_straple_planner()` / `use_straple_scheduler()`
Декларации shared_env_bridge.hpp:54-55, определения shared_env_bridge.cpp:919-940. Grep по src/, solution/, tools/, tests/, inc/, scripts/, python/: 0 колл-сайтов (живые — только env-версии из MAPFPlanner.cpp:33,63 и TaskScheduler.cpp:34,72). Комментарий «оставлены для обратной совместимости» (hpp:48-50) — совместимости не с кем. Удалить обе пары + подрезать комментарий.

### D3 — мёртвый операнд `target_1based == 0` (shared_env_bridge.cpp:782)
Доказательство в «Багах». Удалить операнд.

### Не мёртвое (проверено, не трогать)
- `install_signal_backtrace()` — внешних вызовов нет, но вызывается конструктором того же TU (:189-191); публичная декларация полезна для не-ELF платформ. Оставить.
- `log_curr_vs_system_if_debug` — 1 живой вызов (planner_dispatch.cpp:1917).
- `head_conflict_guard`/`head_on_f_deadlock`, `Matrix`, `split`, `launch_threads`, `Randomizer`, `Timer` — живые (юзеры в карте); мёртвые методы Matrix/Randomizer/Timer уже сняты в PASS 2 cleanup_audit.

---

## Перф

### P1 (главное) — `temp_grid_from_shared_env`: диск-раундтрип на каждый plan-call
bridge_action_convert.cpp:54-81: `std::random_device` (открытие /dev/urandom) + mt19937 + запись rows×cols байт во временный `.map` + `Grid(path)` (повторный парс с диска) + unlink — **на каждый вызов**. Вызовы: planner_dispatch.cpp:663 — внутри `plan_paths_epibt_family`, т.е. **флагманский путь, каждый plan-call** (~2000 раз на 10k тиков при boundary 5); ещё :254 (tfog) и :504 (causal). На fulfill ~70КБ I/O + парс на вызов. Плюс возврат `Grid` ПО ЗНАЧЕНИЮ → копия `vector<int> map` у call-site.

Карта статична за процесс (env->map/rows/cols фиксируются в BaseSystem::initialize до потоков). Фикс: `Grid &cached_grid_from_shared_env(env)` — `static Grid` + `std::once_flag` (первый вызов строит через тот же файл-трюк → содержимое Grid байт-в-байт), call-sites берут ссылку. `ActionModelWithRotate` (inc/ActionModel.h:14) хранит `Grid&` — static-кэш живёт дольше модели, ок; модель по-прежнему конструируется на каждый вызов (4 int'а — дёшево, её step-стейт должен быть свежим). `Grid` имеет ТОЛЬКО файловый конструктор (inc/Grid.h:9, unmodifiable) — прямое построение без диска невозможно, поэтому «однажды через файл» — корректный минимум. Правка: bridge_action_convert.cpp + 3 call-site'а в planner_dispatch.cpp (координация с зоной planner-core).

### P2 — `std::cerr` unitbuf в `log::emit`
log.hpp:113-123: строка собирается серией `operator<<` прямо в `std::cerr`, который по стандарту unitbuf → флаш после каждого `<<` (десяток syscalls на строку) + перемешивание кусков строк из разных потоков (STEP-worker/scheduler-worker/main логируют конкурентно). Фикс: собрать в `std::ostringstream`, вывести одним `<<`. Влияет только на сборки с логами (benchmark.py); submission (LORR_LOG_LEVEL=0) не компилирует emit вовсе.

### P3 — аллокации в `apply_head_conflict_guard`
head_conflict_guard.hpp:120-156: две `unordered_map` на каждый тик. Вызывается 1-2 раза на тик (не per-agent) → микроскопично; **не трогать** в этом PR (тюненый guard).

### Границы виртуализации (инвариант зоны)
Вся зона живёт на границе «раз-несколько вызовов на тик» — фабрично-виртуальная перестройка планеров/шедулеров зону не замедлит. НЕ виртуализировать: `fill_robots_from_roll` / `clamp_cell_index` / конвертеры actions (O(N) циклы внутри тика — оставить свободными функциями), `apply_head_conflict_guard`, `launch_threads` (шаблон — не превращать в std::function), `Matrix<T>` (горячие used_pos/used_edge EPIBTX), `LORR_STAT`/`StatCounter` (обязаны оставаться compile-time).

---

## Устаревшие комментарии (код — источник истины)

| Где | Что лжёт | Чем заменить |
|---|---|---|
| CMakeLists.txt:42-45 | `LORR_PLANNER = DEFAULT \| PIBT \| ... \| EPIBTX_LNS` (9 значений), `LORR_SCHEDULER = DEFAULT \| GREEDY` | реальные оси — 30+ планеров / 10+ шедулеров; сослаться на info.hpp/config.hpp |
| CMakeLists.txt:55-58 | «switch по PlannerType в ensure_backend / plan_paths_impl / plan_paths_epibt_family» в shared_env_bridge.cpp | plan_paths_impl/plan_paths_epibt_family — в planner_dispatch.cpp:1857/646; schedule_impl — в scheduler_dispatch.cpp |
| shared_env_bridge.hpp:16-18 | «The heavy lifting (switch tables over PlannerType) lives in shared_env_bridge.cpp» | живёт в planner_dispatch.cpp / scheduler_dispatch.cpp |
| shared_env_bridge.hpp:84-88 | «числа: epibt depth/revisit/micro_cap» | `micro_cap` удалён из config (cleanup PASS 2) |
| shared_env_bridge_internal.hpp:128-129 | «step_stretch_budget_ms определён в executor_dispatch.cpp» | определён в scheduler_dispatch.cpp:653 |
| shared_env_bridge.cpp:801-810 | «backend_ready по каким-то причинам не блокирует» | причина — гонка (R1); после фикса переписать |
| environment_series.hpp:4-5, 89 | «сколько разных клеток занято», «одно множество для distinct-клеток» | в коде нет distinct-cells — файл зоны environment, передать им |

---

## План рефакторинга (шаги)

Каждый шаг — компилируемый по построению (сигнатуры сверены грепом), проверка — run_remote.sh после волны.

1. **Мёртвый код + stale-комментарии** (risk: low). Удалить dsu.{hpp,cpp} + include в environment/map.cpp:4 (координация environment) + строку в readme/tooling/code_layout.md; удалить `use_straple_planner()`/`use_straple_scheduler()` (hpp:54-55, cpp:919-940); мёртвый операнд `== 0` (cpp:782); все строки таблицы комментариев. CMake не меняется (utils = GLOB). Файлы: utils/dsu.hpp (del), utils/dsu.cpp (del), bridge/shared_env_bridge.{hpp,cpp}, bridge/shared_env_bridge_internal.hpp, CMakeLists.txt (только комментарии), solution/src/environment/map.cpp (1 строка), solution/readme/tooling/code_layout.md.
2. **Фикс гонки init (R1) + atomics** (risk: medium — init-путь флагмана, но семантика «ждать готовности» строго безопаснее «проскочить»). ensure_backend: `std::once_flag` вокруг тела (после bootstrap_map_type); `backend_ready`, `backend_straple_stub` → `std::atomic<bool>`; удалить `init_called`; переписать комментарии. Файлы: bridge/shared_env_bridge.cpp, bridge/shared_env_bridge_internal.hpp (тип extern). Читатели extern'а (planner_dispatch.cpp:1892, scheduler_dispatch.cpp:682) синтаксически не меняются — уведомить зоны.
3. **Magic-static фиксы (R3) + прогрев backtrace (R5) + static для print_assert_backtrace_stderr (C1)** (risk: low). Файлы: bridge/bridge_state_convert.cpp, bridge/bridge_action_convert.cpp, bridge/bridge_logging.cpp, bridge/signal_backtrace.cpp, utils/assert.cpp.
4. **Кэш Grid (P1)** (risk: medium — флагманский путь; поведение байт-в-байт, требует compile+smoke). `temp_grid_from_shared_env` → `Grid &cached_grid_from_shared_env(...)`; 3 call-site'а в planner_dispatch.cpp на ссылку (координация planner-core). Файлы: bridge/bridge_action_convert.cpp, bridge/shared_env_bridge_internal.hpp, solution/src/planner/planner_dispatch.cpp.
5. **Include-гигиена bridge (C3)** (risk: low-medium — только компилятор подтвердит транзитивку; отдельный коммит). Снять неиспользуемые планерные/std include во всех 4 bridge-.cpp (в shared_env_bridge.cpp оставить `planner/epibt/operations.hpp`); C6-хелпер — опционально.
6. **Распил internal.hpp по контрактам** (risk: medium; ПОСЛЕ фиксации контрактов). `plan_paths_impl` → planner_dispatch.hpp; `schedule_impl`/`prepare_robots_and_task_pool`/`build_straple_task_pool`/`async_scheduler_wait_ready`/`step_stretch_budget_ms` → scheduler.hpp (или scheduler_dispatch.hpp); `planner_is_epibt_family`/`planner_is_msepibtx_family` → environment/info.{hpp,cpp}. internal.hpp остаётся: конвертеры, clamp, task-cache, ensure_backend, sync_hm_targets, compute_min_plan_steps, env_flag. Новых bridge-.cpp нет → CMake не трогается; если появятся — CMakeLists.txt:244-247 (явный список!).
7. **env-хелпер единый (R4/C4)** (risk: low). `utils/env.hpp` (header-only) либо место от зоны params; bridge env_flag → делегат.
8. **series_sink (C2), опционально** (risk: low; координация environment/executor/scheduler + motion_metrics.cpp).
9. **log.hpp emit через ostringstream (P2), опционально** (risk: low; влияет только на не-submission сборки).

Переименований публичных символов, затрагивающих tests/tools/scripts, план НЕ содержит (проверено: tools/epibtx_replay.cpp и tests/* пользуются utils-символами через неизменяемые заголовки; удаляемые символы имеют 0 внешних ссылок).

---

## Требования к общим контрактам

1. **info.hpp (contracts/params)**: принять `planner_is_epibt_family(PlannerType)` и `planner_is_msepibtx_family(PlannerType)` как свойства оси (в X-macro/таблицу описателя, если вводится) — bridge перестаёт объявлять семейные предикаты. Сигнатуры сохранить (25+ call-sites в трёх зонах).
2. **База Planner (planner_dispatch.hpp)**: место декларации `plan_paths_impl` (или преемника через фабрику). Если фабрика даст `Planner::initialize_backend()`-hook — bridge готов звать его из ensure_backend вместо `init_operations()`-гейта; иначе остаётся п.1.
3. **scheduler.hpp**: забрать декларации `schedule_impl`, `prepare_robots_and_task_pool`, `build_straple_task_pool`, `async_scheduler_wait_ready`, `step_stretch_budget_ms` (определения уже в scheduler_dispatch.cpp).
4. **config (params)**: (а) письменный контракт «после init-фазы config read-only» (см. R2); (б) судьба bridge-локальных функциональных env (`LORR_STRAPLE_DELAY_PREFIX_TICKS`, `LORR_STRAPLE_AGENT_SIZE`, `LORR_LOAD_GG`, `LORR_LOAD_PRIORITY_FIELD`, `LORR_HM_CONGESTION_LOAD`, `LORR_STRAPLE_MAP_TYPE`, `LORR_TEST_OVERRIDES`, `LORR_STRAPLE_HM_FORCE_STUB`) — кандидаты на переезд в config.hpp/kDefaults; чисто-отладочные (`LORR_STRAPLE_DEBUG_STATE`, `LORR_STRAPLE_BRIDGE_GEO_*`, `LORR_STRAPLE_WAIT_REPLACE_STATS`, `LORR_STRAPLE_STATE_CLAMP_LOG`) — оставить локально через единый env-хелпер.
5. **environment/info.cpp**: для R2 — хранение `get_test_type()` (и, возможно, `get_map_type()`) сделать атомарным; согласовать API (колл-сайты присваивания — shared_env_bridge.cpp:241,245,249,252,868).
6. **Никаких новых виртуальных вызовов внутри O(N)-конвертеров bridge** — конвертеры остаются свободными функциями; виртуализация только на границе get/get_impl (согласуется с charter §2).
