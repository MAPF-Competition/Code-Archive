# CHARTER рефакторинга (ФИНАЛ) — обязателен для всех имплементеров

Ветка: `refactor-1/oop-hierarchy-and-params`. Дата: 2026-07-02. C++ стандарт: **C++20**.
Сборка/тесты в сессии НЕДОСТУПНЫ → каждый шаг «компилируем по построению»: сигнатуры
сверяются grep'ом по всему репо, любое переименование сопровождается обновлением ВСЕХ
call-sites в файлах своей зоны + записью в notes, если call-site чужой.

## 0. Железные правила для каждого имплементера

1. НИКАКОЙ сборки/запуска (cmake/make/compile.sh/бинарники/benchmark.py/run_remote.sh).
2. **CMakeLists.txt НЕ ПРАВИТЬ** — все нужные правки записать в notes-файл
   (`refactor_history/2026-07-02_oop_refactor/impl_<zone>.md`, секция «CMake»).
3. Unmodifiable-файлы не трогать: default_planner/*, python/common/*, все src/*.cpp и
   inc/*.h из Evaluation_Environment.md. Кастомные (можно): src/motion_metrics.cpp,
   src/heatmap.cpp.
4. Чужие файлы — только читать. Своя зона — списком ниже. Общие файлы имеют ровно
   одного владельца.
5. Существующие RU-комментарии сохранять/чинить (не удалять массово); правь те, что
   помечены как лгущие. Новые комментарии — только там, где код не может объяснить себя.
6. Стиль: скобки `{}` всегда, if/else многострочно, const-корректность, развёрнутые имена.
7. Поведение всех живых конфигураций — **байт-в-байт**, кроме явно перечисленных
   багфиксов (§5). Перф-инвариант: НИКАКОЙ новой виртуализации в per-agent/per-op путях
   (build_impl, get_used, add/remove_path, validate_path, HM/DHM/heatmap/Graph::get*,
   конвертеры bridge, add/remove в LNS-циклах шедулеров). Виртуальная граница — только
   get_impl / process_new_plan / next_command / initialize (раз-несколько на тик).
8. Новые runtime-knobs — ТОЛЬКО через config.hpp+build_from_env (никаких новых getenv).
9. Каждый агент в конце пишет `impl_<zone>.md`: что сделано, отклонения от charter,
   CMake-правки, чужие call-sites, требующие внимания.
10. Перед правкой прочитай СВОЙ `analysis_<zone>.md` целиком — там file:line все находки.

## 1. Удаления (решение принято, выполняем)

### 1.1 PlannerType-значения (12) и их файлы
| Что | Файлы | Причина |
|---|---|---|
| EPIBTX_TICK, EPIBTX_TICK_LNS, EPIBTX_TICK_MICRO | solution/src/planner/epibtx_tick/* (6 файлов) | устаревший форк; семантика есть в EPIBTX reservation_mode==1; бенчи отрицательные |
| MSEPIBTX_TICK, MSEPIBTX_TICK_LNS | msepibtx/msepibtx_tick.{hpp,cpp}, msepibtx_tick_lns.{hpp,cpp} | полный форк с отставшим скорингом + открытый SIGSEGV |
| PMSEPIBTX_LNS4..LNS9 (6 шт.) | msepibtx/pmsepibtx_lns4..9.{hpp,cpp} (12), msepibtx/msepibtx_lns_allsteps.{hpp,cpp} (движок LNS9) | мёртвые эксперименты; LNS7 — документированная катастрофа; LNS9 — WAIT-префикс-баг |
| TICK_OPPOOL | solution/src/planner/tick_oppool/* | 75%-клон TICK_DIJKSTRA |

Синхронно удаляются: их dispatch-адаптеры (planner-core), enum-значения + строки
таблиц (params), ветки run_micro_solver для TICK_OPPOOL (executor), упоминания в
planner_is_msepibtx_family (params/bridge), списки benchmark.py (bench-py).

### 1.2 Прочий мёртвый код
- utils/dsu.{hpp,cpp} (владелец utils-bridge) + stale `#include <utils/dsu.hpp>` в
  environment/map.cpp (владелец environment).
- run_planner_horizon (planner_dispatch.{hpp,cpp}).
- TaskPool-генератор (gen_const_next_task, operator>>), Robots::operator>>,
  GuidanceMap-рудименты (set_room/set_maze/load_guidance_file/operator<<, пустые set_*).
- use_straple_planner()/use_straple_scheduler() безаргументные.
- get_score() у LnsScheduler/Lns2Scheduler; анонимные kUnreachablePenalty ×2; LNS2
  destroy-машинерия (member destroy_size, stats, docstring) + config-ось destroy_max_iters.
- config: heuristic_matrix.threshold_gib (ручка мертва — init_hm выбирает по MapType).
- executor: exec::Executor::threads_ (+ ctor-параметр), 4 мёртвых mcp-override
  (Rolling/Lookahead/Micro/PriorityTpg; mcp в базе → non-pure c FAILED_ASSERT).
- TrafficFlow::tail_to_goal_ref(); мёртвый пакет causal_pibt (Int2, max_q, pqueue_min_f,
  re_f/re_jam/equal_search_node, HNode-хвосты, MemoryPool-хвосты, TrajLNS::soc,
  PIBT::get_desires, параметр updated frank_wolfe); тавтологичный ASSERT epibt.cpp:319;
  мёртвые parallel_solve/get_lns_steps по списку analysis_planner_core.

### 1.3 ЧИСЛОВЫЕ значения enum PlannerType ПИНИМ
`static_cast<int>(PlannerType)` сериализуется в out.json/CSV. При удалении значений
оставшиеся получают ЯВНЫЕ `= N` со СТАРЫМИ ординалами (params, через X-macro с явным
значением). Дырки в нумерации — норм.

## 2. Замороженные кросс-зонные контракты (сигнатуры — дословно)

### 2.1 Planner (владелец заголовка: planner-core)
```cpp
// planner_dispatch.hpp
struct Planner::Request {
    Robots &robots;
    TimePoint end_time;
    const std::vector<uint32_t> &seed;
    uint32_t min_plan_steps;
    int tick;
    SharedEnvironment *shared_env = nullptr;   // ДОБАВЛЯЕТСЯ ПОСЛЕДНИМ (aggregate-init совместимость)
};
class Planner {  explicit Planner(bool persistent = false);  /* set_persistent() УДАЛЯЕТСЯ */ };
[[nodiscard]] const Planner &get_planner(PlannerType);            // только stateless-типы; CAUSAL/TFOG → FAILED_ASSERT
[[nodiscard]] std::unique_ptr<Planner> make_planner(PlannerType); // ВСЕ живые типы, настоящий подкласс, БЕЗ делегации
void plan_paths_impl(int time_limit_ms, Plan &plan, SharedEnvironment *env); // декларация переезжает сюда из bridge internal.hpp
const PlannerDispatchMetrics &active_planner_metrics();           // сигнатура НЕ меняется (читает src/motion_metrics.cpp:1323)
```
- FreshDelegatingPlanner удалить. Метрики: static per-type аккумулятор под mutex
  (паттерн scheduler_metrics), get() пишет туда; instance-локальные metrics_ убрать.
  Комментарий «stateless, thread-safe» переписать честно.
- 22 тривиальных адаптера → шаблон `FreshSolverPlanner<Solver, SolvePolicy>` + using-алиасы.
- 5×(*_persistent_round + *PersistentState) → один шаблон (~80 LOC) внутри
  соответствующих подклассов; diag-заполнение — через существующий fill_family_diag.

### 2.2 PIBT/TFOG адаптеры (владелец классов: planner-pibt; фабричные строки: planner-core)
Новые файлы (создаёт planner-pibt, содержимое = перенос plan_paths_causal /
plan_paths_tfog_* / tfog_epibt_generic / fill_causal_env_from_shared из planner_dispatch.cpp
+ файловые глобалы g_causal_*, g_tfog_* становятся членами):
```cpp
// solution/src/planner/causal_pibt/causal_planner_adapter.hpp  (+ .cpp)
namespace straple::bridge::detail::planners {
class CausalPibt final : public Planner {
public:
    explicit CausalPibt(bool with_traffic_flow, bool persistent = false);
protected:
    Result get_impl(const Request &request) const override;   // требует request.shared_env != nullptr
};
}
// solution/src/planner/tfog_pibt/tfog_planner_adapter.hpp  (+ .cpp)
class TfogPibt   final : public Planner { explicit TfogPibt(bool persistent = false); ... };
class TfogEpibt  final : public Planner { explicit TfogEpibt(bool persistent = false); ... };
class TfogEpibtx final : public Planner { explicit TfogEpibtx(bool persistent = false); ... };
```
planner-core: удаляет эти функции/глобалы из planner_dispatch.cpp, в make_planner
инстанцирует адаптеры, в plan_paths_impl вызывает через них (if-chain 1930-1937 умирает).
CausalPIBT::plan НЕ ветвится по get_config().planner.type — вариант PIBT_TF задаётся
ctor-флагом with_traffic_flow.

### 2.3 Scheduler (владелец: scheduler)
- `Request::congestion_owner` → переименовать в `exclusive_state_owner` (семантика —
  эксклюзивный владелец процесс-глобального stateful; call-sites только в scheduler_dispatch.cpp).
  Комментарии про «main-поток при submit» починить: submit идёт на LoRR planner-потоке.
- SchedulerDiagStats переезжает scheduler.hpp → scheduler_metrics.hpp (композиция вместо
  тройного дублирования схемы).
- `active_scheduler_metrics()` → возврат КОПИИ по значению под scheduler_metrics_mutex;
  call-site src/motion_metrics.cpp:1345 обновляет scheduler-зона (файл кастомный, можно).
- Декларации schedule_impl, prepare_robots_and_task_pool, build_straple_task_pool,
  async_scheduler_wait_ready, step_stretch_budget_ms переезжают из bridge internal.hpp
  в scheduler.hpp (scheduler добавляет; utils-bridge удаляет у себя).
- НЕ делать в этом PR: унификацию update() через новые хуки (high-risk без компилятора)
  — зафиксировать TODO в notes. Перф-буферы (used_task и т.п.) — тоже TODO (нужен replay-diff).

### 2.4 Executor (владелец: executor)
```cpp
// executor.hpp
class Executor { Executor(); virtual ~Executor(); /* threads_ и ctor-параметр УДАЛЕНЫ */ 
    virtual bool mcp(...) { FAILED_ASSERT(...); return false; }  // non-pure; переопределяет только SmartExecutor
};
[[nodiscard]] std::unique_ptr<Executor> make_executor(ExecutorType type);
```
- SMART_CHAIN/ADAPT/BEST — различия через SmartPolicyConfig в ctor (как RollingExecutor),
  НЕ через чтение get_config().executor.type внутри класса.
- executor_dispatch.cpp (4800 строк) разрезать на TU: heatmap_collector.cpp,
  micro_solver.cpp, step_mode_driver.{hpp,cpp} (класс StepModeDriver вместо ~10
  file-глобалов), exec_diag.cpp, остаток executor_dispatch.cpp. ЧИСТЫЙ ПЕРЕНОС кода
  (кроме багфиксов §5); новые файлы → в notes для CMake (explicit list!).
- Единый предикат planner_runs_full_budget(PlannerType) вместо зеркала
  async_step_lns_enabled_here ↔ make_planner-switch (место: async_step_planner.hpp).
- epibtx_series.hpp остаётся в executor/ (перенос в planner/ — follow-up, НЕ сейчас).

### 2.5 MovementHeatmap (владелец: environment; потребители: scheduler, executor)
```cpp
// movement_heatmap.hpp — мьютекс НЕ член класса (класс должен оставаться копируемым),
// а file-local в movement_heatmap.cpp, оба метода его берут:
void publish();                                  // как раньше + под publish-mutex
[[nodiscard]] MovementHeatmap clone_published() const; // копия published-состояния под тем же mutex; write-буфер badness_ в клоне пуст
```
scheduler_dispatch: `pending_heatmap_ = get_movement_heatmap().clone_published();`
executor (PlannerMode::DEFAULT): publish() перенести с per-tick main-потока в
межраундовое окно process_new_plan (см. §5-Б2exec).

### 2.6 utils/env.hpp (владелец: utils-bridge; потребитель: environment)
```cpp
namespace straple {
[[nodiscard]] bool env_bool(const char *name, bool fallback);
[[nodiscard]] uint32_t env_u32(const char *name, uint32_t fallback);
[[nodiscard]] int env_int(const char *name, int fallback);
[[nodiscard]] double env_double(const char *name, double fallback);
}
```
bridge env_flag → делегат env_bool (семантика: "0"/"false"/"f"/"n"/"no" (без регистра) →
false; пусто/не задан → fallback). environment заменяет свои env_u32/env_double клоны.

### 2.7 Grid-кэш (владелец: utils-bridge; потребители: planner-core, planner-pibt)
```cpp
// shared_env_bridge_internal.hpp
[[nodiscard]] const Grid &cached_grid_from_shared_env(SharedEnvironment *env); // once-построение, без диска на повторных вызовах
```
temp_grid_from_shared_env удаляется; call-sites (planner_dispatch.cpp:663 — planner-core;
причал/tfog пути — уезжают в адаптеры planner-pibt) биндят `const Grid &`.

### 2.8 info/config (владелец: params-cpp)
- X-macro `solution/src/environment/info_axes.def`; enum'ы с ЯВНЫМИ значениями;
  to_string NUM-safe (idx >= NUM → "NUM"); публичные сигнатуры `*_to_string(T)->std::string`
  / `string_to_*(const std::string&)->T` сохраняются; OpWeightAggType/TrafficMode
  переезжают в общий механизм (из config.hpp удаляются их операторы/конвертеры).
- Семейные предикаты становятся свойством оси: `planner_is_epibt_family(PlannerType)`,
  `planner_is_msepibtx_family(PlannerType)` объявлены в info.hpp, определены в info.cpp
  (актуальный список БЕЗ удалённых типов; PMSEPIBTX_LNS/LNS2/LNS3 включены в msepibtx-family).
  Старые определения в shared_env_bridge.cpp удаляет utils-bridge.
- config: kDefaults (~810 строк) → config.cpp; + поле scheduler.topk.anytime_hungarian
  (bool, default true, env LORR_SCHED_ANYTIME_HUNGARIAN — read-side меняет scheduler);
  − destroy_max_iters; − threshold_gib; collide_stuck_thr → parse_nonneg; дедуп parse_*
  + ERANGE/UINT32_MAX range-check; parse_enum_env: env задан, но невалиден → FAILED_ASSERT
  (активен только под LORR_ENABLE_ASSERT; тексты остальных логов байт-в-байт);
  build_from_env валидация: planner.mode != DEFAULT при type ∈ {CAUSAL_PIBT, PIBT_TF,
  TFOG_PIBT, TFOG_EPIBT, TFOG_EPIBTX} → FAILED_ASSERT (молчаливый пустой план — ловушка);
  dump_config дополнить по списку Ш-10; env_registry.md сгенерить (Ш-8).
- Мутации config после init: только существующая тройка set_* под init-mutex ДО старта
  фоновых потоков — зафиксировано комментарием-контрактом в config.hpp.

### 2.9 benchmark.py (владелец: bench-py)
- `--gg` алиас к `--guidances`; `--planner-modes` (LORR_PLANNER_MODE: DEFAULT/STEP/
  SYNC_STEP/TICK) и `--scheduler-modes` (LORR_SCHEDULER_MODE: DEFAULT/BACKGROUND) —
  env-sweep-sugar по образцу --priority-fields.
- Выпилить ось --micro-planners целиком (+ LORR_MICRO_PLANNER, ALL_MICRO_PLANNERS,
  столбец матрицы; проверить CSV-читателей внутри benchmark.py).
- ALL_PLANNERS/EPIBT_FAMILY_PLANNERS/ENV_KEY_ALIASES синхронизировать 1:1 с ФИНАЛЬНЫМ
  PlannerType (после удалений §1.1): убрать EPIBT2..37/EPIBTX5..37, EPIBT15-механику
  (синтаксис NAME(d,λ,decay), hm_env), мёртвые ключи алиасов.
- --dhm ENABLE: перестать хардкодить λ=6/3 (ENABLE = не ставить env; kDefaults уже 6/3).
- Help-фиксы: LORR_SCHEDULER_TYPE→LORR_SCHEDULER, реклама EPIBT2/EPIBT15, PROGRAM
  «зарезервирован» (он живой). Доки benchmark_scripts.md/run_remote.md — тоже bench-py
  (кроме run_remote.sh:23-28 — тоже bench-py, это скрипт, не CMake).

## 3. Файловая собственность (НЕ пересекается)

| Зона | Файлы (владение = право писать) |
|---|---|
| planner-core | solution/src/planner/planner_dispatch.{hpp,cpp}, planner_metrics.hpp; planner/epibt/**, epibtx/**, epibtx2/**, epibtx2_lns/**, epibtx4/**, epibtx_astar/**, epibtx_lns/**, epibtx_micro/**, epibtx_snapshot/**; УДАЛЯЕТ epibtx_tick/**; tools/epibtx_replay.cpp (только если менял его символы) |
| planner-clones | solution/src/planner/msepibtx/** (вкл. удаления §1.1 и новый pmsepibtx_portfolio.{hpp,cpp}), pepibtx/**, tick_dijkstra/**, УДАЛЯЕТ tick_oppool/**, traffic_flow/** |
| planner-pibt | solution/src/planner/pibt/**, causal_pibt/** (+ новый causal_planner_adapter.{hpp,cpp}), tfog_pibt/** (+ новый tfog_planner_adapter.{hpp,cpp}) |
| scheduler | solution/src/scheduler/** (+ новый hungarian/hungarian_solver.{hpp,cpp}), src/motion_metrics.cpp |
| executor | solution/src/executor/** (+ новые TU разрезки) |
| environment | solution/src/environment/** КРОМЕ info.{hpp,cpp} (+ новые grid_bfs.hpp, gg_builders.{hpp,cpp}, gg_builder_warehouse.cpp, heuristic_matrix_diagnostics.cpp); tests/heuristic_matrix_*.cpp (только чинить свои call-sites) |
| utils-bridge | solution/src/utils/** КРОМЕ config.{hpp,cpp} (+ новый env.hpp; удаляет dsu.*), solution/src/bridge/** |
| params-cpp | solution/src/utils/config.{hpp,cpp}, solution/src/environment/info.{hpp,cpp} (+ новый info_axes.def), solution/readme/tooling/env_registry.md |
| bench-py | scripts/benchmark.py, scripts/run_remote.sh (только стейл-инструкции), solution/readme/tooling/{benchmark_scripts,run_remote}.md |
| оркестратор (после волны) | CMakeLists.txt, финальные doc-фиксы, коммит |

Правки .md-доков подсистемы — владелец соответствующей зоны (scheduler → readme/scheduler/…, и т.д.).

## 4. Согласованные «двусторонние» правки (обе стороны следуют charter, не дереву)

1. plan_paths_impl decl: planner-core ДОБАВЛЯЕТ в planner_dispatch.hpp; utils-bridge
   УДАЛЯЕТ из internal.hpp (include planner_dispatch.hpp там, где decl использовался).
2. scheduler-деклы: scheduler добавляет в scheduler.hpp; utils-bridge удаляет из internal.hpp.
3. planner_is_*_family: params-cpp определяет в info.cpp; utils-bridge удаляет
   определения из shared_env_bridge.cpp (декларации из internal.hpp тоже).
4. cached_grid_from_shared_env: utils-bridge реализует+декларирует; planner-core и
   planner-pibt используют (temp_grid_from_shared_env исчезает).
5. clone_published: environment реализует; scheduler/executor используют.
6. anytime_hungarian: params-cpp добавляет поле+parse; scheduler заменяет getenv-чтение.
7. destroy_max_iters: params-cpp удаляет из config; scheduler удаляет member/stats-следы.
8. env.hpp: utils-bridge создаёт; environment переводит свои env_u32/env_double.
9. Адаптеры CAUSAL/TFOG: planner-pibt создаёт классы (§2.2); planner-core вписывает в
   фабрику и удаляет старые free-функции из dispatch.
10. Enum-удаления §1.1: params-cpp правит info.*; planner-core/planner-clones/executor
    удаляют файлы/адаптеры/ветки; bench-py правит списки.

## 5. Разрешённые изменения поведения (ЗАКРЫТЫЙ список багфиксов)

- Б-init: std::call_once в ensure_backend/init_from_shared_env + atomic backend_ready
  (+init_called удалить); эагерный touch синглтонов (movement_heatmap, dynamic_gg,
  dynamic_hm, partition_dynamic_hm, scheduler_dynamic_hm, traffic_flow, epibtx_tflow)
  в хвосте ensure_backend против shutdown-UAF. [utils-bridge]
- Б-tick: epibtx_persistent_round штампует g_epibtx_debug_tick (1 строка) + комментарий
  congestion-гейта в epibtx_solve.cpp:323 починить; commit g_epibtx_congestion вынести
  из solve() на однопоточную границу persistent_round. [planner-core]
- Б-DHM-hoist: get_row-handle раз на (r,target) в epibtx_score/init_smart_dist_dp —
  значения байт-идентичны. [planner-core]
- Б-heatmap: publish под mutex + clone_published (§2.5); publish в PlannerMode::DEFAULT
  из per-tick next_command → в process_new_plan. [environment, scheduler, executor]
- Б-offpath: off_path_cache_ из синглтона TrafficFlow → per-solver (приём как в
  epibtx.cpp:1391 tflow_off_path_cache_). [planner-clones]
- Б-deadlock-state: static DeadlockForceState в msepibtx → член инстанса. [planner-clones]
- Б-steptrace: тайминги LORR_STEP_TRACE печатать ПОСЛЕ заполнения (reset-before-print). [executor]
- Б-diag-null: exec_diag_update при g_simulator_staged_ptr==nullptr (DEFAULT) не считает
  всё как empty_staged. [executor]
- Б-bounds: predict_next_loc_helper — bounds-check как в forward_dest_cell. [executor]
- Б-spin: пейсинг-цикл → cv-wait (AsyncStepPlanner::wait_not_running_until); tools.hpp
  launch_threads(1) → inline-исполнение. [executor; tools.hpp — utils-bridge]
- Б-sched-metrics: stats_ = {} в начале DpScheduler::get_impl; active_scheduler_metrics
  по значению под mutex. [scheduler]
- Б-lns-basis: LNS parallel P95 → (d−thr)-базис; LNS2 MULTI+MAKESPAN/P95 → громкий
  clamp/assert вместо тихого no-op. [scheduler]
- Б-ub-pibt: cmp_ по значению в pqueue, tie_breaker=0, placement-new/TrajLNS → RAII,
  MemoryPool utечка. [planner-pibt]
- Б-grid-cache: дисковый temp-Grid → once-кэш (§2.7). [utils-bridge]
- Б-env-bool: env_flag → единая семантика env_bool (§2.6). [utils-bridge]
- Б-fallback: planning_state недостижимый фолбэк — k_fallback вместо curr_states[0]. [utils-bridge]
- Б-backtrace: прогрев ::backtrace в конструкторе установщика хендлера; magic-static
  для трёх ленивых env-кэшей bridge. [utils-bridge]
- Б-env-strict: parse_enum_env FAILED_ASSERT на невалидное значение; валидация
  planner type/mode-несовместимости. [params-cpp]
- Б-latent-env: Position ASSERT(0<pos…), Lazy-fallback кламп до kInvalidDist-1,
  Graph ctor map→unordered_map+reserve (или two-pass). [environment]
- Б-py: строгая валидация списков планеров; --dhm ENABLE без хардкода λ. [bench-py]

Всё остальное — строго поведенчески нейтрально.

## 6. Что СОЗНАТЕЛЬНО отложено (в notes как follow-up, НЕ делать)
- Унификация DpScheduler::update() через новые хуки; перф-буферы шедулера.
- utils/background_worker.hpp (унификация 3 фоновых воркеров).
- utils/series_sink.hpp (4 series-заголовка).
- Перенос epibtx_series.hpp в planner/.
- Массовая миграция ~110 теневых env в config (только реестр env_registry.md).
- Bulk include-hygiene в bridge (только очевидно-мёртвые: список в analysis, каждое —
  после grep-подтверждения, сомнительные не трогать).
- Атомарность get_test_type/DCLP fast-path (benign; только починить комментарии).
- Консолидация causal_pibt→tfog_pibt и research-фиксы (deadline в A*, occupied-паритет)
  — под флаг+бенч в отдельном ресёрче.
