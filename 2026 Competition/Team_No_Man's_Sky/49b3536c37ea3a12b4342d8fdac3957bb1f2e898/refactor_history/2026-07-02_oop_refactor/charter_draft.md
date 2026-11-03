# Charter рефакторинга (ЧЕРНОВИК — дополняется после анализа зон)

Ветка: `refactor-1/oop-hierarchy-and-params`. Дата: 2026-07-02.
Ограничение сессии: сборка/тесты НЕДОСТУПНЫ (сервер занят) — верификация только
перекрёстным ревью; компиляционный smoke — отдельным прогоном позже.

## Инвариантные решения (не зависят от отчётов аналитиков)

### 1. Единый фабричный паттерн для трёх семейств
- `make_planner(PlannerType)` / `make_scheduler(SchedulerType, threads)` /
  `make_executor(ExecutorType, threads)` — каждая возвращает
  `std::unique_ptr<Base>` НАСТОЯЩЕГО подкласса. Никаких классов-делегатов.
- `FreshDelegatingPlanner` (planner_dispatch.cpp:1728) — устранить: make_planner
  возвращает реальный подкласс для ВСЕХ типов; различие persistent/fresh —
  внутреннее дело подкласса (persistent_ уже в базе).
- `XxxPersistentState` structs + свободные `*_persistent_round()` функции →
  состояние и логика переезжают в соответствующие подклассы Planner.
- `get_executor` (function-local static + switch) → тот же make_*-паттерн;
  персистентность инстанса — у владельца (dispatch хранит unique_ptr).

### 2. Границы виртуализации (перф-инвариант)
- Виртуальные вызовы только на границе «вызов на тик»: `get_impl`,
  `process_new_plan`, `next_command`, `initialize`, `mcp`.
- Внутри солверов (build/solve/score, per-agent/per-op циклы) — как сейчас:
  final-классы, CRTP/шаблоны, никакой новой виртуализации в горячих путях.
- Солверная иерархия (EPIBT→EPIBTX→...) и dispatch-иерархия (адаптеры Planner)
  — две разные иерархии, это осознанный паттерн: адаптер = граница тика,
  солвер = горячий код.

### 3. Параметризация
- Оси уже существуют: GraphGuidanceType/PriorityFieldType = {DISABLE, ENABLE,
  FILE, PROGRAM}; benchmark.py: --planners/--schedulers/--executors/--guidances/
  --priority-fields. Довести до полной матрицы: каждая ось = enum в info.hpp +
  `string_to_*`/`*_to_string` + env `LORR_*` + флаг benchmark.py (+ алиас --gg
  для --guidances). PlannerMode/SchedulerMode — тоже оси.
- Новые значения оси не должны требовать правки 4 файлов россыпью — единый
  описатель (X-macro или таблица) по решению зоны params.

### 4. Стиль и безопасность
- Существующие RU-комментарии — сохранять/чинить, не удалять массово.
- Unmodifiable-файлы не трогаем (Evaluation_Environment.md); поверхность —
  solution/src/**, scripts/benchmark.py, CMakeLists.txt (свои секции),
  кастомные src/{ExecutorRollingPolicy,RollingExecutor,heatmap,motion_metrics}.
- `LORR_HAS_STEP_PLANNER_EVENTS_SINK`-подобные compile-guards НЕ переводить в
  runtime-конфиг.
- Каждый шаг — компилируемый по построению (сигнатуры сверяются с call-sites
  грепом), т.к. реального компилятора в сессии нет.

## Зоны имплементации (файловая собственность — дополняется)
- contracts: planner_dispatch.hpp, scheduler.hpp, executor.hpp, info.{hpp,cpp},
  config.{hpp,cpp} — ПЕРВЫМ, один агент, до параллельной волны.
- Далее параллельно, непересекающиеся файлы (уточняется по отчётам):
  planner-core / planner-clones / planner-pibt / scheduler / executor /
  environment / utils+bridge / tooling(benchmark.py).

## Открытые вопросы (ответят отчёты)
- Судьба PMSEPIBTX_LNS2..9 и msepibtx-линейки: консолидация vs удаление мёртвых.
- Судьба epibtx_tick (память: старый форк, проигрывает), epibtx2/4/astar/snapshot.
- Судьба pibt/causal_pibt/tfog_pibt портов.
- Расщепление executor_dispatch.cpp (4800 строк) — карта разрезки.
- Список подтверждённых багов/гонок для фикса в этом же PR.
