# Анализ зоны «Planner core: dispatch + EPIBT/EPIBTX семейство»

Дата: 2026-07-02. Ветка `refactor-1/oop-hierarchy-and-params`. Аналитик read-only; сборки не было.
Стандарт: C++20 (CMakeLists.txt:4). Все утверждения проверены чтением кода + grep по всему репо.

Файлы зоны: `solution/src/planner/planner_dispatch.{hpp,cpp}`, `planner_metrics.hpp`,
`planner/epibt/**`, `planner/epibtx/**`, `planner/{epibtx2,epibtx2_lns,epibtx4,epibtx_astar,epibtx_lns,epibtx_micro,epibtx_snapshot,epibtx_tick}/**`;
контекст — `executor/epibtx_series.hpp`, `pepibtx/pepibtx_lns2.hpp`, `executor/async_step_planner.cpp`, `executor/executor_dispatch.cpp`.

---

## Карта архитектуры

Двухслойная конструкция; слои — **осознанно разные иерархии** (charter §2 это фиксирует):

### Слой 1 — dispatch (граница «один вызов на тик», виртуализация разрешена)
- База `straple::bridge::detail::Planner` (planner_dispatch.hpp:34-120): `get()` = inline
  timed-обёртка над `virtual get_impl()`, копит `PlannerDispatchMetrics` в `mutable metrics_`.
  `Request{robots, end_time, seed, min_plan_steps, tick}` / `Result{horizon, actions, has_horizon, diag_*}`.
  Флаг `persistent_` + `set_persistent()` — включается фабрикой make_planner.
- **33 адаптера** в `namespace planners` (planner_dispatch.cpp:1250-1722): по одному на PlannerType
  (+ `DefaultPlanner`, + анти-паттерн `FreshDelegatingPlanner`). 22 из них — тривиальные 8-строчники
  «сконструировать солвер → run_epibt_family_solver(lambda)». 8 EPIBTX-цепочки имеют вторую,
  persistent-ветку (`if (persistent_) return *_persistent_round(...)`).
- Фабрики:
  - `get_planner(pt)` — 33-кейсный switch function-local-static синглтонов (1742-1783), default → FAILED_ASSERT + DefaultPlanner.
  - `make_planner(pt)` — 8 явных кейсов EPIBTX-цепочки (owned + set_persistent) и `default → FreshDelegatingPlanner(pt)` (1785-1833).
  - `run_planner_horizon(...)` — **мёртвая** (0 вызовов по всему репо, см. «Мёртвый код»).
- Потребители: DEFAULT-режим — `plan_paths_impl` → `plan_paths_epibt_family(..., get_planner(pt))`
  (planner_dispatch.cpp:1938-1940, main-поток); STEP — `async_step_planner.cpp:705-720`
  (`worker_planner = make_planner(active_type)`, один воркер-поток); SYNC_STEP/TICK —
  `executor_dispatch.cpp:1124-1136` (function-local static `micro_planner = make_planner(pt)`, main-поток);
  метрики — `src/motion_metrics.cpp:1323` через `active_planner_metrics()` (читает СИНГЛТОН).
- Вне иерархии Planner: CAUSAL_PIBT/PIBT_TF/TFOG_PIBT/TFOG_EPIBT/TFOG_EPIBTX — свободные функции
  `plan_paths_causal/tfog_*` (165-512) на файловых глобалах `g_causal_env/g_causal_pibt/g_tfog_env/g_tfog_planner/g_*_started`
  (169-178, **внешняя линковка**, используются только этим TU). `active_planner_metrics` для них
  возвращает пустышку (1843-1855). MICRO/TICK-инстансация «настоящих» микро-планеров живёт не здесь,
  а в `executor_dispatch.cpp:899-1084` (явные case для EPIBTX_MICRO/PEPIBTX_MICRO_LNS/EPIBTX_TICK/EPIBTX_TICK_MICRO
  с per-tick inheritance-стейтом) — т.е. диспатч по PlannerType размазан на два файла.
- Persistent-механика — **вне классов**: 5 структур состояния + 5 почти идентичных свободных функций
  `*_persistent_round` (см. «Клоны»), адаптеры лишь делегируют в них, держа state как `mutable` член.

### Слой 2 — солверы (горячий код, виртуализация запрещена)
```
EPIBT (epibt/epibt.hpp:11)  --> EPIBT_LNS (наследник)      PEPIBT_LNS (композиция: портфель EPIBT_LNS, pepibt_lns.cpp:25-35)
EPIBTX (epibtx/epibtx.hpp:65) — НЕ наследник EPIBT, отдельный сильно разошедшийся форк
  |- EPIBTX_LNS (наследник; 3 ctor'а: plain / collide / shared-init)
  |    |- PEPIBTX_LNS2 (наследник; MT-движок overlay+commit; pepibtx/pepibtx_lns2.hpp:59) <- вне зоны, контекст
  |    |- EPIBTX2_LNS (наследник-однострочник: ctor-флаг collide_enabled, epibtx2_lns/epibtx2_lns.hpp:25)
  |- EPIBTX2 (однострочник: ctor-флаг collide_enabled, epibtx2/epibtx2.hpp:33)
  |- EPIBTX4 (override virtual build_candidates + enable_target_reservation, epibtx4/epibtx4.hpp:38)
  |- EPIBTX_AstarOps (override virtual build_candidates, epibtx_astar/epibtx_astar.hpp:44)
  |- EPIBTX_MICRO (seed-shift + try_apply_inherited + clone_state_from, epibtx_micro/epibtx_micro.hpp:28)
       |- EPIBTX_MICRO_LNS (клон try_build из EPIBTX_LNS, epibtx_micro/epibtx_micro_lns.hpp:21)
EPIBTX_TICK (epibtx_tick/epibtx_tick.hpp:41) — АВТОНОМНЫЙ СТАРЫЙ ФОРК (не наследник; vector<vector> вместо Matrix,
  старый objective без всех фич epibtx_score, без threads/StatCounter/multi-conflict/delay-handling)
  |- EPIBTX_TICK_LNS (наследник форка)
  |- EPIBTX_TICK_MICRO (наследник форка; методы — байт-клоны EPIBTX_MICRO)
```
- Механизм расширения EPIBTX — **правильный**: подклассы либо взводят ctor-флаг (`collide_enabled` →
  ветки в базе, epibtx.hpp:174-222), либо переопределяют единственный virtual hook
  `build_candidates(r)` (epibtx.hpp:462-464; вызывается один раз на вход в `build_impl`, не per-op)
  и `reset_candidate_cache()` (раз на solve из `solve_multipass`, epibtx_solve.cpp:548-579).
  Больше виртуалов в горячем пути нет.
- `EPIBTX(reservation_mode==1)` (config) — это ПОРТ per-tick модели EPIBTX_TICK внутрь живого EPIBTX
  (`for_each_tick_reservation`, epibtx.cpp:99-148 — зеркало `for_each_reservation` из epibtx_tick.cpp:128-203).
  Память проекта + BENCHMARK_BASELINES: tick-форк проигрывает не из-за резервации, а из-за отставания форка.
- Достижимость по PlannerType (grep enum + get_planner + бенчи): все 33 значения диспатчатся;
  реально гоняются (BENCHMARK_BASELINES.md) EPIBTX (флагман, 23 упоминания), EPIBTX_LNS, PEPIBTX(_LNS),
  epibtx_astar, epibtx2, epibtx_tick (negative), MSEPIBTX-линейка (чужая зона).

### Горячие пути (не трогать виртуализацией)
- `EPIBTX::build_impl/build_impl_collide/get_used/add_path/remove_path/get_smart_dist` — миллионы
  вызовов за тик; сейчас не-виртуальные, обход ресурсов через шаблонные
  `for_each_op_reservation`/`for_each_tick_reservation` с лямбдами (инлайнится). Оставить как есть.
- `get_smart_dist_IMPL` (epibtx_score.cpp:7-682) — вызывается N×|ops| на init; 20+ фич-веток, все
  гейтятся `lambda > 0` (default 0) → флагман байт-в-байт. Не виртуализировать.
- Единственный виртуал на горячем пути — `build_candidates` (раз на build_impl-вход). На persistent
  PEPIBTX_LNS2-инстансе через unique_ptr девиртуализация не гарантирована — это существующая
  осознанная цена (альтернатива — CRTP — сломала бы «over-capable base» паттерн persistent_round).
- Dispatch-слой: `Planner::get/get_impl` — 1 вызов на boundary; виртуальность безвредна.
- `fill_family_diag` — if-constexpr detection idiom (planner_dispatch.cpp:518-625), compile-time, ок.

### Потоковая модель (проверено)
Один Planner-инстанс всегда используется одним потоком: DEFAULT — main; STEP — единственный
worker (`async_step_planner.cpp:284-291`); SYNC_STEP/TICK — main (`executor_dispatch.cpp:1124`).
Параллелизм внутри солверов: `launch_threads` в init-фазах (диапазоны r непересекаются),
PEPIBTX_LNS2::solve_mt (overlay+commit-протокол), PEPIBT_LNS-портфель (thread-local Robots-копии).

---

## Нарушения наследования

1. **`FreshDelegatingPlanner` — ровно анти-паттерн «планер держит планер»**
   (planner_dispatch.cpp:1728-1736 + default-ветка make_planner:1830-1831). Owned-инстанс, чей
   `get_impl` зовёт `get_planner(planner_type_).get(request)` — т.е. get() поверх get() другого
   инстанса. Следствия: (а) двойной хронометраж (внешний get() меряет внутренний get() вместе с
   его овером); (б) раздвоенные метрики — внешний копит в свой `metrics_`, который никто не читает,
   внутренний — в синглтон, который читает `active_planner_metrics`; (в) сам смысл make_planner
   («build once») для не-EPIBTX типов фиктивен — каждый get() конструирует солвер заново внутри
   синглтона. Устранение: make_planner возвращает НАСТОЯЩИЙ подкласс для всех типов (см. план, шаг 4).

2. **Persistent-логика живёт вне подклассов**: 5 struct'ов `*PersistentState` + 5 свободных
   `*_persistent_round` (planner_dispatch.cpp:862-1242, 1383-1456), адаптеры делегируют в них.
   По духу цели №1 состояние и раунд должны быть членами подкласса (шаблонного) — сейчас это
   «класс делегирует свободной функции со своим же состоянием».

3. **Диспатч по PlannerType размазан**: главный switch в get_planner/make_planner, но
   MICRO/TICK-режимные варианты реализованы вторым switch'ем в `executor_dispatch.cpp:899-1084`
   (EPIBTX_MICRO/PEPIBTX_MICRO_LNS/EPIBTX_TICK/EPIBTX_TICK_MICRO + TICK_DIJKSTRA/TICK_OPPOOL),
   а адаптеры этих типов в planner_dispatch честно признаются «в main_planner-режиме ведёт себя
   как EPIBTX / = EPIBTX_LNS / = EPIBTX_TICK» (1498-1550) и запускают ЧУЖОЙ солвер. Идеал: у
   каждого типа один подкласс, который сам знает свой per-tick inheritance-стейт; минимум:
   зафиксировать в комментариях адаптеров ссылку на executor-ветку (частично есть).

4. **CAUSAL/TFOG-семейство вне иерархии** — if-цепочка в `plan_paths_impl` (1929-1943) + глобальный
   мутабельный стейт `g_causal_* / g_tfog_*` (169-178) с внешней линковкой (single-TU, проверено grep).
   В STEP/SYNC-режимах эти типы падают на FAILED_ASSERT синглтон-фабрики (executor_dispatch.cpp:1117
   это документирует). Кандидат: адаптеры-подклассы Planner c `has_horizon=false`-путём или явное
   объявление «только DEFAULT-режим» в info.hpp.

5. **Солверный слой**: EPIBTX не наследник EPIBT — исторический форк; сращивать НЕ предлагаю
   (разные модели ресурсов, флагман байт-в-байт дороже любой красоты). Зафиксировать как принятое
   решение. Настоящая аномалия — `EPIBTX_TICK`: полностью автономный устаревший форк, чей смысл
   (per-tick резервация) уже портирован в EPIBTX как `reservation_mode==1` (epibtx.cpp:99-148,
   1042-1048). Держать два несинхронных кода одной идеи — главный источник гнили в зоне.

---

## Баги

1. **[medium, conf 9] `epibtx_persistent_round` не штампует `g_epibtx_debug_tick`** —
   planner_dispatch.cpp:876-991: в отличие от ВСЕХ соседей (astar:1017, epibtx2:1099,
   epibtx2_lns:1180, epibtx4:1399) и raw-веток (1287/1330/1351/1370/1449) здесь нет
   `straple::g_epibtx_debug_tick = tick;`. STEP — режим флагмана, значит для
   EPIBTX/EPIBTX_LNS/PEPIBTX/PEPIBTX_LNS тик навсегда -1 (writer'ов больше нет — grep;
   `update_trace_active(g_epibtx_debug_tick)` в epibtx_solve.cpp:21 переприсваивает сам себя).
   Следствия: (а) LORR_EPIBTX_TRACE / LORR_EPIBTX_W_REASONS tick-диапазоны никогда не совпадают
   (w_reasons: tick_in_range = -1 >= 0 -> false, epibtx_build.cpp:670-673); (б) congestion-EMA
   (epibtx_solve.cpp:328-352) коммитится РОВНО ОДИН раз за процесс: первый solve видит -1 != -2 и
   коммитит, ставит last_commit_tick=-1, дальше -1==-1 навсегда — а комментарий 323-326 утверждает
   противоположное («каждый solve накапливает»); (в) heatmap stamp-gate — признанное ограничение
   (executor_dispatch.cpp:417, config.hpp:592). Все затронутые фичи default-off => флагман не задет;
   фикс — 1 строка `straple::g_epibtx_debug_tick = tick;` в начале epibtx_persistent_round,
   байт-в-байт для дефолтного конфига (переменная читается только default-off ветками и лог-строками).

2. **[low, conf 8] Ложный контракт потокобезопасности синглтонов**: комментарий
   planner_dispatch.hpp:25-27 «shared-синглтон … thread-safe (stateless)» — неправда: `get()` const,
   но мутирует `mutable metrics_` (hpp:92-102) без атомиков. Сегодня гонки нет (один поток на
   инстанс, проверено по всем трём режимам), но контракт в комментарии приглашает звать синглтон
   из нескольких потоков -> UB. При рефакторинге: либо честный комментарий, либо атомики/пер-инстанс.

3. **[low, conf 8] Латентные не-thread-safe file/function-static'и в солверах** (сработают, только
   если два солвера начнут solve() конкурентно — сейчас не бывает, проверено):
   `log_opsel_stats_if_enabled` cum-статики ×3 (epibt.cpp:34-40, epibtx_internal.hpp:233-239,
   epibtx_tick.cpp:39-45), `g_tflow_trace_*`/`g_tflow_demo_*` (epibtx_solve.cpp:8-17),
   `g_epibtx_congestion(+last_commit_tick)` (epibtx_internal.hpp:412-419), нон-атомарный
   init-паттерн `static bool inited=false; if(!inited){...}` (epibt.cpp:19-26, epibtx_tick.cpp:24-31,
   plan_stats.cpp:19-35), счётчики снапшота `dumped/last_bucket` (epibtx_snapshot.cpp:160-161).
   Для чистой объектной модели и будущих параллельных инстансов это враги №1 — перечислены для
   шага «per-instance state» (план, шаг 9).

4. **[info, conf 9] Тавтологичный ASSERT**: epibt.cpp:319 `ASSERT(operations == desires, 41, ...)` —
   `desires` инициализируется из `operations` (:246) и до ASSERT'а не мутируется -> всегда истина.

5. **[info, conf 7] Микро-неэффективность с запахом бага**: pepibt_lns.cpp:45-55 — результаты
   сортируются по score desc, после чего линейный проход всё равно ищет best (сорт не нужен ИЛИ
   проход не нужен); поведенчески корректно.

Замечание: багов-гонок в ЖИВЫХ путях флагмана не нашёл — MT-протокол PEPIBTX_LNS2 (overlay + CAS
claim + commit-валидация под mutex) и per-r чанкинг init-фаз (epibtx.cpp:1404-1441) выглядят
корректно по чтению; глубокая верификация solve_mt — зона pepibtx (вне моей).

---

## Клоны

1. **5× `*_persistent_round` + 5× `*PersistentState`** — planner_dispatch.cpp:862-991 (epibtx, 4 типа),
   993-1075 (astar), 1077-1157 (epibtx2), 1159-1242 (epibtx2_lns), 1383-1440 (epibtx4). ~400 LOC,
   различия: тип солвера, вызов solve (solve_multipass / solve(0xC0FFEE) / solve_mt+set_mt_mode),
   штамп debug_tick (см. Баг 1), какие diag-поля снимаются. Внутри четырёх из них — ручная копия
   ~20 diag-геттеров (947-976, 1044-1060, 1126-1142, 1207-1227), при том что `fill_family_diag`
   уже делает это же (epibtx4-раунд им и пользуется, :1426; эквивалентность при выключенном
   LORR_STATS проверена — StatCounter-геттеры дают 0, fill_family_diag no-op).
   **План объединения**: `template <class Solver> struct EpibtxPersistentState { unique_ptr<Robots>;
   unique_ptr<Solver>; prev_desires/loc/ori; }` + одна
   `template <class Solver, class SolveFn> Result run_epibtx_persistent_round(request, state, solve_fn)`
   (тело: stamp tick -> can_reuse/copy robots/op_inherit/clear ИЛИ cold-construct -> solve_fn(solver)
   -> snapshot-dump hook -> fill_family_diag + LNS/MT-надбавки по трейтам -> horizon -> op_inherit
   запоминание). ~80 LOC вместо 400. Дословно сохранить: порядок set_inherited_seed ->
   set_inherit_bias_active -> clear; сигнатуры ctor'ов (threads из get_config().threads vs
   pepibtx_lns2.threads); mt_diag только для PEPIBTX*/LNS; lns_* только для *_LNS.

2. **22 тривиальных адаптера** (planner_dispatch.cpp:1250-1278, 1499-1701) — одинаковый шаблон
   «Result; has_horizon=true; Solver s(robots,end,seed[,min_plan_steps|,threads]);
   run_epibt_family_solver(s, result, solve-лямбда, label)». Свести к
   `template <class Solver, SolveStyle S> class FreshSolverPlanner final : public Planner` +
   using-алиасы с прежними именами (get_planner-switch остаётся читабельным). PMSEPIBTX_LNS1-9 —
   9 идентичных тел, различие только в типе.

3. **`EPIBTX_MICRO_LNS::try_build` ≈ `EPIBTX_LNS::try_build`** (epibtx_micro_lns.cpp:15-89 vs
   epibtx_lns.cpp:192-311): при дефолтных env структурно идентичны (guard skipped_init_ есть в
   ОБОИХ). Обоснование существования класса в epibtx_micro_lns.hpp:14-20 УСТАРЕЛО (см. «Стейл»).
   Сращивание НЕ байт-безопасно (solve() у EPIBTX_LNS делает больше: reset_recursion_total,
   inherit-recompute, anneal/incumbent), поэтому в этом PR — только фикс комментария; полная
   консолидация — отдельным ресёрчем с бенчем.

4. **`EPIBTX_TICK_MICRO::{compute_effective_seed, try_apply_inherited}` — байт-клоны
   `EPIBTX_MICRO`-версий** (epibtx_tick_micro.cpp:9-110 vs epibtx_micro.cpp:12-139). Уходят вместе
   с tick-форком (план, шаг 6) либо выносятся в общий helper.

5. **`log_opsel_stats_if_enabled` ×3** (epibt.cpp:29-60, epibtx_internal.hpp:228-259,
   epibtx_tick.cpp:34-65) — различие только в лейбле planner=. Один helper c параметром-лейблом
   (лог-строки байт-в-байт).

6. **`for_each_tick_reservation` (epibtx.cpp:99-148) ≈ `for_each_reservation`
   (epibtx_tick.cpp:128-203)** — порт одной семантики; вторая — плюс мёртвый param-wait. Схлопывается
   удалением tick-форка.

7. **Snapshot-дамп дублирован**: `EpibtxSnapshotGuard` (planner_dispatch.cpp:840-858, raw-ветки)
   vs inline-блок в epibtx_persistent_round (:936-945). Уйдёт в общий persistent_round-шаблон.

8. **Принятые алгоритмические клоны** (НЕ объединять без бенча, горячий путь):
   скелет backtracking-рекурсии EPIBT::build_impl / EPIBT_LNS::try_build / EPIBTX::build_impl /
   EPIBTX_LNS::try_build / EPIBTX_TICK::build_impl / *_TICK_LNS::try_build — это разошедшиеся
   специализации с разными guard'ами; шаблонизация даст либо девиртуализационный, либо
   read-ability-регресс. Отметить комментарием-перекрёстной ссылкой.

---

## Мёртвый код (с доказательствами)

1. **`run_planner_horizon`** — planner_dispatch.hpp:133-135 (decl), planner_dispatch.cpp:1835-1841
   (def). Grep по всему репо (solution/src/tools/tests/scripts/inc): 0 вызовов; единственное
   упоминание — исторический комментарий executor_dispatch.cpp:1117. Удалить пару + поправить комментарий.

2. **Param-wait в EPIBTX_TICK недостижим**: `wait_cap_ > 0` невозможен — все точки конструирования
   передают 3 аргумента (planner_dispatch.cpp:1525, 1535, 1546; дефолт `wait_cap = 0` в
   epibtx_tick.hpp:153 и epibtx_tick_lns.hpp:36; shared-init ctor не задаёт вовсе; grep «wait_cap»
   вне epibtx_tick/ — 0 передающих вызовов). Мёртвые: `build_param_wait_candidates` тело
   (epibtx_tick.cpp:548-590), wait-ветка `for_each_reservation` (:146-159), нетривиальная ветка
   `resolve_op` (:211-214), param-wait ветка `get_action_horizon` (:799-821), поля
   `wait_params_/wait_cap_` и часть `num_real_ops_`-логики. ~130 LOC. Память проекта: «param-wait =
   free-wait objective-баг» — эксперимент закрыт отрицательно.

3. **`EPIBTX_LNS::parallel_solve` + `EPIBTX_LNS::get_lns_steps`** (epibtx_lns.cpp:556-574,
   hpp:87-89) — 0 вызовов (grep: parallel_solve зовётся только у EPIBTX_MICRO_LNS из
   pepibtx_micro_lns.cpp:106; get_lns_steps живой только у EPIBT_LNS — pepibt_lns.cpp:23,33; в
   detection-списке fill_family_diag get_lns_steps нет). Аналогично **`EPIBTX_MICRO_LNS::solve(uint64_t)`**
   (epibtx_micro_lns.cpp:112-137) — класс инстанцируется только в pepibtx_micro_lns.cpp, который
   зовёт лишь parallel_solve/clone_state_from/try_apply_inherited; и **`EPIBTX_TICK_LNS::get_lns_steps`**
   (epibtx_tick_lns.hpp:44) — 0 внешних чтений. conf 8 (single-TU инстанцирование проверено grep).

4. **Тавтологичный ASSERT 41** — epibt.cpp:319 (см. Баги §4).

5. **Кандидат на удаление целиком: каталог `epibtx_tick/`** (3 файла ×2, ~1380 LOC) вместе с
   PlannerType::{EPIBTX_TICK, EPIBTX_TICK_LNS, EPIBTX_TICK_MICRO}. Доказательство устаревания:
   (а) reservation-семантика портирована в EPIBTX (`reservation_mode==1`, epibtx.cpp:78-148);
   (б) бенчи отрицательные (BENCHMARK_BASELINES, память «старый форк, проигрывает; tick-резервация
   нейтральна»); (в) форк лишён всех пост-2026-05 фич (threads/StatCounter/delay/multi-conflict/
   score-фичи). НО типы диспатчатся и выбираемы через `--planners` => это НЕ dead-code в строгом
   смысле, а живой-но-проигравший вариант. Решение за пользователем; минимальный вариант — вычистить
   только param-wait (§2). При полном удалении: правки CMakeLists (SOLUTION_EPIBTX_TICK_PLANNER из
   двух таргетов: :206, :224, :333), executor_dispatch.cpp:1028-1050, shared_env_bridge.cpp:309-311,
   planner_dispatch.cpp (3 адаптера + 3 case), info.hpp enum + string-маппинг. ВНИМАНИЕ: удаление
   значений из середины enum сдвинет `static_cast<int>(PlannerType)` в EpibtxInfo.planner_type
   (out.json/metrics) — истор. CSV перестанут матчиться; либо оставлять дырки/явные значения.

---

## Перф

1. **Горячие пути в порядке** — виртуалов внутри per-agent/per-op циклов нет; единственный virtual
   `build_candidates` — раз на build_impl-вход (осознанный компромисс ради ASTAR/EPIBTX4).
   Анти-цель для рефакторинга: НЕ вводить виртуальные add_path/get_used/solve ради слияния
   TICK/EPIBT/EPIBTX — девиртуализационный регресс на миллионах вызовов. Слияние только шаблонами,
   и только с replay-diff (tools/epibtx_replay).
2. `build_impl` читает `get_config().planner.epibt.revisit` в цикле кандидатов
   (epibtx_build.cpp:341), тогда как `build_impl_collide` кэширует (:503-504). Дёшево, но
   несимметрично; кэшировать в build_impl локалью — микро-выигрыш без изменения поведения.
3. `oneshot_*_path` (operations_map.cpp:49-74) — аллокация Path на каждый вызов (копия в TLS-кольцо).
   EPIBTX не использует их на горячем пути (dense per-robot стор), но EPIBT/EPIBTX_TICK/MSEPIBTX —
   используют. Осознанная плата не-флагманских планеров; не трогать в этом PR.
4. `FreshDelegatingPlanner` — двойной `get_now()`-хронометраж на boundary; уходит вместе с обёрткой.
5. `PEPIBT_LNS::solve` — лишний `std::sort` результатов (pepibt_lns.cpp:45) перед линейным выбором best.
6. DEFAULT-режим: каждый plan-call не-persistent планера платит полный ctor
   (`init_used_pos_edge_and_order` = O(map×depth) fill; iron ~49M writes — комментарий
   epibtx.cpp:1037-1039). Уже решено для EPIBTX-цепочки clear()-reuse'ом; расширение persistent на
   MSEPIBTX-линейку — отдельный ресёрч (у них нет clear()).
7. Адаптеры возвращают `Result` по значению с горизонтом (N×depth) — move-семантика соблюдена
   (`std::move(result.horizon)` на потребителях), копий нет.

---

## Устаревшие комментарии

1. epibtx_micro_lns.hpp:14-20 — «EPIBTX_LNS не имеет этой проверки … прямой переиспользовать
   EPIBTX_LNS в per-tick невозможен» — ЛОЖЬ: guard skipped_init_ есть в epibtx_lns.cpp:235-237 и :464-466.
2. planner_dispatch.cpp:874-875 — «Флагман-portfolio (PEPIBTX_LNS при portfolio_n>1) сюда НЕ
   попадает — он пока остаётся отдельной оркестрацией STEP-воркера» — ЛОЖЬ: в async_step_planner.cpp
   нет отдельного портфеля (grep «portfolio» = 0), воркер гоняет ВСЁ через make_planner;
   `portfolio_n` в config не существует. PEPIBTX_LNS-портфель самодостаточен внутри
   PEPIBTX_LNS2::solve_mt.
3. epibtx_solve.cpp:323-327 — «При unknown tick (-1) всё равно коммитим … каждый solve накапливает»
   — ЛОЖЬ: коммит происходит один раз (см. Баги §1).
4. Протухшие line-refs на до-сплитный монолит epibtx.cpp: epibtx_build.cpp:66 («gate build_impl
   (line ~976)»), epibtx_tick.cpp:667-669 («EPIBTX (epibtx.cpp:2895)»), epibtx_score.cpp:758,761
   («get_smart_dist_IMPL:603», «на 1138»), epibtx_lns.cpp:462-463 («EPIBTX::solve skipped guard on
   line 1254»). Чинить на символьные ссылки без номеров строк.
5. planner_dispatch.cpp:268 — «Совпадает с TfogPibtPlanner::rollout_state» — неточно: у dispatch-версии
   есть edge-wrap guard (:299-306), у tfog-версии нет (cleanup_audit tier-3). Смягчить формулировку.

## Параметризация (env-мимо-config в зоне; передать зоне params/contracts)

Raw-`getenv` вместо config.hpp (+env в build_from_env), нарушают refactoring_patterns §3:
- epibtx_astar.hpp:130-140 — `LORR_EPIBTX_ASTAR_RANK` (в config отсутствует, проверено grep);
- epibtx4.hpp:43-46 — `LORR_EPIBTX4_TARGET_RESERVATION`;
- epibtx_lns.cpp:21-181 — 14 гейтов: LORR_LNS_{NO_SHUFFLE,STRICT_CONSIDER,BEST_INCUMBENT,SKIP_LOOP,
  DOUBLE_BASE,PRIORITY_GATE,RAND_OP_ORDER,MULTI_CONFLICT,MULTI_MAX_ATTEMPTS,CLUSTER_DESTROY,
  CLUSTER_K,CLUSTER_RADIUS,ANNEAL_TOL} + LORR_EPIBTX_LNS_{RAND_REVISIT,PRUNE_PROB}. Причём
  ANNEAL_TOL двух-источниковый: env-legacy сливается max()-ом с config `lns_anneal_tol` (:488) —
  консолидировать в один источник;
- epibtx_snapshot.cpp:76,130-158 — LORR_EPIBTX_SNAPSHOT_{DUMP,DIR,EVERY,TICKS,MAX} (дамп-тулинг,
  допустимо оставить, но задокументировать);
- plan_stats.cpp:23,34 — LORR_STRAPLE_PLAN_STATS(_VERBOSE); epibt.cpp:23 / epibtx_tick.cpp:28 —
  LORR_STRAPLE_OP_SELECT_STATS (в epibtx-версии уже через config `opsel_stats` — унифицировать).

---

## План рефакторинга (шаги)

Порядок — от безопасного к рискованному; каждый шаг компилируем сам по себе. CMake-факт: каталоги
epibt/epibtx/epibtx_lns/epibtx_micro/epibtx_tick/epibtx_snapshot — GLOB CONFIGURE_DEPENDS
(CMakeLists:202-207), epibtx2/epibtx2_lns/epibtx4/epibtx_astar — header-only (правок CMake нет);
`planner_dispatch.cpp` подключён ЯВНО (:249) — новые .cpp в корне planner/ требуют явной строки;
`epibtx_replay` линкует свой список (:325-337) — удаление каталога = правка двух таргетов.

1. **Мёртвый код + стейл-комментарии** (risk low): удалить run_planner_horizon (hpp+cpp),
   EPIBTX_LNS::parallel_solve/get_lns_steps, EPIBTX_MICRO_LNS::solve, EPIBTX_TICK_LNS::get_lns_steps,
   ASSERT 41; починить 5 групп комментариев из раздела «Устаревшие». Файлы: planner_dispatch.{hpp,cpp},
   epibtx_lns.{hpp,cpp}, epibtx_micro_lns.{hpp,cpp}, epibtx_tick_lns.hpp, epibt.cpp,
   epibtx_solve.cpp, epibtx_build.cpp, epibtx_score.cpp, epibtx_tick.cpp, executor_dispatch.cpp (комментарий).
2. **Фикс Бага 1** (risk low, флагман байт-в-байт при дефолтах): stamp `g_epibtx_debug_tick`
   в epibtx_persistent_round + синхронизировать комментарий congestion-гейта. Файл: planner_dispatch.cpp.
3. **Шаблонный persistent-round** (risk medium — флагманский путь, нужен smoke):
   `EpibtxPersistentState<Solver>` + `run_epibtx_persistent_round<Solver>(...)`, diag через
   fill_family_diag + трейт-надбавки; 5 функций и 5 структур -> 1+1. Снятие клона №7 (snapshot).
   Файл: planner_dispatch.cpp (-~330 LOC).
4. **make_planner без FreshDelegatingPlanner** (risk medium): фабрика возвращает реальный подкласс
   для всех типов (единая таблица «PlannerType -> maker», переиспользуемая get_planner и make_planner);
   удалить FreshDelegatingPlanner. Контракт метрик: сейчас non-EPIBTX-типы в STEP/SYNC попадают в
   синглтон-метрики; после — owned-инстанс. Решить в contracts: либо `active_planner_metrics`
   агрегирует реестр живых инстансов, либо метрики переезжают в Result/EpibtxInfo (уже есть путь).
   Файлы: planner_dispatch.{hpp,cpp}, planner_metrics.hpp (комментарий-семантика).
5. **Схлопнуть 22 тривиальных адаптера** в `FreshSolverPlanner<Solver, Style>` + using-алиасы
   (risk low-medium; имена в get_planner-switch не меняются). Файл: planner_dispatch.cpp (-~250 LOC).
6. **EPIBTX_TICK**: (a) в этом PR — вычистить мёртвый param-wait (~130 LOC, risk low);
   (b) отдельным решением пользователя — удалить каталог+3 PlannerType (risk medium, кросс-зонно:
   info.hpp, executor_dispatch, bridge, CMake ×2 таргета; сдвиг int-значений enum в metrics).
7. **Дедуп log_opsel_stats_if_enabled ×3** -> один header-helper с лейблом (risk low). Файлы:
   epibt.cpp, epibtx_internal.hpp, epibtx_tick.cpp (+ новый helper в planner/epibt/).
8. **Env->config** для 16 knob'ов зоны (risk low-medium, координация с зоной params; поведение
   при unset-env — бит-в-бит): epibtx_astar.hpp, epibtx4.hpp, epibtx_lns.cpp; консолидация
   lns_anneal_tol в один источник.
9. **Изоляция глобалов диспатча** (risk low): g_causal_*/g_tfog_* -> анонимный namespace + struct
   `TfogDispatchState`; отметить per-instance-миграцию солверных глобалов (Баги §3) как follow-up.
10. **(опционально) Разрезка planner_dispatch.cpp (1947 LOC)** на planner_dispatch_paths.cpp
    (causal/tfog, 165-512) + planner_dispatch_factory.cpp (адаптеры+фабрики) — требует ДВЕ новые
    явные строки в CMakeLists возле :249 (каталог planner/ корня не GLOB'ится!). Risk medium,
    делать после шагов 3-5, когда файл уже похудеет — возможно, не понадобится.

Верификация после шагов 3-5: `./scripts/run_remote.sh` compile-smoke + флагманский smoke
(EPIBTX/TOPK_HUNGARIAN_GREEDY/PRIORITY_TPG, simple-1, 200 ticks) + epibtx_replay score-сверка.

## Требования к общим контрактам

1. **planner_dispatch.hpp (база Planner)**: (а) заменить `set_persistent()` на ctor-параметр
   `explicit Planner(bool persistent)` (фабрика решает при создании — сейчас двухфазная инициализация);
   (б) определить семантику метрик при устранении FreshDelegatingPlanner (см. шаг 4) — нужно решение
   зоны contracts: реестр инстансов vs агрегация в motion_metrics; (в) комментарий «thread-safe
   (stateless)» переписать честно (mutable metrics_).
2. **environment/info.hpp**: если принимается удаление EPIBTX_TICK-линейки — снять 3 enum-значения
   с сохранением числовых значений остальных (metrics.planner_type — сериализованный int);
   рекомендую явные `= N` при любом изменении состава.
3. **utils/config.hpp/cpp**: +16 полей/env-парсов из раздела «Параметризация» (владелец — зона
   params; от меня — точный список и файлы). Compile-guard'ов в зоне нет — ничего не «спасать».
4. **scheduler.hpp / executor.hpp**: изменений от этой зоны не требуется; сигнатуры
   make_planner/Planner::get сохраняются — call-sites async_step_planner.cpp:712 и
   executor_dispatch.cpp:1126 не трогаются (кроме комментариев).
5. **CMakeLists.txt**: новые .cpp в solution/src/planner/ (корень) — явная секция у :249;
   удаления каталогов планеров — правка SOLUTION_*-списков и epibtx_replay (:325-337).
6. **tests/tools/scripts**: tools/epibtx_replay.cpp инстанцирует straple::{EPIBTX, EPIBTX_LNS,
   PEPIBTX_LNS2} напрямую (:220,236,248) — солверные имена НЕ переименовывать (или обновить replay
   в том же изменении); tests/ планерных классов не используют (только default_planner/HM);
   scripts/benchmark.py оперирует именами PlannerType-строк — enum-строки не менять.
