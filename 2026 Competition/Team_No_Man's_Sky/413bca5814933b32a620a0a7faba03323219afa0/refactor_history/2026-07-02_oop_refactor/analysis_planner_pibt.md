# Анализ зоны «PIBT-порты»: pibt, causal_pibt, tfog_pibt

Зона: `solution/src/planner/pibt/**`, `solution/src/planner/causal_pibt/**`,
`solution/src/planner/tfog_pibt/**` + их диспатч-глю в
`solution/src/planner/planner_dispatch.cpp` (общий файл с зоной contracts —
координировать). Дата: 2026-07-02. Всё ниже верифицировано чтением кода и грепом
по всему репо (вкл. tests/, tools/, scripts/, CMakeLists.txt); сборка недоступна.

## Карта архитектуры

### Три разных степени встроенности в Planner-иерархию

| Порт | Классы | Встроен в `Planner`? | Состояние между тиками |
|---|---|---|---|
| `pibt/` | `straple::PIBT` (солвер) | ДА — `planners::PIBT : Planner` (planner_dispatch.cpp:1704-1716) | нет (fresh на каждый get) |
| `causal_pibt/` | `CausalPIBT` + free-функции в `namespace CausalPlanner` | НЕТ — if-ветка `plan_paths_causal` (planner_dispatch.cpp:1930-1931) | глобалы (см. ниже) |
| `tfog_pibt/` | `TfogPibtPlanner` + free-функции в `namespace tfog_pibt` | НЕТ — if-ветки `plan_paths_tfog_*` (planner_dispatch.cpp:1932-1937) | глобалы (см. ниже) |

### Глобальное состояние (всё — кандидаты на членство в подклассах Planner)

- planner_dispatch.cpp:169-171 — `Environment g_causal_env; CausalPIBT g_causal_pibt; bool g_causal_started;`
- planner_dispatch.cpp:176-178 — `Environment g_tfog_env; TfogPibtPlanner g_tfog_planner; bool g_tfog_started;`
- causal_pibt/heuristics.cpp:11-12 — `std::vector<HeuristicTable> global_heuristictable; Neighbors global_neighbors;` (init-once по `size()==0`, heuristics.cpp:37-42). На них жёстко завязан `TrajLNS` ссылочными членами (traj_lns.hpp:35,39) — из-за ссылок инициализация в `CausalPIBT::initialize` идёт placement-new'ом (planner.cpp:46).
- tfog_pibt/target_distance.cpp:21-24 — function-local static `graph_node_cache()` (заполняется один раз из `prime_graph_node_cache`).
- У `TfogPibtPlanner` дублированный init-once: свой `started_` (planner.hpp:56, planner.cpp:48-51) ПЛЮС внешний `g_tfog_started` в диспатче (planner_dispatch.cpp:206-210, 329-333).

Thread-safety: все пять типов (CAUSAL_PIBT/PIBT_TF/TFOG_*) работают только в
`PlannerMode::DEFAULT` (plan_paths_impl:1909-1913 отсекает прочие режимы), т.е.
однопоточно на planner-треде — гонок в текущей конфигурации нет, но глобалы
запрещают второй инстанс в процессе (комментарий planner_dispatch.cpp:452-455 сам
это признаёт).

### Кто кого вызывает

- `plan_paths_impl` (1857-1944): if-chain по `pt` → `plan_paths_causal` (оба типа CAUSAL_PIBT/PIBT_TF через ОДИН класс, различие — проверка `get_config().planner.type == PlannerType::PIBT_TF` ВНУТРИ `CausalPIBT::plan`, causal_pibt/planner.cpp:139) / `plan_paths_tfog_pibt` / `plan_paths_tfog_epibt` / `plan_paths_tfog_epibtx` / общий `plan_paths_epibt_family(..., get_planner(pt))`.
- `plan_paths_tfog_epibt[x]` → шаблон `plan_paths_tfog_epibt_generic<EPIBT|EPIBTX>` (325-432): FW-прогрев через `g_tfog_planner.refresh_traffic_flow` + `get_deviations` → per-step свежий солвер `SolverT(robots, deadline, seed)` + свой роллаут `tfog_epibt_rollout_one` (269-309).
- `get_planner(pt)` (1742-1783) НЕ содержит кейсов CAUSAL_PIBT/PIBT_TF/TFOG_* → default: `FAILED_ASSERT(200)` + фолбэк `DefaultPlanner` (пустой план). `active_planner_metrics()` (1843-1855) вынужден спец-кейсить эти 5 типов пустой метрикой.
- Executor: `run_micro_solver` (executor_dispatch.cpp:862-873) инстанцирует `straple::PIBT` напрямую (мимо Planner-иерархии), а для CAUSAL/PIBT_TF/DEFAULT возвращает пустой horizon → W-план (875-883, сознательный, но молчаливый фолбэк).

### CMake / внешние ссылки

- CMakeLists.txt:210 — `SOLUTION_PIBT_CLASSIC` = GLOB ровно ОДНОГО файла `pibt/pibt.cpp`: добавление нового файла в `pibt/` требует правки CMake. :211-212 — causal_pibt/tfog_pibt = полные dir-GLOB `CONFIGURE_DEPENDS` (переименования/добавления .cpp внутри дирекций CMake-правки не требуют). planner_dispatch.cpp добавлен явно (:249).
- `epibtx_replay` (CMakeLists.txt:325-337) НЕ линкует pibt/causal/tfog — адаптеры этих планеров не должны утекать в epibt/epibtx-исходники.
- tests/, tools/, scripts/ НЕ ссылаются на символы зоны (`CausalPIBT`, `TfogPibtPlanner`, `straple::PIBT`, `causal_pibt`, `tfog_pibt` — 0 хитов вне solution/src) — переименования безопасны. `scripts/benchmark.py` знает только строки enum-значений (`CAUSAL_PIBT`, `TFOG_PIBT`, …) и имена метрик — их не менять.
- Живость: все 5 типов парсятся (environment/info.cpp:52-53,80-82,98-99,126-128), доступны из benchmark.py; во флагмане не участвуют (BENCHMARK_BASELINES.md), статус — research/архив (wiki/archive/tfog_deep_dive.md: «Treat TFOG transfer ideas as hypotheses»). Вердикт: ЖИВЫЕ вариантные планеры, удалять нельзя, встраивать в иерархию — нужно. `default_planner` (E-track «stock TFOG») — отдельный неизменяемый мир, наши порты его не заменяют.

## Нарушения наследования

1. **5 PlannerType вне иерархии** — CAUSAL_PIBT, PIBT_TF, TFOG_PIBT, TFOG_EPIBT, TFOG_EPIBTX диспатчатся if-chain'ом (planner_dispatch.cpp:1930-1937), состояние — file-глобалы (:169-178), а `get_planner`/`make_planner`/`active_planner_metrics` вынуждены их спец-кейсить (1777-1782, 1830-1831, 1846-1851). Это главный долг зоны.
2. **Type-switch внутри класса** — `CausalPIBT::plan` ветвится по `get_config().planner.type == PlannerType::PIBT_TF` (causal_pibt/planner.cpp:139-154): один класс обслуживает два PlannerType через runtime-проверку конфига. По идеалу — параметр конструктора `run_traffic_flow` (задаёт фабрика), либо два подкласса адаптера.
3. **Шаблонный псевдо-диспатч** — `plan_paths_tfog_epibt_generic<SolverT>` (planner_dispatch.cpp:325-432) дублирует то, что уже умеют `planners::EPIBT/EPIBTX::get_impl` (свежий солвер + solve + первое действие). Внутренний per-step вызов можно заменить композицией `get_planner(inner_pt).get(request)` — это 1 виртуальный вызов на step (≤ min_plan_steps ≈ 15-20 на plan-call), вне горячего пути.
4. **PIBT мимо фабрики в executor** — run_micro_solver (executor_dispatch.cpp:862-873) собирает `straple::PIBT` руками, хотя `make_planner(PIBT)` + `Result.actions` дают то же самое (координация с зоной executor).
5. **`FreshDelegatingPlanner`** (planner_dispatch.cpp:1728-1736) — буквальный анти-паттерн «Planner дергает синглтон другого Planner и делегирует» (charter уже решил его устранить); для зоны это значит: PIBT и будущие адаптеры causal/tfog получают честные кейсы в `make_planner`.

## Баги

### B1. UB: неинициализированный `cmp_` в pqueue (унаследовано от порта)
`causal_pibt/heap.hpp:44-46` — делегируемый ctor `pqueue(unsigned size)` не
инициализирует член `Comparator *cmp_` (:163). `astar` создаёт `pqueue_min_of open;`
дефолтным ctor'ом (search.cpp:33) → `heapify_up/heapify_down` зовут `(*cmp_)(...)`
(:173, :195, :200) через indeterminate-указатель. Формально UB; на практике не
падает, потому что `cmp_less_of::operator()` не читает `this`. Оригинал
`default_planner/heap.h:44-47` имеет тот же дефект (там не чинить — unmodifiable);
наш форк чинить: компаратор по значению, как в `tfog_pibt/open_heap.hpp:55`.
Доказательство: члены init-списка ctor (heap.hpp:45) — `maxsize_, minqueue_, queuesize_, elts_, heap_ops_`; `cmp_` отсутствует.

### B2. UB: чтение неинициализированного `tie_breaker` в astar (унаследовано)
`causal_pibt/search.cpp:40` — `double tie_breaker;` без инициализатора;
присваивается только при `curr->parent != nullptr` (:79-87). Для всех соседей
КОРНЕВОГО узла читается неинициализированным (:112, :118, :128) → indeterminate
double в узлах поиска. Влияние — только шум tie-break'а, но это формальный UB.
Оригинал default_planner/search.cpp — тот же дефект. Фикс: `double tie_breaker = 0;`
(поведенчески «как повезёт со стеком» → детерминированный 0; нужен smoke).

### B3. Дрейф порта: утерян анти-циклический механизм `occupied`
Оригинал `default_planner/pibt.cpp:63-66` ставит `occupied[prev_loc] = true` для
корня push-цепи и проверяет `occupied[next.location] && !(higher_id == -1 && prev_loc == next.location)` (:104).
В нашем форке `causal_pibt/pibt.cpp` записи в `occupied` НЕТ ВООБЩЕ (git `-S "occupied[prev_loc]"` —
ни одного коммита), осталась только проверка `if (occupied[next.location]) continue;` (:73),
которая всегда false → мёртвая. Итог: CAUSAL_PIBT/PIBT_TF допускают циклические
перемещения, которые сегодняшний default_planner запрещает. Новый порт
`tfog_pibt/pibt.cpp:79-81, 90-93` логику РЕАЛИЗУЕТ верно (вкл. сброс раз в step —
`refresh_step_state`, planner.cpp:268 — что соответствует одному `std::fill` на
step в default_planner/planner.cpp:236). Решение по causal: в рамках рефакторинга
поведение НЕ менять — вычистить мёртвый `occupied` (параметр+член+чтение);
восстановление паритета — отдельный research с бенчем.

### B4. Нет deadline внутри A* обоих портов → перерасход бюджета тика
Оригинальный `astar` принимает `const TimePoint* deadline` и проверяет его на
каждом pop (`default_planner/search.cpp:15,60`). Наш `causal_pibt/search.cpp:12-14`
параметр удалил, и `tfog_pibt/search.cpp:12-14` (`find_traffic_aware_path`) его
тоже не имеет. `frank_wolfe`/`run_frank_wolfe` проверяют время только МЕЖДУ
replan'ами (causal flow.cpp:90; tfog flow.cpp:110), т.е. один длинный A* на
большой карте может выйти за `end_time` на длительность полного поиска.
Дополнительно форк causal потерял `is_large_map`-фолбэк на manhattan
(default_planner/search.cpp:19-32) — на огромных картах наш порт строит полные
BFS-таблицы. Фикс (поведенческий — под флаг/бенч): вернуть deadline-параметр с
проверкой раз в N pop'ов.

### B5. Placement-new без разрушения предыдущего объекта + утечка при повторном init
`causal_pibt/planner.cpp:46` — `new (&trajLNS) TrajLNS(env, ...)` поверх живого
члена без вызова деструктора (нужен из-за ссылочных членов TrajLNS,
traj_lns.hpp:35,39). Плюс `MemoryPool::init` (memory.cpp:21) делает `new s_node[size]`
без освобождения старого. При повторном `initialize()` — утечка `map.size()*sizeof(s_node)`
и векторов TrajLNS. Сейчас латентно (единственный вызов под `g_causal_started`),
но при встраивании в иерархию (адаптер могут пересоздавать) станет реальным.
Фикс: убрать ссылочные члены (указатели/владение) → обычное присваивание; в
MemoryPool — `std::vector<s_node>`/`std::unique_ptr<s_node[]>`.

### B6. Молчаливый пустой план при несовместимой связке planner+mode
`get_planner(CAUSAL_PIBT|PIBT_TF|TFOG_*)` → default-ветка: `FAILED_ASSERT(200)`
(planner_dispatch.cpp:1777-1782). В release-сборке (`LORR_ENABLE_ASSERT` off,
utils/assert.hpp:20-22 — `FAILED_ASSERT` = `(false)`) вернётся `DefaultPlanner` с
пустым результатом; в `PlannerMode::STEP/TICK` executor через `make_planner` тоже
получит пустоту, а `run_micro_solver` для causal-семейства вернёт пустой horizon
(executor_dispatch.cpp:875-883) → агенты вечно W, прогон «работает» с нулевым
throughput. Нужна валидация конфига на старте (planner.mode != DEFAULT ∧ pt ∈
{CAUSAL_PIBT, PIBT_TF, TFOG_*} → громкая ошибка) — контрактное требование к зоне params/config.

### B7 (латентные, низкий приоритет)
- `causal_pibt/search.cpp:141` — при `ASSERT` off и недостижимом goal → `goal_node->depth` null-deref. Экранировано `verify_agents_connected` выше по стеку.
- `causalPIBT` — рекурсия без ограничителя глубины (causal pibt.cpp:91); tfog-порт защищён `kPibtMaxRecursionDepth = 4096` (tfog pibt.hpp:31, pibt.cpp:73-77). Перенести guard в causal при чистке.
- `tfog_pibt/planner.cpp:189-220` — `rollout_state` не имеет row-wrap guard'а, который есть у его близнеца `tfog_epibt_rollout_one` (planner_dispatch.cpp:299-306). Недостижимо в живом пути (PIBT коммитит только валидных соседей из adjacency), но при унификации роллаутов guard добавить (см. Клоны K2). Это же tier-3 пункт cleanup_audit (строки там устарели: 287-296 → 189-220).
- `causal_pibt/planner.cpp:74-79` — `dummy_goals` заполняется только при `curr_timestep == 0`; первый вызов plan при t>0 даст `dummy_goals.at(i)` → std::out_of_range. В LoRR первый plan всегда на t=0 — edge-case.
- `causal_pibt/flow.cpp:14` — `lns.soc -= lns.trajs[agent].size() - 1;` при пустой traj (size_t underflow → soc += 1); все текущие вызовы экранированы `!empty()`-проверками; поле soc к тому же write-only (см. Мёртвый код).
- planner_dispatch.hpp:119 — `mutable PlannerDispatchMetrics metrics_` мутируется в `get()` без синхронизации; комментарий :26-28 называет shared-синглтон «stateless, thread-safe». Сейчас все вызыватели однопоточные (DEFAULT-планер-тред либо один STEP-worker), но формулировку комментария поправить и в новой иерархии не расшаривать mutable-инстанс между потоками.

## Клоны

- **K1. causal_pibt = устаревший форк default_planner (~90% кода)**: pibt/heuristics/flow/search/memory/heap/types повторяют default_planner/* с косметикой (namespace, `Environment` вместо `SharedEnvironment`, vector вместо unordered_map таблиц) и минус-фичами (B3, B4; single-step вместо сегодняшнего multi-step `run_multistep_pibt_once`, default_planner/planner.cpp:227). Дедуп с default_planner невозможен (unmodifiable), поэтому цель — не паритет, а аккуратная инкапсуляция. Стратегический вопрос пользователю: `tfog_pibt` — это современная переписанная версия того же алгоритма (guide paths + FW + causal PIBT, но HM-эвристика и multi-step); стоит ли держать оба порта или свести CAUSAL_PIBT/PIBT_TF к режимам tfog (поведение отличается → только через бенч).
- **K2. Роллаут одного действия — 2 наших копии**: `tfog_pibt/planner.cpp:189-220 rollout_state` и `planner_dispatch.cpp:269-309 tfog_epibt_rollout_one` (вторая — с wrap-guard'ом и на `::State`/`::Action`). Объединить в один хелпер tfog (с guard'ом), диспатчевую копию удалить.
- **K3. «direction diff → действие» — 3 копии**: `CausalPlanner::getAction` (causal pibt.cpp:105-136), `tfog_pibt::derive_action` (tfog pibt.cpp:119-140), маппинг в `PIBT::get_actions` (pibt/pibt.cpp:235-249; там из DirectionType). Семантика идентична (вкл. 180° → ROTATE). Вынести общий хелпер — 1 копия.
- **K4. Каскадная проверка FW — 2 копии**: `moveCheck` (causal pibt.cpp:138-159) ≈ `propagate_forward_check` (tfog pibt.cpp:142-163) — одинаковый алгоритм на разных типах (`DCR` vs `CommittedMove`). Схлопывается вместе с K5.
- **K5. Дублированные типы**: `DCR`+`enum DONE` (causal types.hpp:19-35) ≈ `CommittedMove`+`DoneState` (tfog types.hpp:14-26); `Int4` (causal) ≈ `EdgeFlow` (tfog); `FW_Metric` (traj_lns.hpp:17-25) ≈ `DeviationMetric` (tfog types.hpp:34-39). При сохранении обоих портов — общий мини-заголовок (осторожно: causal — форк, менять минимально).
- **K6. Блок «симулировать первую колонку через ActionModel + log_geo_snapshot»** продублирован в `plan_paths_tfog_pibt` (planner_dispatch.cpp:237-257) и `plan_paths_causal` (:494-507) — вынести хелпер в диспатче.
- **K7. `frank_wolfe`** (causal flow.cpp:68-101) ≈ `run_frank_wolfe` (tfog flow.cpp:82-129) — одинаковая структура (сорт по deviation/last_replan/rand + round-robin до deadline); из-за разных контейнеров сливать не стоит, но фиксы (deadline B4, busy-spin P7) делать парно.

## Мёртвый код (всё проверено грепом по всему репо; 0 живых ссылок)

- **D1.** `run_planner_horizon` — planner_dispatch.hpp:132-135 (декларация+коммент) и .cpp:1835-1841; единственное упоминание вне — КОММЕНТАРИЙ executor_dispatch.cpp:1117. Удалить обе части.
- **D2.** `PIBT::get_desires` — pibt/pibt.hpp:55, pibt.cpp:231-233; 0 вызовов (`get_desires` в диспатче зовётся только у EPIBT-семейства).
- **D3.** Параметр `updated` у `frank_wolfe` (causal flow.hpp:22, flow.cpp:68) не читается в теле; локал `std::unordered_set<int> updated` у вызывателя (causal planner.cpp:152) и `#include <unordered_set>` в flow.hpp/flow.cpp/pibt.hpp существуют только ради него.
- **D4.** Механизм `occupied` в causal (член planner.hpp:19, init planner.cpp:38, параметр pibt.hpp:25, чтение pibt.cpp:73) — запись true отсутствует → всегда false (см. B3).
- **D5.** `TrajLNS::soc` — write-only (flow.cpp:14,38 — только `+=`/`-=`; читателей 0).
- **D6.** `HNode::{other, priority, get_priority, set_priority, compare_node}` (causal types.hpp:54,56-69; types.cpp:13-27) — pqueue инстанцируется только с `s_node` (typedef'ы heap.hpp:238-240), очередь `HeuristicTable::open` — deque без компаратора; `compare_node` — 0 ссылок.
- **D7.** `Int2` (types.hpp:28-30, лжёт именем — внутри `d[4]`), `max_q` (heap.hpp:30-32), `pqueue_min_f` (heap.hpp:240), `re_f`/`re_jam`/`equal_search_node` (search_node.hpp:50-61, .cpp:65-78) — 0 ссылок (остаток PASS-2 backlog'а «name-collision, нужен компилятор» — коллизий на деле нет: живые s_node-компараторы называются `cmp_less_*`/`re_of`).
- **D8.** `MemoryPool::{is_closed(int), close_node, free_node}` (memory.hpp:23,27,31; memory.cpp:34-40,48-52,70-75) — 0 вызовов (живой `is_closed` — это `s_node::is_closed`, search.cpp:123).
- **D9.** Мёртвые локалы/присваивания: `int diff[4]` в компараторе successors (causal pibt.cpp:58 — не используется в лямбде); `diff = curr.location - next;` в BFS `get_heuristic` (heuristics.cpp:59,70); поле `PIBT_C::orientation` всегда -1 (causal pibt.cpp:48,53).
- **D10.** Include-гигиена: causal types.hpp:7-9 `<fstream>`, `<regex>` (0 использований в дирекции); causal pibt.hpp:9-11 `<list>`, `<tuple>`, `<unordered_set>` (последний уйдёт с D3); `pibt/pibt.hpp:4` тянет `planner/epibt/operations.hpp`, из которого ничего не используется (нужен только `environment/action_model.hpp` ради DirectionType/ActionType — заменить include).

## Перф

- **P1 (главный).** `straple::get_paths` (pibt/pibt.cpp:11-51) возвращает `std::vector<std::array<uint32_t,3>>` — heap-аллокация на КАЖДЫЙ вызов; `get_nodes_path/get_poses_path/get_edges_path` (:53-63) зовут его по отдельности (каждый пересчитывает все 3 массива и выбрасывает 2); `add_path`/`remove_path` — по 2 вызова, компаратор сортировки desires (:152-154) — по 2 вызова на сравнение. Итого ~10-20 аллокаций + пересчётов на один `build()` в рекурсии. Фикс: вернуть по значению `struct PibtPaths { std::array<...> nodes, poses, edges; }` (без vector) и считать один раз. Поведение бит-в-бит. Заодно `straple::get_paths` — внешняя линковка при использовании только в своём TU (риск будущих ODR-коллизий; в operations_map.cpp одноимённую функцию в PASS-3 уже делали static) → static/anon-namespace.
- **P2.** `std::vector<DirectionType> robot_desires` — аллокация на каждый `build()` (pibt.cpp:146); максимум 5 элементов → `std::array<DirectionType,5>` + счётчик.
- **P3.** `fill_causal_env_from_shared` (planner_dispatch.cpp:180-202) копирует ВСЮ карту `dst->map = src->map` (:184) и пересобирает goal_locations на каждый plan-call (карта статична за прогон); на больших картах это мегабайты на тик для causal/tfog путей. Копировать map один раз при init.
- **P4.** `getNeighborLocs(vector&)` (causal utils.cpp:39-44) делает `neighbors = ns->at(location)` — копия вектора на каждое раскрытие узла BFS (`get_heuristic`, heuristics.cpp:65; `get_source_2_path`, :117) и на каждого successor'а PIBT (causal pibt.cpp:41). Итерироваться по `ns->at(location)` напрямую (tfog так и делает).
- **P5.** `pqueue` ctor аллоцирует `new s_node*[1024]` на каждый вызов `astar` (heap.hpp:46,216); tfog-аналог чище, но `OpenHeap`+`candidates` тоже создаются на каждый вызов. Терпимо (не флагман), опционально — переиспользуемые буферы.
- **P6.** `plan_paths_tfog_epibt_generic`: на каждый step создаётся свежий EPIBT/EPIBTX (аллокации `used_pos/used_edge` размером карты, epibt.cpp:279) — min_plan_steps раз на plan-call. Известное свойство исследовательского пути; при переводе на композицию через `Planner` не ухудшится (тот же fresh-паттерн).
- **P7.** Busy-spin до дедлайна, когда работы нет: causal `frank_wolfe` (flow.cpp:90-99) и tfog `run_frank_wolfe` (flow.cpp:110-116) крутят `continue` по кругу, если у всех агентов пустые traj — добавить early-exit «за полный круг ни одного replan».
- **P8 (инвариант виртуализации).** Все три порта вызываются 1 раз на plan-call (плюс ≤min_plan_steps внутренних шагов у tfog) — виртуальная граница `Planner::get_impl` здесь безопасна. НЕ виртуализировать: `PIBT::build`, `causalPIBT`, `run_causal_pibt`, `astar`/`find_traffic_aware_path`, `probe`/`total_to_goal`, `hm_distance` — это per-agent/per-node горячие циклы; оставить free-функции/final-классы как сейчас. `OpenHeap<Comparator>` — компаратор по значению, не по указателю (инлайн сохраняется).

## Устаревшие комментарии

- causal planner.cpp:23,58 — doxygen «Default planner initialization / Default planner plan function» — копипаста из default_planner, класс называется CausalPIBT; переписать.
- planner_dispatch.hpp:26-28 — «свежее конструирование на каждый get() (stateless, thread-safe)» — неточно: `metrics_` mutable и мутируется в `get()`; после включения causal/tfog в иерархию формулировку обновить обязательно.
- planner_dispatch.cpp:452-455 — «При появлении multi-test режима... понадобится separate-инстанс TfogPibtPlanner» — рефакторинг это и делает; комментарий заменить описанием нового владения.
- cleanup_audit.md tier-3 ссылка «tfog planner.cpp:287-296 rollout_state» — строки устарели (теперь 189-220), и «unreachable in live path» относилось к старому мёртвому `plan()`; сейчас функция живая (simulate_one_step), недостижим только wrap-кейс.
- causal planner.hpp:11 «//default planner data» — уточнить: «форк default_planner, дрейф см. этот отчёт (B3/B4/K1)».

## План рефакторинга (шаги)

Порядок «безопасное сначала»; каждый шаг компилируем по построению (сигнатуры сверяются грепом). CMake-правок не требуется нигде, кроме шага 6 (если новые .cpp кладутся в `pibt/`).

1. **Мёртвый код + include-гигиена (риск low).** D1-D10 одним коммитом: planner_dispatch.{hpp,cpp} (D1), pibt/pibt.{hpp,cpp} (D2, D10), causal_pibt/{types.hpp,types.cpp,heap.hpp,search_node.hpp,search_node.cpp,memory.hpp,memory.cpp,flow.hpp,flow.cpp,pibt.hpp,pibt.cpp,planner.hpp,planner.cpp,traj_lns.hpp,heuristics.cpp}. Сюда же B3-чистка `occupied` (поведение сохраняется — механизм и так no-op) и doxygen-фиксы.
2. **UB-фиксы форка (риск low, поведение — smoke).** B1: компаратор по значению в `pqueue` (heap.hpp); B2: `double tie_breaker = 0;` (search.cpp:40); guard глубины рекурсии в `causalPIBT` по образцу tfog. Файлы: causal_pibt/{heap.hpp,search.cpp,pibt.cpp,pibt.hpp}.
3. **Перф-микрофиксы PIBT (риск low, бит-в-бит).** P1+P2 struct-return get_paths + однократный расчёт; P4 итерация соседей без копии. Файлы: pibt/pibt.{hpp,cpp}, causal_pibt/{heuristics.cpp,pibt.cpp}.
4. **Встраивание в иерархию (риск medium; ядро зоны).**
   - Расширить `Planner::Request` полем `SharedEnvironment *shared_env = nullptr` (planner_dispatch.hpp — согласовать с зоной contracts).
   - Новые подклассы в `namespace planners` (planner_dispatch.cpp): CAUSAL_PIBT/PIBT_TF (общий класс, ctor-флаг `run_traffic_flow` — устраняет нарушение №2), TFOG_PIBT, TFOG_EPIBT, TFOG_EPIBTX. Члены: свой `Environment env_`, `CausalPIBT`/`TfogPibtPlanner`, `started_`. `get_impl` → `Result.actions` (causal) / `Result.horizon` (tfog) — существующие ветки has_horizon это уже умеют.
   - Глобалы :169-178 удалить; `plan_paths_causal`/`plan_paths_tfog_*` схлопнуть; if-chain в `plan_paths_impl` → единый `get_planner(pt)`; спец-кейс `active_planner_metrics` удалить.
   - `make_planner` — кейсы для всех 5 типов (persistent-инстансы). Stateful-типы через shared-синглтон допустимы только при однопоточном вызове — зафиксировать контрактом или отдавать только owned.
   - `plan_paths_tfog_epibt_generic<SolverT>` → композиция `get_planner(EPIBT|EPIBTX).get(...)`; роллаут — единый хелпер с wrap-guard'ом (K2, B7-tfog).
   - Файлы: planner_dispatch.{hpp,cpp}; causal_pibt/planner.{hpp,cpp}; tfog_pibt/planner.{hpp,cpp} (убрать дубль init-once — оставить один из started_/g_tfog_started).
5. **Ссылочные члены TrajLNS → указатели + RAII MemoryPool (риск medium).** B5: placement-new (planner.cpp:46) → обычное присваивание/reset; `MemoryPool` → `std::vector<s_node>`; глобалы `global_heuristictable`/`global_neighbors` — во владение адаптера. Файлы: causal_pibt/{traj_lns.hpp,traj_lns.cpp,planner.cpp,heuristics.cpp,heuristics.hpp,memory.hpp,memory.cpp}.
6. **K3/K4/K5 дедуп causal↔tfog (риск medium, опционально).** Общий хелпер «direction→action» + «forward-check»; header-only — CMake не нужен; новый .cpp в `pibt/` потребует правки CMakeLists.txt:210 (однофайловый GLOB!).
7. **Follow-up research (НЕ в рефакторинг, под флаг + бенч):** B4 deadline в astar/find_traffic_aware_path; B3 восстановление occupied-паритета в causal; вопрос консолидации causal_pibt → tfog_pibt (K1).

Шаги 1-3 — поведение-сохраняющие; 4-5 меняют владение состоянием, но не алгоритмы. Флагман (EPIBTX-цепочка) эти пути не исполняет вообще; smoke — PIBT/CAUSAL_PIBT/PIBT_TF/TFOG_PIBT/TFOG_EPIBT на simple-1, сравнить finished с текущей веткой.

## Требования к общим контрактам

1. **planner_dispatch.hpp / Planner::Request** — добавить `SharedEnvironment *shared_env` (nullable; заполняет plan_paths_impl). Без него causal/tfog не встраиваются: им нужны goal_locations (мульти-goal), curr_timestep и map, которых нет в `Robots`.
2. **Политика state'ности планеров** — контрактно разделить stateless (можно shared-синглтон) и stateful (CAUSAL/PIBT_TF/TFOG_*, EPIBTX-persistent — только owned через `make_planner`); либо отказаться от shared-синглтонов совсем. Решает зона contracts; зоне достаточно, чтобы `make_planner` покрывал все 5 типов.
3. **utils/config.cpp (зона params)** — стартовая валидация: `planner.mode != DEFAULT` ∧ `pt ∈ {CAUSAL_PIBT, PIBT_TF, TFOG_PIBT, TFOG_EPIBT, TFOG_EPIBTX}` → громкая ошибка (сейчас — молчаливый пустой план, B6).
4. **environment/info.hpp** — изменения enum НЕ требуются; строки парсинга (info.cpp:52-53,80-82,98-99,126-128) сохраняются — на них завязан benchmark.py.
5. **planner_metrics.hpp** — после встраивания убрать спец-кейс `active_planner_metrics` и оговорку в комментарии про «типы вне Planner-иерархии».
6. **CMakeLists.txt** — правок не нужно, НО новые .cpp в `solution/src/planner/pibt/` требуют расширения однофайлового GLOB `SOLUTION_PIBT_CLASSIC` (строка 210). Адаптеры causal/tfog не должны попасть в include-граф epibt/epibtx (иначе сломается линковка `epibtx_replay`, который эти дирекции не собирает).
