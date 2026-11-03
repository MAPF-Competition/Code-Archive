# Анализ зоны Environment (graph / GG / HM / DHM / map / state)

Зона: `solution/src/environment/**` (20 пар файлов, ~8.9k строк). Ветка `refactor-1/oop-hierarchy-and-params`.
Стандарт: C++20 (CMakeLists.txt:4). Все утверждения проверены чтением кода + grep по всему репо (tests/, tools/, scripts/, CMakeLists.txt).

## Карта архитектуры

### Классы и данные
| Файл | Сущность | Роль |
|---|---|---|
| `map.{hpp,cpp}` | `Map` | rows/cols + `vector<bool>` free-маска; **1-based pos** (`pos = r*cols+c+1`, pos 0 = sentinel-стена) |
| `position.{hpp,cpp}` | `Position` | (row,col,dir) в `uint16_t`x3; `move_forward/rotate/simulate`; `is_valid()` через singleton `get_map()` |
| `graph.{hpp,cpp}` | `Graph` | pos<->node (node = 4 ориентации x free cell, 1-based), to_node/to_edge/to_directed_edge/weight, `forward_edges[6]`, CSR action-reservations |
| `graph_guidance.{hpp,cpp}` | `GraphGuidance`, `WarehouseZoneWeights` | weight[pos][dir][action]; программные построители `set_warehouse/set_game/set_iron/set_city/set_random/set_room/set_maze/set_grid/set_walls`; text-IO (`operator>>`/`<<`, sentinel `x`=BLOCKED_WEIGHT) |
| `guidance_map.{hpp,cpp}` | `GuidanceMap` | char-карта стрелок `>v<^.@`; **фактически рудимент** (см. «Мёртвый код») |
| `gg_topology_passes.{hpp,cpp}` | free fn `apply_gg_topology_passes` | env-гейченные пассы contraflow/vertex-delay/bridge/ERS-one-way поверх готового GG |
| `map_topology.{hpp,cpp}` | `topology::bridge_edges`, `ers_filter_one_way` | Tarjan-мосты + SCC-фильтр one-way блоков (итеративные, preprocess-only) |
| `heuristic_matrix.{hpp,cpp}` | `HeuristicMatrix` (Kind: Precomputed/Lazy/Manhattan/ALT/BlockPDB) | статическая дистанция; невиртуальный tagged-union, hot `get()` в хедере |
| `dynamic_heuristic_matrix.{hpp,cpp}` | `DynamicHeuristicMatrix` | congestion-Дейкстра по целям; COW-строки `shared_ptr<const Row>` + mutex; **2 синглтона** (planner + scheduler) |
| `partition_dynamic_heuristic_matrix.{hpp,cpp}` | `PartitionDynamicHeuristicMatrix` | тот же DHM на графе партиций (для iron); + диагностика `run_dhm_comparison` |
| `movement_heatmap.{hpp,cpp}` | `MovementHeatmap` | per-cell badness, double-buffer WRITE(`badness_`)/READ(`published_`) |
| `dynamic_graph_guidance.{hpp,cpp}` | `DynamicGraphGuidance` | направленный flow-штраф per (cell,dir); та же double-buffer дисциплина |
| `priority_field.{hpp,cpp}` | `PriorityField` | per-cell множители приоритета агентов (WAREHOUSE-перекрёстки / PRIORITY-блок файла) |
| `cell_openness.{hpp,cpp}` | free fn `get_cell_constrainedness(radius)` | ленивый одноразовый расчёт «узости» клеток |
| `robot.{hpp,cpp}` / `task.{hpp,cpp}` / `state.{hpp,cpp}` | `Robot/Robots`, `Task/TaskPool`, `State` | снапшот-типы для планировщиков/шедулеров |
| `environment.hpp` | `struct straple::Environment` | **legacy-порт env** ТОЛЬКО для causal_pibt/tfog_pibt (заполняется в planner_dispatch: `g_causal_env`, `g_tfog_env`); не путать с `SharedEnvironment` |
| `environment_series.hpp` | header-only stats-sink | клон паттерна `executor_series`/`scheduler_series`/`executor/epibtx_series` |
| `info.{hpp,cpp}` | все enum-оси + `string_to_*`/`*_to_string` + `infer_test_type` + глобалы `get_map_type()/get_test_type()` | контрактный файл (правит зона contracts) |
| `action_model.{hpp,cpp}` | `ActionType/DirectionType`, `action_to_char` | базовые константы |

### Синглтоны зоны (13 шт.) и порядок инициализации
Писатель у всех preprocess-синглтонов один — `bridge::ensure_backend` (main-поток, первый plan-вызов), строгий порядок:
`get_map_type()` (bridge:240-252) -> `get_map().load_from_lorr_grid` (:394) -> `get_gg()` (:449/:451/:491) -> `apply_gg_topology_passes` (:515) -> `get_priority_field()` (:530-599) -> `get_graph() = Graph(map, gg)` (:724) -> `init_hm(graph, 0)` (:731). Второй писатель — `epibtx_snapshot.cpp::epibtx_rebuild_globals` (replay-путь, та же последовательность) и тесты.

Динамические синглтоны: `get_movement_heatmap()`, `get_dynamic_gg()`, `get_dynamic_hm()`, `get_scheduler_dynamic_hm()`, `get_partition_dynamic_hm()` — single-owner дисциплина задокументирована в шапках (main пишет WRITE-буфер, publish только при idle-воркере, DHM-строки COW под mutex). `get_cell_constrainedness` и `largest_component_mask` — ленивые magic-static с корректной синхронизацией.

**Hazard дизайна (не активный баг):** обращение к любому геометрическому API до `load_from_lorr_grid` = UB: `Position::Position(pos,dir)` делит на `get_map().get_cols()` (position.cpp:10) — при cols==0 это integer division by zero. `get_hm()` единственный защищён ASSERT (heuristic_matrix.cpp:1786); `get_map()`/`get_graph()` возвращают пустые объекты молча.

### Диспатч GraphGuidanceType (ось `--gg`) — все 4 режима работают
Резолюция в bridge (shared_env_bridge.cpp:397-515), проверено end-to-end:
- `DISABLE` -> нейтральный `GraphGuidance(rows, cols)` (все веса 1), авто-файл не читается, topology-пассы пропускаются (:514);
- `ENABLE` -> авто-файл `solution/guidance_graphs/<map_basename>.txt` если существует, иначе программный `GraphGuidance(map_type, map)`;
- `FILE` -> только файл (авто-путь или `LORR_LOAD_GG`); нет файла -> нейтральный;
- `PROGRAM` -> программный; авто-файл игнорируется, **но явный `LORR_LOAD_GG` перетирает и PROGRAM, и DISABLE** (bridge:497-508) — см. «Устаревшие комментарии» (info.hpp это отрицает).
Валидация файла: маркер `GG`, dims == map, `x` = BLOCKED_WEIGHT; при BLOCKED set_warehouse проверяет сильную связность и деградирует блоки до penalty (graph_guidance.cpp:509-586). `PriorityFieldType` — зеркальная ось, резолвится там же (bridge:522-599).
Программный построитель — if-chain по MapType в кторе `GraphGuidance(MapType, const Map&)` (graph_guidance.cpp:1328-1361): WAREHOUSE/GAME/CITY/IRON/RANDOM/ROOM/MAZE — свои `set_*` + `set_walls`; else (фактически только SIMPLE) — через `GuidanceMap`.

### Границы виртуализации (перф-инвариант)
- `HeuristicMatrix::get()` — самый горячий вызов программы (per-agent/per-op циклы EPIBT*/scheduler, миллионы за тик). Сознательно НЕвиртуальный tagged-union с ветвлением по `kind_` в хедере (hpp:51-56 объясняет). **Переводить Kind'ы в подклассы с virtual get() НЕЛЬЗЯ** — девиртуализационный регресс в главном hot-path. Допустимая чистка — только декомпозиция ктора (см. план).
- `DynamicHeuristicMatrix::get/get_row`, `MovementHeatmap::get`, `DynamicGraphGuidance::penalty`, `PriorityField::get` — тоже per-op читатели; остаются невиртуальными inline.
- Построители (GG set_*, HM ctor, topology passes) — один вызов на процесс; здесь любой диспатч (таблица/switch/стратегия) бесплатен.

### Подключение к CMake
`environment/*.cpp` — `file(GLOB ... CONFIGURE_DEPENDS)` (CMakeLists.txt:197) c `REMOVE_ITEM environment.cpp answer.cpp` (:198-200 — уже стейл, файлы удалены в PASS 2). Линкуется в 4 таргета: `lifelong`, `epibtx_replay`, `heuristic_matrix_test`, `heuristic_matrix_benchmark`. Новые/удаляемые .cpp в environment/ и utils/ правок CMake НЕ требуют (GLOB); переименования публичных символов задевают `tests/heuristic_matrix_test.cpp`, `tests/heuristic_matrix_benchmark.cpp` (get_map/get_gg/get_graph/load_from_lorr_grid/Kind::*/sync_targets/add_target/operator>>), `tools/epibtx_replay.cpp` (Robots + snapshot-глобалы), формат дампа GG читает `scripts/visualize_gg.py`.

## Нарушения наследования

Классического анти-паттерна «класс X держит другой X и делегирует» в зоне НЕТ. Найденные отступления от идеала:

1. **`HeuristicMatrix` — 5 режимов в одном классе** (heuristic_matrix.hpp:59-470): ctor на ~410 строк с if-else по Kind (cpp:163-571), get() с цепочкой `if (kind_ == ...)` (hpp:136-307), поля всех пяти режимов вперемешку (matrix_flat_ / matrix_ / landmarks_ / block_dist_ / cell_cluster_). Это НЕ кандидат на virtual (см. перф-инвариант), но кандидат на структурную чистку: приватные `build_precomputed_() / build_lazy_() / build_alt_() / build_blockpdb_()` + вынос diagnostics (run_block_pdb_diagnostics / run_blockpdb_diraware_diagnostics / validate_blockpdb_against_exact, ~430 строк) в отдельный `heuristic_matrix_diagnostics.cpp`.
2. **`GraphGuidance` — god-object построителей** (graph_guidance.cpp: 1517 строк): хранилище весов + 10 map-специфичных построителей + warehouse-зонирование (~450 строк со своим анонимным namespace) + IO в одном классе; диспатч — if-chain в кторе (:1328-1361). Идеал: `GraphGuidance` = хранилище+get/set+IO; построители — свободные функции `gg_builders::build_<map>(GraphGuidance&, const Map&)` + одна таблица `MapType -> builder` (аналог фабрики; вызов 1 раз на процесс — можно и switch).
3. **`GuidanceMap` — мёртвая прослойка** (см. «Мёртвый код»): if-chain по MapType, из которого жива только ветка SIMPLE с пустым `set_simple`.
4. **`TaskPool` смешивает контейнер и генератор задач** (task.hpp:19-54): pool + `task_targets/next_task/task_counter` + `gen_const_next_task` + `operator>>` — генераторная половина мертва (см. ниже), после удаления класс становится чистым контейнером.
5. **Резолюция GraphGuidanceType/PriorityFieldType живёт в bridge**, а не рядом с GraphGuidance (bridge:397-515, 522-599). Для оси `--gg ENABLE PROGRAM FILE DISABLE` всё уже работает; чистовой вариант — фабрика `resolve_graph_guidance(GraphGuidanceType, MapType, const Map&, rows, cols) -> GraphGuidance` в environment/, bridge оставляет себе только env `LORR_LOAD_GG`/`LORR_DUMP_GG` обвязку (правка на стороне bridge-зоны — согласовать).
6. **`straple::Environment`** (environment.hpp) — не «окружение», а порт-view для causal_pibt/tfog_pibt; лежит в environment/ и провоцирует путаницу с SharedEnvironment. Переезд в planner/ (напр. `planner/port_environment.hpp`) — решение planner-зоны; со стороны environment возражений нет.

## Баги

Активных data race / UB в живых путях зоны НЕ найдено (проверял двойную буферизацию heatmap/dyn-GG, COW-строки DHM, magic-statics, backward-Дейкстры, границы карт — Position-подход и row/col-арифметика везде с bounds-check, торо-wrap отсутствует; `bridge_edges`-битмаска корректна и для cols==1 — map_topology.cpp:55-66). Найденное:

1. **[latent, low] `HeuristicMatrix::get()` Lazy-fallback может замаскироваться под sentinel** — heuristic_matrix.hpp:301-303: `return manhattan * max_weight_;` без клампа. При `manhattan*max_weight_ == 65535` caller увидит ровно `kInvalidDist` («недостижимо»), при больших значениях — «почти sentinel». В `DynamicHeuristicMatrix::row_dist` (dynamic_heuristic_matrix.cpp:387-389) аналогичный случай закламплен до `kInvalidDist - 1` — Lazy-ветке нужен тот же кламп. Прод-эффект ~0 (Lazy в проде не выбирается, см. «Мёртвый код»), но это ловушка при реанимации Lazy. conf 8.
2. **[latent, low] `Position(uint32_t pos, uint32_t dir)` при pos==0** — position.cpp:9-14: `(pos - 1)` underflow; `ASSERT(pos < get_map().get_size())` НЕ отсекает pos==0. Все живые вызовы передают pos>=1 (grep по Graph/HM/DHM/GG), с ASSERT=ON ловится вторичным `row < rows`; с ASSERT=OFF — мусорная Position. Дешёвый фикс: `ASSERT(0 < pos && ...)`. conf 8 (что все живые вызовы >=1 — выборочно проверено, не исчерпывающе).
3. **[design-hazard] однопоточная дисциплина `DynamicHeuristicMatrix::recompute`** — dynamic_heuristic_matrix.cpp:298-311: приоритетная фаза читает `rows_` БЕЗ `rows_mtx_` (комментарий честно объявляет single-writer инвариант). Сейчас безопасно (writer ровно один: STEP-worker для `get_dynamic_hm`, congestion_owner для scheduler-инстанса; конкуренты — только читатели под локом). Второй конкурентный `recompute` того же инстанса = UB. Лок здесь холодный — рекомендую взять его и снять инвариант с человека. conf 9 (по коду), риск сегодня 0.
4. **[cosmetic] неверный контейнер в ASSERT** — graph.cpp:288: `get_weight` проверяет `node < to_edge.size()` вместо `weight.size()` (размеры совпадают — не стреляет). conf 10.
5. **[cosmetic, -Wreorder] порядок mem-init != порядку объявления** — graph_guidance.cpp:1324, :1328-1329, :1363-1364: `graph` объявлен раньше `rows/cols` (hpp:57-60), в init-list идёт последним. НЕ баг (инициализаторы используют параметры конструктора, не члены), но генерирует -Wreorder и провоцирует будущую ошибку при замене `map.get_rows()` на член. conf 9.
6. **[trap, documented] `get_cell_constrainedness(radius)` игнорирует radius после первого вызова** — cell_openness.cpp:13-24: поле строится один раз, повторный вызов с другим radius молча вернёт старое. Задокументировано в hpp:21-22, но ASSERT на совпадение radius стоил бы одну строку. conf 9.
7. **[cross-zone, справка]** тороидальный риск `orientation_moves` (`-env->cols` для NORTH) живёт в `solution/src/executor/executor.hpp:20` — зона executor; в environment-зоне все соседние клетки берутся через `Position`/row-col-bounds, wrap исключён. conf 9.

## Клоны

1. **Шесть walls-only BFS в одном файле** — heuristic_matrix.cpp: `find_largest_component_first_cell` (:64-115), `physical_bfs_reachable_cells` (:117-155), BlockPDB-ctor BFS (:479-515), `exact_bfs_dist` (:603-644), `grid_bfs_from` (:879-920), `grid_bfs_dist` (:1035-1080) + **седьмой и восьмой** — cluster-grow в HM-кторе (:307-342 naive, :344-407 compact) ~= `PartitionDynamicHeuristicMatrix::build_partitions` grow (partition_dynamic_heuristic_matrix.cpp:64-103). Все повторяют один и тот же паттерн `kDirRow/kDirCol + bounds + is_free`. План: `environment/grid_bfs.hpp` (header-only): `inline for_each_free_neighbor(map, pos, fn)` + `grid_bfs(map, seeds, on_visit)`; сначала переписать холодные (диагностики, компоненты), ctor-BFS BlockPDB — отдельным шагом с проверкой preprocess-времени.
2. **`set_iron`/`set_game` (snake-часть) == `set_grid(penalty, ok, 1, 1)`** — graph_guidance.cpp:116-133 и :604-621 байт-в-байт повторяют :68-94 при sections=1 (проверено: `flip == false` для всех x при row_sections=1). Заменяются одним вызовом. conf 9.
3. **Центр-BFS-бамп `set_room` ~= `set_maze`** — graph_guidance.cpp:1081-1181 и :1217-1306: поиск старта у центра + BFS + линейный бамп — двойник ~65 строк. Вынести `apply_center_distance_bump(far_peak, far_peak_rot, far_peak_wait, skip_predicate)`.
4. **env-парсеры** — `env_u32` дважды в зоне (graph_guidance.cpp:21-32, gg_topology_passes.cpp:20-31, идентичны), `env_double` (priority_field.cpp:13-24), плюс `rolling_executor::env_bool/env_int` (executor) и canonical `parse_*_env` (utils/config.cpp). Нужен общий `utils/env.hpp` (контракт с utils-зоной), env-зависимые точки зоны переключить на него.
5. **`environment_series.hpp` — четвёртый экземпляр series-паттерна** (executor_series.hpp, scheduler_series.hpp, executor/epibtx_series.hpp): mutex+vector+aggregate+observe под LORR_STATS, различаются только полями записи. Кандидат на `utils/series_sink.hpp` — `template<class Record, class Aggregate>` + сериализация остаётся в src/motion_metrics.cpp (motion_metrics.cpp модифицируем, но осторожно). Низкий приоритет, кросс-зонный.
6. **Backward-Дейкстра ядро HM vs DHM** — `HeuristicMatrix::build_row` (heuristic_matrix.cpp:1307-1542, u16 + ASSERT-overflow + verify) и `DynamicHeuristicMatrix::build_row` (dynamic_heuristic_matrix.cpp:53-173, u32 + penalty + dyn_gg) делят реверс-энумерацию предшественников и Dial-ring. Дедуп возможен только шаблоном (инлайн, без virtual — build_row вызывается F раз на построении и на каждом recompute). Риск выше пользы — рекомендую задокументированное «осознанное дублирование» либо общий `relax_predecessors(node, fn)`-хелпер в хедере; полный merge — вне этого PR.
7. **Манхэттен-по-pos** повторён ~7 раз (hpp:156-161, :227-234, :296-302, cpp:647-652, :697-702 и т.д.) — однострочный inline `manhattan_between_cells(pos_a, pos_b, cols)` в grid_bfs.hpp закроет.
8. **Двойная буферизация MovementHeatmap vs DynamicGraphGuidance** (begin_commit stamp-gate + decay + publish + read_max) — идентичная дисциплина двух классов; допустимо оставить (семантика полей разная), при желании — `DoubleBufferedField<T>`.

## Мёртвый код

Все пункты проверены grep-ом по solution/, src/, inc/, tests/, tools/, scripts/, CMakeLists.txt.

1. **`TaskPool`-генератор**: `gen_const_next_task` (task.hpp:51, task.cpp:54-64) — 0 вызовов; `operator>>(istream, TaskPool)` (task.hpp:53, task.cpp:66-81) — 0 вызовов; члены `task_targets/next_task/task_counter` (task.hpp:22-28) живут только в этих двоих. Остатки удалённого standalone (environment.cpp/answer.cpp удалены в PASS 2). Бонус: в мёртвом коде сидел latent `% task_targets.size()` при пустом векторе (task.cpp:58). Удалить блоком.
2. **`Robots::operator>>`** (robot.hpp:64, robot.cpp:52-73) — 0 вызовов (grep `>> robots`, `operator>>(...Robots` — только decl/def). Тот же standalone-остаток.
3. **`GuidanceMap` — на ~70% мёртв**: единственный конструктор-вызов — graph_guidance.cpp:1358 в else-ветке, куда доходит только `MapType::SIMPLE` (ROOM/MAZE перехвачены выше на :1346-1351). Следствие: `set_room`/`set_maze`/`load_guidance_file` (guidance_map.cpp:11-16, 30-36) недостижимы, файлы `solution/guidance_graphs/guidance_map_{room,maze}.txt` — сироты; `operator<<` (guidance_map.cpp:87-93) — 0 вызовов; `set_city/set_game/set_warehouse/set_simple/set_iron_harvest` — пустые тела (:18-28, :38-39). Живое ядро: ctor(SIMPLE) -> все '.', стены '@' -> `GraphGuidance(GuidanceMap)`. Внимание при чистке: путь SIMPLE даёт веса w1=2 (не 1!) — graph_guidance.cpp:1375-1381; замена на нейтральный all-1 изменила бы max_weight (Dial->BFS) и абсолютные HM-значения — при упрощении сохранять w=2 байт-в-байт.
4. **`utils/dsu.{hpp,cpp}` (класс DSU)** — 0 использований во всём дереве; единственная ссылка — мёртвый `#include <utils/dsu.hpp>` в map.cpp:4. dsu.cpp компилируется впустую (GLOB utils). Удалить пару + include (файл в utils-зоне — согласовать, включаю, т.к. якорь-инклюд мой).
5. **Config-ручка `heuristic_matrix.threshold_gib` мертва**: парсится (config.cpp:540) и печатается (config.cpp:688), но НЕ читается ни в одной логике — `init_hm` выбирает backend по MapType (heuristic_matrix.cpp:1703-1746). Удалить поле+parse (правка contracts-зоны) либо реализовать; рекомендую удалить — политика по MapType выстрадана (iron=BlockPDB, orz=Precomputed u16).
6. **`Kind::ALT` в проде недостижим**: init_hm никогда не выбирает ALT (iron -> BlockPDB/Manhattan, прочее -> Precomputed; ветки cpp:1705-1746 исчерпаны). Живёт только в tests/heuristic_matrix_test.cpp:423-424. Следствия: параметр `landmark_hint` всей цепочки (init_hm -> ctor -> pick_landmarks) в проде всегда 0 (оба вызова: bridge:731, epibtx_snapshot.cpp:299); ветка cpp:1761-1767 мертва; смысл `config.alt_landmarks` подменён — на iron это флаг «0=Manhattan, >0=BlockPDB» (cpp:1713-1719), а не K. НЕ предлагаю удалять ALT-механику в этом PR (валиден как эксперимент/тест), но: починить комментарии, переименовать/задокументировать `alt_landmarks`-гейт — решение contracts-зоны.
7. **`Kind::Lazy` в проде недостижим** (та же init_hm-политика); жив в тестах и бенчмарке. Оставить (страховочный backend + тестовое покрытие Dial/BFS), но снять с него ложную документацию (см. ниже).
8. **CMakeLists.txt:198-200** — `REMOVE_ITEM environment.cpp answer.cpp` для файлов, удалённых в PASS 2; no-op. Удалить foreach.

## Перф

1. **Не трогать hot get()-ы** (главное): `HeuristicMatrix::get`, `DHM::row_dist`, `MovementHeatmap::get`, `DynamicGraphGuidance::penalty`, `Graph::get_*` — инлайн/невиртуальные; любое ООП-переустройство здесь запрещено. `Graph::get_action_reservation` (graph.cpp:218-231) — CSR-view без аллокаций, оставлен как есть.
2. **ASSERT-ы в hot `get()` реально исполняются в submission**: compile.sh:34 ставит `-DLORR_ENABLE_ASSERT=ON`, т.е. 3-4 сравнения на каждый вызов HM::get (hpp:274-277 и др.) НЕ выпадают. Это осознанный трейдофф (loud-fail на eval), но комментарий hpp:133-135 («compiler can fold the ASSERTs away in release builds») вводит в заблуждение. Дёшево: переупорядочить ветвление get() так, чтобы Precomputed (главный прод-режим) проверялся первым, а не четвёртым (hpp:137->266) — косметика, ветка предсказуема.
3. **`Graph::Graph` — `std::map<pair,uint32_t>` для дедупа рёбер** (graph.cpp:31-32): на iron ~4.4M/8.8M вставок с red-black аллокациями — секунды preprocess. Плотные id нужны (used_edge-массивы планеров сайзятся по edges_size), но дедуп можно сделать двухпроходно по соседям без map (id по каноническому направлению E/S: подсчёт -> префикс-суммы) или хотя бы `unordered_map` + reserve. Только preprocess-время, приоритет средний.
4. **`GraphGuidance` память**: `vector<array<array<uint32,4>,4>>` = 64 Б/клетку; iron 3.44M клеток ~ 220 MB на объект, который после Graph-build нужен только для дампа/бампов. Не критично (128 GB сервер), фиксирую как факт.
5. **`init_hm` DEBUG_LOG врёт о памяти BlockPDB** (heuristic_matrix.cpp:1729): `num_blocks * num_blocks * 2` — матрица давно треугольная (N(N+1)/2, cpp:438-440), лог завышает вдвое.
6. **`set_game` density-скан** (graph_guidance.cpp:637-663): O(rows*cols*49) по 656x1491 ~ 48M итераций однократно — терпимо; при желании считается за O(rows*cols) префикс-суммами. Не приоритет.
7. **Расход памяти Graph на iron** (13.6M узлов): to_node/to_edge/to_directed_edge/weight 4x16 Б/узел ~ 870 MB + forward_edges 24 Б/узел ~ 326 MB + action-resv CSR ~ 1.1 GB — соответствует комментариям (hpp:54, :66).

## Устаревшие комментарии / доки (чинить, не удалять)

1. heuristic_matrix.hpp:472-475 + shared_env_bridge.cpp:378: «init_hm auto-selects Precomputed vs Lazy … threshold_gib» — ложь, выбор по MapType (cpp:1703-1746). Также hpp:32-35 «Lazy … Используется как backup для GAME» и hpp:45-49 «Manhattan … Сейчас не используется (вытеснен ALT-ом)» — Manhattan как раз живой fallback iron при `alt_landmarks=0`, ALT — нет.
2. tests/heuristic_matrix_benchmark.cpp:17: «Kind выбирается по политике init_hm(): GAME/IRON_HARVEST -> Lazy» — стейл (GAME->Precomputed, IRON->BlockPDB).
3. CMakeLists.txt:403-404: «сверяет HeuristicMatrixPrecomputed и HeuristicMatrixLazy» — таких классов нет, есть Kind-ы.
4. info.hpp:192-193 (`PROGRAM` — «файл игнорируется») и :202-207 — не упоминают, что явный `LORR_LOAD_GG` перетирает PROGRAM и DISABLE (bridge:497-508). Дописать.
5. graph_guidance.cpp:1353-1357: «GuidanceMap::set_<map> либо читает .txt со стрелками (room, maze)…» — room/maze до GuidanceMap больше не доходят.
6. config.hpp:1702-1708: «alt_landmarks … Используется только когда init_hm() выбирает Kind::ALT» — фактически гейт Manhattan/BlockPDB на iron.
7. heuristic_matrix.cpp:1306 / hpp:100-103: «С GG=ENABLE … PENALTY_WEIGHT=200 … на orz 429K — overflow» — set_game давно использует PENALTY=8 (graph_guidance.cpp:602), пример устарел (сам ASSERT 182 нужен и остаётся).
8. readme/guidance/heuristic_matrix.md:23,96 и readme/problem/timing_and_tracks.md:324 — повторяют мёртвую threshold_gib-политику; обновить вместе с кодом.

## План рефакторинга (шаги)

Каждый шаг компилируем по построению; сборка/смоук — только `scripts/run_remote.sh` после волны. GLOB для environment/ и utils/ -> новые/удаляемые .cpp без правок CMake.

1. **ENV-1. Удаление мёртвого кода** (risk: low). task.{hpp,cpp} (генераторный блок + operator>>), robot.{hpp,cpp} (operator>>), guidance_map.{hpp,cpp} (set_room/set_maze/load_guidance_file/operator<< + пустые set_* -> упростить ctor до «SIMPLE-neutral», сохранив '@'-заполнение и ASSERT 217 для не-SIMPLE), map.cpp (dsu-include), utils/dsu.{hpp,cpp} (удалить, согласовать с utils-зоной), CMakeLists.txt:198-200 (REMOVE_ITEM foreach). Файлы-сироты guidance_map_{room,maze}.txt — удалить или пометить legacy в readme/guidance.
2. **ENV-2. Стейл-комменты и доки** (risk: low). heuristic_matrix.hpp/cpp, info.hpp, graph_guidance.cpp, config.hpp (текст — согласовать с contracts-зоной), tests/heuristic_matrix_benchmark.cpp, CMakeLists.txt, readme/guidance/heuristic_matrix.md, readme/problem/timing_and_tracks.md — по списку выше.
3. **ENV-3. Микро-фиксы** (risk: low). position.cpp (ASSERT 0<pos), graph.cpp:288 (weight.size()), heuristic_matrix.hpp Lazy-fallback кламп `min(manhattan*max_weight_, kInvalidDist-1)`, dynamic_heuristic_matrix.cpp:298-311 (взять rows_mtx_ на приоритетную фазу), cell_openness.cpp (ASSERT на совпадение radius), graph_guidance.hpp (порядок объявления членов graph/rows/cols -> как в init-list).
4. **ENV-4. Декомпозиция HeuristicMatrix ctor + вынос диагностик** (risk: medium — большой code-motion в живом файле). heuristic_matrix.{hpp,cpp} -> приватные build_*_(); новый environment/heuristic_matrix_diagnostics.cpp (run_block_pdb_diagnostics, run_blockpdb_diraware_diagnostics, validate_blockpdb_against_exact, run_dhm_comparison из partition_*). Поведение байт-в-байт, get() не трогается.
5. **ENV-5. grid_bfs.hpp — дедуп BFS** (risk: medium; hot preprocess — после шага смоук + сравнение preprocess-времени в логах). Новый environment/grid_bfs.hpp (inline for_each_free_neighbor / grid_bfs / manhattan_between_cells); переписать: find_largest_component_first_cell, physical_bfs_reachable_cells, диагностики HM, build_partitions; BlockPDB-ctor BFS — последним, при равном preprocess-времени.
6. **ENV-6. GG-builders split** (risk: medium — чистый перенос ~900 строк). Новые environment/gg_builders.{hpp,cpp} (set_grid/game/iron/city/random/room/maze как free-функции над GraphGuidance&) + environment/gg_builder_warehouse.cpp (WarehouseLayout + set_warehouse + WarehouseZoneWeights); GraphGuidance остаётся хранилище+IO; ctor(MapType) -> одна таблица/switch. Попутно: set_iron/set_game -> set_grid(p,ok,1,1); общий apply_center_distance_bump. Выход GG обязан быть байт-идентичен (сравнить LORR_DUMP_GG до/после на warehouse+game+maze).
7. **ENV-7. env-парсеры -> utils/env.hpp** (risk: low; контракт с utils-зоной). Заменить env_u32 x2 и env_double на общий хелпер; лог-строки конфиг-резолюции не менять.
8. **ENV-8 (опционально, вне первой волны).** series-шаблон utils/series_sink.hpp (кросс-зона executor/scheduler/environment + src/motion_metrics.cpp); фабрика resolve_graph_guidance в environment (перенос из bridge — только вместе с bridge-зоной); судьба threshold_gib/alt_landmarks — по решению contracts.

Порядок: ENV-1..3 независимы и параллельны другим зонам; ENV-4..6 — последовательно внутри зоны (общие файлы); ENV-7 — после появления utils/env.hpp.

## Требования к общим контрактам

1. **info.hpp (contracts-зона)**: enum-оси зоны уже полные (GraphGuidanceType/PriorityFieldType = DISABLE/ENABLE/FILE/PROGRAM, все режимы реально работают). При введении X-macro/таблицы осей — не менять текстовые имена значений (их знают benchmark.py, имена out_*.json и guidance-файлы). Дописать в комментарии PROGRAM/DISABLE поведение LORR_LOAD_GG-override.
2. **config.{hpp,cpp} (contracts-зона)**: удалить (или реализовать) `heuristic_matrix.threshold_gib`; переосмыслить `alt_landmarks` (сегодня — гейт Manhattan/BlockPDB на iron, а не K); env-нейминг зоны уже канонический LORR_*.
3. **utils (utils-зона)**: подтвердить удаление dsu.{hpp,cpp}; добавить utils/env.hpp (env_u32/env_double/env_bool/env_int) — на него переезжают graph_guidance.cpp, gg_topology_passes.cpp, priority_field.cpp (и executor по их желанию); опционально utils/series_sink.hpp.
4. **bridge-зона**: комментарий shared_env_bridge.cpp:378 (threshold_gib) — стейл; при желании перенести resolve-GG-фабрику в environment (сигнатуру даю, перенос — их файл). Порядок init-цепочки (map->gg->passes->priority->graph->hm) менять нельзя.
5. **Перф-инвариант для всех зон**: никакой виртуализации HeuristicMatrix::get / DHM::get_row / MovementHeatmap::get / Graph::get_* — это per-op hot-path; вирт-граница проходит по planner/scheduler/executor get_impl-уровню, environment остаётся plain-inline.
6. **Тесты/тулзы как call-sites**: tests/heuristic_matrix_test.cpp, tests/heuristic_matrix_benchmark.cpp, tools/epibtx_replay.cpp, scripts/visualize_gg.py (формат дампа GG/PRIORITY) — любые переименования публичных символов environment-зоны требуют их обновления в том же шаге.
