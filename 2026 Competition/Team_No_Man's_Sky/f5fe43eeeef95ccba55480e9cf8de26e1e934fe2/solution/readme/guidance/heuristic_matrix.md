# Память `HeuristicMatrix` по картам

Реализация: [`solution/src/environment/heuristic_matrix.hpp`](../src/environment/heuristic_matrix.hpp), [`heuristic_matrix.cpp`](../src/environment/heuristic_matrix.cpp); размер строки — `graph.get_nodes_size()` из [`graph.cpp`](../src/environment/graph.cpp).

**Смысл структуры.** Внешний индекс — `matrix.size() == get_map().get_size() == rows·cols + 1`. Внутренний — узел графа ориентированных перемещений: **`nodes = 1 + 4·F`**, где **F** — число свободных клеток карты (четыре ориентации на клетку плюс фиктивный индекс 0). Элементы — **`uint16_t`** (`HeuristicMatrix::kInvalidDist = 0xFFFF` — маркер недостижимости; `get()` отдаёт `uint32_t` zero-extension'ом). Запись: `matrix[target][source] = dist[source → target]`.

## Пять режимов: `Kind::{Precomputed, Lazy, Manhattan, ALT, BlockPDB}`

Один класс `HeuristicMatrix` (без virtual) с полем-перечислением `Kind`:

- **`Kind::Precomputed`** — предрасчёт строк для **всех** свободных клеток на этапе `init_hm()` (параллельно через `launch_threads(THREADS, ...)`). Полная полезная память ≈ `F·(1 + 4F)·2` байт (для больших F — порядка `8·F²`). Подходит для небольших/средних карт: `random-32-32-20`, `random-64-64-10`, `warehouse_*`, `maze-32-32-2`, `Boston_0_256` и т. п. (ранее жил в отдельном классе `HeuristicMatrixFull`/`HeuristicMatrixPrecomputed` — слито в один класс, чтобы hot-path `get()` инлайнился без vtable).
- **`Kind::Lazy`** — строки строятся **только для активных целей задач** (`env->task_pool`). На каждом планерском такте `sync_hm_targets(env)` собирает объединение `t.locations[j]+1` по всем ещё не завершённым вэйпоинтам и вызывает `HeuristicMatrix::sync_targets(active)`: недостающие Дейкстры запускаются параллельно через `launch_threads(THREADS, ...)`, а устаревшие строки освобождаются через `std::vector<uint16_t>().swap(...)`. Память ≈ `|active| · (1 + 4F) · 2` байт. Нужен для `game/orz900d`.
- **`Kind::Manhattan`** — fallback для **очень больших карт**, где даже Lazy не влезает в RAM. Пример: `iron_harvest` (F=2.2M, одна Lazy-строка ≈ 35 MiB, 10000 задач × 2 waypoint'а = **~700 GiB**). Матрицу **не хранит вообще** — `get(source_node, target_pos)` считает `|dr| + |dc|` по координатам клеток на лету. Потеря точности: стены и ориентация игнорируются, это **admissible**, но не tight эвристика. Для Greedy-scheduling ordering достаточно. Нулевая RAM, нулевое время предпросчёта. Сейчас не используется (вытеснен `ALT`/`BlockPDB` для iron), но оставлен как force-fallback через config. Активируется автоматически, когда `F > heuristic_matrix.manhattan_fallback_cells` (по умолчанию 500 000 — см. [`solution/src/utils/config.hpp`](../../src/utils/config.hpp) `kDefaults.heuristic_matrix`, env `LORR_HM_MANHATTAN_FALLBACK_CELLS`).
- **`Kind::ALT`** — A* with Landmarks + Triangle inequality. Хранит K строк `landmark_dists_[node]` от каждого landmark'а-маяка; `get(source_node, target_pos)` возвращает `max_l |dist(src, l) − dist(tgt, l)|` — строгий нижний bound (учитывает стены, в отличие от Manhattan, но даёт *приближённую*, а не точную дистанцию). Память ≈ `K × 4F × 2B`. Использовался для `iron_harvest`, где Precomputed/Lazy не помещаются.
- **`Kind::BlockPDB`** — текущий backend для **iron**. Карта бьётся на блоки `block_size × block_size` (default `kBlockSize = 6` после iron-свипа; env `LORR_HM_BLOCK_SIZE`). `block_dist_[A][B]` — walls-only BFS-дистанция между блоками; `get()` возвращает `max(manhattan(src, tgt), block_dist[bsrc][btgt])` — admissible (≤ actual) и tighter обоих. Внутри-блочные запросы — Manhattan. На iron (1800×1912 → 300×319 блоков при bs6) матрица помещается в eval RAM.

**Почему один класс без virtual.** `get(source_node, target_pos)` — самый горячий метод движка: его дёргают `epibt*`, `pibt`, `greedy_scheduler`, `shared_env_bridge` сотни тысяч раз за такт. В обоих режимах реализация `get()` идентична (`return matrix[target][source]` + четыре ASSERT'а), поэтому никакого полиморфизма он не требует. С `virtual` получался indirect call + невозможность инлайна; без — компилятор разворачивает всё до одного индексного load'а.

Режимно-специфичная логика живёт только в `sync_targets` / `add_target` / `remove_target`, которые зовутся 1 раз за такт — там ветка `if (kind_ == Kind::Precomputed) return;` в начале даёт ранний выход для предпосчитанного режима.

Выбор режима делает `init_hm(graph)` автоматически (по порядку проверок):

1. Если полная матрица ≤ `heuristic_matrix.threshold_gib` (по умолчанию **2 GiB**) → **Precomputed**.
2. Если `F > heuristic_matrix.manhattan_fallback_cells` (по умолчанию **500 000**) → **Manhattan** (карта слишком большая даже для Lazy).
3. Иначе → **Lazy**.

Пороги объявлены в [`solution/src/utils/config.hpp`](../../src/utils/config.hpp) в блоке `kDefaults.heuristic_matrix` (env-override `LORR_HM_THRESHOLD_GIB` / `LORR_HM_MANHATTAN_FALLBACK_CELLS`). Результат логируется в stderr строкой `[HM] Precomputed backend: …` / `[HM] Lazy backend: …` / `[HM] Manhattan backend: …`.

Распределение режимов по картам репо:

| Карта | F | Режим |
|-------|---|-------|
| random-32-32-20 | 819 | Precomputed |
| random-64-64-10 | 3 687 | Precomputed |
| warehouse_small | 895 | Precomputed |
| warehouse_long_corridor_large | 10 147 | Lazy |
| Boston_0_256 | 47 768 | Lazy |
| orz900d (game) | 96 603 | Lazy |
| scene_mp_2p_01 (iron_harvest) | 2 217 759 | **Manhattan** |

**Инкрементальный API** для задач (пригодится сценариям, где задачи появляются/исчезают по одной):

- `HeuristicMatrix::add_target(t)` — достроить одну строку (для `Kind::Precomputed` — no-op).
- `HeuristicMatrix::remove_target(t)` — освободить одну строку (для `Kind::Precomputed` — no-op).
- `HeuristicMatrix::sync_targets(active)` — массовая синхронизация под полный набор активных вэйпоинтов (один вызов на такт планировщика).

Для массовых обновлений — предпочтительнее `sync_targets`, он параллелит Дейкстры.

**В рантайме** держится один `std::unique_ptr<HeuristicMatrix>` под текущую карту (`get_hm()` в бридже). Вызов `get_hm()` до `init_hm()` — ASSERT 124.

## Алгоритм построения строки: bucket Dijkstra (Dial)

`HeuristicMatrix::build_row(source_pos, graph, max_edge_weight, dists)` строит один столбец матрицы — кратчайшие расстояния от каждого узла графа до любой ориентации клетки `source_pos` (обход идёт по обращённому графу действий). Используется **алгоритм Дейкстры с бакетами (Dial)** с кольцевым буфером размера `max_edge_weight + 1`.

- **`max_weight`** вычисляется один раз в конструкторе `HeuristicMatrix` методом `compute_max_weight(graph)` — проход по всем рёбрам (`graph.get_weight(node, action)`), берётся максимум ненулевого веса. Нулевые веса в `Graph` маркируют невалидные переходы и игнорируются.
- **Инвариант кольца.** В любой момент все «живые» (не финализированные) узлы в бакетах имеют тентативное расстояние в окне `[cur_dist, cur_dist + max_weight]`. Релаксация добавляет вес ≤ `max_weight`, поэтому новое расстояние не выходит за окно — индексы `new_dist % (max_weight + 1)` не конфликтуют с «соседями по кольцу».
- **Decrease-key.** Старая копия вершины остаётся в раннем бакете; при извлечении она фильтруется проверкой `dists[node] != cur_dist`. Новая копия лежит в более позднем бакете и обрабатывается позже.
- **Специальный случай `max_weight == 1`** (граф без guidance, все рёбра единичные) — build_row вырождается в обычный BFS через `std::queue`. Быстрее Dial за счёт отсутствия цикла по бакетам.

Конкретное значение `max_weight` **не захардкожено** — оно вычисляется в конструкторе `HeuristicMatrix` методом `compute_max_weight(graph)` проходом по всем рёбрам. Примеры того, откуда веса берутся:

| guidance | источник | типичный `max_weight` | ветка в `build_row` |
|----------|----------|----------------------|---------------------|
| `DISABLE` | `GraphGuidance::set_default()` — все веса = 1 | `1` | BFS |
| `ENABLE`, `MapType` без файла guidance (CITY/GAME/SORTATION/WAREHOUSE/SIMPLE/IRON_HARVEST) | пустой `GuidanceMap` → `set_default()` внутри `GraphGuidance(GuidanceMap)` | `1` | BFS |
| `ENABLE`, карты с файлом `guidance_graphs/guidance_map_*.txt` (RANDOM, RANDOM64, ROOM, MAZE) | `w1=2, w2=4, w3=6` в `GraphGuidance(GuidanceMap)` | порядка единиц | Dial |
| прямой вызов `GraphGuidance::set_grid()` / `set_warehouse()` / `set_sortation()` | `PENALTY_WEIGHT` + `OK_WEIGHT` в `graph_guidance.cpp` | сотни | Dial |

Корректность сверяется юнит-тестом [`tests/heuristic_matrix_test.cpp`](../../tests/heuristic_matrix_test.cpp) (оба режима `Kind`, обе ветки `build_row`, инкрементальный API) против эталонной heap-Дейкстры.

## Оценка памяти (только массив расстояний, без кучи при построении)

`data_bytes_precomputed = F · (1 + 4F) · 2` (для больших F ≈ **`8·F²` байт**).
`data_bytes_lazy ≈ |active| · (1 + 4F) · 2` (≈ **`8·F·|active|` байт**).

Оверхед `std::vector` (порядка десятков байт на внешнюю строку и на каждую заполненную внутреннюю) на больших картах пренебрежим по сравнению с `data_bytes`.

Ниже — **все `*.map` в репозитории** (подсчёт F по символу `'.'` в формате `type octile`). Файлы `PlanViz/example/random-32-32-20.map` и `example_problems/random32.domain/maps/random-32-32-20.map` **идентичны** (одинаковый хеш); в сумме по путям ниже дубликат учтён дважды.

| Карта (от корня репозитория) | Сетка | F (свободных) | Данные `uint16_t` (прибл.) |
|------------------------------|-------|---------------|---------------------------|
| `example_problems/simple.domain/maps/simple.map` | 3×3 | 9 | 0.65 KiB |
| `example_problems/maze.domain/maps/maze-32-32-2.map` | 32×32 | 666 | ~3.4 MiB |
| `PlanViz/example/random-32-32-20.map` | 32×32 | 819 | ~5.1 MiB |
| `example_problems/random32.domain/maps/random-32-32-20.map` | 32×32 | 819 | ~5.1 MiB |
| `PlanViz/example/warehouse_small.map` | 33×57 | 895 | ~6.1 MiB |
| `example_problems/random64.domain/maps/random-64-64-10.map` | 64×64 | 3687 | ~104 MiB |
| `example_problems/room.domain/maps/room-64-64-16.map` | 64×64 | 3646 | ~101 MiB |
| `example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map` | 140×500 | 10147 | ~0.75 GiB |
| `example_problems/city.domain/maps/Boston_0_256.map` | 256×256 | 47768 | ~17.0 GiB |
| `example_problems/game.domain/maps/orz900d.map` | 656×1491 | 96603 | ~69.5 GiB |
| `example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map` | 1912×1800 | 2 217 759 | ~36 645 GiB (~35.8 TiB) |

**Сумма по всем перечисленным путям** (11 файлов, дубликат random32 — дважды): полезная память под матрицы **~36 733 GiB** (переход с `uint32_t` на `uint16_t` storage срезал ровно вдвое). Практически всё даёт `iron_harvest`; без неё сумма порядка **~87 GiB** по данным таблицы.

**Lazy backend** (активируется при превышении `heuristic_matrix.threshold_gib`): при типовых 400 активных вэйпоинтах грубая оценка `|active| · (1 + 4F) · 2` даёт `orz900d ≈ 295 MiB`, `iron_harvest ≈ 6.6 GiB`, `Boston_0_256 ≈ 146 MiB`. После перехода на `uint16_t` storage эти числа вдвое меньше прежних `uint32_t`-оценок. Сами stub'ы (`iron_harvest_memory_stub_requested`, `game_orz_memory_stub_requested`) отключены по умолчанию, но остаются в коде и включаются только `LORR_STRAPLE_HM_FORCE_STUB=1` на случай регрессии.

Чтобы пересчитать после добавления карт: обойти `**/*.map`, распарсить `height`/`width` и строки карты, посчитать F, подставить в формулу выше.
