# Graph Guidance — анализ и идеи

> **Статус реализации (2026-07-02, UNVERIFIED — ждёт прогонов):** GG-30 —
> ablation СДЕЛАН 2026-06-30 ([results.md](results.md): warehouse ×2.5, orz
> +33%, dense +18-36%, bos −1.8%, плюс найден и закрыт баг DISABLE).
> Реализованы в коде (default-off): GG-16/17+GG-19 (направленный dynamic GG),
> GG-05 (contraflow/vertex-delay пассы), GG-03 (bridges), GG-09 (one-way+ERS),
> GG-26/GG-25 (env-профили GAME/IRON/CITY), GG-28 (`scripts/gg_bake_heatmap.py`
> поверх C++-двухпрохода `LORR_HM_CONGESTION_DUMP/LOAD`), DHM-докрутка
> (post-solve race fix, `dijkstra_use_dyn_gg`), heat-priority. Сводка и
> env-ручки — [dynamic_gg.md](dynamic_gg.md). ⚠ Вывод GG-32 «W-плоскость —
> dead-code» ОПРОВЕРГНУТ по коду: op_weight читает W-веса при
> `op_weight_lambda>0` (см. поправку в [improve.md](improve.md)) — W-генерацию
> не удаляем.

> **TL;DR.** GG у нас — это статический per-map overlay весов рёбер
> `graph[pos][dir][action]` (`graph_guidance.hpp:24`), построенный один раз на
> preprocess по диспатчу `MapType` (snake-flow + локальные штрафы), **ENABLE по
> умолчанию** (`config.hpp:2338`). Его читают и HM-Dijkstra (через `Graph::weight`),
> и EPIBTX-`op_weight`. Главный вывод ревью литературы (TFOG / GGO / Online-GGO /
> MGGO / LTM / CMPP): представление у нас **правильное и полное** (superset
> edge-weight графа GGO; `BLOCKED_WEIGHT` = strict one-way MGGO), но конструкция —
> ровно та «manually designed crisscross», которую все эти работы обходят.
> **Топ-рекомендация по приоритету: не дорогой offline-CMA-ES и не полный online-rebuild,
> а (1) дешёвый статический congestion-cost член из TFOG/CMPP, запечённый в `set_*()`
> на bottleneck-клетках (GG-05), плюс (2) лёгкий LTM-style / anticipatory динамический
> overlay поверх существующей DHM-каденции (GG-19/GG-16), оба default-off и gated
> `*_RANDOM_ONLY`-паттерном.** Прежде чем что-либо мерить — нужен ablation GG
> ENABLE vs DISABLE по всем картам (GG-30), которого в проекте ещё нет.

---

## Что такое GG и как устроен у нас — точно по коду

**Структура данных.** `GraphGuidance` хранит
```cpp
// graph_guidance.hpp:24
std::vector<std::array<std::array<uint32_t, DIRECTIONS_NUM>, ACTIONS_NUM>> graph;
```
То есть на каждую клетку — таблица весов по `dir × action`. Доступ — через
`get()`:
```cpp
// graph_guidance.cpp (тело GraphGuidance::get)
return graph[p.get_pos()][p.get_dir()][action];
```
- `pos` ∈ [1, rows·cols] (0 — sentinel, не используется);
- `dir` ∈ {0,1,2,3} = {EAST, SOUTH, WEST, NORTH} — куда смотрит агент;
- `action` ∈ {0,1,2,3} = {FORWARD, ROTATE, COUNTER_ROTATE, WAIT};
- значение — `uint32_t` стоимость действия.

> **Нюанс кода (не баг по поведению, но рассинхрон).** Тип объявлен как
> `array<…, DIRECTIONS_NUM>` (внутренний) внутри `array<…, ACTIONS_NUM>`
> (внешний), а `get()` индексирует `graph[pos][dir][action]` — то есть фактически
> внешний индекс = `dir`, внутренний = `action`. Поскольку `DIRECTIONS_NUM ==
> ACTIONS_NUM == 4`, это безвредно, но комментарий `// weight[pos][dir][action]`
> и порядок template-аргументов формально не совпадают. Истина поведения — по
> `get()`: семантически это `graph[pos][dir][action]`. Стоит выровнять
> объявление (свопнуть `DIRECTIONS_NUM`/`ACTIONS_NUM`) под комментарий — чисто
> читаемость.

`BLOCKED_WEIGHT = UINT32_MAX` (`graph_guidance.hpp:20`) — sentinel «действие
запрещено». При построении графа ребро для такого `(pos,dir,action)` **не
создаётся**:
```cpp
// graph.cpp:41-51
const uint32_t w = gg.get(p, action);
if (w == BLOCKED_WEIGHT) { continue; }   // ребро не создаётся
weight[node][action] = w;
```
Это единственное место, где GG влияет на **связность** (а не только на стоимость).
`BLOCKED_WEIGHT` структурно эквивалентен strict one-way ребру (∞ вес) из MGGO.

**Память.** O(rows·cols·16·4 B). ~1 MB на 64×64, ~14 MB на 256×256, ~порядка
сотен MB на iron 1800×1912. Влезает в eval-budget ~128 GB; per-cell, без
partition. (Замечание: цифра «~400 MB на iron» из digest правдоподобна, но
конкретно не верифицировал по коду — не критично, бюджету не угрожает.)

**Построение — один раз на preprocess.** В `bridge::ensure_backend`
(`shared_env_bridge.cpp:367+`) цепочка приоритетов загрузки:
1. явный `LORR_LOAD_GG=<файл>` → парсинг `.txt`-дампа;
2. авто-дискавери `solution/guidance_graphs/<map_basename>.txt`, если есть;
3. программный дефолт `GraphGuidance(MapType, Map)` — диспатч по типу карты.

Диспатч в конструкторе (`GraphGuidance(MapType, Map)`) — явная if/else-цепочка по
`MapType`:
- `WAREHOUSE` → `set_warehouse(map)`: **зональная раскраска** (2026-07-02,
  заменила слепой snake-`set_grid` и env `LORR_GG_WAREHOUSE_*`). Классифицирует
  клетки по структуре карты (полосы по профилям стен + локальные признаки):
  H-туннели / V-туннели / перекрёстки / горизонтальные и вертикальные
  магистрали / доки (bay) / карманы. Дефолтные веса = байт-в-байт эквивалент
  ручного GG "v9" на живых рёбрах (проверено дампом: 0/560312 расхождений).
  Пресет per-test (`warehouse_zone_weights_for_test(TestType)`, FULFILL_A/B/C)
  + env-оверрайд каждого поля `LORR_GG_WH_*` (см. секцию ниже). `*_AGAINST=0`
  в env = полный блок против потока (`BLOCKED_WEIGHT`); при блоках проверяется
  сильная связность направленного FW-графа, при провале — деградация до
  penalty. Структура не распозналась → фолбэк на старый `set_grid(90,20,1,6)`;
- `GAME` → `set_game()` (`:188`): snake-flow 8:1 (PENALTY=8/OK=1, мягкие из-за
  uint16-HM) + BFS-density ROTATE-bump в узких клетках (Chebyshev R=3, free<30% →
  +16 к R/C); **FW в узких не трогается** (v6 с FW-штрафом дал регресс 3471 vs
  3554, см. комментарий в коде `:213-217`);
- `CITY` → `set_city()` (`:262`) → голый `set_grid()` (PENALTY=200/OK=20, 1
  секция);
- `IRON_HARVEST` → `set_iron()` (`:99`): snake-flow PENALTY=10/OK=1. **Важно (по
  коду `:108-110`): на iron активный HM — BlockPDB (walls-only BFS, GG не влияет
  на heuristic-distance), поэтому GG-веса на iron действуют ТОЛЬКО через
  `op_weight` в EPIBTX op_select**, а не через Dijkstra-эвристику;
- `RANDOM` → `set_random()` (`:266`): radial center-penalty (Chebyshev) +
  edge-highway, 18 профилей (env `LORR_GG_RANDOM_PROFILE`, дефолт 17, `:267`);
- `ROOM`/`MAZE`/`SIMPLE`/прочее → через `GuidanceMap` (char-per-cell): MAZE/ROOM
  читают `.txt` из `guidance_graphs/` (snake-flow + BFS-distance, уже
  hand-tuned); SIMPLE — нейтральный all-`.` → веса w1.

После map-специфичной конструкции **всегда** вызывается `set_walls()`
(`:876`): для wall-клеток зануляет все записи `graph[pos][dir][action] = 0`.

**Hook-points в планерах.**
1. **Build графа (общий для всех планеров):** `Graph(Map, GraphGuidance)`
   запекает `weight[node][action] = gg.get(...)` (`graph.cpp:41-51`). Дальше любой
   планер зовёт `graph.get_weight(node, action)` (`graph.cpp:287`).
2. **HM-Dijkstra** читает `get_weight()` в `build_row` — **но только для
   action ∈ {0,1,2}** (FORWARD/ROTATE/COUNTER_ROTATE); `action=3` (WAIT)
   пропускается → **W-вес GG является no-op для HM** (подтверждено
   `improve.md:253-265`, бит-в-бит идентичный результат с/без W-bump).
3. **EPIBTX op-scoring** (`epibtx_score.cpp:388-465`): если `op_weight_lambda >
   0`, веса GG вдоль последовательности действий аггрегируются (SUM/AVG/MAX/
   FIRST/LAST/DISCOUNTED) и добавляются к стоимости операции. **Дефолт
   `op_weight_lambda = 0.0` → этот путь выключен; GG влияет на EPIBTX в основном
   через запечённый в Graph-веса HM-Dijkstra.** (На iron, где HM=BlockPDB,
   op_weight — единственный путь GG, см. выше.)
4. **Default-планер (TFOG / Guided-PIBT, Chen AAAI 2024)** — это
   `default_planner/*`, НЕ наш EPIBTX. Он читает те же `Graph`-веса напрямую (без
   `op_weight`-индирекции), плюс считает свой online-flow-guidance.

**Управление типом.** Enum `GraphGuidanceType {DISABLE, ENABLE}` (`info.hpp:192-
194`). Дефолт `ENABLE` (`config.hpp:2338`). `DISABLE` → нейтральный GG (все веса
1) = функционально как «GG нет». Env `LORR_GUIDANCE` (`config.cpp:252`)
переопределяет. Если GG грузится из файла — config форсится в ENABLE.

**Никакого rebuild во время прогона.** GG строго статичен после preprocess (в
отличие от DHM, который пересчитывается per-round).

### Зональный warehouse-билдер: веса и env (2026-07-02)

`GraphGuidance::set_warehouse(map, weights)` красит по зонам; все веса — поля
`WarehouseZoneWeights` (graph_guidance.hpp), дефолты = v9. Запуск программного
GG на fulfill: `--gg PROGRAM` (режим ENABLE авто-грузит файл
`guidance_graphs/warehouse_long_corridor_large.txt` и перетирает программный).

| Поле (дефолт) | Env | Смысл |
|---|---|---|
| `ok` (10) | `LORR_GG_WH_OK` | FW по потоку и в нейтральных направлениях |
| `h_tunnel_against` (100) | `LORR_GG_WH_H_TUNNEL_AGAINST` | FW против потока в H-туннеле; `0` = блок |
| `v_tunnel_against` (100) | `LORR_GG_WH_V_TUNNEL_AGAINST` | — в V-туннеле; `0` = блок |
| `cross_against` (100) | `LORR_GG_WH_CROSS_AGAINST` | — на перекрёстке; `0` = блок |
| `highway_against` (100) | `LORR_GG_WH_HIGHWAY_AGAINST` | — на магистралях (+карманы); `0` = блок |
| `bay_against` (100) | `LORR_GG_WH_BAY_AGAINST` | — в доках; `0` = блок |
| `h_tunnel_rotate_along` (500) | `LORR_GG_WH_H_TUNNEL_ROT_ALONG` | R/C в H-туннеле лицом вдоль оси |
| `h_tunnel_rotate_across` (100) | `LORR_GG_WH_H_TUNNEL_ROT_ACROSS` | R/C в H-туннеле лицом поперёк |
| `v_tunnel_rotate` (100) | `LORR_GG_WH_V_TUNNEL_ROT` | R/C в V-туннеле |
| `cross_rotate` (100) | `LORR_GG_WH_CROSS_ROT` | R/C на перекрёстке |
| `open_rotate` (10) | `LORR_GG_WH_OPEN_ROT` | R/C на магистралях/доках/карманах |
| `tunnel_wait` (1) | `LORR_GG_WH_TUNNEL_WAIT` | WAIT в туннелях |
| `cross_wait` (1) | `LORR_GG_WH_CROSS_WAIT` | WAIT на перекрёстке |
| `highway_wait` (1) | `LORR_GG_WH_HIGHWAY_WAIT` | WAIT на магистралях |
| `bay_wait` (1) | `LORR_GG_WH_BAY_WAIT` | WAIT в доках |
| `pocket_wait` (1) | `LORR_GG_WH_POCKET_WAIT` | WAIT в карманах |
| `corridor_flow_phase` (0) | `LORR_GG_WH_CORRIDOR_PHASE` | 0: первый H-коридор → запад |
| `vtunnel_flow_phase` (0) | `LORR_GG_WH_VTUNNEL_PHASE` | 0: первый V-туннель → север |
| `highway_row_phase` (0) | `LORR_GG_WH_ROW_PHASE` | 0: нечётный ряд → восток |
| `highway_col_phase` (0) | `LORR_GG_WH_COL_PHASE` | 0: чётная колонка → север |

Правила направлений: туннели — чередование по индексу (snake); перекрёсток
наследует оба потока; магистрали/доки — полосы по глобальной чётности
ряда/колонки; вертикальные магистрали и карманы по горизонтали продолжают
направление H-коридора своего ряда, поперёк полки — нейтральны. WAIT-плоскость
для HM — no-op (см. hook-points выше), но читается EPIBTX `op_weight` и
default-планером. При любом `*_against`-блоке строится directed-BFS-проверка
сильной связности (fwd+bwd от первой free-клетки); провал → все блоки этого
пресета деградируют до penalty=100 c `DEBUG_LOG`. На эталонной карте жёсткий
блок обоих типов туннелей связность сохраняет (проверено оффлайн: 38643/38643).

---

## Связь с DHM и динамикой

Это фокус пользователя: GG и DHM — это offline/online половины одной идеи
(биас поиска по congestion), которые линия GGO→Online-GGO→TFOG в литературе
объединяет.

**Как работает DHM (по коду).** `DynamicHeuristicMatrix` (`dynamic_heuristic_
matrix.cpp`) — живое поле congestion-стоимости. Backward-Dijkstra по
rotation-aware графу, но рёбра «приподняты» штрафом:
`cost(enter cell) = graph_weight + round(λ · norm(heatmap[cell]) · scale)`. На
выходе `dyn(source_node, target_pos)` — congestion-взвешенная дистанция.

- **Каденция:** пересчёт каждые `dijkstra_recompute_every` boundaries (дефолт 5),
  триггер в `async_step_planner.cpp` per-boundary (`dijkstra_boundary_counter`,
  `:291`); deadline-bounded (`dijkstra_deadline`), round-robin по target-клеткам,
  приоритет `importance × staleness`, остаток — в следующий boundary.
- **Память / partition:** per-cell ~35 MB/row на iron (1500 целей → ~52 GB,
  риск OOM) → **hard-off на iron** (`epibtx_score.cpp:54,61`,
  `get_map_type() != IRON_HARVEST`). `PartitionDynamicHeuristicMatrix` —
  Dijkstra по P≈F/16 партициям, ~1.1 MB/row, 1500 целей → ~1.6 GB; добавляет
  `congestion_excess = cong_dist − base_dist` к точному HM.
- **Concurrency:** два синглтона (`get_dynamic_hm()` — STEP-worker;
  `get_scheduler_dynamic_hm()` — scheduler-нить), copy-on-write
  (`shared_ptr<const Row>`), фоновый rebuild не блокирует читателя.
- **Сигнал:** `MovementHeatmap` (`movement_heatmap.cpp`) — double-buffered
  float32 per-cell badness, накапливается executor'ом (WAIT/traffic/flow mode),
  EMA-decay (~0.95/tick), `publish()` свопит при idle STEP-worker.
- **Чтение:** `epibtx_score.cpp:70-77`, режимы REPLACE (`base=dyn`) или
  ADDITIVE_EXCESS (`base=HM`, post-compress `+= excess`). При `dijkstra_lambda ≤
  0` — нулевая аллокация, byte-identical флагману.
- **Anticipatory-слой:** `build_anticipatory_penalty` (`async_step_planner.cpp:
  45`) превращает TrafficFlow guide-ribbons в per-cell штраф ДО материализации
  congestion, складывается с реактивным heatmap-штрафом перед одним Dijkstra.

**Чем DYNAMIC GG отличается / пересекается / переиспользует.**

| Ось | Graph Guidance (static) | DHM (dynamic) | Dynamic GG (предлагаемое) |
|---|---|---|---|
| Что меняет | edge-weight (per dir/action) | heuristic-distance (scalar поле) | edge-weight, но обновляемый |
| Гранулярность | per cell × dir × action | per-cell-enter (1 скаляр) | per cell/edge |
| Тайминг | один раз, preprocess | каждые 5 boundaries | каждые K boundaries |
| Механизм | action-cost steering | глобальный reroute (Dijkstra) | action-cost steering, live |
| Стоимость | ~0 в рантайме | O(targets · Dijkstra) | O(F) или O(edges) update |

**Ключевое различие (по коду):** DHM крутит **scalar heuristic field**, а
direction-aware поиск EPIBTX потребляет **GG edge-weights**. То есть динамический
GG был бы **вторым, комплементарным** живым слоем — он биасит сам направленный
выбор, а не дистанцию. Это ровно то, что делает Online-GGO в литературе
(переписывает edge-weights политикой), и LTM (аддитивный bump edge-weights из
usage-счётчиков).

**Что переиспользовать из DHM-инфраструктуры для Dynamic GG:**
1. **`MovementHeatmap`** — тот же сигнал congestion (usage/wait counts), уже
   собирается и публикуется.
2. **Boundary-каденция** (`dijkstra_boundary_counter`, `recompute_every`,
   `dijkstra_deadline`) — та же амортизация и deadline.
3. **TrafficFlow / `build_anticipatory_penalty`** — guide-ribbon prediction для
   *предупреждающего* GG (до затора).
4. **Partition-граф** (`partition_dynamic_heuristic_matrix`) — если делать coarse
   GG на больших картах вместо per-cell.
5. **Config-knobs** (`dijkstra_lambda/scale/random_only/...`) — тот же sweep-
   пространство и тот же `*_RANDOM_ONLY` gate.

**Почему НЕ дублировать congestion дважды.** Если DHM в режиме REPLACE уже
реролит по congestion, а Dynamic GG добавляет тот же сигнал в edge-weights —
двойной учёт. Mitigation: exclusive-OR gate (если `dijkstra_lambda>0 AND
mode==REPLACE` — динамический GG off) ИЛИ раздельные λ и явная проверка, что они
не суммируют один и тот же heatmap. По данным Online-GGO (см. ниже), бонус
динамики концентрируется на open/random; на статичных warehouse/iron мал → gate
`*_RANDOM_ONLY` логичен.

---

## Что уже пробовали (GG)

Источники: `improve.md`, `optimize_guidance_map_prompt.md`, project memory,
`guidance_graphs/`.

**Принято как baseline:**
- **snake-flow по всем картам** — universal winner. MAZE: +68–72 tasks vs пустой
  на maze-80 (шум σ≈24–30). WAREHOUSE: 6 col-sections стабильно. GAME (orz):
  8:1 + density-ROTATE = baseline 3554 tasks (sweep: v1 8:1=3554★, v2 empty=2805,
  v3 4:1=3336, v4 16:1=3526). RANDOM: profile 17 (4×4 grid + radial center 80%) ≈
  2520. ROOM/MAZE: hand-tuned `.txt` из `guidance_graphs/`.
- **heatmap spatial-spread +4.5% dense** (project memory
  `project_heatmap_spread_state`): разлёт heat ~2 клетки воспроизводим;
  **BASELINE = GG ENABLE** (не DISABLE); это про DHM/heatmap-сигнал, не про
  статический GG-overlay, но релевантно как «congestion-spread работает на dense».

**Отвергнуто (negative / within-noise):**
- **`maze-32-32-2_bad.txt`** — topology-embedded guidance: per-map хак, нарушает
  unified-constraint; задокументирован как **negative пример** того, как НЕ
  делать. Урок: blanket-directional overlay, вшитый в конкретную геометрию, не
  переносится и хрупок.
- **Maze 2×2 circulation / full-grid 64 rows / 2×2 в центре 8×8 / point-
  circulation** — все отвергнуты (boundary-клетки шлют off-map, изолированные
  острова неэффективны; −10..−54 tasks). Snake universal.
- **Random: w3-вес {4,5,6,8}, пустой guidance, 2×2 row-extensions, point-
  circulation** — пустой ≈ −20 tasks (паттерн обязателен), остальное within-
  noise (дефолт w6 стабилен).
- **orz W-bump в узких (v1.1)** — no-op (HM `build_row` пропускает action=3),
  бит-в-бит идентично.
- **orz FW-штраф в узких (v6)** — регресс 3471 vs 3554 (нет обхода → Dijkstra
  просто получает дороже оценку без альтернативы).
- **CITY (bos) `set_city()` голый `set_grid()`** — GG-DISABLE часто **лучше**
  на bos; set_city под-оптимизирован; корень gap не понят.

**Не реализовано / на бумаге:**
- **set-function optimization** (`optimize_set_function_prompt.md`) — формализован
  промпт-шаблон + 3-run протокол, но автоматического loop нет.
- **heatmap-feedback loop** — инфраструктура полная (`inspect_heatmap.py
  --bottlenecks/--gg`, `render_heatmaps_abs.py`, dump→edit→load), но цикл
  **manual / deferred**; динамический rebuild не реализован; cross-map learning
  отсутствует.
- **W-вес (action=3)** — подтверждённый dead-code в потребителях. Set'ится в
  `set_random` (`:416-417`) и др., но игнорируется и HM, и executor'ами.

**Потолок качества (честно):** MAZE 63–135 baseline (высокий шум). RANDOM ~2520.
WAREHOUSE — gap vs конкурента +9845/+5016/+3157 tasks (fulfill-A/B/C) **держится**
несмотря на 12 профилей. CITY известно слабее DISABLE. Динамический GG не
реализован.

---

## Литература и чужой код

Это центр документа. Линия Li/Harabor/Stuckey/Zhang/Chen — единая исследовательская
арка ровно про «улучшить guidance». Все ссылки web-verified агентами (PDF/HTML/repo).

### Сводная таблица

| Метод | Источник (cite) | Ядро идеи | Сообщённый выигрыш | Портируемость к нам |
|---|---|---|---|---|
| **TFOG / Guided-PIBT** (= наш default-планер) | Chen, Harabor, Li, Stuckey, AAAI 2024, [arXiv:2308.11234](https://arxiv.org/abs/2308.11234); repo [nobodyczcz/Guided-PIBT](https://github.com/nobodyczcz/Guided-PIBT) | Online-flow: lexicographic edge-cost `(c_e, 1+p_v)`, contraflow `c_e=f₁₂·f₂₁`, vertex-delay `p_v=⌈(n−1)/2⌉`; FOCAL; PathRefine каждый тик | lifelong: warehouse +22%, sortation +76%, game +9%, **room +11% / −21%** (разные репорты) | **Высокая.** Формулы дешёвые, hand-crafted, без обучения; статический порт contraflow/vertex-delay в `set_*()` или EPIBTX cost-tiebreaker. Уже принцип default-планера → low-risk |
| **GGO** (offline CMA-ES / PIU) | Zhang, Jiang, Bhatt, Nikolaidis, Li, IJCAI 2024, [arXiv:2402.01446](https://arxiv.org/abs/2402.01446); repo [lunjohnzhang/ggo_public](https://github.com/lunjohnzhang/ggo_public) | Edge-weight граф (incl. **wait-cost** — их новизна); CMA-ES прямо по весам (per-map) ИЛИ PIU = NN update-model (~4231 params), генерализует на unseen карты ≤93×91/3000 агентов | Закрывает PIBT→RHCR gap с ~24% до **<4.2%**; бьёт Unweighted/Crisscross/HM-Cost/Traffic-Flow на 8 картах | **Средняя.** Наш `weight[pos][dir][action]` = superset их графа. Но CMA-ES = 10k–50k полных LMAPF-симуляций (1.2–55 ч) → НЕ влезает в preprocess; шиппится только дамп/чекпойнт. PIU — единый генерализующий optimizer (respects unified-rule) |
| **Online-GGO** (= аналог DHM) | Zang, Zhang, Jiang, Chen, Harabor, Stuckey, Li, AAAI 2025, [arXiv:2411.16506](https://arxiv.org/abs/2411.16506); repo [zanghz21/OnlineGGO](https://github.com/zanghz21/OnlineGGO) | CNN-политика `π_θ:O→ω` переписывает edge-weights каждые **m=20 тиков** из (edge-usage за m + goal-distribution + planned-paths) | +до **30.75%** над offline GG, +52.42% над no-guidance; **максимум под ДИНАМИЧЕСКИМ task-distribution**; на static-uniform ≈ offline; **0 gain на maze/game** | **Низкая-средняя.** Прямая валидация тезиса «динамический GG». НО: rebuild HM каждые m → **2–4× (до 4–7×) медленнее**; на iron/orz где HM уже bottleneck — наивно нереально; обучается CMA-ES offline. Бонус мал на static-station (наши fulfill/iron) |
| **MGGO** (directions + weights) | Zhang, Bhatt, Fontaine, Nikolaidis, Li, 2026, [arXiv:2602.23468](https://arxiv.org/abs/2602.23468) | Оптимизирует **направления рёбер** (one-way highways) + веса; QD via CMA-MAE; **ERS (Edge Reversal Search)** гарантирует strong connectivity (Tarjan SCC, реверс ~половины out-рёбер source-SCC, мосты bidirectional) | random-32 N=400: two-phase 3.80 vs weight-only 2.85 vs crisscross 1.95 vs none 1.65; **+16% над weights-only, +37% над directed-crisscross** | **Средняя (offline).** `BLOCKED_WEIGHT` уже кодирует strict one-way. ERS = **provably connectivity-safe** способ добавить one-way — прямо снимает риск disconnected-краша (bos/iron). Помогает коридорным картам, вредит open → gate corridor-only |
| **LTM** (Lightweight Traffic Map) | 2026, [arXiv:2603.07891](https://arxiv.org/abs/2603.07891) (venue unverified) | Directed weighted граф `w_L∈[0,10]`, **полностью online из истории PIBT, без offline/NN**: после каждой итерации `w_L+=1` на committed action, wait → ++всем out-рёбрам, blocked actions тоже штрафуются; renormalize | «negligible overhead», бьёт Chen-TFO (15s Frank-Wolfe) и SUO на dense random-64 | **Высокая (самый дешёвый dynamic).** Ровно guidance-граф из тех же usage-счётчиков, что собирает наш `movement_heatmap`, но на edge-weights. RAM-дёшево (per-edge, не per-cell×target → влезает на iron/orz). Lifelong-каденция требует аккуратности vs уже-ENABLE GG |
| **CMPP** (контрафлоу-формула) | 2025, [arXiv:2508.05253](https://arxiv.org/abs/2508.05253) | Мультипликативный vertex-congestion `C(v)=∏_{e∈in(v)}(f_e+1)−1`, objective `Σ_v C(v)`; резко штрафует merge (20 на 1 ребро → 20 vs spread-4 → 1295); per-goal warm-start replan | lifelong PIBT+CMPP: warehouse-1500 **+58%**, random-64 +16%, бьёт TFO | **Средняя.** Острее аддитивного штрафа на contraflow/merge, дёшево вычислить. Хороший кандидат cost-члена, если аддитив TFOG окажется слаб |
| **SU-I / SUO** (space utilization) | Han, Yu, ICRA 2022, [arXiv:2109.04677](https://arxiv.org/abs/2109.04677) | Раскидать пути равномерно: каждый путь учитывает vertex/edge/temporal-инфо других; сохраняет single-path optimality; основа TFOG OBJECTIVE 4/5 | (offline dispersed-path precompute) | **Низкая.** Heavy offline precompute, статичный; «тяжёлый cousin», вытеснен LTM для динамики |
| **Highways / Crisscross** | Cohen, Uras, Koenig, SoCS 2015, [socs15b](http://idm-lab.org/bib/abstracts/papers/socs15b.pdf) | Инфляция non-highway эвристики на w₂; crisscross = чередующиеся one-way строки/столбцы (cost 2) = **наш snake-flow baseline** | competitive, но битый автоматическим GGO; Cohen-2016 auto-selectors НЕ побили crisscross | **Уже у нас.** Подтверждает, что наш snake — стандартный baseline; ручные auto-direction-селекторы (2016) не окупились → не приоритезировать наивный auto-direction |
| **WPPL / Pikachu** (LRR2023 winner) | [DiligentPanda/MAPF-LRR2023](https://github.com/DiligentPanda/MAPF-LRR2023); report [arXiv:2404.16162](https://arxiv.org/abs/2404.16162) | Guidance = edge-weights (move+stay) из файла `MAP_WEIGHT_PATH`; **ручной crisscross + fine-tune по wait-action-usage heatmap**; GGO/CMA-ES **только на Random**; «disabling agents» в deadend/коридорах (goal=current, lowest priority) | выигравший LRR2023 | **Средняя.** Подтверждает: heavy-offline GGO нереален на больших картах / с portfolio-solver; heatmap-fine-tune (Pikachu-style) — практичный путь, но manual. «Disabling agents» — отдельная (не-GG) идея |
| **GRAND** | 2025, [arXiv:2512.03194](https://arxiv.org/abs/2512.03194) | GNN+RL: learned guidance + rebalancing + assignment | — (только abstract-level) | **Низкая.** High port-cost, learned GNN+RL, near-term нереалистично |

### Что из этого складывается в выводы

1. **Наше представление — ровно то, что нужно.** GGO явно говорит, что
   per-(vertex,dir,action) edge-weight — правильное и оптимизируемое; `wait`-
   плоскость — их новизна, но у нас потребители её игнорируют (см. ограничение).
2. **Самый дешёвый, проверенный лом — статический congestion-cost член** (TFOG
   contraflow `f₁₂·f₂₁` + vertex-delay, или CMPP мультипликативный merge): без
   обучения, parameter-light, уже стандарт. Запекается в `set_*()` на bottleneck-
   клетках.
3. **Динамический GG валиден (Online-GGO +30%), но дорог и узок:** rebuild HM
   каждые m тиков 2–7×, **0 gain на maze/game**, бонус концентрируется на
   dynamic-task/open. Для нас → **лёгкий LTM-вариант** (edge-weight bump, не
   полный rebuild) на существующей DHM-каденции, gated `*_RANDOM_ONLY`.
4. **Offline-CMA-ES/PIU — высокий impact в литературе, но preprocess-budget
   blocker** (каждый eval = полная LMAPF-симуляция) + per-map overfit + слаб на
   maze/game. Реалистично — только готовый дамп или PIU-чекпойнт, как
   diagnostic-сравнение.
5. **ERS из MGGO — бесплатная страховка связности** для любых strict one-way:
   прямо лечит наш known disconnected-краш (bos 28 компонент, iron).

---

## Карты: топология и узкие места

Изображения рендерятся `research_assets/render_assets.py` из реальных `.map`.
Классы: (1) Rigid Corridor (maze/warehouse/orz), (2) Structured Rooms/Blocks
(room/bos/iron), (3) Open/Random (random64/tunnel/simple).

### maze (32×32, 1-cell коридоры) — ★★★★★

![maze](research_assets/map_maze.png)

Идеально-регулярная сетка 1-клеточных извилистых коридоров, стены на главных
осях. Высокая articulation: почти любой маршрут проходит через несколько
bottleneck-проходов, открытых зон почти нет. **GG impact очень высокий** —
навигационная эффективность доминирует. Текущее: soft snake 80/20 + BFS-distance
из `.txt`. Где помогает: snake уже near-optimal; узкое место — нет обходов, так
что **congestion-avoidance работает плохо** (literature: room/maze = слабое место
динамики, Online-GGO 0 gain). Лом — точная directional consistency, не штрафы.

### room (64×64, 4×4 комнат) — ★★★

![room](research_assets/map_room.png)

Чёткая сетка 16 открытых комнат, разделённых стенами с дырами-дверями (на рендере
видны как пунктир). Топология: кластеры свободного пространства + chokepoint-
двери. Внутри комнаты — много степеней свободы, между — форсированные двери. **GG
impact высокий** — важно расположение дверей и минимизация их пересечений.
Текущее: hand-tuned `.txt` (grid + door-aware + BFS-distance). Где помогает:
door-aware routing; one-way через двери опасен (мало альтернатив).

### warehouse (140×500, длинные коридоры) — ★★★★★

![warehouse](research_assets/map_warehouse.png)

Экстремальный aspect ratio, регулярные ряды 3-клеточных полок-пилларов в длинных
горизонтальных аислах, 11 рядов вертикально. Bottleneck — вертикальная
traversal через ограниченные аислы; горизонталь свободна. **GG impact очень
высокий, полностью предсказуемый** — throughput упирается в эффективность аислов.
Текущее: snake-flow `col_sections=6` (sweep 1-12). Где помогает: one-way аислы
(MGGO directions), section-tuning. Это карта №1 по потенциалу + главный gap vs
конкурент (+9845 tasks).

### orz900d (656×1491, ~10% free, game) — ★★★★

![orz900d](research_assets/map_orz900d.png)

Архипелаг островов, соединённых узкими (2-3 клетки) коридорами, много dead-end и
форсированных горлышек. **По топологии** (видно на рендере карты выше) длинный
тонкий вертикальный «спинной» коридор соединяет верхний и нижний кластеры —
классический articulation/contraflow-bottleneck, на который целятся TFOG/CMPP.
**GG impact очень высокий: любой выигрыш в routing критических коридоров
масштабируется линейно.** Текущее: soft snake 8:1 + BFS-density ROTATE. Где
помогает больше всего: contraflow-штраф на спинном коридоре (встречный поток),
one-way на мостах (ERS-safe). FW-штраф вреден (нет обхода, v6 регресс).

> ⚠️ **Heatmap-подтверждение отложено (по решению пользователя).** Корректный
> heatmap-анализ требует целевого test-run → dump → visualize pipeline (см.
> «Как тестировать»; рендерится `research_assets/render_assets.py` на свежих
> прогонах — старые occupancy-данные сюда не закоммичены). Здесь bottleneck
> обоснован **топологией карты** (рендер выше), а не heatmap'ом — это пока
> **НЕ валидированная по трафику находка**.

### iron (1800×1912, индустриальная) — ★★

![iron](research_assets/map_iron.png)

Крупнейшая карта: широкое внешнее кольцо-дорога + плотные внутренние прямоугольные
блоки/здания, многокомпонентная (project memory: disconnected → eval-краш риск).
**GG impact умеренный:** активный HM — BlockPDB (walls-only, GG не влияет на
эвристику), GG действует ТОЛЬКО через `op_weight` (`graph_guidance.cpp:108-110`).
uint16-HM лимитирует веса (≤17). Где помогает: динамический congestion (Partition-
DHM) важнее статического GG; ERS-safe one-way на кольце мог бы помочь, но risk
disconnect.

### random64 / boston / tunnel / simple

- **random64 (64×64, 10%)** — ★★:

  ![random64](research_assets/map_random64.png)

  Разреженные случайные препятствия, нет регулярных коридоров. **GG impact низкий-
  умеренный:** у планера много равнозначных путей; centrality/edge-push полезнее
  corridor-штрафов. Это карта, где **динамика (LTM/DHM) даёт максимум** (open,
  emergent congestion). Текущее: radial center + 4×4 snake (profile 17).
- **boston (256×256, city)** — ★★★: реальная уличная сетка, плотные мелкие
  кварталы, много маршрутов, нет единого chokepoint. **GG impact умеренный,** но
  голый `set_grid()` под-оптимизирован (GG-DISABLE часто лучше). Лом — более
  лёгкие веса / density-gate.
- **tunnel (8×5)** — ★: три идентичных 4-клеточных коридора, нет вариации, GG
  нерелевантен на этом масштабе.
- **simple (3×3)** — ★: вся свободна, GG нерелевантен.

**Рейтинг GG-leverage:** Warehouse ≈ Maze > Orz ≈ Room > Boston > Iron >
Random64 > Tunnel ≈ Simple. Но **рейтинг ДИНАМИКА-leverage обратный**: Random64 >
Boston > Warehouse > Orz > Maze (open карты выигрывают от live-congestion, tight
— нет).

---

## Идеи — отсортированы по важности

> Сортировка по `priority_score` верификатора с поправкой на здравый смысл
> (mechanism_sound + budget_feasible перевешивают сырой score). Все флаги
> default-off; мерить **над GG-ENABLE**. ВКЛЮЧЕНЫ ВСЕ идеи.

### Сводная ранжированная таблица

| id | Идея | Категория | Источник | Impact | Effort | Risk | Budget-fit | Prior-art | Priority |
|---|---|---|---|---|---|---|---|---|---|
| **GG-30** | Ablation GG ENABLE vs DISABLE по всем 9 картам | infra | project-gap | 8 | 2 | 1 | ✅ | novel | **85** |
| **GG-19** | Anticipatory GG из TrafficFlow guide-ribbons | dynamic | TFOG; DHM-reuse | 7 | 3 | 3 | ✅ | reuse | **72** |
| **GG-26** | Cross-map env-профили для GAME/IRON (как WAREHOUSE/RANDOM) | tuning | существующий паттерн | 6 | 2 | 1 | ✅ | partial | **72** |
| **GG-28** | Heatmap-seeded static precompute (Pikachu-style, offline) | static/precompute | Pikachu LRR2023 | 7 | 2 | 4 | ✅ | partial | **68** |
| **GG-05** | TFOG/CMPP contraflow cost запечён статически в `set_*()` | static | TFOG/CMPP | 7 | 5 | 4 | ✅ | in-lit | **62** |
| **GG-16** | LTM-style edge-weight feedback из movement_heatmap | dynamic | LTM 2026 | 6 | 5 | 4 | ✅ | in-lit | **62** |
| **GG-17** | Heatmap-feedback dynamic GG per-round | dynamic | LTM/Online-GGO | 5 | 5 | 6 | ✅ | in-lit | **48** |
| **GG-04** | Per-cell direction bias из TrafficFlow (static seed) | static | novel | 6 | 6 | 5 | ⚠️ | novel | **42** |
| **GG-11** | Empirical weight-ratio grid-search | precompute | существующий паттерн | 4 | 3 | 2 | ✅ | tried | **42** |
| **GG-27** | Загрузить публичные GGO-дампы как diagnostic A/B | precompute | GGO repo | 4 | 3 | 6 | ✅ | tried | **45** |
| **GG-20** | Adaptive PENALTY/OK по топологии (density/corridors) | tuning | GGO-norm | 4 | 2 | 3 | ✅ | partial | **45** |
| **GG-03** | Bridge/articulation detection + штраф (Tarjan) | static | improve.md B; MGGO | 5 | 8 | 6 | ✅ | partial | **38** |
| **GG-09** | MGGO edge-direction one-way + ERS (connectivity-safe) | static | MGGO 2026 | 6 | 8 | 7 | ✅ | in-lit | **35** |
| **GG-13** | PIU pre-trained generalized update model (GGO transfer) | precompute | GGO IJCAI24 | 8 | 8 | 6 | ✅ | in-lit | **35** |
| **GG-29** | Shared DHM+GG recompute infra (консолидация) | infra | novel | 2 | 4 | 3 | ✅ | novel | **35** |
| **GG-18** | Partition-level dynamic GG (coarse, DHM-style) | dynamic | novel-combo | 4 | 6 | 7 | ✅ | tried-fail | **32** |
| **GG-01** | Corridor-width FORWARD-штраф в set_game/set_random | static | improve.md A | 3 | 6 | 7 | ✅ | tried-fail | **28** |
| **GG-12** | CMA-ES offline weight optimization (GGO dumps) | precompute | GGO IJCAI24 | 9 | 9 | 7 | ❌ | in-lit | **28** |
| **GG-15** | Автоматический dump-load optimization loop (offline) | precompute | optimize_*.md | 3 | 5 | 3 | ✅ | tried | **28** |
| **GG-23** | Global weight-scale multiplier + per-class gate | tuning | GGO | 4 | 2 | 4 | ✅ | in-lit | **22** |
| **GG-25** | CITY/Boston density-aware lighter weights | tuning | improve.md | 3 | 2 | 3 | ✅ | tried-fail | **18** |
| **GG-02** | Lane-splitting на широких коридорах | static | MGGO-ish | 4 | 7 | 8 | ✅ | illegal | **22** |
| **GG-14** | Min-cost-flow objectives (offline) | precompute | TAP | 6 | 8 | 8 | ⚠️ | in-lit | **18** |
| **GG-21** | Env-tuning GAME/IRON (узкий вариант GG-26) | tuning | паттерн | 3 | 2 | 2 | ✅ | in-lit | **15** |
| **GG-31** | Heatmap decision-tree learned GG (deferred) | precompute | Online-GGO | 4 | 8 | 7 | ❌ | in-lit | **15** |
| **GG-32** | Удалить dead-code W-плоскость (action=3) | infra | improve.md | 0 | 1 | 1 | ✅ | confirmed | **35** |
| **GG-06** | (дубль GG-32) W-плоскость remove/enable | infra | improve.md | 1 | 2 | 1 | ✅ | confirmed | **5** |
| **GG-07** | Pilot-run heatmap seed в preprocess | precompute | Pikachu | 5 | 7 | 6 | ❌ | partial | **25** |
| **GG-08** | Hybrid .txt + algorithmic fallback (УЖЕ есть) | static | existing | 3 | 1 | 1 | ✅ | done | **10** |
| **GG-10** | Observable-topology unified dispatch (убрать MapType) | refactor | constraint | 7 | 9 | 8 | ✅ | novel | **40** |
| **GG-22** | Density-gated profile selection (observable) | tuning | partial | 4 | 4 | 5 | ✅ | partial | **20** |
| **GG-24** | MAZE/ROOM env-профили | tuning | tried-fail | 2 | 2 | 3 | ✅ | tried-fail | **10** |

---

### Tier 1 — делать первым (высокий impact, влезает в бюджет, низкий риск)

#### GG-30 — Ablation GG ENABLE vs DISABLE по всем картам (priority 85)
**Механизм.** GG ENABLE — hardcoded дефолт (`config.hpp:2338`) **по интуиции, без
систематического замера per-map**. Прогнать 2-run каждую карту с
`LORR_GUIDANCE=ENABLE` vs `DISABLE` (`config.cpp:252`), собрать таблицу `map ×
[ENABLE finished, DISABLE finished, Δ%, шум]`.
**Target maps:** все 9. **Budget:** только тесты, кода 0. **Impact:** валидирует
флагман-дефолт, выявляет где GG слаб/силён (литература: bos/CITY возможно
DISABLE-лучше — надо подтвердить), задаёт baseline для всех остальных идей.
**Risk:** ~0 (ортогонально). **Effort:** низкий. **Novelty:** в проекте не
делалось (`improve.md`/results.md предполагают пользу без квантификации).
**A/B:** `run_remote.sh` мелкие simple/tunel/dense/random64 `--parallel 64
--threads 1`, крупные fulfill/iron/orz/bos/warehouse `--parallel 4 --threads 16`,
10k ticks, real delay, `LORR_GUIDANCE=DISABLE` override vs дефолт. **Это
PREREQUISITE: без него ни один GG-выигрыш не доказуем.**

#### GG-19 — Anticipatory GG из TrafficFlow guide-ribbons (priority 72)
**Механизм.** Расширить `build_anticipatory_penalty` (`async_step_planner.cpp:45`):
TrafficFlow уже предсказывает поток (`traffic_at(cell)`), per-boundary. Для
high-traffic рёбер (`traffic_count > p75`) добавить
`new_fw = base + round(λ_ant · traffic_count/max · scale)` в `graph[pos][dir][0]`,
bounded `[base, CAP]`. Биасит ДО материализации затора (vs heatmap post-facto).
**Target:** random/warehouse/dense (open/structured). **Budget:** per-round
O(#high-traffic edges)≈O(F) worst, sparse typ.; влезает в DHM-deadline; preprocess
~0. **Impact:** комплементарен DHM (GG = directional bias, DHM = distance reroute);
TFOG показывает online-flow тащит. **Risk:** двойной учёт с DHM-anticipatory →
раздельные λ (`dijkstra_anticipatory_lambda` для DHM, новый `anticipatory_gg_
lambda` для GG); cold-start пока паттерны не устаканились. **Effort:** низкий-
средний (~300 LOC, reuse инфры). **Novelty:** второй anticipatory-путь (TrafficFlow
→ GG edge-weights). **A/B:** флаг `anticipatory_gg_lambda` (0=off) +
`anticipatory_gg_random_only`; sweep λ; **не нужен heatmap-dump pipeline**
(TrafficFlow уже считается) → можно мерить сразу.

#### GG-26 — Cross-map env-профили для GAME/IRON (priority 72)
**Механизм.** GAME/IRON хардкодят константы (`graph_guidance.cpp`:
GAME_PENALTY=8/OK=1, kNarrowRotBump=16; IRON 10/1). WAREHOUSE/RANDOM
уже выставляют их через env (`LORR_GG_WH_*`, `LORR_GG_RANDOM_PROFILE`).
Извлечь магические константы GAME/IRON в `env_u32`-defaults (LORR_GG_GAME_SNAKE_
RATIO, LORR_GG_GAME_DENSITY_BUMP, LORR_GG_IRON_PENALTY/OK). **Target:** orz, iron.
**Budget:** preprocess env-parse бесплатно. **Impact:** включает scriptable
sweep — enabler для GG-28/heatmap-tuning. **Risk:** ~0 (defaults = текущие
hardcoded → byte-identical). **Effort:** ~80 LOC, чисто механически. **Novelty:**
продолжение существующего паттерна. **A/B:** дефолты не меняют поведение; затем
sweep ratio/bump на orz (`--parallel 4 --threads 16`, 10k) vs 3554 baseline.

#### GG-28 — Heatmap-seeded static precompute (Pikachu-style, offline) (priority 68)
**Механизм.** One-time offline: прогнать baseline (EPIBTX, GG=DISABLE), собрать
`movement_heatmap` (`movement_heatmap.cpp`, float32 badness). Клетки с wait-count
> p90 = bottleneck → поднять FW-вес там (+δ), пере-дампить `.txt`. На preprocess
eval грузить `.txt` (`LORR_LOAD_GG` уже разведён, `shared_env_bridge.cpp:436-439`).
**Target:** warehouse/orz/random (structured-congestion). **Budget:** offline 1-run
sim + анализ + 1s обновление; per-eval load `.txt` бесплатно. **Impact:** целит в
РЕАЛЬНЫЕ hotspots, выше точность чем синтетический snake (Pikachu — выигравший
LRR2023 подход). **Risk:** если baseline нерепрезентативен или heatmap шумит →
регресс; mitigation — несколько seeds, агрегат. **Effort:** ~50 LOC Python.
**Novelty:** Pikachu делали manual; автоматизированный offline-вариант (НЕ
dynamic, не Online-GGO cost). **A/B:** generate `.txt` из baseline-heatmap → load
→ bench vs algorithmic `set_*()`. ⚠️ **Зависит от deferred dump→visualize
pipeline (CONSTRAINT)** — сам seed нужно валидировать на отдельном прогоне.

---

### Tier 2 — сильные кандидаты (требуют чуть больше работы / валидации)

#### GG-05 — TFOG/CMPP contraflow cost запечён статически в `set_*()` (priority 62)
**Механизм.** В `set_*()` после snake-flow добавить статический congestion-член из
TFOG (`arXiv:2308.11234 §4.1`): contraflow `c_e=f₁₂·f₂₁` (штраф bidirectional рёбер
в тесных коридорах) + vertex-delay `p_v=⌈(n−1)/2⌉` (по степени узла). Или острее —
CMPP `C(v)=∏_{e∈in(v)}(f_e+1)−1`. Поскольку реального flow на preprocess нет —
оценить «occupancy proxy» из BFS-density/articulation: `new_fw = base_ok +
contraflow_bump`. **Target:** corridor-карты (density>20%, width≤3) — orz спинной
коридор, warehouse аислы. **Budget:** preprocess O(F). **Impact:** TFOG (= наш
default-планер) валидирует эмпирически (warehouse +22%, game +9%); статический
порт восстанавливает ~30-50% online-gains без 4-7× overhead Online-GGO. **Risk:**
proxy грубый (нет реального flow) → gate corridor-only, cap штрафа; на open может
навредить. **Effort:** низкий-средний (~50-100 LOC post-snake). **Novelty:**
статический порт online-принципа default-планера в наш GG. **A/B:** флаг +
`_RANDOM_ONLY`/corridor-gate; sweep bump; orz/warehouse `--parallel 4 --threads 16`.

#### GG-16 — LTM-style edge-weight feedback из movement_heatmap (priority 62)
**Механизм.** Per-boundary (reuse DHM-каденция): из `movement_heatmap` накопить
usage, для горячих клеток `graph[pos][dir][0] += round(λ·norm(heatmap)·scale)`,
bounded `[0, CAP]` (renormalize против uint16-overflow). Owned STEP-worker,
амортизировано. **Target:** random/dense (LTM показал на dense random-64).
**Budget:** O(F)/boundary, per-edge RAM (iron/orz-safe, в отличие от per-cell
DHM). **Impact:** LTM (`arXiv:2603.07891`) — «negligible overhead», бьёт Chen-TFO.
**Risk:** двойной учёт если DHM REPLACE читает GG → exclusive-OR gate. **Effort:**
средний (~500 LOC). **Novelty:** прямой LTM-порт, но lifelong-каденция + сосуществование
с уже-ENABLE GG. **A/B:** `dijkstra_gg_lambda` (0=off) + `*_RANDOM_ONLY`; ⚠️
**валидация требует deferred heatmap-dump pipeline.** Online-GGO предупреждает: 0
gain на maze/game → gate off на tight.

#### GG-17 — Heatmap-feedback dynamic GG per-round (priority 48)
**Механизм.** Близко к GG-16, но явный отдельный `apply_heatmap_feedback_gg()` в
той же каденции (`recompute_every=5`): `delta = round(λ_gg·badness·scale)`, cap to
max_weight; partition-level на iron. **Target:** random/warehouse/dense.
**Budget:** O(F) per-cell / O(P) partition, в DHM-deadline. **Impact:** ниже GG-16
(тот же сигнал, но больше «своего» кода). **Risk:** staleness (5-boundary delay ~1
сек), heatmap недо-репортит narrow-corridor (только WAIT/traffic); регресс на
tight. **Effort:** средний. **Novelty:** dynamic-GG (vs dynamic-HM DHM).
**A/B:** `*_RANDOM_ONLY` обязателен; ⚠️ deferred pipeline. *Скорее объединить с
GG-16, чем делать отдельно.*

#### GG-04 — Per-cell direction bias из TrafficFlow (static seed) (priority 42)
**Механизм.** На preprocess вытащить per-cell преобладающее направление из
TrafficFlow guide-ribbons, дать highest-frequency in-direction OK_WEIGHT, прочим
PENALTY. **Проблема (по коду):** TrafficFlow `compute()` зовётся в solve, НЕ на
preprocess — он ONLINE (`traffic_flow.hpp`), пересчитывается per-boundary. Сделать
его статическим seed = либо ре-архитектура (запуск на preprocess), либо суррогат
(уже есть: radial center-bias profile 17). **Target:** random/warehouse.
**Budget:** preprocess после реворка. **Impact:** комбинирует GGO-static с
TrafficFlow prediction. **Risk:** TrafficFlow эвристика, не ground-truth; coupling
static/dynamic неэффективен. **Effort:** средний. **Novelty:** есть. **A/B:** флаг
`LORR_GG_TRAFFIC_BIAS_ENABLE`. *Слабее GG-19, который использует TrafficFlow как
есть (online) → предпочесть GG-19.*

#### GG-11 — Empirical weight-ratio grid-search (priority 42)
**Механизм.** Sweep PENALTY/OK по 3-5 точкам на map-type. **Prior-art в самом
коде:** WAREHOUSE 12 профилей, RANDOM 18 — manual sweep уже исчерпан (warehouse
gap +9845 держится). **Impact:** низкий (локальные оптимумы, шум ±72 на maze
делает 3-точечный grid неубедительным). **Effort:** низкий. **A/B:** через env-
профили externally. *Не приоритет — паттерн уже выжат.*

#### GG-27 — Загрузить публичные GGO-дампы как diagnostic A/B (priority 45)
**Механизм.** GGO repo (`lunjohnzhang/ggo_public`) шиппит оптимизированные дампы
для 7 карт (random-32/64, warehouse-33-36, room-64-64-8, maze-32-32-4, empty-48-48,
den312d). Скачать, сконвертить в наш `.txt` (rows/cols + 16 планов), A/B vs
`set_*()`. **Target:** карты с матчем (random64, room, maze, warehouse-ish).
**Budget:** offline ~30 мин + load `.txt`. **Impact:** валидационный (closes
peer-loop); GGO closes PIBT→RHCR gap, но у нас уже DHM для динамики → static-gain
marginal. **Risk:** GGO дампы под их task-distribution → overfit/плохой transfer;
bos/iron отсутствуют. **Effort:** низкий. **Novelty:** прямой порт артефакта.
**A/B:** `LORR_LOAD_GG=<ggo.txt>` (уже разведено) → bench. *Diagnostic only, НЕ
шиппить (unified-violation + overfit).*

#### GG-20 — Adaptive PENALTY/OK по топологии (priority 45)
**Механизм.** Вместо hardcoded 200/20 — `ratio = base·(1−α·density)·(1+β·corridor_
severity)`, метрики из BFS (density, corridor-width, diameter, articulation).
Dense/open → ниже ratio, sparse/tight → выше. **Target:** warehouse/maze.
**Budget:** preprocess O(F). **Risk:** плохие α/β → экстремальные ratio/overflow →
clamp `[0.5,10]`. **Effort:** низкий (~80-120 LOC). **Novelty:** parametric
topology-awareness (vs GGO learned bounds). **A/B:** `LORR_GG_ADAPTIVE_RATIO_
ENABLE`, sweep α/β. *Слепо к task-bottleneck (чистая топология).*

#### GG-32 / GG-06 — Удалить dead-code W-плоскость (action=3) (priority 35 / 5)
**Механизм.** W-вес set'ится (`set_random:416-417` и др.), но игнорируется HM
(`build_row` обходит action 0..2) и executor'ами — confirmed no-op (`improve.md:
260-262`, бит-в-бит). Удалить ~4 строки W-генерации. **Impact:** 0 (чистка кода).
**Risk:** ~0. **Effort:** 30 мин. *Чистый refactoring-тикет; GG-06 — дубль
GG-32.*

---

### Tier 3 — высокий effort / нишевое / спорное

#### GG-03 — Bridge/articulation detection + штраф (Tarjan) (priority 38)
Tarjan на preprocess → bridge-рёбра (удаление разрывает граф) → bump FW на входе/
выходе bridge (НЕ блокировать). Gate `(bridges/edges)>0.05 AND density<0.25`.
**Impact:** 5 (orz спинной коридор = классический bridge). **Risk:** over-penalty
на redundant-path картах → scale по k-hop redundancy. **Effort:** высокий
(~250-350 LOC, Tarjan). `improve.md` подход B, не реализован. *Связано с orz
heatmap-находкой — bottleneck виден.*

#### GG-09 — MGGO edge-direction one-way + ERS (priority 35)
Tarjan SCC → ERS (реверс ~половины out-рёбер source-SCC до single SCC, мосты
bidirectional) → strict one-way через `BLOCKED_WEIGHT` на reverse-направлении
non-bridge рёбер. **Impact:** 6 (MGGO +16% над weights-only, +37% над crisscross;
warehouse аислы, orz мосты). **Risk:** one-way deadlock если ERS промахнётся
(Theorem 1 гарантирует connectivity; тест на bos-краш-детекторе; per-component на
iron). **Effort:** высокий (~300-400 LOC). **Gate** corridor-only (`*_RANDOM_ONLY`
инвертированный: warehouse/maze/orz, off на open). ERS — главная ценность:
**connectivity-safe**, лечит disconnected-краш.

#### GG-13 — PIU pre-trained generalized update model (priority 35)
Порт GGO PIU (NN ~3119-4231 params), обученной offline на портфолио; на preprocess
extract features (F, density, articulation, corridor-width) → `π_θ` → tuning →
`set_grid()`. **Impact:** 8 (генерализует на unseen ≤93×91, без LMAPF-sim на
preprocess). **Risk:** генерализация недоказана на iron/orz; нет C++ tensor-инфры
(нужен ONNX/TF-lite/lookup); OOD-failure. **Effort:** высокий (~1200 LOC + внешнее
обучение). **Novelty:** unified generalizing optimizer (respects no-per-map-hack).
*Кандидат «следующей итерации» после простых ломов.*

#### GG-29 — Shared DHM+GG recompute infra (priority 35)
Консолидировать DHM+GG в один boundary-event (`recompute_dijkstra_and_gg(deadline)`),
shared heatmap-norm. **Impact:** 2 (чисто архитектура, 0 throughput). **Effort:**
средний (~150 LOC). *Follow-up после того как GG-16/19 докажут feasibility, не
сейчас.*

#### GG-18 — Partition-level dynamic GG (priority 32)
Дискретизировать в P≈F/16 блоков (как PartitionDHM), per-boundary штрафовать entry-
рёбра congested партиций. **Impact:** 4. **Risk:** партиция режет bottleneck (не
отличает «вся партиция congested» от «1 клетка»); DHM уже per-partition reroutes →
3-слойная эвристика, diminishing. **Effort:** средний. *Skip — полагаться на DHM.*

#### GG-01 — Corridor-width FORWARD-штраф в set_game/set_random (priority 28)
BFS-density (R=3, free<30%) → FW-штраф ∝ narrowness. **`improve.md` подход A; уже
пробовали на orz (v6) → регресс 3471 vs 3554** (нет обхода). **Risk:** высокий
(застревание в tight). *Tried-failed на orz; может сработать на random с обходами,
но низкая уверенность.*

#### GG-12 — CMA-ES offline weight optimization (priority 28)
Прямой GGO CMA-ES (10k-50k sim, 1.2-55ч offline), шиппить дампы. **Impact:** 9
(literature). **Budget:** ❌ НЕ влезает в preprocess (каждый eval = полная LMAPF-
sim; Pikachu: «cannot run GGO on large maps / with WPPL»). **Risk:** per-map
overfit; 0 gain на maze/game. *Только как внешний pipeline → дамп (= GG-27/GG-28).*

#### GG-15 — Автоматический dump-load optimization loop (priority 28)
Формализовать `optimize_guidance_map_prompt.md` workflow в авто-loop. **Impact:** 3
(prior-art в коде исчерпан, шум мешает сходимости). *Skip — профили уже
sweepable externally.*

#### GG-23 — Global weight-scale multiplier + per-class gate (priority 22)
`LORR_GG_WEIGHT_SCALE ∈ (0.5,2.0)` post-construction, corridor [0.9,1.1] / open
[1.0,1.5]. **Risk:** overflow uint16 (scale·200>65535 на iron) → cap+warn.
**Effort:** ~2ч. *Лёгкий proxy к GGO; нужна калибровка.*

#### GG-25 — CITY/Boston density-aware lighter weights (priority 18)
`set_city()` голый `set_grid(200/20)`, GG-DISABLE лучше на bos. Detect density
50-70% + grid-regularity → lighter (PENALTY=100) или skip snake. **Impact:** 3
(одна карта, prevent regression). *Зависит от GG-30 (подтвердить DISABLE-edge).*

#### GG-10 — Observable-topology unified dispatch (priority 40, но defer)
Заменить MapType-диспатч на gating по observable-метрикам. **Проблема:** «если
corridor_width≤2 AND density<50% then GAME-style» — это та же диспетчеризация, но
по метрикам; unified-rule скорее значит ОДИН алгоритм с ПАРАМЕТРАМИ от топологии,
не 7 функций. **Risk:** misclassification → регресс validated-baseline. **Effort:**
высокий (~500-600 LOC refactor). *Defer как refactoring-тикет ПОСЛЕ доказательства
новых GG-идей; GG-09/GG-22 формально зависят от него.*

---

### Отклонённые (infeasible / illegal / already-failed)

- **GG-02 (lane-splitting на широких коридорах)** — illegal/unsound: наши
  топологии (maze/warehouse/orz) лишены параллельных коридоров для lane-split;
  потребует per-map-name диспатч → нарушает unified-rule.
- **GG-14 (min-cost-flow objectives)** — demand-model (source/sink) — невалидированная
  эвристика; LORR lifelong с random goals → demand неизвестен на preprocess;
  back-prop partition→cell lossy; нет эмпирики на MAPF. Skip в пользу heatmap-
  feedback (наблюдаемый flow, не предсказанный).
- **GG-31 (heatmap decision-tree learned GG)** — blocked на deferred dump→visualize
  pipeline; нет per-cell read-hook в GG (только DHM читает heatmap); генерализация
  learned-patch невалидирована; модель-обучения нет. Flag for future.
- **GG-07 (pilot-run heatmap seed В preprocess)** — pilot-sim не влезает в
  preprocess_time_limit на больших картах (iron); sparse pilot ≠ dense
  production. (GG-28 — offline-вариант той же идеи — feasible; GG-07 — нет.)
- **GG-08 (hybrid .txt + algorithmic)** — НЕ новое: уже архитектура
  (`graph_guidance.cpp:895-927`). Документировать как established practice.
- **GG-24 (MAZE/ROOM env-профили)** — tried-failed; `.txt` — entrenched best
  practice для rigid-corridor, алгоритмические профили дивергируют без эвиденса
  что бьют `.txt`; `improve.md` вердикт low-ROI.
- **GG-06** — дубль GG-32 (см. Tier 2).
- **Per-tick полный rebuild GG / ML-based GG** — `improve.md:269-274`: слишком
  дорого rebuild HM каждый round; ML — нет инфры. (Online-GGO подтверждает 2-7×
  overhead, 0 gain на maze/game.)

---

## Как тестировать

- **Baseline — всегда GG ENABLE** (флагман-дефолт `config.hpp:2338`, сильно тащит).
  DISABLE — только дешёвый фильтр. Любой выигрыш фичи мерить ПОВЕРХ ENABLE.
- **Сначала GG-30** (ablation ENABLE vs DISABLE по всем картам) — без него ни один
  GG-выигрыш не доказуем; задаёт per-map baseline.
- **Threading по размеру карты:** мелкие simple/tunel/dense/random64 → `--parallel
  64 --threads 1`; крупные fulfill/iron/orz/bos/warehouse → `--parallel 4 --threads
  16`. НЕ смешивать в одном `--scenario`-списке.
- **10k ticks всегда** (стандарт проекта, никогда 25k). **Real delay** (никаких
  `--delay disable` — скрывает race и unfair throughput).
- **Все новые knobs default-off** (`lambda=0` / `_ENABLE=0` / `_RANDOM_ONLY`), так
  чтобы флагман оставался byte-identical.
- **Шум:** rand ~0.5% within / ~2.5% between; крупные 1-run ~1-3%. **Максимум 2
  прогона** (не 3-run median), среднее + явно сказать разброс. Для уверенного
  вывода дельта вне шума.
- **Baseline-tracking:** после КАЖДОГО прогона — строка в `BENCHMARK_BASELINES.md`
  (полный конфиг: sched+planner+exec+guidance+mode+map+ticks+threading+budget+
  delay+дата+finished) + разбор в `solution/readme/guidance/results.md`.
- **Gate по observable-параметрам**, не по имени карты (`*_RANDOM_ONLY`-паттерн):
  динамика/contraflow концентрируется на open/random, мала на static-station
  warehouse/iron, **вредна на tight maze/room** (Online-GGO 0 gain, TFOG room
  −21%).
- ⚠️ **Heatmap-driven идеи (GG-16/17/28/31) требуют будущего run→dump→visualize
  pipeline** (`render_heatmaps_abs.py` + `inspect_heatmap.py --gg --heatmap` для
  undershot-детекции). Здесь НЕ заявляем heatmap-находки — только формулируем
  update-rules. GG-19 (TrafficFlow-based) и GG-30/GG-26/GG-05 (статика) валидируются
  без этого pipeline.

---

## Открытые вопросы

1. **Где GG реально помогает поверх ENABLE?** Нет per-map ablation (GG-30) — не
   знаем, на каких картах GG нейтрален/вредит (подозрение: bos/CITY — DISABLE
   лучше; tunnel/simple — нерелевантен).
2. **На iron GG почти бесполезен через эвристику** (HM=BlockPDB, GG только через
   `op_weight`, `:108-110`). Стоит ли вообще тратить GG-усилия на iron, или это
   чисто DHM/Partition-DHM территория?
3. **Двойной учёт congestion:** если включить и DHM (REPLACE), и динамический GG —
   как гарантировать что они не суммируют один heatmap? Нужен явный exclusive-OR
   или раздельные ортогональные сигналы (anticipatory-TrafficFlow для GG vs
   reactive-heatmap для DHM)?
4. **WAREHOUSE gap +9845 vs конкурент** — это GG-проблема (section-tuning/one-way)
   или scheduler/planner? 12 профилей не закрыли — нужен ли MGGO one-way (GG-09)
   именно тут?
5. **Wait-плоскость (action=3) мертва** — стоит ли НАУЧИТЬ HM/executor читать
   W-вес (тогда GGO wait-cost-канал заработает, +потенциал), или просто удалить
   dead-code (GG-32)? Первое — рефактор потребителей, второе — чистка.
6. **orz спинной коридор** (heatmap-находка): contraflow-штраф (GG-05) или one-way
   (GG-09)? One-way на single-bridge коридоре рискует deadlock — нужен ERS + тест.
7. **PIU transfer на наши карты:** генерализует ли GGO-чекпойнт (обучен ≤93×91) на
   iron 1800×1912 / orz 656×1491? Литература не покрывает такой масштаб.
8. **Корень CITY-слабости:** почему голый snake хуже DISABLE на bos? Плотная
   регулярная сетка с эквивалентными путями + crude uniform snake — гипотеза, но
   не подтверждена heatmap'ом.
