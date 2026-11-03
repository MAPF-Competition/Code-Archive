# GraphGuidance improvements — обзор направлений

GraphGuidance (GG) — программный генератор весов рёбер графа в
[`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp),
вызываемый из `bridge::ensure_backend` при `guidance.type = ENABLE`.
Веса попадают в `Graph(get_map(), get_gg())` и используются всеми
heuristic-вычислениями (HM, Dijkstra, planner cost-функции).

Семейства генераторов:
- `set_random` / `set_room` / `set_maze` / `set_warehouse` / `set_game` /
  `set_city` / `set_iron` — диспатч по `MapType` в if/else-цепочке
  конструктора [`GraphGuidance(MapType, Map)`](../../src/environment/graph_guidance.cpp)
  (не в `ensure_backend`).

Связанные документы:
- [`heuristic_matrix.md`](heuristic_matrix.md) — устройство HM.
- [`heuristic_matrix_benchmark.md`](heuristic_matrix_benchmark.md) — замеры.
- [`visualize_gg.md`](visualize_gg.md) — визуализация GG в SVG/PNG/heatmap
  через `LORR_DUMP_GG=` + `scripts/visualize_gg.py`. **Использовать перед
  любой правкой `set_*()` функций**, чтобы понять текущее распределение
  весов глазами.
- [`optimize_guidance_map_prompt.md`](optimize_guidance_map_prompt.md) —
  промпт-шаблон для итеративной оптимизации статических `.txt`-карт.

---

## ★ orz: corridor / bottleneck penalty (idea, not yet implemented)

**Текущее состояние:** `set_game()` ([`graph_guidance.cpp` — функция `set_game()`](../../src/environment/graph_guidance.cpp))
уже **не пустой**: snake-flow по rows + cols с мягкими весами 8:1
(`GAME_PENALTY=8`/`GAME_OK=1`, soft из-за `uint16` storage HM) плюс
BFS-density ROTATE-penalty в узких клетках (Chebyshev R=3, free<30% →
`+16` к R/C-весу). FW в узких не трогается. Дальнейшее: распознавать
именно «коридоры» / bottleneck-геометрию точнее, чем текущий
density-эвристикой.

**Идея:** в местах где геометрия плохая (узкие проходы 1-2 клетки шириной,
длинные коридоры с ограниченной пропускной способностью) поднять веса FW
рёбер. Эффект на двух уровнях:

1. **На уровне planner / executor** — робот менее охотно едет через
   коридор, если есть альтернативный обход. Снижается congestion в
   bottleneck'ах, повышается throughput.
2. **На уровне scheduler** — HM использует Dijkstra по этому графу. Если
   путь к task'у идёт через тяжёлый коридор, scheduler видит что
   `dist(robot, task)` дороже, и может назначить *другую* задачу или
   *другого* робота. То есть scheduler начинает понимать «туда ехать
   неохотно» автоматически, без явного congestion-aware кода.

**Как детектить bottleneck:** несколько подходов от простых к сложным.

### A. Bottleneck detection через локальную "ширину" коридора

Для каждой клетки `(x, y)` посчитать ширину коридора — максимальный
свободный отрезок по перпендикуляру к преобладающему направлению. Грубо:
4-направленный BFS на K шагов от `(x, y)` → `passable_neighbors[k]` за
несколько BFS-кругов даёт оценку плотности проходимых клеток. Чем меньше
проходимая площадь в радиусе K — тем больше штраф.

```
for cell (x, y):
    free_count = #(passable cells in <chebyshev radius K> of (x,y))
    weight_bonus = K_FACTOR * (1 - free_count / max_free)
    add FW weight in all 4 directions of cell (x, y)
```

Простая, быстрая (preprocess), не требует доменных знаний об orz.

### B. Articulation points / bridge edges (Tarjan)

Найти **bridge edges** в графе — рёбра, удаление которых разделяет
компоненту связности. Это и есть «единственный путь между двумя
областями». Наложить штраф на все рёбра ведущие через bridge'ы. Также
articulation points (cut vertices) — клетки через которые проходит
весь поток между сегментами.

Ср. идею 13.2 (Articulation points / bridge tree) из бывшего каталога идей
EPIBT-ядра (удалён). Тут используется на guidance-стадии, не в planner-логике.

### C. Cell classification (corridor / room / junction / dead-end)

Уже есть как идея 13.1 в `improve_epibt.md`:
- **corridor** — клетка с ровно 2 проходимыми соседями (обычно
  противоположными).
- **junction** — 3+ проходимых соседа.
- **room** — большая открытая область.
- **dead-end** — 1 сосед.

Назначить штраф пропорционально доле «corridor» клеток на пути → длинный
коридор накапливает штраф, открытая зона — нет.

### D. Visit-frequency from log replay

Прогнать пробный run на orz с baseline GG, собрать `cell_visits[x][y]` из
NDJSON-trace. Hot-spot'ы (cells с visits > p95) — известные bottleneck'и.
Накладываем штраф на FW-рёбра входящие в hot-spot. Это data-driven подход —
ровно отражает реальные заторы, а не синтетическую геометрию.

Ср. идею 7.1 (Auto GraphGuidance из cell_visits heatmap) из бывшего каталога
идей EPIBT-ядра (удалён) — там оценено как
сложность=L, уверенность=4 (низкая) из-за дороговизны rebuild HM. Но на
orz, где текущий static `set_game()` пока ограничен snake-flow 8:1 +
density-ROTATE-penalty, data-driven вариант может дать дополнительный win.

### План пилотирования

### Как AI agent может «видеть» heatmap / GG

Есть три способа разной глубины — выбирать по задаче:

1. **Прямое чтение `.txt` через `Read`** — самое дешёвое. ASCII-палитра
   `' '·+x▒▓█` (от холодного к горячему) уже визуально информативна:
   ```
   Read("logs/heatmap_orz_*-wait.txt")
   ```
   AI видит сетку символов сразу, узнаёт hot-spot'ы по `█`/`▓`. Подходит
   для быстрой оценки общей картины.

2. **Read PNG (multimodal)** — после рендера `render_heatmaps_abs.py` /
   `visualize_gg.py`:
   ```bash
   python3 scripts/render_heatmaps_abs.py <logs_dir>
   python3 scripts/visualize_gg.py orz --out-dir /tmp/gg_viz
   ```
   `render_heatmaps_abs.py` принимает каталог прогона (с `out/` и
   `inputs/`) и пишет PNG в `<logs_dir>/heatmaps/heatmap_<scenario>-{wait,
   visit,forward,rotate}.png`. Затем
   `Read("<logs_dir>/heatmaps/heatmap_orz-wait.png")` — Read tool
   поддерживает изображения и AI видит matplotlib-рендер с цветовой
   шкалой. Подходит когда нужна точная цветовая идентификация
   pattern'ов (Manhattan-radius, snake-flow visible by gradient).

3. **Structured analysis через `inspect_heatmap.py`** — числовой обзор
   без визуального восприятия:
   ```bash
   # top-K hot cells + histogram распределения
   python3 scripts/inspect_heatmap.py logs/heatmap_orz_*-wait.txt --top 20

   # diff между baseline и after-tweak (cooled/heated cells)
   python3 scripts/inspect_heatmap.py --diff baseline.txt tweaked.txt

   # 1-cell корни (узкие коридоры по геометрии)
   python3 scripts/inspect_heatmap.py --bottlenecks example_problems/game.domain/orz.json

   # mismatch: hot в heatmap но baseline FW-вес в GG → undershot
   python3 scripts/inspect_heatmap.py --gg /tmp/orz_gg.txt \
       --heatmap logs/heatmap_orz_*-wait.txt

   # JSON для дальнейшей обработки
   python3 scripts/inspect_heatmap.py logs/heatmap_*-wait.txt --json
   ```
   Подходит когда нужна точная количественная информация: координаты
   top-N клеток, какие клетки остыли/нагрелись после правки `set_*()`,
   автодетект «hot cell без штрафа в GG» (главный сигнал что упустили
   bottleneck).

**Workflow для AI agent при оптимизации `set_*()`:**
1. `Read(.txt)` baseline'а — быстро увидеть общую картину.
2. `inspect_heatmap.py --gg ... --heatmap ...` — найти undershot cells.
3. Поправить `set_*()`, пересобрать, прогнать.
4. `inspect_heatmap.py --diff baseline.txt new.txt` — увидеть числовой
   эффект (cooled/heated counts).
5. Если визуальная проверка нужна — `render_heatmaps_abs.py` → `Read(.png)`.

---

**Tooling:** при каждой итерации оптимизации `set_game()` рисуем **бок-о-бок**
визуальные артефакты:

- **GG** через [`scripts/visualize_gg.py`](../../../scripts/visualize_gg.py)
  → PNG/SVG для всех 16 пар (dir × action), показывает текущие веса рёбер.
- **Traffic-heatmap'ы** через
  [`scripts/render_heatmaps_abs.py`](../../../scripts/render_heatmaps_abs.py)
  → PNG для каждого из **4 типов**, генерируются `benchmark.py`
  автоматически через
  [`analyze_run.py::write_traffic_heatmap_files`](../../../scripts/analyze_run.py):
  - `logs/heatmap_<tag>-wait.txt` — где агенты застревают (W/T тики),
    главный сигнал congestion.
  - `logs/heatmap_<tag>-visit.txt` — общая плотность визитов (все тики
    в каждой клетке) — где больше всего трафика.
  - `logs/heatmap_<tag>-forward.txt` — F-completions (откуда выехал) —
    источники потока.
  - `logs/heatmap_<tag>-rotate.txt` — R/C-completions (где много поворотов)
    — точки нерешительности.
  - Также `logs/heatmap_w_<tag>.txt` (старый формат, дублирует wait) —
    остаётся для совместимости.

Цель сравнения — тяжёлые места wait/visit-хитмапов должны совпадать с
увеличенными FW весами в GG. Если есть hot-spot, но штрафа нет —
`set_*()` упускает bottleneck. Если штраф есть, а hot-spot'а нет — штраф
излишний (загоняет поток на альтернативу без причины). `forward` и
`rotate` помогают понять направление и характер потока.

Шаги:

1. **Baseline визуализация для orz.** Прогнать
   `MSEPIBTX(3)+GREEDY+GG=ENABLE+DEFAULT executor` на orz, получить
   `logs/heatmap_orz_*-{wait,visit,forward,rotate}.txt`. Дамп GG через
   `LORR_DUMP_GG=/tmp/orz_gg.txt`. Рендер обоих:
   ```bash
   python3 scripts/visualize_gg.py orz --out-dir /tmp/viz_orz_gg
   python3 scripts/render_heatmaps_abs.py <logs_dir>
   ```
   Глазами найти hot-spot'ы (узкие коридоры) в wait/visit, которые в GG
   имеют baseline вес. По forward — увидеть преобладающее направление
   потока через коридор.
2. **Реализовать вариант A (BFS-density bonus в `set_game()`)** —
   простейший. Sweep `K_FACTOR ∈ {5, 10, 20, 50, 100}`.
3. **На каждой итерации sweep'а** — пересобрать, прогнать на orz, опять
   рендерить хитмапы. Сравнить с baseline: должна снизиться концентрация
   hot-spot'ов в wait, общий level wait уменьшиться. Visit может
   перераспределиться (поток ушёл с коридора на обход).
4. **3-run median bench на orz** × `MSEPIBTX(3)+GG_new+GREEDY` vs baseline.
5. Если win — попробовать вариант D (data-driven из visit-хитмапа)
   поверх: использовать сам heatmap baseline'а как input для штрафов
   `set_game()`.

### Acceptance criteria

- На orz total tasks ≥ #11 baseline (5230) + 5%.
- Min-ratio на остальных 10 maps ≥ 0.95 (особенно проверить bos, iron — где
  game-style логика может неожиданно навредить — но `set_game()` вызывается
  только для orz через MapType::GAME, так что регрессий на bos/iron быть
  не должно).

### Точки в коде

- [`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp)
  — функция `set_game()` (snake-flow 8:1 + BFS-density ROTATE-penalty).
- [`solution/src/environment/graph_guidance.cpp`](../../src/environment/graph_guidance.cpp)
  — диспатч по MapType в конструкторе `GraphGuidance(MapType, Map)`.
- [`solution/src/environment/map.hpp`](../../src/environment/map.hpp) — API
  для проверки `is_obstacle(x, y)` (нужно для BFS-density).

---

## Прочие GG-направления (todo)

- **`set_warehouse()` sweep** — fulfill-A/B/C главная просадка vs конкурент
  (gap +9845/+5016/+3157 tasks). Текущий N_sections=6 на 500 cols, snake-flow.
  Попробовать 4/5/8/10 sections. См. [todo.md fulfill-A row](../todo.md).
- **`set_random()` `CENTER_PEAK` sweep** — текущие константы 28/20/12 для
  FW/rotation/wait. На rand-A/C может быть optimum другой.
- **`set_maze()` дополнительные правки** — soft 80/20 + snake-flow + BFS-distance
  уже есть, но maze-A гэп +28% tasks ещё открыт.
- **`set_room()` door-aware tweaks** — door_weight=15 сейчас, sweep может
  вернуть +1 task на room-A до LH.

---

## Известные ограничения GG-весов

### W (action=3): no-op для HM, но ЖИВОЙ через op_weight

W-вес из `GraphGuidance::set(..., 3, value)` не влияет на HM-путь: ни HM
(`heuristic_matrix.cpp::build_row` обходит только FORWARD/ROTATE/COUNTER_ROTATE),
ни PIBT-style executor'ы его не читают. Поэтому W-bump в `set_*()` при
дефолтном конфиге на бенчмарк не влияет.

**Подтверждение (2026-05-07):** `set_game()` 8/1 snake + W-bump=8 в узких
клетках (BFS-density R=3, ratio<30%) дал ровно тот же результат как и
без W-bump (3554 tasks PRIORITY_TPG, бит-в-бит идентичная wait-heatmap).

**⚠ Поправка (2026-07-02, по коду):** W-плоскость НЕ полностью мёртвая.
`op_weight`-блок score (`epibtx_score.cpp` / `msepibtx.cpp`) агрегирует
`get_graph().get_weight(prev_node, op[d])` по ВСЕМ действиям op'а, включая
WAIT — а `Graph` ctor запекает и W-план GG (`graph.cpp`: weight пишется до
edge-continue). То есть при `op_weight_lambda > 0` (env
`LORR_MSEPIBTX_OP_WEIGHT_LAMBDA`) W-веса влияют на op-скоринг. Прежний вывод
«W можно удалить как dead-code» (GG-32) неверен — генерацию W-весов в `set_*()`
оставляем.

**Вывод:** для FW/CR/CCR GG работает всегда; W — только под op_weight.

---

## Что осознанно НЕ предложено

- **Per-tick GG** (динамические веса в зависимости от congestion в реальном
  времени) — слишком дорого rebuild HM каждый planner round, см. дискуссию
  идеи 7.1 в `improve_epibt.md`.
  **Обновление 2026-07-02:** реализован обходной вариант БЕЗ rebuild HM —
  направленный `DynamicGraphGuidance` (LTM-style edge-штраф в op-скоринге +
  опц. вклад в DHM-Дейкстру), см. [dynamic_gg.md](dynamic_gg.md). Full-HM
  rebuild по-прежнему исключён.
- **ML-based GG** — нет инфры для обучения, исключено архитектурно.

---

## Реализовано 2026-07-02 (UNVERIFIED, ждёт прогонов)

Пакет по каталогу [graph_guidance_research.md](graph_guidance_research.md),
всё default-off, детали и env-ручки — [dynamic_gg.md](dynamic_gg.md):

- **GG-16/17 (D1)** — направленный dynamic GG из executed-потока;
- **GG-19 (D2)** — anticipatory-слагаемое из `TrafficFlow::traffic_in_`;
- **DHM** — post-solve race fix + `dijkstra_use_dyn_gg` (direction-aware Дейкстра);
- **GG-05 (S1)** — статические contraflow/vertex-delay пассы;
- **GG-03/GG-09 (S4/S2)** — Tarjan-мосты + ERS-safe one-way
  ([map_topology](../../src/environment/map_topology.hpp),
  [gg_topology_passes](../../src/environment/gg_topology_passes.hpp));
- **GG-26/GG-25** — env-профили GAME/IRON/CITY (дефолты byte-identical);
- **GG-28** — `scripts/gg_bake_heatmap.py` (постоянная выпечка hmprof → .txt);
- **heat-priority** — динамический PriorityField из heatmap (вне каталога).
