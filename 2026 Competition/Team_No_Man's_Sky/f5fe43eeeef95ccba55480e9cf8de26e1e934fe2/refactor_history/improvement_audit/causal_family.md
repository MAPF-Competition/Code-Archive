# Improvement audit — causal_pibt + pibt + tfog_pibt

Область: `solution/src/planner/causal_pibt/`, `pibt/`, `tfog_pibt/`.
Ревью 2026-06-15. Анализ только, код не менялся.

Контекст по диспетчеризации (verified):
- `pibt/PIBT` — `PlannerType::PIBT` (`planner_dispatch.cpp:1079`), single-step actions.
- `causal_pibt/CausalPIBT` — `PlannerType::CAUSAL_PIBT` и `PIBT_TF` (общий
  `g_causal_pibt`, ветка PIBT_TF включает Frank-Wolfe; `planner_dispatch.cpp:164,476`).
- `tfog_pibt/TfogPibtPlanner` — `TFOG_PIBT` (multi-step rollout,
  `planner_dispatch.cpp:218`); FW-фаза также используется `TFOG_EPIBT[X]`
  (`refresh_traffic_flow`, :338).

Все три семейства — **НЕ flagship** (флагман — EPIBTX/MSEPIBTX). Это
research/baseline планеры. Severity ниже выставлена с поправкой на это:
high = реальный crash/UB или грубая некорректность в коде, который РЕАЛЬНО
исполняется при выборе соответствующего planner'а.

---

## BUG / CORRECTNESS

### [HIGH] Гарантированный `exit(1)` при re-expansion закрытого узла в flow-A* (PIBT_TF / TFOG_*)
- **Файл:** `causal_pibt/search.cpp:136-143` (зеркало в `tfog_pibt/search.cpp` —
  там без exit, см. ниже).
- **Что:** `astar()` упорядочивает open по `cmp_less_of` =
  `op_flow + all_vertex_flow + (g+h)` (`search_node.cpp:94-109`). При попадании
  на УЖЕ ЗАКРЫТЫЙ узел с лучшим `re_of`-значением код печатает
  `"error in astar: re-expansion"` и делает `exit(1)`.
- **Why (по коду):** `op_flow` и `all_vertex_flow` накапливаются ПО ПУТИ
  (`search.cpp:102,104,111-112`): `op_flow += (flow[curr].d[d]+1)*flow[next].d[opp]`,
  `all_vertex_flow += (Σflow[next].d)/2`. Это НЕ consistent-эвристика: два разных
  пути в один и тот же узел дают разный накопленный flow-штраф. Узел может быть
  извлечён (закрыт) по «дорогому» по flow пути P1, а позже достижим по «дешёвому»
  P2 с меньшим total → `re(temp_node,*existing)` истинно на закрытом узле →
  `exit(1)`. Классический failure порядка с path-dependent (неконсистентной)
  стоимостью в open. `g` монотонна и `h` (HM/манхэттен) консистентна, но СУММА с
  flow-термами — нет.
- **Когда срабатывает:** при ненулевом `flow[]` (т.е. после того как несколько
  агентов добавили траектории), на карте с альтернативными маршрутами разной
  загрузки (warehouse-аисли, rand). Стартовый такт (flow=0) безопасен — отсюда
  не ловится в smoke на пустом flow.
- **Suggestion:** убрать `exit(1)`; разрешить re-expansion закрытого узла
  (re-open: снять `closed`, пересчитать, `open.push`) — стандартная обработка
  неконсистентной эвристики в weighted/flow-A*. Либо хранить `best_total` и
  пропускать, если хуже, без падения. Минимум — заменить `exit(1)` на re-open.

### [HIGH] Потенциальное переполнение `int` в накоплении `op_flow` flow-A* (PIBT_TF / TFOG_*)
- **Файл:** `causal_pibt/search.cpp:93,102,111`; то же `tfog_pibt/search.cpp:54-55,64`,
  поле `int contraflow`/`vertex_load` в `tfog_pibt/search_node.hpp:15-16`,
  `op_flow`/`all_vertex_flow` — `int` в `causal_pibt/search_node.hpp:14-15`.
- **Что:** `temp_op = (flow[curr].d[d]+1) * flow[next].d[opp]` — произведение двух
  счётчиков потока; `op_flow` суммирует это по всему пути (длина до диаметра карты).
- **Why (по коду):** `flow[cell].d[dir]` инкрементится по +1 за каждого агента,
  чья traj использует это ребро (`flow.cpp:add_traj`/`tfog flow.cpp:add_flow_for_path`).
  На warehouse/iron с ~10000 агентов, сходящихся в коридор, один счётчик ребра
  достигает тысяч. Произведение ~10^7..10^8 на ребро, сумма по пути длиной
  сотни-тысячи клеток → ~10^11, что **превышает INT_MAX (~2.1·10^9)**. Знаковое
  переполнение `int` — UB; на практике даёт отрицательный `op_flow` → ломается
  упорядочивание open и срабатывает re-expansion guard (см. находку выше) или
  выдаётся бессмысленный guide-path.
- **Suggestion:** `op_flow`/`all_vertex_flow`/`contraflow`/`vertex_load` и
  промежуточные `temp_op`/`total` сделать `int64_t`. Дешёвый фикс, снимает и UB,
  и часть re-expansion-падений.

### [MEDIUM] TFOG multi-step rollout игнорирует межагентные коллизии при симуляции (TFOG_PIBT)
- **Файл:** `tfog_pibt/planner.cpp:189-220` (`rollout_state`), вызывается из
  `simulate_one_step` (:292-299) внутри цикла `plan_multi_step` (:369-385).
- **Что:** между PIBT-итерациями rollout двигает КАЖДОГО агента по его действию
  через `rollout_state`, который проверяет ТОЛЬКО стену (`map[next]!=0`), но НЕ
  занятость клетки другими агентами. PIBT-проход (`run_pibt_step`) на step==0
  бесконфликтен, но реальный исполнитель добавляет delay'и/turning-задержки —
  агенты НЕ продвигаются синхронно как в rollout.
- **Why:** на step>0 предсказанное состояние расходится с реальным (та же
  природа divergence, что задокументирована для STEP-режима EPIBTX в `todo.md`
  §«STEP↔SYNC»). Для TFOG это усугубляется тем, что guide-path и priority
  фиксируются ОДИН раз в начале `plan_multi_step` (:357-361) и НЕ обновляются
  между rollout-шагами. Чем длиннее `min_plan_steps`, тем более stale хвост
  горизонта.
- **Suggestion:** либо ограничить горизонт TFOG (использовать только первые
  1-2 шага, остальное wait — как раньше делал `fill_plan_with_waits_after_first`),
  либо мерить деградацию throughput при больших `min_plan_steps` на dense.
  Это объясняет, почему TFOG проигрывает EPIBTX на warehouse. Низкий приоритет
  для самого TFOG (не flagship), но важно если кто-то возьмёт TFOG-guide в EPIBTX.

### [MEDIUM] `derive_action` для разворота на 180° крутит всегда CW; нет выбора кратчайшего поворота (TFOG_PIBT, CAUSAL_PIBT)
- **Файл:** `tfog_pibt/pibt.cpp:119-140` (`derive_action`), `causal_pibt/pibt.cpp:105-136`
  (`getAction`).
- **Что:** при `direction == (orientation+2)%4` (разворот на 180°) обе функции
  безусловно возвращают `ROTATE` (CW). За 2 такта агент развернётся (ROTATE,
  ROTATE) — корректно по числу тиков, но направление поворота фиксировано CW и
  не выбирается с учётом того, кому агент мешает / куда выгоднее повернуться.
- **Why:** для 180° CW и CCW эквивалентны по стоимости (2 поворота), так что это
  НЕ баг корректности. Но: `getAction`/`derive_action` вызываются ОДИН раз за
  такт и определяют только первый поворот; между тиками `next_loc` может
  пересчитаться, и агент может «передумать» на полпути разворота — это уже
  существующее поведение DCR-машины. Помечаю как риск/мелочь, не как баг.
- **Suggestion:** опционально выбирать сторону разворота так, чтобы освободить
  клетку позади (анти-deadlock эвристика). Низкий приоритет.

### [LOW] `get_d` возвращает 3 (NORTH) для `diff` вне {±1, ±cols} (включая diff==0)
- **Файл:** `causal_pibt/utils.cpp:8-13`.
- **Что:** `get_d(diff)` = `diff==1?0 : diff==-1?2 : diff==cols?1 : 3`. Для любого
  другого `diff` (в т.ч. `diff==0` — wait/self, или невалидный диагональный
  переход) молча возвращает 3.
- **Why (по коду):** в `add_traj`/`remove_traj` (`flow.cpp:26-29,46-49`) `d` берётся
  от `loc-prev_loc` соседних точек траектории — там diff всегда валиден (соседи).
  В `astar` (`search.cpp:81`) — тоже валидные соседи. Так что в текущих
  вызовах diff∈{±1,±cols} гарантирован соседством, и баг латентен. Но функция
  хрупкая: нет assert/обработки diff==0, любой будущий вызов на не-соседней паре
  тихо испортит flow-индекс (запишет в d=3/NORTH).
- **Suggestion:** добавить `assert` на валидность diff или явный возврат
  sentinel (-1) для невалидного diff, как сделано в `tfog grid.cpp:direction_of`
  (он корректно возвращает -1). Привести `causal get_d` к тому же контракту.

---

## PERF

### [HIGH] PIBT (pibt/): `get_paths` пересчитывается и аллоцирует вектор на каждый вызов get_nodes/poses/edges; в hot-path вызывается многократно
- **Файл:** `pibt/pibt.cpp:11-63`. `get_paths` строит 3 `std::array` (rotation-walk
  + forward) и возвращает их в `std::vector<std::array<uint32_t,3>>` (heap-аллок).
  `get_nodes_path`/`get_poses_path`/`get_edges_path` (:53-63) каждый зовёт
  `get_paths(...)[k]` — т.е. **считают все 3 пути и аллоцируют вектор, отдают один**.
- **Why (по коду):**
  - `add_path` (:65-85) зовёт `get_poses_path` + `get_edges_path` → **2 полных
    `get_paths`** (2 rotation-walk + 2 vector-аллока) на каждый add.
  - `remove_path` (:87-106) — то же, 2 `get_paths`.
  - `get_used` (:108-135) — `get_poses_path` + `get_edges_path` → ещё 2.
  - `build` (:152-154) внутри `std::sort`-компаратора зовёт `get_nodes_path(r,lhs)`
    и `get_nodes_path(r,rhs)` — **по 2 `get_paths` на каждое сравнение** (хоть и
    на 4 элементах).
  - Конструктор (:212-214) делает `add_path` для ВСЕХ роботов на старте каждого
    PIBT-инстанса, а инстанс создаётся заново каждый planning-call
    (`planner_dispatch.cpp:1079`).
  Итого на один `build` шаг — десятки `get_paths`, каждый с heap-аллокацией
  3-элементного вектора. На 10k агентов это сотни тысяч аллокаций/такт.
- **Suggestion:** (1) `get_paths` возвращать через out-параметры/`std::tuple` без
  вектора, либо `struct { array nodes, poses, edges; }` (без heap). (2) Кешировать
  результат на `(r, desired)` в рамках одного `solve()` — desired меняется редко.
  (3) Не пересчитывать все 3 массива, когда нужен один. Ожидаемо кратное ускорение
  PIBT-планера. (Этот planner не flagship, но дёшево и чисто.)

### [MEDIUM] causal/tfog PIBT: аллокация `std::vector` кандидатов на каждый (рекурсивный) вызов
- **Файл:** `causal_pibt/pibt.cpp:39-40` (`std::vector<int> neighbors;
  std::vector<PIBT_C> successors;` в `causalPIBT`), `tfog_pibt/pibt.cpp:85`
  (`std::vector<PibtCandidate> candidates;` в `run_causal_pibt`,
  `enumerate_candidates` делает `candidates.clear()` но вектор всё равно создаётся
  заново у caller'а на каждый вызов).
- **Why:** `causalPIBT`/`run_causal_pibt` вызывается на каждого агента и
  РЕКУРСИВНО по swap-цепи (до `kPibtMaxRecursionDepth=4096`). Каждый вызов
  аллоцирует 1-2 маленьких вектора (≤5 элементов) + сортирует. На 10k агентов ×
  rollout-шаги (tfog) — заметный аллокационный трафик в hot-path.
- **Suggestion:** переиспользовать thread-local/scratch-буфер фиксированного
  размера 5 (`std::array<PIBT_C,5>` + count), либо передавать reusable-вектор
  через контекст (`PibtContext` уже есть в tfog — добавить туда scratch). Соседей
  максимум 4 + wait = 5, размер известен статически.

### [MEDIUM] tfog `get_nodes_path`-эквивалент отсутствует, но `PathDistanceTable::probe` лениво BFS-ит на каждый guide-heuristic; повторные probe при росте deviation
- **Файл:** `tfog_pibt/path_distance.cpp:33-63` (`probe`), вызывается из
  `compute_guide_heuristic` (`tfog_pibt/pibt.cpp:14-24`) для КАЖДОГО кандидата
  каждого агента каждого rollout-шага.
- **Why (по коду):** `probe` инкрементально расширяет BFS от точек guide-path до
  тех пор, пока `source` не покрыт. Если агент далеко от своего русла, BFS-фронт
  большой; кеш (`label_`) сбрасывается при каждом `rebuild_from_path`
  (:14-31, `label_++`). После Frank-Wolfe (который перестраивает trajs) все
  path_dist-таблицы инвалидируются → первые probe каждого агента на новом такте
  заново разворачивают BFS. На dense это значимая доля времени PIBT-фазы.
- **Suggestion:** замерить долю времени в `probe` (счётчик расширений). Если
  велика — ограничить радиус BFS (cap dist_to_path) с fallback на HM, либо считать
  guide-heuristic только когда агент близко к руслу, иначе сразу HM. Гипотеза,
  нужен профиль.

### [LOW] `frank_wolfe` (causal): крутит фикс-цикл по `replan_order` без проверки бюджета внутри itera-тяжёлого `update_traj`
- **Файл:** `causal_pibt/flow.cpp:88-100`. Цикл `while (now < timelimit)` берёт
  `index = count % num_agents`, зовёт `remove_traj` + `update_traj` (полный A*).
  Бюджет проверяется только МЕЖДУ агентами.
- **Why:** один `update_traj` = полный flow-A* до цели (`search.cpp astar`), на
  большой карте это миллисекунды; проверка `now<timelimit` стоит на входе в
  итерацию, так что можно перебрать дедлайн на стоимость одного A*. Плюс
  `count % num_agents` после полного прохода начинает реплан тех же агентов в том
  же порядке (deviation не пересчитывается внутри FW) — поздние итерации реплэнят
  уже хорошо лежащих агентов. Не баг, но бюджет тратится неоптимально.
- **Suggestion:** периодически (раз в N) пересчитывать `update_fw_metrics` для
  свежего порядка, либо рандомизировать индекс. Низкий приоритет (PIBT_TF
  отключён дефолтом).

---

## FEATURE / IDEA (throughput)

### [LOW] tfog flow-A*: tie-break только по смене направления; нет HM-tie-break как в EPIBTX
- **Файл:** `tfog_pibt/search_node.hpp:45-62` (`SearchNodeOrdering`),
  `tfog_pibt/search.cpp:51` (`tie_score`).
- **Идея:** guide-path A* при равном total ломает ничью по `g` (длиннее путь
  вперёд) и `tie_score` (смена направления). Можно добавить лёгкий congestion-/
  HM-tie-break, чтобы guide-path заранее обходил исторически забитые клетки
  (есть `movement_heatmap`, см. `todo.md` DynamicHM). Это локально для TFOG.
- Расширение известного (DynamicHM/tflow) под новым углом: применить heatmap
  не как REPLACE-дистанцию, а как tie-break в flow-A*. Низкий риск, default-off.

### [LOW] Объединить три семейства PIBT в одно ядро (техдолг → меньше расхождений)
- **Файл:** `causal_pibt/pibt.cpp` (`causalPIBT`) и `tfog_pibt/pibt.cpp`
  (`run_causal_pibt`) — почти идентичная логика causal-PIBT с backtracking,
  но разные мелкие контракты: tfog добавил явный `depth`-limit
  (`kPibtMaxRecursionDepth`, `tfog pibt.hpp:31`), а `causal causalPIBT` рекурсию
  НЕ ограничивает (`causal_pibt/pibt.cpp:91`) → теоретический stack-overflow на
  патологической swap-цепи в CAUSAL_PIBT/PIBT_TF (на 10k агентов цепь обычно <50,
  но гарантии нет). 
- **Why:** расхождение контрактов — источник будущих багов; tfog уже исправил
  то, что в causal осталось как риск.
- **Suggestion:** портировать depth-limit из tfog в `causal causalPIBT` (дешёвый
  анти-overflow guard), либо объединить реализации. Помечено как risk ниже тоже.

---

## RISK / техдолг

### [MEDIUM] `causal causalPIBT` без потолка глубины рекурсии — риск stack overflow (CAUSAL_PIBT / PIBT_TF)
- **Файл:** `causal_pibt/pibt.cpp:91` — `causalPIBT(lower_id, curr_id, ...)`
  рекурсия по swap-цепи без depth-параметра/лимита (в отличие от tfog-версии,
  где `kPibtMaxRecursionDepth=4096`, `tfog pibt.cpp:73-77`).
- **Why:** длина цепи = число вытесняемых агентов; в худшем случае ~num_agents
  (10k) кадров стека рекурсии. Каждый кадр держит локальные `std::vector neighbors,
  successors`. Глубокая цепь на dense → переполнение стека/большой расход.
- **Suggestion:** добавить `int depth` и потолок, как в tfog. Дёшево, снимает
  worst-case crash.

### [LOW] `init_dist_2_path` assert на дубликаты клеток в guide-path может падать (DEBUG)
- **Файл:** `causal_pibt/heuristics.cpp:100` —
  `assert(dp.dist2path[p].label != dp.label || dp.dist2path[p].cost == MAX_TIMESTEP)`.
- **Why:** guide-path из flow-A* теоретически не должен содержать повторов
  (A* по closed-set не возвращается в узел), так что assert обычно держится.
  Но если когда-нибудь path построится с дублем клетки (напр. из-за re-open после
  фикса re-expansion выше), assert упадёт в DEBUG. Связка с фиксом #1 — учесть.
- **Suggestion:** при фиксе re-expansion проверить, что traj не получает дублей;
  либо смягчить assert.

### [LOW] Неиспользуемый тип `Int2` и поле `count` в causal — мелкий шум (не для этого аудита, но рядом с логикой)
- **Файл:** `causal_pibt/types.hpp:28-30` (`struct Int2` нигде не используется),
  `causal_pibt/planner.cpp:86,94` (`count` инкрементится, не читается).
- Помечено как наблюдение; чистота — зона refactor_audit, не дублирую подробно.

---

## Сводка приоритетов
1. **search.cpp re-expansion `exit(1)` + int-overflow op_flow** (HIGH, crash/UB на
   PIBT_TF/TFOG_* при ненулевом flow на больших картах) — оба чинятся вместе:
   int64 + re-open вместо exit.
2. **PIBT get_paths аллокации** (HIGH perf, дёшево) — out-param/struct + кеш.
3. **causal causalPIBT depth-limit** (MEDIUM risk) — портировать из tfog.
4. **TFOG rollout без коллизий** (MEDIUM) — объясняет TFOG-проигрыш на warehouse;
   ограничить горизонт/мерить.
