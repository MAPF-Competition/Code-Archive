# TICK_DIJKSTRA — per-tick планировщик для micro-pipeline

Замена EPIBTX_TICK_MICRO. Решает фундаментальную проблему «грубого» op-pool'а:
вместо выбора из набора готовых operations длины `depth × action_cost`
(например, `FCF`, `RWF`) каждый агент планирует **per-tick** через Dijkstra
по своему собственному state-graph'у. На каждом тике агент выбирает один из
4 atomic-ходов (continue / start F / start R-C / wait 1 tick) — это даёт
**fine-grained timing**, которого нет у EPIBTX_TICK.

> Контекст: на dense сценариях EPIBTX_TICK_MICRO теряет ~30% к
> PMSEPIBTX_LNS baseline (rand-A 500t: 695 vs 777; simple_6 3000t: 47 vs 65).
> Главный наблюдаемый источник потерь — **plan oscillation**: per-tick replanning
> каждый тик выдаёт чуть другой план, агент успевает выполнить только первый
> 10-тиковый primitive и попадает в новый "decision point" с уже другим
> намерением. Reason: op-pool оперирует блоками по 10 ticks, агент не умеет
> «подождать ровно 1 тик и потом стартовать».

---

## 1. Мотивация на одном примере

simple_6: 3×3 grid, агенты 0..5 в cells 0..5, cells 6,7,8 свободны.

```
   0 1 2 8
   3 4 5 8   (8 = свободные cells 6,7,8 в нижнем ряду)
   . . .
```

agent=2 хочет в cell 0. Реальный trace из EPIBTX_TICK_MICRO (100 ticks):

```
t= 1  loc=2 ori=0 (East)  H=RRF  ← план: повернуть к Западу, потом F
t= 2..10  cnt 1→9 cur=R (10-tick R primitive)
t=11  loc=2 ori=1 (South) cnt=0 H=W   ← план поменялся! Только 1 R, не 2
t=11..20  W × 10 ticks (idle, никаких primitives)
t=21..23  H=WF (mixed)
t=24..30  W
t=31  H=F  ← наконец start F
t=32..40  F primitive (loc 2 → loc 5)
t=41  loc=5  (40 ticks на 1 шаг, и не туда куда хотел изначально)
```

**40 тиков на 1 cell, фактически 1 R + 10 W + 1 F**, тогда как
эффективное решение (R + R + F = повернуться на 180° и идти West) занимает
30 тиков. Потеря 25%.

**Корень**: в op-pool EPIBTX op[1]=R после op[0]=R даёт horizon RRF, но
**execution** только первый action (10 тиков). На втором тике совершенно
другая планировка — потому что reservation table за 10 тиков changed,
solver greedy переоценил оптимальный first action.

Решение: **не давать solver'у выбирать "блок из 3 действий"**, давать ему
выбирать **что делать в каждый отдельный тик**. План длиной N тиков —
последовательность N atomic выборов.

---

## 2. State агента

```
struct AgentState {
    uint32_t node;      // graph node (orientation-aware! см. Graph)
    uint8_t  primitive; // FREE / F / R_CW / R_CCW
    uint16_t progress;  // 0..duration-1 (только если primitive != FREE)
    uint16_t tick;      // tick offset от now (0..T_max-1)
    bool     in_delay;  // если true, агент force-W (counter не растёт)
};
```

**Важно:** `node` — это graph node, encoding `(cell, orientation)` через
`Graph::get_node(pos, dir)` (см. `graph.hpp`). Из node извлекаемые:
- `Graph::get_pos(node).get_pos()` → cell index.
- `Graph::get_pos(node).get_dir()` → orientation (0=E, 1=S, 2=W, 3=N).

Это нужно для:
- HM-эвристики (`HM[node][target]` orientation-aware, не просто cell-aware).
- Доступа к `forward_edges6` через `Graph::get_forward_edges6(node)`.
- Forward transitions: `Graph::get_to_node(node, FORWARD) == 0` → нет
  валидного forward (стена / obstacle / GG-blocked).

`primitive=FREE` — агент готов выбирать новый ход.
`primitive=F` — агент в середине forward primitive, после `duration - progress - 1`
тиков попадёт в `Graph::get_to_node(node, FORWARD)`.

### 2.1 in_delay state

Если робот в delay (`Robot.in_delay=true`, см. `robot.hpp:36`), Simulator
**принудительно ставит W** для этого агента (`Simulator.cpp:176-180`):
```cpp
if (curr_states[i].delay.inDelay) {
    actions[i] = Action::W;
}
```

И `counter` НЕ инкрементируется. Это значит, что **планировщик не может
выбирать** ничего, кроме «W на 1 tick», пока агент в delay. Семантика
delay: агент **просто стоит**, последовательность ticks = `WWWW...` пока
`in_delay` не сменится на false.

В Dijkstra для in_delay агента:
- Единственный edge из любого state — `wait 1 tick` (т.е. `s.tick + 1`,
  ничего больше не меняется).
- При переходе на `tick + 1` спрашиваем у `roll` (snapshot system_states):
  всё ещё in_delay? Если да — продолжаем W. Если нет — обычные transitions.

В практике: для **планирования** мы не знаем будущее значение `in_delay`
(оно генерируется simulator'ом стохастически). Берём текущее значение и
держим до конца horizon — это approximation. Если delay завершится
раньше — на следующем тике solver увидит новое состояние и перепланирует.

Размер state-space на одного агента: `nodes × primitives × duration =
~4·cells × 4 × 10 = 160·cells`. На warehouse_large (10K cells) ≈ 1.6M
nodes теоретически. Bounded horizon T_max (см. §13.2) ограничивает
expansion до ~`4 × T_max × (1 + branching)` = десятки-сотни на агента.

---

## 3. Переходы

Дано `s = (loc, ori, primitive, progress)`:

### 3.1 Если `primitive != FREE` и `progress < duration - 1`:
Forced continuation. Один edge:
```
s → s'
s'.loc = s.loc
s'.ori = s.ori
s'.primitive = s.primitive
s'.progress = s.progress + 1
s'.tick = s.tick + 1
cost = 1 (tick)
```

### 3.2 Если `primitive != FREE` и `progress == duration - 1`:
Primitive completes. Один edge:
```
если primitive == F:
    s'.loc = forward_neighbor(s.loc, s.ori)
    s'.ori = s.ori
если primitive == R_CW:
    s'.loc = s.loc
    s'.ori = (s.ori + 1) % 4
если primitive == R_CCW:
    s'.loc = s.loc
    s'.ori = (s.ori - 1 + 4) % 4
s'.primitive = FREE
s'.progress = 0
s'.tick = s.tick + 1
cost = 1
```

### 3.3 Если `primitive == FREE` и НЕ in_delay:
До 4 edges (свободный выбор):

```
A) wait 1 tick (всегда доступен):
   s' = (node, FREE, 0, tick + 1)
   cost = 1

B) start F (доступен ⟺ Graph::get_to_node(s.node, FORWARD) != 0):
   s' = (node, F, 0, tick + 1)
   cost = 1
   (через duration тиков агент окажется в Graph::get_to_node(node, FW))

C) start R_CW (всегда доступен — поворот в любую сторону):
   s' = (node, R_CW, 0, tick + 1)
   cost = 1

D) start R_CCW (всегда доступен):
   s' = (node, R_CCW, 0, tick + 1)
   cost = 1
```

**Edge availability**: edge B (start F) **отсутствует** если впереди
стена/obstacle/non-graph-node. Это проверяется через
`Graph::get_to_node(node, FORWARD) == 0` (см. graph.cpp:127-131:
`to_n = to_node[node][forward_action]; if (!to_n) continue;`).

### 3.4 Если `primitive == FREE` и in_delay:

Только edge A (wait 1 tick). Forced W.

### 3.5 Degenerate case Δ=1 (action_cost = 1):

Когда все агенты FREE (нет in-primitive), `infer_action_cost()` возвращает 1.
В этом случае:
- F primitive не имеет «в-процессе» состояния: start_F мгновенно ⟶ FREE на
  next_node. Прогресс 0..-1 = пустой.
- Reservation: vertex_fn(next_node, s.tick) + 6 edges на s.tick.
  (vertex_prev не резервируется — см. §6.1.)

В этом случае дизайн упрощается до single-tick PIBT, что является
дегенератом TICK_DIJKSTRA. Сохраняется.

**Итого:** в state primitive=FREE и НЕ in_delay — до 4 edges, иначе forced 1 edge.

---

## 4. Граф переходов (компактно)

```
                  ┌──────────────────────────┐
                  │   FREE (loc, ori)        │
                  └────┬──────┬──────┬──────┬┘
        wait 1 tick    │      │      │      │  start F
        ──┐           │      │      │      │  ────────────┐
          │           │      │      │      │              │
          ▼           │      │      │      ▼              │
        FREE          │      │      │   F(progress=0)    │
       (loc, ori)     │      │      │  (loc, ori)        │
       tick+1         │      │      │  tick+1            │
                      │      │      │   ▼                │
                      │      │      │   F(progress=1)    │
                      │      │      │   ...              │
                      │      │      │   F(progress=d-1)  │
                      │      │      │   ▼                │
                      │      │      │   FREE             │
                      │      │      │  (next_loc, ori)   │
                      │      │      │  tick+d            │
                      │      │      │                    │
                      │      │      └────────────────────┘
                      │      │
                      │      │  start R_CCW
                      │      └────────────┐
                      │                   ▼
                      │                 R_CCW(prog=0)
                      │                 ▼ ... ▼
                      │                 FREE(loc, ori-1)
                      │                 tick+d
                      │
                      │  start R_CW
                      └────────────────┐
                                       ▼
                                     R_CW(prog=0)
                                     ▼ ... ▼
                                     FREE(loc, ori+1)
                                     tick+d
```

`d = primitive_duration` (= action_cost, обычно 10 тиков в LoRR).

---

## 5. Cost и эвристика

Cost per edge = 1 (tick).

**Эвристика всё в тиках** (единая шкала с g-score).

`HM[node][target]` из `SharedEnvironment::heuristic_matrix` возвращает
**граф-distance в действиях** (количество F/R/CCR-шагов). Чтобы привести
к тикам, **домножаем на action_cost**:

```
h_ticks(s.node, target) = HM[s.node][target] × action_cost
```

Это гарантирует:
- `(duration - progress - 1)` ≤ `action_cost - 1` < `action_cost` ≤
  `HM × action_cost` для любого ненулевого расстояния.
- Тики до завершения текущего primitive **меньше** тиков для одного нового
  действия. Эвристика монотонна и не «перекрывает» HM-составляющую.

### 5.1 Эвристика для всех состояний

```
если primitive == FREE:
    h(s) = HM[s.node][target] × action_cost

если primitive == F (заходит в next_node = Graph::get_to_node(node, FW)):
    h(s) = (duration - progress - 1)              # тики до completion
         + HM[next_node][target] × action_cost    # дальше от next_node

если primitive == R_CW:
    h(s) = (duration - progress - 1)
         + HM[Graph::get_to_node(node, R_CW)][target] × action_cost

если primitive == R_CCW: аналогично
```

### 5.2 Anti-W-loop

Чтобы агент не «сидел вечно» в FREE-W loop когда HM не уменьшается,
используем weighted A*:
```
f(s) = g(s) + h(s) × penalty_factor
```

`penalty_factor` ≥ 1 (рекомендуем 1.0..2.0, на тюнинге) — формально теряет
optimality, но для greedy-планирования это допустимо. Конкретное значение —
параметр конфига.

В alternative — добавить положительную **`cost_per_W` > 1** для wait-edges,
делая W чуть дороже start_*. Это сохраняет optimality, но штрафует idle.

---

## 6. Reservation table

Та же per-tick таблица, что в EPIBTX_TICK:
- `used_pos[pos][tick]` = owner robot id (или -1).
- `used_edge[edge][tick]` = owner robot id.
- Слоты 0..T_max-1, где **T_max = `tick_depth × action_cost`**.
  `tick_depth` — конфиг-параметр (аналог `epibt.depth`), по умолчанию 3.

То есть для action_cost=10 (simple): T_max=30 (~3 primitives ahead).
Для action_cost=5 (rand-A): T_max=15 (~3 primitives ahead, но физически
меньше времени). Параметр `tick_depth` подобрать на бенче.

`tick_depth=3` даёт «3 действия вперёд» как у baseline EPIBT depth=3 —
честное сравнение. Увеличение `tick_depth` пропорционально удорожает
Dijkstra (больше ticks = больше memory + больше expansion).

### 6.1 Что резервирует каждое действие

Каждое действие в Dijkstra-пути агента `r` записывает себя в reservation
table — помечает `used_pos[cell][tick] = r` или `used_edge[edge][tick] = r`
для конкретных `(cell, tick)` или `(edge, tick)` пар.

Обозначения:
- `r` — id агента.
- `t` — момент времени (tick) начала действия. Это `s.tick` в state, на
  котором действие принято.
- `d` = `action_cost` = `primitive_duration` = длительность F/R/CCR
  primitive в тиках (обычно 10).
- `A` — клетка, где агент физически в момент `t` (его текущая позиция).
- `B` — клетка-сосед в направлении ori (для F: `Graph::get_to_node(node, FW)`'s
  cell).
- `e0..e5` — 6 directed edges из `Graph::get_forward_edges6(node)`.

#### Действие `start_F` (агент в A → запускает F, через d тиков будет в B):

Занимает d тиков (с момента `t` до `t+d-1` включительно). Резервации:

```
used_pos[A][t]      = r
used_pos[A][t+1]    = r
used_pos[A][t+2]    = r
...
used_pos[A][t+d-2]  = r       ← всё это время агент физически в A (in primitive)

used_pos[B][t+d-1]  = r       ← в последний тик primitive агент въезжает в B
used_edge[e0][t+d-1] = r      ← sweep envelope: 6 edges
used_edge[e1][t+d-1] = r
used_edge[e2][t+d-1] = r
used_edge[e3][t+d-1] = r
used_edge[e4][t+d-1] = r
used_edge[e5][t+d-1] = r
```

Всего занимаемых cells: `(d-1)` для A + `1` для B + `6` edges = `d+6`
записей в таблице.

#### Действие `start_R_CW` / `start_R_CCW` (агент стоит в A, вертится):

Занимает d тиков, никуда не движется:

```
used_pos[A][t]      = r
used_pos[A][t+1]    = r
...
used_pos[A][t+d-1]  = r       ← d тиков подряд в A, без edges
```

Всего `d` записей.

#### Действие `wait_1` (агент в A на 1 тик):

```
used_pos[A][t]      = r
```

Всего 1 запись. На `t+1` агент снова FREE, может выбирать новое действие.

#### Continue-edges (forced при `progress > 0`):

Не добавляют **новых** записей сверх того, что `start_F` / `start_R_CW` /
`start_R_CCW` уже сделали при старте. То есть: записи делаются **один раз**
при принятии start-действия, на все d тиков вперёд. Continue-edges в
Dijkstra-графе нужны только чтобы Dijkstra **прошёл** через эти tick'и в
состоянии state-machine'а (увеличить `s.tick` на 1, оставив `primitive`
неизменным).

> Альтернатива (если код пошагово): start-edge записывает только `t` и
> `t+d-1`-части, а continue-edges пишут `t+1..t+d-2` пошагово при
> expand'е. Эквивалентно по результату, но дешевле по памяти если
> Dijkstra ранний exit (некоторые continue-tick'и не дойдут). На
> практике — выбирать в имплементации.

### 6.2 Почему prev_vertex full interval нужен

Можно подумать, что 6 edges описывают весь sweep, и prev_vertex избыточен.
Это верно для F⇄F коллизий. Но для **F⇄R/C/W**:

- Z делает W в cell A on tick t+5: Z reserves vertex(A, t+5).
- Мы делаем F (A→B), start_F at t=0. Если бы наша prev только vertex(A, t=0):
  слот t+5 для нас не резервирован → нет конфликта в reservation.
- НО физически: мы в A с тика 0 до 8 (transitioning out), Z тоже в A с
  тика 5 → physical collision на тиках 5-8.

Чтобы поймать это, **prev на полный interval [t, t+d-2] обязателен**. Edges
не покрывают F⇄static-vertex case (edges описывают F-motion, не static).

### 6.3 Принципиальное отличие TICK_DIJKSTRA от EPIBTX_TICK

**Не reservation model**, а **action granularity**:

| | EPIBTX_TICK | TICK_DIJKSTRA |
|---|---|---|
| Atomic выбор | op_index (из pool ~25 ops длины 3) | per-tick edge (4 вариантов) |
| W granularity | 1 W в op = `action_cost` ticks | wait_1 edge = **1 tick** |
| Plan length | depth × action_cost = ~30 ticks | T_max ticks (parameter) |
| Reservation | identical | identical |
| Conflict | identical | identical |
| Chain push | по op pool | по Dijkstra path |

Главный выигрыш — **W=1 tick**: позволяет timing synchronization (см.
§11.3 head-on swap).

### 6.4 Why все 6 edges нужны

Edge model (6 edges от prev_node) ловит F⇄F:
- `[0]` Forward A→B (две F через тот же edge).
- `[1]` Swap B→A.
- `[2,3]` Sideways entries в A.
- `[4,5]` Sideways exits из B.

Это уже было в EPIBTX_TICK и проверено: попытка убрать edges[4,5] дала
**catastrophic regress** (см. session 2026-05-11 #5: rand-A 500t
`tasks 695 → 159`). Сохраняем все 6 без изменений.

---

## 7. Conflict detection

Для agent r при попытке добавить state `s'` в его path:

```
for каждое (pos, tick) или (edge, tick) которое s' резервирует:
    if used_table[pos/edge][tick] != -1 и != r:
        conflict с владельцем used_table[pos/edge][tick]
```

Возвращаем:
- `-1` если конфликтов нет.
- `robot_id` если ровно один владелец среди всех конфликтов.
- `-2` если 2+ разных владельцев.

Аналогично `get_used` в EPIBTX_TICK.

---

## 8. Priority order

Аналог `init_used_pos_edge_and_order` из `epibtx_tick.cpp:381-409`:

1. **Сортируем по `priority` ASC** (closer-to-goal первым). `priority` =
   HM distance к target + cumulative distance через remaining waypoints
   (`shared_env_bridge.cpp:2917-2927`).
2. Пересчитываем `robot_power[r] = ((max_idx - idx) / max_idx)²`. Disabled
   агенты — power=0.
3. **Финальная сортировка** order DESC по `robot_power` → closest-to-goal
   первый.

### 8.1 In-primitive агенты обрабатываются отдельно

Аналог Pass 1 из `init_seed_desires` (`epibtx_tick.cpp:451-478`):

1. Перед основным циклом `solve()`:
   - Для каждого in-primitive агента (move_phase != WAIT, primitive_progress > 0):
   - Запустить Dijkstra с **fixed first action** = continue current primitive.
   - В Dijkstra это означает, что начальный state имеет `primitive != FREE`,
     и единственный outgoing edge — forced continuation.
   - Если path найден без conflict → add to table, mark `placed[r]=true`.
   - Если **не найден** (uncontrolled conflict): `skipped_init_[r]=true`,
     reserve как W-locked block.

2. Пометить `skipped_init_[r]` агентов как **не displaceable** в chain push.

3. В основном `solve()` обрабатывать только free агентов + in-primitive
   которые не skipped.

### 8.2 Запрет displacement in-primitive

При chain push (см. §10), если потенциальный displacement target — это
in-primitive агент, **skip его**. Аналог `if (skipped_init_[to_r])
continue;` в `build_impl` (epibtx_tick.cpp:337-339).

Причина: in-primitive агент **физически** обязан продолжать свой текущий
primitive (`primitive_lock_allows`), его план не может быть изменён.

---

## 9. Алгоритм планирования (high-level)

```python
def plan_all(agents, end_time):
    order = sort_by_priority(agents)  # closest-to-goal первый
    used_table = empty()
    paths = {}

    for r in order:
        if get_now() >= end_time:
            break

        # Шаг A: освободить (временно) reservations агента r
        # (на первой итерации нет, на последующих — если r ранее placed)
        remove_from_table(used_table, paths.get(r))

        # Шаг B: Dijkstra для агента r поверх used_table
        path = dijkstra(r, used_table)
        if path is None:
            # Не удалось — может быть нужен chain push (см. §10)
            path = wait_in_place(r)  # fallback

        # Шаг C: вернуть resservations агента r
        add_to_table(used_table, path)
        paths[r] = path

    return paths_to_horizon(paths)  # первый action каждого пути → staged
```

`dijkstra(r, used_table)`: Стандартный A* с состояниями `(node, prim, prog, tick)`
и edge-set из §3. На каждом expand проверяем что edge не конфликтует с
`used_table` (см. §7). Если конфликтует — этот edge пропускаем.

**Heuristic** = `h_ticks` из §5.1 (HM × action_cost + остаток primitive),
с `penalty_factor` для anti-W-loop.

**Bounded horizon**: останавливаем поиск, когда `tick >= T_max`
(см. §6 / §13.2: `T_max = tick_depth × action_cost`). Если за T_max не
достигли target, возвращаем лучший по `h(s)` путь.

**Goal-not-required**: не обязательно дойти до target в горизонте T_max;
агент может ставить промежуточные цели. Главное — **первый primitive**,
который попадёт в staged для исполнения.

---

## 10. Chain push (встроен в A*)

Идея: chain push **не отдельная процедура после A***, а **часть самого
A*** через расширенное состояние `(node, primitive, progress, tick,
blocker)`. A* по ходу expansion'а аккумулирует «кто мне мешает» и
обрубает ветки, где мешают двое разных.

### 10.1 Расширенный state

```
struct DijkstraNode {
    uint32_t node;
    uint8_t  primitive;
    uint16_t progress;
    uint16_t tick;
    bool     in_delay;

    uint32_t blocker;   // -1 = никто; иначе robot_id единственного
                        // агента, чьи reservations пришлось пройти насквозь
};
```

`blocker` — это **agent_id**, чей путь мы «нарушаем» по дороге, доходя
до текущего state. Если `blocker = -1`, путь полностью свободный.
Если `blocker = k`, мы «обещаем» что в случае accept'а этого пути,
агент k будет displaced (его path удаляется, и мы потом будем строить
ему новый).

### 10.2 Что делает expand при добавлении edge `s → s'`

Edge добавляет N записей в reservation table (см. §6.1: для start_F это
d+6 записей, для wait_1 — 1). Для каждой записи `(cell/edge, tick)`:

```
expand_edge(s, edge → s'):
    new_blockers_in_edge = {}                  # set of robot_ids
    for каждое (slot_kind=pos/edge, idx, tick) которое edge резервирует:
        owner = used_table[slot_kind][idx][tick]
        if owner == -1 or owner == r:
            continue                            # свободно или наш собственный
        new_blockers_in_edge.add(owner)

    # Объединяем с накопленным blocker'ом state'а s.
    candidate_blockers = ({s.blocker} ∪ new_blockers_in_edge) \ {-1}

    if |candidate_blockers| == 0:
        s'.blocker = -1                         # путь чистый
    elif |candidate_blockers| == 1:
        s'.blocker = единственный из candidate_blockers
    else:
        # 2+ разных blocker'ов на пути → multi-conflict, **обрубаем эту ветку**.
        return  # state s' не вставляется в open set
```

### 10.3 Какой path выбирает A*

A* как обычно ищет state с минимальным `f(s) = g(s) + h(s)`. Goal — state
с `node = target` и максимально низким `g + h_blocker_penalty`. Дополнительно
predпочтительно `s.blocker == -1` (полностью свободный).

Можно ввести `blocker_cost` = +constant штраф к g(s) если `blocker != -1`,
чтобы A* по возможности предпочитал free paths. Иначе chain push
эксплуатируется без необходимости.

Когда A* завершён, у нас лучший path с blocker'ом ∈ {-1, k}:

```
if best_path.blocker == -1:
    # Free path найден — никого не displaced.
    add best_path's reservations to used_table.
    paths[r] = best_path.
    return ACCEPTED.

elif best_path.blocker == k:
    # Single-conflict path с агентом k.
    if cannot_displace(k):                    # см. §10.4
        # Откат: try W-only path (наш path без displacement).
        return wait_in_place_or_failed().
    
    # Displace k:
    remove paths[k] from used_table.
    add best_path's reservations to used_table.
    paths[r] = best_path.

    # Рекурсивно построить новый путь для k:
    new_path_k = dijkstra(k)                   # тот же алгоритм
    if new_path_k успешно:
        add new_path_k's reservations.
        paths[k] = new_path_k.
        return ACCEPTED.
    else:
        # Откатиться: вернуть оригинальный k's path, удалить наш.
        remove best_path's reservations.
        add original paths[k] back.
        return FAILED (наш агент r остаётся в W или fallback).
```

### 10.4 Когда `k` НЕ displaceable

`cannot_displace(k)` true в одном из:

- `skipped_init_[k]` — k в primitive (Pass 1 init), его path фиксирован,
  не можем менять.
- `priority(k) <= priority(r)` — k ближе к цели, чем r. Не displace того,
  кто ranked выше нас. (priority = HM × action_cost; меньше = ближе.
  Equality защищает от tie-loops.)
- `curr_visited[k]` set — k уже в текущей рекурсивной цепочке (cycle).
  Нельзя дважды displace одного агента в одном chain.
- `visit_count[k] >= max_visits_per_solve` — k уже displaced
  `max_visits_per_solve` раз в этом solve(). См. §10.5.

### 10.5 Visit limit (параметр)

В одном `solve()` каждый агент может быть displaced не более **X раз**
(параметр). Default **X = 10**.

`visit_count[k]` — счётчик displacement'ов агента k в текущем solve().
Сбрасывается в начале solve(). При chain push к k: `visit_count[k] += 1`.
Если `visit_count[k] >= X` — k больше не displaceable в этом solve().

X = 10 — стартовое значение, тюнить на бенчах. Это защита от blow-up
(агент в плотном кластере displaced десятки раз — теряем timing budget),
без жёсткого ограничения на recursion depth (chain может быть длинным,
если каждый шаг полезный).

**Нет ограничения на длину рекурсии** — chain push продолжается, пока:
- Найдено бесконфликтное решение (blocker=-1), или
- Все candidate'ы для displacement исчерпаны (cannot_displace для всех
  встречных k), или
- Время вышло (`get_now() >= end_time`).

### 10.6 Что если A* не нашёл ни одного path?

`A*` exhausted (например все ветки truncated multi-conflict, или path
не достигает target за T_max). Возможные результаты:
- Path with `blocker=-1`, не достигающий target — best-effort (greedy).
- Path with `blocker=k`, не достигающий target.
- Нет path вообще: единственный edge доступен — `wait_1`. Агент стоит на
  этом тике, на следующем перепланирует.

Fallback: всегда `path = [wait_1]` (vertex(A, t)). Минимально безопасно.

---

## 11. Примеры

### 11.1 Один агент, 1×3 коридор, без помех

```
Grid: [0][1][2]          duration=10

Agent A at loc=0, ori=East (looks toward cell 1).
Target: cell 2.

Dijkstra строит:
state₀ = (loc=0, ori=E, FREE, prog=0, tick=0)
   edge start_F → 
state₁ = (loc=0, ori=E, F, prog=0, tick=1)
   forced continue ×8 →
state₉ = (loc=0, ori=E, F, prog=8, tick=9)
   forced complete →
state₁₀ = (loc=1, ori=E, FREE, prog=0, tick=10)   ← добрался до cell 1
   start_F → ... → forced complete →
state₂₀ = (loc=2, ori=E, FREE, prog=0, tick=20)   ← target reached

Total cost: 20 ticks. План: F, F (2 × duration).

Reservation в used_table:
tick 9:  vertex(cell=1) = A,  edges from (0,E) [6 edges]
tick 19: vertex(cell=2) = A,  edges from (1,E) [6 edges]

Horizon для staged:
A's plan = [start_F, continue×9, start_F, continue×9]
         = [F, F]      (только первые actions попадают в staged_actions
                         через expand_to_simulator_actions)
```

### 11.2 Два агента paravozik, А впереди

```
Grid: [0][1][2][3]

A at loc=0, ori=E (node = pos_to_node[0][E]), target=3.
B at loc=1, ori=E (node = pos_to_node[1][E]), target=3.
duration = 10.

В order: B первым (closer to goal).

B's Dijkstra:
state(0) (B's node, FREE, prog=0, tick=0)
   → start_F → (F-primitive cycle, 10 ticks)
   → (B's new node = pos_to_node[2][E], FREE, prog=0, tick=10)
   → start_F → (...)
   → (pos_to_node[3][E], FREE, prog=0, tick=20)  ← target reached

B reserves (без vertex prev для F):
tick 9:  vertex(cell=2)=B, 6 edges from B's start node на tick 9.
tick 19: vertex(cell=3)=B, 6 edges from pos_to_node[2][E] на tick 19.

A's Dijkstra:
state(0) (A's node = pos_to_node[0][E], FREE, prog=0, tick=0)
   → start_F → ... → (pos_to_node[1][E], FREE, prog=0, tick=10).

Конфликт?
A's reservation tick 9: vertex(cell=1)=A. B's reservations включают
   vertex(cell=2) и edges от node pos_to_node[1][E]. Cell 1 ≠ Cell 2,
   разные vertices.

A's 6 edges from pos_to_node[0][E] на tick 9 (см. graph.cpp:139-153):
   [0] (0,E)→(1,E) forward
   [1] (1,W)→(0,W) swap
   [2] (0,N)→(0,N) entry from south         ← т.е. F-edge ИЗ neighbor's perp
                                                # (perp1 of E = N; neighbor южнее = (0,1,N))
                                                # Скорее: edge_for_forward((0,1), S) = (0,1,S)→(0,0,S)
   [3] симметрично с perp2 = S
   [4] (1,N)→(1,1,N) exit B-cell to north   ← edge_for_forward(pos_b=(1,0), perp1=N)
   [5] (1,S)→(1,-1,S) exit B-cell to south

B's 6 edges from pos_to_node[1][E] на tick 9:
   [0] (1,E)→(2,E)
   [1] (2,W)→(1,W)
   [2] sideways entry в B's prev cell = (1,0). edge_for_forward((1,1), S) = (1,1,S)→(1,0,S).
   [3] edge_for_forward((1,-1), N) = (1,-1,N)→(1,0,N).
   [4] sideways exit из B's next cell (2,0). edge_for_forward((2,0), N) = (2,0,N)→(2,1,N).
   [5] edge_for_forward((2,0), S) = (2,0,S)→(2,-1,S).

A's edges vs B's edges:
- A's [4] = (1,0,N)→(1,1,N).  B's [3] = (1,-1,N)→(1,0,N).  ← Разные!
  A's [4] выходит из (1,0) на север, B's [3] входит в (1,0) с юга.
- A's [5] = (1,0,S)→(1,-1,S). B's [2] = (1,1,S)→(1,0,S).  ← Разные!
- A's [0..3] vs B's [0..5] — попарно проверяем: разные edges (другие cells/dirs).

→ Пересечений edges нет, vertex'ы тоже разные.
→ ✓ Конфликта НЕТ, paravozik работает.

A → cell 1 at tick=10. Start_F → cell 2 at tick=20. Start_F → cell 3 at tick=30.

Total: A 30 ticks (3 cells × 10), B 20 ticks (2 cells × 10).
```

**Проверка через геометрию sweep**:
- A's sweep box (0,0)→(1,0): xmin=0, xmax=2 (size=1, sweep), ymin=0, ymax=1.
- B's sweep box (1,0)→(2,0): xmin=1, xmax=3, ymin=0, ymax=1.
- Overlap по x ∈ [1,2]. По y ∈ [0,1] полный.
- `moving_boxes_collide` с dvx = (1-0)-(2-1) = 0 → checks d0x ∈
  (-size, size) strict: d0x = 0-1 = -1, boundary → **NOT overlap**.
- ✓ physically paravozik OK, и наша reservation модель это правильно отражает.

### 11.3 Head-on swap (без помех — только W спасает)

```
Grid: [0][1]

A at loc=0, ori=E, target=1.
B at loc=1, ori=W, target=0.

Naive plan: A: start_F, B: start_F одновременно.
А's vertex(1) at tick=9. B's vertex(0) at tick=9. Vertex'ы разные.
A's edges от (0,E) включают F-edge (1,W)→(0,W). 
B's edges от (1,W) включают F-edge (0,E)→(1,E). 
Hmm, эти разные edges. Но swap edge: 
A's edges включают (1,W)→(0,W) [reverse edge for A's forward].
B's edges от (1,W) включают (1,W)→(0,W) [his own forward edge].
→ same edge → CONFLICT.

OK один из них должен W'ить. Скажем B's priority lower (further from goal? 
depends на HM, но в этом игрушечном примере, оба symmetric). 
Допустим A processed first.

B's Dijkstra после A reserved (0→1):
Option 1: start_F — conflict (как выше).
Option 2: wait 1 tick. state(1) FREE at tick=1.
          Then start_F at tick=1, conflict? Now A is at tick=10 already 
          в primitive F с progress=9. A's reservation tick 9 = vertex(1).
          B's start_F at tick=1: vertex(0) at tick=10. A's tick 10 — 
          A уже в FREE на cell=1 at tick 10 (нет vertex reservation у A на 
          tick 10).
          B's edges от (1,W) at tick 10: F-edge (1,W)→(0,W) и (0,E)→(1,E).
          A's tick 10: A никаких reservations не имеет (только tick 9 был).
          → no conflict, B's start_F OK.

B's full plan: wait 1 tick, then F (10 ticks) → cell 0 at tick=11.
Это **на 1 tick дольше** обычного F (10 vs 11), но конфликт обошли.

Это **невозможно в EPIBTX op-pool**: W в op — это 10 ticks wait, не 1.
EPIBTX agent был бы W (10 ticks) + F (10 ticks) = 20 ticks, плюс рассинхрон
с next-tick replan'ом.
```

### 11.4 simple_6 worked example (rotation cycle)

```
Grid 3×3 (cells 0..8):
   0 1 2
   3 4 5
   6 7 8       cells 6,7,8 свободны на t=0

agents at t=0:
   a=0..5 в cells 0..5, все ori=E (East).
tasks (после reveal):
   a=0 → target=0 (waypoint 0 task 0)        ← уже на target
   a=1 → target=0 (task 9)
   a=2 → target=0 (task 6)
   a=3 → target=3 (task 4)                   ← уже на target
   a=4 → target=3 (task 1)
   a=5 → target=3 (task 7)

duration = 10. T_max = 30 (tick_depth=3).
```

**Состояние priority order** (closest-to-goal first). Priority в Robot
вычисляется как HM-action-distance × action_cost (см. §8 + §5):

```
priority(a=0) = HM[0,E][0] × 10 = 0  (на target)
priority(a=3) = 0                    (на target)
priority(a=1) = HM[1,E][0] × 10 ≈ 30 ticks (R + R + F = 3 actions × 10)
priority(a=5) = HM[5,E][3] × 10 ≈ 30
priority(a=2) = HM[2,E][0] × 10 ≈ 40 ticks (R + R + F + F = 4 actions)
priority(a=4) = HM[4,E][3] × 10 ≈ 30
```

(Точные значения зависят от HM-computation; цифры выше — round estimate.)

Order: `[a=0, a=3, a=1, a=5, a=4, a=2]`.

**TICK_DIJKSTRA на t=1 (планирование сразу всех):**

1. **a=0** (closest, на target). Цель = waypoint 0, уже там.
   Простой план: `wait_1, wait_1, ...` (stay) или `R/F` для перехода
   на next waypoint = cell 1. Допустим Dijkstra выбирает start_F →
   cell 1 at t=11. Reserves: vertex(0)=a=0 на [t=1..t=9],
   vertex(1)=a=0 на t=10, edges на t=10.

2. **a=3** (на target=3). Аналогично, start_F → cell 4 at t=11.
   Reserves: vertex(3) [1..9], vertex(4) на 10, edges на 10.

3. **a=1** в cell 1 хочет → cell 0. ori=E, нужно повернуть на W.
   Best path: start_R_CW × 2 (E→S→W), потом start_F. 30 ticks.
   **Но cell 0 будет занят a=0 на tick 10..18 (его prev cell сменилась
   на 1 на tick 10)**. На самом деле a=0 покидает cell 0 на tick 10
   → cell 0 свободна с tick 10. Но a=1's path: R_CW (10t) → ori=S
   → R_CW (10t) → ori=W → start_F (10t) → cell 0 at t=31.
   Это **>30 = T_max**. Dijkstra находит частичный путь.
   - Конфликт с reserved a=0? a=0 reserved cell 1 на tick=10. a=1's
     resservation: vertex(1) на [1..30] (он там физически весь plan).
     a=0 хочет vertex(1) на tick=10. **CONFLICT**: a=1 vs a=0 на
     vertex(1, tick=10).
   - Chain push? a=0 priority lower (numerically =0, a=1 priority=10).
     `priority(to_r=a=0) <= priority(r=a=1)` ⟺ `0 <= 10` → TRUE → **НЕ
     displaceable** (a=0 closer to goal, не displaceable).
   - a=1 ищет alt путь. **wait_1** на t=1: добавим waits до t=11. На
     t=11 a=0 уже завершил F → cell 0 свободен.
     a=1: wait_1 × 10, then R_CW × 2, then F. Не помещается в T_max=30.
     Dijkstra возвращает **best-by-heuristic**: greedy одна wait_1 на
     t=1, expand дальше — найдёт лучший в T_max.
   - В итоге **a=1 в этот тик выбирает W**, на следующем тике пере-
     планирует с учётом обновлённого state.

4. **a=5** в cell 5 хочет → cell 3. Аналогично a=1 (через 2 R + F).
   Конфликт с a=3 на cell 4 (Promise: a=3 reserves vertex(4) на 10).
   a=5 wait, ждёт пока a=3 уедет.

5. **a=4** в cell 4 хочет → cell 3. ori=E, нужен U-turn (R+R+F).
   Reservation conflict: a=3 хочет cell 4 на tick 10 (his next).
   chain push: a=4 priority=10, a=3 priority=0. Нельзя displace a=3.
   a=4: alternative path с W. **Plan: wait_1 на t=1**.

6. **a=2** в cell 2 хочет → cell 0. Через cell 5 (свободный путь):
   start_R_CW (E→S), потом F → cell 5 (через 20 t). Но cell 5 = a=5,
   на t=1 ещё. К t=20 a=5 будет... possibly свободен.
   Альтернативно: cell 2 → cell 5 → cell 8 (вниз через grid).
   Plan: start_R_CW (E→S, 10t) → start_F (cell 5, 10t)
        → start_F (cell 8, 10t) → arrive at t=30.
   Reservation: vertex(2) [1..9], vertex(5) на t=19, edges...
   - Конфликт vertex(5, t=19) с a=5's reservation vertex(5, 1..10)?
     a=5 wait_1 уже = vertex(5, t=1). На t=2 a=5 может снова planning.
     На текущем тике a=2's plan reservations на tick=1..30, a=5's
     plan reservations на tick=1..10 (только W).
     a=2's vertex(5) на tick=19 vs a=5's vertex(5) на tick=1..10
     **РАЗНЫЕ ticks, no conflict**.
   - a=2 принят с path: R_CW, F to cell 5, F to cell 8.

**Что получаем на t=1**:

| agent | first_action в staged | через duration |
|---|---|---|
| a=0 | start_F (cell 0 → 1) | arrives cell 1 at t=11 |
| a=3 | start_F (cell 3 → 4) | arrives cell 4 at t=11 |
| a=1 | wait_1 | stays cell 1 |
| a=5 | wait_1 | stays cell 5 |
| a=4 | wait_1 | stays cell 4 |
| a=2 | start_R_CW | starts rotating |

**На t=11** (a=0 и a=3 завершили F):
- a=0 в cell 1, a=3 в cell 4.
- a=1, a=5, a=4 всё ещё в исходных, но cell 0 и cell 3 свободны.
- a=2 в cell 2, ori=S (после R), готов делать F.

На t=11 replan:
- a=1 в cell 1, target=0. cell 0 свободна (a=0 ушёл). Plan: R_CW × 2 + F
  → cell 0 at t=41. **Но т.к. ori=E, R_CW на S+W = 2 поворота.** Чтобы
  ускорить — можно R_CCW × 2 (через North → West). И a=1 в cell 1, ori=E
  → R_CCW × 2 → ori=W → F → cell 0. 30 ticks.

И т.д. Каждый агент **по факту** делает progress, но не моментально.

**Главное преимущество TICK_DIJKSTRA vs op-pool на этом примере:**
1. **W=1 tick** позволяет агентам с занятыми путями подождать **ровно
   столько**, сколько нужно — не залипают в 10-tick W блоках.
2. **Per-tick replanning видит освободившиеся клетки** сразу, не ждёт
   completion 30-тикового plan window.
3. **Coordinated rotation** через cells 6,7,8 формируется естественно:
   агенты с свободным F (a=2,4,5 → cell 8/5/7) делают F, остальные
   ждут точечно.

**Expected на simple_6 3000t**:
- baseline (MSEPIBTX_LNS): 65 tasks.
- EPIBTX_TICK_MICRO (текущий): 47 tasks (-28%).
- TICK_DIJKSTRA (target): ≥ 55 tasks (gap < 15%), целевой ≥ 65.

---

## 12. Архитектура (integration)

```
                                                                
   ┌─────────────────── Simulator tick loop ────────────────────┐
   │                                                            │
   │  for tick = 0..T:                                          │
   │                                                            │
   │    sync_shared_env(env)                                    │
   │                                                            │
   │    if planning_round (раз в window_size):                  │
   │      Executor::execute_process_new_plan                    │
   │      └→ process_new_plan_micro                             │
   │          g_simulator_staged_ptr = &staged                  │
   │          (как сейчас — side-channel)                       │
   │                                                            │
   │    Executor::next_command                                  │
   │     └→ next_command_micro_planner                          │
   │         ┌─────────────────────────────────────────────┐   │
   │         │  TICK_DIJKSTRA pipeline (NEW)                │   │
   │         │                                             │   │
   │         │  1. fill_robots_from_roll                   │   │
   │         │                                             │   │
   │         │  2. sort agents by priority                 │   │
   │         │                                             │   │
   │         │  3. for r in order:                         │   │
   │         │       path[r] = dijkstra(r, table)          │   │
   │         │       if conflict → chain push (§10)        │   │
   │         │       add path[r] to table                  │   │
   │         │                                             │   │
   │         │  4. horizon[r] = first primitive из path[r] │   │
   │         │  5. *g_simulator_staged_ptr = horizon       │   │
   │         │  6. agent_command[i] = GO                   │   │
   │         └─────────────────────────────────────────────┘   │
   │                                                            │
   │    Simulator::move()                                       │
   │      executes staged_actions[i].front()                    │
   │                                                            │
   └────────────────────────────────────────────────────────────┘
```

`run_micro_solver` в `executor_dispatch.cpp` получает новый `case`:

```cpp
case straple::PlannerType::TICK_DIJKSTRA: {
    straple::TICK_DIJKSTRA solver(robots, end_time, epibt_seed);
    solver.solve();   // плот первой попытки
    solver.solve();   // повторно — chain push'ы могут переоценить
    take_horizon(solver);
    break;
}
```

Сигнатура `TICK_DIJKSTRA::solve()` идентична EPIBTX_TICK — для drop-in
replacement.

---

## 13. Дополнительные детали реализации

### 13.1 Структуры данных

```cpp
struct DijkstraNode {
    uint32_t node;       // graph node (orientation-aware)
    uint8_t  primitive;  // 0=FREE, 1=F, 2=R_CW, 3=R_CCW
    uint16_t progress;
    uint16_t tick;
    bool     in_delay;
};

struct DijkstraEdge {
    enum Action { WAIT, START_F, START_R_CW, START_R_CCW, CONTINUE, COMPLETE };
    Action action;
    DijkstraNode from, to;
};
```

**Open/closed sets**: НЕ использовать `std::unordered_map<uint64_t, ...>` —
hash overhead на 100k+ expansions недопустим. Использовать **flat index**:
```
flat_index(node) = node × (4 primitives × max_progress × T_max) + ...
visited[flat_index] = bool
g_score[flat_index] = uint16_t
```

Размер per-agent: `n_graph_nodes × 4 × max_progress × T_max`. На warehouse
(40K nodes × 4 × 10 × 30) = 48M entries. **Не помещается per-agent.**

Mitigation: **discount progress**. Внутри одного start_F primitive
последовательность (F, prog=0, tick=t) → (F, prog=1, tick=t+1) → ... → (F,
prog=d-1, tick=t+d-1) → (FREE, prog=0, tick=t+d) — это **линейная цепь**
без alternatives. Достаточно хранить только **FREE-состояния** в open set,
а переходы через primitive сжимать в один super-edge `(FREE, node, tick) →
(FREE, next_node, tick + d)` стоимостью d.

Тогда state-space сокращается до `n_graph_nodes × T_max` ≈ 1.2M на агента.
Допустимо.

### 13.2 Bounded horizon

**`T_max = tick_depth × action_cost`**, где `tick_depth` — конфиг-параметр
аналогично `epibt.depth`. Default `tick_depth = 3` (= 3 действия как у
baseline). Для simple action_cost=10 → T_max=30. Для rand-A action_cost=5 →
T_max=15.

В horizon идёт **первый action** Dijkstra-пути для каждого агента (то, что
агент будет делать в текущий тик):
- если плана start_F → push F в staged.
- если start_R_CW → push R.
- если start_R_CCW → push C.
- если wait → push W.
- если continue current primitive → push F/R/C соответствующий.

Только 1 запись на агента в staged_actions[i] (per-tick replan'инг
переписывает на каждом тике).

### 13.3 Goal pruning

Если в Dijkstra достигаем target (`s.node` имеет cell == target), early-exit.
Если не достигаем за T_max, используем **best-by-heuristic node** как
псевдо-цель — это нода с минимальным `h(s)` среди всех expanded FREE
состояний.

### 13.4 Inheritance (warm-start)

Per-tick replanning страдает plan oscillation. Mitigation — **prefer same
first action** через tie-breaking в Dijkstra:

```
сохраняем prev_first_action[r] из staged предыдущего тика.
в Dijkstra при tie на f-score, prefer edge с .action == prev_first_action[r].
```

Это проще, чем `compute_effective_seed` в EPIBTX_TICK_MICRO, и не требует
tracking `prev_loc/prev_ori` (которые в op-pool нужны для shift семантики).
В TICK_DIJKSTRA состояние агента уже включает `node`, и проверка валидности
сводится к тому, что соответствующий edge доступен в текущем state.

### 13.5 Multi-pass

После первого прохода через `order` (все агенты получили `path`), можно
запустить второй проход:
- сбросить reservation table.
- пересортировать order (randomized seed или reverse).
- повторить.

Если score (sum of h(start) - h(end) по всем агентам) лучше — сохранить
новые пути. Иначе откатиться.

Параметр `multi_pass_count` (default 2 как `solve(); solve();` в EPIBTX_TICK).

---

## 14. Ожидания и risks

### 14.1 Что должно стать лучше

1. **Плотные сценарии (simple_6, maze)**: fine-grained W (1 tick) даст
   агентам возможность подождать ровно столько, сколько нужно для разруливания
   coordination. Текущий 47/65 на simple_6 3000t должен сократить разрыв.
2. **Сценарии с delays** (rand-A pDelay=0.01): per-tick replan + 1-tick W
   позволит синхронизироваться с агентом, попавшим в delay, без переплана
   всего блока.

### 14.2 Что может стать хуже

1. **Большие плотности (rand-A с 1500 агентов)**: state-space на агента
   растёт линейно от horizon×duration. Per-agent Dijkstra может быть дорогим.
   Mitigation: bounded T_max=20, A*-style heuristic.
2. **`solver_ok=false` чаще**: если Dijkstra не успевает за per-tick бюджет
   (~70ms) на 1500 агентов, потеряем планировку. Mitigation: early-exit при
   `get_now() >= end_time`, fallback на "continue current primitive / W".
3. **Memory**: T_max=20 × 4 ori × 4 primitive × duration=10 ≈ 3200 nodes/agent
   потенциально. На 1500 агентов ≈ 5M nodes total. Допустимо.

### 14.3 Метрики для приёмки

**Primary** (что должно работать ради цели):
- `tasks` на 11 сценариях ≥ baseline (PMSEPIBTX_LNS, TOTAL=49829).

**Secondary** (health checks — sign что система работает корректно):
- `errors per tick < 1% × n_agents`. На rand-A (1500 agents) это < 15
  errors/tick avg. Текущий EPIBTX_TICK_MICRO: ~21 errors/tick. Цель — ≤ 15.
- `solver_ok rate > 95%`. Логируется через `LORR_MICRO_SOLVER_STATS=1`.
  Сейчас обычно 100%, но новый planner может не успевать — отслеживаем.
- `chain_push_recurse_depth` distribution. Логировать **гистограмму глубин
  recursion** на каждом solve. Если 99% — depth=0 (нет displacement), это
  значит chain push не работает, и улучшения от него мало. Если есть
  depth=5..10 — механизм активен. Логировать через новую env-флаг
  `LORR_TICK_DIJKSTRA_STATS=1`.

### 14.4 Что НЕ делаем

- **LNS**: пользователь явно сказал не делать. Pure greedy + chain push.
- **Multi-step lookahead joint**: state-space слишком велик. Per-agent
  Dijkstra + per-tick coordination through reservation.

---

## 15. План реализации

### Фаза 1 (skeleton, 1-2 дня)

1. Создать `solution/src/planner/tick_dijkstra/tick_dijkstra.{hpp,cpp}`.
2. State + transitions + bounded Dijkstra без conflict checking.
3. Smoke test на simple_1 (1 agent, no conflicts) — должен достичь target.

### Фаза 2 (coordination, 2-3 дня)

1. Reservation table (re-use EPIBTX_TICK's `used_pos/used_edge`).
2. `get_used` совместимый с reservation table.
3. Priority order (re-use logic из EPIBTX_TICK).
4. Базовый solver: for r in order, dijkstra, add to table.
5. Smoke на simple_3, simple_6: должен делать >= EPIBTX_TICK_MICRO.

### Фаза 3 (chain push, 1-2 дня)

1. Внутри Dijkstra при conflict с владельцем `k`: предложить displacement.
2. PIBT-style recursion `<= 2*N`.
3. Re-test на dense scenarios.

### Фаза 4 (опт, 2-3 дня)

1. Inheritance / warm-start от прошлого тика.
2. Multi-pass solver с randomized order.
3. Tuning T_max, penalty_factor по бенчам.

### Фаза 5 (integration, 1 день)

1. Регистрация в `PlannerType::TICK_DIJKSTRA` (utils/config.hpp).
2. Case в `run_micro_solver`.
3. Полный bench на 11 сценариях.

**Total estimated: 1-2 weeks**.

---

## 16. Открытые вопросы / нужно решить до старта

1. **`primitive_duration` фиксированное?** В коде `infer_action_cost()` берёт
   `max(robots[*].primitive_duration)`. Если для разных агентов разное
   duration, state-space становится heterogeneous. Предполагаем уни— forme
   (как в EPIBTX_TICK), valid из smoke (rand-A: action_cost=5, simple: 10).
2. **`get_forward_edges6` — все 6 или 4?** В EPIBTX_TICK мы проверили, что
   все 6 нужны (попытка убрать [4,5] → tasks 695→159). Так что в
   TICK_DIJKSTRA те же 6 edges для F.
3. **Goal = first waypoint или all waypoints?** Текущий micro: Dijkstra
   только до `target` (= next waypoint). После прибытия — task progress,
   target обновляется на next в задаче. ОК для start.

---

## 17. Резюме

- **Замена** op-pool EPIBTX_TICK_MICRO на **per-tick state Dijkstra** для
  каждого агента.
- 4 atomic выбора в `FREE` state: wait 1 tick / start F / start R_CW / start R_CCW.
- Reservation table: та же, что в EPIBTX_TICK (vertex + 6 edges).
- Coordination: priority order + chain push (PIBT-style), как в EPIBTX_TICK.
- Fine-grained timing (W = 1 tick, не 10) — основной выигрыш над op-pool.
- Без LNS, без joint state explosion.
- Estimate 1-2 weeks реализации.
