# LNS Scheduler — техническое описание

Документ для инженера, который будет работать с `LnsScheduler` — assignment-планировщиком на основе Large Neighborhood Search в проекте LORR26 / Scheduling Track.

Все ссылки `file:line` — на коммитую, в которой лежит код во время написания доки. Конкретные сигнатуры/инварианты можно перепроверять там.

Файлы:

- `solution/src/scheduler/greedy/lns_scheduler.hpp` (~200 строк) — интерфейс.
- `solution/src/scheduler/greedy/lns_scheduler.cpp` (~1320 строк) — реализация.
- `solution/src/scheduler/greedy/lns2_scheduler.hpp/.cpp` — расширение с MULTI mode (отдельный класс, общая концепция).
- `solution/src/utils/config.hpp` — `LnsConfig`, `kDefaults.scheduler.lns`.
- `solution/src/utils/tools.hpp` — `launch_threads` (используется в `rebuild_dp`).

---

## 1. Что такое LNS scheduler в этом проекте

### Контекст

LoRR (League of Robot Runners) — lifelong MAPF: на каждом тике симуляции есть набор роботов и pool задач. Когда робот завершает свою задачу, ему надо назначить новую из пула free_tasks. Scheduler решает, какому свободному роботу `r` дать какую задачу `t`. Это classic assignment problem: минимизировать суммарную «стоимость» назначений по бюджету времени.

`LnsScheduler` — конкретная реализация этого scheduler'а. Он встроен в pipeline таким образом:

```
                                ┌────────────────────────┐
   shared_env_bridge.cpp  ────► │  LnsScheduler.update() │  ← read robots/tasks state
                                │  LnsScheduler.rebuild_dp() │  ← prefill DP rows (parallel)
                                │  LnsScheduler.solve()  │  ← warm-start + initial fill + LNS
                                └────────────────────────┘
                                            │
                                            ▼
                                    desires[r] = t  (output)
```

Bridge передаёт `end_time` (deadline) — scheduler работает «до победы или до таймаута».

### Что оптимизируется

Целевая функция (objective_kind, env `LORR_LNS_OBJECTIVE`):

- `0 = SUM` — Σ d(r, t). Классика, минимизирует суммарный пробег.
- `1 = SUM_SQ` — Σ d(r, t)². Квадратичный штраф за длинные рёбра.
- `2 = P95_SUM` (default) — sum of `(d - p95_threshold)+` по всем парам с `d > p95`. Атакует «хвост» распределения дистанций — в среднем робот доедет за то же время, но самые дальние пары становятся ближе. Устойчивее MAX (max_d) к одиночным выбросам.

Дистанция `d(r, t)` — взвешенная heuristic (см. раздел 4).

### Где встраивается

Класс используется только для assignment (не для path planning). Bridge вызывает три фазы:

```cpp
scheduler.update(timestep);          // refresh internal state
scheduler.rebuild_dp(end_time);      // prefill per-robot sorted task list
scheduler.solve(end_time);           // warm-start + initial fill + LNS
auto desires = scheduler.get_schedule();  // [robot_id] -> task_id
```

Output `desires` уходит дальше в planner (DEFAULT EPIBT), который уже ищет пути.

---

## 2. Состояние класса

Все поля — в `lns_scheduler.hpp:121-164`.

### Read/write поля (per-tick)

| Поле | Тип | Размер | Семантика | Где мутируется |
|------|-----|--------|-----------|----------------|
| `desires` | `vector<uint32_t>` | N (=robots.size()) | `desires[r] = task_id` (или `kNoTask`). **Главный output.** | `update()`, `add()`, `remove()` |
| `task_to_robot` | `vector<uint32_t>` | ≥ max_task_id+1 | reverse map: `task_to_robot[t] = r` (или `kNoRobot`). Инвариант: `desires[r]==t ⇔ task_to_robot[t]==r` | те же |
| `cur_score` | `double` | 1 | Текущее значение **objective** (SUM/SUM_SQ/P95_SUM) по всем (r,t) — running score, поддерживается инкрементально через `add()`/`remove()` (delta = `pair_contribution`). Не «всегда SUM» (см. ниже). | `add()`, `remove()`, прямые правки в `lns_loop` |
| `dp` | `vector<vector<pair<dist, task>>>` | N rows × \|free_tasks\| | Per-robot отсортированный список (dist, task) — для greedy initial fill. Заполняется в `rebuild_dp()`. | `rebuild_dp(r)` |
| `task_target` | `vector<uint32_t>` | ≥ max_task_id+1 | Cached `task.targets[0]` — первый waypoint. Hot path get_dist. | `update()` |
| `task_metric` | `vector<uint32_t>` | ≥ max_task_id+1 | Sum of HM(target[i] → target[i+1]) по всем waypoints, кроме первого ребра robot→target[0]. По сути — «длина task'а после того как робот к нему приехал». | `update()` |
| `free_robots` | `vector<uint32_t>` | R (свободных) | Роботы без taken-задачи. | `update()` |
| `free_tasks` | `vector<uint32_t>` | M | Задачи без taken-флага. | `update()` |
| `timestep_updated` | `vector<uint32_t>` | N | За какой timestep последний раз перестроена `dp[r]`. Используется как priority в `rebuild_dp(end_time)`: давно не обновлённые роботы — первыми. | `rebuild_dp(r)` |
| `cur_score`, `stats` | — | — | metric'и | `solve()` ветви |

### Important: `cur_score` отслеживает текущий objective

`cur_score` хранит значение текущей objective-функции (SUM/SUM_SQ/P95_SUM), а не фиксированную сумму `d(r,t)`. Он поддерживается инкрементально в `add()`/`remove()` (`lns_scheduler.cpp:88-114`) через `pair_contribution(d)` — вклад одной пары в objective:

```cpp
int64_t LnsScheduler::pair_contribution(uint32_t d) const {
    if (objective_kind == 0) return (int64_t)d;          // SUM:     вклад = d
    if (objective_kind == 1) { int64_t v = d; return v*v; }  // SUM_SQ:  вклад = d²
    return (d > p95_threshold) ? (int64_t)d : 0;         // P95_SUM: вклад = d при d>p95
}

void LnsScheduler::add(uint32_t r, uint32_t t) {
    const uint32_t d = get_dist(r, t);
    cur_score += pair_contribution(d) - pair_contribution(kUnreachablePenalty);
    task_to_robot[t] = r;
    desires[r] = t;
}
```

То есть delta при `add`/`remove` считается через `pair_contribution`, а не как сырой `get_dist`-SUM. Поэтому при `objective_kind=1/2` `cur_score` действительно равен SUM_SQ / P95_SUM, и `score_initial / score_final` в логах — значение реального objective. Полный пересчёт — `recompute_cur_score()` (`lns_scheduler.cpp:75-85`), вызывается в `lns_loop` после смены `p95_threshold` (для P95_SUM threshold меняется per-pass, поэтому running-delta устаревает). `obj_delta_*` функции считают тот же objective-delta для приёмки swap/repl.

### Persistent state (static, переживает уничтожение instance)

| Поле | Тип | Семантика |
|------|-----|-----------|
| `persistent_assignment` | `static unordered_map<task_id, robot_id>` | Снимок прошлого assignment, для warm-start на следующем тике. |
| `persistent_last_timestep` | `static uint32_t` | Последний timestep, когда сохранялся state. Используется для детекции рестарта симуляции (если новый timestep < last → reset). |

Объявлены: `lns_scheduler.hpp:162-164`. Определены: `lns_scheduler.cpp:36-37`.

`reset_persistent_state()` (`lns_scheduler.cpp:44-47`) — для чистого рестарта между независимыми runs (например, между бенч-сценариями в одном процессе).

### Параметры LNS (читаются в `update()`)

`lns_scheduler.hpp:128-145`:

```cpp
uint32_t source_weight = 1;            // sw в формуле get_dist
uint32_t max_iters     = 100000;       // потолок passes lns_loop
uint32_t swap_fraction = 70;           // K worst-pairs per pass
uint32_t initial_solver = 0;           // 0=GREEDY, 1=HUNGARIAN
uint32_t initial_hungarian_threshold = 300;
uint32_t objective_kind = 0;           // 0=SUM, 1=SUM_SQ, 2=P95_SUM
uint32_t p95_threshold = 0;            // обновляется per-pass для objective=2
uint32_t destroy_size      = 30;
uint32_t destroy_max_iters = 0;        // 0 = выключено
```

Defaults в `kDefaults.scheduler.lns` (`utils/config.hpp`, см. `kDefaults.scheduler.lns`):

```cpp
.source_weight               = 1,
.max_iters                   = 100000,
.swap_fraction               = 10,        // sf=10 победил sf=20 (+6.3%)
.initial_solver              = 1,         // HUNGARIAN initial (точный)
.initial_hungarian_threshold = 300,
.objective_kind              = 2,         // P95_SUM
.destroy_max_iters           = 0,         // destroy+repair выключен
```

То есть на eval-сервере: HUNGARIAN initial fill + P95_SUM objective + sf=10 (top-10 worst per pass).

---

## 3. Основной flow `solve(end_time)`

`lns_scheduler.cpp:1053-1121`. Пять фаз последовательно.

### Phase 1: warm_start

`lns_scheduler.cpp:276-310`.

Применяет `persistent_assignment` к текущему набору `free_robots` / `free_tasks`. Для каждой пары (t, r) из persistent проверяет:
- `r` ∈ `free_robots` (через bitmap),
- `task_to_robot[t] == kNoRobot` (задача ещё свободна),
- `task_pool.contains(t) && !is_taken && agent_assigned == kNoRobot` (защита от race с самим LoRR-движком).
- `desires[r] == kNoTask` (робот ещё не warm-started через что-то другое).

Валидные → `add(r, t)`, `stats.warmstart_kept++`. Невалидные → стираются из map'а, `stats.warmstart_dropped++`.

**Реальное время** на rand-A: `ws_ms ≈ 0.001-0.002ms` для R=0..2, ≈ 0.002ms для R=1500 (fresh start). Микроскопически.

**Complexity**: O(P), где P = |persistent_assignment|.

### Phase 2: initial_fill_greedy / initial_fill_hungarian

Решает: какие роботы остались без задачи после warm_start? Их надо заполнить.

`solve()` ветвится по `initial_solver` (`lns_scheduler.cpp:1070-1077`):

```cpp
if (initial_solver == 1 && n_free > 0 && n_free < initial_hungarian_threshold) {
    initial_fill_hungarian(end_time);
} else {
    initial_fill_greedy(end_time);
}
```

`n_free < 300` → Hungarian (точный min-sum). Иначе Greedy heap.

#### initial_fill_greedy

`lns_scheduler.cpp:314-355`. Стандартный priority-queue heap algorithm:

- `heap` хранит `(dist, robot, dp_index)`. Для каждого unassigned robot push'им head его `dp[r]` (это `(min_dist, task)` пара).
- Pop `(dist, r, idx)`. Если задача всё ещё свободна — `add(r, task_id)`. Иначе push следующую запись `dp[r][idx+1]`.
- Каждый robot заполняется ровно раз.

**Complexity**: O((R + assigned) log R) с heap.

**Реальное время** на rand-A initial tick (R=1500): `if_ms ≈ 0.04ms` — но это с уже отфильтрованным dp[r]. Real cost — в `rebuild_dp` (см. ниже).

#### initial_fill_hungarian

`lns_scheduler.cpp:1200-1246`. Точный min-sum через Jonker-Volgenant (классическая O(n³) реализация):

1. Соберите unassigned robots `rs`, unassigned free_tasks `ts`.
2. Cost matrix `n × cols` где `cols = max(n, m)`, dummy cells = 2^40.
3. Запуск `hungarian_min_sum(cost, n, cols)`.
4. Применить результат (только реальные ячейки, не dummy).

**Complexity**: O(n³) — для n=300 это ~27M ops, ~10ms (но n обычно меньше после warm-start).

Реализация JV — `lns_scheduler.cpp:1135-1195`. Standard, ничего необычного.

### Phase 3: lns_loop / lns_loop_parallel

Здесь основной CPU-spend. Запускается, когда warm-start + initial_fill дали полное (или почти) assignment, и есть остаток budget'а.

```cpp
const int parallel_threads = static_cast<int>(get_config().threads);
if (parallel_threads > 1) {
    lns_loop_parallel(end_time, parallel_threads);
} else {
    lns_loop(end_time);
}
```

Оба варианта подробно разобраны ниже (раздел 4 и 6).

**Реальное время** на rand-A initial fill tick (R=1500, T=2250): `lns_ms ≈ 0.002ms` — почти ничего, потому что Hungarian initial уже даёт near-optimal solution и LNS быстро исчерпывает improvements.

### Phase 4: Final fallback (`lns_scheduler.cpp:1096-1103`)

Просто пробегает все роботы; кому ещё нет задачи — берёт первую попавшуюся свободную:

```cpp
auto it = free_tasks.begin();
for (uint32_t r = 0; r < desires.size(); r++) {
    if (desires[r] != kNoTask) continue;
    while (it != free_tasks.end() && task_to_robot[*it] != kNoRobot) ++it;
    if (it == free_tasks.end()) break;
    add(r, *it);
    stats.fallback_assigned++;
}
```

Это safety-net для случая если `M < R` или если LNS почему-то не догнал.

### Phase 5: Сохранение persistent (`lns_scheduler.cpp:1107-1112`)

```cpp
persistent_assignment.clear();
for (uint32_t r : free_robots) {
    const uint32_t t = desires[r];
    if (t == kNoTask) continue;
    persistent_assignment[t] = r;
}
```

Только для `free_robots` (taken-задачи и так фиксированы LoRR-инвариантом — их не нужно warm-start'ить).

---

## 4. LNS-specific operations (детально)

### `get_dist(r, t)` — формула стоимости

`lns_scheduler.cpp:50-57`. **Hot path** — вызывается в каждом swap/repl scan.

```cpp
uint32_t get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) return kUnreachablePenalty;  // 1'000'000
    const uint32_t source = robots[r].node;
    const uint64_t dist_to_target = get_hm().get(source, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    return std::min(dist, kMax_uint32);
}
```

Формула:
```
dist(r, t) = source_weight × HM(robot.node → task.targets[0]) + task_metric[t]
```

`task_metric[t]` — суммарная HM-длина waypoint-to-waypoint (внутри task), кэшируется в `update()`. То есть `dist(r, t)` примерно — «общая длина пути робота, если он сейчас бросит и возьмёт эту задачу».

**Cost**: один HM-lookup + 2 multiplies + 1 add. На современной машине — ~5-10ns (HM — это hashmap или dense array).

### `add(r, t)` / `remove(r)` — bookkeeping

`lns_scheduler.cpp:88-114`. O(1) каждая. Поддерживают `cur_score` через `pair_contribution`-delta (objective-delta — см. выше).

### `obj_delta_repl(d_old, d_new)` — replacement delta

`lns_scheduler.cpp:1275-1287`. O(1).

```cpp
case SUM:     return (int64_t)d_new - (int64_t)d_old;
case SUM_SQ:  return d_new² - d_old²;
case P95_SUM: return contrib(d_new) - contrib(d_old);
              // где contrib(d) = (d > p95) ? (d - p95) : 0
```

### `obj_delta_swap(d11, d22, d12, d21)` — swap delta

`lns_scheduler.cpp:1251-1271`. O(1).

```cpp
case SUM:     return (d12 + d21) - (d11 + d22);
case SUM_SQ:  return d12² + d21² - d11² - d22²;     // sign flipped (см. cpp:1262)
case P95_SUM: return contrib(d12) + contrib(d21) - contrib(d11) - contrib(d22);
```

(Замечание о SUM_SQ-знаке: в коде `return a - b` где `a = d12² + d21²`, `b = d11² + d22²`. То есть signed delta = new - old, корректно.)

LNS принимает swap/repl если `delta < 0` (хотим минимизировать).

### `lns_loop` — sequential (главная функция)

`lns_scheduler.cpp:368-529`.

Структура **одного pass'а**:

1. **Rebuild assigned_dist** (только в первый pass; затем поддерживается inline через apply move'ов):
   ```cpp
   for (uint32_t r : free_robots) {
       const uint32_t t = desires[r];
       if (t == kNoTask) continue;
       assigned_dist.push_back({get_dist(r, t), r});
   }
   ```
   O(N).

2. **Top-K worst по dist**: nth_element + sort на префиксе `K_worst = min(swap_fraction, |assigned_dist|)`:
   ```cpp
   std::nth_element(begin, begin + K_worst, end, desc_first);
   std::sort(begin, begin + K_worst, desc_first);
   ```
   O(N + K log K).

3. **P95 threshold update** (если `objective_kind == 2`): `assigned_dist[N*0.05]` после sort — это 95-й перцентиль. Фиксируется на pass; внутри pass'а используется в `obj_delta_*` для O(1) delta-calc.

4. **Для каждой из K worst pair (r, t_cur)**:
   - **(A) Best replacement**: scan all `unassigned_tasks`, найти `t_new` с минимальным `obj_delta_repl(d_cur, d_new)`. O(U), где U = |unassigned_tasks|.
   - **(B) Best swap**: scan all `r2 ∈ free_robots, r2 != r`, для каждого посчитать `obj_delta_swap(d11, d22, d12, d21)`. O(N).
   - Если `best_delta < 0` — apply (replacement или swap).
   - Time-check каждые 8 pair'ов (`kTimeCheckInterval = 8`). Если deadline — break.

5. **End of pass**:
   - `pass++`, `lns_iters++`.
   - Если `time_out` — break.
   - Если `!any_improvement` — local optimum, break.

**Per-pass complexity**: `O(K · (N + U))`. На N=1500, K=10, U≈750: 10 · 2250 = 22500 ops. Плюс N для rebuild assigned_dist каждый pass и N + K log K на sort top-K. Всё вместе — несколько микросекунд за pass.

**Реальное время на rand-A** (lns_iters=1, R=1, K=1): `lns_ms ≈ 0.015ms`. На R=1500: lns_iters=0 (LNS не запускается, потому что Hungarian initial уже оптимален).

#### Apply move (детально)

Replacement (`lns_scheduler.cpp:521-534`):
```cpp
// best_delta уже посчитан через obj_delta_repl — это objective-delta.
cur_score += static_cast<double>(best_delta);   // obj-delta (не сырой SUM)
task_to_robot[t_cur] = kNoRobot;
task_to_robot[best_t] = r;
desires[r] = best_t;
// Подменяем best_t в unassigned_tasks на t_cur — O(N) find!
auto it = std::find(unassigned_tasks.begin(), unassigned_tasks.end(), best_t);
if (it != unassigned_tasks.end()) *it = t_cur;
else unassigned_tasks.push_back(t_cur);
assigned_dist[k].first = get_dist(r, best_t);
```

Swap (`lns_scheduler.cpp:535-545`):
```cpp
cur_score += static_cast<double>(best_delta);   // obj_delta_swap, не сырой SUM
task_to_robot[t_cur] = r2;
task_to_robot[t2] = r;
desires[r] = t2;
desires[r2] = t_cur;
assigned_dist[k].first = get_dist(r, t2);
```

**NB**: replacement делает `std::find` на vector — O(U). Это потенциальное место для ускорения (через unordered_set / position-tracking).

### `destroy_repair_iteration` — phase 4

`lns_scheduler.cpp:926-1051`. Запускается в `lns_loop` после основного цикла, но **только если** `destroy_max_iters > 0`. В `kDefaults` `destroy_max_iters = 0` → отключено. Эмпирически на 3-repeat sweep показал регрессию -0.7% к no-DR (`lns_scheduler.hpp:142-145`).

Алгоритм (если бы был включён):

1. Pick K random индексы из `assigned` пар (Fisher-Yates на K).
2. Snapshot: `snap_robots[K]`, `snap_tasks[K]`, `snap_desires_save[K]`, `old_score = cur_score`.
3. **Destroy**: для каждой picked pair вызвать `remove(r)`.
4. **Repair**: candidate_tasks = snap_tasks (то есть только K тасков, не подключаем unassigned). Cost matrix K × max(K, M=K). `hungarian_min_sum(cost, K, cols)` → `assign[]`. Применить `add(r, candidate_tasks[assign[i]])`.
5. **Accept/revert**: если `cur_score < old_score` → keep. Иначе — `remove()` всех snap_robots и восстановить `add(snap_robots[i], snap_desires_save[i])`.

Использует тот же `hungarian_min_sum` JV что и `initial_fill_hungarian`.

Complexity: O(K³) на JV + O(K · N) на remove/add. Для K=30 это ~27K ops + 90K ops, дёшево, но эмпирически не помогает.

---

## 5. Persistent state warm-start

Класс-static map переживает между вызовами LNS. На каждом тике bridge (по сути): создаёт scheduler instance, вызывает `update/rebuild_dp/solve`, забирает schedule, instance умирает. Но `persistent_assignment` — `static`, живёт.

Поэтому:
- На tick=0 fresh: `persistent_assignment.empty()` → нечего warm-start'ить → `initial_fill_*` назначает всех с нуля.
- На tick=1+: уже есть прошлое assignment. Большинство пар (r, t) ещё валидны (если робот не доехал и задача не taken). Warm_start применяет их за O(P), и `initial_fill_*` назначает только тех немногих, у кого что-то поменялось.

Это даёт огромный выигрыш на «спокойных» тиках — на rand-A когда R=0..2 free_robots, total `solve_ms ≈ 0.06-0.16ms` (см. логи).

### Detection реcтарта

`lns_scheduler.cpp:195-200`:
```cpp
if (persistent_last_timestep != UINT32_MAX && timestep < persistent_last_timestep) {
    persistent_assignment.clear();
}
persistent_last_timestep = timestep;
```

Если новый timestep меньше прошлого — это перезапуск симуляции в том же процессе (например, через benchmark.py с несколькими LoRR runs). Тогда `persistent_assignment` чистится.

Также есть `reset_persistent_state()` для явного reset снаружи.

### Validation в warm_start

`lns_scheduler.cpp:288-301`:
```cpp
bool keep = false;
if (r < is_free_robot.size() && is_free_robot[r] &&
    t < task_to_robot.size() && task_to_robot[t] == kNoRobot &&
    task_pool.contains(t) && !task_pool.at(t).is_taken &&
    task_pool.at(t).agent_assigned == kNoRobot) {
    if (desires[r] == kNoTask) {
        add(r, t);
        keep = true;
    }
}
```

Жёсткие проверки:
- `r ∈ free_robots` (bitmap),
- `t` ещё свободна (task_to_robot[t] != занят),
- `task_pool` подтверждает что задача ещё в pool и не taken и не assigned никому,
- робот ещё не получил задачу через что-то другое (defense-in-depth).

Если что-то не так — пара дропается из persistent_map.

---

## 6. Параллельный режим `lns_loop_parallel` (важная часть)

`lns_scheduler.cpp:550-920`. **Async island model**, активируется при `get_config().threads > 1` (env `LORR_THREADS`).

При `threads == 1` — fallback на sequential `lns_loop` (no overhead).

### Setup (sequential, главный поток) — `lns_scheduler.cpp:561-613`

```cpp
// Pre-compute initial unassigned (snapshot до spawn).
std::vector<uint32_t> initial_unassigned;
for (uint32_t t : free_tasks) {
    if (task_to_robot[t] == kNoRobot) initial_unassigned.push_back(t);
}

// SharedBest — единственная точка синхронизации между воркерами.
struct SharedBest {
    std::mutex mu;
    std::vector<uint32_t> desires;
    std::vector<uint32_t> task_to_robot;
    double cur_score = 0;
    uint64_t version = 0;
};
SharedBest best;
best.desires       = desires;             // copy from this->desires (baseline)
best.task_to_robot = task_to_robot;
best.cur_score     = cur_score;
best.version       = 0;

std::atomic<bool> stop_flag{false};

// Aggregated stats (atomic).
std::atomic<uint64_t> total_iters{0};
std::atomic<uint64_t> total_swaps_acc{0}, total_repls_acc{0};
std::atomic<uint64_t> total_swaps_att{0}, total_repls_att{0};
std::atomic<uint64_t> total_pushes{0}, total_pulls{0};

// Read-only snapshot для воркеров.
const uint32_t k_worst = swap_fraction;
const uint32_t max_iter = max_iters;
const uint32_t obj_kind = objective_kind;
const std::vector<uint32_t> &shared_free_robots = free_robots;
const std::vector<uint32_t> &shared_free_tasks  = free_tasks;
```

**NB**: `free_robots` / `free_tasks` / `task_target` / `task_metric` / `task_pool` / `robots[].node` / HM — read-only, шарятся между воркерами без mutex'а. Никто их не пишет.

### Что у каждого воркера локально (`lns_scheduler.cpp:615-643`)

```cpp
auto worker = [&](int worker_id) {
    std::vector<uint32_t> local_desires       = desires;             // copy
    std::vector<uint32_t> local_task_to_robot = task_to_robot;
    double                local_score          = cur_score;
    uint64_t              local_version        = 0;
    std::vector<uint32_t> local_unassigned    = initial_unassigned;
    uint32_t              local_p95           = 0;

    // Per-worker RNG: разные seed → разные перестановки top-K → разные пути.
    std::mt19937 rng(static_cast<uint32_t>(timestep) * 0x9E3779B9u
            + static_cast<uint32_t>(worker_id) * 0x85EBCA6Bu + 1u);

    std::vector<std::pair<uint32_t, uint32_t>> assigned_dist;
    assigned_dist.reserve(shared_free_robots.size());
    ...
};
```

### Локальные `obj_delta_repl/swap` (`lns_scheduler.cpp:657-693`)

Дублируют class-level методы, но используют **`local_p95`** вместо `this->p95_threshold`. Иначе чтение `this->p95_threshold` — race с другим воркером, который пишет в свой p95.

Эти лямбды дёргают switch по `obj_kind` (snapshot из `this->objective_kind`).

### Main loop воркера (`lns_scheduler.cpp:695-871`)

```cpp
constexpr uint32_t kPullEvery = 16;       // sync с shared каждые 16 passes
constexpr uint32_t kTimeCheckInterval = 8;
uint32_t pass = 0;

while (pass < max_iter && !stop_flag.load(std::memory_order_relaxed)) {
    if (get_now() >= end_time) break;

    rebuild_assigned_dist();              // O(N) по local_desires
    if (assigned_dist.empty()) break;

    const uint32_t K = std::min<uint32_t>(k_worst, ...);

    // Top-K worst (nth_element + sort).
    if (K < assigned_dist.size()) {
        std::nth_element(... + K, ... desc_first);
        std::sort(begin, begin + K, desc_first);
    } else {
        std::sort(begin, end, desc_first);
    }

    // P95 update (per-worker per-pass).
    if (obj_kind == 2) {
        local_p95 = assigned_dist[idx_p95].first;
    }

    // *** SHUFFLE — ключевая разница с sequential ***
    std::shuffle(assigned_dist.begin(), assigned_dist.begin() + K, rng);

    // Process K pairs (как в sequential, но с local_*).
    for (uint32_t k = 0; k < K; k++) {
        // ... scan replacements (O(U)), scan swaps (O(N)) ...
        // apply best to local_desires/local_task_to_robot/local_score.
    }

    local_iters++;
    pass++;

    // Push.
    if (any_improvement) {
        std::lock_guard<std::mutex> lg(best.mu);
        if (local_score < best.cur_score) {
            best.desires       = local_desires;
            best.task_to_robot = local_task_to_robot;
            best.cur_score     = local_score;
            best.version++;
            local_version = best.version;
            local_pushes++;
        }
    }

    // Pull (раз в 16 passes).
    if (pass % kPullEvery == 0) {
        std::lock_guard<std::mutex> lg(best.mu);
        if (best.version > local_version && best.cur_score < local_score) {
            local_desires = best.desires;
            local_task_to_robot = best.task_to_robot;
            local_score = best.cur_score;
            local_version = best.version;
            // Перестроить local_unassigned по новому task_to_robot.
            local_unassigned.clear();
            for (uint32_t t : shared_free_tasks) {
                if (local_task_to_robot[t] == kNoRobot) local_unassigned.push_back(t);
            }
            local_pulls++;
        }
    }

    if (time_out) break;
    if (!any_improvement) {
        // Last-resort pull: попробовать pull, может shared лучше — продолжить с него.
        std::lock_guard<std::mutex> lg(best.mu);
        if (best.version > local_version && best.cur_score < local_score) {
            // ... pull (тот же код что выше) ...
        } else {
            break;
        }
    }
}
```

### Зачем shuffle top-K

Без shuffle все воркеры детерминистично идут одним путём (тот же входной state → тот же top-K сорт → тот же best swap для каждой pair). Speedup ≈ 1×, потому что push/pull race лишь определяет, кто запишется первым; остальные no-op.

С shuffle worker A может apply'нуть pair X первым (изменив local state), worker B — pair Y первым → дальше у них разные local states → они исследуют разные регионы пространства решений → реальный parallel diversity.

Дёшево: K=10 элементов — `~100ns` swap-permute через `std::shuffle`.

### Push/pull cost под mutex'ом

Каждый push/pull — это `memcpy` двух vector'ов:
- `desires` ≈ N · 4B = 1500 · 4 = **6 KB** (на rand-A).
- `task_to_robot` ≈ max_task_id · 4B ≈ 2250 · 4 = **9 KB**.

Итого ~15 KB memcpy под `std::lock_guard<std::mutex>`. На современной DDR ≈ 1.5 микросекунды на push. При threads=8 и pass-per-worker ~ 50, total push count ~50-100 → ~150 µs blocked, что ничтожно по сравнению с lns_ms.

### Exit conditions

В порядке проверки:
1. `pass >= max_iter` (cap).
2. `stop_flag.load()` (один воркер может set; пока в коде никто не set, но защита есть).
3. `get_now() >= end_time` — deadline.
4. `assigned_dist.empty()` — нечего оптимизировать.
5. `time_out` — установился внутри pair-loop.
6. `!any_improvement && !pull_helped` — local optimum + shared best не лучше.

### После join (`lns_scheduler.cpp:892-900`)

```cpp
{
    std::lock_guard<std::mutex> lg(best.mu);
    if (best.cur_score < cur_score) {
        desires       = best.desires;
        task_to_robot = best.task_to_robot;
        cur_score     = best.cur_score;
    }
}
```

Простое — забрать shared best обратно в this, если он лучше.

### Stats aggregation

```cpp
stats.lns_iters         = total_iters.load();
stats.lns_swaps_accepted = total_swaps_acc.load();
... etc
```

Все aggregated через `fetch_add(_, std::memory_order_relaxed)` — бесплатно.

### Phase 4 — destroy+repair только sequential

```cpp
// Phase 4 (destroy+repair) — только sequential на главном потоке.
if (destroy_max_iters > 0) {
    std::mt19937 rng(timestep * 0xDEADBEEFu + 0x55555u);
    for (uint32_t it = 0; it < destroy_max_iters; it++) {
        if (get_now() >= end_time) break;
        (void)destroy_repair_iteration(end_time, destroy_size, rng);
    }
}
```

Запускается уже после parallel join. Поскольку в defaults `destroy_max_iters=0` — этот блок неактивен.

---

## 7. Отличия LNS2 от LNS

`Lns2Scheduler` (`lns2_scheduler.hpp`, `lns2_scheduler.cpp`) — расширение, **отдельный класс**, не наследник.

### MULTI mode

Главное отличие: каждый робот может иметь **очередь задач** `queue[r]`, а не одну. LNS работает над raze-queue assignment.

Структуры (`lns2_scheduler.hpp:189-195`):
```cpp
std::vector<std::vector<uint32_t>> queue;     // queue[r] = ordered task ids
std::vector<uint32_t> tail_node;              // node после исполнения всей очереди
std::vector<uint32_t> task_position;          // task_position[t] = idx в queue
std::vector<std::vector<uint32_t>> edge_cost; // edge_cost[r][k] = e_{r,k}
std::vector<uint64_t> queue_total_dist;       // L_r = Σ_k edge_cost[r][k]
```

Edge cost для k-го task в очереди:
- `e_{r,0} = sw·HM(robots[r].node → target[t_0]) + metric[t_0]`
- `e_{r,k} = sw·HM(end_node[t_{k-1}] → target[t_k]) + metric[t_k]`

Базовые операции (`lns2_scheduler.cpp:280-340`):

- `multi_append(r, t)` — push_back. O(1) для всех objectives кроме P95 — через `multi_score_delta_for_append`.
- `multi_remove_at(r, i)` — `erase` + полный `multi_recompute_queue(r)` (потому что после позиции i все edge_cost сдвигаются — нужны новые HM-lookup'ы). O(K_r).
- `multi_insert_at(r, i, t)` — `insert` + `multi_recompute_queue(r)`. O(K_r).
- `multi_recompute_queue(r)` — пересчитывает `edge_cost[r]`, `queue_total_dist[r]`, `tail_node[r]`, `task_position[t]`. O(K_r).

Get_schedule в MULTI mode (`lns2_scheduler.cpp:1505+`) возвращает head queue: `desires[r] = queue[r][0]`.

### Lns2Objective enum (расширенный)

`lns2_scheduler.hpp:66-78`:
```cpp
enum class Lns2Objective : uint8_t {
    SUM,                    // Σ e_{r,k}
    SUM_SQ,                 // Σ e²
    P95_SUM,                // sum (e - p95)+ for top-5%
    SUM_COMPLETION_TIMES,   // Σ_r Σ_k (K_r - k) · e_{r,k} = Σ_t completion_time(t)
                            // Throughput-friendly: ранние edges весят сильнее.
    MAKESPAN,               // max_r Σ_k e_{r,k}  (балансирует длины очередей)
    SOFT_MAKESPAN,          // Σ_r L_r²  (гладкая аппрокс. max)
};
```

Default в kDefaults: `SOFT_MAKESPAN` (l2o=5).

### Delta-tracking O(1) в SINGLE mode

`lns2_scheduler.cpp:158-202`. Free function `single_score_contribution(obj, d)` возвращает «вклад одной (r, t) пары» в objective. Поскольку для SUM/SUM_SQ/SCT (в SINGLE K=1) этот вклад per-pair независим, инкрементальный update в `single_add/remove` — O(1).

Для P95/MAKESPAN/SOFT_MAKESPAN такой decomposition нет → `cur_score = compute_objective()` пересчитывается lazily в начале `lns_loop_single` (`lns2_scheduler.cpp:1009-1013`).

Это **похоже на LNS**, где `cur_score` тоже равен текущему objective value (см. раздел 2): LNS поддерживает его инкрементально через `pair_contribution`, а для P95_SUM добивает per-pass через `recompute_cur_score()` при смене `p95_threshold`. LNS2 идёт тем же путём, но для MAKESPAN/SOFT_MAKESPAN/P95, где per-pair decomposition нет, полагается на lazy `compute_objective()` вместо incremental delta.

### Persistent state в MULTI

Ещё одна static map: `persistent_position[task_id] = position` (lns2_scheduler.hpp:209). На warm-start воссоздаёт очереди в правильном порядке.

### LNS2 НЕ параллелится

`grep -n "parallel\|launch_threads\|std::thread" lns2_scheduler.cpp` — один result в `rebuild_dp` (там тот же `launch_threads`, как в LnsScheduler.rebuild_dp), нет `lns_loop_parallel`. То есть LNS2 в `solve()` всегда вызывает `lns_loop_single` или `lns_loop_multi` sequential. Если хочется parallel — придётся портировать паттерн `SharedBest + worker` из LnsScheduler.

---

## 8. Реальные тайминги

Источник: `logs/run_rand-A_00_MSEPIBTX_d3_LNS_ENABLE_DEFAULT.log`. Сценарий: rand-A (random_64.map), N=1500 робот, M=2250 задач, budget=115ms на тик. Planner = MSEPIBTX(3) (depth=3).

Внутри одного тика scheduler вызывается несколько раз (для разных ситуаций, в зависимости от bridge architecture). Поэтому в логе 3334 строки `[sched]` для tick=0.

### Initial fill всех 1500 (первый вызов tick=0, R=1500/1500, T=2250/2250)

```
upd=4.42ms  rdp=110.7ms  slv=0.28ms  tot=115.4ms
ws_ms=0.003  if_ms=0.04  lns_ms=0.002
lns_iters=0  warmstart_kept=0
```

Доминирующая часть — `rdp = 110.7ms` (rebuild_dp всех 1500 строк параллельно). Это **96%** времени. На каждой строке нужно построить и отсортировать массив из 2250 (dist, task) пар → 1500 sorts × O(M log M) операций = ~1500 · 25K · log2(2250) ≈ 1.3M базовых ops, параллелизованных через `launch_threads(threads, ...)`.

Note: задание упоминает другие тайминги (rebuild_dp = 26.9ms, lns_loop = 11.9ms, 27 passes). Это, видимо, для другой конфигурации (другой sf, другой depth, другой sample). В текущем логе с defaults (sf=10, lo=2, HUNGARIAN initial) поведение другое: HUNGARIAN initial уже даёт near-optimal solution → LNS не запускается / делает 1 iter / ничего не находит. Реальные числа из лога:

- `update_ms = 4.42` (заполнение task_metric, task_target, free_robots/free_tasks).
- `rebuild_dp_ms = 110.7` ← bottleneck.
- `solve_ms = 0.28` (warm_start + Hungarian initial + LNS).
- `lns_ms = 0.002` — LNS вообще ничего не делает на этом вызове.
- Итого `tot = 115.4ms` — упёрлись в budget на rebuild_dp.

### Subsequent calls (R=0..2 free_robots)

После первичной заливки большинство роботов уже занято. На каждом следующем вызове scheduler (всё ещё tick=0 в логе) free_robots = 0..2. Тогда:

```
upd=0.30ms  rdp=0..0.5ms  slv=0.014..0.16ms  tot=0.31..0.91ms
```

Микроскопически. Persistent_assignment даёт почти весь warm-start, а оставшиеся 0..2 robots мгновенно matched через LNS (1 iter, rp_acc/att=0/750).

### Intermediate (R=1, R=2)

```
R=1: lns_iters=1, sw_acc/att=0/0, rp_acc/att=0/750, lns_ms=0.015
R=2: lns_iters=1, sw_acc/att=0/2, rp_acc/att=0/1500, lns_ms=0.029
```

Видим, что lns_iters=1 → один pass, потом break (no improvement). Реальная работа LNS — пара десятков микросекунд.

### Откуда тайминги в задании (rebuild_dp=26.9ms, lns_loop=11.9ms 27 passes)

Это другой config / scenario. Вероятно — sf=70 (старый default), objective_kind=0 (SUM), 4 threads, или другой map с меньшим M. На текущих defaults (sf=10, lo=2, HUNGARIAN initial) profile сильно другой: rebuild_dp доминирует, lns_loop почти не работает.

### Вывод по hot path

Если текущий config доминирует в практике:
- **rebuild_dp = 96% времени** на initial-fill ticks (R=1500).
- На subsequent ticks (R<<N) total = микросекунды.
- `lns_loop` практически не успевает разогнаться (1 pass → break). Если хочется чтобы LNS реально что-то улучшал — надо либо больше budget, либо отключить HUNGARIAN initial.

---

## 9. Инварианты, валидация, failure modes

### `validate()` — `lns_scheduler.cpp:81-93`

Под `#ifdef ENABLE_ASSERT`. Проверяет:

```cpp
// 909: t < seen.size()
// 910: !seen[t]                       — task assigned to two robots
// 911: task_to_robot[t] == r          — desires/task_to_robot consistent
```

Вызывается в `update()` (после reset), `solve()` (после initial_fill, после lns_loop), и в `add()`/`remove()`:
- 904, 905: `r < desires.size()`
- 906: `t < task_to_robot.size()`
- 907: `desires[r] == kNoTask` (нельзя add'ать робот, у которого уже есть задача)
- 908: `task_to_robot[t] == kNoRobot` (нельзя add'ать задачу, у которой уже есть робот)

В release-build (без `ENABLE_ASSERT`) `validate()` — no-op, остальные ASSERT'ы — также no-op. Все эти проверки — defense-in-depth для отладки, не runtime cost.

### Главные инварианты состояния

1. `desires[r] != kNoTask ⟹ task_to_robot[desires[r]] == r`.
2. `task_to_robot[t] != kNoRobot ⟹ desires[task_to_robot[t]] == t`.
3. `cur_score = Σ_{r ∈ free_robots} pair_contribution(d_r)`, где `d_r = get_dist(r, desires[r])` для assigned и `kUnreachablePenalty` для unassigned (objective: SUM/SUM_SQ/P95_SUM в зависимости от `objective_kind`).
4. После `solve()`: каждый task назначен максимум одному роботу (включая `task_pool.is_taken=true`).
5. `persistent_assignment` после `solve()`: содержит **только** free_robots (taken-задачи не в map'е).

### Под mutex'ом в parallel mode

В `lns_loop_parallel`:
- **Shared write**: только `best.{desires, task_to_robot, cur_score, version}` — под `best.mu`.
- **Shared read**: `free_robots, free_tasks, robots, task_pool, task_target, task_metric, get_hm()` — без mutex'а (immutable во время `solve()`).
- **Local-only**: `local_desires, local_task_to_robot, local_score, local_unassigned, local_p95, local_version, assigned_dist, rng`.

Race-free, потому что между `update()` (заполняет shared read state) и `solve()` нет concurrent mutation. После `solve()` — единственный главный поток (single-threaded) пересохраняет `persistent_assignment`.

### Failure modes

1. **Timeout до Hungarian initial** (`lns_scheduler.cpp:1229-1233`):
   ```cpp
   if (get_now() >= end_time) {
       initial_fill_greedy(end_time);
       return;
   }
   ```
   Fallback на greedy.

2. **Timeout в greedy heap** — оставит часть роботов без задач. Срабатывает final fallback в `solve()` (Phase 4), он добивает первой попавшейся.

3. **Timeout в LNS** — pass прерывается mid-loop, last apply сохраняется (cur_score consistent), но половина worst-pairs не обработана. Не страшно — на следующий тик persistent даст warm-start.

4. **persistent_assignment устарел** (например, scheduler instance был жив, но симуляция перезапустилась в том же процессе) — детектится через `timestep < persistent_last_timestep` или явный `reset_persistent_state()`.

5. **task_metric overflow**: накапливается в `uint64_t`, конвертируется в `uint32_t` через `min(d, UINT32_MAX)` (`lns_scheduler.cpp:242-243`). На реалистичных map'ах overflow не триггерится, но для очень длинных waypoint-цепочек — возможен truncation.

---

## 10. Возможные направления для улучшения

Это заметки для дальнейшей работы; в текущем коде ничего из этого не реализовано.

### 10.1. rebuild_dp — самое жирное место

`rdp_ms = 110.7ms` на initial fill (rand-A). Это N · O(M log M) sort'ов. Из идей:

- **Lazy update**: на subsequent ticks `dp[r]` для free_robots редко меняется (если `task_target[t]` стабильна для всех t из free_tasks). Вместо полного rebuild — incremental update (добавить новые tasks, удалить taken).
- **Cache invalidation**: если `robots[r].node` не двигался И free_tasks не изменился — `dp[r]` валиден.
- **Approximate sort**: вместо полной сортировки — top-K через `std::nth_element` + partial sort (heap уже использует только head). Если K << M → savings есть.

### 10.2. lns_loop — slowdown

На текущих defaults LNS делает 0-1 passes и быстро упирается в local optimum (Hungarian initial уже near-optimal). Если хочется глубже:

- Отключить HUNGARIAN initial (lower bound: greedy initial → LNS reaches deeper).
- Увеличить `swap_fraction` (но рискнём snapshot-overhead-doubling).
- Включить `destroy_max_iters > 0` — но **эмпирически регрессировал** на 8-сценарном sweep. Понять почему: возможно, K=30 слишком много (destroy слишком сильно ломает структуру), или Hungarian среди K тасков мало добавляет (`candidate_tasks = snap_tasks` — только swap внутри K, не подключаются unassigned).

### 10.3. Threads sweep

В коде поддержка от 2 threads. Из задания: 1=baseline, 4=+5.6%, 8/16 untested.

Узкое место при больших N threads — push contention на единственном `best.mu`. Идеи:
- Atomic CAS: `best.cur_score` как `std::atomic<double>`, `version + ptr` как `std::atomic<uint64_t>` (упаковка). Нет необходимости в memcpy под lock'ом — просто swap pointers (RCU-style, держим pool of (desires, task_to_robot) buffers).
- Lock-free per-thread bests + master периодически собирает; но это сложно (когда merge'ить?).

### 10.4. Pull frequency

`kPullEvery = 16` — magic number. Если threads много — pull раз в 16 passes может быть **слишком редко** (соседи давно nашли better, а ты варишься в своём local minimum). Идеи:
- Adaptive: уменьшать `kPullEvery` если `local_pulls / local_iters` низкое (никто не догнал).
- Backoff: если `try_lock` fail — increment `kPullEvery * 2` (избегаем contention).

### 10.5. `std::find` в replacement apply (O(U))

`lns_scheduler.cpp:481-486`:
```cpp
auto it = std::find(unassigned_tasks.begin(), unassigned_tasks.end(), best_t);
```

O(U) на каждом accepted replacement. Для U=750 и K=10 worst per pass — до 7.5K extra ops per pass. Можно держать `task_position_in_unassigned` map (или обновлять unassigned как `vector<bool>` flag + dense list lazy-rebuild).

### 10.6. P95 threshold — fixed per-pass

Сейчас p95 фиксирован на pass. После apply move'а реальный 95-й перцентиль может уже измениться, но в пределах того же pass'а используется stale значение. Это «допустимая вольность» — иначе delta-calc был бы O(N). Альтернатива: периодически пересчитывать (раз в M apply'ев) — trade-off accuracy vs cost.

### 10.7. SUM_SQ overflow

`d² * d²` в обоих delta-функциях идёт в `int64_t`. Для `d` до 2^16 (≈ диаметр map'а) `d² ≈ 4·10^9` — близко к INT32_MAX. Sum двух таких в `int64_t` — безопасно. Но если `d` дотянется до 2^21 — `d² = 2^42`, sum двух уже `2^43`, до `2^63` далеко. Защита есть, но если `source_weight` бесконтрольно растёт — стоит тестировать.

### 10.8. Объединение SUM-running и SUM_SQ-running (сделано)

Раньше `cur_score` был всегда SUM, что дезориентировало логи при `objective_kind=1/2`. Теперь это унифицировано с LNS2 подходом: `cur_score` поддерживается через `pair_contribution` (раздел 2), поэтому `score_initial/final` показывают реальный objective. Осталось только проверить overflow-safety для P95-recompute на больших M (см. 10.7).

### 10.9. LNS2 parallel

LNS2 не параллелится. Если SOFT_MAKESPAN / MULTI mode станут production — стоит портировать паттерн `SharedBest + workers` из LnsScheduler. MULTI mode сложнее: state-copy теперь это `vector<vector<uint32_t>>` (queue) + edge_cost + tail_node — ~50KB на push под lock'ом против 15KB у LNS. Может потребоваться pointer-swap pattern.

---

## Краткая сводка для быстрой ориентации

| Что | Где | Сложность |
|-----|-----|----------|
| `update()` — refresh state | `lns_scheduler.cpp:164-271` | O(N + M + |task_metric_compute|) |
| `rebuild_dp(end_time)` — параллельный prefill | `lns_scheduler.cpp:108-161` | O(N · M log M / threads) |
| `solve(end_time)` — main entry | `lns_scheduler.cpp:1053-1121` | sum of phases |
| Phase 1 `warm_start` | `lns_scheduler.cpp:276-310` | O(P) |
| Phase 2 `initial_fill_greedy` | `lns_scheduler.cpp:314-355` | O((R + accepted) log R) |
| Phase 2 `initial_fill_hungarian` | `lns_scheduler.cpp:1200-1246` | O(n³) |
| Phase 3 `lns_loop` | `lns_scheduler.cpp:368-529` | O(passes · K · (N + U)) |
| Phase 3 `lns_loop_parallel` | `lns_scheduler.cpp:550-920` | то же / threads |
| `destroy_repair_iteration` (off by default) | `lns_scheduler.cpp:926-1051` | O(K³ + K·N) per iter |
| `get_dist(r, t)` — hot path | `lns_scheduler.cpp:50-57` | O(1) |
| `obj_delta_repl/swap` | `lns_scheduler.cpp:1251-1287` | O(1) |
| `add/remove` | `lns_scheduler.cpp:60-78` | O(1) |
| `validate()` (debug only) | `lns_scheduler.cpp:81-93` | O(N) |

Defaults на eval: `sw=1, max_iters=100000, sf=10, lo=2, initial_solver=1, hung_threshold=300, destroy_max_iters=0`.

Real timing on rand-A initial fill (R=1500): rdp=110.7ms (96%), upd=4.4ms, slv=0.3ms, lns=0.002ms — упирается в rebuild_dp. Subsequent ticks (R=0..2 благодаря warm-start) — sub-ms total.
