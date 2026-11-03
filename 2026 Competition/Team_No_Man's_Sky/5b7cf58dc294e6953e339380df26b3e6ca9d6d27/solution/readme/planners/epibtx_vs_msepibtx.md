# EPIBTX vs MSEPIBTX — code-level diff

> Сессия 2026-05-14. Сравнение по исходникам
> `solution/src/planner/epibtx/epibtx.{hpp,cpp}` (158/787 LOC) и
> `solution/src/planner/msepibtx/msepibtx.{hpp,cpp}` (368/1148 LOC).

---

## TL;DR

| | EPIBTX | MSEPIBTX |
|---|---|---|
| Concept | один проход на 3-шаговое окно | скользящее окно длины `min_plan_steps` (~20) |
| Reservation table index | `[pos][depth ∈ [0, 3))` — local depth внутри op | `[pos][step ∈ [0, min_plan_steps))` — global tick |
| Solve loop | 1 pass по `order` | `min_plan_steps` passes (build+tail per step) |
| Per-agent desires | `desires[r]` — один op | `desired_op[r][step]` — N ops, по одному на каждый шаг окна |
| Task waypoints | нет (один `target` на solve) | `concept_target[r][step]` — переключение между waypoint'ами по достижению |
| primitive_lock | на op[0] для каждого агента | только на step=0; step≥1 — все агенты «синхронизированы» |
| Tail/shift | нет | `get_operation_next`: `ABC → BCW` (последнее = WAIT), shift при step→step+1 |
| LNS hook | нет (в наследнике) | `virtual on_step_after_build(step)` per-step |
| External driver | нет | `prepare_step / run_build_phase / run_tail_phase / clone_state_from` для parallel LNS |
| skipped_init_ | yes (in-progress F double-reservation skip) | нет — требует clean state |
| Forced rotate | `forced_first_action_override_[r]` | пишется напрямую в `agent_horizon[r][0]` |
| Memory `used_pos` | `map × epibt_depth × 4B` ≈ 12 KiB | `map × min_plan_steps × 4B` ≈ 80 KiB |
| Use case | step planner + small-window MAPF | bridge default path, длинный comm_time |

---

## 1. Reservation table — главное различие

### EPIBTX
```cpp
// epibtx.hpp
std::vector<std::vector<uint32_t>> used_pos;   // used_pos[pos][depth]
std::vector<std::vector<uint32_t>> used_edge;  // used_edge[edge][depth]
//                              ↑
//             depth ∈ [0, epibt_depth) — внутри одной op
```

`add_path` (`epibtx.cpp:196`):
```cpp
for (uint32_t depth = 0; depth < get_config().planner.epibt.depth; depth++) {
    used_pos[poses_path[depth]][depth] = r;  // local depth
    ...
}
```

Все агенты «перекрываются» в одном и том же диапазоне глубин `[0, 3)`.
Это окно — **относительно текущего тика**, абсолютного времени нет.

### MSEPIBTX
```cpp
// msepibtx.hpp
std::vector<std::vector<uint32_t>> used_pos;   // used_pos[pos][step]
std::vector<std::vector<uint32_t>> used_edge;  // used_edge[edge][step]
//                              ↑
//             step ∈ [0, min_plan_steps) — глобальный тик окна
```

`add_path(r, step)` (`msepibtx.cpp:387`):
```cpp
const uint32_t op_len = get_operations()[desired_op[r][step]].size();
const uint32_t effective_depth = std::min(op_len, min_plan_steps - step);
for (uint32_t d = 0; d < effective_depth; d++) {
    const uint32_t plan_step = step + d;     // ← глобальный шаг
    used_pos[poses_path[d]][plan_step] = r;
    ...
}
```

Операция, начатая на step=`s`, занимает шаги `[s, s+op_len)`. Если
`s + op_len > min_plan_steps` — обрезаем хвост (D6 «обрезание хвоста»).

---

## 2. Solve loop

### EPIBTX (epibtx.cpp:678)
```cpp
void EPIBTX::solve() {
    visited_counter++;
    for (const uint32_t r : order) {
        if (get_now() >= end_time) break;
        if (skipped_init_[r]) continue;
        if (visited[r] != visited_counter) build(r);
    }
    // deadlock force-rotate
}
```

Один проход. Каждый агент получает ONE op, занимает её во всю глубину
`epibt_depth=3` сразу.

### MSEPIBTX (msepibtx.cpp:1057)
```cpp
void MSEPIBTX::solve() {
    for (uint32_t step = 0; step < min_plan_steps; step++) {
        prepare_step(step);
        if (!run_build_phase(step)) break;
        on_step_after_build(step);            // LNS hook
        if (step + 1 >= min_plan_steps) break;
        run_tail_phase(step);                 // shift desires, concept_node++
    }
    // deadlock force-rotate, plan_stats
}
```

`min_plan_steps` (≈20) проходов. На каждом — build phase (тот же
visited_counter loop, как в EPIBTX), потом tail phase, которая
сдвигает `desired_op[r][step] → step+1` через `get_operation_next`
(ABC → BCW) и обновляет `concept_node[r][step+1]`.

---

## 3. Per-agent state

### EPIBTX
```cpp
std::vector<uint32_t> desires;       // desires[r] — одна op
std::vector<bool> skipped_init_;     // r не смог seed'нуться
std::vector<int8_t> forced_first_action_override_;  // -1 или ActionType
```

### MSEPIBTX
```cpp
std::vector<std::vector<uint32_t>> desired_op;       // [r][step] op
std::vector<int64_t> agent_active_step;              // текущий step окна, -1 если нет
std::vector<std::vector<uint32_t>> concept_node;     // [r][step] позиция на step
std::vector<std::vector<uint32_t>> concept_target;   // [r][step] waypoint
std::vector<std::vector<uint32_t>> concept_target_idx;  // [r][step] индекс waypoint
std::vector<std::vector<ActionType>> agent_horizon;  // [r][step] материализованный план
```

MSEPIBTX отслеживает:
- **где** агент будет на каждом step (concept_node) — нужно потому что
  add_path берёт `get_nodes_path(concept_node[r][step], op)`, а не
  `robots[r].node`;
- **какую** цель агент преследует на каждом step (concept_target) —
  если waypoint достигнут в середине окна, переключаемся на следующий;
- **что** агент делает на каждом step (agent_horizon) — материализованный
  план, который возвращается через `get_action_horizon()`.

---

## 4. Task waypoint transition

### EPIBTX
Один `target` на весь solve, фиксирован в `robots[r].target`. После
завершения операции (≤3 тика) bridge перепланирует — там и переключение.

### MSEPIBTX (msepibtx.cpp::run_tail_phase, line 891)
```cpp
const uint32_t cur_pos = get_graph().get_pos(new_concept).get_pos();
if (cur_pos == concept_target[r][step]) {
    new_target_idx++;   // достигли waypoint → следующий
}
```

Внутри одного solve()-вызова агент может пройти несколько waypoint'ов
последовательно — `robots[r].targets` это `std::vector<uint32_t>` всех
оставшихся waypoint'ов задачи. Это критично для длинных окон: иначе
после первого waypoint агент стоит на нём остаток окна.

---

## 5. primitive_lock

### EPIBTX (epibtx.cpp::init_seed_desires)
Всегда применяется. Если робот в mid-F (`move_phase == FORWARD`), его
desires фильтруются: разрешены только ops, начинающиеся с F. Если
зарезервировать F-path не получается (другой in-progress F-агент
блокирует) → `skipped_init_[r] = true`, в solve() этот агент пропускается.

### MSEPIBTX
```cpp
// init_seed_desires — то же что в EPIBTX, на step=0.
// run_tail_phase / build на step ≥ 1: primitive_lock НЕ применяется,
// потому что считаем что primitive завершится в конце step=0 и все
// агенты на step=1 уже «free» (move_phase = WAIT концептуально).
```

⚠ **Следствие**: MSEPIBTX **ассертит на double reservation**, если
ему передать robot с `primitive_progress > 0` в **clean** seed path —
он не знает что делать с in-progress F. См. fix в
`next_command_micro_planner::planner_needs_clean_state(pt)` для
STEP/TICK режимов (`solution/src/executor/executor_dispatch.cpp`).

---

## 6. LNS extension hooks

### EPIBTX
Нет hooks. Наследники (`EPIBTX_LNS`, `PEPIBTX_LNS`,
`EPIBTX_MICRO_LNS`) переопределяют сам `solve()`, гоняя destroy/repair
поверх итераций.

### MSEPIBTX
```cpp
// virtual hook между build и tail на каждом step:
virtual void on_step_after_build(uint32_t step);  // no-op в base

// External driver API:
void reset_run_stats();
void prepare_step(uint32_t step);
bool run_build_phase(uint32_t step);    // false = time-out
void run_tail_phase(uint32_t step);
void finalize_run_stats() const;

void clone_state_from(const MSEPIBTX& other);     // cross-thread sync
```

`PMSEPIBTX_LNS7` использует external driver API для per-step parallel
LNS (несколько worker'ов с одинаковым step, sync через
`clone_state_from`). `MSEPIBTX_LNS{,2,3}` переопределяют
`on_step_after_build` чтобы крутить destroy/repair ровно в той точке,
где резервации для `[step, step+op_len)` уже лежат и не сдвинуты
tail-phase.

---

## 7. Конструктор

### EPIBTX
```cpp
EPIBTX(Robots&, TimePoint end_time, const std::vector<uint32_t>& seed);

// Shared-init вариант (для PEPIBTX_LNS):
EPIBTX(Robots&, TimePoint end_time, const std::vector<uint32_t>& seed,
       const std::vector<std::vector<int64_t>>& shared_smart_dist_dp,
       const std::vector<std::vector<uint32_t>>& shared_robot_desires);
```

### MSEPIBTX
```cpp
MSEPIBTX(Robots&, TimePoint end_time, const std::vector<uint32_t>& seed,
         uint32_t min_plan_steps);

// no_seed_init вариант для наследников MSEPIBTX_LNS:
MSEPIBTX(..., uint32_t min_plan_steps, no_seed_init_t);  // tag-dispatch
```

`min_plan_steps` — единственный новый аргумент; bridge передаёт
`ceil(comm_time / (action_time * max_counter)) + 1`. В STEP/TICK
режимах мы передаём то же значение через
`next_command_micro_planner::run_micro_solver`
(`solution/src/executor/executor_dispatch.cpp`).

---

## 8. Что общее (НЕ меняется)

- **6-edge модель FORWARD-резерваций** (`get_forward_edges6`):
  `(A→B), (B→A), (A_left→A), (A_right→A), (B→B_left), (B→B_right)`.
  Та же в обоих solverах.
- **OperationsMap** (read-only): paths нод/позиций по `(start_node, op_id)`.
- **smart_dist_dp** (computed в ctor): `[r][op] → distance to target`.
- **robot_desires** (filtered + sorted): allowed ops per robot, отсортированы
  по smart_dist (ближайший — первым).
- **inheritance в build_impl**: recursion + revisit + priority cutoff.
- **deadlock_force_rotate** post-step: один и тот же helper.

---

## 9. Когда какой использовать

| Use case | Solver | Rationale |
|---|---|---|
| Bridge default path, comm_time ≥ 30 тиков | MSEPIBTX | Длинное окно = больше точек координации, tail без потери throughput |
| STEP режим (executor каждые action_cost) | **EPIBTX** | Простое горизонт-3 окно, mid-F-aware, дешевле |
| TICK режим (executor каждый тик) | **EPIBTX** | Per-tick reaction, не нужен tail |
| Parallel LNS portfolio | `PMSEPIBTX_LNS` | External driver API + clone_state_from |
| In-place LNS на step=0 | `EPIBTX_LNS` | Простой destroy/repair поверх одного solve |

См. бенчмарк в [`planner_modes.md`](planner_modes.md) §3.

---

## 10. Файлы

- `solution/src/planner/epibtx/epibtx.{hpp,cpp}` — EPIBTX.
- `solution/src/planner/msepibtx/msepibtx.{hpp,cpp}` — MSEPIBTX.
- `solution/src/planner/epibt/operations.{hpp,cpp}` — `get_operation_next`,
  `get_operations`, общая модель op id.
- `solution/src/environment/graph.hpp` — `get_forward_edges6`.
- `solution/src/planner/epibt/operations_map.hpp` — `get_nodes_path`,
  `get_poses_path`.
- `solution/src/executor/executor_dispatch.cpp::run_micro_solver` —
  диспатч для STEP/TICK режимов.
