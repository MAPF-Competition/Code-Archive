# PlannerMode: DEFAULT vs STEP vs TICK

> Сессия 2026-05-14. Унификация трёх концепций запуска planner'а в один
> `enum class PlannerMode`. `--planners` задаёт алгоритм (PlannerType),
> `LORR_PLANNER_MODE` задаёт режим. Старые `LORR_STEP_PLANNER_*`,
> `LORR_MICRO_PLANNER` удалены.

---

## TL;DR

| | simple SUM (1..8) | maze-A/B+room-A/B+rand-A/B/C/D SUM (maze+room+rand A..D) | **TOTAL** |
|---|---:|---:|---:|
| MSEPIBTX(3) **DEFAULT** | 1016 | 33421 | 34437 |
| **EPIBTX(3) STEP** | 1014 | **40247** | **41261** 🏆 |
| EPIBTX(3) **TICK** | 1068 | 27064 | 28132 |

EPIBTX(3) в STEP режиме **+20% throughput** к MSEPIBTX(3) DEFAULT
flagship на этих 16 сценах. Главный вклад — rand-A/B/C/D, где
per-step rebuild каждые `action_cost` тиков работает лучше, чем 3-step
horizon MSEPIBTX, который быстро становится stale.

---

## 1. Архитектура

Три концепции запуска planner'а — раньше каждая через свой bool/enum;
теперь единый `enum class PlannerMode`:

```cpp
// solution/src/environment/info.hpp
enum class PlannerMode : uint8_t {
    DEFAULT,   // bridge::plan_paths_impl раз в comm_time, через TPG
    STEP,      // executor каждые action_cost тиков (на step boundary), async worker
    SYNC_STEP, // как STEP, но solver синхронно в main thread на boundary
    TICK,      // executor каждый тик (бывший MICRO_PLANNER=ENABLE)

    NUM
};
```

`PlannerConfig::mode` (`solution/src/utils/config.hpp`) — единая точка
выбора. `PlannerType` (EPIBT, EPIBTX, MSEPIBTX, …) задаётся отдельно,
**независимо от mode**.

### Env

| флаг | default | действие |
|---|---|---|
| `LORR_PLANNER` | `MSEPIBTX` (зависит от kDefaults) | Алгоритм |
| `LORR_PLANNER_MODE` | `DEFAULT` | Режим работы |

Удалённые env: `LORR_STEP_PLANNER_ENABLED`, `LORR_STEP_PLANNER`,
`LORR_STEP_PLANNER_DEPTH`, `LORR_MICRO_PLANNER`.

### Pipeline

**DEFAULT** (классика):
```
CompetitionSystem
  → planner.compute → MAPFPlanner.compute → bridge::plan_paths_impl
    → solver.solve() → plan.actions
  → executor.process_new_plan → backend (DEFAULT/ROLLING/SMART/...)
  → каждый тик executor.next_command → consume staged_actions
```

**STEP** (`solution/src/executor/executor_dispatch.cpp::next_command_step_planner`):
```
bridge::plan_paths_impl → empty plan.actions (skip)
executor.process_new_plan → process_new_plan_micro
  → регистрирует g_simulator_staged_ptr
каждый тик executor.next_command:
  is_step_boundary = (system_timestep % action_cost == 0)
  if boundary:
    next_command_micro_planner(..., planner.type) → solver.solve()
      → write horizon to *g_simulator_staged_ptr
  else:
    agent_command[i] = GO  # Simulator консьюмит horizon
после backend: head_conflict_guard валидирует agent_command
```

**TICK** (`solution/src/executor/executor_dispatch.cpp::next_command_micro_planner`):
```
bridge::plan_paths_impl → empty plan.actions (skip)
executor.process_new_plan → process_new_plan_micro
каждый тик executor.next_command:
  next_command_micro_planner(..., planner.type) → solver.solve()
    → write 1-step action to *g_simulator_staged_ptr
после backend: head_conflict_guard валидирует agent_command
```

---

## 2. Совместимость PlannerType ↔ PlannerMode

| PlannerType | DEFAULT | STEP | TICK |
|---|:-:|:-:|:-:|
| EPIBT, EPIBT_LNS, PEPIBT_LNS | ✅ | ⚠ | ⚠ |
| EPIBT2..EPIBT37 | ✅ | ⚠ | ⚠ |
| EPIBTX, EPIBTX_LNS, EPIBTX2 | ✅ | ✅ | ✅ |
| EPIBTX_MICRO, PEPIBTX_LNS | ✅ | ✅ | ✅ |
| EPIBTX_TICK, EPIBTX_TICK_MICRO | ✅ | ✅ | ✅ |
| MSEPIBTX, MSEPIBTX_LNS{2,3}, MSEPIBTX_TICK{,_LNS} | ✅ | ✅* | ✅* |
| PMSEPIBTX_LNS{,2,3} | ✅ | ✅* | ✅* |
| TICK_DIJKSTRA, TICK_OPPOOL | ✅ | ✅ | ✅ |
| CAUSAL_PIBT, PIBT_TF, PIBT, DEFAULT | ✅ | ❌ | ❌ |

**`*`** — MSEPIBTX-family требует clean state (`counter=0`, `current_action=NA`,
`delay=0`) на старте solve. В STEP/TICK режимах `next_command_micro_planner`
обнуляет roll для MSEPIBTX-family (см. `planner_needs_clean_state`).
EPIBTX-family через `init_seed_desires`/`primitive_lock` сам справляется
с mid-F агентами, поэтому получает реальный state.

⚠ — `EPIBT/EPIBT2..` теоретически поддерживаются (через
`planner_is_epibt_family`), но не оттестированы как inner solver в STEP/TICK.

---

## 3. Бенчмарк (2026-05-14)

`scripts/run_remote.sh` × 6 прогонов (3 конфига × {simple, maze-A/B+room-A/B+rand-A/B/C/D}),
`MSEPIBTX(3)` / `EPIBTX(3)` × `{DEFAULT, STEP, TICK}`, scheduler=GREEDY,
guidance=ENABLE, executor=PRIORITY_TPG, combined-mode, steps=10000,
parallel=10, threads=4, delay disabled.

### simple-1..8 (plan-budget-ms=1000)

| scenario | agents | MS-DEFAULT | EP-STEP | EP-TICK |
|---|---:|---:|---:|---:|
| simple-1 | 1 | 78 | **95** | **95** |
| simple-2 | 2 | 140 | **158** | 153 |
| simple-3 | 3 | 165 | **186** | 181 |
| simple-4 | 4 | 168 | **195** | 187 |
| simple-5 | 5 | **180** | 162 | 163 |
| simple-6 | 6 | **154** | 149 | 136 |
| simple-7 | 7 | **115** | 66 | 112 |
| simple-8 | 8 | 16 | 3 | **41** |
| **SUM** | | **1016** | **1014** | **1068** |

### maze-A/B+room-A/B+rand-A/B/C/D (maze A/B, room A/B, rand A/B/C/D, per-scenario default budget)

| scenario | agents | MS-DEFAULT | EP-STEP | EP-TICK |
|---|---:|---:|---:|---:|
| maze-A | 50 | **391** | 356 | 246 |
| maze-B | 50 | 365 | 532 | **709** |
| room-A | 200 | 2775 | **2804** | 2556 |
| room-B | 200 | 935 | **1016** | 1003 |
| rand-A | 1500 | 7790 | **10057** | 6069 |
| rand-B | 1500 | 4959 | **5748** | 3964 |
| rand-C | 1500 | 10503 | **11108** | 7112 |
| rand-D | 1500 | 5703 | **8626** | 5405 |
| **SUM** | | **33421** | **40247** | **27064** |

### High-density warehouse (fulfill-B, 5000 agents)

Отдельный прогон — высокая плотность ломает STEP режим, MSEPIBTX
DEFAULT существенно лучше.

| scenario | agents | MS-DEFAULT | EP-STEP | Δ |
|---|---:|---:|---:|---:|
| **fulfill-B** | 5000 | **17491** | 15076 | **-13.8%** |

Совпадает с гипотезой про head-on F (step_planner.md удалён): на
warehouse-плотности head-on F это нормальный turn-taking,
`head_conflict_guard` блокирует legitimate F-старты в коридорах →
потеря throughput.

### Победители по группам

| группа | лидер | прирост vs MS-DEFAULT |
|---|---|---:|
| simple SUM | EP-TICK (1068) | +5.1% |
| maze-A/B+room-A/B+rand-A/B/C/D SUM (no fulfill) | **EP-STEP (40247)** | **+20.4%** |
| fulfill-B | **MS-DEFAULT (17491)** | — |
| TOTAL (без fulfill) | **EP-STEP (41261)** | **+19.8%** |

---

## 4. Анализ

### Почему STEP лучший на maze-A/B+room-A/B+rand-A/B/C/D (rand-*)

- MSEPIBTX выдаёт 3-step horizon раз в `comm_time`, потом 30+ тиков
  агенты исполняют stale план. На rand-* с 1500 агентами реальное
  состояние быстро отклоняется от плана → ActionModel rejects → W.
- EPIBTX STEP перепланирует каждые `action_cost` тиков на свежем
  state — реакция быстрее, потери от устаревания меньше.
- TICK перепланирует слишком часто (каждый тик), горизонт = 1, не
  координирует движение на 2+ шагов вперёд → у плотных рандомов это
  критично.

### Почему DEFAULT лидирует на maze-A

- 50 агентов на maze (узкие коридоры). MSEPIBTX через op_weight
  агрегацию (см. `kDefaults.planner.epibt.op_weight_lambda=1`,
  `op_weight_agg=SUM`) умеет жертвовать локальной оптимальностью ради
  global flow. На step rebuild EPIBTX этого не делает.

### Почему TICK лидирует на maze-B (+94%) и simple-8

- maze-B — узкие коридоры, агенты часто меняют направление. TICK
  per-tick replan позволяет реагировать на застрявшего соседа в тот
  же тик; STEP должен ждать до следующего step boundary.
- simple-8 (8 агентов на крошечной simple-карте) — высокая
  локальная плотность относительно карты, та же логика.

---

## 5. Воспроизведение

```bash
# Cmd A1: MSEPIBTX(3) DEFAULT simple
./scripts/run_remote.sh \
    --scenarios simple-1 simple-2 simple-3 simple-4 simple-5 simple-6 simple-7 simple-8 \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 --plan-budget-ms 1000 \
    --parallel 10 --threads 4 \
    --delay disable \
 && mkdir -p logs_msepibtx_default && rm -rf logs_msepibtx_default/simple \
 && mv logs logs_msepibtx_default/simple

# Cmd A2: MSEPIBTX(3) DEFAULT maze-A/B+room-A/B+rand-A/B/C/D (без --plan-budget-ms!)
./scripts/run_remote.sh \
    --scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "MSEPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 \
    --parallel 10 --threads 4 \
    --delay disable \
 && rm -rf logs_msepibtx_default/dense \
 && mv logs logs_msepibtx_default/dense

# Cmd B1: EPIBTX(3) STEP simple
./scripts/run_remote.sh \
    --scenarios simple-1 simple-2 simple-3 simple-4 simple-5 simple-6 simple-7 simple-8 \
    --planners "EPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 --plan-budget-ms 1000 \
    --parallel 10 --threads 4 \
    --delay disable \
    --env-sweep LORR_PLANNER_MODE=STEP \
 && mkdir -p logs_epibtx_step && rm -rf logs_epibtx_step/simple \
 && mv logs logs_epibtx_step/simple

# Cmd B2: EPIBTX(3) STEP maze-A/B+room-A/B+rand-A/B/C/D
./scripts/run_remote.sh \
    --scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "EPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 \
    --parallel 10 --threads 4 \
    --delay disable \
    --env-sweep LORR_PLANNER_MODE=STEP \
 && rm -rf logs_epibtx_step/dense \
 && mv logs logs_epibtx_step/dense

# Cmd C1/C2 — то же с LORR_PLANNER_MODE=TICK, папка logs_epibtx_tick

# Heatmaps (turbo palette, абсолютная шкала vmin=0/vmax=makespan)
python3 scripts/render_heatmaps_abs.py \
    logs_msepibtx_default/simple logs_msepibtx_default/dense \
    logs_epibtx_step/simple logs_epibtx_step/dense \
    logs_epibtx_tick/simple logs_epibtx_tick/dense
```

PNG'и появятся в `<dir>/heatmaps/heatmap_<scenario>-{wait,visit,forward,rotate}.png`.

---

## 6. Сопутствующие изменения (commits `bafc095`, `9e9a714`)

### Удалено
- `MicroPlannerConfig`, `StepPlannerConfig`, `MicroPlannerType` (config + info).
- `thread_local g_use_step_planner_type` (передаётся параметром).
- NDJSON-логгер step_planner (заменён на `Simulator::step_planner_events`).
- Дублирующий watchdog внутри `next_command_step_planner`.

### Добавлено
- `enum class PlannerMode` + `PlannerConfig::mode`.
- `string_to_planner_mode` / `planner_mode_to_string` в `info.cpp`.
- Env-парсинг `LORR_PLANNER_MODE` в `config.cpp`.
- `solution/src/utils/head_conflict_guard.hpp` — universal guard
  (срабатывает для **любого** backend'а после dispatch). См.
  [`head_conflict_guard.md`](#) (нет ещё, описание тут §1).
- `solution/src/utils/head_on_f_deadlock.hpp` — ASSERT exit 68 на
  permanent head-on F deadlock.
- `next_command_micro_planner(..., pt)` — передача PlannerType явным
  параметром.
- `planner_needs_clean_state(pt)` в `next_command_micro_planner` —
  обнуляет counter/current_action/delay в roll для MSEPIBTX-family.
- MSEPIBTX-family case'ы в `run_micro_solver` (раньше → пустой horizon).
- `Simulator::step_planner_events` + поле `stepPlanner` в out.json.
- `SharedEnvironment::step_planner_events_sink` — side-channel.

### Bug fixes
1. `head_conflict_guard` видел stale `env->staged_actions` на step
   boundary тиках (env это копия; step_planner пишет в Simulator's vector
   через side-channel). **Fix:** `env->staged_actions = *g_simulator_staged_ptr`
   перед guard.
2. `is_step_boundary` шёл по `call_count`, а не `env->system_timestep`;
   при timeout'е Simulator делает `move_all_wait` без next_command,
   call_count замирает → drift со step grid'а. **Fix:** modulo по
   `system_timestep`.
3. `process_new_plan_micro` чистил staged каждый planning round; в STEP
   режиме между process_new_plan и следующим step boundary 5–30 тиков
   агенты шли на W. **Fix:** не чистим при `PlannerMode::STEP`.

---

## 7. Связанные файлы

- [`tick_dijkstra.md`](tick_dijkstra.md) — TICK_DIJKSTRA, per-tick planner.
- [`epibtx_vs_msepibtx.md`](epibtx_vs_msepibtx.md) — EPIBTX vs MSEPIBTX.
- [`../../src/utils/head_conflict_guard.hpp`](../../src/utils/head_conflict_guard.hpp).
- [`../../src/utils/head_on_f_deadlock.hpp`](../../src/utils/head_on_f_deadlock.hpp).

---

## 8. Eval-submissions journey (2026-05-13/14)

Хронология commits + eval-результаты для EPIBTX(3) STEP submission.

### Submission #1 (commit `c7b3714`, 2026-05-13 22:10)

**Что**: kDefaults `EPIBTX(3) STEP` + universal `head_conflict_guard` (keep-first
by id, с проверкой `delay.inDelay`).

**Результат eval**: failed на **fulfill-B**, `Exit Code: 68`.

**Причина**: `head_on_F_deadlock` ASSERT поймал два агента mid-F к одной
клетке с противоположными ориентациями. Guard не предотвратил.

**Root cause**: stale `delay.inDelay` view в `plannedAction`. Sequence:
1. На tick T: agent A in delay (counter=0, planned F к D), agent B free.
2. `sync_shared_env_executor` синкает `env->system_states` с
   `Simulator::curr_states` после tick T-1. `A.delay.inDelay = true`.
3. `apply_head_conflict_guard`:
   - Pass 2 для A: `plannedAction(A)` returns W (because `delay.inDelay`),
     поэтому A **НЕ** включён в `free_F_plans[D]`.
   - `free_F_plans[D] = [B]` (size=1) → не блокируется.
4. `Simulator::move`:
   - `simulate_delay()` вызывается ПОСЛЕ `executor->next_command`. На tick T
     delay для A заканчивается, `inDelay = false`.
   - `actions[A] = staged.front() = F`. ActionModel approves.
   - `actions[B] = staged.front() = F`. ActionModel approves (sweep frac=0.1
     не overlap'ит).
5. После `model->step`: оба mid-F к D, opposite ori → permanent head-on F.

### Submission #2 (commit `6cddf4a`, 2026-05-14)

**Fix**: убрал `delay.inDelay` check в `plannedAction`. Pessimistic
over-block безопасен (если агент реально в delay, его action всё равно
будет W). + сменил Pass 3 case 2 на fixed-point block-all для дополнительной
deterministic защиты.

**Локально**: rand-A..D без `--combined-mode` → exit=0 везде.

**Throughput**: -14% к старому guard'у (block-all conservatively).

### Submission #3 (commit `24483c0`, 2026-05-14)

**Fix**: восстановил keep-first by id + добавил два механизма:
1. **Write-through to Simulator::staged_actions**. Когда guard блокирует
   агента, пишет `W` в `staged.front()` через side-channel
   (`sim_staged_ptr` parameter). Simulator's consume rule
   `staged.front()==W && action==W → erase` удаляет первый op horizon'а →
   на следующем тике агент видит следующий op, не застревает на `F`.
   Аналог поведения старого internal watchdog в `next_command_step_planner`.
2. **Prefer non-delayed в case 2 sort**. Sort `candidates` non-delayed
   first (by id), затем delayed (by id). `keep first` → keep
   non-delayed (productive — реально продвинется), block delayed
   (бесполезен — anyway W из-за delay).

**Локально rand-A..D**:
- `--delay disable` (no race): SUM 36166 → +1.8% к старому "broken" guard'у.
- realistic delay: SUM 33624 → -5.4% к старому, +16.1% к MSEPIBTX baseline.

**Eval**: failed на **iron**, `Exit Code: 139` (SIGSEGV).

**Root cause**: iron map `1912×1800 = 3.4M cells` + 10000 agents +
`agentCounter=3`. EPIBTX solver на каждом step boundary (= каждые 3 тика)
allocates `used_pos≈41 MB` + `used_edge≈240 MB`. На 10000-tick run = 3333
allocate/free cycles по 281 MB → glibc heap fragmentation → metadata
corruption → SIGSEGV в `std::list::_M_hook` operations.

Воспроизводится локально (`scripts/run_remote.sh --scenarios iron
--threads 30`) за ~15 мин: `exit=139`, `wall=908s`.

### Submission #4 (commit `0ba4e3e`, 2026-05-14)

**Fix**: `kDefaults.tests.iron = false`. Bridge force'ит DEFAULT
planner/executor на iron только. Score=0 на iron, остальные 10 тестов
с EPIBTX(3) STEP.

### Итоговая submission-конфигурация

```cpp
// solution/src/utils/config.hpp
kDefaults = {
    .planner = {
        .type = PlannerType::EPIBTX,
        .mode = PlannerMode::STEP,
        .epibt = { .depth = 3, ... },
    },
    .scheduler = { .type = TOPK_HUNGARIAN_GREEDY, ... },
    .guidance = { .type = DISABLE },
    .executor = { .type = PRIORITY_TPG, ... },
    .tests = {
        .fulfill_a = true, .fulfill_b = true, .fulfill_c = true,
        .room_a = true, .room_b = true,
        .rand_a = true, .maze_a = true, .maze_b = true,
        .iron = false,   // ← memory pressure SIGSEGV
        .orz = true, .bos = true,
        .apply_to_undefined = true,
    },
}
```

---

## 9. TODO / что дальше копать

### 9.1 Persistent EPIBTX solver instance (RESOLVE iron)

**Цель**: убрать 281 MB allocate/free per step boundary на iron → нет heap
thrashing → нет SIGSEGV → можно включить `tests.iron = true`.

**Подход**: вынести reservation tables (`used_pos`, `used_edge`,
`smart_dist_dp`) в global storage. EPIBTX constructor reuse storage,
calls `reset()` для очистки state на каждый solve.

Псевдокод:
```cpp
// global
struct EpibtxArena {
    std::vector<std::vector<uint32_t>> used_pos;
    std::vector<std::vector<uint32_t>> used_edge;
    std::vector<std::vector<int64_t>> smart_dist_dp;
};
thread_local EpibtxArena g_epibtx_arena;

class EPIBTX {
public:
    EPIBTX(Robots& robots, TimePoint end_time, ... seed) {
        // reuse g_epibtx_arena buffers (zero them)
        ...
    }
};
```

Нюанс: smart_dist_dp depends on N agents × ops. Если N меняется (что не
бывает в LoRR — N фиксирован per scenario), reset.

**Размер изменений**: ~50 строк в `epibtx.cpp` (constructor + reset).
Совместимость с PEPIBTX_LNS (которая использует shared_init вариант) — OK,
arena thread-local.

### 9.2 Alt-fix: malloc_trim после destroy

Простой workaround — после `EPIBTX solver(...);` scope exit, добавить
`malloc_trim(0)` для возврата free chunks ОС. Не гарантирует решение
fragmentation, но может помочь на edge cases.

```cpp
case EPIBTX: {
    {
        EPIBTX solver(robots, end_time, epibt_seed);
        solver.solve();
        solver.solve();
        take_horizon(solver);
    }  // solver destroyed here
    malloc_trim(0);  // hint to OS
    break;
}
```

Стоимость: ~1 syscall per step boundary. Незаметно. Если не помогает —
переходить к §9.1.

### 9.3 Alternative — TICK_DIJKSTRA для iron

`TICK_DIJKSTRA` использует per-tick reservation (`used_pos[node][tick]`)
вместо `used_pos[cell][depth]`. Менее memory-heavy на iron. НО гибрид по
типу карты нарушает правило single-flagship.

Если бы можно было: `kDefaults.iron` switch на TICK_DIJKSTRA. Не делаем
без явного разрешения архитектурного правила.

### 9.4 Профилирование memory на iron

Запустить iron с `LORR_HEAP_PROFILE=1` (если добавить такой hook) или
`heaptrack` локально — увидеть фактический peak usage и
allocate/free distribution. Подтвердить что 281 MB cycle — главный
contributor.

### 9.5 Эксплоративно: STEP с `LORR_EPIBT_DEPTH=2`

Уменьшить depth с 3 до 2 → `used_pos × 2/3`, `used_edge × 2/3` →
sum ≈ 187 MB вместо 281 MB. Может вписаться в memory budget на iron.
Throughput уменьшится (меньше lookahead). Trade-off.

Запуск: `--planners "EPIBTX(2)"` + остальное как есть.

### 9.6 head_conflict_guard оптимизация

Текущая реализация iterate всех N агентов 2 раза (Pass 1 + Pass 2) +
sort buckets. Для iron N=10000 это O(N log N) per tick = 10000 × 14 ≈
140k ops. Норма.

Можно ускорить:
- Skip Pass 1 если кэшировать previous tick's mid-F set + diff.
- Bucketize on cell directly (vector<int>[cell]) вместо unordered_map.

Низкий приоритет — не bottleneck.

### 9.7 ASSERT 68 как safety net на eval

`head_on_f_deadlock.hpp` ловит permanent stuck. На eval это hard fail
(`exit=68`). Можно softer: вместо ASSERT логировать deadlock + force-rotate
одного из агентов (как `compute_deadlock_force_rotate` в EPIBTX). Это
"recovery" instead of "fail loudly". Trade-off: hide bugs vs run-on errors.

Сейчас ASSERT остаётся как **detection mechanism**: видим какой именно
случай поломал на eval → fix in code → re-submit без ASSERT firing.

---

## 10. Сессия 2026-05-15 — глубокий разбор STEP/TICK/async + sweep period

> Эта сессия: подтверждаем гипотезу про STEP, разбираемся почему TICK хуже,
> зачем async pipeline регрессировал, sweep по period 1..10. Все цифры из
> локального bench (rand-A 1500 agents 10000 ticks; полный maze-A/B+room-A/B+rand-A/B/C/D 8 сценариев).

### 10.1 Ranking 6 конфигураций (combined-track simple+maze-A/B+room-A/B+rand-A/B/C/D local)

| # | Setup | tasks | errors | inner solver | mode | sync? |
|---|---|---:|---:|---|---|---|
| 1 | **OLD STEP SYNC EPIBTX(3)** ★ | **42 201** | 5.2M | EPIBTX | STEP | sync |
| 2 | DEFAULT MSEPIBTX(3) | 34 437 | 0 | MSEPIBTX | DEFAULT | sync |
| 3 | MSE STEP (mode=STEP, MSEPIBTX) | 33 290 | 9.2M | MSEPIBTX | STEP | async |
| 4 | STEP_async EPIBTX | 30 060 | 9.4M | EPIBTX | STEP | async (worker thread) |
| 5 | TICK_DIJKSTRA STEP | 29 662 | 9.5M | TICK_DIJKSTRA | STEP | async |
| 6 | TICK EPIBTX | 28 145 | 1.76M | EPIBTX | TICK | sync per-tick |

**Лидер — OLD STEP SYNC EPIBTX(3)**, тот же что в submission #23.
Все async варианты регрессируют — predict mismatch.
TICK хуже STEP — mid-primitive forced + overwrite ломает координацию.

### 10.2 Парадокс TICK vs STEP — root cause через trace

На rand-A (n=1500, ac=5, 10000 ticks) с micro_trace:

| | TICK_EPIBTX | STEP_SYNC EPIBTX |
|---|---:|---:|
| finished tasks | 5 906 | **9 394** (+59%) |
| **% intent F отвергнуто** | **10.0%** | **2.2%** ⭐ |
| free agents per tick | 715 (47.7%) | **1348 (89.9%)** |
| mid-F per tick | 306 (20.4%) | 124 (8.3%) |
| mid-R per tick | 316 (21.1%) | 14 (0.9%) |
| mid-C per tick | 162 (10.8%) | 14 (0.9%) |
| **TOTAL mid-primitive** | **52.3%** | **10.1%** |
| F→W overwrite per tick (планер передумал) | 68.9 | 111.2 (но реже) |
| solver wall median | 10ms | 14ms |

**Три концептуальные причины почему TICK > STEP не работает:**

1. **Mid-primitive forced — 52% впустую.** На non-boundary тиках 52%
   агентов в mid-primitive, EPIBTX::primitive_lock forced их продолжать
   F/R/C. Solver не может их перепланировать — реальная свобода
   координации только у 48%. Compute уходит в холостую.

2. **Перезапись staged ломает chain coord.** Solver на тике T+1 может
   отменить F агенту A (передумал из-за чужого reservation), но соседи
   B,C уже начали primitives ориентируясь на старую согласованность —
   получаем conflict. STEP не перезаписывает между boundaries → paravozik
   живёт долго.

3. **Координация смешанной популяции (free + mid-primitive forced)
   плохо моделируется EPIBTX.** depth-indexed reservation не различает
   temporal слой → 10% intent F отвергается ActionModel'ем (sweep-collision
   с mid-primitive агентом). В STEP все 90% free → solver делает чистую
   координацию depth=3 → 2.2% rejF.

### 10.3 Async STEP pipeline — почему провалился

На том же rand-A с step_trace:

| | ASYNC STEP | SYNC STEP ⭐ |
|---|---:|---:|
| finished | 7 213 | **9 394** (+30%) |
| rejF | **21.2%** | **2.2%** |
| pred_loc_mismatch | 9.08% | n/a |
| pred_in_mid_primitive | 8.43% | n/a |
| async_solve wall median | 13ms | sync wall: 14ms |

**Predict mismatch — 17% агентов попадают в worker'а с врущим state.**
`predict_states_after_action_cost` тупо «оптимистично» применяет действие:

```cpp
if (intended == Action::FW) {
    int dest = forward_dest_cell(...);
    if (dest valid && env->map[dest] == 0) {
        new_loc = dest;  // ← ВРЁМ если ActionModel отвергнет F
    }
}
pred.counter.count = 0;  // ← ВРЁМ если primitive застрял в mid-flight
```

Не учитывается:
- ActionModel может отвергнуть intended F (sweep-collision, swap, chain-block).
- head_conflict_guard переписал F→W для blocked агентов после backend.
- Partial-primitive (F отвергнут в середине → counter застрял).

В sync STEP solver видит **actual** state на момент boundary → корректно.

**Async бюджет на rand-A не используется**: solver wall = 13-14 ms у обоих,
а у async теоретически 480ms доступно. На rand-A solver уже быстрый,
async ничего не даёт + теряет от predict-mismatch. **Чистый минус.**

Чтобы async реально работал нужно:
1. Симулировать ActionModel resolution в predict (использовать `predict_resolve` оракул).
2. Drop async result если post-factum mismatch > threshold → fallback на sync.

Без этого async всегда хуже sync. **Sync STEP — это не упрощение,
это правильная архитектура для этого класса задач.**

### 10.4 Sweep STEP_PERIOD 1..10 на maze-A/B+room-A/B+rand-A/B/C/D (8 сценариев)

Добавлен env `LORR_STEP_PERIOD=N` который override'ит `boundary_period`
вместо `action_cost`. Цель — найти optimal частоту.

```
scenario   ac    p=1   p=2   p=3   p=4   p=5   p=6   p=7   p=8   p=9   p=10  best
maze-A     10    356   392   269   333   371   305   219   276   265   387   p=2  (392)
maze-B      5    621   542   662   464   532   261   579   451   372   431   p=3  (662)
room-A      3   2683  2342  2797  1916  2141  2730  2039  1878  2632  2358   p=3  (2797)
room-B     10    998   997   882   915   987   909   856   849   847  1006   p=10 (1006)
rand-A      5   5187  5826  5006  3736  9512  5192  5036  4620  3700  7546   p=5  (9512)
rand-B     10   3731  4212  3293  3557  4531  3579  3389  3334  3020  6182   p=10 (6182)
rand-C      3   8025  7815 12212  6388  5965  8969  6309  6095  6855  6506   p=3  (12212)
rand-D      5   5470  5810  5276  4773  9310  5293  5563  5415  5122  9001   p=5  (9310)
TOTAL          27071 27936 30397 22082 33349 27238 23990 22918 22813 33417
```

**Per-scenario best period vs action_cost:**

| sc | ac | best p | match? |
|---|---:|---:|---|
| maze-A | 10 | 2 | ❌ (variance, p=10 даёт 387 ≈ 392) |
| maze-B | 5 | 3 | ❌ (p=5 даёт 532, отклонение) |
| room-A | 3 | 3 | ⭐ совпадает |
| room-B | 10 | 10 | ⭐ совпадает |
| rand-A | 5 | 5 | ⭐ совпадает |
| rand-B | 10 | 10 | ⭐ совпадает |
| rand-C | 3 | 3 | ⭐ совпадает |
| rand-D | 5 | 5 | ⭐ совпадает |

**6 из 8 сценариев — best period == action_cost.** Эмпирическое
подтверждение «boundary должна синхронизироваться с natural primitive
boundary агентов».

**Бимодальный pattern**: для всех агентов 1500 (rand-*), best p
∈ {action_cost, 2×action_cost}. Кратные ac тоже работают, всё
промежуточное — катастрофа (p=4 total 22k vs p=5 total 33k).

**Best overall: p=5 (33349) ≈ p=10 (33417)** — потому что 4 из 8 maze-A/B+room-A/B+rand-A/B/C/D
имеют ac=5, а 2 имеют ac=10. p=5 лучше для половины, p=10 хорошо для
другой половины + 2×ac=5 для первой.

### 10.5 Что это значит для архитектуры

1. **Текущий код `current_timestep % action_cost == 0` — оптимум.**
   Использует per-map action_cost, адаптируется автоматически. Универсальный
   фиксированный period не существует.
2. **Sweep по period — тупик.** Дальше копать в эту ось бесполезно.
3. **Per-map dispatch (override p для maze-B на 3) дал бы +5%**, но
   запрещён правилами (один flagship на 11 карт).
4. **Развитие STEP — только через inner solver или scheduler**:
   - Inner: EPIBTX_LNS, PEPIBTX_LNS, EPIBTX_TICK (с per-tick reservation
     внутри depth horizon).
   - Scheduler: TOPK_HUNGARIAN_GREEDY → LNS scheduler.
   - Guidance per-map (warehouse / orz особенности).

### 10.6 Конкретные провальные эксперименты (что НЕ копать)

- **MSE_STEP** (MSEPIBTX в STEP режиме) — провалился из-за двух причин:
  (а) `clean_state` hack обнуляет mid-primitive, MSEPIBTX выдаёт W,
  ActionModel паузит primitive — агенты frozen на maze/room.
  (б) MSEPIBTX даёт длинный horizon, но в STEP режиме мы используем
  только `horizon[0]` — длинное окно бесполезно. Платим за per-step
  reservation full solve, без gain.

- **TICK_DIJKSTRA в STEP** — total 29 662, чуть лучше TICK_EPIBTX (28k),
  но всё равно хуже sync EPIBTX_STEP (42k). Per-tick reservation модель
  не помогает потому что главная боль в STEP-pipeline mechanics, не в
  inner solver model.

- **STEP_async с predict** — predict mismatch 17% разваливает план.
  Чтобы починить нужно симулировать полный ActionModel в predict —
  большое усложнение.

- **TICK_FINALIZE write-through W** — errors -99%, tasks +3% на simple,
  -3% на maze-A/B+room-A/B+rand-A/B/C/D (over-stop'ит paravozik на узких коридорах). Нет общего
  win'а.

### 10.7 Финальная карта решений

```
                       РЕАКТИВНОСТЬ ↑
                              │
                  OLD STEP    │
              EPIBTX(3) ⭐    │  ← sweet spot
              sync, p=ac      │     boundary-aligned
                              │     все 90% free
        DEFAULT  ──────────── │ ────────  TICK_sync
        MSEPIBTX                          ❌ 52% mid-primitive
        per-step coord                       overwrite ломает
        long window
                              ↓
                        КАЧЕСТВО КООРДИНАЦИИ

ASYNC variants регрессировали все ❌:
  STEP_async EPIBTX  — predict mismatch
  MSE_STEP           — clean_state hack + 1-step из горизонта
  TICK_DIJKSTRA STEP — predict mismatch + одинаково с другими
```

### 10.8 Команды воспроизведения

```bash
# OLD STEP SYNC EPIBTX(3) — текущий best (= submission #23 поведение)
./scripts/run_remote.sh \
    --scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
    --planners "EPIBTX(3)" \
    --schedulers GREEDY --guidances ENABLE \
    --executors PRIORITY_TPG --combined-mode \
    --steps 10000 --parallel 8 --threads 4 --delay disable \
    --env-sweep LORR_PLANNER_MODE=STEP \
    --env-sweep LORR_STEP_SYNC=1

# TICK для сравнения
./scripts/run_remote.sh ... \
    --env-sweep LORR_PLANNER_MODE=TICK

# Sweep period 1..10
for P in 1 2 3 4 5 6 7 8 9 10; do
  ./scripts/run_remote.sh ... \
      --env-sweep LORR_PLANNER_MODE=STEP \
      --env-sweep LORR_STEP_SYNC=1 \
      --env-sweep LORR_STEP_PERIOD=$P
done

# Trace для диагностики (один сценарий, parallel=1):
./scripts/run_remote.sh --scenarios rand-A ... \
    --env-sweep LORR_MICRO_TRACE_AGGR=1   # для sync/TICK
    # или LORR_STEP_TRACE=step_trace      # для async
```

Trace файлы: `logs/micro_trace.PID.ndjson`, `logs/step_trace.PID.ndjson`.

### 10.9 Файлы, изменённые в эту сессию

- [`solution/src/executor/executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp):
  - `LORR_STEP_SYNC=1` env → sync inline path в `next_command_step_planner` +
    skip `launch_async_step_solve_after_guard`.
  - `LORR_STEP_PERIOD=N` env → override `action_cost` в boundary detection.
  - `LORR_MICRO_TRACE_AGGR=1` env → per-tick NDJSON aggregator в `next_command_micro_planner`
    (free/midF/midR/midC/inDelay/horizon distribution/F_to_W/W_to_F/will_F/will_F_rejected).
  - `LORR_STEP_TRACE=name` env → per-boundary NDJSON для async pipeline
    (predict mismatch, async_solve_wall_ms, will_F/will_be_rejected).
  - `LORR_TICK_FINALIZE=1` env → post-solve sweep-collision write-through W
    (default OFF, проверен — не помогает в total).

- [`solution/src/executor/async_step_planner.{hpp,cpp}`](../../src/executor/) —
  worker thread + mutex/cv для STEP_async pipeline (не меняется в эту сессию).

### 10.10 Что делать дальше

**Конкретно**: оставить kDefaults как есть (`PlannerMode::STEP`,
`PlannerType::EPIBTX`, `depth=3`). Async pipeline не используется по
умолчанию (требует env, и default — sync через `next_command_micro_planner`).

**Направления для +5..+15% на combined-track:**

1. **Inner solver upgrade** в STEP boundary (sync):
   - `EPIBTX_LNS` — LNS-обвязка над EPIBTX, может дать +5-10% на maze-A/B+room-A/B+rand-A/B/C/D.
   - `PEPIBTX_LNS` — parallel portfolio LNS.
   - `EPIBTX_TICK` — per-tick reservation в EPIBTX (без MSEPIBTX clean_state).
2. **Scheduler tuning** на STEP базе:
   - LNS scheduler vs текущий TOPK_HUNGARIAN_GREEDY.
3. **Guidance per-map** — orz/warehouse не имеют dedicated GG.

**НЕ копать:**
- async pipeline (predict mismatch неустраним без полной ActionModel
  симуляции в predict).
- TICK режим (mid-primitive 52% — структурная проблема EPIBTX).
- Per-map dispatch по action_cost (запрещено правилами).
- Sweep по period (текущий = action_cost — оптимум).

---

## 11. Сессия 2026-06-08 — executor-policy в STEP/SYNC_STEP не нужен

> Полный эксперимент + таблицы: [`wiki/experiments/executor_in_step_matrix.md`](../../../wiki/experiments/executor_in_step_matrix.md).
> Research-лог: `loop_ideas/executor_in_step/research_executor_in_step.md`.

**Вопрос.** В STEP/SYNC_STEP `Executor::next_command` идёт через
`next_command_step_planner` и НЕ вызывает executor-policy (`executor.type`):
step-planner ставит «GO всем», конфликты ловит только `head_conflict_guard`. Стоит
ли отдать решение GO/STOP реальному executor'у (PRIORITY_TPG/…)?

**Реализация.** Флаг `LORR_STEP_USE_EXECUTOR` (default OFF,
`executor_dispatch.cpp`): при ON в STEP/SYNC_STEP после sync horizon в
`env->staged_actions` вызывается `get_executor(executor.type).next_command(...)`.
TPG-строящие executor'ы (ROLLING/CHAIN_PUSH/SMART) починены для вызова в этом
пути (каждый тик clear+seed `executor->tpg` → их `process_new_plan` → next_command;
Rolling pnp bounds-guard; SMART ASSERT 410-416/423-424 → graceful-skip + window=1).
DEFAULT не поддержан (глобальный tpg + first_execution). Флаг
`LORR_STEP_RAW_HORIZON` — вырубить и executor, и head_guard (чистый horizon).

**Результат (finished, full simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, 1 прогон/режим).** `NONE` =
executor OFF (= «GO-всем + head_guard»):

| executor | STEP ALL | SYNC_STEP ALL |
|---|---:|---:|
| **NONE (baseline)** | **31632** | **33237** |
| LOOKAHEAD | 30547 (−3.4%) | 32481 (−2.3%) |
| PRIORITY_TPG | 21589 (−31.7%) | 31059 (−6.6%) |
| MICRO | 26006 (−17.8%) | 30292 (−8.9%) |
| SMART | 23176 (−26.7%) | 29237 (−12.0%) |
| CHAIN_PUSH | 26506 (−16.2%) | 17690 (−46.8%) |
| ROLLING | 25838 (−18.3%) | 14044 (−57.7%) |

**Вывод.** `NONE` лучший в обоих режимах. Планер в STEP/SYNC_STEP планирует со
всеми учётами сразу (согласованный horizon на depth шагов) → нужно применять
**ровно его план**, а не накладывать второй слой координации. Executor-policy
только дублирует хуже и теряет throughput. Flagman: executor-делегация остаётся
default-OFF.

**raw-horizon (без head_guard).** STEP 3749→557 (−85%, crashes), SYNC 4757→4315
(−9.3%) на tunel → `head_conflict_guard` критичен, убирать нельзя.

**Prediction mismatch (STEP бьёт по simple).** Неустраним единообразно (RESYNC
−99.5%, HOLD −3.2% net; size-switch STEP→SYNC = запрещённый гибрид). Лечится
только sync. Побочно: SYNC_STEP baseline > STEP baseline +5% на этом наборе —
перепроверить STEP-edge на warehouse прежде чем менять flagman-mode.
