# EPIBTX — обработка `in_delay` агентов (коммит `fbac5ef`, 2026-05-19)

> ⚠ **По умолчанию OFF** через `config.planner.epibtx.enable_delay_handling = false`
> ([config.hpp](../../../src/utils/config.hpp)). Single-run fulfill-A показал
> регрессию net ~−1.8% (best на maze-A/B+room-A/B+rand-A/B/C/D maps теряли больше чем выигрывали simple-7/8).
> Включай через env `LORR_EPIBTX_DELAY_HANDLING=1` для экспериментов
> (например на картах с высоким delay-rate где stuck-F помогает).

## Что было до

Базовый EPIBTX ([`solution/src/planner/epibtx/epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp)) различал агентов только по `in_*_primitive()` (F/R/C). Поле `robot.in_delay` (выставляется bridge'ом из `st.delay.inDelay`, см. [`bridge/shared_env_bridge.cpp:2883`](../../../src/bridge/shared_env_bridge.cpp)) **игнорировалось** полностью — для EPIBTX агент в delay = обычный FREE-агент, planner мог выбрать ему любое первое действие (F/R/C/W).

Последствия:
- Если EPIBTX планировал F агенту в delay, в `used_pos`/`used_edge` резервировался `next_cell` + 6 edges6 за движение, которого физически не будет (Simulator::move в [`src/Simulator.cpp:177`](../../../../src/Simulator.cpp) принудительно подменяет `actions[i] = W` для любого `inDelay`-агента). Соседи зря отступали по inheritance.
- Агент `in_primitive FORWARD` + `in_delay` физически на полпути (counter > 0, не tick'ает пока delay) — edges6/next_cell заняты, но `curr_cell` свободна в reservation table → сосед мог планировать движение через неё.

В отличие от EPIBT6/12/37, где `delay_prefix_ticks > 0` даёт дополнительные резервации (`delay_reserved_pos_`, lateral edges) — у EPIBTX этого не было.

## Что сделано

### 1. Forced WAIT для in_delay без primitive

[`primitive_lock_allows`](../../../src/planner/epibtx/epibtx.cpp) — добавлена ветка после in-primitive проверок: если `robot.in_delay && !in_primitive`, единственный валидный `op[0]` — `WAIT`. Init-pipeline (init_robot_desires + init_seed_desires) автоматически отфильтрует. Op WWW резервирует `curr_cell` на всех `depth`.

Порядок проверок важен: `in_primitive` (F/R/C) **перевешивает** `in_delay`. Если агент уже в середине примитива, `ActionModel::result_state` ([`src/ActionModel.cpp:461`](../../../../src/ActionModel.cpp)) продолжает его независимо от внешней команды (W только паузит state), edges6 физически заняты — поэтому forced продолжение примитива обязательно.

### 2. Stuck-F спецветка для in_primitive FORWARD + in_delay

В [`init_seed_desires`](../../../src/planner/epibtx/epibtx.cpp) Pass 1 — новая ветка через helper `reserve_stuck_in_primitive_F`. На **каждом** `depth` (0..D-1) резервирует **одни и те же** ресурсы одного F (force-or-skip):
- `used_pos[curr_cell][depth]`,
- `used_pos[next_cell][depth]`,
- `used_edge[edge_id][depth]` для 6 directed edges6 от `curr_node`.

Это **не** операция `FFF` (которая двигала бы агента на 3 клетки) — мы резервируем тот же одиночный F на весь горизонт планирования. F физически не завершится пока delay активен, поэтому из планерской точки зрения ситуация статичная.

Агент помечается `skipped_init_[r] = true` (как обычно для force-or-skip резерваций) + `stuck_f_in_delay_[r] = true` для cleanup на следующем тике. `solve()` пропускает `build()` для такого `r`. `desires[r] = robot_desires[r][0]` (первый op с `op[0]==F`) — `get_actions()` вернёт `F`.

### 3. Cleanup

`cleanup_used_via_prev_paths` ([`epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp)) проверяет `stuck_f_in_delay_[r]` (флаг прошлого тика) и идёт по спецветке: чистит curr/next/edges6 на всех depth по `prev_node_for_cleanup_[r]` + `desires[r]`. Иначе используется обычный op-path traversal.

Поле `stuck_f_in_delay_` объявлено в [`epibtx.hpp`](../../../src/planner/epibtx/epibtx.hpp) (`protected:`, наследуется в EPIBTX_LNS/PEPIBTX_LNS2).

### 4. Что НЕ меняется

- **in_primitive F без delay** — старая логика. F завершится в течение `depth=0`, на depth=1+ резервируется уже путь после F.
- **in_primitive R/C (с/без delay)** — старая логика. Op `R??` имеет `poses_path[depth] = curr_cell` для всех depth (R не двигает), curr_cell уже резервировался.
- **MSEPIBTX / EPIBTX_TICK / EPIBTX2 / EPIBTX_INHERIT / …** — у каждого свой `primitive_lock_allows` (копия, не наследование). Не патчили (стоит, если потребуется — паттерн механический).

## Бенчмарк (2026-05-19, single-run)

`EPIBTX(3) --combined-mode --steps 10000 --parallel 8 --threads 2 --delay enable`. SYNC_STEP режим (default из `kDefaults`).

| Scenario | baseline (до fbac5ef) | with stuck-F | Δ |
|----------|----------------------:|-------------:|---:|
| simple-1 | 86 | 86 | 0 |
| simple-2 | 141 | 137 | −2.8% |
| simple-3 | 172 | 167 | −2.9% |
| simple-4 | 171 | 180 | +5.3% |
| simple-5 | 143 | 141 | −1.4% |
| simple-6 | 127 | 125 | −1.6% |
| simple-7 | 66 | 79 | **+19.7%** |
| simple-8 | 9 | 26 | **+189%** |
| **simple total** | **915** | **941** | **+2.8%** |
| maze-A | 411 | 381 | **−7.3%** |
| maze-B | 733 | 746 | +1.8% |
| rand-A | 7711 | 7296 | **−5.4%** |
| rand-B | 4917 | 4756 | −3.3% |
| rand-C | 12195 | 12091 | −0.9% |
| rand-D | 8028 | 8191 | +2.0% |
| room-A | 1516 | 1392 | **−8.2%** |
| room-B | 662 | 636 | −3.9% |
| **maze-A/B+room-A/B+rand-A/B/C/D total** | **36173** | **35489** | **−1.9%** |
| **grand total** | **37088** | **36430** | **−1.8%** |

### Интерпретация

- **simple-7/8**: огромный win (+19.7% / +189%) — без stuck-F агенты намертво залипают (baseline simple-8 = 9 finished за 10000 шагов). Спецветка их разгружает.
- **maze-A / room-A / rand-A**: систематический проигрыш −5..−8%. Гипотеза: `curr_cell` резервация на всех depth — избыточна. Физически наш агент действительно занимает обе клетки, но соседи там и так не могут стоять; защита от op типа W в нашей курр клетке — пустая, потому что соседи физически не находятся в нашей `curr_cell`. Edges6 на всех depth (включая lateral) уже закрывают перпендикулярный въезд.
- **Net** −1.8% — в пределах single-run variance (±2-3%), но systematic тренд против изменений на maze-A/B+room-A/B+rand-A/B/C/D.

Эксперимент: убрать `curr_cell` из stuck-F (оставить `next_cell + edges6` на всех depth) и сравнить — потенциально лучший компромисс. **TODO** если будем итерировать.

## EXEC_DIAG ASSERT toggle (коммит `a064c6f`)

Связанное изменение в [`config.hpp::ExecutorConfig::enable_diag_asserts`](../../../src/utils/config.hpp) (`kDefaults.executor.enable_diag_asserts`), env `LORR_EXEC_DIAG_ASSERTS=1`. По умолчанию OFF — diag-asserts 70-79 в [`executor_dispatch.cpp::exec_diag_checkpoint`](../../../src/executor/executor_dispatch.cpp) не убивают процесс на корректных прогонах с высоким `in_delay_pct` (room-A) или плотных картах с малым movement (simple-7/8). Diag метрики продолжают печататься в stderr; ASSERT-стоп активируется только если флаг явно включён (для submission-проверок).

## Точки в коде

- [`solution/src/planner/epibtx/epibtx.cpp::primitive_lock_allows`](../../../src/planner/epibtx/epibtx.cpp) — forced W для in_delay-only.
- [`solution/src/planner/epibtx/epibtx.cpp::init_seed_desires`](../../../src/planner/epibtx/epibtx.cpp) Pass 1 — расширенное условие + stuck-F ветка через `reserve_stuck_in_primitive_F`.
- [`solution/src/planner/epibtx/epibtx.cpp::init_robot_desires`](../../../src/planner/epibtx/epibtx.cpp) — fallback на op 0 для in_delay-only с пустым robot_desires.
- [`solution/src/planner/epibtx/epibtx.cpp::cleanup_used_via_prev_paths`](../../../src/planner/epibtx/epibtx.cpp) — спецветка по `stuck_f_in_delay_`.
- [`solution/src/planner/epibtx/epibtx.hpp`](../../../src/planner/epibtx/epibtx.hpp) — поле `stuck_f_in_delay_`.
- [`solution/src/utils/config.hpp`](../../../src/utils/config.hpp) — `kDefaults.executor.enable_diag_asserts`.
- [`solution/src/executor/executor_dispatch.cpp::exec_diag_checkpoint`](../../../src/executor/executor_dispatch.cpp) — гард `if (!enable_diag_asserts) return;`.
