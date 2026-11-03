# Execution Track — анализ и идеи

> Документ для AI-агентов и пользователя, который ведёт работу над executor'ом **именно
> Execution-Track** (E-track). Всё ниже **верифицировано по коду** (анкоры `file:line`),
> а не по комментариям/README. Каждое поведенческое утверждение проверялось чтением тела
> функции. Дата свода: 2026-06-29.

## TL;DR

- **E-track = мы пишем ТОЛЬКО executor.** Planner (Traffic-Flow-Optimised Guided PIBT,
  `default_planner/`) и scheduler даёт соревнование. Метрика — `numTaskFinished` (выше = лучше).
  Executor **не может менять КУДА едут агенты** (путь принадлежит планеру) — только **КОГДА**:
  GO/STOP per tick, вставка неявных WAIT (через STOP), обрезка staged до валидного префикса,
  порядок разрешения contention. Это жёстко энфорсится `validate_staged_actions_prefix`
  ([`src/Simulator.cpp:48-87`](../../../src/Simulator.cpp), активно при `executor_validation=true`,
  [`inc/Simulator.h:192`](../../../inc/Simulator.h)).
- **Корневое узкое место найдено по NDJSON-трейсу и НЕ закрыто:** в DEFAULT-executor'е
  MCP-симуляция в `process_new_plan` **обнуляет staged для 30-37% агентов каждый planning round**
  → ~45% агентов на средний тик стоят без действия (`empty_staged`). Это 81% всех STOP'ов.
  TPG-front-конфликты (18%) и swap-головы (≈0/тик) — НЕ главная проблема.
  ([`improve.md`](improve.md) §«Сессия 2026-05-04 #2»; механика trim — `default_executor.cpp:195-202`.)
- **Главная рекомендация (бесплатные, безопасные, не-тронутые рычаги):** сперва закрыть
  **delay-aware GO/STOP** (идеи **EXEC-02 + EXEC-03**, priority 72/68) — это чистый bug-fix
  (STOP всегда легален), убирает ~50-60% `Invalid Actions`. Параллельно атаковать корень —
  `empty_staged` через **process_new_plan**-уровневые рычаги (**EXEC-36** консервативный append,
  **EXEC-25** ранний обрыв MCP, осторожно **EXEC-10** keep-one). НЕ повторять: adaptive/large
  window (config-зависим, регрессит на серверном `window=1`), chain-push/chain-MCP (−48%),
  map_type-диспатч (запрещён правилами), edge/swap-reservations (не bottleneck).
- **Критическая оговорка по нашему дефолту.** В `config.hpp` дефолт — `planner.mode = STEP`
  ([`config.hpp:1815`](../../src/utils/config.hpp)), где **executor-policy НЕ вызывается вообще**
  (комментарий [`config.hpp:2340`](../../src/utils/config.hpp); код
  [`executor_dispatch.cpp:3507-3514`](../../src/executor/executor_dispatch.cpp) форсит GO всем).
  Для **честного E-track сабмита** (сток `MAPFPlanner` + наш `Executor` в режиме `DEFAULT`)
  активен путь `process_new_plan()` + `next_command()` выбранной `ExecutorType`. Тестировать
  E-track надо именно так: `--planners DEFAULT --schedulers DEFAULT` + наш executor (см. §7).

---

## Что мы контролируем (рычаги)

Источник истины — `Executor.h` (UNMODIFIABLE starter kit) + энфорсер в `Simulator.cpp`.
Подробный разбор рычагов — [`improve.md:598-654`](improve.md).

### Интерфейс (immutable, `inc/Executor.h`)
- `initialize(preprocess_time_limit)` — один раз. Считает `window_size`, инициализирует
  `previous_locations`, `predicted_states` ([`Executor.h:18-30`](../../../inc/Executor.h)).
- `process_new_plan(sync_time_limit, plan, staged_actions) → vector<State>` — раз в planning
  round (≈каждые `min_planner_communication_time` ms). Возвращает `predicted_states`, мутирует
  `staged_actions` ([`Executor.h:20`](../../../inc/Executor.h)).
- `next_command(exec_time_limit, agent_command) → void` — **каждый физический тик** (~100/round).
  Пишет `agent_command[i] ∈ {GO, STOP}` ([`Executor.h:22`](../../../inc/Executor.h),
  enum `inc/common.h:50`).
- `mcp(agent_id, curr_decision, agent_command) → bool` — опциональный helper для one-agent MCP.
- Persistent state (наш, без validation): `tpg`, `previous_locations`, `predicted_states`,
  `window_size`, `process_plan_type` ([`Executor.h:24-30`](../../../inc/Executor.h)). Плюс наши
  глобальные мапы по `Executor*`.

### Рычаг 1 — `next_command`: GO/STOP per agent per tick
Единственный output. Семантика в `Simulator.cpp` ([`improve.md:602-611`](improve.md)):
- **GO** → берётся `staged_actions[i].front()` в `actions[i]`; если staged пуст → `W`.
- **STOP** → `actions[i] = W`, **staged НЕ consume'ится** (агент стоит, при следующем GO
  продолжит план с того же места).
- **Следствие: STOP — бесплатный pause-button.** Можно стратегически STOP'ать агента N тиков
  (дать другим проехать) без потери его плана.
- **Порядок принятия GO/STOP — наш** (sort по приоритету, multi-pass fixpoint, chain-push).
- **Action-model имеет финальную власть:** даже на GO ActionModel может downgrade'нуть F→W
  (BoxMotion swept-collision, delay). Мы можем только STOP'ать заранее, не «продавить» движение.

### Рычаг 2 — `process_new_plan`: staging + predicted_states (под prefix-validation)
Энфорсер: `normalize(staged_actions[i])` должен быть **префиксом**
`normalize(previous_staged[i] + plan[i])`, где `normalize` дропает все `W`/`NA`
([`Simulator.cpp:60-86`](../../../src/Simulator.cpp)). Что **легально** ([`improve.md:621-628`](improve.md)):
1. **Брать не весь план** — `[FW,FW,FW] → [FW]` (per-agent variable window). Текущий код этим
   НЕ пользуется (фиксированный `window_size` на всех — **недо-эксплуатированный рычаг**).
2. **Свободно дропать `W`** — `[FW,W,W,FW] → [FW,FW]`.
3. **Дроп FW+хвоста до пустого** — `[]` есть префикс чего угодно (но планер следующего round'а
   увидит агента на месте — риск loop, аккуратно).
4. **`predicted_states` = soft-hint планеру.** Возврат пишется в `env->curr_states`; планер
   следующего round'а планирует ОТ этих позиций. Обратная связь, не нарушающая validation
   (но `predicted_states` ДОЛЖНЫ соответствовать концу исполнения возвращённого staged —
   [`Prepare_Your_Submission.md:264`](../problem/Prepare_Your_Submission.md)).

### Рычаг 3 — Per-Executor state (без ограничений)
`tpg` / `previous_locations` / `predicted_states` / `window_size` + наши структуры. Любые
данные, никаких validations ([`improve.md:636-638`](improve.md)).

### Что ЗАПРЕЩЕНО (hard)
- Делать FW которого нет в плане; менять порядок действий (CR-FW vs FW-CR); подменять CR↔FW —
  **нарушает prefix**.
- Писать в `staged_actions` из `next_command` (нет API).
- MICRO_PLANNER side-channel (`g_simulator_staged_ptr`) — **Combined-only**, на E-track
  `--disableStagedActionValidation` НЕ применяется.
- **Per-map hardcoding / диспатч по `map_type`** запрещён правилами (один executor на все 11 карт;
  адаптация только по observable: `num_agents`, `min_comm`, `max_counter`, `rows×cols`).
- Менять planner/scheduler/`default_executor`/core-simulator — eval перезапишет.

### `window_size` формула
`window_size = floor(min_planner_communication_time / (action_time × max_counter)) + 1`
([`default_executor.cpp:29`](../../../default_planner/default_executor.cpp)). На **сервере**
(`min_comm=250`) → `window≈1`; локально (`min_comm=1000`) → `window≈3-5`. Это **корневая причина**
несовпадения локальных и серверных результатов window-экспериментов.

---

## Существующие executor'ы

| executor | LOC | механизм | вердикт | статус |
|---|---:|---|---|---|
| **DEFAULT** (starter) | 282 | persistent per-cell TPG (FIFO) + window-MCP trim; id-order GO/STOP | baseline для E-track | эталон, который надо бить |
| **PRIORITY_TPG** | ~2036 | per-tick rebuild `taken_cell`/`taken_edge` + priority-sort + multi-pass fixpoint + `predict_resolve` | +24.85% P-track (MSEPIBTX, 16 карт, 3-run); **E-track submission #17 = 6.108 vs DEFAULT 6.154** (mixed) | flagship, нужны фиксы |
| **SMART** | 557 | порт DEFAULT с multi-step-aware TPG + env-knobs | +1.5% P-track, +1.1% E-track (в пределах шума) | кандидат |
| **ROLLING** | 1289 | DEFAULT + chain-push depth=1 + blocked-priority sort | −50% на multi-step | мёртв |
| **CHAIN_PUSH** | (rolling) | chain-push depth=32 | −47..−50% | мёртв |
| **LOOKAHEAD** | 432 | без TPG, cell-occupancy only | pErr=319 | мёртв |
| **MICRO** | 465 | full window-MCP в КАЖДОМ `next_command` | pErr=128, 36 vs SMART 74 | эксперимент |

### DEFAULT (baseline, как работает + слабости)
Файл — [`default_planner/default_executor.cpp`](../../../default_planner/default_executor.cpp).
- **`execute_process_new_plan`** (стр. 33-212): (1) первый проход — append plan-actions в staged,
  заполняет `tpg[loc].push_back(i)` (стр. 82-115); (2) второй проход — MCP-симуляция на
  `window_size` subticks: для FW разрешает `action_index[i]++` только если `tpg[next_loc].front()==i`,
  иначе агент стоит (стр. 122-194); (3) **trim:** `staged_actions[i].resize(action_index[i])` —
  всё, что не исполнилось за окно, выкидывается (стр. 195-202); (4) `predicted_states = curr_states`
  с обнулённым counter/delay (стр. 203-211).
- **`execute_next_command`** (стр. 214-239): обновляет TPG по фактическому движению (стр. 220-232),
  затем `mcp(i)` на каждого.
- **`mcp`** (стр. 241-279): staged пуст → STOP; фронт не-FW (rotation) → GO; FW и
  (`tpg[next_loc]` пуст ИЛИ `front()==i`) → GO; иначе STOP.
- **Слабости (по NDJSON-трейсу, [`improve.md:22-99`](improve.md)):**
  1. **MCP-trim до 0 — главная дыра.** 30-37% агентов теряют ВЕСЬ staged каждый round
     (resize(0), стр. 199), потому что за `window_size` subtick'ов ни один action не прошёл TPG-front.
     → 45% `empty_staged` per tick = 81% всех STOP'ов.
  2. **Window=1 на сервере** ⇒ агент стейджит max 1 action; после consume — пусто.
  3. **Head-of-line blocking:** блокирующий агент сам стоит → цепочка ждёт (но max_blocked=44,
     p99=33 — глобальных chain-deadlock'ов НЕТ).
  4. **Нет swap/head-on геометрии** — полагается на TPG order; ActionModel может downgrade'нуть.
  5. **Стейл predicted_states** — если MCP перебирает реальный horizon, планер видит оптимистично.

### PRIORITY_TPG (flagship — механизм, вердикт, переиспользуемое)
Файл — [`executor_priority_tpg_policy.cpp`](../../src/executor/executor_priority_tpg_policy.cpp),
разбор — [`priority_tpg.md`](priority_tpg.md).
- **Механизм `next_command`** (верифицировано): `blocked[i]` anti-starvation → `compute_priorities`
  → `stable_sort` desc → init `taken_cell` всеми позициями (стр. 1318-1323) + pre-reservation
  in-flight FW (стр. 1324-1342) → multi-pass fixpoint (стр. 1349-1416) → `predict_resolve`
  финализатор (зеркало `ActionModel::step`, BoxMotion swept-collision).
- **Формула приоритета** (стр. 264-289, верифицировано):
  `p = -dist_weight·dist - staged_weight·staged_left + age_weight·blocked + (in_delay? -delay_weight:0) + chain_bonus`.
  Дефолты: `dist_weight=100, staged_weight=1, age_weight=10, delay_weight=50, max_passes=2,
  use_hm_distance=true, enable_swap_check=false, chain_bonus=0, random_tie_break=false`.
- **Чинит vs DEFAULT:** head-of-line blocking (priority-order вместо id-order), per-tick rebuild
  (решение от физической реальности), `predict_resolve` (ловит swept-collision), age-bonus
  (анти-голод).
- **Вердикт:** P-track +24.85% (MSEPIBTX), но **E-track mixed**: orz −69%, bos −24% (локальный
  priority ломает глобальный TFOG-flow), maze-B −5%, rand-D −18%; reject `Invalid Actions` ~1-1.7%
  ([`priority_tpg.md:146-165`](priority_tpg.md)).
- **Подтверждённый bug-gap (по коду):** `committed_in_flight[i]` ставится для ЛЮБОГО
  `counter ∈ (0,maxCount)` + `current_action==FW` БЕЗ проверки `delay.inDelay==0` (стр. 1324-1342);
  и нет раннего `inDelay>0 → STOP` ПЕРЕД fixpoint'ом (стр. 1344-1347). Это причина части reject'ов
  (см. EXEC-02/03).
- **Переиспользуемое:** `predict_resolve` (готовое зеркало ActionModel-геометрии, экспортируется
  как `predict_resolve_external`); priority+multi-pass fixpoint pattern; env-knob фреймворк;
  per-agent-window логика (стр. ~879-894, env-gated, default OFF).

### SMART / ROLLING / CHAIN_PUSH / LOOKAHEAD / MICRO
- **SMART** ([`executor_smart_policy.cpp`](../../src/executor/executor_smart_policy.cpp)) — порт
  DEFAULT с поддержкой multi-step планов + env-knobs (`EDGE_RESERVATIONS`, `BLOCKED_PRIORITY`,
  `STAGING_CAP`, `WINDOW_OVERRIDE`, `ADAPTIVE_WINDOW`, все default OFF). На E-track +1.1% (шум).
  Переиспользуемое: чистый multi-step-safe MCP, NDJSON-трейс.
- **ROLLING / CHAIN_PUSH** ([`executor_rolling_policy_common.cpp`](../../src/executor/executor_rolling_policy_common.cpp))
  — chain-push depth=1 / depth=32. **−47..−50%** на multi-step планах: depth-ordered план
  несовместим с plan-unaware рекурсией. **Мёртвая ветка.** `chain_push_unlimited=true` крашит
  room/random (dead_tick→1.0); фикс = `unlimited=false`.
- **LOOKAHEAD** — без TPG, cell-only. pErr=319 (ActionModel ловит незапланированные конфликты).
- **MICRO** — full window-MCP в `next_command` каждый тик. pErr=128. Доказывает: full MCP per-tick
  несовместим со staged-предположениями DEFAULT, плодит prediction-gaps.

### Диспетчер и режимы (важно для понимания дефолта)
[`executor_dispatch.cpp`](../../src/executor/executor_dispatch.cpp) (~4742 LOC) роутит по
**PlannerMode**, не по `ExecutorType`:
- **DEFAULT mode** — единственный путь, где работает выбранный `ExecutorType` (зовётся
  `process_new_plan()` + `next_command()`). **Это E-track-сабмит-путь.**
- **STEP / SYNC_STEP / TICK modes** — executor-policy **обходится**, GO форсится всем
  (STEP: [`executor_dispatch.cpp:3507-3514`](../../src/executor/executor_dispatch.cpp); комментарий
  `config.hpp:2340`). Это наш P-track/combined дефолт. Для E-track НЕ релевантно (там планер сток).

---

## Тест-система

11 канонических задач, 6 топологий ([`test_system.md`](../problem/test_system.md),
[`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)). **Стандарт проекта: всегда 10k тиков**
(даже fulfill/eval; 25k не гонять). Метрика — `numTaskFinished`.

| задача | топология | агенты | ticks | action_cost | plan-budget | calls | где headroom executor'а |
|---|---|---:|---:|---:|---:|---:|---|
| simple (Σ8) | open grid | 100-500 | 10k | — | — | — | <1% (planner-dominated) |
| tunel (Σ13) | bottleneck corridors | — | 10k | — | — | — | <1% (serialization, planner) |
| dense/rand-64 (Σ29) | sparse open | 1500 | 10k/25k | 5 | 250ms | ~8334 | **бюджет-чувствительно**, но open=planner-dominated |
| fulfill-A | warehouse | 10000 | 10k | — | 5s | ~600 | низкий (routing-dominated, бюджет богат) |
| **fulfill-B** | warehouse | 5000 | 10k | 3 | 900ms | ~2223 | **✓ реальный (3-action/call, micro-congestion, +2-4%)** |
| **fulfill-C** | warehouse | — | 10k | — | — | — | **✓ реальный (3-5 actions/call)** |
| room-A/B | dense | 50-200 | 10k | — | 600ms-3s | — | средний, ±7-14% шум |
| maze-A/B | maze 1-cell | 50 | 10k | — | 500ms-3s | — | средний, ±7-14% шум (ненадёжно) |
| iron | industrial 1912×1800 | 10000 | 10k | — | 3s | ~2000 | **✗ navigation-limited** (planner-bound, task_reveal=1.0×) |
| orz | game terrain | 4000 | 10k | — | 3s | — | **✗ patho** (нужен planner-mode flip, executor=0%) |
| bos | city blocks | 2000 | 10k | — | 1.5s | — | низкий (disconnected карта, eval-краши) |

### Где headroom исполнения
- **Congestion-limited (executor может помочь): fulfill-B/C** — 3-5 actions/call, micro-contention
  в проходах, потенциал +2-4%.
- **Navigation-limited (executor бессилен): simple, tunnel, dense (open), iron** —
  качество маршрута планера ≫ sequencing. Доказательство: fulfill-B EPIBTX→LNS **+16.9%** апгрейдом
  планера, тогда как executor-изменения дают <1%.
- **Патологии:** orz требует `SYNC_STEP` planner-mode flip (+33.5%, но executor не может менять mode);
  bos многокомпонентна (28 comp), агенты в изолятах → eval-краши.

### Известные E-track baselines (DEFAULT planner)
- PRIORITY_TPG submission #17: **score 6.108** vs DEFAULT **6.154** (регресс из-за orz/bos).
- Конкурент: **6.814 (+10.7%)** — сильный на dense/narrow (room/maze/fulfill-B/C +15-18%),
  слабый на open/large (fulfill-A/orz/bos −3..−10%). Явно другая стратегия (вероятно
  chain-MCP/adaptive-window для dense, жертвуя open).
- **Потолок best-of(DEFAULT, competitor) по 11 картам = 7.014**; реалистичный 1-policy потолок
  ~6.9-7.0 из-за trade-off dense-narrow-wins vs open-large-losses.

### Шум (для вердиктов)
- Within-run: ~0.4% (dense), rand-C ~0.5%. Between-run: ~1.5-2.5%; крупные (fulfill/iron) 1-run ~1-3%.
- **maze/room (50-200 агентов): ±7-14% between-run** — single-run ненадёжен.
- **Порог сигнала: >2.5% single-run ИЛИ среднее по 2 запускам** (правило проекта: НЕ 3-run median,
  максимум 2 запуска + явно сказать разброс).

---

## Уже пробовали (чтобы не повторять)

Все вердикты — по коду/данным из [`improve.md`](improve.md), [`priority_tpg.md`](priority_tpg.md),
`motion_metrics_executor_tuning.md`, `BENCHMARK_BASELINES.md`.

| идея | вердикт | причина |
|---|---|---|
| `window_size=5` universal | **−4% сервер** (vs +13.5% локально) | config-зависимо: сервер `window=1`, не универсально |
| `window=7/15/20` override | +22% локально single-run, не валидировано | подозрение на variance/config-артефакт |
| adaptive window по N (SMART_ADAPT) | +3.5% n=2 → **+0.1% n=3 (шум)** | конфлейт локального артефакта с реальным улучшением |
| chain-MCP (fixed-point в MCP) | **−1.8% + краши** (assert 411/415) | overhead > benefit; depth-mismatch |
| SMART_CHAIN / SMART_BEST combo | **−1.8% / −5.8%** | интерференция механизмов |
| trim_mode=1 (keep prev_staged) | **−48%** | стейл prev-actions → collision cascade |
| chain-push depth=1 (ROLLING) | **−50%** | несовместим с depth-ordered планами |
| chain-push depth=32 (CHAIN_PUSH) | **−47%** | то же, рекурсия усиливает поломку |
| LOOKAHEAD (no TPG) | **pErr=319** | без TPG ломается координация |
| MICRO (full MCP per-tick) | **pErr=128**, 36 vs 74 | конфликт со staged-предположениями |
| edge_reservations / swap-detection | **+0..+0.5%** | swap_detected≈0/тик — НЕ bottleneck |
| blocked-priority sort | **−0.6%** | агенты быстро рассасывают stuck (max=44), сорт не нужен |
| `enable_swap_check=true` | **−3%** (rand-A −6%) | MSEPIBTX уже swap-free, STOP'ит проходимых |
| `chain_bonus=100` | **−5.5%** (maze-B −26%) | «паровозики» ломают cross-traffic на перекрёстках |
| `random_tie_break=true` | **−1.9%** (свинги ±5-8%) | добавляет дисперсию, не сигнал |
| PRIORITY_TPG edge-model fix | **−99.3% errors, но −27% throughput** | экономически проигрышно |
| zero-predict (`predicted_states=real`) | **−16..−33%** | планеру нужен speculative foresight |
| EPIBTX single-pass (sp=1) | −19.3% | (планерный, но к слову: multi-pass refinement критичен) |
| SYNC full-budget hack | −34% | move_all_wait tax убивает throughput |
| **GG ENABLE на E-track (PRIORITY_TPG)** | **fulfill-A −2.70%, fulfill-B −0.92%** (2 чистых p2-прогона) | GG-biased HM искажает priority-distance; на E-track GG влияет ТОЛЬКО на executor через HM (planner/scheduler stock GG не читают). +дороже RAM (OOM при p4). DISABLE правилен. (2026-06-30, см. §сессия ниже) |
| **use_hm_distance=0 (Manhattan) на E-track** | **fulfill-A −2.78%, fulfill-B −0.14%** (HM лучше, 1-run) | plain-BFS HM = оптимальная priority-distance; Manhattan теряет obstacle-aware расстояние на warehouse. use_hm=true правилен. (2026-06-30) |

---

## Идеи — отсортированы по важности

> Сводная таблица отсортирована по `priority_score` верификатора (с поправкой на суждение).
> Все 39 идей включены. Детали — в Tier-секциях. **Каждая новая фича — под env-флагом default-OFF.**

### Ранжированная сводная таблица

| id | идея | категория | рычаг | impact | effort | risk | prior-art | priority |
|---|---|---|---|---|---|---|---|---:|
| EXEC-02 | delay-aware STOP-gate перед fixpoint | delay | next_command | 7 | 1 | 2 | partially-tried | **72** |
| EXEC-03 | committed_in_flight gate по delay==0 | delay | next_command | 6 | 1 | 2 | partially-tried | **68** |
| EXEC-01 | per-agent timeout в multi-pass fixpoint | deadlock | next_command | 4 | 2 | 3 | not-tried | 35 |
| EXEC-16 | cap/decay для blocked_count (анти-инфляция) | priority | next_command | 4 | 2 | 3 | novel | 35 |
| EXEC-28 | пул reservation-таблиц (без per-tick alloc) | efficiency | next_command | 1 | 2 | 1 | novel | 15→pursue |
| EXEC-20 | re-sort приоритета внутри passes | priority | next_command | 4 | 3 | 5 | partially-tried | 32 |
| EXEC-36 | консервативный append (realistic_executable) | staging | process_new_plan | 5 | 2 | 4 | partially-tried | 28 |
| EXEC-15 | distance-gradient бонус staged-length | priority | next_command | 3 | 2 | 3 | novel | 18→28 |
| EXEC-31 | inline predict_resolve в fixpoint | efficiency | next_command | 4 | 7 | 6 | novel | 28→skip |
| EXEC-17 | orientation-aware priority bonus | priority | next_command | 3 | 2 | 2 | novel | 28 |
| EXEC-25 | ранний обрыв MCP при 100% stuck | efficiency | process_new_plan | 3 | 1 | 3 | tried-adjacent | 25 |
| EXEC-04 | delay_age anti-starvation tracking | priority | priority | 3 | 2 | 4 | tried-failed | 25 |
| EXEC-37 | conditional delay-penalty (если cell занят) | priority | next_command | 4 | 1 | 2 | not-tried | 22 |
| EXEC-05 | occupancy-heatmap metering в executor | congestion | next_command | 3 | 4 | 5 | novel | 20 |
| EXEC-10 | trim_mode=4 keep-one (новый план) | staging | process_new_plan | 6 | 2 | 6 | tried-failed | 18 |
| EXEC-12 | dual-phase MCP (greedy+safe) | staging | process_new_plan | 6 | 5 | 8 | tried-failed | 18 |
| EXEC-11 | re-validate predicted_states после trim | staging | process_new_plan | 3 | 2 | 4 | tried-succeeded | 15 |
| EXEC-23 | fast-exit single-occupant nodes | topology | next_command | 3 | 2 | 5 | new | 15 |
| EXEC-33 | starvation reset + recovery promotion | priority | next_command | 3 | 2 | 5 | tried-failed | 15 |
| EXEC-06 | per-agent dynamic window (occupancy) | tuning | process_new_plan | 5 | 6 | 7 | tried-failed | 15 |
| EXEC-29 | bucket-sort для малого N | efficiency | next_command | 1 | 3 | 2 | novel | 12 |
| EXEC-32 | кэш env-derefs / vectors | efficiency | next_command | 2 | 2 | 1 | partially-tried | 12 |
| EXEC-07 | multi-tick lookahead в next_command | lookahead | next_command | 4 | 6 | 8 | tried-failed | 12 |
| EXEC-13 | adaptive window по топологии | tuning | process_new_plan | 4 | 3 | 7 | tried-failed | 12 |
| EXEC-34 | pre-filter пустого staged | efficiency | next_command | 2 | 1 | 1 | novel | 11 |
| EXEC-30 | lazy HM-sync по хешу task-pool | efficiency | process_new_plan | 1 | 2 | 3 | novel | 10 |
| EXEC-35 | sweep-collision validation (selective) | swap-headon | next_command | 2 | 3 | 7 | tried-failed | 10 |
| EXEC-08 | dual-cell lock + counter-relax | priority | both | 3 | 5 | 7 | partially-tried | 10 |
| EXEC-09 | предиктивная head-on prevention | swap-headon | both | 2 | 3 | 4 | tried-failed | 8 |
| EXEC-27 | rotation-out для blocked агента (head-on) | swap-headon | next_command | 3 | 4 | 6 | tried-failed | 8 |
| EXEC-14 | predicted_states decay по blocked_count | staging | process_new_plan | 2 | 2 | 6 | tried-failed | 8 |
| EXEC-22 | open-map disable priority-sort (TFOG) | topology | next_command | 6 | 2 | 8 | **illegal** | 8 |
| EXEC-38 | reverse-topo sort (least-blocked first) | priority | next_command | 2 | 2 | 6 | tried-failed | 8 |
| EXEC-19 | prediction-age penalty | priority | next_command | 3 | 3 | 4 | novel (no lever) | 18→skip |
| EXEC-39 | oscillation/livelock detection | deadlock | next_command | 3 | 3 | 7 | not-tried | 14 |
| EXEC-18 | spatial-hash tiebreaker | priority | next_command | 2 | 1 | 1 | tried-failed | 15→skip |
| EXEC-21 | corridor-flow metering (map-gate) | topology | next_command | 3 | 2 | 9 | **illegal** | 5 |
| EXEC-24 | warehouse aisle stagger (map-gate) | topology | next_command | 4 | 3 | 6 | **illegal** | 5 |
| EXEC-26 | max_passes per-map config | tuning | config | 2 | 2 | 8 | **illegal** | 5 |

---

### Tier 1 — высокий приоритет (делать первыми)

#### EXEC-02 — delay-aware STOP-gate перед fixpoint (priority 72, **pursue**)
- **Механизм (по коду):** в `next_command`, ПЕРЕД multi-pass fixpoint (вокруг
  [`executor_priority_tpg_policy.cpp:1344`](../../src/executor/executor_priority_tpg_policy.cpp)),
  добавить ранний gate: `if (env->system_states[i].delay.inDelay > 0) agent_command[i]=STOP`.
  Сейчас `delay.inDelay` читается ТОЛЬКО в priority (стр. 262), но GO/STOP по нему НЕ гейтится →
  агенту в delay форсится GO, Simulator всё равно даёт W → `Invalid Actions`.
- **Рычаг:** next_command GO/STOP. **Карты:** fulfill-A/B, iron, orz, random64 (delay-frequent).
- **Impact:** чинит ~30-40% `Invalid Actions` ([`improve.md`](improve.md) Hypothesis #1).
  **Risk:** ~нулевой (STOP всегда легален). **Effort:** ~5 строк, 0.5-1h.
- **Caveat (адверсариально):** если `counter>0` (агент mid-primitive) — возможно нужен GO для
  завершения примитива; проверить `counter==0` перед форс-STOP (пересекается с EXEC-03).
- **A/B:** `--planners DEFAULT --schedulers DEFAULT` + PRIORITY_TPG, флаг `LORR_PRIORITY_TPG_DELAY_STOP=1`
  default-off, карты fulfill-B + iron + dense, 10k, сравнить `Invalid Actions` и `finished`.

#### EXEC-03 — committed_in_flight gate по delay==0 (priority 68, **pursue**)
- **Механизм (по коду):** `committed_in_flight[i]` ставится для ЛЮБОГО `counter ∈ (0,maxCount)` +
  `current_action==FW` БЕЗ проверки delay
  ([`executor_priority_tpg_policy.cpp:1324-1342`](../../src/executor/executor_priority_tpg_policy.cpp),
  верифицировано — нет `inDelay` в условии). Если агент вошёл в delay mid-primitive,
  `committed_in_flight` форсит GO (стр. 1345), но Simulator counter не двигает → reject.
  Фикс: добавить `&& st.delay.inDelay == 0` в условие на стр. 1329-1330.
- **Рычаг:** next_command committed-reservation. **Карты:** fulfill-A/B, iron.
- **Impact:** чинит ~10-20% оставшихся reject'ов; **связка EXEC-02+03 закрывает ~50-60%
  error-бюджета**. **Risk:** очень низкий (применять только в next_command, не в process_new_plan).
  **Effort:** ~0.5-1h.
- **A/B:** вместе с EXEC-02 под одним флагом или раздельно; смотреть delta `Invalid Actions`.

#### EXEC-01 — per-agent timeout в multi-pass fixpoint (priority 35)
- **Механизм:** в while-changed-loop
  ([`executor_priority_tpg_policy.cpp:1349-1416`](../../src/executor/executor_priority_tpg_policy.cpp))
  есть `max_passes`-guard, но НЕТ per-agent счётчика попыток. Добавить `per_agent_attempts[i]`:
  если агент N раз подряд (N=3) остаётся NOT done после попытки GO — форс-STOP. Ловит thrashing
  в циклическом wait.
- **Рычаг:** next_command fixpoint. **Карты:** maze, room, tunnel.
- **Impact:** низкий — данные показывают max_blocked=44, p99=33 на rand-A (нет circular-deadlock).
  **Risk:** N<3 может преждевременно STOP'ать transient-коллизии. **Verdict: skip/maybe** —
  max_passes=2 уже предотвращает thrashing; делать только если профиль покажет livelock.

#### EXEC-16 — cap/decay для blocked_count (priority 35, **maybe**)
- **Механизм:** `p += age_weight·blocked_count` (стр. 267) — `blocked_count` **unbounded**.
  Долго-стоящий (100+ тиков) раздувает priority сверх масштаба. Заменить на
  `age_weight·min(blocked_count, cap)` (cap=50-100) или `exp(-blocked_count/50)`.
- **Рычаг:** next_command priority. **Карты:** maze, room. **Impact:** умеренный (blocked_count
  не главный bottleneck). **Risk:** немонотонная кривая при плохом тюнинге → консервативные
  дефолты + env-флаг. **Effort:** ~1h. Чистый, безопасный тюнинг — стоит smoke.

#### EXEC-28 — пул reservation-таблиц (priority 15, **pursue как cleanup**)
- **Механизм:** `taken_cell`/`taken_edge` аллоцируются каждый `next_command`
  ([`executor_priority_tpg_policy.cpp:1315-1316`](../../src/executor/executor_priority_tpg_policy.cpp)).
  Заменить на pre-allocated member-векторы с clear-in-place.
- **Рычаг:** next_command efficiency. **Карты:** iron, orz, fulfill (большие N). **Impact:**
  микро (~0.03% throughput — executor <2% per-tick time). **Risk:** ~0. **Verdict:** делать как
  чистый cleanup, НЕ ради throughput. Не отдельный PR — bundling с любым next_command-изменением.

---

### Tier 2 — средний приоритет (после Tier 1, атака на корень empty_staged)

#### EXEC-36 — консервативный append `realistic_executable` (priority 28, **maybe**)
- **Механизм:** в первом проходе staging
  ([`executor_priority_tpg_policy.cpp:864-873`](../../src/executor/executor_priority_tpg_policy.cpp))
  оценить `realistic_executable = timestep_interval / action_time` (напр. 10/5=2) и append'ить
  только `realistic_executable+1` вместо полного `window_size`. Decouple'ит append-target
  (консервативный) от MCP-window (оптимистичный). Прямо целит корень — снижает агрессивность trim
  → меньше empty_staged.
- **Рычаг:** process_new_plan staging (legal: модифицирует staging ДО MCP-trim, в пределах
  prefix). **Карты:** rand-A, fulfill-A/B. **Impact:** средний (может срезать empty_staged).
  **Risk:** если оценка неверна — голод; clamp в `[1, window_size]`. **Effort:** ~1-2h.
- **A/B:** флаг default-off; sub-1% delta тяжело валидировать (variance ±2-5%), нужно 2 запуска.

#### EXEC-25 — ранний обрыв MCP при 100% stuck (priority 25, **maybe**)
- **Механизм:** в MCP-loop
  ([`executor_priority_tpg_policy.cpp:916-1139`](../../src/executor/executor_priority_tpg_policy.cpp)),
  если на subtick'е у ВСЕХ агентов `action_index` не изменился И все FW-staged → abort MCP.
  Избегает симуляции бесполезных subtick'ов. Tight-карты выигрывают; open редко триггерят.
- **Рычаг:** process_new_plan efficiency (universal, не map-gate). **Карты:** maze, room.
  **Impact:** 1-3%. **Risk:** преждевременный abort — проверять 2+ consecutive ticks, не 1.
  **Effort:** ~1h. Низкий риск, стоит smoke.

#### EXEC-20 — re-sort приоритета внутри passes (priority 32, **maybe**)
- **Механизм:** сейчас sort ОДИН раз перед loop'ом
  ([`executor_priority_tpg_policy.cpp:1349-1416`](../../src/executor/executor_priority_tpg_policy.cpp)).
  Пере-считывать priority в начале каждой итерации, boost'я age для STOP'нутых в прошлом проходе
  («второй шанс» голодающим). Re-compute только для STOP-агентов (O(num_STOP)).
- **Рычаг:** next_command fixpoint. **Карты:** rand-A, room, maze. **Impact:** +1-3% на dense,
  −2-4% на open (overhead) → net ~0. **Risk:** сходимость не доказана; age-boost тюнить осторожно.

#### EXEC-15 — distance-gradient бонус staged-length (priority 28, **maybe**)
- **Механизм:** `p -= staged_weight·staged_left` (плоский, стр. 264-266). Масштабировать по
  близости к цели: `staged_bonus = staged_weight·max(1, ceil(dist/(max_dist/4)))`. Ближе к цели →
  больше бонус за длинный staged. Сейчас `dist_weight=100` доминирует над `staged_weight=1`;
  градиент ребалансирует tie-breaking.
- **Рычаг:** next_command priority (чистый тюнинг, без структурных изменений). **Карты:** fulfill,
  random64, room. **Impact:** умеренный. **Risk:** низкий. **Effort:** ~1h (`max_dist` уже считается).
  Novel, low-risk — стоит 1-run smoke на dense; если +2% → 2-run full.

#### EXEC-17 — orientation-aware priority bonus (priority 28, **maybe**)
- **Механизм:** добавить бонус, если orientation агента совпадает с направлением к цели
  (квантованным на 4 оси): `if curr_ori==goal_dir_axis: p += 5..10` (структура — рядом с
  chain_bonus, [`executor_priority_tpg_policy.cpp:275-288`](../../src/executor/executor_priority_tpg_policy.cpp)).
- **Рычаг:** next_command priority. **Карты:** maze, warehouse. **Impact:** <1% (orientation уже
  захвачен требованием FW). **Risk:** очень низкий. Дешёвый эксперимент.

#### EXEC-04 — delay_age anti-starvation tracking (priority 25, **skip**)
- **Механизм:** отдельный `delay_age[i]`, в priority `p += delay_age_boost·delay_age[i]`.
  **Verdict: skip** — дублирует age_weight; prior blocked-priority-sort дал −0.6%; EXEC-02/03 уже
  гейтят delayed-агентов, голода нет после очистки delay.

#### EXEC-37 — conditional delay-penalty (priority 22, **maybe**)
- **Механизм:** `delay_weight`-penalty (стр. 268-270) применяется безусловно. Применять ТОЛЬКО
  если `next_loc` тоже занят не-delayed агентом (если cell свободна — delayed агент сможет
  поехать, не штрафовать). **Рычаг:** priority. **Impact:** мал (improve.md: delay-фиксы +0.1..0.2).
  **Risk:** очень низкий. Связать с EXEC-02/03-экспериментом.

#### EXEC-05 — occupancy-heatmap metering в executor (priority 20, **skip**)
- **Механизм:** sliding-window occupancy (radius 2-3) → density-penalty высоко-плотным агентам.
  **Verdict: skip** — лекало НЕ существует (нет spatial-hash); архитектурный mismatch (metering
  в планере: stuck_lambda/dijkstra_lambda); противоречит TFOG (см. orz/bos регресс); нет данных,
  что occupancy — bottleneck (корень = MCP-trim).

#### EXEC-10 — trim_mode=4 keep-one (priority 18, **maybe, осторожно**)
- **Механизм:** trim_mode 0-3 есть
  ([`executor_priority_tpg_policy.cpp:1141-1168`](../../src/executor/executor_priority_tpg_policy.cpp)),
  mode 4 (keep `max(action_index,1)` из НОВОГО плана) — нет. Легче провального mode 1
  (keep prev_staged → −48%): mode 1 держал стейл prev-actions, mode 4 держит свежий план.
- **Рычаг:** process_new_plan trim. **Карты:** rand-A, fulfill-B/C. **Impact:** может вернуть 5-15%
  из 45% empty_staged. **Risk:** **тот же класс провала что mode 1** — если MCP не смогла исполнить
  НИ ОДНОГО нового action в окне, action может быть невалиден для текущего state → потерянный тик
  + replan-thrash. **Verdict:** очень дешёвый эксперимент (<2h), но ждать паттерн mode-1-регресса.

#### EXEC-12 — dual-phase MCP greedy+safe (priority 18, **skip**)
- **Механизм:** Phase-1 greedy (без TPG-чеков) → `action_index_greedy`; Phase-2 collision-aware →
  `action_index_safe`; staged = min. **Verdict: skip** — родственник chain-MCP (−1.8% + краши,
  ABANDONED по консенсусу improve.md); инвазивно, конфликтует с predicted_states-сериализацией.

#### EXEC-11 — re-validate predicted_states после trim (priority 15, **skip как отдельное**)
- **Механизм:** после MCP-trim перевалидировать `predicted_states[i].location` против суммы
  staged-FW. **Verdict:** внутренняя safety-valve, runtime не меняет (predicted_states ОБЯЗАНЫ
  совпадать по `Prepare_Your_Submission.md:264`). НЕ отдельный PR — bundling с per_agent_window-тюнингом.

#### EXEC-23 — fast-exit single-occupant nodes (priority 15, **maybe**)
- **Механизм:** если `next_loc` в TPG имеет ровно 1 агента — сразу GO без ожидания fixpoint-сходимости.
  Universal (не map-gate). **Карты:** simple, tunnel, maze. **Impact:** ~1-2%. **Risk:** голод
  multi-agent nodes; cap 50% агентов/тик на fast-exit. Низкий риск.

#### EXEC-33 — starvation reset + recovery promotion (priority 15, **skip**)
- **Механизм:** при `max(blocked)>50` — boost +1000 на 10 тиков. **Verdict: skip** — max_blocked=44
  (нет indefinite-голода); chain_bonus=100 уже дал −5.5%; риск регресса на разных топологиях.

#### EXEC-06 — per-agent dynamic window по occupancy (priority 15, **skip**)
- **Verdict: skip** — already-failed направление (SMART_ADAPT +0.1% шум; window=5 −4% сервер).
  Variable window ломает MCP-uniformity; та же config-зависимость. Occupancy-вариант = больше
  granularity без устранения корневой config-проблемы.

---

### Tier 3 — низкий приоритет / тюнинг / эффективность

#### EXEC-29 — bucket-sort для малого N (priority 12, **maybe**)
- O(N log N) `stable_sort` → 3-5-bin counting-sort при N<100 (gate по N runtime, не map-name).
  **Impact:** ~0 (планер доминирует per-tick). Только если профиль покажет sort горячим на малых картах.

#### EXEC-32 — кэш env-derefs / vectors (priority 12, **skip**)
- Кэшировать `env->map.size()`, `orientation_moves`, пулить predict_resolve-векторы.
  **Verdict: skip** — BENCHMARK_BASELINES software-prefetch дал −0.25%; executor <2% времени;
  компилятор inline-кэширует.

#### EXEC-07 — multi-tick lookahead в next_command (priority 12, **skip**)
- 2-3 тика вперёд через `predict_resolve`. **Verdict: skip** — MICRO (full MCP per-tick) уже
  провалился (pErr=128); O(N²×bins) катастрофа на 1500 агентах.

#### EXEC-13 — adaptive window по топологии (priority 12, **skip**)
- **Verdict: skip** — exhaustively rejected (improve.md): window-adaptive не масштабируется
  (сервер `window=1`); corridor-detection запрещён (map-dispatch); congestion-ratio post-hoc.

#### EXEC-34 — pre-filter пустого staged (priority 11, **skip**)
- Early-exit STOP до sort для empty-staged агентов. **Impact:** 2% от уже-крошечного overhead'а.
  Loop-level fast-exit уже есть (стр. 1366). Skip.

#### EXEC-30 — lazy HM-sync по хешу task-pool (priority 10, **maybe**)
- Re-sync HM только если pool изменился ([`executor_priority_tpg_policy.cpp:844-849`](../../src/executor/executor_priority_tpg_policy.cpp)).
  **Impact:** ~0.02% (HM lazy-loaded). Только если профиль покажет HM-sync горячим.

#### EXEC-35 — sweep-collision validation selective (priority 10, **skip**)
- Selective sweep-check в зонах in-flight каждый 3-й тик. **Verdict: skip** — `predict_resolve`
  уже активный финализатор; MCP_SWEEP_CHECK=1 дал timeout; геометрический mismatch структурен.

#### EXEC-08 — dual-cell lock + counter-relax (priority 10, **skip**)
- Резервировать curr+next для in-flight + counter-aware relaxation. **Verdict: skip** — MCP уже
  резервирует in-flight next_loc (стр. 1339); dual-cell over-constrain'ит; ортогонально корню.

#### EXEC-09 — предиктивная head-on prevention (priority 8, **skip**)
- First-pass scan для очевидных head-on. **Verdict: skip** — swap_detected≈0/тик, не bottleneck.

#### EXEC-27 — rotation-out для blocked агента (priority 8, **maybe, низкий**)
- В head-on, если у low-priority B есть rotation (CR/CCR) в staged — дать consume rotation вместо
  STOP (legal: reorder в пределах существующего staged-префикса). **Карты:** maze, room, warehouse.
  **Impact:** +0.5-1% на narrow (head-on редок), flat на open. `predict_resolve` подстрахует.

#### EXEC-14 — predicted_states decay по blocked_count (priority 8, **skip**)
- `if blocked>thr: predicted[i]=system[i]`. **Verdict: skip** — per_agent_window уже capping;
  ломает predicted≈staged invariant; второго порядка.

#### EXEC-38 — reverse-topo sort least-blocked first (priority 8, **skip**)
- **Verdict: skip** — blocked-desc sort уже дал −0.6%; reverse — тот же класс (blocked не главный
  фактор); «busywork» на не-contention агентах.

#### EXEC-39 — oscillation/livelock detection (priority 14, **skip**)
- Circular buffer (agent, loc, ori) на K тиков; при повторе — STOP/inject CR. **Verdict: skip** —
  лекало не существует; livelock≠oscillation; false-positives на легитимно-ждущих;
  improve.md помечает «C2 anti-oscillation» как кандидат, но не реализован, ожидаемый +0.05..0.10.

#### EXEC-19 — prediction-age penalty (priority 18→skip)
- **Verdict: skip** — лекало НЕ существует (predicted_states — единый снапшот, не per-agent age);
  mismatch неустраним в executor'е (планер читает predicted, executor не меняет его ретроактивно).

#### EXEC-18 — spatial-hash tiebreaker (priority 15→skip)
- Детерминированный hash tiebreak вместо random. **Verdict: skip** — random_tie дал −1.9%;
  CPU-микрооптимизация не адресует корень; tied-агенты — крошечная доля решений.

#### EXEC-31 — inline predict_resolve в fixpoint (priority 28→skip)
- Сложить 2 traversal'а в 1. **Verdict: skip** — predict_resolve рекурсивен (не loop-friendly);
  ломает two-phase модель (fixpoint=cell-ordering, finalizer=geometry); MCP_SWEEP_CHECK timeout;
  корень — process_new_plan, не next_command overhead. Effort 7, risk 6.

---

### Отклонённые (нелегальны по правилам E-track или already-failed-catastrophic)

- **EXEC-21 — corridor-flow metering (map-gate).** `branch on map_type` → `max_passes=1` для
  коридоров. **Нелегально:** правила запрещают map_type-диспатч (один executor на все карты).
  Даже corridor-detection по observable — серая зона с risk=9.
- **EXEC-22 — open-map disable priority-sort (TFOG).** `if map_type==RANDOM: disable_sort`.
  **Нелегально:** тот же map-dispatch запрет. Идея логична (orz/bos регресс от priority-override),
  но реализация-как-написана запрещена.
- **EXEC-24 — warehouse aisle stagger (map-gate).** `On MapType::WAREHOUSE` probabilistic STOP.
  **Нелегально:** явный per-map dispatch + добавляет variance.
- **EXEC-26 — max_passes per-map config.** `LORR_EXECUTOR_MAX_PASSES_PER_MAP` маппинг топологии.
  **Нелегально:** per-map tuning прямо запрещён (адаптация только по observable params).
- **Мёртвые executor'ы (already-failed-catastrophic):** ROLLING/CHAIN_PUSH (chain-push −47..−50%),
  LOOKAHEAD (pErr=319), MICRO (pErr=128) — не воскрешать как базу.

> **Замечание по EXEC-22/EXEC-24:** интуиция верна (на open priority-override вредит, см.
> orz −69%). Легальная переформулировка — гейт по **observable density** (`num_agents/(rows·cols)`)
> или по `staged_left`-сигналу, БЕЗ чтения имени/типа карты. Это серая зона: agressivно
> избегать, любой такой гейт нужно явно обосновать «не map-dispatch» и проверить на 2+ топологиях.

---

## Как тестировать

- **E-track config (обязательно, иначе мерим P-track):**
  `--planners DEFAULT --schedulers DEFAULT --guidances DISABLE` + наш executor через
  `--executors PRIORITY_TPG` (или SMART). **НЕ** STEP-режим — там executor-policy не вызывается.
  Команда-шаблон (см. [`improve.md:660-671`](improve.md)):
  ```bash
  ./scripts/run_remote.sh --scenario-group all \
      --planners DEFAULT --schedulers DEFAULT --guidances DISABLE \
      --executors DEFAULT PRIORITY_TPG --steps 10000 --parallel 16
  ```
- **Threading по размеру карты** (сервер 96-ядерный): мелкие simple/tunel/dense →
  `--parallel 64 --threads 1`; крупные fulfill/iron → `--parallel 4 --threads 16`. **Не смешивать**
  мелкие и крупные в одном `--scenario`-списке — разными командами. При малом parallel*threads
  (compile-smoke) добавлять `--build-jobs 64`.
- **Ticks:** всегда **10000** (стандарт проекта, даже fulfill/eval; 25k не гонять).
- **Delay:** реальный `pDelay` из JSON, **НЕ `--delay disable`** (скрывает race с simulate_delay,
  ведёт к unfair throughput и eval-падениям).
- **Метрика:** `numTaskFinished` (источник истины — имя `logs/out/out_*.json` + CSV, не память).
- **Шум/вердикт:** порог сигнала >2.5% single-run ИЛИ среднее по **2** запускам (не 3-run median);
  явно сообщать разброс. maze/room ненадёжны (±7-14%).
- **Дисциплина флагов:** каждая новая фича — env-флаг **default-OFF** / reversible. Эффекты с
  map-split гейтить паттерном `*_RANDOM_ONLY` (но для E-track map-dispatch на путь карты запрещён —
  только observable-гейты).
- **Сборка/прогон — ТОЛЬКО через `run_remote.sh`.** Локальный cmake/make запрещён.
- **После каждого эксперимента:** строка в [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)
  (полный конфиг: planner+scheduler+executor+guidance+mode+карта+ticks+threading) + разбор в
  [`results.md`](results.md) (этот компонент).

---

## Сессия 2026-06-30 — GG/HM ablation + 10-executor screen (fulfill)

> Свод экспериментов сессии. Сырьё: `bench_results/{gg_etrack_ab,usehm_etrack,exec_screen_fulfill}_20260630/`;
> детальный разбор с командами — [`results.md`](results.md) §2026-06-30 (×3); baseline-строки в
> [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md). E-track-фрейм и оси — [`E-TRACK_HANDOFF.md`](E-TRACK_HANDOFF.md) §1/§5.

### A. GG (guidance) ENABLE vs DISABLE для PRIORITY_TPG — ❌ НЕГАТИВ, GG не нужен
**Вопрос (юзер):** нужен ли GraphGuidance нашему executor'у. **Механика (верифицировано по коду, НЕ комментарии):**
на E-track планер (stock TFOG) и scheduler (stock) GG **не читают вообще** (grep по `default_planner/` пуст;
наш bridge не активируется при `planner.type=DEFAULT`). GG влияет **ровно одним каналом** — executor
`PriorityTpgExecutor::initialize_policy` сам строит GG→Graph→HM (`init_from_shared_env`,
[`executor_priority_tpg_policy.cpp:758`](../../src/executor/executor_priority_tpg_policy.cpp)), а
`compute_priorities`→`distance_to_goal`→`get_hm().get()` (:214) при `use_hm_distance=true` даёт **GG-biased
priority-distance**. ENABLE → HM с warehouse-GG-весами (weighted-Dijkstra); DISABLE → plain-BFS. `get_hm()` —
статичный base-HM, НЕ congestion-DHM (DHM читает только планер). Подтверждено эмпирически: `executor.active.calls
=10000` на всех ячейках, `planner.active` пусто. **Легальность:** eval guidance НЕ форсит (нет в unmodifiable-
списке `Evaluation_Environment.md`); это наш компилируемый `config.hpp`-дефолт — в #42 был DISABLE, ENABLE легален.
**A/B (E-track-фрейм, p2, 2 чистых прогона):**

| | fulfill-A DISABLE | fulfill-A ENABLE | Δ_A | fulfill-B DISABLE | fulfill-B ENABLE | Δ_B |
|---|---:|---:|---:|---:|---:|---:|
| run2 | 3887 | 3780 | −2.75% | 14794 | 14645 | −1.01% |
| run3 | 4010 | 3904 | −2.64% | 14432 | 14311 | −0.84% |
| **AVG** | | | **−2.70%** | | | **−0.92%** |

Абсолюты шумят ±2.5-3.2% между прогонами (TFOG budget-bound), НО within-run Δ устойчива (знак воспроизвёлся).
run1 (p4) дал +1.79% A но был грязный (ENABLE-ячейки тяжелее по RAM → неравная нагрузка + **OOM на fulfill-B/ENABLE**,
RAM 193/193GB). **Вердикт: GG=ENABLE стабильно ухудшает PRIORITY_TPG; GG executor'у не нужен, DISABLE (#42)
правилен.** Причина: GG-bias искажает priority-distance (порядок по «traffic-lane», не по близости к цели).

### B. use_hm_distance Manhattan(0) vs HM(1) — HM лучше (1-run)
Продолжение A. E-track-фрейм, GG DISABLE, p2: fulfill-A Manhattan 3948 vs HM **4061** (−2.78%); fulfill-B 14561 vs
**14581** (−0.14%). **HM лучше Manhattan на fulfill-A, нейтрал fulfill-B.** Картина согласована: **plain-BFS HM
(= #42: GG DISABLE + use_hm=true) = оптимальная priority-distance** — и GG-bias, и огрубление до Manhattan хуже.
config.hpp:2372 заметка «Manhattan≈HM» (старый dev) на fulfill+E-track НЕ подтвердилась. **Итог HM-кампании:
используем HM, без GG. Дефолт #42 не трогаем.**

### C. Скрининг ВСЕХ 10 executor-типов на fulfill — PRIORITY_TPG доминирует
**Быстрый dev-фрейм** (юзер выбрал ради скорости: MSEPIBTX ~7мин/ячейка vs TFOG ~15): planner MSEPIBTX d3
mode=DEFAULT (executor активен) · scheduler TOPK_HUNGARIAN_GREEDY · GG ENABLE · `LORR_TEST_OVERRIDES=0` · 10k ·
real pDelay · p3×t16 (RAM 39GB — MSEPIBTX+GG ≪ TFOG). baseline = DEFAULT (starter).

| executor | fulfill-A | Δ vs DEFAULT | fulfill-B | Δ vs DEFAULT |
|---|---:|---:|---:|---:|
| **PRIORITY_TPG** | **7993** | **+10.4%** | **18002** | **+45.6%** |
| SMART_ADAPT | 7518 | +3.9% | 12549 | +1.5% |
| DEFAULT | 7239 | — | 12368 | — |
| SMART | 7237 | −0.0% | 12411 | +0.3% |
| SMART_BEST | 7103 | −1.9% | 12131 | −1.9% |
| SMART_CHAIN | 6804 | −6.0% | 12358 | −0.1% |
| ROLLING | 1552 | −78.6% | 8576 | −30.7% |
| CHAIN_PUSH | 1481 | −79.5% | 8643 | −30.1% |
| LOOKAHEAD / MICRO | crash (exit 85) | — | crash | — |

**Вердикт: PRIORITY_TPG — однозначно лучший executor на warehouse** (+10.4% A, +45.6% B над starter), с большим
отрывом. SMART_ADAPT слабый 2-й; SMART≈DEFAULT; SMART_BEST/SMART_CHAIN лёгкий минус; ROLLING/CHAIN_PUSH катастрофа
(chain-push×multi-step); LOOKAHEAD/MICRO крашат (assert 85). **Flagship-выбор подтверждён.** ⚠ dev-фрейм MSEPIBTX:
относительный порядок (PRIORITY_TPG≫прочие) надёжен, но абсолюты на E-track/TFOG другие (там PRIORITY_TPG проигрывает
competitor'ам на structured — `eval_competitor_analysis.md`); скрининг = фильтр кандидатов, не E-track-вердикт.

### Что это меняет для дальнейшего ресёрча
- **HM-канал закрыт:** используем plain-BFS HM (GG off, use_hm on). Не тратить итерации на GG/Manhattan для executor.
- **PRIORITY_TPG = подтверждённый flagship** → дальнейшие усилия в его улучшение (warehouse-flow gate, §Идеи TODO-1),
  не в смену executor-типа. SMART_ADAPT — единственный нетривиальный альт, но +3.9%/+1.5% ≪ PRIORITY_TPG.
- **dev↔eval разрыв жив:** PRIORITY_TPG +45% B на MSEPIBTX-dev, но проигрывает на eval-TFOG (structured) — главный
  epistemic gap (см. Открытые вопросы #1/#3).

---

## Открытые вопросы

1. **E-track sweep для PRIORITY_TPG с DEFAULT planner — ЧАСТИЧНО сделан (2026-06-30, fulfill-only).** На fulfill-A/B
   в E-track-фрейме PRIORITY_TPG померен (GG/HM ablation, см. §сессия выше). Полного sweep `DEFAULT planner +
   {DEFAULT, SMART, PRIORITY_TPG, +EXEC-02/03}` по ВСЕМ 11 картам всё ещё нет. 10-executor скрининг — на
   MSEPIBTX-dev (не TFOG). Submission #17 (6.108) был до delay-фиксов. **Остаточный gap:** executor-сравнение на
   TFOG-E-track по structured-картам (room/orz/bos/maze), где PRIORITY_TPG проигрывает.
2. **Закрывают ли EXEC-02+03 регресс orz/bos?** Регресс приписан priority-override, ломающему
   глобальный TFOG-flow — но часть может быть delay-reject'ами. Проверить раздельно.
3. **Что реально делает конкурент (+10.7%)?** Паттерн (dense-strong, open-weak) совпадает с
   PRIORITY_TPG. Гипотеза: chain-MCP/adaptive-window для dense. Reverse-engineering через ablation
   не делался.
4. **Можно ли легально извлечь TFOG-congestion-сигнал в executor?** Планер публикует heatmap?
   `bridge`-изменения unmodifiable — но если сигнал доступен через `env`, EXEC-22-интуицию можно
   реализовать observable-гейтом (density), не map-dispatch.
5. **`predicted_states` как обратная связь планеру (рычаг 2.4-2.5) не эксплуатирован.** Zero-predict
   провалился (−16..−33%), но это крайность. Есть ли середина — слегка-консервативный predicted для
   high-blocked агентов, чтобы планер перепланировал их раньше — без поломки coordination-foresight?
   (EXEC-14 — провальный частный случай; вопрос шире.)
6. **Корень `empty_staged` (45%) — атакуем ли мы его вообще?** Все Tier-1 идеи — про reject'ы и
   priority, НЕ про MCP-trim. EXEC-36/25/10 — единственные на process_new_plan-уровне, и все
   high-risk/uncertain. Возможно потолок E-track упирается именно в это, а не в next_command.
