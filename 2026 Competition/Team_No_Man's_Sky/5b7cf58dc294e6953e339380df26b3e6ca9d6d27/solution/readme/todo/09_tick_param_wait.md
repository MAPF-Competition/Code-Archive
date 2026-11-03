# 09 — Tick-резервация + параметризованный WAIT (EPIBTX3 / EPIBTX3_LNS)

> **СТАТУС: РЕАЛИЗОВАНО, РЕЗУЛЬТАТ ОТРИЦАТЕЛЬНЫЙ (PR #13, ветка `planning-14/tick-param-wait`).**
> EPIBTX_TICK −19%, EPIBTX_TICK_LNS −33%, EPIBTX3/param-wait −66..−98% на dense vs флагман.
> Per-tick резервация мертва для dense throughput (step-EPIBTX near-optimal; tick-edge только на
> чистом bottleneck, не окупает rand-проигрыш). Код default-off, оставлен как negative-reference.
> Память: `project_tick_reservation_dead`. **Разобраться ПОЧЕМУ (DEBUG-трейс) →** [10](10_tick_why_bad_logging.md).

**Цель.** Более качественная система перебора операций и резерваций: перейти от
резервации **по шагам** (op-depth) к резервации **по тикам**, и сделать действие
**WAIT параметрическим по длительности** — агент сам перебирает, *сколько* тиков
он стоит и *где* в последовательности ходов вставлена пауза. Это расширяет
пространство перебора, но должно поднять throughput (тоньше временна́я
координация на узких местах → поточное движение в РАЗНЫЕ тики вместо блокировки
всего окна).

Сделать для **EPIBTX (depth 3)** и **EPIBTX_LNS (depth 3)** — две вариации
(базовый solver + LNS-обёртка поверх).

**Критерий успеха:** `EPIBTX3 > EPIBTX` И `EPIBTX3_LNS > EPIBTX_LNS` по `finished`
(вне шума) на dense-группе. Tick+param-wait — ведущая гипотеза, но цель шире —
качественный планер ЛЮБЫМИ средствами внутри планера (рекурсия, логика перебора,
consider/accept, seed, параметры). **Только планер** — scheduler/executor/guidance
не трогать (замер при одинаковых не-планерных осях).

---

## Суть идеи (формулировка юзера)

Операция — последовательность примитивов (ходы + ожидания). Длительность каждого
**хода** фиксирована (`action_cost` тиков, агент «дожимает до талого»), а **WAIT
параметризуется числом тиков**:

- Операция `C W F` (move `C`, затем wait, затем move `F`): агент сначала ПОЛНОСТЬЮ
  доводит `C` (Δ тиков), затем **стоит k тиков** (`k` перебирается: 1, 2, … до cap —
  столько, чтобы успеть сделать остальное и пропустить других), затем ПОЛНОСТЬЮ
  дожимает `F`, оставшиеся тики горизонта просто стоит.
- Операция `C F W` (move `C`, затем move `F`, потом wait): после `C` СРАЗУ `F`
  (без паузы), wait — в конце.

Т.е. WAIT — это «сколько именно стоим», а его **позиция** в последовательности и
**длительность** — оси перебора. Усложняет enumeration, но даёт более качественные
планы.

---

## Что УЖЕ есть (prior-art — НЕ переделывать, брать за старт)

- **`ActionType`** = `{FORWARD, ROTATE, COUNTER_ROTATE, WAIT}`
  ([`environment/action_model.hpp:9`](../../src/environment/action_model.hpp)),
  `ACTIONS_NUM = 4`. Ходы (FORWARD/ROTATE/COUNTER_ROTATE) занимают `action_cost`
  тиков; WAIT — стоянка.
- **`EPIBTX_TICK`** ([`planner/epibtx_tick/epibtx_tick.{hpp,cpp}`](../../src/planner/epibtx_tick/epibtx_tick.hpp))
  — УЖЕ реализует per-tick резервацию: `used_pos[node][tick]` / `used_edge[edge][tick]`,
  `tick ∈ [0, depth × action_cost − 1]`. Семантика per primitive (Δ=action_cost):
  - `F` (prev→next): vertex `prev` на тиках `[base, base+Δ-2]`, vertex `next` на
    `base+Δ-1`, 6 forward_edges на `base+Δ-1` (момент перехода). Частный случай Δ=1.
  - `R`/`C`/`W`: vertex `prev` на тиках `[base, base+Δ-1]` (стоит весь action).
  - Δ выводится из `robots[*].primitive_duration` (max), как в EPIBT2.
  - ⚠ В EPIBTX_TICK длительность примитивов **ФИКСИРОВАНА** (W = ровно Δ тиков).
    **Новизна задачи 09 — переменная длительность WAIT** (k ∈ [0, cap]).
- Базовая модель резерваций EPIBTX (по шагам) и `get_used`/`add_path`/`remove_path`
  — [`planner/epibtx/epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp); op-pool —
  [`planner/epibt/operations.hpp`](../../src/planner/epibt/operations.hpp).
- **`EPIBTX_LNS : public EPIBTX`** ([`epibtx_lns/epibtx_lns.cpp:297`](../../src/planner/epibtx_lns/epibtx_lns.cpp))
  — `solve()` зовёт базовый `EPIBTX::solve()` (initial), затем LNS-свипы. Tick-вариант
  LNS наследует tick-вариант EPIBTX тем же приёмом.

## Что НОВОГО реализовать (ядро задачи)

1. **Переменная длительность WAIT** в enumeration: вместо одного W-примитива
   фиксированной длины — семейство `W(k)`, `k ∈ [0, wait_cap]` тиков. Перебор
   ходит и по **позиции** wait в последовательности (CWF vs CFW), и по **k**.
2. **Tick-reservation поверх этого** (старт — EPIBTX_TICK): резервировать
   vertex/edge по фактическим тикам, с учётом сдвига от вставленных wait'ов
   (`base` следующего хода += k). Поточное прохождение bottleneck в разные тики =
   нет ложного конфликта окна.
3. **Развилка перебора ходов** (todo [01 §5](01_what_to_try.md)): (a) поверх
   старого op-pool (расширить алфавит на `W(k)` / journaling позиций wait), либо
   (b) A\*-перебор пути в per-tick reservation-таблице (гибче, не ограничен
   фиксированным op-pool). Начать с (a) как меньшего шага от EPIBTX_TICK.
4. **Pruning** — wait-cap и отсечения, иначе ветвление взрывается
   (`моды × позиции × k`). Параметры: `LORR_EPIBTX_TICK_WAIT_CAP`, и т.п.

## Дизайн / инварианты

- Под флагом, **default-off, reversible** (`LORR_*`), как принято в проекте.
- **Корректность ПЕРВЫМ делом:** при `wait_cap=0` (вырожденно) tick-param-wait
  обязан давать тот же `finished` / детерминированную траекторию, что текущий
  step-EPIBTX на детерминир. simple/maze-A/B+room-A/B+rand — расхождение = баг.
- Единый диспатч планеров (см. `feedback_unified_planner_dispatch`): новая
  вариация вызывается во всех PlannerMode через общий код, без копипасты per-mode.
- Реюз: НЕ плодить дубликат EPIBTX_TICK — расширять его (или режим внутри него),
  а не форк целиком.

## План реализации (фазы)

1. **Построить `EPIBTX_TICK_LNS`** — его НЕТ (есть только `MSEPIBTX_TICK_LNS`).
   LNS-обёртка над существующим `EPIBTX_TICK` по паттерну `EPIBTX_LNS : public
   EPIBTX` ([`epibtx_lns/epibtx_lns.hpp`](../../src/planner/epibtx_lns/epibtx_lns.hpp)):
   первичный solve() + LNS-свипы над tick-резервацией до end_time. Добавить в
   `PlannerType` + диспатч + `--planners` в `benchmark.py`.
2. **Baseline-сравнение 4 планеров** на dense-группе: `EPIBTX`, `EPIBTX_LNS`,
   `EPIBTX_TICK` (фикс-wait), `EPIBTX_TICK_LNS` — где tick-резервация (фикс) уже
   бьёт step-резервацию (особенно tunnel-bottleneck).
3. **Построить `EPIBTX3` / `EPIBTX3_LNS`** = param-wait варианты (W(k), §«Что нового»
   выше), расширяя EPIBTX_TICK. `EPIBTX3` отличается от `EPIBTX_TICK` именно
   переменной длиной WAIT в enumeration.
4. **Сравнение 6 планеров** на dense + bottleneck-карты → выигрыш param-wait.

## Тест-протокол (через run_remote.sh)

- **dense-группа** (юзер зафиксировал) = **simple + tunnel + maze + room + rand**
  (`DENSE_MAP_SCENARIOS`), **10000 steps**, **`--parallel 64 --threads 1`**, реальный
  pDelay, `PULL_JSON=0`. Главная цель внутри dense — **tunnel** (bottleneck), где
  поточность по тикам должна выигрывать.
- Крупные fulfill/iron/orz — ОТДЕЛЬНОЙ командой (`--parallel 1/4 --threads 16`), НЕ
  смешивать с dense.
- Baseline step-EPIBTX d3 (память `project_epibtx_tick_reservation`): simple 812 /
  tunel 4189 / dense 51491 — сверять, что вариант не регрессит.
- Метрика — только `finished` (one-step score — лжец). Вывод «лучше» только вне
  шума (правила шума в [01_what_to_try.md](01_what_to_try.md)).
- Baseline-строку + вывод писать в [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)
  и [`planners/results.md`](../planners/results.md).

**Связанное:** [`01_what_to_try.md`](01_what_to_try.md) §5 (per-tick + A\*-развилка),
память `project_epibtx_tick_reservation`, `project_epibtx_lns_improvement_campaign`;
prior-art `planner/epibtx_tick/`.
