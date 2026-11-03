# improve_fulfill — план атаки на warehouse (fulfill-A/B/C)

> **Создан 2026-05-09** на основе сабмита #19 PMSEPIBTX_LNS+PRIORITY_TPG+TOPK_HUN
> (`28306b3`, total 6.627). Карта `warehouse_long_corridor_large.map` (140×500),
> длинные горизонтальные коридоры между шкафами 12-wide × ~12-deep, шаг шкафов
> ≈ 13 cells. Это **структурный** план — почему cap ~25k vs соперник ~67k и что
> делать. Параметры/файлы сверены с `kDefaults` и `config.cpp::build_from_env`.
>
> ⚠️ **Историческая база.** Цифры/sweep'ы ниже сняты на сабмите #19 (MSEPIBTX(3)),
> когда flagship был MSEPIBTX-семейства. **Текущий flagship — `EPIBTX(3)` в режиме
> `PlannerMode::STEP`** (`kDefaults` в config.hpp); «submission MSEPIBTX(3)» в
> таблицах REPORT — это baseline той эпохи, а не нынешний default. Идеи по
> scheduler/executor/guidance переносимы; planner-секцию D читать с поправкой
> на смену семейства.

## ✅ НОВЫЙ РЫЧАГ: BACKGROUND scheduler + reassign (2026-06-09)

Scheduler-side прорыв (не planner): `LORR_SCHEDULER_MODE=BACKGROUND
LORR_SCHEDULER_REASSIGN=1 LORR_SCHEDULER_BG_REASSIGN_GUARD=6
LORR_SCHEDULER_REASSIGN_CAP=3000`. Bench 10k steps, **threads 8**, vs DEFAULT scheduler:

| map | DEFAULT | BG+reassign | прирост |
|---|---:|---:|---:|
| fulfill-A 10k | 9812 | **16176** | **+64.9%** |
| fulfill-B 5k | 18281 | **23549** | **+28.8%** |

На складе reassign = агент едет к БЛИЖНЕЙ задаче (пока не дошёл до первого waypoint'а) →
меньше travel → выше throughput. Открывается только в BACKGROUND-режиме (синхронно reassign
коллапсирует от budget-блоута). **reassign_cap критичен:** без него fulfill-A коллапс −80%
(воркер на 10k свободных не успевает — `rdp=995ms` упор в бюджет). Всё default-off (флагман
байт-идентичен). Детали — [`scheduler/improve.md`](scheduler/improve.md) §E,
[`scheduler/loop/HANDOFF.md`](scheduler/loop/HANDOFF.md) §3. Это **scheduler-направление**,
ортогонально planner/guidance ниже — можно совмещать. Осталось проверить fulfill-C.

## Источник цифр

| Map | Агенты | action | budget ms | Sim | Наш best (sub) | Соперник | Gap |
|-----|-------:|-------:|----------:|----:|---------------:|---------:|----:|
| fulfill-A | 10 000 | 5  | 5000 | 30 000 | 11 060 (#1 DEFAULT, ★) → 9 275 (#19) | 18 576 / 0.999 | **2.0×** |
| fulfill-B |  5 000 | 3  |  900 | 20 000 | 24 868 (#17 ★) → 15 922 (#19) | **67 194 / 1.000** | **2.7–4.2×** |
| fulfill-C | 10 000 | 10 | 3000 | 25 000 |  9 400 (#19 ★) | 16 864 / 0.992 | **1.8×** |

Соперник доминирует на warehouse во всех трёх режимах (tight budget B, щедрый
A, длинный action C). На fulfill-B max_global вырос **+40%** между #18 и #19
(48 084 → 67 181) — кто-то на лидерборде сделал крупный рывок именно на этой
семье карт.

## TL;DR

1. **Cap ~25k tasks на fulfill-B — структурный потолок MSEPIBTX-семейства.** Не
   tuning. Основная причина — per-action reservation `used_pos[node][depth]` в
   MSEPIBTX блокирует «паровозиков» (см. [todo.md §«Известные проблемы EPIBTX-
   семейства»](todo.md)). На длинных горизонтальных коридорах warehouse это
   доминантный паттерн → уверенный прирост даст переход на per-tick reservation
   как в EPIBTX_TICK (+12–16% standalone).
2. **Низковисящие плоды по scheduler/executor (часы):** sweep `TOPK_HUNGARIAN_K`,
   `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT`, `LORR_PRIORITY_TPG_CHAIN_BONUS` (никогда
   не sweep'ался — default 0), `LORR_PRIORITY_TPG_RANDOM_TIE`. Ожидание +3–10%
   на fulfill-B без риска.
3. **Низковисящие плоды по guidance (день):** вынести `set_warehouse()`
   constexpr (90/20, 6 секций) в `GuidanceConfig.warehouse_*` + LORR_* env, и
   sweep'нуть. Дополнительно — попробовать highway-pattern (one-way пары
   соседних коридоров).
4. **Структурные направления (недели):** per-tick MSEPIBTX (см. §D2), shared
   smart_dist_dp в PMSEPIBTX_LNS (~150–200ms экономия на init), GGO-style
   offline-оптимизированный guidance graph, Flow-based scheduler через MCMF
   ([arXiv:2508.05890](https://arxiv.org/html/2508.05890v1)).

---

## Что мы уже знаем (REPORT sweep на fulfill-B 2026-05-09)

24 ячейки `planner × scheduler × executor` на fulfill-B (5000 агентов, 10000
шагов, threads=30) — историческая выгрузка (REPORT.md удалён, цифры ниже). Главные строки:

### Planner sweep (с TOPK_HUN + PRIORITY_TPG + GG=ENABLE)

| ID | Planner | finished | Δ% к sub MSEPIBTX(3) |
|---|---|---:|---:|
| 13 | **PMSEPIBTX_LNS(3)** ⭐ | **24 603** | **+52.95%** |
| 12 | MSEPIBTX_LNS3(3) (per-step + post-solve K=2) | 24 419 | +51.81% |
| 10 | MSEPIBTX_LNS(3) (single-thread per-step LNS) | 23 099 | +43.60% |
| 17 | EPIBTX_TICK + micro=ENABLE (без inheritance) | 17 534 | +9.01% |
| 09 | TFOG_EPIBTX(3) standalone | 17 193 | +6.89% |
| 23 | MSEPIBTX(3) + **HUNGARIAN_GREEDY** (без TOPK) | 16 963 | +5.46% |
| 01 | **submission MSEPIBTX(3)** | 16 085 | — |
| 18 | EPIBTX_TICK_MICRO + micro=ENABLE (с inheritance) | 13 565 | **−15.67%** ⚠ |
| 24 | MSEPIBTX(3) + LNS scheduler | 15 324 | −4.73% |
| 05 | PEPIBTX_LNS(3) — баг constructor-в-loop | 709 | **−95.59%** ⚠ |
| 15 | PMSEPIBTX_LNS7(3) — баг cross-thread sync | 492 | **−96.94%** ⚠ |

### Executor sweep (на MSEPIBTX(3) + TOPK_HUN)

| ID | Executor | finished | Δ% |
|---|---|---:|---:|
| 01 | **PRIORITY_TPG** | 16 085 | — |
| 19 | DEFAULT | 11 227 | −30.20% |
| 20 | SMART_BEST | 11 045 | −31.33% |
| 21 | ROLLING | 7 456 | **−53.65%** |

### Scheduler sweep (на MSEPIBTX(3) + PRIORITY_TPG)

| ID | Scheduler | finished | Δ% |
|---|---|---:|---:|
| 01 | TOPK_HUNGARIAN_GREEDY (sw=5, k=100, thr=2000) | 16 085 | — |
| 22 | GREEDY | 16 418 | +2.07% |
| 23 | **HUNGARIAN_GREEDY** (sw=3, thr=300) | **16 963** | **+5.46%** |
| 24 | LNS | 15 324 | −4.73% |

**Ключевые выводы из REPORT:**

- На fulfill-B текущий `TOPK_HUN k=100` слабее `HUNGARIAN_GREEDY` на +5.5%.
  Гипотеза: union top-100 ужимает M' слишком тесно (или `source_weight=5` для
  warehouse слишком резок — `HUNGARIAN_GREEDY` default sw=3).
- `PRIORITY_TPG` — однозначный лидер по executor'у на fulfill-B
  (+30..44% к альтернативам). Удерживать.
- LNS-надстройка на planner даёт +44–53% (использует весь 900ms budget vs
  164ms у submission'a без LNS).
- Cap `PMSEPIBTX_LNS(3) ≈ MSEPIBTX_LNS3(3) ≈ 24.6k` — мы в **локальном плато
  LNS** на fulfill-B (два разных метода LNS дают одинаковый результат). Это
  сигнал, что дальнейший LNS-tuning даст доли процента — нужны структурные
  изменения.

---

## A. Что точно НЕ работает (избегать)

| Гипотеза | Источник | Подробности |
|---|---|---|
| `PEPIBTX_LNS(3)` на fulfill-B | REPORT id=05 | 709 tasks, 1257 planner_errors, dead_tick_frac=0.60. Constructor-в-while-loop = thrashing аллокатора. См. `solution/src/planner/pepibtx/pepibtx_lns.cpp:38-51` |
| `PMSEPIBTX_LNS7(3)` на fulfill-B | REPORT id=15 | 492 tasks, 678 planner_errors, plan_ms=1136 (превышает 900ms budget). Per-step cross-thread sync = 870MB memcpy/step |
| `EPIBTX_TICK_MICRO` с inheritance на fulfill-B | REPORT id=18 | −22.6% к id=17 (без inheritance). `cur_score >= old_score - 1e-6` принимает swap'ы с равным score, ломает локально-оптимальные пути. Stuck%=40 vs 2.8 |
| `LNS scheduler` на fulfill-B | REPORT id=24 | −4.73% (15324 vs 16085). Overhead 30 потоков на N=15 свободных роботов overkill, дороже sched ms (21.4 vs 13.2) |
| `ROLLING` executor | REPORT id=21 | −53.65% — катастрофа. Не подходит для multi-agent с конфликтами |
| Cross-thread sync без параллельного copy в portfolio | code review | Не повторять PMSEPIBTX_LNS7 паттерн в новых вариантах |
| Warm-start между планингами в LNS scheduler | MSEPIBTX-брейнсторм (idea I/J) | Закрыто пользователем 2026-05-03 |
| Большой `pair_top_k` в EPIBTX2 | config.hpp (`EpibtConfig.pair_top_k`) | k=8 — плато; больше комбинаций ≠ лучше |

---

## B. Идеи по scheduler

> Все env-переменные сверены с
> [`solution/src/utils/config.cpp::build_from_env`](../src/utils/config.cpp).

### B1. Sweep `TOPK_HUNGARIAN_K` и `SOURCE_WEIGHT` на fulfill-B/C

**Гипотеза:** k=100 для 5000 свободных роботов на warehouse — тесно. REPORT
показал, что `HUNGARIAN_GREEDY (sw=3)` обгоняет TOPK на 5.5%; возможно дело
именно в `source_weight`. На warehouse исторически w=1..2 лучше (см. submission
#3 ★ best на fulfill-B w=1, и `kDefaults.scheduler.greedy.source_weight` в config.hpp).

**Команда:**
```bash
for k in 50 100 200 500 1000; do
  for sw in 1 2 3 5; do
    LORR_TOPK_HUNGARIAN_K=$k LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=$sw \
      ./scripts/run_remote.sh --scenarios fulfill-B fulfill-C --steps 5000 --threads 30
  done
done
```

**Файл:** [`solution/src/utils/config.hpp`](../src/utils/config.hpp) (`kDefaults.scheduler.topk_hungarian_greedy`).
**Effort:** часы. **Ожидание:** +3..+10% на warehouse.
**Риск регрессии:** проверить на 8 base-картах (rand-A, room-A/B, maze-A/B
особенно — sw=1 может ломать closed-сценарии).

### B2. Sweep `HUNGARIAN_GREEDY_THRESHOLD` и `SOURCE_WEIGHT`

REPORT id=23 показал HUNGARIAN_GREEDY дефолтно (sw=3, thr=300) на fulfill-B
лучше TOPK. Но при N=5000 free agents `n>>threshold=300`, значит фактически
работает `solve_greedy_heap` с другим весом. Sweep:

- `LORR_HUNGARIAN_GREEDY_THRESHOLD ∈ {300, 700, 1500, 3000}` — реальный
  Hungarian на fulfill-B физически невозможен (O(N²·M)≈1.25·10¹¹ за 900ms),
  но threshold выше 2000 не имеет смысла без приближённого Hungarian.
- `LORR_HUNGARIAN_GREEDY_SOURCE_WEIGHT ∈ {1, 2, 3, 5}` — основная переменная.
- `LORR_HUNGARIAN_GREEDY_STABILITY_BONUS ∈ {0, 1000, 10000, 100000}` —
  дефолт 0, sweep отметил «не помогает», но на warehouse не проверено.

**Файл:** [`solution/src/utils/config.hpp`](../src/utils/config.hpp) (`kDefaults.scheduler.hungarian_greedy`).
**Effort:** часы. **Ожидание:** подтвердить REPORT-цифры и найти точную причину.

### B3. Прогнать `MULTI_GREEDY` × `CONGESTION_GREEDY` × `SSP_GREEDY` на fulfill

Никогда не сабмитились на сервере (только локальные sweep'ы на 8 base-картах,
не warehouse). Список:

- `MULTI_GREEDY (qd=2, sw=1..3)` — queue lookahead. После dropoff робот часто
  оказывается в одном dock-кластере → следующий task в той же зоне.
  Файл [`solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp`](../src/scheduler/greedy/multi_task_greedy_scheduler.cpp).
  Env: `LORR_MULTI_GREEDY_QUEUE_DEPTH`, `LORR_MULTI_GREEDY_SOURCE_WEIGHT`.
- `CONGESTION_GREEDY (zone={8,16,32}, weight={2,4,8,16}, sw={1,2,3})` —
  zone-aware penalty. На длинных коридорах должна давать прирост.
  Файл [`solution/src/scheduler/greedy/congestion_greedy_scheduler.cpp`](../src/scheduler/greedy/congestion_greedy_scheduler.cpp).
  ⚠ `path_zones_between` использует прямую интерполяцию между waypoints,
  игнорируя obstacles (см. lines 50-88) — на warehouse это аппрокс,
  возможно стоит заменить на A*-based projection.
- `SSP_GREEDY` — successive shortest path, computationally expensive,
  вероятно не влезет в 900ms на N=5000.

**Effort:** часы (sweep). **Ожидание:** +1..+5% (untested на warehouse).

### B4. Sweep на fulfill-A/C с щедрым budget

На fulfill-A budget=5000ms — anytime LNS scheduler должен обогнать TOPK.
REPORT охватывает только fulfill-B; нужен повторный sweep на A/C:

```bash
./scripts/run_remote.sh --scenarios fulfill-A fulfill-C \
  --schedulers TOPK_HUNGARIAN_GREEDY HUNGARIAN_GREEDY MULTI_GREEDY \
               CONGESTION_GREEDY LNS \
  --planners "PMSEPIBTX_LNS(3) MSEPIBTX_LNS3(3)" \
  --executors PRIORITY_TPG --steps 10000 --threads 30
```

**Effort:** день sweep. **Ожидание:** на fulfill-A LNS scheduler может дать
+2..+5% (был эффективен на щедром budget по historic data).

### B5. Persistent task assignment / stability bonus в TOPK_HUN

В `TOPK_HUNGARIAN_GREEDY` `stability_bonus`-механизма НЕТ
([topk_hungarian_greedy_scheduler.cpp:367-374](../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:367)):
cost = просто `d`. Если робот в середине длинного коридора получает
переключение task'а, он разворачивается = двойной detour. В
`HUNGARIAN_GREEDY` бонус есть, но default 0.

**Действие:** добавить `stability_bonus` в `TopkHungarianGreedyConfig` и
прогнать sweep с {0, 10⁴, 10⁵, 10⁶} на fulfill-A/B.

**Effort:** ~50 строк кода + sweep. **Ожидание:** +1..+3% (untested).

### B6. ★ Структурная: Flow-based scheduler через MCMF

**Источник:** [Flow-Based Task Assignment for Online MAPD,
arXiv:2508.05890 (Aug 2025)](https://arxiv.org/html/2508.05890v1). Заменить
sparse Hungarian на minimum-cost flow на сетке (cells = nodes,
source→agents→tasks→sink), пересчёт раз в k=10 шагов. Complexity O(|V|²
log²|V|) против O(|V|³) у Hungarian. **Scales to 20K agents + 30K tasks за
1 сек.** На Sortation Large 4K agents +3.32% throughput vs greedy, на 20K
+15.91%. Guide paths извлекаются автоматически — warm-start для PIBT.

**Effort:** недели (новый scheduler-класс с MCMF). **Ожидание:** +5..+15% на
fulfill-A/C (>=2K agents). Перспективная замена для всей семьи warehouse-карт.

### B7. ★ Структурная: GRAND-style global guidance + локальные matchings

**Источник:** [GRAND, arXiv:2512.03194 (Dec 2025, MIT)](https://arxiv.org/abs/2512.03194).
GNN-policy на агрегированном warehouse-графе + optimal-transport rebalancing
+ локальные small assignments. **+10% throughput над LoRR-2024 winner на
warehouse benchmarks LRR до 500 агентов.** Архитектурно сложнее, но даёт
честный прирост над state-of-the-art.

**Effort:** недели-месяцы. Для проверки — сначала простой rebalancing через
OT без GNN.

---

## C. Идеи по executor

### C1. ★ `LORR_PRIORITY_TPG_CHAIN_BONUS` sweep — никогда не пробовался

**Default 0** ([`config.hpp` `kDefaults.executor.priority_tpg.chain_bonus`](../src/utils/config.hpp)). На длинных
warehouse-коридорах группы агентов должны двигаться поездом, а chain_bonus
в `priority_tpg_executor::compute_priorities`
([executor_priority_tpg_policy.cpp:134-147](../src/executor/executor_priority_tpg_policy.cpp:134))
ровно для этого. Но **никогда не sweep'ался**.

**Команда:**
```bash
for cb in 50 100 200 500 1000; do
  LORR_PRIORITY_TPG_CHAIN_BONUS=$cb ./scripts/run_remote.sh \
    --scenarios fulfill-A fulfill-B fulfill-C --steps 5000
done
```

**Effort:** тривиальный. **Ожидание:** +1..+5% на fulfill (untested).
**Риск:** проверить на closed-картах (room/maze) — chain_bonus может ломать
тонкие swap'ы.

### C2. `LORR_PRIORITY_TPG_RANDOM_TIE=true`

**Default false** ([`config.hpp` `kDefaults.executor.priority_tpg.random_tie_break`](../src/utils/config.hpp)). На
длинных коридорах с близкими/равными priority id-tie-break создаёт
детерминистичный pile-up в одних и тех же местах. Random tie разбивает
симметрию.

**Effort:** одна env-переменная. **Ожидание:** +0.5..+2% (untested).
**Риск:** нестабильность score между запусками — нужно 3-run median.

### C3. Sweep `LORR_PRIORITY_TPG_DIST_WEIGHT × STAGED_WEIGHT × DELAY_WEIGHT`

Текущие 100/1/50/10 — «эмпирические дефолты, нуждаются в sweep'е» (комментарий
в [`config.hpp` `kDefaults.executor.priority_tpg`](../src/utils/config.hpp)). На warehouse goal_dist
большая (до ~600), `staged_weight=1` практически не виден на фоне
`dist_weight*dist=20000`. Гипотеза: `staged_weight=50, dist_weight=10` даст
больше веса агентам с длинным запланированным маршрутом.

**Effort:** sweep. **Ожидание:** +1..+3% (untested).

### C4. Разобраться с `[Invalid Actions]` warning

Warning приходит на fulfill-A/B/C под submission #19. Источник —
`Simulator.cpp::validate_actions_with_delay`. На E-track он может
дисквалифицировать часть actions. На P-track (наш случай) — индикатор, что
executor генерирует actions, отвергаемые ActionModel'ем.

**Действие:** `LORR_OUT_JSON=1` → `out.json["errors"]` per-tick на fulfill-B,
посчитать reject rate, понять тип reject'а
([`src/ActionModel.cpp:780`](../../src/ActionModel.cpp:780)). Если основной
тип — continuous-overlap collision, нужен sweep-overlap check в
`process_new_plan`.

**Note из todo.md §7:** на rand-D reject rate 1.68% даёт ≤1% throughput.
Скорее всего фикс не даст большого выигрыша, но **подтвердить** это на
fulfill-B стоит.

**Effort:** день анализа. **Ожидание:** ≤1% (на основе rand-D данных).

---

## D. Идеи по planner

### D1. Сменить flagship на `MSEPIBTX_LNS3(3)`

**Источник:** REPORT id=12 показал MSEPIBTX_LNS3 = 24 419 (≈ tie с
PMSEPIBTX_LNS = 24 603, разница 0.75% в noise range). MSEPIBTX_LNS3 проще
(per-step + post-solve K=2, single-thread), не имеет thread overhead, но
используется единственная solve()-цепочка вместо 30 параллельных.

**Перед сменой submission:** прогнать 3-run × 8 сценариев, особенно проверить
**iron** (#12 PMSEPIBTX_LNS = 0 tasks, #19 = 0 — это блокер MSEPIBTX-семейства
на 10K agents, см. submission.md). Если MSEPIBTX_LNS3 на iron тоже падает —
параллельно нужен iron-fix.

**Effort:** изменение одной строки в `kDefaults` + тест. **Ожидание:**
сравнимо с PMSEPIBTX_LNS на fulfill-B, возможно лучше на orz (где
parallel-portfolio регрессировал #19 vs #18: 5299 → 3054).

### D2. ★ Структурная: per-tick reservation в MSEPIBTX

**Источник:** [`solution/readme/todo.md` §«Известные проблемы EPIBTX-семейства»](todo.md#L341-L385).

Текущий `MSEPIBTX::add_path/get_used`
([`msepibtx.cpp:198-260`](../src/planner/msepibtx/msepibtx.cpp:198)) бронирует
по `used_pos[pos][step]` где `step` — индекс макро-action. Робот A с F (X→Y)
и Робот B сзади с F (Z→X) оба претендуют на X в один step → второй
отвергается. Колонна агентов невозможна. На fulfill-B (action_cost=3) это
доминантный паттерн в коридоре.

`EPIBTX_TICK::for_each_reservation`
([`epibtx_tick.cpp:119-174`](../src/planner/epibtx_tick/epibtx_tick.cpp:119))
бронирует по `used_pos[pos][tick]` где tick ∈ [0, horizon×action_cost).
Колонна разрешена. Standalone +12–16% к EPIBTX, но в submission используется
MSEPIBTX (multi-step, до 4 actions вперёд) — где tick-режим не применён.

**Действие:** перенести модель `for_each_reservation` в MSEPIBTX:
- `used_pos[pos][tick]` где tick ∈ [0, min_plan_steps×action_cost +
  op_len×action_cost). Размер растёт в `action_cost=3` раза, но абсолютно
  скромный (`70k × 21 × 4B ≈ 6 MB`).
- F-action длительностью Δ резервирует prev на `[base, base+Δ-2]`, next на
  `base+Δ-1`, edges на `base+Δ-1`. R/C/W — prev на `[base, base+Δ-1]`.
- На step≥1 base сдвигается на `step × action_cost`.

**Файлы:** [`msepibtx.cpp:198-313`](../src/planner/msepibtx/msepibtx.cpp:198)
(add/remove), `:633-788` (tail-phase, нужны новые ASSERT-инварианты),
`:434-440` (init), `:148-171` (комменты в .hpp). Env:
`LORR_MSEPIBTX_TICK_RESERVATION` (default 0).

**Effort:** High (недели + аккуратное тестирование). **Ожидание:** аналог
EPIBTX_TICK прироста +12–16%, но поверх PMSEPIBTX_LNS=24 603, итого
**~28k** tasks на fulfill-B. Возможно больше — multi-step horizon
с правильной моделью открывает паттерны, недоступные одношаговому
EPIBTX_TICK.

### D3. Shared smart_dist_dp / robot_desires в `PMSEPIBTX_LNS`

**Найдено в коде:** в `pmsepibtx_lns.cpp:43-59` 30 потоков параллельно делают
одинаковый init (smart_dist_dp.resize(5000, vector(17)) +
robot_desires + init_seed_desires). У `EPIBTX_TICK` есть готовый
shared-init constructor
([`epibtx_tick.cpp:581-598`](../src/planner/epibtx_tick/epibtx_tick.cpp:581)),
у `MSEPIBTX_LNS` — нет.

**Действие:** новый ctor `MSEPIBTX_LNS(..., const SharedSmartDist&,
const SharedRobotDesires&)`, главный поток строит один раз; 30 потоков
читают по `const &`.

**Файлы:** [`msepibtx.cpp:474-562`](../src/planner/msepibtx/msepibtx.cpp:474)
(новый ctor), `msepibtx_lns.cpp:137-141`, `pmsepibtx_lns.cpp:38-59`. Env:
`LORR_PMSEPIBTX_SHARED_INIT` (default 1).

**Effort:** Medium (~150 строк рефакторинга). **Ожидание:** ~150–200ms
экономии на старте, ~+1500–3000 LNS-итераций per planner-call. Прирост на
throughput нужно измерить, но это «бесплатное» ускорение без рисков.

### D4. Adaptive `min_plan_steps` через env-cap

Bridge ([`shared_env_bridge.cpp:3862-3866`](../src/bridge/shared_env_bridge.cpp:3862))
считает `min_plan_steps = ceil(comm_time / (action_time × action_cost)) + 1`.
Для fulfill-B → 4 шага = 12 тиков.

**Гипотеза:** на warehouse с длинными коридорами **более широкий horizon
`min_plan_steps=6` (= 18 тиков)** даст больше материала для LNS. Для других
карт оставить calc-based.

**Действие:** новое поле `EpibtConfig.plan_steps_override` (0 = default,
>0 = override). Env `LORR_MSEPIBTX_PLAN_STEPS=6`. Применять только когда
установлен — не диспатч по карте, а универсальный override.

**Файлы:** [`config.hpp` `struct EpibtConfig`](../src/utils/config.hpp),
`shared_env_bridge.cpp:3862-3866`.
**Effort:** Low. **Ожидание:** sweep `{3,4,5,6,8}` на fulfill-B, может быть
±5% (untested). **Note:** PRIORITY_TPG executor использует только первую
колонку для FORWARD-actions
([`executor_priority_tpg_policy.cpp:655-664`](../src/executor/executor_priority_tpg_policy.cpp:655)),
большинство WAIT-шагов планнера отбрасываются. Гипотетически глубокий horizon
(>4) почти бесполезен для PRIORITY_TPG — но это надо проверить.

### D5. Sweep `LORR_LNS_*` параметров MSEPIBTX_LNS3

Особый интерес:
- `LORR_LNS3_K` — neighborhood size в post-solve. Default K=2
  ([`msepibtx_lns3.cpp:42`](../src/planner/msepibtx/msepibtx_lns3.cpp:42)).
  На warehouse K=4–6 может быть optimum — больше успешных multi-agent
  rearrangement, но дороже rollback.
- `LORR_LNS3_PICK ∈ {UNIFORM, WORST}` — WORST реализован
  ([`msepibtx_lns3.cpp:62-116`](../src/planner/msepibtx/msepibtx_lns3.cpp:62))
  с tabu-period. На warehouse, где stuck%=26.9 у submission, WORST может
  ускорить targeted-fix.

**Effort:** sweep. **Ожидание:** +1..+5% (untested на warehouse).

### D6. Hot-path оптимизации MSEPIBTX (idea A/B MSEPIBTX-брейнсторма)

- **Precompute `forward_edges6` в OperationsMap** — сейчас
  `get_forward_edges6` вызывается per-FORWARD-вершина с 6
  `get_to_directed_edge` lookups. Кэш в OperationsMap = 1 lookup.
  Файлы: [`msepibtx.cpp:131-132, 229-230, 293-294, 700-702`](../src/planner/msepibtx/msepibtx.cpp:131).
- **Incremental robot_desires на step≥1** — сейчас в `prepare_step`
  ([`msepibtx.cpp:576-613`](../src/planner/msepibtx/msepibtx.cpp:576)) для
  каждого из 5000 агентов 17× validate_path + sort 17 элементов. Делать
  delta-update вместо полного rebuild.
- **Skip disabled agents** — если робот в плановом W'е и его positions
  freeze'ом, не вызывать `get_smart_dist_IMPL`.

**Effort:** Medium (~200 строк). **Ожидание:** +20-50ms экономии на 5000
агентов = +200-1000 LNS-итераций per call.

### D7. Изучить `TFOG_EPIBTX(3)` — единственный non-LNS standalone

REPORT id=09: TFOG_EPIBTX(3) = 17193 (+6.9% к submission MSEPIBTX(3)),
plan_ms=639. Standalone, без LNS-надстройки, без overhead'а 30 потоков. Это
интересный baseline — что в TFOG (Time-Flow Guided) даёт +7% на warehouse
относительно MSEPIBTX?

**Действие:** прочитать
[`solution/src/planner/tfog_pibt/`](../src/planner/tfog_pibt/), понять
time-flow механизм. Если идея переносима в MSEPIBTX без больших изменений —
имплементировать. На iron TFOG (#8) уникально хорош (★ best 18431) —
возможно time-flow даст iron-recovery как бонус.

---

## E. Идеи по guidance (graph_guidance.cpp::set_warehouse)

> ⚠️ **Секция устарела (2026-07-02):** `set_warehouse` переписан на зональную
> раскраску (H/V-туннели, перекрёстки, магистрали, доки, карманы; дефолт =
> v9-эквивалент; env `LORR_GG_WH_*`, включая блоки `*_AGAINST=0`). Старые env
> `LORR_GG_WAREHOUSE_*` удалены. Актуальное описание —
> [`guidance/graph_guidance_research.md`](guidance/graph_guidance_research.md),
> секция «Зональный warehouse-билдер». E0/E1 ниже — история.

### E0. ⭐ Заблокирующее: вынести параметры из `constexpr` в env

Текущий `set_warehouse()`
([`graph_guidance.cpp:104-133`](../src/environment/graph_guidance.cpp:104))
имеет `SOFT_PENALTY=90`, `SOFT_OK=20`, `N_SECTIONS=6` как hard-coded
constexpr. **Без env-переменных каждый sweep требует пересборки.**

**Действие:** добавить в `kDefaults.guidance`:
```cpp
struct WarehouseGgConfig {
    uint32_t soft_penalty;      // default 90
    uint32_t soft_ok;           // default 20
    uint32_t section_count;     // default 6
} warehouse;
```
Env: `LORR_GG_WAREHOUSE_PENALTY`, `LORR_GG_WAREHOUSE_OK`,
`LORR_GG_WAREHOUSE_SECTIONS`.

**Effort:** ~30 строк (config + parse + использование в `set_warehouse`).
**Ожидание:** не throughput, а **возможность** sweep'а E1–E4 без пересборки.

### E1. Sweep после E0: `N_SECTIONS × PENALTY × OK`

После E0:
```bash
for sec in 3 4 6 8 12 16; do
  for pen in 50 90 150 200; do
    for ok in 5 10 20 30; do
      LORR_GG_WAREHOUSE_SECTIONS=$sec LORR_GG_WAREHOUSE_PENALTY=$pen \
      LORR_GG_WAREHOUSE_OK=$ok \
        ./scripts/run_remote.sh --scenarios fulfill-B --steps 5000
    done
  done
done
```

**Note геометрии:** карта 500 cols, шкафы периодом 13 cells (3+12). При
N_SECTIONS=6 секция = 83 cells = 6.4 шкафа — неестественная граница. Стоит
попробовать N_SECTIONS=12 (~42 cells = 3.2 шкафа), 38 (1 шкаф/секция),
4 (~125 cells = 9.6 шкафа).

**Effort:** sweep. **Ожидание:** +1..+5% (untested).

### E2. ⭐ Highway pattern: парные one-way длинные коридоры

**Источник:** ELTE LoRR-2023 — alternating row/col highways в полках дали
**5×** прирост (17 → 94 477 tasks на warehouse_10K). См.
[ELTE LoRR-2023 PDF](https://expo24.leagueofrobotrunners.org/resources/M%C3%A1rton_Ambrus-Dobai.pdf).

Сейчас `set_warehouse` alternating per row создаёт «хаос», потому что не все
row'ы одинаковой ширины — pickup zone (row 4-5) wide, внутри-шкафные row'ы
одиночные. Нужно: каждую пару соседних доступных row'ов делать «highway»
(row k — east, row k+1 — west).

**Действие:**
1. Auto-detect doorways — сканировать map, найти длинные горизонтальные
   проходы (row'ы с >50% free cells).
2. Парами назначать direction. Пары двигаются всегда «вместе».
3. Вертикальные «cross-streets» каждые N секций (10–20).

**Файлы:** [`graph_guidance.cpp:104-133`](../src/environment/graph_guidance.cpp:104)
+ новая функция `detect_warehouse_corridors` (~80 строк).
**Effort:** день. **Ожидание:** на основе ELTE — кратный прирост возможен,
но мы уже частично «highway-aware» через alternating snake. Реалистично
+5..+15% если detection правильный.

### E3. Pickup-zone awareness

Row 4-5 в `warehouse_long_corridor_large.map` — открытая wide pickup-зона
(full-width `.` строки). Назначать им cheap-везде (без SOFT_PENALTY) для
свободного манёвра.

**Действие:** в `set_warehouse` auto-detect uniform-free row'ы и
исключить из alt-row логики.
**Effort:** Medium (~30 строк detection-кода). **Ожидание:** +1..+4%
(untested).

### E4. ⭐ Структурная: GGO offline + online refinement

**Источник:**
- [GGO IJCAI-24, arXiv:2402.01446](https://arxiv.org/html/2402.01446v1) +
  [github.com/lunjohnzhang/ggo_public](https://github.com/lunjohnzhang/ggo_public)
- [Online GGO AAAI-25, arXiv:2411.16506](https://arxiv.org/html/2411.16506)
- [Mixed Guidance Graphs 2026, arXiv:2602.23468](https://arxiv.org/html/2602.23468)

CMA-ES на offline-симуляции для оптимизации edge weights под throughput.
На warehouse 8000 manual GG vs none = 30.07 vs 10.37 throughput, и GGO ещё
лучше. Warehouse 140×500 — идеальный кандидат.

Mixed Guidance Graphs идут дальше: оптимизируют **направления edge**
(одностороннее движение) + веса. Превращают warehouse в DAG-подобную сеть.

**Effort:** недели (требует offline tool, CMA-ES, симулятор-обвязку).
**Ожидание:** на base ELTE manual-fix даёт 5×; GGO ещё +20-30% сверху.
На fulfill-B возможный потолок — 35-40k tasks (vs текущие 25k).

### E5. Visit-frequency feedback (data-driven)

Прогнать baseline на fulfill-B, собрать `cell_visits[x][y]` из NDJSON-trace.
Hot-spot'ы (visits > p95) — известные bottleneck'и. Накладываем штраф на
FW-рёбра, входящие в hot-spot. См. [`solution/readme/guidance/improve.md` §D
(Visit-frequency from log replay)](guidance/improve.md).

**Action:** скрипт `scripts/inspect_heatmap.py --gg ... --heatmap ...` найдёт
mismatch (hot cell без штрафа в GG). Этот скрипт уже есть.

**Effort:** день. **Ожидание:** +2..+8% (untested). Риск — hot-spot
перемещается, не исчезает.

### E6. Lightweight Traffic Map для LaCAM*-style — не для нас

**Источник:** [LTM 2026, arXiv:2603.07891](https://arxiv.org/html/2603.07891).
Online dynamic traffic map во время LaCAM* search; превосходит SUO/TO. Не
требует offline optimization. Но: рассчитан на LaCAM*, не на PIBT-семейство.
**Не приоритет** для нас — LaCAM-перевод требует фундаментальной перестройки.

---

## F. State-of-the-art контекст (что используют топ-команды)

### LoRR-2023 winner — DiligentPanda (CMU)

**Алгоритм:** WPPL (Windowed Parallel PIBT-LNS).
**Источники:**
- Paper: [Scaling LMAPF, arXiv:2404.16162](https://arxiv.org/html/2404.16162v1)
- Repo: [DiligentPanda/MAPF-LRR2023](https://github.com/DiligentPanda/MAPF-LRR2023)
- Thesis: [SILLM CMU-RI-TR-25-67](https://www.ri.cmu.edu/app/uploads/2025/08/Master_Thesis.pdf)

Ключевые техники:
- Windowed PIBT (RHCR-style: окно длины w, замена h раз в шаг).
- LNS поверх w-step plan: группа из **8 агентов**, тысячи итераций за 1 сек.
- **Parallel LNS:** асинхронно отбираются группы агентов, пере-планируются
  sequentially перед записью в global plan (LNS_NUM_THREADS).
- **Reuse search effort** между шагами — partial plan от прошлой итерации
  даёт hint PIBT для лучшего initial.
- **Manual GG для warehouse** — 30.07 vs 10.37 throughput vs free-flow.
- На warehouse 8000: PIBT 250ms, на random 800: 20ms.

### LoRR-2024 winner — Causal PIBT-LNS с Graph Guidance

Это вариант EPIBT, но **без operation inheritance** + Graph Guidance. Default
planner LoRR-2024 — Causal PIBT с traffic flow ([Guided-PIBT,
github](https://github.com/nobodyczcz/guided-pibt)) — событийная PIBT с
rotation как deterministic delay + online traffic-aware guide paths.

### EPIBT (наш текущий стек) — paper 2025

**Источник:** [Enhancing PIBT via Multi-Action Operations,
arXiv:2511.09193](https://arxiv.org/html/2511.09193).

Multi-action ops длины 3 (11 cells, 23 states) или 5 (35 cells, 88 states),
агенты revisited до **L=10 раз/timestep**.

- **Operation inheritance:** drop первое action прошлого op, append wait —
  перенос между шагами.
- Tie-break: forward > rotate > wait.
- LNS metric: Σ w_op × p_k.
- На 5 maps EPIBT(3)+LNS+GG достигает score=1.0 на 3/5 (Paris-1-256,
  sortation, warehouse), превосходя WPPL и LoRR24-Winner.

**Уроки для нас:**
- depth=3 — submission default, в paper тоже 3. Но depth=5 даёт reach
  35 cells vs 11 — **на warehouse** длинные коридоры, может быть optimum
  именно depth=5. Стоимость per-iter растёт ~3×.
- LNS group size = 8 агентов (у нас не задокументирован, надо проверить).
- L=10 revisits/timestep (у нас?).
- Operation inheritance работает хорошо на base EPIBT, но
  EPIBTX_TICK_MICRO с inheritance на warehouse деградирует (REPORT id=18).
  **Различие:** в EPIBTX paper inheritance + per-action, у нас inheritance
  + per-tick — несовместимая комбинация.

### Современные альтернативы (если потолок MSEPIBTX_LNS пробит не будет)

- **LaCAM3** — anytime configuration-based search.
  [github.com/Kei18/lacam3](https://github.com/Kei18/lacam3),
  [Engineering LaCAM* AAMAS-24](https://www.ifaamas.org/Proceedings/aamas2024/pdfs/p1501.pdf).
  Менее подходит для LMAPF в base form (RHCR — стандартный expert), но
  «LaCAM*+SUO» + parallelism + LNS — конкурент.
- **SILLM** — imitation learning от WPPL до 10K агентов (CMU-RI-TR-25-67).
  На large 10K maps SILLM throughput sortation 43.98, warehouse 42.24,
  random 53.74 — лучше WPPL. Работает за 0.349s vs 4.143s WPPL. Главный
  gain — Dynamic Guidance + biased CS-PIBT.
- **MAPF-GPT** — GPT-style imitation learning policy
  ([arXiv:2409.00134](https://arxiv.org/html/2409.00134v4)).
- **Real-Time LaCAM** ([arXiv:2504.06091](https://arxiv.org/html/2504.06091)) —
  гарантирует completeness, что отсутствует у WPPL и Guided-PIBT. Можно
  взять deadlock-detection как отдельный layer над PIBT.
- **CMPP** ([arXiv:2508.05253](https://arxiv.org/html/2508.05253v1)):
  A-CMTS даёт **+58% throughput на 1500 агентов в warehouse** при coupling
  с PIBT. Конкретный win-path для warehouse.

**Code Archive всех submission'ов LoRR:**
[github.com/MAPF-Competition/Code-Archive](https://github.com/MAPF-Competition/Code-Archive).
Прочитать топ-3 чтобы понять конкретные ноу-хау.

---

## G. Открытые вопросы / что измерить до проектирования

| # | Вопрос | Как ответить | Зачем |
|---|---|---|---|
| G1 | Почему `HUNGARIAN_GREEDY` обгоняет `TOPK_HUN` на fulfill-B на +5.5%? Это от sw=3 vs sw=5, или от threshold, или от union-K? | Логировать `stats.mode_used` в обоих run'ах, проверить % topk-fallback. Sweep `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=3` отдельно | Если дело в sw — закрыть gap одним env-flag. Если в k — нужен B1 sweep |
| G2 | Сколько ms тратит `prepare_step` (smart_dist + sort) для одного step при N=5000? | RDTSC вокруг [`msepibtx.cpp:577-606`](../src/planner/msepibtx/msepibtx.cpp:577) | Если 30-50ms × 4 step = 120-200ms из 164ms total → incremental rebuild (D6) даст buffer для LNS |
| G3 | Сколько ms wall-clock тратит конструктор `MSEPIBTX_LNS` × 30 потоков на старте `pmsepibtx_lns.cpp::solve`? | RDTSC вокруг `MSEPIBTX_LNS solver(...)` | Если ≥100ms wall — D3 (shared-init) критичен |
| G4 | Сколько LNS-итераций успевает на fulfill-B per step? | `MSEPIBTX_LNS::get_lns_steps()` | Если <500 — есть простор; если >5000 — LNS насыщен и реальный bottleneck в качестве score-функции |
| G5 | `LORR_STRAPLE_OP_SELECT_STATS=1` на fulfill-B: доля `multi_conflict_skip` (= «паровозики»)? | Существующий env-флаг | Если >0.3 — per-tick model (D2) обязан помочь. Если <0.05 — конфликты не из-за модели |
| G6 | На fulfill-B PRIORITY_TPG реально использует horizon глубже первой колонки? | Анализ [`executor_priority_tpg_policy.cpp:655-664`](../src/executor/executor_priority_tpg_policy.cpp:655) при разных `min_plan_steps` | Если только первая колонка — глубокий horizon (D4) бесполезен |
| G7 | Какой `[Invalid Actions]` reject-rate на fulfill-B? Какой основной тип? | `LORR_OUT_JSON=1`, парсер `out.json["errors"]` per-tick | Подтвердить (todo.md §7) что фикс даст ≤1% throughput, не имеет смысла приоритизировать |
| G8 | На fulfill-B free_robots vs free_tasks ratio? | log в scheduler | Если free_tasks >> free_robots, существующая логика TOPK берёт по одной задаче на робота, тратит «лишние» tasks |
| G9 | На fulfill-A (budget=5000ms) MSEPIBTX_LNS не сабмичен. Какой LNS успевает at 5s budget? | sweep MSEPIBTX_LNS3/PMSEPIBTX_LNS на fulfill-A 1-run | A был на DEFAULT planner (#1 ★ 10959). LNS-планер с 5×budget может сильно превзойти |
| G10 | Как connection между fulfill-A (10K, action=5) и fulfill-C (10K, action=10) влияет на оптимум? Одинаковые ли flagship параметры выигрывают? | sweep на A и C параллельно | На A action=5 — 12 ticks/call; на C action=10 — 30 ticks/call. Совершенно разные регламы |

---

## H. Приоритизированный roadmap

### Стадия 1 — за день (low effort / high info)

1. **Sweep B1: TOPK_HUN k × source_weight на fulfill-B** (часы) — закрыть G1.
2. **Sweep C1: PRIORITY_TPG_CHAIN_BONUS** (час) — single-knob, никогда не
   пробовался. Проверить gain.
3. **Прогон C2: PRIORITY_TPG_RANDOM_TIE=true** (час, 3-run) — единственный flag.
4. **Реализовать E0** (час): вынести `set_warehouse()` constexpr → env. Это
   разблокирует все guidance-sweep'ы без пересборки.
5. **Замер G2-G5** — instrumented run одного MSEPIBTX_LNS на fulfill-B,
   собрать prepare_step ms, LNS-iters, op_select_stats. Это даёт цифры для
   приоритизации D-стадии.

### Стадия 2 — за неделю (medium effort)

6. **Sweep E1** (после E0): N_SECTIONS × PENALTY × OK на fulfill-B/C.
7. **Sweep B3** на warehouse: MULTI_GREEDY, CONGESTION_GREEDY с разными
   параметрами.
8. **Sweep B4** на fulfill-A: LNS scheduler vs HUN_GR vs TOPK_HUN с щедрым
   5000ms budget.
9. **D3 (shared smart_dist_dp)** — рефакторинг с однозначным выигрышем по
   wall-clock без изменения логики.
10. **D5 (LNS3 K, PICK sweep)** — найти optimum для warehouse-плотности.

### Стадия 3 — за 2-4 недели (high effort, structural)

11. **D2 (per-tick MSEPIBTX)** — главная архитектурная ставка. Аккуратное
    тестирование на closed-картах (room/maze) чтобы не сломать LH'и.
12. **E2 (highway pattern)** + **E3 (pickup-zone awareness)**.
13. **D7 (изучить TFOG_EPIBTX)** — отдельный direction для understanding.

### Стадия 4 — месяц+ (если потолок не пробит)

14. **B6 (Flow-based MCMF scheduler)** —
    [arXiv:2508.05890](https://arxiv.org/html/2508.05890v1).
15. **E4 (GGO offline tool)** — собрать симулятор-wrapper, запустить CMA-ES.
16. **Mixed Guidance Graphs** ([arXiv:2602.23468](https://arxiv.org/html/2602.23468)).
17. **GRAND-style global guidance** ([arXiv:2512.03194](https://arxiv.org/abs/2512.03194)).

---

## I. Acceptance criteria для improve_fulfill

- [ ] Sweep B1 завершён, выбран TOPK_HUN(k, sw) optimum на fulfill-B/C.
- [ ] CHAIN_BONUS sweep завершён, default обновлён в `kDefaults.executor.priority_tpg`.
- [ ] E0 реализован, `set_warehouse()` параметризован через env.
- [ ] Sweep E1 даёт хотя бы +2% на fulfill-B без регрессии >5% на остальных
      10 картах.
- [ ] G-вопросы отвечены — есть instrumented data о bottleneck'ах MSEPIBTX_LNS
      на fulfill-B.
- [ ] Submission с улучшенным fulfill-B даёт ≥30k tasks (текущие 24868
      ★ best #17, +20% к #19=15922) и **не регрессирует** на других картах
      больше чем на 3% к #19.
- [ ] Документировать каждый submission в [problem/submission.md](problem/submission.md)
      с резалтами и выводами.

---

## J. Точки в коде (быстрая ссылочная панель)

**Scheduler:**
- [`solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp`](../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp) — flagship
- [`solution/src/scheduler/hungarian/hungarian_greedy_scheduler.cpp`](../src/scheduler/hungarian/hungarian_greedy_scheduler.cpp) — full HUN, conditional fallback на heap
- [`solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp`](../src/scheduler/greedy/multi_task_greedy_scheduler.cpp) — НЕ сабмичен
- [`solution/src/scheduler/greedy/congestion_greedy_scheduler.cpp`](../src/scheduler/greedy/congestion_greedy_scheduler.cpp) — НЕ сабмичен
- [`solution/src/scheduler/lns/lns_scheduler.cpp`](../src/scheduler/lns/lns_scheduler.cpp) — на fulfill-B хуже TOPK
- Defaults: [`solution/src/utils/config.hpp`](../src/utils/config.hpp) (`kDefaults.scheduler`)
- Env parse: [`solution/src/utils/config.cpp:262-297`](../src/utils/config.cpp:262)

**Executor:**
- [`solution/src/executor/executor_priority_tpg_policy.cpp`](../src/executor/executor_priority_tpg_policy.cpp)
- Defaults: [`solution/src/utils/config.hpp`](../src/utils/config.hpp) (`kDefaults.executor`)
- Env parse: [`solution/src/utils/config.cpp:292-300`](../src/utils/config.cpp:292)

**Planner:**
- [`solution/src/planner/msepibtx/msepibtx.cpp`](../src/planner/msepibtx/msepibtx.cpp)
- [`solution/src/planner/msepibtx/msepibtx_lns3.cpp`](../src/planner/msepibtx/msepibtx_lns3.cpp)
- [`solution/src/planner/msepibtx/pmsepibtx_lns.cpp`](../src/planner/msepibtx/pmsepibtx_lns.cpp)
- [`solution/src/planner/epibtx_tick/epibtx_tick.cpp`](../src/planner/epibtx_tick/epibtx_tick.cpp) — reference per-tick model
- [`solution/src/planner/tfog_pibt/`](../src/planner/tfog_pibt/) — D7 candidate
- Bridge dispatch: [`solution/src/bridge/shared_env_bridge.cpp`](../src/bridge/shared_env_bridge.cpp)

**Guidance:**
- [`solution/src/environment/graph_guidance.cpp:104-133`](../src/environment/graph_guidance.cpp:104) — `set_warehouse`
- [`solution/src/environment/graph_guidance.cpp:467`](../src/environment/graph_guidance.cpp:467) — MapType dispatch
- Map: [`example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map`](../../example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map)
- Visualize: [`scripts/visualize_gg.py`](../../scripts/visualize_gg.py),
  [`scripts/inspect_heatmap.py`](../../scripts/inspect_heatmap.py)

**Связанные документы:**
- [`solution/readme/problem/submission.md`](problem/submission.md) — журнал сабмитов
- [`solution/readme/scheduler/improve.md`](scheduler/improve.md) — общий план scheduler
- [`solution/readme/executor/improve.md`](executor/improve.md) — общий план executor
- [`solution/readme/planners/improve.md`](planners/improve.md) — hot-path идеи (обзор)
- [`solution/readme/guidance/improve.md`](guidance/improve.md) — общий план guidance
- [`solution/readme/todo.md`](todo.md) — главные приоритеты по картам
