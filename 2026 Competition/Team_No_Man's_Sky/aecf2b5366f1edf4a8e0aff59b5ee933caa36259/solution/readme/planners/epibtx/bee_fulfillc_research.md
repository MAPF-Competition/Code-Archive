# EPIBTX «пчёлки» на fulfill-C-D2H — мастер-лог ресёрча

Автономный ресёрч (ветка `planning-48/epibtx-bee-oscillation-fulfillc`). Цель: убрать
«пчёл» — агентов, которые вместо движения к цели (или честного стояния `W`) **кружат
туда-сюда**, тратя `action_cost=10`-циклы и создавая заторы. Триггер — визуализация
`fulfill-C-D2H` (PEPIBTX_LNS=47995 vs EPIBTX=42509 в
[`planners/results.md`](../results.md)).

Правило точности: любой вывод «улучшили/ухудшили» — только вне шума vs baseline.
Прогоны: `EPIBTX(3)` fulfill-C-D2H, **10k steps, --parallel 1 --threads 30, --delay
disable** (конфиг задан юзером, предодобрен).

---

## 0. Разведка по коду (2026-07-13) — что уже есть, где корень

### Что такое «пчела» механически (по коду, НЕ по доке)
- **Стоять (`W`) — это ОК** (легитимный congestion-wait; планер честно выдаёт `wwF`,
  подтверждено в `results.md` §«Поведение простоя»: 0 агентов застряли ≥800т, худший
  затык — intent==факт). Патология — не стояние, а **движение впустую туда-сюда**.
- **Корневой драйвер выбора «крутиться, а не стоять» — `op_type_neutral=false`**
  ([`operations.cpp:107-124`](../../../src/planner/epibt/operations.cpp)): пул операций
  сортируется `get_operation_weight` = **FORWARD +10·pos, WAIT −3·pos, ROTATE −2·pos**.
  Это систематически ставит движение/повороты ВЫШЕ `W` в порядке пула, а арбитражный
  тай-брейк `−desired` (выше индекс → лучше) → на равной HM-дистанции агент берёт
  движение-тяжёлую op, а не `W`. `op_type_neutral=1` убирает ранжирование (пул в
  порядке генерации). **Ключевой лечебный тумблер №1.**
- **Почему заблокированный агент вообще получает `W` / танцует** (из
  [`oscillation_analysis.md`](oscillation_analysis.md), измерено на fulfill-A):
  одношаговая жадная PIBT-push-цепочка не раскоординирует плотный конфликт за 1 solve:
  **47.6% op режутся multi_conflict, 24.4% priority_too_high, 22.2% in_curr_chain**.
  → агент в узле повторно получает либо `W`, либо движение-в-никуда.
- **Идея юзера (пчелящему повышать приоритет) = «anti-starvation priority»** — прямо
  в разделе «что дальше» oscillation_analysis. НО: пчела МАЛО ждёт (она движется!),
  поэтому `consec_wait` её НЕ ловит. Нужен **детектор осцилляции** (revisit/малое
  net-смещение при большом пройденном пути) → он же питает и метрику, и boost.

### Метрика (loiter) — статус
- `metrics.loiter.*` / `motion.*` считаются в **`scripts/analyze_run.py`** (python,
  post-sim из `actualPaths`), НЕ в C++ (`motion_metrics.cpp` не существует — коммент в
  benchmark.py/oscillation_analysis устарел). В текущем `_parallel` функции loiter
  в analyze_run.py **нет вообще** → метрику строю заново.
- loiter меряет «confined в маленькой зоне» (ловит СТОЯНИЕ/микро-осцилляцию). Пчела —
  **блуждание туда-сюда по бо́льшей зоне** → нужна ОТДЕЛЬНАЯ ось: `bee`-индекс =
  много пройдено (F-шагов) при малом net-смещении + высокий revisit, при активной
  задаче. Оконная серия должна быть репрезентативнее loiter-серии (жалоба юзера).
- `reconstruct_trajectory` (analyze_run.py:90) уже честно интегрирует ActionModel
  (counter/delay-freeze/N-S-R-C конвенции верны) → переиспользую.

### DHM — что активно на fulfill-C EPIBTX(3) (дефолты по config.hpp)
- planner-DHM `dijkstra_lambda=0`, `dijkstra_warehouse=false` → **OFF**.
- scheduler-DHM `topk_hungarian_greedy.dhm_lambda=0`, `dhm_random_only=true` → **OFF на warehouse**.
- `stuck_lambda=3.0` (ship-default, movement-heatmap «badness») — но `stuck_random_only`?
  надо проверить по факту из baseline out.json (source of truth = config-dump).
- Вывод: «выключить DHM» на дефолте — вероятно **no-op** (DHM уже off). Проверю по
  фактическому конфигу; если off — эксперимент моот, энергию в op-pool + priority.

### Прочие уже-существующие рычаги (все default-off, HM-шкала)
`leading_rotate_penalty` (штраф op с ведущим поворотом), `momentum_bonus`,
`terminal_facing_bonus` (анти-axis-tie), `gait_tiebreak` (на ничьих штрафует leading-W —
уже «анти-пчела» в тай-брейке), `block_penalty` (priority-aware), `prepass_topk`
(дальним агентам первый build), `n_phases`, `wait_retry_stuck_sort`, `force_rotate`
(symmetry-break после consec_wait), executor `priority_tpg.oscillation_penalty`.

---

## План (итерации)
1. **Метрика**: bee/oscillation в analyze_run.py (revisit + net-eff, оконная серия,
   worst-агенты), wire в benchmark.py CSV. → objective-инструмент для A/B.
2. **Baseline**: EPIBTX(3) SYNC_STEP fulfill-C-D2H 10k p1t30 delay-disable, file-GG
   (дефолт). Замерить finished + bee-индекс. Прочитать фактический конфиг (DHM статус).
3. **Эксперименты (A/B, каждый под флагом, default-off):**
   - a) `op_type_neutral=1` — убрать movement≻WAIT bias пула (гл. гипотеза).
   - b) DHM off/варьирование (если что-то активно) + `stuck_lambda` toggle.
   - c) anti-bee priority boost: детектор осцилляции → ↑robot_power/приоритет пчелы.
   - d) op-pool анти-осцилляция: штраф движению-без-прогресса (endpoint HM ≥ current).
4. Каждый результат — сюда + в `planners/baselines_*.md` / `results.md`.

## Threshold
Δfinished вне шума fulfill-C 1-run (~1-3%) для вывода «работает». bee-индекс —
вспомогательный (корреляция с finished).

### Карта кода приоритетов/осцилляции (для эксперимента (c))
- `robot_power[r]` = `((max_w−order_weight)/max_w)^robot_power_exponent`
  ([`epibtx.cpp:944-983`](../../../src/planner/epibtx/epibtx.cpp)); exp гейчен на
  {SIMPLE,RANDOM,ROOM,MAZE} — **на WAREHOUSE fallback exp=2.0** (не 3). `order`
  сортируется по `robot_power` убыв. → выше power = обрабатывается раньше = его op
  выигрывает захват ресурсов в push-цепочке.
- Существующие anti-starvation по `consec_wait`: **OBJ_STUCK_FLATTEN**
  (`power→1.0` при `consec_wait≥thr`, `epibtx.cpp:978`), **stuck_tiebreak** (подъём в
  `order`, :1201). `obj_stuck_flatten_thr=0` default → off.
- **`consec_wait_per_agent`** ([`deadlock_force_rotate.hpp:74-79`](../../../src/planner/epibt/deadlock_force_rotate.hpp)):
  `++` если planned first action = WAIT, иначе `=0`. **Пчела планирует FORWARD/ROTATE →
  `consec_wait=0` → все stuck-механизмы её НЕ видят** (подтверждено по коду). ⇒ для идеи
  юзера нужен НОВЫЙ per-agent oscillation-счётчик (агент ДВИГАЛСЯ, но HM к цели не
  снизилась N раундов подряд) → добавить в `DeadlockForceState` + boost power как
  OBJ_STUCK_FLATTEN. Env-gated, default-off.

### Реестр рычагов под эксперименты (все default-off, env)
| # | рычаг | env | гипотеза |
|---|---|---|---|
| a | `op_type_neutral=1` | `LORR_EPIBTX_OP_TYPE_NEUTRAL=1` | убрать пул-bias движение≻WAIT → агент охотнее стоит |
| d1 | `leading_rotate_penalty` | `LORR_EPIBTX_LEADING_ROTATE_PENALTY=1..2` | штраф ведущему повороту → меньше spin R↔C |
| d2 | `momentum_bonus` | `LORR_EPIBTX_MOMENTUM_BONUS=0.5` | forward-inertia против axis-tie осцилляции |
| d3 | `obj_path_progress_lambda` | `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA` (+ `_RANDOM_ONLY=0`) | награда за РЕАЛЬНЫЙ per-step прогресс |
| b | DHM toggle | `LORR_EPIBTX_DIJKSTRA_WAREHOUSE`, `LORR_EPIBTX_STUCK_LAMBDA=0` | DHM уже off; проверить + stuck-heatmap off |
| c | osc-priority boost | НОВЫЙ код + env | пчелящему ↑power (anti-starvation по осцилляции) |

Методология A/B — **within-run env-sweep** на ОДНОМ `p1×t30` (threading-конфаунд ~5%,
results.md), не сравнивать между отдельными прогонами.

---
## Журнал
### iter0 (2026-07-13): инфраструктура + baseline
- Метрика `bee` в [`analyze_run.py`](../../../../scripts/analyze_run.py) (`metrics_bee`
  + `cell_seq` в `reconstruct_trajectory`, env-пороги `LORR_BEE_*`), провалидирована на
  maze-sample (bee 4%, progress_eff 0.69). Колонки `bee.*` в benchmark.py.
- Baseline: `EPIBTX(3)` SYNC_STEP fulfill-C-D2H 10k p1×t30 delay-disable (sim 273s).
  **finished = 45060**, throughput 4.506.
- **Фактический конфиг (source of truth, out.json config-dump — правит мой ранний
  анализ по struct-дефолтам):**
  - **DHM ВКЛЮЧЁН**: `dijkstra_lambda=6.0`, `dijkstra_warehouse=True` → congestion-
    Дейкстра REPLACE активна на fulfill-C. ⇒ «выключить DHM» юзера — РЕАЛЬНЫЙ рычаг.
  - `op_type_neutral=False` (bias движение≻WAIT активен), `stuck_lambda=3.0` но
    `stuck_random_only=True` → **stuck-heatmap OFF на warehouse**; sched `dhm_lambda=0`.
  - `gait_tiebreak=False`, `leading_rotate_penalty=0`, `momentum_bonus=0`, `hit_tail_mode=4`,
    `inherit_bonus=24`, guidance=ENABLE (файловый GG).
- **Метрики baseline (C++ motion/loiter + мой bee локально, `scripts/bee_metric.py` 57s):**
  | метрика | значение | смысл |
  |---|---|---|
  | **bee.agent_ticks_frac** | **6.34%** | доля agent-тиков в холостом кружении |
  | bee.of_moving_frac | 6.41% | доля движущихся окон = холостых |
  | bee.mean_progress_eff | 0.786 | движущиеся агенты идут на 79% эффективно (21% блужданий) |
  | bee.series | avg **634** / peak 828 пчёл/окно (из 10k) | ~6.3% флота кружит в любой момент |
  | loiter.agent_ticks_frac | 1.07% | стояние-confined (в 6× МЕНЬШЕ пчёл!) |
  | motion.rotation_overhead | 0.428 | (R+C)/F |
  | planner.rotate_share | 0.257 | 26% запланированных действий — повороты |
  | motion.stuck_agent_pct_500t | 0.11% | почти нет вечно-застрявших (здорово) |
- **Вывод baseline:** патология = ХОЛОСТОЕ ДВИЖЕНИЕ (bee 6.3%), не стояние (loiter 1%).
  Подтверждает жалобу юзера. bee-метрика репрезентативна (ровная серия ~634/окно).
  C++ пишет motion/loiter в out.json → мой python `bee.*` в CSV пуст (Priority-1 глушит
  fallback) → считаю bee ЛОКАЛЬНО через `scripts/bee_metric.py` на выкачанном out.json.

### iter1 (2026-07-13): 2×2 факторный — DHM{on,off} × op_type_neutral{0,1}
Within-run env-sweep (один build, p1×t30, wall 981s), изолирует 2 гл. рычага + взаимодействие.

| DHM (dijkstra_wh) | op_type_neutral | finished | loiter | rotation_ovh | вердикт |
|---|---|---:|---:|---:|---|
| 1 (on, baseline) | 0 | **46079** | 1.1% | 0.42 | база (within-run; standalone был 45060, разброс ~2%) |
| 1 (on) | **1** | **502** | **95%** | 0.83 | 💥 КАТАСТРОФА (склад замёрз) |
| 0 (off) | 0 | 46039 | 1.1% | 0.42 | = базы (−0.09%, чистый шум) |
| 0 (off) | 1 | 783 | 95% | 0.67 | 💥 КАТАСТРОФА |

**Выводы iter1 (жёсткие):**
1. **`op_type_neutral=1` — КАТАСТРОФА (−99%, loiter 95%).** Убрав bias движение≻WAIT,
   на равной HM-ничьей агенты массово выбирают `W` → gridlock всего склада. ⇒ **bias
   движение≻WAIT КРИТИЧЕН** для throughput warehouse; пчёлы — плата за него, но
   выключать нельзя. **Рычаг (a) закрыт (negative), направление вычёркиваем.** Гипотеза
   юзера «почему крутятся вместо стоять» верна МЕХАНИЧЕСКИ (это op-weight bias), но
   грубое устранение ломает поток. Нужен ТОЧЕЧНЫЙ анти-осц (штраф только НЕпрогрессивным
   ходам), не глобальный.
2. **DHM (dijkstra λ=6) on/off — НЕЙТРАЛЬНО по finished** (46079 vs 46039, шум) **И по
   пчёлам** (bee 6.22% on vs 6.04% off — −0.17pp, в шуме; progress_eff 0.787 vs 0.789).
   ⇒ **DHM — НЕ драйвер пчёл** (рычаг b negative), «выключить DHM» ничего не даёт.
3. **Оба headline-рычага юзера (a op_type, b DHM) — тупик.** Фикс должен быть
   ТОЧЕЧНЫМ: (c) boost пчелящему приоритет [мой новый код], (d) штраф ТОЛЬКО
   непрогрессивным ходам (`obj_path_progress`/`leading_rotate`), сохраняя bias
   движение≻WAIT для потока.

**bee-метрика baseline (уточнённо, within-run):** 6.22% agent-тиков кружат,
progress_eff 0.787, worst-агент 3000 тиков. Стабильно воспроизводится (standalone
6.34% / within-run 6.22%).

### iter2 (2026-07-13): osc-priority boost sweep (идея юзера (c), НОВЫЙ C++)
`LORR_EPIBTX_OSC_BOOST_THR=0,4,8,16` (power=1.0), base SYNC_STEP DHM-on. Код собрался
чисто (build 25.6s). НОВЫЙ код: `DeadlockForceState.consec_noprogress_per_agent`
(инкремент, если агент двигался, но HM до цели не упала) → OSC_BOOST в
`recompute_order_and_power` (power=max(power, osc_boost_power)). Env-gated, default-off.

| osc_boost_thr | finished | Δ vs base | bee | progress_eff | loiter | rot_ovh |
|---:|---:|---:|---:|---:|---:|---:|
| 0 (base) | **45827** | — | 6.22% | 0.787 | 1.02% | 0.42 |
| 4 | 40075 | **−12.5%** | **7.62%** | 0.763 | 1.69% | 0.56 |
| 8 | 38298 | **−16.4%** | — | — | 1.57% | 0.46 |
| 16 | 39995 | −12.7% | — | — | 1.10% | 0.44 |

**Итог iter2 — ЧИСТЫЙ НЕГАТИВ (идея юзера (c) не работает):** boost приоритета пчелящему
регрессирует finished на 12–16% И УВЕЛИЧИВАЕТ кружение (bee 6.22→7.62%, progress_eff
0.787→0.763). Механизм провала: (1) низкий приоритет пчелы часто ПРАВИЛЕН — она должна
уступать сквозному потоку; форсируя её высоко, ломаем кооперативную секвенцию; (2)
boost МНОГИХ пчёл до power=1.0 уплощает приоритет-градиент (тот, что на dense-складе
проводит агентов через bottleneck'и по очереди) → БОЛЬШЕ конфликтов → больше пчёл. Код
оставлен default-off как документированный knob. **Направление «boost пчеле» вычёркиваем.**

**Промежуточный синтез (iter0-2):** все ТРИ прямые интервенции юзера (op_type_neutral,
DHM off, boost пчеле) — negative/нейтрал. Причина едина: **пчёлы структурны для GREEDY
PIBT-координации на плотном складе** — часть «кружения» = НЕОБХОДИМЫЕ sacrificial
side-steps/уступания, без которых поток встаёт (доказано op_type_neutral-катастрофой).
Согласуется с [`oscillation_analysis.md`](oscillation_analysis.md): чистый EPIBTX(3)
показывает сырой greedy-эффект; флагман PEPIBTX_LNS маскирует его joint-repair'ом
(47995 vs ~42-46k). ⇒ реальное лечение пчёл = JOINT-оптимизация (LNS), а не локальный
op/priority-твик. Остаётся проверить лишь МЯГКИЕ tie-break анти-осц (не убирают bias).

### iter3 (2026-07-13): мягкие tie-break анти-осцилляция (momentum × leading_rotate)
planning-39 анти-R↔C-spin рычаги (bounded tie-break, НЕ убирают movement-bias — в
отличие от op_type_neutral). Заточены под rotation-осцилляцию (rot_ovh 0.42). Env-only.
`LORR_EPIBTX_MOMENTUM_BONUS=0,0.5 × LORR_EPIBTX_LEADING_ROTATE_PENALTY=0,1`.

| momentum | leading_rot | finished | Δ | bee |
|---:|---:|---:|---:|---:|
| 0 | 0 (base) | 45976 | — | 6.14% |
| 0 | 1 | 45761 | −0.47% | — |
| 0.5 | 0 | 45619 | −0.78% | 6.22% |
| 0.5 | 1 | 45582 | −0.86% | — |

**Итог iter3 — НЕЙТРАЛ-НЕГАТИВ:** все мягкие tie-break ≤ базы (−0.5..0.9%, в шуме) и
**пчёл НЕ снижают** (6.14→6.22%, плоско). Причина: momentum/leading_rotate целят
РОТАЦИОННУЮ осцилляцию (R↔C spin в клетке), а bee-метрика меряет ТРАНСЛЯЦИОННую
(кружение ПО клеткам) — рычаги и патология не пересекаются. Rotation-твики здесь не
рычаг. **Направление вычёркиваем.**

### iter4 (2026-07-13): bee EPIBTX vs PEPIBTX_LNS в SYNC_STEP
| планер (SYNC_STEP) | finished | bee | progress_eff |
|---|---:|---:|---:|
| EPIBTX(3) | 45984 | 6.06% | 0.789 |
| PEPIBTX_LNS(3) | 45779 | 6.20% | 0.787 |

**Итог iter4:** в SYNC_STEP **LNS ≈ EPIBTX** (finished и bee равны, в шуме). Причина
(FULFILL_C override коммент): в SYNC бюджет ~80ms main-thread → **MT-LNS-луп почти не
крутится**, портфель = best-of-N постройка ≈ EPIBTX. Эталон 47995 был в **STEP** (LNS
крутит полный бюджет). ⇒ чтобы увидеть joint-LNS эффект на пчёл, нужен STEP.

### iter5 (2026-07-13): ПРЕРВАН по просьбе юзера
PEPIBTX_LNS долгий (STEP = полный MT-LNS бюджет). Юзер: тестировать ТОЛЬКО EPIBTX.
Прогон убит (local+remote), build-каталог освобождён. Вывод про LNS остаётся
ГИПОТЕЗОЙ (iter4 SYNC показал LNS≈EPIBTX; STEP не домерили). Дальше — только EPIBTX.

### iter6 (2026-07-13): inherit_bonus (план-инерция) sweep — EPIBTX only
Корень трансляционной пчелы = flip-flop перепланирования (агент каждый solve выбирает
другое направление под сдвиг соседей). `inherit_bonus` награждает продолжение ПРОШЛОГО
плана (prefix-match) → больше коммита = меньше churn. Дефолт 24 (недавно поднят с 4).
`LORR_EPIBTX_INHERIT_BONUS=24,48,96,192`, SYNC_STEP. Env-only.

| inherit_bonus | finished | Δ | bee | progress_eff |
|---:|---:|---:|---:|---:|
| 24 (base) | 45715 | — | 6.09% | 0.788 |
| **48** | **45978** | **+0.58%** | **5.90%** | 0.790 |
| 96 | 45293 | −0.92% | — | — |
| 192 | 43209 | −5.5% | — | — |

**Итог iter6 — ПЕРВЫЙ не-backfire сигнал (но в шуме):** `inherit_bonus=48` даёт bee
6.09→5.90% (−3% отн.) И finished +0.58% — ОБА в правильную сторону (меньше кружения +
больше задач). Механика верна: план-инерция давит flip-flop перепланирования. Но обе
дельты в пределах шума fulfill-C (1-run ~1-3%) → «направление верное, магнитуда мала».
192 = −5.5% (пере-инерция: агенты держат стухшие планы). Оптимум оси ~48.

### iter7 (2026-07-13): stuck-heatmap на warehouse × inherit — EPIBTX only
`stuck_random_only=0` включает movement-heatmap badness-штраф на fulfill (штраф маршруту
через исторически-«буксующие»/осциллирующие клетки → обход bee-зон). Плюс подтверждение
inherit=48 и их стек. `LORR_EPIBTX_STUCK_RANDOM_ONLY=1,0 × LORR_EPIBTX_INHERIT_BONUS=24,48`.

| stuck_ro | inherit | finished | bee | заметка |
|---:|---:|---:|---:|---|
| 1 | 24 | 45737 | 6.23% | база |
| 1 | **48** | **46043** | **5.98%** | inherit-only (переподтверждён) |
| 0 (hm on) | 24 | 45959 | 6.10% | stuck-heatmap on |
| 0 (hm on) | 48 | 45717 | — | стек (хуже inherit-only) |

**Итог iter7:** stuck-heatmap на warehouse = НЕЙТРАЛ (bee 6.10% неизменён, finished в
шуме) — узкие аислы не дают обход застойных клеток (как и предупреждал score-коммент про
`stuck_random_only`). **inherit=48 переподтверждён** 2-м прогоном (bee 5.98%, finished
46043 = +0.67% vs 45737). Стек с stuck-hm — не аддитивен (хуже).

---

### iter8 (2026-07-13): freeze_committed × inherit48 — финальный env-тест
`LORR_EPIBTX_FREEZE_COMMITTED=0,1 × INHERIT_BONUS=24,48`.

| freeze | inherit | finished | Δ vs base | bee | progress_eff |
|---:|---:|---:|---:|---:|---:|
| 0 | 24 (base) | 45457 | — | 6.15% | 0.786 |
| 0 | 48 | 45941 | +1.06% | 6.02% | 0.790 |
| 1 | 24 | 45885 | +0.94% | 6.46% | 0.784 |
| **1** | **48** | **46265** | **+1.78%** | **5.87%** | 0.790 |

**Итог iter8 — ПЕРВЫЙ РЕАЛЬНЫЙ ПОЗИТИВ (комбо):** `freeze_committed=1 + inherit_bonus=48`
даёт **finished +1.78%** И **bee −4.6%** (5.87% vs 6.15%) — лучшее по ОБЕИМ осям. Рычаги
аддитивны (inherit +1.06% + freeze +0.94% ≈ комбо +1.78%): оба давят plan-churn (корень
flip-flop-пчелы). inherit снижает bee, freeze добавляет throughput (freeze solo bee 6.46%
даже ↑, но throughput +0.94%). inherit=48 подтверждён 3 прогонами (+0.58/+0.67/+1.06%).
⚠ комбо 1 прогон → нужен 2-й (iter9) для вывода «вне шума».

### iter9 (2026-07-14): подтверждение комбо (2-й прогон 2×2 freeze×inherit)
2-й независимый сэмпл. ⚠ Прогон шёл под нагрузкой сервера (wall 1150s vs 1082s) →
baseline просел (42076 vs 45457 в iter8 = **between-run дисперсия ~7.5%**, выше моей
оценки 1-3%!). Но within-run ранжирование и знаки СТАБИЛЬНЫ:

| freeze | inherit | finished | Δ vs base | bee |
|---:|---:|---:|---:|---:|
| 0 | 24 (base) | 42076 | — | 6.82% |
| 0 | 48 | 44033 | +4.65% | — |
| 1 | 24 | 44341 | +5.38% | — |
| **1** | **48** | **45817** | **+8.89%** | **6.18%** (−9.3%) |

**Подтверждено (2 прогона):** комбо `freeze=1 + inherit=48` — ЛУЧШЕЕ по обеим осям в
ОБОИХ прогонах; bee ↓ (iter8 −4.6%, iter9 −9.3%), finished ↑ (iter8 +1.78%, iter9 +8.89%).
Магнитуда load-зависима: под compute-старвейшн (iter9, = eval-режим у plan-budget-предела)
plan-стабильность помогает СИЛЬНЕЕ (меньше бюджета на brute-force → качество плана важнее).
Знак робастен. **⚠ between-run дисперсия ~7.5% (SYNC_STEP throughput чувствителен к CPU) →
абсолютные finished между прогонами не сравнивать; вывод строю на within-run дельтах.**

### iter10 (2026-07-14): оптимум inherit под freeze (внести дефолтом) — EPIBTX only
Within-run (immune к between-run 7.5%): `FREEZE_COMMITTED=1 × INHERIT_BONUS=24,48,64,96`.
Цель — лучший inherit под freeze → гейт per-map в test_config_override.

| inherit (freeze=1) | finished | bee |
|---:|---:|---:|
| 24 | 45840 | 5.94% |
| **48** | **46210** | **5.58%** |
| 64 | 45374 | 5.87% |
| 96 | 45518 | 5.72% |

**Итог iter10:** под freeze оптимум inherit = **48** (finished 46210, bee 5.58% — лучшее по
обеим осям; 64/96 регрессируют, как и uniform-свип iter6). Финальный конфиг = **freeze=1 +
inherit=48**.

### iter11 (2026-07-14): валидация committed-конфига — РАЗВАЛИЛАСЬ (шум/load-артефакт)
Гейт freeze=1+inherit=48 внесён в FULFILL_C override (плумбинг: поле в TestConfigOverride +
`set_epibtx_freeze_committed` + apply), пересобран, прогнан within-run A/B `FREEZE=1,0 ×
INHERIT=48,24`:

| freeze | inherit | finished | bee |
|---:|---:|---:|---:|
| 0 | 24 (base) | 46025 | 5.71% |
| **1** | **48** (committed) | **46056** | 5.67% |
| 1 | 24 | 46006 | 5.90% |
| 0 | 48 | 45795 | 5.50% |

**Все 4 ячейки в полосе 45795–46056 = 0.57% (within-run шумовой пол).** Committed vs
baseline = **+0.07% — ЧИСТЫЙ ШУМ.** Сопоставляя committed-vs-baseline дельту по 4 прогонам:
**+1.78% (iter8) / +8.89% (iter9) / +0.81% (iter10 freeze-fixed) / +0.07% (iter11)** —
разброс 0–8.9%, коррелирует с загрузкой сервера (SYNC_STEP throughput = f(wall-clock бюджет
÷ CPU-load): при starvation комбо ВОССТАНАВЛИВАЕТ throughput, у потолка — no-op). Ранние
«плюсы» = **load-артефакты**, а не алгоритмический выигрыш.

**ВЕРДИКТ: улучшение НЕ подтверждено — в пределах шума.** Коммитить нельзя (правило: не
шипить дифф внутри шума). **Override-дефолт ОТКАЧЕН, флагман байт-в-байт.** freeze/inherit
доступны env-ручками для будущих экспериментов.

## ИТОГОВЫЙ СИНТЕЗ (iter0–9, 2026-07-14)

## ИТОГОВЫЙ СИНТЕЗ (iter0–8, 2026-07-13)

### Что доставлено
1. **Метрика «bee/oscillation»** (главный ask) — считается **в C++**, прямо в harness,
   что пишет out.json: [`src/motion_metrics.cpp`](../../../../src/motion_metrics.cpp)
   `append_motion_metrics` (LORR_STATS-gated, рядом с loiter, переиспользует
   `reconstruct_cells`). Пишет `out.json["metrics"]["bee"]` (+series) → CSV `bee.*`
   (via Priority-1) + группа **«bee»** в `scripts/metrics_viewer.html`. Env-пороги
   `LORR_BEE_WINDOW`/`_MIN_MOVES`/`_EFF_THR`/`_DISTINCT_THR`/`_MIN_EPISODE` (тюнинг без
   пересборки). Верифицировано: baseline fulfill-C bee 5.74% (≈ python-прототип 6.2%,
   python убран по требованию — метрика ТОЛЬКО в C++). Ортогональна loiter: loiter=стояние/confined,
   bee=ХОЛОСТОЕ ДВИЖЕНИЕ (много cell-moves, малое net-смещение, revisit, при активной
   задаче). Оконная серия репрезентативна (ровная ~600/10000 агентов, не спайки —
   чинит жалобу на loiter-серию). Архив просматриваемых out.json:
   `bench_results/bee_fulfillc/out_archive/{baseline_inherit24,inherit48}.json`.
   **baseline fulfill-C: bee 6.2% agent-тиков (в 6× > loiter 1%) — кружение = главная
   патология движения, наблюдение юзера подтверждено количественно.**

2. **Причина «крутятся, а не стоят» найдена по коду:** пул операций сортируется
   `get_operation_weight` (FORWARD +10, WAIT −3, ROTATE −2) → bias движение≻WAIT
   ([`operations.cpp:107`](../../../src/planner/epibt/operations.cpp)). НО убрать его
   нельзя (см. ниже).

### Проверенные рычаги — вердикты (all fulfill-C-D2H EPIBTX(3) SYNC_STEP p1×t30 no-delay)
| рычаг | результат | вывод |
|---|---|---|
| **a. op_type_neutral=1** (убрать bias движ≻WAIT) — идея юзера | finished **−99%**, loiter 95% | 💥 bias КРИТИЧЕН для потока склада; часть «пчёл» = НЕОБХОДИМЫЕ sacrificial-уступания. NEGATIVE |
| **b. DHM off** (dijkstra λ6→0) — идея юзера | finished ±0%, bee ±0% | DHM не драйвер пчёл. NEUTRAL |
| **c. osc-priority boost** (пчеле ↑power) — идея юзера | finished **−12..16%**, bee **↑** | 💥 boost ломает кооперативную секвенцию; низкий приоритет пчелы часто ПРАВИЛЕН. NEGATIVE |
| d. momentum/leading_rotate (анти-spin tie-break) | finished −0.5..0.9%, bee ±0% | целят РОТАЦИЮ, не транслprotяцию. NEUTRAL |
| e. stuck-heatmap на warehouse | finished ±0%, bee ±0% | узкие аислы не дают обход. NEUTRAL |
| f. inherit_bonus 24→48 (план-инерция) | finished −5..+4.6%, bee ±шум (4 прогона) | ⚠ В ШУМЕ: знак нестабилен (iter11 −0.04%) |
| g. freeze_committed=1 (стабилизация mid-primitive) | finished −0.5..+5.4% (3 прогона) | ⚠ В ШУМЕ: iter11 −0.04% |
| h. КОМБО freeze=1 + inherit=48 | finished **+0.07..+8.9%** (4 прогона, разброс огромный) | ⚠ **В ШУМЕ / load-артефакт (см. iter11)** |

### Главный вывод (обновлён после iter11)
**Робастного улучшения на EPIBTX(3) fulfill-C НЕ найдено — все локальные рычаги в пределах
шума или negative.** Три прямые идеи юзера (a/b/c) — negative/neutral. Plan-stability
(freeze/inherit) казалась плюсом на 2 прогонах (+1.8/+8.9%), но 4-й прогон (iter11) дал
**+0.07% = шум**: эффект коррелирует с CPU-load (SYNC_STEP throughput = f(wall-budget÷load);
комбо ВОССТАНАВЛИВАЕТ throughput под starvation, у потолка — no-op), а не алгоритмический.
**Причина невозможности выжать:** fulfill-C SYNC_STEP имеет within-run шум ~0.5% + between-run
дисперсию ~7.5% (wall-clock бюджет чувствителен к нагрузке) — это ПОГЛОЩАЕТ любой ~1% рычаг.
Плюс сами пчёлы частично СТРУКТУРНЫ (движение-bias критичен — op_type_neutral рушит склад
−99%; часть кружения = необходимые sacrificial-уступания). Совпадает с
[`oscillation_analysis.md`](oscillation_analysis.md): реальное лечение — joint-LNS (флагман),
не локальный EPIBTX-твик.

### Рекомендации
- **Метрика — доставлена, в C++** (`src/motion_metrics.cpp`; `out.json["metrics"]["bee"]` +
  CSV `bee.*` + группа bee в metrics_viewer.html; env `LORR_BEE_*`). Это солидный результат.
- **Улучшение throughput НЕ доставлено** — plan-stability в пределах шума (не шипнуто,
  флагман байт-в-байт). freeze/inherit оставлены env-ручками.
- **Методология для будущего:** fulfill-C SYNC_STEP слишком шумен (wall-clock/load) для
  ~1% рычагов — мерить надо ЛИБО iteration-budget (убрать load-зависимость), ЛИБО 4+ прогона
  с явным контролем нагрузки, ЛИБО на менее шумном прокси. 2 прогона тут НЕДОСТАТОЧНО
  (iter8/9 обманули знаком).
- **Не пробовать снова:** op_type_neutral, DHM-off, priority-boost пчеле, stuck-heatmap,
  momentum/leading_rotate (negative/neutral); plan-stability (в шуме).
- Код `osc_boost` (`LORR_EPIBTX_OSC_BOOST_{THR,POWER}`) — default-off, документированный
  негатив-knob.
- **Реальный апсайд (untested):** joint-LNS (флагман PEPIBTX_LNS — юзер просил не гонять);
  менее load-зависимый режим измерения.
