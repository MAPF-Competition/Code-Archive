# LEAD_STEP flagship curve — campaign results (planning-54)

**Ветка:** `planning-54/lead-step-flagship-curve`. **Начато:** 2026-07-19.
**Контекст:** после удаления AIMD budget-контроллера (`31e765ae`) — прогон LEAD-кривых
`LORR_STEP_LEAD_TICKS=X` (форс `LORR_PLANNER_MODE=LEAD_STEP`, предиктор SMART) по всем
eval-warehouse/dense картам. Цель: (1) подтвердить, что freeze-фикс генерализуется (нет
провалов в ~0 на low-X); (2) STEP-эндпоинт (X=ac) не регрессит vs известный флагман.

**Метод:** `run_remote.sh` (rsync→build→run на сервере, 10k тиков, real delay,
per-scenario plan_budget). Threading по размеру карты (§6 HANDOFF). `finished` = `numTaskFinished`
из CSV. `PULL_JSON=0` (out.json тяжёлый) — диагностику (budget_ms/sync_consume/staged) грепаем
с сервера.

**Эндпоинты свипа:** X=0 ≡ SYNC (синхронный solve на факте boundary), X=ac ≡ STEP
(action_cost: fulfill-A/rand-A=5, fulfill-B/iron/orz/bos=3). Для карт с flagship-STEP
(fulfill-A/B, iron, bos, rand) честный baseline = X=ac; для orz (flagship SYNC_STEP) = X=0.

---

## Сводная таблица (finished по X, заполняется инкрементально)

| Карта | ac | X=0 (SYNC) | X=1 | X=2 | X=3 | X=4 | X=5 (STEP) | Вывод |
|---|--:|--:|--:|--:|--:|--:|--:|---|
| fulfill-A | 5 | ⏳ | ⏳ | ⏳ | ⏳ | ⏳ | ⏳ | ждёт (сервер занят fulfill-B) |
| fulfill-B | 3 | 33459 | 35808 | 36763 | ⏳ | n/a | n/a | **freeze нет**, монотонно ↑ (X=3 идёт) |
| iron | 3 | 2135 | 2551 | **22314** | 6113❄️/21577✓ | n/a | n/a | **STEP freeze ~50% стох**; X0/1 structural; **X=2 золото 2/2** → рекоменд X=2 |
| orz | 3 | **8006** | 7598 | 8326 | 2225❄️ | n/a | n/a | **SYNC-флагман здоров**; STEP мёрз; LEAD X2 +4% в orz-шуме → оставить SYNC |
| bos | 3 | 16552 | **16730** | 16672 | 16331/6369❄️ | n/a | n/a | **STEP freeze 1/2**; LEAD X=1 стабилен → **рекоменд X=1** |
| rand-A | 5 | 3191 | 13848 | 12100 | 13342 | 19377 | **19048** | **STEP пик** (X4≈5 budget-bound); нет freeze; LEAD не бьёт; X0=SYNC·d4 коллапс |

---

## fulfill-A (ac=5, X=0..5, `--parallel 2 --threads 16`)

**Команда:**
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3,4,5 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```

**Статус:** ⏳ прогон запущен (фон). Результаты — ниже после завершения.

_Ожидание (по HANDOFF, run bf3tyftv7): кривая чистая, freeze ушёл, пик X=4/5 (budget-bound),
X=1≈15.6k (было 0/7.6k freeze)._

---

## fulfill-B (ac=3, X=0..3, `--parallel 2 --threads 16`)

**⚠ Обнаружено:** прогон fulfill-B уже шёл на сервере при старте моей сессии (run
`20260719T115645Z_4514`, запущен предыдущей сессией/агентом в 11:56Z — fulfill-B первым
в кампании §6). Мой fulfill-A launch корректно отказан guard'ом (снёс бы общий `bench_build`).
Не киляю — забираю его результаты, потом продолжаю с fulfill-A.

**Команда (та, что реально запущена):**
```bash
run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```

| X | finished | Δ vs X=0 | заметка |
|--:|--:|--:|---|
| 0 SYNC | 33459 | — | синхронный baseline |
| 1 | 35808 | +7.0% | здоров |
| 2 | 36763 | +9.9% | пик mid-period |
| 3 STEP (=ac) | **1467** | **−96%** | **⚠ КОЛЛАПС** (exit 0, throughput 0.147 — метастабильный freeze, не краш) |

_(источник — авторитетный `logs/benchmark_results_fulfill-B.csv`, run 4514; grep 412MB out.json
дал те же числа.)_

**⚠ КРИТИЧЕСКАЯ НАХОДКА — X=3 (STEP-эндпоинт) сколлапсировал:**
- X=1/2 здоровы (35-36k), X=3 = 1467 — метастабильный all-WAIT freeze (тот же класс, что чинил
  HANDOFF, но на ВЫСОКОМ X, не низком).
- **X=2 и X=3 имеют одинаковый `budget_ticks=3`** (X=2→min(3,3), X=3→min(4,3)) → дело НЕ в бюджете.
- Код-проверка ([executor_dispatch.cpp:3391](../../src/executor/executor_dispatch.cpp:3391)):
  `freeze_delayed_primitives = lead_override>0 && lead_override<boundary_period`. Для X=3
  (lead==period=3) = FALSE → predict/budget/launch/freeze **байт-в-байт с native STEP**. Значит
  X=3 = ровно флагман-STEP fulfill-B.
- Отличие X=3 от здоровых X=1/2: у X=3 (lead==period) **НЕТ mid-period sync-fallback** (planning-53
  гейтит его строго `lead_now < boundary_period` — см. [:4140](../../src/executor/executor_dispatch.cpp:4140)).
  Значит STEP-эндпоинт уязвим к метастабильному freeze без sync-fallback защиты.
- **Это ровно регресс-риск STEP-эндпоинта, флагнутый в ревью** (удаление AIMD убрало
  budget-контроллер, который на sparse/hard-cases сжимал бюджет; native STEP всегда был без
  sync-fallback, но раньше не тестировался post-fix на fulfill-B).

**Открытые вопросы (диагностика запущена):** (1) детерминизм — one-off метастабильный freeze или
систематический? (2) предиктор — SMART@endpoint виноват (X=1/2 SMART ок, X=3 полный depth-3
forward-roll)? (3) merge-safety — коллапсит ли NATIVE флагман fulfill-B STEP (STEP mode + дефолтный
предиктор PESSIMISTIC)?

### Диагностика X=3-коллапса (4 ячейки, fulfill-B, p2×t16, SMART/PESSIMISTIC × STEP/LEAD3)
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_PLANNER_MODE=STEP,LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=3 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART,PESSIMISTIC \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Ячейки: STEP+SMART / STEP+PESSIMISTIC(=native флагман) / LEAD3+SMART(=re-run коллапса) /
LEAD3+PESSIMISTIC. Ожидание: STEP≡LEAD3 при том же предикторе (byte-identity); коллапс либо
исчезнет (метастабильность/one-off), либо повторится (систематика → предиктор или endpoint-баг).

**Результаты волны-1 (pre-fix, build 20260719T123333Z):**
| ячейка | finished | вердикт |
|---|--:|---|
| STEP + SMART | **36441** | здоров |
| STEP + PESSIMISTIC (=native флагман) | **1340** | **ЗАМЁРЗ** |
| LEAD3 + SMART | ⏳ (run1 был 1467 замёрз) | |
| LEAD3 + PESSIMISTIC | ⏳ | |

**Диагноз (data + code proven):** STEP+SMART=36441 (здоров) vs байт-идентичный LEAD3+SMART=1467
(замёрз, run1) → **freeze СТОХАСТИЧЕСКИЙ** (метастабильный), не систематический. native флагман
(STEP+PESSIMISTIC)=1340 → **freeze бьёт то, что реально шипится**. Частота высокая (≥50%).

**Корень (code):** [`executor_dispatch.cpp:4306`](../../src/executor/executor_dispatch.cpp:4306) — при
worker-miss после warm-up на STEP-эндпоинте (native STEP + LEAD X==period) исполнение падало в
`else` → **stale staged** (на boundary исчерпан → весь флот W) → congestion spiral → метастабильный
freeze. mid-period LEAD (X<period) от этого спасал sync-fallback (planning-53), но он был гейчен
строго `lead<period` → эндпоинт и native STEP оставались без защиты.

---

## ФИКС (planning-54): распространить sync-fallback на STEP-эндпоинт

**Флаг:** `LORR_STEP_ENDPOINT_SYNC_FALLBACK` (**default ON**, correctness-фикс; `=0` воспроизводит
старый freeze для A/B). **Файл:** `src/executor/executor_dispatch.cpp`.

**Что сделано:** `lead_midperiod_sync_fallback` → `worker_miss_sync_fallback` — гейт обобщён: при
worker-miss на boundary синхронный solve на ACTUAL (валидный план на КАЖДОМ boundary, graceful
degrade к SYNC) теперь покрывает **native STEP mode И LEAD X==period**, а не только mid-period LEAD.
Срабатывает ТОЛЬКО на boundary-miss (весь блок за `if(!is_step_boundary) return`), на worker-hit —
no-op → healthy STEP не задет. Reversible.

**Валидация (план):** тот же 4-cell свип (STEP/LEAD3 × SMART/PESS) с фиксом (default ON) — ожидание
**0 freeze** на всех 4 (были ≥50% freeze pre-fix), затем 2-й прогон для 8 эндпоинт-сэмплов; +
fulfill-A (нет ли регресса healthy STEP). **Статус фикса:** ⏳ реализован, ждёт pre-fix baseline
(wave-2) → потом post-fix прогон.

### Pre-fix baseline (build 20260719T123333Z, AIMD-removed, БЕЗ endpoint-fallback) — авторитетный CSV
| ячейка | finished | freeze? |
|---|--:|---|
| STEP + SMART | 36441 | нет |
| STEP + PESSIMISTIC (=native флагман) | **1340** | **ДА** |
| LEAD3 + SMART | 36492 | нет _(run1 = 1467 замёрз)_ |
| LEAD3 + PESSIMISTIC | **2478** | **ДА** |

**Закономерность:** PESSIMISTIC мёрзнет на эндпоинте **2/2**, SMART **1/3**. Т.к. STEP≡LEAD3 byte-
identical (код), freeze стохастический + predictor-sensitive. **Гипотеза:** удаление AIMD (planning-54)
убрало throttling бюджета → worker иногда оверранит boundary → miss → на эндпоинте (без fallback)
→ freeze; PESSIMISTIC (консервативный forward-roll) усугубляет. Baseline = валидный OFF-контроль
(старый код не имел endpoint-флага).

### Post-fix валидация (fix ON, 4 ячейки) — ⏳ ЗАПУЩЕНА
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_PLANNER_MODE=STEP,LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=3 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART,PESSIMISTIC \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Ожидание: обе PESSIMISTIC-ячейки (мёрзли 2/2 pre-fix) теперь здоровы (~34-37k) → фикс ловит
boundary-miss sync-fallback'ом.

### ⚠⚠ POST-FIX РЕЗУЛЬТАТ (wave-1) — ФИКС НЕ РАБОТАЕТ, ре-диагностика
| ячейка (fix ON) | finished | vs baseline |
|---|--:|---|
| STEP + SMART | **1443** | **ЗАМЁРЗ** (baseline был 36441 здоров!) |
| STEP + PESSIMISTIC | 36463 | здоров (baseline мёрз 1340) |

**Freeze не исчез — ПЕРЕПРЫГНУЛ на другую ячейку.** Стало ясно: freeze чисто СТОХАСТИЧЕСКИЙ
(~1-2 из 4 эндпоинт-ячеек/прогон, случайно, независимо от предиктора и от фикса).

**Ре-диагностика по out.json замёрзшей STEP+SMART (3334 stepPlanner-события):**
- `used_async=true`, `budget=280` (полный cap), `avg_staged_size≈2.56`, `agents_empty_staged≈1`
  — **весь прогон healthy-looking**. `used_cold_sync=true` только на ev0 (cold start) → мой
  `worker_miss_sync_fallback` **НИ РАЗУ не сработал** (нет worker-miss).
- Здоровая STEP+PESS (36463): staged_mean=2.84, empty≈2 — **те же числа**.
- **Значит freeze НЕ worker-miss и НЕ пустой staged.** Worker исправно отдаёт полные планы; флот
  всё равно не прогрессирует (finished 1443 при staged≈2.5) → **стохастический congestion-gridlock**,
  невидимый в planning-delivery метриках (разница на execution-уровне: motion/wait/reject).

**⇒ Мой фикс (worker-miss sync-fallback на эндпоинт) НЕ адресует корень.** Гипотеза «missing
sync-fallback на эндпоинте» ОПРОВЕРГНУТА данными.

### МЕХАНИЗМ (найден по CSV motion-метрикам + viewer) — DEAD-TICK COLLAPSE
Post-fix 4 ячейки, motion-метрики:
| ячейка | fin | motion_ratio | wait_share | **dead_tick_frac** | stuck500 |
|---|--:|--:|--:|--:|--:|
| STEP+SMART (мёртв) | 1443 | 0.11 | 0.71 | **0.667** | 17% |
| STEP+PESS (жив) | 36463 | 0.82 | 0.09 | 0.002 | 0 |
| LEAD3+SMART (жив) | 36601 | 0.82 | 0.09 | 0.001 | 0 |
| LEAD3+PESS (мёртв) | 1317 | 0.10 | 0.71 | **0.667** | 33% |

**Корень: 67% тиков — DEAD ticks.** `Simulator::move` вставляет пустой тик, когда executor
блокируется дольше `move_time_limit`, ожидая async-worker'а (`wait_until` до ~wait_budget ≈495ms ≫
move_tl). На «неудачном» (стохастика worker-таймингов) прогоне worker стабильно опаздывает →
executor переблокирует → dead tick → флот стоит → congestion растёт → worker считает дольше →
ещё больше dead-тиков → **самоподдерживающийся spiral** → motion→0.11, wait→0.71, финиш→1400.
Это idle-collapse, который AIMD раньше давил (throttl'инг бюджета держал sync_consume<move_tl).

**Фикс-направление (AIMD НЕ возвращаем, директива юзера):** **bound executor-wait на ~move_tl** —
executor ждёт worker'а ИЛИ ≤~90ms, потом берёт что есть (stale/sync-fallback) и НЕ переблокирует →
Simulator не штампует dead-тики → spiral не запускается. Это правильный дизайн (HANDOFF §3 TODO:
«executor ждёт planner/scheduler пока готовы ИЛИ >90ms»). Не throttl'инг worker'а, а cap на блокировку.

**Визуализация:** healthy (STEP+PESS 36463) vs dead (STEP+SMART 1443) — реальные прогоны,
даунсэмпл 1667 агентов, `logs/out/out_fulfill-B_9[23]_*.json`, viewer (motion_ratio 0.82 vs 0.11).

### РЕШАЮЩИЕ ДАННЫЕ: worker=260ms в ОБОИХ, разница — блок executor'а
`async_solve_ms` (worker) и `sync_consume_ms` (блок executor) из out.json:
| | async_solve_ms | **sync_consume_ms (блок)** |
|---|--:|--:|
| DEAD | mean 243, p50 263 | **mean 251, p50 252** |
| LIVE | mean 240, p50 260 | **mean 1, p50 0** |

Worker одинаково медленный (~260ms) в обоих. В healthy он ОВЕРЛАПИТ inter-boundary тики
(block≈0); в frozen — нет → executor блокирует ~250ms > move_tl → dead-тики → тики пустеют →
worker не оверлапит → спираль. Блок executor'а — единственная переменная. (Scheduler-ожидания
step_stretch/scheduler_wait ВЫКЛЮЧЕНЫ во флагмане → единственный блок = planner-wait.)

## ФИКС v2 (planning-54): executor wait-bound

**Откачен** мой неэффективный endpoint-fallback (бил `got_async=false`, а тут worker ОТДАЁТ план
`got_async=true` — корень в БЛОКЕ, не в miss). **Реализован** `LORR_STEP_EXECUTOR_WAIT_BOUND`
(**default ON**, reversible): executor блокируется в wait_until не дольше `move_tl − margin` (~90ms,
`LORR_STEP_EXECUTOR_WAIT_MARGIN_MS=10`) вместо `period·action_time−5` (~295ms). Файл:
[`executor_dispatch.cpp:3958`](../../src/executor/executor_dispatch.cpp:3958).

**Механизм фикса:** cap блока < move_tl → boundary не даёт dead-тиков → inter-boundary тики реальные
→ worker снова оверлапит → self-heal. На healthy no-op (block уже ≈0, worker успевает). На congested
miss → stale (worker доедет к следующему poll), но БЕЗ dead-tick спирали. Ровно директива юзера
(«планер по 90ms на тик, минус 10»).

### A/B валидация (bound ON/OFF × STEP × SMART/PESS/OPTIMISTIC) — ⏳ ЗАПУЩЕНА
```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_STEP_EXECUTOR_WAIT_BOUND=1,0 --env-sweep LORR_PLANNER_MODE=STEP \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART,PESSIMISTIC,OPTIMISTIC \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
Ожидание: bound=1 (3 предиктора) — все здоровы, 0 freeze; bound=0 — контроль (может мёрзнуть).
+ ответ про OPTIMISTIC vs PESSIMISTIC на healthy-throughput.

**РЕЗУЛЬТАТ A/B — wait-bound ОДИН провалился:**
| config | finished | dead_frac |
|---|--:|--:|
| bound=1 SMART | **1** | 0.99 (total all-W) |
| bound=1 PESS | 36433 | 0.001 |
| bound=1 OPT | 29550 | 0.19 |
| bound=0 SMART | 2793 | 0.37 |
| bound=0 PESS | 2479 | 0.33 |
| bound=0 OPT | 1391 | 0.33 |

Harvest bounded 90ms БЕЗ согласования → worker (budget 280ms, busy-wait 95ms) не успевал →
miss → all-W (finished=1, хуже). bound=0 (legacy) все 3 замёрзли этот прогон.

## ФИКС v3 (planning-54): полная per-tick wait-bound схема (директива юзера)
Юзер уточнил: **executor ждёт ≤90ms НА ТИК** (safe под move_tl=100), worker-budget для LEAD X =
**(X+1)·90 − 10ms**, размазан по X+1 тикам. Ключ: в коде УЖЕ есть per-tick busy-wait (5410,
пейсил 95ms), но boundary-harvest (`wait_until`) блокировался ДО него на 250ms → dead-тики.

3 согласованные правки под `LORR_STEP_EXECUTOR_WAIT_BOUND` (default ON):
1. **worker budget** `cap_budget_ms = budget_ticks·(action_time−10) − 10` ([:3358](../../src/executor/executor_dispatch.cpp:3358)) — 3·90−10=260 для STEP.
2. **busy-wait margin 5→10** ([:5410](../../src/executor/executor_dispatch.cpp:5410)) — пейс 90ms/тик.
3. **harvest wait bound** `exec_time_limit−10` ([:3961](../../src/executor/executor_dispatch.cpp:3961)) — 90ms.
Согласованы: worker укладывается в размазанный бюджет (270ms paced ≥ 260 budget) → готов к
boundary → harvest быстрый, каждый тик ≤90ms → нет dead-тиков.

**РЕЗУЛЬТАТ v3 — ПРОВАЛ ХУЖЕ:** PESSIMISTIC=**1** (был надёжный 36433). Harvest-bound голодит
worker'а несмотря на согласование. → wait-bound флаг переведён в **default-OFF** (флагман=legacy).

### ЛОГИ: точная механика freeze (per-boundary трейс замёрзшего прогона)
| ev(tick) | used_async | block_ms | staged | empty |
|--:|:--|--:|--:|--:|
| 3(9) | true | 86 | 2.81 | 0 |
| 5(15) | true | 89 | 2.64 | 0 |
| 6(18) | false | 90 | 1.89 | **556** |
| 9(27) | false | 90 | 1.12 | **4675** |
| 13(39)+ | false | 90 | 0 | **5000** (вечный freeze) |

**Каскад:** worker ДОСТАВЛЯЕТ и оверлапит (block 86ms) ev3-5 → ev5→6 **predicted-план расходится**
(empty 0→556) → флот стойлит → worker не оверлапит → miss → stale → empty→5000 → вечный all-W.
**Корень = predicted-state divergence запускает начальное стойло**, дальше самоусиление.

### DIVERGENCE-МЕТРИКИ (по запросу юзера) — инструментация
Добавлены в per-boundary stepPlanner-событие (out.json): **pred_pos_miss** (loc), **pred_dir_miss**
(ori), **pred_node_miss** (cell+ori вершина), **pred_manhattan_sum/max**, **predict_compared**.
Считаются в [PRED]-блоке ([:3869](../../src/executor/executor_dispatch.cpp:3869)): сравнение
`step_async_last_predicted()` (S_L = что планер предсказал на launch) vs actual в момент boundary
(plan-use). **LEAD verified:** `predict_depth = X (lead) : period (STEP)` → S_L = X-ahead / period-ahead
предсказание, снапшот на launch, сравнение до нового launch'а (порядок верен). SYNC не эмитит событие
(solve на факте → divergence≡0). `predict_compared=-1` = не мерян (cold). Файлы: StepBoundaryStat
поля + [PRED]-заполнение + emit. **⏳ ДИАГ-прогон** (legacy STEP × SMART/PESS) → извлеку траекторию
divergence вокруг onset'а, подтвержу гипотезу «spike divergence → freeze».

### ✅ ФИКС НАЙДЕН: sync-resolve-on-divergence (LORR_STEP_SYNC_RESOLVE_DIV=30)
Divergence-траектория (диагностика) вскрыла: warmup-спайк **98% node_miss / pos_miss 88% / manhattan
0.9** — систематический **сдвиг на ~1 клетку** (delay), повальный но малый. Здоровый прогон переживает,
замёрзший — стойлит на спайке → каскад. Механизм (2 самоусиливающихся цикла): worker набирает фон
ТОЛЬКО пока флот движется; чуть встал → тики пустые → worker голодает → block 250ms → dead-тик → стоит.

**Фикс — атаковать ТРИГГЕР, не каскад:** когда predicted-план разошёлся (>30% агентов), пересчитать
СИНХРОННО на ФАКТ-состоянии (как SYNC_STEP, надёжный 33k) → план совпадает с реальностью → флот не
спотыкается → остаётся в «зелёном цикле». Механизм `LORR_STEP_SYNC_RESOLVE_DIV` уже был в коде (default-off).

**A/B (fulfill-B STEP, 10k, p2×t16, 2026-07-19):**
| predictor | div=-1 (off) | div=30 (fix) | dead_frac off→fix |
|---|--:|--:|--:|
| OPTIMISTIC | **432** ❄️ | **36423** ✅ | 0.666→0.001 |
| PESSIMISTIC | **1250** ❄️ | **36524** ✅ | 0.667→0.001 |
| SMART | 36393 (lucky) | 36469 ✅ | норма |

**Контроль замёрз 2/3, фикс здоров 3/3**, throughput не пострадал. Костыль (выбрасывает worker-план +
re-solve с нуля). Юзер: лучше 2 развилки (todo/63) — (1) predictor + меньше LEAD X; (2) warm-start +
LNS-подгонка.

### ✅✅ РАЗВИЛКА 1: LEAD X=2 + SMART — фикс БЕЗ костыля (лучше sync-resolve)
Свип LEAD X={1,2,3} × {SMART,PESS}, sync-resolve OFF, divergence-метрики (fulfill-B STEP 10k p2×t16):
| X | node_miss (steady) | manhattan | SMART | PESSIMISTIC |
|--:|--:|--:|--:|--:|
| 1 | 0.5% | 0.00 | 36015 ✅ | 35777 ✅ |
| **2** | **1.2%** | 0.01 | **36756** ✅ | **36681** ✅ |
| 3 (STEP) | 2.2% | 0.02 | 35868 ✅ | **1853** ❄️ |

**Подтверждено по метрикам:** (1) меньше X → ниже node_miss (короче горизонт = точнее предсказание:
0.5→1.2→2.2%); (2) freeze ТОЛЬКО на X=3+PESS (divergence 2.2% ближе к порогу срыва, PESS усугубляет);
(3) **золотая середина X=2**: throughput 36.7k **ВЫШЕ STEP ~36k** + низкий divergence + не мёрзнет;
(4) SMART надёжнее PESS на высоком X. **⇒ LEAD_STEP X=2 + SMART = фикс без sync-resolve, throughput
выше STEP.** ⏳ Подтверждаю надёжность X=2 (X={2,3}×3 предиктора), затем кросс-мап + дефолт per-map.

**Новая ведущая гипотеза:** freeze introduced/unmasked самим удалением AIMD (planning-54).
Историч. fulfill-B STEP был стабилен ~34-35k (С AIMD); без AIMD — стохастический gridlock ~30-50%.
AIMD-throttling бюджета, вероятно, ДЕМПФИРОВАЛ congestion-attractor (консервативные/синхронные
планы), а полный cap-бюджет + deep-LNS на divergent predicted-state иногда роняет в gridlock.
**⇒ «100% корректно» вероятно требует пересмотра решения «убрать AIMD целиком», а не патча
worker-miss.** Следующий шаг: подтвердить execution-механизм (motion/wait из CSV), затем — либо
gridlock-детект+recovery, либо вернуть damping (targeted budget-cap без low-X starvation).

## ✅✅ ОКОНЧАТЕЛЬНЫЙ КОРЕНЬ (2026-07-20) — метастабильность на грани solve≈move_tl

**Dead-tick код (Simulator::move, unmodifiable, eval-side):** `executor->next_command` блокируется
(harvest worker) → `diff = block − move_tl` → `while(diff>0){ move_all_wait(1); diff-=move_tl; }` —
**на каждые 100ms превышения block вставляется 1 мёртвый тик** (весь флот W, timestep++, нет движения).

**Решающие данные (fulfill-B STEP, 2 прогона ИДЕНТИЧНЫЙ конфиг div=-1, разный timing):**
| | ЗДОРОВЫЙ 36512 | ЗАМЁРЗШИЙ 20762 |
|---|--:|--:|
| block | **0 всю дорогу** | **100-142 всю дорогу** |
| node_miss | ~1.5% | скачет 15-95% |

Различие с ПЕРВОГО boundary (не посреди). **2 метастабильных аттрактора:** 🟢 worker оверлапит →
block=0 → флот едет → predicted точен → worker быстрый (самоподдержка); 🔴 worker не догнал →
block>100 → dead-тик → флот стоит → predicted мимо → congestion → solve дольше → block>100 (самоподдержка).
Развилка = cold-start timing (потому стохастика ~50%). Корень: **worker solve ≈ move_tl (грань)**;
`node_miss 99%` на iron был фазовым артефактом (manhattan=1), но в замёрзшем — реальное стойло.
**AIMD-removal (моё, planning-54) снял демпфер block≤move_tl → freeze.**

## ✅ ФИКС: cooperative solve-yield (LORR_STEP_COOP_YIELD, default ON) — идея пользователя

Executor на step-boundary выставляет worker'у hard deadline «выйди к `tick_start + move_tl − margin(20)`»
по РЕАЛЬНОМУ времени (`set_solve_yield_deadline`, utils/time). Solve-циклы (pepibtx/epibt) проверяют
`solve_should_yield()` и выходят НЕМЕДЛЕННО с лучшим планом → executor всегда забирает в пределах
move_tl → нет dead-тиков. Worker при этом использует ВСЁ время до дедлайна (максимум LNS-качества) —
не фикс-cap, не AIMD-константы. Файлы: time.hpp/cpp (atomic yield API), pepibtx_lns2/epibt (4 deadline-
проверки), executor_dispatch (tick_start + harvest set/cap/clear). SYNC/DEFAULT байт-в-байт (yield не
выставляется). ⏳ Валидация fulfill-B STEP ×3 (block должен ≤80 на всех, freeze уйти).

## ✅ РЕАЛИЗАЦИЯ: чистая deadline-модель v2 (ветка planning-54/step-deadline-model, 2026-07-20)

Директива юзера реализована полностью; budget-система удалена. Коммит `7914cd64`.

**Дизайн (coop, `LORR_STEP_COOP_YIELD` default ON):**
1. **Ключевой тик (boundary)** — только harvest: executor arm'ит `planner_solve_deadline` =
   `tick_entry + move_tl − margin(10) − transfer(10)` [=80ms] и ЖДЁТ план до `move_tl − margin`
   [=90ms]. Отсчёт от входа в `Executor::next_command` (`g_step_tick_start`) — pre-harvest
   оверхед честно внутри окна. disarm ТОЛЬКО при полученном плане; на miss дедлайн остаётся
   armed (worker обязан выйти немедленно; его stale-результат отбросит следующий launch).
2. **Launch-тик (boundary+1, `t % period == 1`)** — predict-roll (~50ms) + submit job
   (`lead_override = period−1`, mid-period freeze-предикт planning-53) + pace до 90ms.
   Boundary-тик больше НЕ несёт harvest+predict+launch разом (раньше >100ms → dead-тик
   каждый период — «бюджет-в-окно» рассинхрон, баги №1-3 задачи).
3. **Не ключевые тики** — pace busy-wait до `tick_start + 90ms`, пока planner/scheduler заняты.
4. **Worker-стоп = ТОЛЬКО armed deadline.** `end_time` job'а = safety-cap (окно + 1000ms) на
   случай «arm не случится» (конец прогона; деструктор AsyncStepPlanner тоже arm'ит перед join).
   `planner_deadline_reached(end_time)` добавлен во ВСЕ solve-циклы: pepibtx_lns2 (ALNS/MT-LNS/
   construct-раунды/set-chain), epibtx_lns (try_build/свипы/parallel_solve), epibtx_solve
   (prepass/N-phase/main/wait-retry). Раньше чеки были только в 4 местах — flagship-worker
   в MT-циклах пролетал мимо arm'а → систематический miss = корень freeze.
5. **Aux-подзадачи** (tflow/dijkstra/GoalRows recompute) слайсятся от `aux_deadline` =
   `launch + predict_depth×action_time` (честная оценка окна), НЕ от safety-cap.
6. **launch() force-arm:** если worker ещё RUNNING (после miss) — arm(now) → выходит за мс;
   disarm перед submit нового job'а. LEAD mid-period sync-fallback disarm'ит перед своим
   синхронным solve. Эскейп-путей у дедлайна нет.

**Удалено:** `LORR_STEP_EXECUTOR_WAIT_BOUND`(+`_MARGIN_MS`), `LORR_ASYNC_STEP_LNS_BUDGET_MS`,
`cap_budget_ms`/`budget_ticks`/`kHandoffMarginMs`, остатки AIMD (`StepLnsBudgetController` →
`StepWorkerHeartbeat`: только heartbeat-аккумуляторы + `last_launch_window_ms` → out.json
`budget_ms`, теперь = оценка окна). `LORR_STEP_COOP_YIELD=0` — компактная легаси-ветка
(launch на boundary, budget `period·at−20`, harvest-wait 295ms, pace 95ms).

**Ожидание по механике:** worker получает гарантированные ~(period−1)·90+80 ≈ 250ms/период
(fulfill-B) БЕЗ гонки budget-vs-окно; block ≤ 90ms всегда (боундед wait) → dead-тики
структурно исключены → оба метастабильных аттрактора схлопываются в 🟢.

### ⏳ Валидация — БЛОКИРОВАНА: сервер 84.201.171.69:2222 недоступен (2026-07-20)
`run_remote.sh` упал на ssh timeout (3 попытки, порт 2222). Запланировано по возвращении сервера:
1. fulfill-B STEP ×3 сэмпла (нейтральная ось), p2×t16, 10k: `finished ≥34-36k` все 3, `block<100`,
   `used_async=true`, `empty≈0`, не ниже LEAD X=2 (36.7k).
2. iron p1×t30 STEP, bos p2×t16 STEP — freeze должен уйти.
3. Регресс: SYNC_STEP / LEAD_STEP не задеты; `LORR_STEP_COOP_YIELD=0` = легаси.

### ✅✅ ВАЛИДАЦИЯ deadline-модели, шаг 1: fulfill-B STEP ×3 — FREEZE УШЁЛ, 3/3 здоровы
```bash
PULL_JSON=1 ./scripts/run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_SMOKE_SAMPLE=1,2,3 \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32
```
(2026-07-20, ветка planning-54/step-deadline-model, коммиты 7914cd64+d068af3b; real delay,
SMART-предиктор по дефолту; сырьё: `bench_results/fulfillB_STEP_deadline_2026-07-20/ (корень репо)`)

| сэмпл | finished | dead_frac | used_async | block mean/p95/max | empty mean | node_miss | solve mean |
|--:|--:|--:|--:|--:|--:|--:|--:|
| 1 | **36456** | 0.0006 | 3330/3334 | 80.1/83/261 | 3.3 | 1.2% | 243ms |
| 2 | **36379** | 0.0006 | 3332/3334 | 78.6/79/186 | 3.0 | 1.2% | 247ms |
| 3 | **36551** | 0.0000 | 3333/3334 | 79.0/79/81 | 0.0 | 1.2% | 245ms |

**Все критерии успеха выполнены:** finished ≥36.3k у всех трёх (старый STEP: ~50% сэмплов
мёрзли до 1-20k; здоровые 35.9-36.5k); block mean ≈80ms = ровно спроектированный armed-exit
(80) + pickup, p95 ≤83; used_async 99.9% (единичные miss за прогон vs систематический);
empty≈0; worker пашет ПОЛНОЕ окно (solve ≈245ms при harvest-периоде ~280ms wall — overlap
работает); node_miss steady 1.2% (здоровый предикт). vs LEAD X=2 SMART репер 36756 (1 прогон):
среднее 36462 = −0.8%, в пределах шума fulfill (~1-3%); механическая цель — устранение
freeze — достигнута полностью, throughput не потерян.

### ✅ Валидация шаг 2: bos STEP ×2 — freeze ушёл
Та же команда с `--scenarios bos` (p2×t16). **16711 / 16658** finished, dead 0.0006/0.0003,
used_async 3332-3333/3334, block mean 78.6 p95 ≤80 max 96-158, empty ≈0. Уровень LEAD1-
воркараунда (16.7k), СТАРЫЙ STEP мёрз 1/2. Сырьё: `bench_results/bos_STEP_deadline_2026-07-20/` (корень репо).

### Решение по сабмиту (2026-07-20): LEAD-воркараунды сняты
STEP-freeze вылечен в корне → `TestConfigOverride` FULFILL_B/IRON/BOS возвращены на флагман
STEP (убраны `planner_mode=LEAD_STEP`/`step_lead_ticks`; throttle/tflow-оси сохранены).
FULFILL_C ОСТАВЛЕН LEAD X=3 — это throughput-выбор probe-свипа 2026-07-17 (+75.8% vs SYNC),
не freeze-воркараунд; LEAD-класс под deadline-моделью валидируется прокси-прогоном
fulfill-B LEAD X=2.

### ✅ Валидация шаг 3: iron STEP ×2 — freeze ушёл (после aux-фикса)
Прогон 1 (aux = depth×at = 200ms): **11757 / 8480** — БЕЗ freeze (dead≈0.001, used_async
3330/3333, block 77ms, solve 251-256ms), но −50% к реперу 22.3k. Корень: GoalRows-build
слайс на iron ужался 112→~45ms/период (reserve-150 у 200ms-окна) → эвристика не покрывала
цели → congestion без freeze. Сырьё: `bench_results/iron_STEP_deadline_2026-07-20_aux200_negative/`.

Фикс (78c6028d): aux-окно тянется до ARM'а следующего harvest'а — `aux = depth×at +
(move_tl − margin − transfer) = +80ms` → паритет с легаси budget = period·at−20.

Прогон 2 (aux-фикс): **22249 / 22300**, dead 0.0012, used_async 3330/3333, block mean 79
p95 81, empty 9/10000. Уровень золотого репера LEAD X=2 (22.3k), freeze 0/2 (старый STEP
мёрз ~50%). Сырьё: `bench_results/iron_STEP_deadline_2026-07-20_auxfix/`.

## ИТОГ КАМПАНИИ (2026-07-20): deadline-модель шипнута, флагман снова единый STEP
| карта | сэмплы finished | freeze | старый STEP |
|---|--:|--|--|
| fulfill-B | 36456 / 36379 / 36551 | 0/3 | ~50% freeze |
| bos | 16711 / 16658 | 0/2 | 1/2 freeze |
| iron | 22249 / 22300 | 0/2 | ~50% freeze |
LEAD-воркараунды (B X2 / iron X2 / bos X1) сняты; fulfill-C остаётся LEAD X=3 (throughput-выбор).
