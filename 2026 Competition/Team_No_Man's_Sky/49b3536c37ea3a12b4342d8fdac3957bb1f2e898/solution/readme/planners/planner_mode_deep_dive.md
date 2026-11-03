# Planner mode deep-dive: почему TICK < STEP/SYNC_STEP у EPIBTX

> Исследование 2026-06-22. Цель — строго, по коду и данным, разрешить парадокс:
> если звать EPIBTX **каждый тик** (TICK), у планера «больше FPS», он должен быть
> динамичнее — но по факту TICK даёт **меньше** throughput, чем STEP/SYNC_STEP,
> которые зовут планер реже (раз в `action_cost` тиков на step-boundary).
>
> **Короткий ответ (доказан ниже):** дело **не в частоте вызова**, а в **периоде
> commitment'а**, и его оптимум **зависит от размера карты**. Контролируемый опыт —
> внутри одного режима, одна крутилка: `SYNC_STEP(period=1)` = 51327 vs
> `SYNC_STEP(period=action_cost)` = 59878 (+17%, тот же код) — изолирует именно
> «коммить план на примитив». `TICK ≡ SYNC_STEP(period=1)` (оба зовут
> `next_command_micro_planner` каждый тик; 51857 ≈ 51327 — это проверка, что TICK
> в режиме period=1, а не отдельное доказательство).
>
> На **больших** картах (rand 64×64 / tunnel) commit выигрывает: EPIBTX —
> ограниченная по времени эвристика, пересчёт каждый тик не находит лучше, а ломает
> координацию на длинных путях → TICK тратит ходы на повороты (см. §4). На
> **крошечной** карте (simple = **3×3**, до 8 агентов на 9 клетках = 89% занятости,
> т.е. МАКСИМАЛЬНАЯ коллизия, НЕ «разрежено») наоборот: задача настолько мала, что
> EPIBTX решает её целиком почти оптимально каждый тик (solve≈0 мс), а
> закоммиченный план живёт период=`action_cost`=10 и устаревает за 1 шаг → TICK
> (реактивный replan от реальных позиций) разруливает плотную перестановку лучше,
> и его перевес **растёт с числом агентов** (simple-8: TICK 53 vs SYNC 19). Агрегат
> взвешен по большим картам (maze-A/B+room-A/B+rand-A/B/C/D 45–54k vs simple 1k), поэтому «в сумме» TICK
> хуже.
>
> ⚠️ Правка 2026-06-22: ранняя версия этого файла называла simple «разреженной» —
> это ОШИБКА (simple = 3×3, гипер-плотная, но крошечная). Верная ось — **размер
> карты / как быстро устаревает план**, а не congestion.

Индекс mode-исследований — [`results_mode_campaign.md`](results_mode_campaign.md)
(кампания mode×family), [`results.md`](results.md) (общий индекс). Этот файл —
механизм каждого режима по коду + локализация парадокса по данным +
контр-эксперименты.

---

## 1. Механизм каждого режима (по коду, `file:line` — не по табличкам в .md)

Точка диспатча — `Executor::next_command` (`solution/src/executor/executor_dispatch.cpp:3975`),
развилка по `get_config().planner.mode` на `:4081 / :4092 / :4096`.

| Ось | DEFAULT | STEP (flagship) | SYNC_STEP | TICK |
|---|---|---|---|---|
| **Когда зовётся solver** | каждый тяжёлый цикл, отдельный поток параллельно executor'у | async-worker, **на boundary** (раз в `action_cost` тиков) | **на boundary**, синхронно в main thread | **каждый тик** |
| **Состояние, что видит planner** | predicted (MCP-forward через TPG) | **PREDICTED, прокатан вперёд `action_cost` тиков** | **РЕАЛЬНОЕ** `env->system_states` | **РЕАЛЬНОЕ** `env->system_states` |
| **Инстанс planner'а** | свежий singleton (`persistent_=false`) — **ХОЛОДНЫЙ** | persistent owned (worker) — тёплый | persistent owned `micro_planner` — тёплый | persistent owned `micro_planner` — тёплый |
| **op_inherit warm-start** | ✗ (холодный) | ✓ | ✓ | ✓ |
| **Commitment горизонта** | TPG, многошаговый | **commit на весь period** | **commit на весь period** | **чистит+перезаписывает каждый тик, исполняется только front** |

Ключевые места в коде:

- **`step_boundary_period`** (`executor_dispatch.cpp:2869-2877`): период boundary =
  `LORR_STEP_PERIOD` либо `max(1, action_cost)`. То есть **по умолчанию period =
  `action_cost`** (= `env->max_counter`, длительность одного примитива в тиках).
- **SYNC_STEP** (`:3082-3122`): на non-boundary тиках просто `agent_command=GO` и
  `return` (`:3108-3114`) — Simulator консумит закоммиченный `staged_actions`. На
  boundary (`:3101`) зовёт `next_command_micro_planner` (`:3117`). **Solver
  работает только на boundary**, между boundary агенты идут по закоммиченному
  горизонту.
- **TICK** (`:4096-4098`): `next_command_micro_planner` **каждый тик**.
- **`next_command_micro_planner`** — общий для SYNC_STEP и TICK:
  - снимает Robots из **РЕАЛЬНОГО** `env->system_states` (`:1243`), НЕ из
    predicted `curr_states`; для EPIBTX `clean_state=false` (`:1237`) → передаёт
    реальные counter/current_action/delay (in-progress примитивы);
  - solver → `horizon` (`:1267`);
  - **чистит и заново пишет ПОЛНЫЙ горизонт в `staged` каждый вызов** (`:1402-1415`):
    `sim_staged[ui].clear()` затем push всего `horizon[ui]`. `stable_plan`
    (carryover) — **default OFF** (`:1370-1376`). То есть в TICK depth-3 горизонт
    пишется, но на следующем тике **стирается и пересчитывается** → исполняется
    только `front` (depth-0), depth-1/2 выбрасываются.
- **STEP** (`:3141`): на boundary `poll()` готовый horizon от worker'а,
  запущенного на boundary T−period (`:3259`); пишет в `staged`. Worker
  запускается в `launch_async_step_solve_after_guard` (`:2886`) и снимает
  **PREDICTED-состояние, прокатанное вперёд** `predict_states_after_action_cost_multitick`
  (`:2969`) — мини-симулятор, гоняющий каждого агента `period` тиков по его
  staged-горизонту. Итог: горизонт, исполняемый в `[T, T+period)`, посчитан от
  ожидаемого состояния на `T+period`, и применён через период задержки.
- **persistent / warm**: `run_micro_solver` держит **function-static
  `micro_planner`** (`:1058-1068`), построенный один раз через `make_planner` →
  `persistent_=true` → `epibtx_persistent_round` (`planner_dispatch.cpp:752-845`)
  с op_inherit. То есть **TICK и SYNC_STEP — тёплые пути** (state переносится
  между вызовами). **DEFAULT — единственный ХОЛОДНЫЙ** для EPIBTX
  (`planner_dispatch.cpp:888-895`, `persistent_=false` → свежий solver каждый
  вызов) — поэтому DEFAULT и худший.

### Два наивных предположения о причине — ОПРОВЕРГНУТЫ кодом
- ❌ «TICK теряет warm-start / op_inherit» — НЕТ. TICK идёт через тот же
  persistent `micro_planner` + `epibtx_persistent_round` + op_inherit (default
  `true`, `config.hpp:1600`), что и SYNC_STEP. Холодный — DEFAULT, не TICK.
- ❌ «TICK кормит планер худшими данными» — НАОБОРОТ. TICK даёт **реальное**
  состояние синхронно; STEP даёт **предсказанное** и применяет на период позже.
  У TICK данные «свежее», и он всё равно проигрывает (ср. контрфакт SIM_SYNC в
  [`results_step_lns.md`](results_step_lns.md): дать planner'у реальные позиции —
  не панацея).

### EPIBTX-горизонт — что именно выкидывает TICK
- depth = 3 (`config.hpp:1383`); одна «операция» = до 3 примитивов
  (`operations.cpp:147-165`), один примитив физически длится `action_cost` тиков.
  Итого один solve даёт горизонт ≈ `3 × action_cost` тиков
  (`time_slots_ = depth × action_cost_`, `epibtx.cpp:2492`).
- Резервирование **depth-индексированное**: `used_pos[pos][depth]`,
  `used_edge[edge][depth]` (`epibtx.hpp:131,134`, заполняется в `add_path`
  `:1411-1430`) — это настоящая 3-глубокая space-time координация между агентами,
  а не 1-шаг. **Commitment этого горизонта на `action_cost` тиков — и есть та
  ценность, которую TICK выбрасывает**, пересобирая план каждый тик.

> **`action_cost` (agentMaxCounter) НЕ равен 1** на этих картах (из `out.json`):
> **simple=10, tunnel=5, maze-A/B+room-A/B+rand-A/B/C/D rand-A/B/C/D=5/10/3/5, maze=10/5, room=3/10**.
> Значит `boundary_period = action_cost = 5..10`, и **TICK зовёт solver в 5–10×
> чаще**, чем SYNC_STEP, при этом каждый раз выбрасывая `action_cost`-длинный
> закоммиченный горизонт.

---

## 2. Локализация парадокса по данным (EPIBTX, op_inherit=1 = flagship)

Источник: `bench_results/epibtx_modes_inherit_20260622/` (29 сценариев, 10000
тиков, real delay, p16×t1, scheduler/exec/guidance = CONFIG-дефолты).

### Throughput (finished, Σ по группам)
| mode | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | wait_share |
|------|-----:|-----:|------:|-----:|---:|
| DEFAULT | 979 | 3981 | 35763 | 40723 | 0.338 |
| STEP | 839 | 4219 | 51956 | 57014 | 0.346 |
| SYNC_STEP | 976 | **4752** | **54150** | **59878** | 0.324 |
| TICK | **1085** | 4491 | 46281 | 51857 | **0.290** |

**TICK — ЛУЧШИЙ на simple (3×3, до 8 агентов на 9 клетках = крошечная карта,
гипер-плотная), но −15% на maze-A/B+room-A/B+rand-A/B/C/D и −5.5% на tunel.** Дефицит TICK привязан к
**большим** картам; на крошечной 3×3 TICK выигрывает тем сильнее, чем плотнее
коллизия (simple-8: TICK 53 vs SYNC 19, +179%; см. §4.4). Ось — размер карты, не
congestion как таковой.

### Покомпонентно (среднее по группе)
| group | metric | DEFAULT | STEP | SYNC_STEP | TICK |
|---|---|--:|--:|--:|--:|
| **maze-A/B+room-A/B+rand-A/B/C/D** | motion_ratio | 0.433 | 0.492 | 0.476 | 0.473 |
| | wait_share | 0.347 | 0.213 | 0.231 | **0.201** |
| | f_reject_rate | 0.001 | 0.021 | 0.022 | 0.026 |
| | stuck_pct_500t | 0.5 | 0.0 | 3.59 | 1.5 |
| **tunel** | f_reject_rate | 0.001 | 0.035 | **0.008** | **0.099** |
| | wait_share | 0.385 | 0.429 | 0.390 | 0.371 |

**Два «дымящихся ствола»:**

1. **maze-A/B+room-A/B+rand-A/B/C/D: TICK движется столько же (motion_ratio 0.473 ≈ SYNC 0.476), ждёт даже
   МЕНЬШЕ всех (wait 0.201), ошибок не больше — но финиширует на 15% меньше.**
   Агенты двигаются, но не доезжают до целей → **непродуктивный churn /
   осцилляция**, а не «адаптивность». «Низкий wait + низкий throughput» —
   классический признак того, что движение не направленное.
2. **Tunel: `f_reject_rate` у TICK = 0.099 против 0.008 у SYNC_STEP (×12).** В
   узком коридоре TICK без commitment'а раз за разом планирует F, который
   ActionModel отвергает (встречный/sweep-conflict): каждый тик оба агента
   пере-решают без закоммиченной договорённости → head-on → reject. SYNC коммитит
   скоординированный примитив → 0.8% reject.

---

## 3. Контр-эксперимент: commitment vs частота (РЕШАЮЩИЙ)

Лестница периода `SYNC_STEP(N)` (`LORR_STEP_PERIOD=N`) + TICK; данные:
`bench_results/epibtx_step_period_20260622/` (N=1,2,4,8) + default(=action_cost) и
TICK из `epibtx_modes_inherit_20260622/`. EPIBTX, op_inherit=1.

| режим | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | **TOTAL** | tunel f_reject |
|------|-----:|-----:|------:|-----:|---:|
| SYNC_STEP **N=1** (каждый тик) | 1089 | 4451 | 45787 | **51327** | 0.099 |
| SYNC_STEP N=2 | 1076 | 3947 | 40295 | 45318 | 0.119 |
| SYNC_STEP N=4 | 956 | 3403 | 39835 | 44194 | 0.128 |
| SYNC_STEP N=8 | 853 | 3287 | 34460 | 38600 | 0.039 |
| **SYNC_STEP N=action_cost** (commit, default) | 976 | 4752 | **54150** | **59878** | **0.008** |
| **TICK** (каждый тик) | 1085 | 4491 | 46281 | **51857** | 0.099 |

**Выводы (доказательство парадокса):**

1. **TICK ≡ SYNC_STEP(period=1).** 51857 ≈ 51327 (Σ29, 1% — в шуме). Покомпонентно
   тоже: maze-A/B+room-A/B+rand-A/B/C/D 46281≈45787, tunel 4491≈4451, simple 1085≈1089, **f_reject
   идентичны 0.099**. То есть TICK — это просто `SYNC_STEP` в пределе period→1,
   достигнутый через другой code-path. **Частота вызова сама по себе ничего не
   объясняет** — два «каждый тик» режима совпадают.
2. **Commitment решает:** `SYNC_STEP(period=action_cost)` = 59878 ≫ period=1 =
   51327 (**+17%**). На maze-A/B+room-A/B+rand-A/B/C/D +18% (54150 vs 45787), на tunel +7% (4752 vs 4451),
   и `f_reject` падает 0.099→0.008 (×12). Закоммитить скоординированный
   `action_cost`-длинный горизонт — и есть выигрыш.
3. **На simple лестница ПЕРЕВОРАЧИВАется:** period=1/TICK (1089/1085) > commit
   (976). Причина — НЕ «разрежено» (simple = 3×3, до 89% занятости, гипер-плотно),
   а **размер**: задача крошечная → EPIBTX решает её целиком почти оптимально
   каждый тик, а commit на период=`action_cost`=10 устаревает за 1 шаг на
   волатильной 89%-доске → реактивный replan лучше. Перевес TICK тут **растёт с
   коллизией** (см. §4.4). Агрегат взвешен по большим картам (maze-A/B+room-A/B+rand-A/B/C/D 54k из 60k),
   поэтому TICK проигрывает «в сумме».
4. **Фиксированные N=2,4,8 хуже и period=1, и period=action_cost** — потому что
   `period=action_cost` фазово выровнен с завершением примитива (planner решает
   ровно когда агент освобождается, counter→0), а дефолт `=action_cost`
   подбирается **по-картно** (rand-C=3, maze-A=10…), чего фиксированный N не
   может. Это объясняет, почему «реже планировать» (STEP-N свип в
   [`results_mode_campaign.md`](results_mode_campaign.md)) монотонно вредит, но
   `period=action_cost` — оптимум, а не «чем чаще тем лучше».

> Почему TICK не катастрофа (−14%, не −50%): mid-primitive агенты физически
> заблокированы Simulator'ом (counter≠0 → ActionModel форсит продолжение), так
> что TICK не может «дёргать» уже едущего агента — он лишь пере-решает
> **свободных** (counter=0). Плюс op_inherit мягко смещает к прошлому плану.
> Поэтому TICK ≈ «миопичное решение в каждый свободный момент без commitment'а»,
> а не полный хаос.

---

## 4. Per-tick сырьё: real vs planned vs executed (буферизованный trace)

Инструмент — новый env-гейтнутый буферизованный trace (default-off, без I/O в
горячем цикле: копит срез в память, по закрытии окна один detached-поток пишет
ОДИН json) в `next_command_micro_planner` (`executor_dispatch.cpp`, блок «(9)»):
`LORR_MICRO_AGENT_TRACE=1`, `LORR_MICRO_AGENT_TRACE_TICKS=N` (окно),
`LORR_MICRO_AGENT_TRACE_AGENTS=K`. Поля на (тик×агент): `loc/ori/cnt/max/cur/delay`
(реальное состояние, что увидел EPIBTX), `first` (первое действие плана), `hor`
(весь горизонт), `staged` (что ушло в Simulator), `task/target` (цель). Executed
восстанавливается из дельты `loc/ori` соседних тиков. Парсер —
[`scripts/analyze_micro_agent_trace.py`](../../../scripts/analyze_micro_agent_trace.py).

Прогон (`bench_results/epibtx_planner_mode_trace_20260622/`): EPIBTX, 10000 тиков,
real delay, p4×t1, `LORR_MICRO_AGENT_TRACE_TICKS=400`, на tunnel-12 (коридор, n=12)
и rand-A (`random-64-64-10`, n=1500); оба `action_cost=5`.

### 4.1. Свежий замер (консистентность с кампанией)
| scenario | TICK | SYNC_STEP | Δ |
|---|---:|---:|---:|
| tunnel-12 | 496 | 513 | **+3.4%** SYNC |
| rand-A | 11745 | 12934 | **+10.1%** SYNC |

Воспроизводит дефицит TICK на maze-A/B+room-A/B+rand-A/B/C/D.

### 4.2. КУДА уходит «лишний FPS» TICK — в rotation-thrashing, не в прогресс
Сравнимые per-agent-tick метрики (из CSV, считаются по фактическим действиям —
НЕ зависят от cadence сэмплирования):

| метрика | rand-A TICK | rand-A SYNC | tunnel TICK | tunnel SYNC |
|---|---:|---:|---:|---:|
| `motion_ratio` (доля forward) | 0.446 | **0.471** | 0.389 | 0.390 |
| `rotation_overhead` | **0.861** | 0.707 | **0.928** | 0.872 |
| `wait_share` | 0.165 | 0.191 | 0.247 | 0.267 |

**Независимое подтверждение из СЫРОГО trace** (посчитано напрямую по таймлайнам
`loc/ori` 64 агентов × 400 тиков, не из CSV-метрики):

| | forward-завершений | rotation-завершений | **rot/fwd** |
|---|---:|---:|---:|
| rand-A **TICK** | 2272 | 2000 | **0.88** |
| rand-A **SYNC** | 2350 | 1710 | **0.73** |
| tunnel **TICK** | 351 | 327 | 0.93 |
| tunnel **SYNC** | 383 | 341 | 0.89 |

**Вывод:** TICK ждёт даже МЕНЬШЕ (wait 0.165 < 0.191), но делает БОЛЬШЕ поворотов
на единицу продвижения (rot/fwd 0.88 vs 0.73 на rand-A — два независимых источника
сходятся) и МЕНЬШЕ forward'ов (2272 < 2350). Это и есть «непродуктивный churn» из
§2: агенты не простаивают — они **крутятся на месте** (orientation-thrashing)
вместо скоординированного движения вперёд → меньше финишей.

**Почему именно повороты:** свободные моменты агентов (`cnt==0`, можно решать) в
TICK **расфазированы** (каждый освобождается на своём тике), и план не
закоммичен — поэтому при своём решении агент видит соседей mid-primitive без
закоммиченного depth-горизонта (`used_pos[pos][depth]` пересобирается с нуля
каждый тик). Решение принимается против несогласованной картины → конфликтный
выбор разрешается поворотом/уступкой, а не прогрессом. В SYNC решения
**сбатчены на глобальном boundary** с закоммиченными depth-резервами → агенты
координируются по тому, ГДЕ соседи БУДУТ → меньше поворотов, больше forward.

### 4.3. «Лишний FPS» в основном тратится на ЗАблокированных агентов (сырьё)
Пример из rand-A·TICK (agent 18): TICK зовёт solver каждый тик, но mid-primitive
агент физически заблокирован Simulator'ом (`cnt`≠0 → ActionModel форсит
продолжение), поэтому `first` не меняется 4 тика из 5:
```
t=0 loc=504 cnt=0/5 first=F     ← свободен, решил F
t=1 loc=504 cnt=1/5 first=F     ← LOCKED (форс продолжения F)
t=2 loc=504 cnt=2/5 first=F     ← LOCKED
t=3 loc=504 cnt=3/5 first=F     ← LOCKED
t=4 loc=504 cnt=4/5 first=F     ← LOCKED
t=5 loc=505 cnt=0/5 first=C     ← примитив завершён, новое решение
```
То есть `(ac−1)/ac ≈ 80%` per-tick solve'ов TICK пере-решают **заблокированных**
агентов (no-op для них) — «лишний FPS» здесь буквально холостой. Вред — на
оставшихся свободных моментах (см. 4.2). Для сравнения SYNC_STEP·rand-A снимает
срез только на boundary (`t=0,5,10,…`) — каждый раз свободное решение после
завершённого примитива.

> Honest caveat: метрика `changed_first` из парсера (доля «первое действие
> поменялось у свободного не-сдвинувшегося агента») **смещена cadence'ом** — TICK
> сэмплируется каждый тик, SYNC раз в `ac`, поэтому знаменатели несопоставимы
> напрямую (TICK 0.261 vs SYNC 0.752 — артефакт, не вывод). Сравнимый сигнал —
> `rotation_overhead` и rot/fwd из сырья (4.2), они per-action.

### 4.4. Почему TICK ЛУЧШИЙ на simple — размер карты, не «разрежённость»
`simple.map` = **3×3 (9 клеток)** (`example_problems/simple.domain/maps/simple.map`:
`height 3 width 3`); simple-1..8 = 1..8 агентов → simple-8 = **89% занятости**, т.е.
МАКСИМАЛЬНАЯ коллизия из всех групп (maze-A/B+room-A/B+rand-A/B/C/D rand-64-64 ≈ 37%). Перевес TICK тут
**растёт с числом агентов** (per-scenario, op_inherit=1):

| simple-N (агентов) | TICK | SYNC_STEP | TICK vs SYNC |
|---|---:|---:|---:|
| 1 | 89 | 78 | +14% |
| 4 | 186 | 173 | +8% |
| 6 | 152 | 150 | +1% |
| 8 (89% заполнено) | **53** | **19** | **+179%** |

На simple-8 SYNC почти встаёт колом (19) — commit на период=`action_cost`=10 на
89%-доске устаревает за 1 шаг → агенты идут по мёртвому плану. TICK решает
крошечную задачу целиком почти оптимально каждый тик (solve≈0 мс) от реальных
позиций → реактивно разруливает плотную перестановку. **Ось — размер карты (можно
ли решить оптимально за вызов + как быстро устаревает план), а не congestion:**
на toy-3×3 короткий период выигрывает (и `SYNC_STEP(period=1)`=1089 ≈ TICK 1085 >
`SYNC_STEP(period=10)`=976 — подтверждает, что дело именно в слишком длинном
периоде), на больших картах — commit.

### 4.5. «Поддерживать состояние / inheritance вместо полного rebuild» — статус
Идея «не перестраивать весь план, а инкрементально» — верное направление. Что есть:

| механизм | что делает | статус | эффект |
|---|---|---|---|
| `op_inherit` (`config.hpp:1600`) | мягкий warm-start: bias скоринга к прошлому плану (`epibtx.cpp:1197`) | ВКЛ по умолч. | +7% на TICK |
| `stable_plan` (`LORR_MICRO_PLANNER_STABLE_PLAN`, `executor_dispatch.cpp:1356`) | жёстко нести несъеденный план дальше | ВЫКЛ | **−84%** в тесте (stale→коллизии) |
| `EPIBTX_MICRO` (`info.hpp:41`) | планер именно «per-tick + inheritance of operations» (+ `EPIBTX_TICK_MICRO` `:53`) | собран | per-tick inheritance не вытеснил флагман `SYNC_STEP` |

Наивный жёсткий перенос ломается (−84%): в плотном joint-плане ход A зависит от
хода B; перенёс A, B передумал → конфликт. **Версия, что реально работает как
дисциплинированное «поддержание состояния», — commit на один примитив**
(`SYNC_STEP`, период=`action_cost`): не передумывать каждый тик, держать решение,
пока агент физически его исполняет. **Открытое направление** (не сделано):
инкрементальный joint-replan — пересчитывать только агентов, затронутых новым
событием (аналог D*/LPA* для priority-MAPF), а не весь флот; сложно, т.к. EPIBTX —
глобальный priority-solve.

---

## 5. Итог и рекомендация

**Ответ на парадокс.** «Больше FPS» у TICK — иллюзия на БОЛЬШИХ картах. EPIBTX —
**per-boundary one-shot солвер**, выдающий depth-3 space-time-резерв-горизонт; на
большой карте его ценность = **скоординированный многотактовый план, исполненный
целиком**. TICK пересобирает план каждый тик и исполняет только первый шаг,
выбрасывая depth-2/3 резерв; пересчёт 1500 агентов каждый тик не находит лучшего
решения (EPIBTX — ограниченная эвристика), а ломает координацию → ходы уходят в
повороты (rot/fwd 0.88 vs 0.73, §4) — отсюда −15% на maze-A/B+room-A/B+rand-A/B/C/D / −5.5% на tunel.
**Причина — период commitment'а, а не частота вызова:** контролируемый опыт внутри
SYNC — `SYNC_STEP(period=1)` 51327 vs `SYNC_STEP(period=action_cost)` 59878 (+17%,
тот же код, одна крутилка). `TICK ≡ SYNC_STEP(period=1)` (51857≈51327) — это лишь
проверка, что TICK в режиме period=1, не отдельное доказательство.

**Но оптимальный период зависит от карты.** На крошечной simple (3×3, до 89%
занятости) commit на период=10 устаревает за шаг, а задача решается оптимально
каждый тик → period=1/TICK выигрывает, и тем сильнее, чем плотнее коллизия (§4.4).
Флагман держит период=`action_cost`, оптимальный для больших карт, что доминируют
в счёте; на toy-simple он проигрывает, но там абсолютные числа малы (1k vs 54k).

**Как и где звать EPIBTX, какими данными кормить (по данным):**
- **Период = `action_cost`** (фазово выровнен с завершением примитива) —
  оптимум. Не чаще (TICK/period=1 = непродуктивный churn в заторе), не реже
  (stale plan, idle). Это и есть дефолт `step_boundary_period`.
- **Коммитить горизонт** на весь примитив (так делают STEP/SYNC_STEP), не
  пересобирать каждый тик.
- **Данные — РЕАЛЬНОЕ состояние синхронно (SYNC_STEP)** на мелких/средних
  картах: real ≥ predicted (SYNC_STEP=59878 > STEP=57014 на Σ29). STEP (async +
  predicted) нужен там, где нельзя блокировать main-поток (крупные fulfill) — там
  его predicted-горизонт окупается, см. [`step_vs_sync_fulfill.md`](step_vs_sync_fulfill.md).
- **TICK для EPIBTX — НЕ использовать как дефолт** (rank 3/4; лучше только на
  simple). Если когда-нибудь понадобится per-tick реактивность — её надо делать с
  **commitment'ом** (как `SYNC_STEP(period=action_cost)`), а не голым re-solve.

Флагман уже на этом оптимуме: `planner.mode = STEP`, `period = action_cost`
(`config.hpp:1378`); лучший по бенчу — `SYNC_STEP` (синхронный, real state).

---

## 6. Улучшение: как заставить TICK набирать сильно лучше (+14.5%)

Кампания `loop_ideas/tick_improve/` (iter1-5). Цель — поднять TICK-скор. Раз
дефицит = отсутствие commitment (§3), пробовали добавить его. Что НЕ сработало
(всё ломает/убирает joint-оптимизацию EPIBTX):
- **iter1 executor carryover** (`LORR_MICRO_PLANNER_STABLE_PLAN`, нести непустой
  staged) → **−23%**: cherry-pick кто несёт старый план рвёт joint-координацию.
- **iter2 solver freeze** (`LORR_EPIBTX_FREEZE_COMMITTED`, помечать mid-primitive
  агентов `skipped_init_`) → **−5%**: резерв спекулятивного depth-tail зря
  блокирует свободных + заморозка 80% агентов убивает joint re-opt.
- **iter4 early-resolve** (дивергентный ранний re-solve) → тупик, любой порог хуже.

Что СРАБОТАЛО — **adaptive whole-fleet commitment** (`LORR_TICK_ADAPTIVE_COMMIT=1`,
`executor_dispatch.cpp::next_command_tick_adaptive_commit`): в TICK-режиме коммитим
joint-план как SYNC (re-solve ВСЕГО флота на primitive boundary `ts%action_cost==0`,
между — GO по закоммиченному staged; `process_new_plan_micro` не чистит staged),
плюс STALE_FLUSH (default-on под флагом, un-stick отвергнутого committed-F). НЕ
per-agent cherry-pick → joint-opt сохранён.

| config (within-run, EPIBTX, Σ29) | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | Σ29 | vs TICK |
|---|---:|---:|---:|---:|---:|
| plain TICK | 1085 | 4469 | 45771 | 51325 | — |
| commit-TICK (boundary) | 998 | 4312 | 49935 | 55245 | +6.5% |
| **commit-TICK + STALE_FLUSH** | 994 | 4784 | 53621 | **59399** | **+14.5%** |
| SYNC_STEP (same-build ref) | ~1004 | ~4790 | ~54256 | ~60049 | +15.8% |

**commit-TICK+STALE_FLUSH = 59399 ≈ SYNC_STEP (~60049) в пределах шума** →
TICK поднят с 51857 до SYNC-уровня (+14.5%). Подтверждает §3/§5: дефицит TICK был
на 100% = отсутствие whole-fleet commitment, не частота. Включить:
`LORR_PLANNER_MODE=TICK LORR_TICK_ADAPTIVE_COMMIT=1` (всё default-off у флагмана
STEP → байт-в-байт). Потолок commit-подхода = SYNC (по конструкции commit-TICK ≈
SYNC); превзойти SYNC потребует вернуть plain-TICK реактивность на simple без
потери commit на maze-A/B+room-A/B+rand-A/B/C/D (open: per-map adaptive period по волатильности /
incremental joint-replan).
