# 60. Качественный редизайн: формула приоритета агентов + многокомпонентная метрика LNS

> **Флаг юзера 2026-07-16.** «Сделать всё качественно: (1) хороший AgentPriority — качественная
> формула приоритета агента; (2) качественная метрика для LNS-оптимизации — она может состоять
> из НЕСКОЛЬКИХ чисел, объединённых формулой; попробовать разные формулы/параметры. Тест: EPIBTX
> и флагман PEPIBTX_LNS на **fulfill-A**; dense — как закрепление.»
>
> Умбрелла над [58](58_agent_priority_lns_fix.md) (узкий env-фикс/локализация AgentPriority),
> [12](12_lns_objective_metric.md) (определение метрики + её слабости), [32](32_objective_package.md)
> (очередь objective-флагов), [42](42_agent_priority_delay_lns.md) (delay-seed LNS). Эта задача —
> не «починить регресс» (это 58), а **спроектировать заново качественно** обе связанные вещи.
>
> **Контекст.** Текущий флагман **#79 `190d466` = 10.179** едет с `agent_priority_enable=false`
> (откат к старому rank-градиенту — восстановил fulfill-C +25% / fulfill-A +12.8% после регресса
> #77/#78). Т.е. и приоритет, и метрика сейчас — СТАРЫЕ, тюненные месяцами, но упёршиеся в
> потолок. Цель задачи — превзойти их, а не воспроизвести.

---

## Часть 0 — Что уже установлено по коду (фундамент, не пересматривать)

Разобрано 3-агентным ревью 2026-07-16 (по телам функций, не комментариям).

### `robot_power` кормит ДВА пути одновременно — корень всей хрупкости

Один вектор `robot_power[r]` идёт и в **порядок сборки** (кто выигрывает захват клетки в
PIBT-проходе), и в **целевую функцию LNS**. Поэтому любая правка приоритета, помогающая
порядку, может ломать objective (LNS начинает оптимизировать вес недостижимых/застрявших) —
ровно так регрессировали AWM (task 24, γ+2 = fulfill-A −4%), history-boost (#63, maze −16%),
AgentPriority (#77, fulfill-C −28%). **Первый архитектурный выбор задачи: развязать эти два
пути** (разные веса для порядка и для метрики), тогда их можно тюнить независимо.

Якоря:
- Порядок: `epibtx.cpp:1139-1141` (re-sort DESC by power), `epibtx_build.cpp:61`.
- Метрика: `epibtx_score.cpp:1095-1097` — `cur_score += diff·robot_power[r]`.

### Что оптимизирует LNS СЕЙЧАС (метрика)

```
cur_score = Σ_r  robot_power[r] · ( get_smart_dist(r, WAIT) − get_smart_dist(r, desired_op) )
```
(`epibtx_score.cpp:1095-1097`). Это **одношаговый, сепарабельный, чисто индивидуальный**
взвешенный прогресс к цели. `get_smart_dist(r,op)` = `smart_dist_dp[r][op]`, заполняется
`get_smart_dist_IMPL` (`score.cpp:60-1078`), база = `HM(endpoint_op → target)`. WAIT/ROTATE не
двигают клетку → `diff≈0`; FORWARD к цели → `diff>0`; ход ОТ цели → `diff<0`. **Явного штрафа
за WAIT / бонуса за FORWARD в ядре нет** — только через изменение HM.

LNS-accept (`pepibtx_lns2.cpp`): дельта цепи строится телескопически теми же членами
(`:644-645` add, `:688-689` remove), accept = `chain_consider` (`:693-701`): по дефолту
**строгий hill-climb** (`score_delta ≥ −1e-6`; `lns_anneal_tol=0` config.hpp:3660,
`alns_base_tol=0`). Один скаляр. Commit `cur_score += score_delta` (`:926`).

### 🔑 Критический факт: convoy-член УЖЕ есть, но ОТКЛЮЧЁН ОТ ФЛАГМАНСКОГО LNS

`OBJ_FOLLOW` (`score.cpp:1099-1148`) — буквально «паровозик»: бонус `+λ` за вход в клетку, где
сейчас стоит сосед того же направления. `OBJ_ARRIVE` (`score.cpp:1151-1170`) — бонус за
endpoint, реально доводящий до цели. **НО оба живут только в `update_score`, а флагманский
MT-LNS считает дельту исключительно по `smart_dist_dp` и `update_score` НЕ вызывает.** →
convoy/arrive влияют максимум на construction-seed, а на destroy-repair (то, что ты хочешь
обогатить) — **НЕТ**. Когда `follow_bonus` тестили и отвергли (tunel −8.8%, `epibtx_snap/iter3`)
— его мерили в месте, которое флагманский LNS игнорирует. **Идея «паровозик» по сути ещё не
проверена в правильной точке.**

### Две точки интеграции любого нового члена метрики

- **`get_smart_dist_IMPL`** (`score.cpp:60-1078`, per-op cost) → автоматически в `smart_dist_dp`
  → в LNS. Для членов, зависящих только от собственной op агента.
- **`chain_add_path`/`chain_remove_path`** (`pepibtx_lns2.cpp:605-691`) → для **взаимных**
  членов (convoy, yield, congestion — зависят от других агентов), добавлять телескопически.
  **⚠ Обязательно читать только статический снапшот `pos_to_robot_`, НЕ LNS-варьируемые
  `used_pos`/`used_edge`** — иначе член не откатится корректно на chain-rollback (F2-ловушка,
  `epibtx_snap/iter3/OBJ_SPEC.md`).

### Уже испробованные оси приоритета/метрики (НЕ повторять вслепую)

| ось | исход | источник |
|---|---|---|
| `robot_power_exponent` (rank^exp) | exp=3 малые / 2 warehouse = текущий тюн | epibtx.cpp:956-964 |
| `uniform_power` | rand +6.3% (shipped RANDOM-only); maze/room −14..16% | todo/11 |
| AWM (adaptive weight, progress-EMA) | все no-win, γ=0 оптимум; LNS fulfill-A γ+2 −4% | campaign 24 |
| history-boost (delay/LET/stuck) | #63 NO-GO, maze −16%; shipped default-off (шум) | submission/63 |
| AgentPriority `1−d/dmax` | #77 fulfill-C −28% (dmax-старвейшн); откат #79 +25% | todo/58 |
| PriorityField PROGRAM (per-cell) | ✅ fulfill-A +12.8% (РАБОТАЕТ, зашит) — spatial | submission/54,67 |
| `follow_bonus` (convoy в update_score) | tunel −8.8% — **но мимо флагманского LNS** | epibtx_snap/iter3 |
| `path_progress` (multi-step) | в пределах шума (rand ±2.5%) | epibtx_snap/iter3 |
| TrafficFlow-follow | tunel +9.77% **без GG**; с GG на fulfill нейтрал (двойная избыточность) | trafficflow_follow_results |
| interpass-yield | flat, откачен 2026-06-12 | autoresearch_iter1 |
| admission/metering (occupancy) | шум; occupancy не отличает конвой от пробки | epibtx_lns_improve |

**Урок:** ось «приоритет-как-скалярный-вес» исчерпана (сработала только пространственная
PriorityField). Реальный неисчерпанный простор — **objective** (несепарабельные/взаимные члены),
и именно там convoy/yield недопроверены, потому что жили в отключённой от LNS точке.

### ⚠ Шумовой пол

EPIBTX_LNS недетерминирован **±2.5% между прогонами даже на dense** (гонка потоков планера, не
seed — `epibtx_snap/iter3/RESULTS.md`). Твик <1% тонет. **Нужен рычаг >5% или медиана 2 прогонов
с явным разбросом** (правило проекта: не 3-run median, максимум 2, сообщить разброс).

---

## Часть A — Качественная формула AgentPriority

Цель: формула `robot_power[r]` (для ПОРЯДКА; вес метрики — Часть B), которая лучше старого
rank-градиента и не даёт dmax-старвейшн. Всё под флагом, default = текущее (rank-градиент).

**Провалы, которых избегать (по коду):**
- Нормировка на `dmax` (один макс тика) → дальнее поле в 0 на 10k-картах (H1 старвейшн). Старый
  rank нормирует на N (число агентов) → веса размазаны по квантилям независимо от распределения.
- Перезапись `robot_power` целиком → теряется exp-тюн, aging, floor. Новая формула должна их
  **вобрать/скомбинировать**, а не выбросить.
- Дефолт next-waypoint вместо full-task ломает warehouse pickup→dropoff порядок.

**Кандидаты формулы (от консервативного к смелому):**
1. **Бленд rank+distance** (task 58 шаг 2c): `power = rank_power·(1 + λ·dist_score)` — сохраняет
   уникальный крутой rank + aging, distance как модулятор. Ближе всего к «улучшить, не заменить».
2. **Rank с непрерывной дистанцией** вместо ординального ранга: `power = ((N−rank)/N)^exp`, но
   rank считать по full-task-дистанции с anti-starvation aging-членом (вернуть выброшенный
   scheduler-aging, `planner_dispatch.cpp:380-392`).
3. **Distance с полом** (task 58 шаг 2b): `power = floor + (1−floor)·dist_score`, floor 0.1-0.3 —
   дальние не 0. Ручка `_DIST_FLOOR`.
4. **SD-priority** (task 36): порядок строго по возрастанию дистанции до цели (MD-PIBT: «PIBT с
   SD-priority неожиданно лучше при высокой плотности») — иной сигнал, ещё не гонялся.
5. **Multi-component priority**: `power = w1·progress_rank + w2·stuck_age + w3·near_goal +
   w4·on_critical_path` — несколько нормированных [0,1] компонент, объединённых весами. Ровно
   «качественная формула из нескольких составляющих». Компоненты-кандидаты: rank по прогрессу,
   возраст застоя (anti-starvation), близость к цели, лежит ли на узком месте/критическом пути.

**🎯 AgentPriority ДОЛЖНА использовать PriorityField (флаг юзера 2026-07-16).** PriorityField —
ЕДИНСТВЕННЫЙ приоритетный рычаг, доказанно работающий (fulfill-A **+12.8%**, зашит дефолтом для
fulfill: guidance ENABLE + PROGRAM, submission #54/#67). Сейчас он подключён как **слепой
post-множитель**: `agent_priority().apply(...)` (`agent_priority.hpp:108-133`) делает
`robot_power[r] *= field.get(pos)` (или decay/EMA-boost) в блоке `if (priority_field_active)`
(`epibtx.cpp:1010-1043`), **независимо** от `agent_priority_enable` (т.е. работает и в #79 с
выключенным compute). Редизайн должен сделать PriorityField **первоклассной компонентой формулы
приоритета**, а не множителем в конце:
- В multi-component формуле (кандидат A5) добавить член `w_field · priority_field_score(pos)` —
  чтобы field комбинировался с прогрессом/aging/близостью ОДНОЙ формулой, а не перезатирал их
  умножением post-factum (умножение на 0-в-незамеченной-клетке ведёт себя иначе, чем взвешенная
  сумма).
- Сохранить существующие режимы field: instant (`field.get`), decay-хвост
  (`priority_field_decay`, PEAK/EMA `priority_field_boost_ema`), turners-only (`priority_field_
  turners_only`, task 33 CORE-11) — это ручки, которые уже дают +12.8%, их не терять.
- Проверить: не двойной ли счёт, если field-компонента И в приоритете (A), И останется
  post-apply — выбрать одно место.

**Валидация Части A:** формула помогает ПОРЯДКУ — мерить с метрикой = старая (Часть B отдельно).
Первый замер ОБЯЗАТЕЛЬНО на флагмане PEPIBTX_LNS (ошибка #77 — мерили только plain EPIBTX).
**PriorityField ВКЛЮЧЁН во всех fulfill-замерах** (иначе недомер fulfill на −12.8%).

---

## Часть B — Многокомпонентная метрика LNS

Цель: заменить одношаговый `Σ progress·power` на метрику из **нескольких чисел, объединённых
настраиваемой формулой**. Каждый член — под своим `λ` (default 0 = байт-в-байт текущее), общая
метрика = взвешенная сумма. Пробовать формулы объединения и параметры.

**Компоненты-кандидаты (число на агента/цепь → в общую сумму):**

| член | что считает | точка интеграции | статус/риск |
|---|---|---|---|
| `progress` | текущий `diff·power` (прогресс к цели) | есть | база |
| `congestion` | штраф за вход в загруженную клетку (heat/tflow presence) | chain_add (снапшот!) | task 32 `_LNS_HEAT_LAMBDA` — первый несепарабельный член |
| `convoy/follow` | **бонус за вход в клетку, освобождаемую соседом того же направления** | chain_add (снапшот!) | ⚠ есть в update_score, но НЕ в LNS — зашить сюда; гейт tunnel/maze |
| `yield` | **+ малый бонус за WAIT/backward, реально разблокирующий более приоритетную цепь** | chain_add | твоя идея; сейчас уступка терпится (net-accept), но не поощряется; gameable — осторожно с accept-gate |
| `anti-headon` | штраф за soft-лобовые, проскакивающие мимо hard-edge-модели | chain_add | obj_flow.md, не гонялся в LNS |
| `arrive` | бонус за op, реально доводящий до цели (выравнивает с завершениями) | get_smart_dist или update→LNS | OBJ_ARRIVE есть, но мимо LNS |
| `soon_blocked` | штраф за продвижение позади замороженного/delayed соседа | chain_add | obj_flow.md |

**Формулы объединения (пробовать):**
- Линейная: `score = Σ_c λ_c · component_c` (простейшая, начать с неё).
- Нормированная: каждый компонент → [0,1] по своему max, затем взвесить (робастнее к масштабу).
- Условная/фазовая: разные λ на construction vs LNS-фазе, или гейт по типу карты
  (`*_RANDOM_ONLY`-паттерн, `config.cpp`) — congestion/convoy вредны на open-rand, полезны в
  коридорах.

**Обязательные инварианты (иначе LNS ломается):**
- Каждый член **телескопируется** на chain add/remove (читать `pos_to_robot_`, не `used_*`).
- accept-gate осмыслен: если добавляешь yield-reward, проверь, что он не делает score
  gameable (история score_gate — задирает one-step, рушит throughput).
- default всех λ = 0 → байт-в-байт текущий флагман (reversible).

---

## Протокол теста (спека юзера)

- **Основной стенд: fulfill-A**, оба движка — `EPIBTX` (plain) И флагман `PEPIBTX_LNS`, STEP,
  real delay, 10k, threading `--parallel 2 --threads 16` (fulfill). Каждый эффект мерить на
  ОБОИХ (ошибка #77 — только plain).
- **🎯 PriorityField ВКЛЮЧЁН на ВСЕХ fulfill-тестах** (флаг юзера): guidance ENABLE + PROGRAM
  (флагман-дефолт для fulfill, +12.8%). НЕ гонять fulfill с guidance DISABLE — это недомер
  −12.8% и невалидный baseline. Проверять по имени `logs/out/out_*.json` (guidance-ось).
- **dense — закрепление** (регресс-гард): `--scenario dense --parallel 16 --threads 1`; убедиться,
  что улучшение fulfill-A не ломает малые (tunnel/maze/room/rand — где convoy/congestion исторически
  капризны).
- Всё через `scripts/run_remote.sh` (см. [tooling/run_remote.md](../tooling/run_remote.md)), серийно,
  один build-каталог. Медиана 2 прогонов + разброс. Дельту сверять с baselines-файлом компонента
  (planner → [planners/baselines_solvers.md](../planners/baselines_solvers.md)/
  [results.md](../planners/results.md)); записывать ОБЯЗАТЕЛЬНО (фича приоритета сейчас вообще
  недокументирована в baselines).
- НЕ трогать fulfill-B v9-рекорд (73244) и maze-A LH (206) — регресс-гард.

## Критерий успеха

Включённая (не выключенная) качественная формула приоритета + многокомпонентная метрика дают
**fulfill-A вне шума выше #79-уровня (26318→27314+)** без регресса dense → кандидат в сабмит,
цель Total >10.18. Отрицательный результат тоже закрывается разбором (что из компонентов мёртво).

Родня: [58](58_agent_priority_lns_fix.md), [12](12_lns_objective_metric.md),
[32](32_objective_package.md), [42](42_agent_priority_delay_lns.md),
[52](52_competitor_score_gap.md). Разбор-первоисточник — 3-агентное ревью 2026-07-16 (эта секция 0).
