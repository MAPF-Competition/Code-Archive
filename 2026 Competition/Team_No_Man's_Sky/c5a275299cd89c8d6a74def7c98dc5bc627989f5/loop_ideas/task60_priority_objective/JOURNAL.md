# Task 60 — журнал работ: редизайн приоритета + многокомпонентная метрика LNS

Ветка: `planning-52/priority-objective-redesign`. База: main `b322104` (2026-07-17).
Задача: [todo/60_priority_objective_redesign.md](../../solution/readme/todo/60_priority_objective_redesign.md).

Стенд (спека юзера): **fulfill-A**, оба движка EPIBTX (plain) и флагман PEPIBTX_LNS, STEP,
real delay, 10k тиков, `--parallel 2 --threads 16`; PriorityField ВКЛЮЧЁН (guidance ENABLE +
PROGRAM); dense (`--parallel 16 --threads 1`) — регресс-гард. Шумовой пол ±2.5% → ищем рычаг
>5% или среднее 2 прогонов с явным разбросом.

Критерий успеха: fulfill-A вне шума выше уровня #79 (26318→27314+) без регресса dense.

---

## План (порядок работ)

1. **Разбор кода** — карта якорей: `robot_power` (порядок+метрика), `chain_add_path`/
   `chain_remove_path`, `get_smart_dist_IMPL`, `agent_priority.hpp` apply, существующие
   config-ручки (`lns_heat_lambda`?, `priority_field_*`, `agent_priority_*`).
2. **Часть B первой** (неисчерпанная ось по разбору задачи): каркас многокомпонентной метрики
   в LNS-дельте — члены convoy/follow, congestion, yield, anti-headon, каждый под своим λ
   (default 0 = байт-в-байт). Телескопирование по снапшоту `pos_to_robot_`, НЕ `used_*`.
3. **Часть A**: развязка `robot_power` на order-power и objective-power + multi-component
   формула приоритета (rank + aging + близость + PriorityField как компонента), под флагом
   default-off.
4. Compile-smoke через `run_remote.sh`, затем бенчи по протоколу (серийно, один build-каталог).
5. Оценка vs baselines, запись в `readme/planners/{baselines_solvers,results}.md`, PR.

---

## Лог

### 2026-07-17 — старт

- main обновлён из origin (b322104), создана ветка `planning-52/priority-objective-redesign`.
- Разбор кода выполнен вручную (агент упал по сети). Результаты — ниже.

### 2026-07-17 — карта кода (проверено по телам функций)

**Пайплайн robot_power** (`epibtx.cpp:880-1191`, `recompute_order_and_power`):
rank-градиент `(max_weight − rank)/max_weight` (:945) → `^robot_power_exponent`
(3.0 на {SIMPLE,RANDOM,ROOM,MAZE}, иначе 2.0, :956-964) → obj_power_floor /
stuck_flatten / osc_boost (все default-off) → AgentPriority.compute (default OFF,
:988) → PriorityField apply (множитель клетки / decay-EMA, работает НЕЗАВИСИМО от
agent_priority_enable, :1011-1044) → heat_priority (λ=0 off) → throttle →
re-sort DESC by power (:1140) → **neargoal_deprio ПОСЛЕ сорта** (:1151-1166 —
уже сейчас это objective-only правка веса, прецедент развязки).

**Чтения robot_power:**
- ПОРЯДОК: сорты `epibtx.cpp:1141`, `epibtx_build.cpp:61`.
- OBJECTIVE: `epibtx_score.cpp:1097,1148,1164-1170` (update_score: базовый diff,
  OBJ_FOLLOW, OBJ_ARRIVE); `pepibtx_lns2.cpp:645,689` (MT-LNS chain add/remove
  дельта = `(dp[r][0]−dp[r][desired])·robot_power[r]`); `pepibtx_lns2.cpp:1042`
  (weighted_gap — выбор destroy-кандидатов); `epibtx_build.cpp:563`
  (collide_score_gate op_value).

**🔑 Ключевая находка, меняющая план:** взаимные члены по статичному снапшоту
`pos_to_robot_` УЖЕ живут внутри `get_smart_dist_IMPL` (block_penalty :787,
hindrance :858, admission :869, все λ=0 default) → они попадают в
`smart_dist_dp` → **автоматически и в update_score, и в дельту флагманского
MT-LNS, и в robot_desires-сорт**. Т.е. правильная точка интеграции новых членов
метрики — `get_smart_dist_IMPL` (а не ручное телескопирование в chain_add_path):
телескопичность точная по построению (член — часть значения dp), нулевые новые
read-сайты. OBJ_FOLLOW/OBJ_ARRIVE исторически зашили в update_score — потому и
оказались отключены от MT-LNS.

**Шкала smart_dist:** внутри IMPL dist копится в HM-клетках; затем
`dist·ops_count·kGaitLevels − gait_bucket·ops − desired` (gait-ветка, :979) или
`dist·ops_count − desired` (flagship, gait_tiebreak=false, :981). Пост-скейльные
члены (momentum, terminal_facing) добавляются как `λ·ops_count` = доля одной
HM-клетки → дробные λ не съедаются int64-кастом. Новые члены кладём ПОСЛЕ скейла
(post-scale, λ в долях HM-клетки) — урок hindrance (пре-скейльный аддитивный
штраф λ=1..4 = −25..−46% grand, давил продуктивный forward).

**MT-LNS accept:** `chain_consider` (`pepibtx_lns2.cpp:693-701`) — hill-climb
`score_delta >= −1e-6` (строже при lns_strict / accept_tol-лестнице ALNS).

### 2026-07-17 — дизайн итерации 1 (что реализуем)

**B-инфраструктура: multi-component метрика в `get_smart_dist_IMPL` (post-scale),
каждый член под своим λ, default 0 → байт-в-байт.** Новые ручки
`planner.epibtx.mobj_*` + env `LORR_EPIBTX_MOBJ_*`:
- `mobj_follow_lambda` — convoy-бонус за вход в клетку same-dir соседа
  (снапшот pos_to_robot_); впервые ДОХОДИТ до MT-LNS.
- `mobj_headon_lambda` — штраф за вход в клетку соседа со ВСТРЕЧНЫМ dir
  (soft-лобовое, мимо hard-edge модели).
- `mobj_congestion_lambda` — штраф за плотность: занятые 4-соседи входимых клеток.
- `mobj_yield_lambda` — бонус op'ам, освобождающим стартовую клетку (op[0]=F),
  когда в неё «хочет» сосед (его forward-клетка = моя клетка и снижает его HM).
- `mobj_arrive_lambda` — бонус op, реально доводящей до цели (порт OBJ_ARRIVE в
  точку, видимую LNS).

**A-инфраструктура: развязка order-веса от objective-веса.** Новый вектор
`objective_power` (копия robot_power в конце recompute_order_and_power при
mode=0 → байт-в-байт). Все OBJECTIVE-чтения (см. список выше) переводятся на
objective_power; сорты остаются на robot_power. Ручки:
- `objective_power_mode` (env `LORR_EPIBTX_OBJECTIVE_POWER_MODE`): 0=копия
  robot_power (default), 1=uniform 1.0 активным, 2=floor
  `max(robot_power, objective_power_floor)` — прямой тест гипотезы задачи 58
  («robot_power обнуляет вес дальнего поля в LNS-цели → старвейшн»).
- `objective_power_floor` (default 0.2, активен только в mode 2).

Полная multi-component формула ПОРЯДКА (rank+aging+близость+field одной
формулой) — итерация 2, после замера инфраструктуры.

### 2026-07-17 — имплементация итерации 1 (коммит `fa107fd`)

Что изменено в коде:
- `config.hpp/cpp`: ручки `objective_power_mode` (0 копия / 1 uniform / 2 floor),
  `objective_power_floor` (0.2), `mobj_{follow,headon,congestion,yield,arrive}_lambda`
  (все 0.0) + env `LORR_EPIBTX_OBJECTIVE_POWER_{MODE,FLOOR}`,
  `LORR_EPIBTX_MOBJ_*_LAMBDA`.
- `epibtx.hpp` + `epibtx.cpp`: вектор `objective_power`, заполняется в конце
  `recompute_order_and_power` (после ВСЕХ модификаторов robot_power, включая
  neargoal_deprio) — mode 0 = точная копия.
- Objective-чтения переведены на `objective_power`: `update_score` (базовый diff,
  OBJ_FOLLOW, OBJ_ARRIVE), MT-LNS `chain_add_path`/`chain_remove_path`,
  `weighted_gap` (destroy-выбор), `collide_score_gate`. Сорты порядка остались
  на `robot_power`.
- `get_smart_dist_IMPL` (epibtx_score.cpp, перед return): блок mobj — 5 членов
  post-scale (λ в долях HM-клетки, один int64-каст суммы):
  follow (+λ за входимую клетку same-dir соседа), headon (−λ за клетку
  ВСТРЕЧНОГО, `(my_dir+2)%4`), congestion (−λ·занятые-4-соседи/4 за входимую
  клетку), yield (+λ·pressure для op[0]=FORWARD, pressure = соседи, чей FORWARD
  ведёт в мою стартовую клетку и снижает их HM), arrive (+λ если endpoint
  доводит до цели, гард not_at_goal_now). Все идиомы (Position/move_forward,
  get_to_node, kInvalidDist) взяты из соседних функций файла
  (compute_hindrance, admission, OBJ_FOLLOW).

Свойства: default-конфиг байт-в-байт (mode 0 → objective_power ≡ robot_power;
λ=0 → mobj-блок пропущен). Члены внутри smart_dist_dp ⇒ телескопируются точно и
видимы MT-LNS-дельте (главный fix задачи: convoy/yield впервые ДОХОДЯТ до
флагманского LNS). Стоимость при λ>0: O(depth·4) Position-операций на (r,op) в
threaded-проходе init_smart_dist_dp; при λ=0 — ноль.

### 2026-07-17 — тест 1: compile-smoke

Запущен: `./scripts/run_remote.sh --scenarios simple --parallel 16 --threads 1
--build-jobs 32` (флагман-дефолты; проверка сборки + байт-идентичность
default-пути на группе simple). Ожидание: числа = baseline simple в пределах
шума. **Сборка прошла (38 s, jobs=32) — код компилируется.**

**Результат: ЗЕЛЁНЫЙ.** rc=0, `schedule errors = 0` на всех 8, finished>0 везде.
Сравнение с флагман-baseline вчерашнего дня (world_phase1_2026-07-16,
world_observe=0): simple-1 102=102 (точное совпадение), Σ simple-1..8 = 1562 vs
1544 (+1.2%), per-scenario разброс −6.9..+25% — известный шум мелких
одиночных карт (±5-6%, MT-недетерминизм флагмана). Default-путь эквивалентен
baseline. Сырьё: logs/benchmark_results.csv (перезапишется следующим прогоном).

### План прогонов (по протоколу задачи; PriorityField ON = guidance-дефолт)

- **Run A** (Часть A / гипотеза 58): `--scenarios fulfill-A --parallel 2
  --threads 16 --planners EPIBTX PEPIBTX_LNS --env-sweep
  LORR_EPIBTX_OBJECTIVE_POWER_MODE=0,1,2` — 6 ячеек (mode 0 = свежий baseline,
  1 = uniform objective, 2 = floor 0.2). Оба движка, как требует спека.
- **Run B** (Часть B): fulfill-A, флагман PEPIBTX_LNS, по-компонентные λ
  (follow / yield — главные недопроверенные; headon / congestion / arrive следом).
- **Run C**: dense-гард (`--parallel 16 --threads 1`) для победителя.

### 2026-07-17 — тест 2 (Run A): objective_power_mode 0/1/2 на fulfill-A

Запущен: `./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners EPIBTX PEPIBTX_LNS --env-sweep LORR_EPIBTX_OBJECTIVE_POWER_MODE=0,1,2`
— 6 ячеек (2 движка × mode 0 baseline / 1 uniform / 2 floor 0.2), guidance
CONFIG = ENABLE + PriorityField PROGRAM (спека: PriorityField ВКЛЮЧЁН), real
delay, 10k тиков. Гипотеза (задача 58): uniform/floor в LNS-цели снимает
обнуление веса дальнего поля → fulfill-A должен подрасти vs mode 0.

**Результат: НЕГАТИВ (2026-07-17, rc=0, 1 прогон каждой ячейки):**

| objective_power_mode | EPIBTX | Δ | PEPIBTX_LNS | Δ |
|---|---|---|---|---|
| 0 копия (baseline) | **22652** | — | **23645** | — |
| 1 uniform | 22364 | −1.3% | 23354 | −1.2% |
| 2 floor 0.2 | 21601 | **−4.6%** | 22848 | **−3.4%** |

Вывод: гипотеза 58 «поднять вес дальнего поля в LNS-цели» НЕ подтверждается на
флагман-стенде: floor 0.2 — регресс вне шума (1-3%) на ОБОИХ движках, uniform —
слабый минус на грани шума. Крутой rank-градиент в objective (LNS доводит
near-goal агентов) реально полезен для throughput — вычёркиваем «пол дистанции»
и uniform-objective из осей поиска. Развязка order/objective как ИНФРАСТРУКТУРА
остаётся (mode 0 = байт-в-байт; полезна для будущих экспериментов с order-power
без контаминации objective). sched_err: EPIBTX 16-33, флагман 1-3 (норма fulfill).
Замечание: локальный флагман-baseline fulfill-A = 23645; целевые 26318/27314 из
задачи — это EVAL-числа (тест-система), локальный раннер систематически ниже.
Проверено по коду: tflow_congestion_lambda=4.0 для FULFILL_A уже УБРАН
2026-07-15 (`config.hpp` FULFILL_A: только active_nearest_fraction=0.5) — drift
не от него. Для A/B неважно: mode 0 — baseline того же прогона.

### 2026-07-17 — тест 3 (Run B1): mobj_follow (convoy) на fulfill-A

Запущен: `./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners EPIBTX PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_FOLLOW_LAMBDA=0.25,1.0`
— 4 ячейки (λ 0.25 tie-break-масштаб / 1.0 сильный, оба движка). Baseline =
mode-0 ячейки Run A (22652 / 23645). Заодно compile-smoke итерации 2 (order_*
+ micro-фикс в дереве). Убийца-гипотеза прошлого замера follow_bonus (tunel
−8.8%) была в update_score — мимо LNS; теперь член в dp → впервые виден
MT-LNS-дельте.

**Результат: НЕГАТИВ (rc=0; build 31 s — итерация 2 компилируется):**

| λ_follow | EPIBTX | Δ vs 22652 | PEPIBTX_LNS | Δ vs 23645 |
|---|--:|--:|--:|--:|
| 0.25 | 21540 | −4.9% | 22729 | −3.9% |
| 1.0 | 21905 | −3.3% | 22996 | −2.7% |

Систематический минус (4/4 ячейки, оба движка, оба λ; baseline — mode-0 ячейки
Run A, между-прогонный шум 1-3% — дельты на грани/вне). Convoy-бонус на
warehouse fulfill-A вреден и в ПРАВИЛЬНОЙ точке интеграции (через dp → MT-LNS):
бонус за вход в занятую клетку поощряет плотные хвосты у стеллажей вместо
обходов. Ось «паровозик на fulfill» закрываем; если где и жить — tunnel/maze
гейт (проверка дешёвая, отложена до dense-гарда). Сырьё:
`bench_results/task60_mobj_follow_20260717/`.

### 2026-07-17 — тест 4 (Run B2): mobj_yield на fulfill-A

Запущен (после фальстарта: первый запуск ушёл в `&`+/dev/null, локальная
обёртка убита ДО старта remote-процесса, сервер проверен — чист):
`./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners EPIBTX PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_YIELD_LAMBDA=0.25,1.0`.
Yield = бонус op[0]=FORWARD, освобождающей мою клетку, когда её «хочет» сосед
(его forward = моя клетка и снижает его HM). Идея юзера из задачи 60 (уступка
сейчас терпится net-accept'ом, но не поощряется).

**Результат: НЕГАТИВ (rc=0):**

| λ_yield | EPIBTX | Δ vs 22652 | PEPIBTX_LNS | Δ vs 23645 |
|---|--:|--:|--:|--:|
| 0.25 | 21481 | −5.2% | 22606 | −4.4% |
| 1.0 | 21711 | −4.2% | 22619 | −4.3% |

Поощрение уступки в objective вредит: бонус за «отъехать» размывает
distance-градиент — LNS охотнее принимает цепочки, где продуктивный агент
делает нецелевой ход. Сырьё: `bench_results/task60_mobj_yield_20260717/`.
⚠ Все 8 λ-ячеек двух прогонов отрицательные против ЕДИНОГО baseline Run A —
на следующем прогоне включён λ=0 (within-run re-baseline) для контроля
инфляции базы.

### 2026-07-17 — тест 5 (Run B3): mobj_arrive + re-baseline на fulfill-A

Запущен: `./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners EPIBTX PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,1.0`.
Arrive — концептуально ИНОЙ член (не congestion-shaping, а выравнивание score с
завершениями = целевой метрикой); λ=0 ячейки дают свежий baseline обоих движков
(контроль дрейфа/инфляции базы Run A).

**Результат: ПЕРВЫЙ ПЛЮС на флагмане + поправка EPIBTX-базы (rc=0):**

| ячейка | EPIBTX | PEPIBTX_LNS |
|---|--:|--:|
| λ_arrive=0 (fresh baseline) | 21706 | 23544 |
| λ_arrive=1.0 | 21335 (−1.7%) | **24194 (+2.8%)** |

1. **Поправка базы:** EPIBTX λ=0 = 21706 vs 22652 в Run A — между-прогонный
   дрейф −4.2%. Пересчёт EPIBTX-дельт B1/B2 против средней базы
   (22652+21706)/2=22179: follow −2.9/−1.2%, yield −3.1/−2.1% — часть в шуме.
   Флагман-база стабильна: 23544 vs 23645 (−0.4%) → флагманские вердикты
   B1/B2 (follow −2.7..−3.9%, yield −4.3..−4.4%) остаются в силе.
2. **Arrive на флагмане +2.8%** vs within-run базы (+2.3% vs Run A базы) — на
   грани шумового пола, требует подтверждения. Механика: LNS начинает ценить
   реальные ЗАВЕРШЕНИЯ (то, что меряется), а не только метры прогресса.
   На plain EPIBTX слабый минус — эффект именно через LNS-фазу (repair
   максимизирует доводку) — согласуется с тем, что член виден только dp-пути.
Сырьё: `bench_results/task60_mobj_arrive_20260717/`.

### 2026-07-17 — тест 6 (Run B4): подтверждение arrive + кривая λ (флагман)

Запущен: `./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5,1.0,2.0`
— 4 ячейки: второй замер базы и λ=1.0 (правило «максимум 2 прогона, среднее +
разброс») + форма кривой (0.5 / 2.0).

**Результат: λ=1.0 НЕ подтверждён; λ=0.5 = +3.7% (1 прогон); базы стабильны:**

| λ_arrive | finished | Δ vs in-run базы 23518 |
|---|--:|--:|
| 0 | 23518 | — |
| 0.5 | **24378** | **+3.7%** |
| 1.0 | 23186 | −1.4% |
| 2.0 | 23735 | +0.9% |

λ=1.0 по двум прогонам: 24194 / 23186, среднее +0.7% при разбросе 4.3% — шум.
Наблюдение: базы λ=0 сверх-стабильны (23645 / 23544 / 23518, разброс 0.5% за
3 прогона), а λ-ячейки прыгают ±4% — либо arrive повышает дисперсию динамики
(метастабильность доводки), либо просто шум. Сырьё:
`bench_results/task60_mobj_arrive_curve_20260717/`.

### 2026-07-17 — тест 7 (Run B5): плато-тест arrive вокруг λ=0.5 (флагман)

Запущен: `./scripts/run_remote.sh --scenarios fulfill-A --parallel 2 --threads 16
--planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.4,0.5,0.6`.
Решающий дизайн: соседние λ 0.4/0.5/0.6 все в плюсе ≈ +2-4% → робастное плато
(эффект реальный); зигзаг → вся ось arrive = шум, закрываем.

**Результат: ПЛАТО ПОДТВЕРЖДЕНО (rc=0):**

| λ_arrive | finished | Δ vs in-run базы 22973 |
|---|--:|--:|
| 0 | 22973 | — |
| 0.4 | 23431 | +2.0% |
| 0.5 | **24624** | **+7.2%** |
| 0.6 | **24519** | **+6.7%** |

Сводка λ=0.5 по двум прогонам: 24378 / 24624 (среднее **24501**, разброс 1.0% —
консистентно). Базы дня: 23645 / 23544 / 23518 / 22973 (среднее 23420, разброс
2.8% — между-прогонный шум флагмана). λ=0.5 vs средняя база = **+4.6%, вне
шума**; соседние 0.4 (+2.0%) и 0.6 (+6.7%) в плюсе → это плато, не выброс.
Механика победителя: LNS-score выравнивается с ЗАВЕРШЕНИЯМИ (целевой метрикой)
— repair предпочитает цепочки, реально доводящие агентов, а не только метры
прогресса; слишком большой λ (1.0-2.0) уже перекашивает (греется на доводке в
ущерб потоку). Сырьё: `bench_results/task60_arrive_plateau_20260717/`.

### 2026-07-17 — тест 8 (Run C): dense-гард для λ_arrive=0.5

Запущен: `./scripts/run_remote.sh --scenarios dense --parallel 16 --threads 1
--env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5` — 100 ячеек (50 сценариев × 2),
флагман CONFIG. Гард: улучшение fulfill-A не должно ломать малые карты.

**Результат: ПРОЙДЕН (rc=0).** Σ50: base 121733 → 122206 (**+0.39%**).
По группам: MAZE +3.09%, RANDOM +0.10%, ROOM −0.28%, SIMPLE (+tunnel) +0.06%.
Выбросы per-scenario (maze-500 −26.8% ↔ maze-300 +47.7%) — известный шум
одиночных мелких maze (±5-40%; память maze_sweep). Регресса групп нет, суммарно
нейтрально-плюс. Сырьё: `bench_results/task60_dense_guard_20260717/`.

### 2026-07-17 — тест 9 (Run D): fulfill-B гард для λ_arrive=0.5

Запущен: `./scripts/run_remote.sh --scenarios fulfill-B --parallel 2 --threads 16
--planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5`.
Правило задачи: НЕ сломать fulfill-B v9-рекорд (73244 eval).

**Результат: ПРОЙДЕН.** fulfill-B: base 36419 → λ=0.5 36360 (**−0.16%, паритет**),
sched_err=0 оба. Сырьё: logs → `bench_results/task60_fulfillB_guard_20260717/`.

### 2026-07-17 — шип: per-map default λ_arrive=0.5 для FULFILL_A

Итоговое свидетельство по `mobj_arrive_lambda=0.5` (флагман PEPIBTX_LNS):
- fulfill-A: **+4.6%** (среднее 2 прогонов 24501 vs средняя база 23420; плато
  0.4/0.5/0.6 = +2.0/+7.2/+6.7% in-run) — вне шума;
- dense Σ50: **+0.39%** (MAZE +3.1%, остальные нейтрал) — гард пройден;
- fulfill-B: **−0.16%** — паритет, рекорд не тронут.

Шип-схема (коммит ниже): поле `mobj_arrive_lambda` в `TestConfigOverride`
(default −1 = не трогать) + `set_epibtx_mobj_arrive_lambda` + apply в
`shared_env_bridge.cpp` (env `LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA` сильнее таблицы);
`.mobj_arrive_lambda = 0.5` ТОЛЬКО для `FULFILL_A`. fulfill-C сознательно НЕ
включён (локальный замер C запрещён протоколом — дорогой; та же механика
вероятно поможет и C, но это гипотеза для eval-A/B, отмечена в PR). fulfill-B
оставлен 0 (паритет — не трогаем v9-рекорд). Глобальный дефолт 0 (малые карты
получают эффект только если юзер включит env).

Проверка wiring: запущен fulfill-A на чистом CONFIG (без env) — override должен
сам дать ~24.5k + строка `test_override: epibtx.mobj_arrive_lambda -> 0.5` в
DEBUG-логе.

**Результат: ПОДТВЕРЖДЕНО.** Чистый CONFIG fulfill-A = **25021** (лучшая ячейка
дня; все λ=0 базы были 22973-23645), в run-логе строка
`test_override: epibtx.mobj_arrive_lambda -> 0.5 for test_type=FULFILL_A`.
Итого λ=0.5 3 замера: 24378 / 24624 / 25021 (avg 24674 = +5.4% vs средней базы
23420). Сырьё: `bench_results/task60_wiring_verify_20260717/`.
Попутно закрыт пробел аудита: mobj_*/objective_power_*/order_* добавлены в
config-дамп out.json (`src/motion_metrics.cpp`); замечен СУЩЕСТВУЮЩИЙ пробел —
agent_priority_* тоже не дампятся (не чинил, вне скоупа).

### 2026-07-17 — тест 10 (Run E): правый край плато arrive (запрос юзера)

Юзер: «7.2 vs 6.7 может быть шумом, оптимум может быть дальше» — запущен свип
`LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.7,0.8,0.9,1.0` (флагман, 5 ячеек, λ=0 —
in-run база; env сильнее per-map таблицы, так что 0-ячейка честная).
Контекст: λ=1.0 уже имеет 2 замера (24194/23186 — avg +0.7%, разброс 4.3%).

**Результат (rc=0, in-run база 23368):** λ=0.7 23434 (+0.3%), λ=0.8 24654
(+5.5%), λ=0.9 24550 (+5.1%), λ=1.0 25091 (+7.4%).

**Сводная кривая arrive по ВСЕМ замерам дня** (базы: 23645/23544/23518/22973/
23368, avg 23410, разброс ±1.4%):

| λ | замеры | avg | Δ vs avg базы |
|---|---|--:|--:|
| 0.4 | 23431 | 23431 | +0.1% |
| **0.5** | 24378 / 24624 / 25021 | **24674** | **+5.4%** (разброс 2.6%) |
| 0.6 | 24519 | 24519 | +4.7% |
| 0.7 | 23434 | 23434 | +0.1% |
| 0.8 | 24654 | 24654 | +5.3% |
| 0.9 | 24550 | 24550 | +4.9% |
| 1.0 | 24194 / 23186 / 25091 | 24157 | +3.2% (разброс 8.2%!) |
| 2.0 | 23735 | 23735 | +1.4% |

### 2026-07-17 — запрос юзера: «включить метрику ВЕЗДЕ»

Юзер хочет глобальный дефолт вместо per-map FULFILL_A. «Везде» = сменить
kDefaults `mobj_arrive_lambda` 0→0.5 → затронет ВСЕ eval-карты. Проверено:
dense +0.4%, fulfill-B паритет, fulfill-A +5.4%. НЕ мерено: **orz, bos, iron**
(fulfill-C гонять локально запрещено протоколом). Включать глобально без них =
ошибка #77 (валидация на подмножестве). План: env-свип 0/0.5 на orz+bos, затем
iron; если везде ≥ нейтрально — глобальный дефолт 0.5 + убрать per-map override;
если где регресс — гейт (глобальный дефолт остаётся 0, per-map для плюсовых).

**Тест 11 (Run F): orz+bos** — `--scenarios orz bos --parallel 1 --threads 30
--planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5
--build-jobs 32`. На этих картах per-map override не активен → λ=0 = чистый
baseline.

**Результат: ПАРИТЕТ (rc=0):** orz λ0=8615 → λ0.5=8604 (**−0.13%**);
bos λ0=16442 → λ0.5=16479 (**+0.23%**). Обе city-карты нейтральны — arrive не
ломает и не помогает вне warehouse (логично: там меньше «доводок впритык на
плотном флоте»). Сырьё: `bench_results/task60_arrive_orz_bos_20260717/`.
⚠ Наблюдение: bos-ячейка λ=0.5 шла 4× дольше λ=0 (wall 1191s vs первой bos) —
т.е. arrive увеличивает LNS-churn (больше принятых цепочек), но throughput тот
же. Косметически безопасно (bounded end_time), но подтверждает «повышенную
дисперсию динамики» из плато-теста.

**Тест 12 (Run G): iron** — `--scenarios iron --parallel 1 --threads 30
--planners PEPIBTX_LNS --env-sweep LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0,0.5
--build-jobs 32`. Последняя непроверенная eval-карта; самая дорогая (2 ячейки
серийно, ~1-2 ч каждая).

**Результат: ПАРИТЕТ (rc=0):** iron λ0=21353 → λ0.5=21375 (**+0.10%**).
⚠ iron local abs 21353 ≪ eval-baseline 133597 (память flagship-79) — иной
timing/бюджет локально; within-run Δ валиден. Сырьё:
`bench_results/task60_arrive_iron_20260717/`.

### 2026-07-17 — РЕШЕНИЕ: arrive λ=0.5 ГЛОБАЛЬНЫМ дефолтом (запрос юзера выполнен)

Полное покрытие eval-карт (все флагман PEPIBTX_LNS, env-свип 0 vs 0.5):

| карта | Δ (λ=0.5) | вердикт |
|---|--:|---|
| fulfill-A | **+5.4%** | ✅ warehouse |
| fulfill-B | −0.16% | паритет |
| dense Σ50 | +0.39% (MAZE +3.1%) | паритет+ |
| orz | −0.13% | паритет |
| bos | +0.23% | паритет |
| iron | +0.10% | паритет |
| fulfill-C | НЕ мерено (протокол) | warehouse-родня → ожид. нейтрал+ |

Регрессий нет ни на одной измеренной карте → безопасно «включить везде».
Код: `kDefaults.mobj_arrive_lambda` 0→**0.5**; per-map FULFILL_A override убран
(избыточен). Env `LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA=0` отключает (аварийный тумблер,
если eval покажет регресс на fulfill-C).

**Compile-smoke глобального дефолта (тест 13):** `--scenarios simple --parallel
16 --threads 1 --build-jobs 32`, rc=0. CONFIG-дамп out.json: `mobj_arrive_lambda
= 0.5` (глобальный дефолт применился без env/override). simple Σ 1544→1563
(+1.2%, в шуме), 0 schedule errors. Дефолт-путь стабилен.

**Итог задачи 60:** качественный редизайн даёт ОДИН выживший рычаг — arrive-член
multi-component метрики (LNS-цель выровнена с завершениями). fulfill-A +5.4%,
нейтрал везде, шипнут глобально. Остальные оси (objective uniform/floor,
convoy, yield) — негатив, закрыты. Инфраструктура (objective_power развязка,
5 mobj-членов, order_stuck/order_field Часть A) — в дереве, default-off, задел
на будущее.

---

Вывод (вопрос юзера «оптимум дальше?»): плато тянется 0.5→1.0 (~+5%), правее
НЕ лучше; дисперсия включённых ячеек велика (λ=1.0 разброс 8.2%; низкие чтения
0.4/0.7 — та же дисперсия: истинный провал на 0.7 между +4.7% и +5.5%
неправдоподобен). λ=0.5 — лучший avg И минимальный разброс (3 замера) →
**шип-значение 0.5 остаётся**. Сырьё:
`bench_results/task60_arrive_right_edge_20260717/`.

### 2026-07-17 — имплементация итерации 2, Часть A (коммит `72d1f10`)

Пока Run A крутится — аддитивные компоненты формулы ПОРЯДКА (default-off):
- Установлено по коду: `robots[r].priority` = **full-task HM-дистанция**
  (node→target + оставшиеся waypoint-ноги, `bridge_state_convert.cpp:227-237`)
  → rank-градиент УЖЕ кодирует близость к завершению задачи. Отдельная
  «distance-компонента» избыточна; реально новые компоненты — anti-starvation
  aging и поле.
- `order_stuck_lambda/thr/scale` (`epibtx.cpp`, после базового rank^exp-цикла):
  `power += λ·min(1, (consec_wait−thr)/scale)` — непрерывный подъём застрявших
  в порядке, градиент прогрессирующих не уплощается (vs бинарный stuck_flatten).
- `order_field_lambda` (`agent_priority.hpp::apply_additive` + ветка в
  priority_field-блоке): PriorityField как **первоклассная компонента формулы**
  (флаг юзера): `power += λ·(multiplier−1)` ВМЕСТО post-множителя `apply()` —
  ровно одно из двух мест, двойного счёта нет. Аддитивная форма не гаснет у
  агентов с малым rank-весом (у которых ×100 давал лишь 0.1); PROGRAM-множители
  большие (intersection 100) → рабочие λ ~0.01-0.1. Режимы decay/EMA/
  turners_only сохранены.
- Компиляция этих правок будет проверена следующим же прогоном (Run B) —
  build-каталог один, серийность соблюдаем.

### 2026-07-17 — состязательный ревью кода (пока идёт Run A)

Проверено по коду («какой вход это сломает»):
- WAIT-op (desired=0): mobj-члены = 0 (нет входимых клеток, op[0]≠F, endpoint
  не на цели при not_at_goal) → dp[r][0] не меняется, diff корректен. ✔
- Гонки: mobj читает только pos_to_robot_ (построен single-threaded до
  threaded-прохода), HM/graph (const), robots (const) — race-free. ✔
- objective_power заполняется во ВСЕХ путях инициализации: обычный ctor и
  shared-init ctor оба зовут `init_used_pos_edge_and_order` →
  `recompute_order_and_power` (`epibtx.cpp:1668`), clear()-путь зовёт recompute
  напрямую. ✔
- **Найдено и исправлено** (коммит отдельный): `EPIBTX_MICRO::clone_state_from`
  копировал robot_power, но не objective_power → клон-инстанс micro ехал бы со
  СВОИМ ctor-time objective_power (в mode 0 значения идентичны — не краш, но
  несогласованность при mode>0). Добавлена копия.
- MSEPIBTX — отдельная иерархия со своей копией robot_power/update_score,
  сознательно НЕ тронута (не флагман; порт развязки туда — при необходимости).
- order_stuck-блок стоит ДО AgentPriority.compute → при agent_priority_enable=1
  compute() перезапишет вклад aging (оба default-off; комбинация вне скоупа
  итерации — заметка на будущее).
- Пост-скейльная вставка mobj: члены добавляются ПОСЛЕ `dist·ops − desired`,
  кратно cell_scale → desired-tiebreak сохраняется, переполнения нет
  (dist ~10^7, вклад λ·depth·scale ~10^4-10^5). ✔
