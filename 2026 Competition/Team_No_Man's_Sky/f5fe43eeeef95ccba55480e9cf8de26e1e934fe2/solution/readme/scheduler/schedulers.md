# Scheduler'ы (Greedy-family) — разбор

Код: [`../../src/scheduler/greedy/`](../../src/scheduler/greedy/). Enum
`SchedulerType` — [`../../src/environment/info.hpp`](../../src/environment/info.hpp);
дефолты — `kDefaults.scheduler` в
[`../../src/utils/config.hpp`](../../src/utils/config.hpp); диспетчер — в
[`../../src/bridge/shared_env_bridge.cpp`](../../src/bridge/shared_env_bridge.cpp)
(`get_config().scheduler.type`). Baseline `DEFAULT` живёт вне нашего дерева —
[`../../../default_planner/scheduler.cpp`](../../../default_planner/scheduler.cpp).

## TL;DR

- **Flagship — `TOPK_HUNGARIAN_GREEDY`** (`kDefaults.scheduler.type`), параметры
  `source_weight=5, threshold=2000, k=100`. На S-track sweep'е лучший total.
- Roster (`SchedulerType`): `DEFAULT`, `GREEDY`, `MULTI_GREEDY`,
  `HUNGARIAN_GREEDY`, `TOPK_HUNGARIAN_GREEDY`, `SSP_GREEDY`, `LNS`, `LNS2`,
  `COMPONENT_TOPK_HUNGARIAN`. Все кастомные наследуют **один контракт**
  Greedy-family. (`CONGESTION_GREEDY` удалён 2026-06-19: zone-штраф считался по
  ПРЯМОЙ линии, игнорируя стены → кривой на не-open картах; не сабмичен.)
- **`COMPONENT_TOPK_HUNGARIAN`** (2026-07-17, наследник flagship-TOPK,
  [`component_topk_scheduler.hpp`](../../src/scheduler/hungarian/component_topk_scheduler.hpp)) —
  load-balancing по нарисованному графу компонент (`ComponentField`, слой
  "components" GG-редактора, COMPONENT-блок из
  `guidance_graphs/<map>_component.txt` / `<map>.txt`; загрузка —
  `shared_env_bridge`, явный путь `LORR_LOAD_COMPONENT_FIELD`). Маршрут каждой
  закоммиченной пары агент+задача (позиция → pickup → waypoint'ы) проецируется в
  рёбра графа компонент (next-hop BFS, на maze-разметке ≈ фактический маршрут);
  кандидат `(r,t)` штрафуется в `get_dist` на
  `component_lambda · Σ load(e)/capacity(e)` своего предсказанного пути
  (`LORR_SCHEDULER_COMPONENT_LAMBDA`, default 0 = off). Всё тяжёлое — один раз
  за solve (K×K таблица штрафов пар компонент + per-task внутренние маршруты),
  `get_dist` добавляет O(1)-lookup'ы. Поле не нарисовано / λ=0 → байт-в-байт
  `TOPK_HUNGARIAN_GREEDY`.
- Universal эвристика: `dist(r,t) = sw·hm(r.node → t.targets[0]) + Σ_{i>0}
  hm(t.targets[i-1] → t.targets[i])`. `source_weight` (`sw`) — главный «реально
  динамический» параметр; немонотонный (большой `sw` гонит всех к ближайшему
  waypoint'у → zone congestion на open-картах).
- **Threshold gating** встроен в `HUNGARIAN`/`TOPK_HUNGARIAN`/`SSP`/`LNS`: при
  `free_robots.size() ≥ threshold` они авто-фоллбэчат на GREEDY heap — «дефолтная
  safety» для iron (10K agents). `MULTI_GREEDY`/`LNS2` gating **не имеют** — на
  больших N риск выхода за budget.

> ⚠ Многие `source_weight` дефолты = **1** (greedy, hungarian, ssp,
> lns, lns2). Исключения: `multi_greedy` (5) и flagship `topk_hungarian` (5).
> Сверяй с `kDefaults.scheduler` — это самый дрейф-опасный факт.

## Общая инфраструктура (Greedy-family)

Все наследуют промежуточный базовый класс `DpScheduler` (над `bridge::detail::Scheduler`,
см. [`dp_scheduler.hpp`](../../src/scheduler/dp_scheduler.hpp)), который владеет общим
`dp[r]` + каркасом (template `get_impl`, `update`-ядро, work-stealing `rebuild_dp`,
greedy-heap, `finalize_schedule`); подклассы переопределяют специфику через виртуальные
хуки (`get_dist`, `solve`, `before_solve`, `get_schedule`, ...). Инстанс строится
build-once и переиспользуется (`set_persistent`, зеркало planner). Контракт:

| метод | что делает |
|---|---|
| `update(timestep)` | пересборка `free_robots`/`free_tasks`, кэшей метрик |
| `rebuild_dp(end_time)` | параллельный per-robot отсортированный список `(dist, task_id)` |
| `solve(end_time)` | time-bounded раздача задач с fallback'ом |
| `get_schedule()` | `vector<task_id>[r]` (или `kNoTask`) |

Смена scheduler'а в bridge — **одна строка enum'а**, остальная интеграция общая.

- **Базовый `dist()`** — формула из TL;DR; внутренние сегменты waypoint→waypoint
  считаются с `dir=0` (аппроксимация), результат clamp'ится в `uint32`.
- **Базовый `solve()`** — edge-first heap: в куче лучшие кандидаты от **всех**
  роботов, берётся минимальная пара `(r,t)`, не «следующий робот по порядку».
  `O(N·log N + N·M)`; `rebuild_dp` распараллелен на `config.threads`.
- **Reassignment** — Greedy-family **переназначают** задачи, которые assigned, но
  робот ещё не дошёл до первого waypoint'а (больше свободы, чем у `DEFAULT`, где
  закрепление «навсегда»).

## Scheduler'ы

Дефолты ниже — из `kDefaults.scheduler.<sub>` в `config.hpp`; env-оверрайды
парсятся в [`../../src/utils/config.cpp`](../../src/utils/config.cpp).

### `GREEDY` — baseline
Edge-first heap-раздача (см. инфраструктуру). Параметр: `source_weight`
(env `LORR_GREEDY_SOURCE_WEIGHT`, default **1**). Оптимален на closed/narrow
small-N (maze) — задачи геометрически разбросаны, edge-first экономит overhead.
Используется как точка отсчёта для остальных.

### `MULTI_GREEDY` — queue lookahead
Round-by-round жадность: каждому роботу строится очередь до `queue_depth` задач
от `tail_node[r]` (узел после исполнения предыдущих задач очереди);
`get_schedule()` отдаёт head, tail — только lookahead. Default `queue_depth=1`,
`source_weight=5` (env `LORR_MULTI_GREEDY_QUEUE_DEPTH` / `_SOURCE_WEIGHT`). При
`qd=1` ≈ «GREEDY с другим sw», но через безопасную codepath. **Не сабмичен**;
гипотеза — wins на warehouse dock-zones / fulfill. Нет threshold-gating → на iron
держать `qd=1`.

### `HUNGARIAN_GREEDY`
При `free_robots.size() < threshold` строит полную cost-матрицу `N×M` и решает
assignment через Jonker-Volgenant (rectangular Hungarian, глобальный min-sum);
иначе fallback на GREEDY heap. Defaults `source_weight=1, threshold=300,
stability_bonus=0` (env `LORR_HUNGARIAN_GREEDY_{SOURCE_WEIGHT,THRESHOLD,STABILITY_BONUS}`;
sweep показал, что `stability_bonus` не помогает). Submission #13. Силён на
closed/small-N (maze/room) — точный min-sum.

### `TOPK_HUNGARIAN_GREEDY` — **flagship**
HUNGARIAN на **разреженной** матрице: для каждого робота top-K ближайших задач,
решение среди `union(top-K)`; не покрытые dummy'ем + heap-fallback хвоста. На
`N ≥ threshold` — fallback heap. Defaults `source_weight=5, threshold=2000,
k=100` (env `LORR_TOPK_HUNGARIAN_{SOURCE_WEIGHT,THRESHOLD,K}`). **kDefaults
flagship** (submission #14 на S-track). Wins на open medium-N (rand-A/C, room-A);
деградация на maze-A. На fulfill-B/iron (N≥2000) — heap fallback, т.е. эффект там
идёт от `sw`, не от Hungarian.

### `SSP_GREEDY` — min-cost-flow
Successive-shortest-path (Dijkstra с potentials) на bipartite графе
`source→robots→tasks→sink`, рёбра robot→task только для top-K. Defaults
`source_weight=1, threshold=2000, k=20` (env `LORR_SSP_GREEDY_{SOURCE_WEIGHT,THRESHOLD,K}`).
**Не сабмичен**; концептуально ниша TOPK_HUN, низкий info-value.

### `LNS` — anytime improver
3(+1) фазы: **warm-start** из `persistent_assignment` (карта `task_id→robot_id` с
прошлого тика) → **initial fill** (Hungarian при N<threshold, иначе heap) →
**LNS loop** (top-K worst пар, для каждой try replacement + swap, apply при
`delta<0`) → опц. destroy+repair. Objective (`objective_kind`): `0=SUM`,
`1=SUM_SQ`, `2=P95_SUM` (атакует хвост). Параллельный island-режим при
`LORR_THREADS>1`. Defaults `source_weight=1, max_iters=100000, swap_fraction=10,
initial_solver=1(HUNGARIAN), initial_hungarian_threshold=300, objective_kind=2,
destroy_max_iters=0` (env `LORR_LNS_*`). Submission #15/#16. Силён там, где много
budget на passes (maze-B, action_cost=5).

> Persistent `task_id→robot_id` в LNS — это **не** запрещённый planner-warm-start
> ([[feedback_no_warm_start]]). Scheduler решает статическую задачу assignment, а
> не симулирует динамику; «начать с прошлого matching'а» легитимно.

### `LNS2` — multi-mode + расширенный objective
Надстройка над LNS: режим `SINGLE`/`MULTI` (MULTI раздаёт ВСЕ задачи в очереди
переменной длины — нужен queue-aware planner, которого у нас нет) и objective'ы
`SUM_COMPLETION_TIMES`/`MAKESPAN`/`SOFT_MAKESPAN` (Σ L_r², гладкая аппроксимация
max с O(1)-delta). Defaults `source_weight=1, swap_fraction=20, initial_solver=1,
objective_kind=5(SOFT_MAKESPAN), mode=0(SINGLE), destroy_max_iters=0` (env
`LORR_LNS2_*`, режим `LORR_LNS2_MODE`). **Не сабмичен**; `SINGLE SOFT_MAKESPAN` ≈
`LNS P95_SUM`.

## Сравнительная таблица

| Scheduler | Cost matrix | Solve | Threshold gate | Persistent | Submission |
|---|---|---|---|---|---|
| `DEFAULT` | none | agent-first greedy, hash-order | — | — | baseline (вне дерева) |
| `GREEDY` | per-robot sorted `dp[r]` | edge-first heap | — | — | weak baseline |
| `MULTI_GREEDY` | `dp[r]` от `tail_node` | round-by-round heap | — | — | не сабмичен |
| `HUNGARIAN_GREEDY` | full `N×M` | JV (N<300), иначе heap | N≥300 | — | #13 |
| `TOPK_HUNGARIAN_GREEDY` | sparse top-K | JV (N<2000), иначе heap | N≥2000 | — | **#14 flagship** |
| `SSP_GREEDY` | sparse top-K bipartite | min-cost-flow | N≥2000 | — | не сабмичен |
| `LNS` | sorted `dp[r]` + persistent | warm + initial + LNS loop | N≥300 (initial) | да | #15/#16 |
| `LNS2` | sorted `dp[r]` + persistent | warm + initial + insert/swap | — | да (+queue pos) | не сабмичен |

## Структурные находки

- **Gating-дыра**: `MULTI_GREEDY`/`LNS2` не фоллбэчат на heap при больших N → на
  iron (10K) рискуют выйти за budget. Кандидат на
  `if (free_robots.size() >= safety) → greedy_heap`.
- **Дублирование JV-Hungarian** в 4 классах (Hungarian/Topk/Lns/Lns2) — кандидат
  на вынос в `utils/hungarian.hpp` (hygiene, не блокер).
- **P95_SUM cur_score** в parallel-LNS требует аккуратного `recompute` после pull
  (per-worker `local_p95`) — сложный код, тестировать тщательно.

## Тюнинг-рычаги

Активный план и acceptance — в [`improve.md`](improve.md); разбор GREEDY vs
DEFAULT по картам — в [`greedy_vs_default_scheduler.md`](greedy_vs_default_scheduler.md);
журнал сабмитов — в [`../problem/submission.md`](../problem/submission.md).
Главные неисследованные кандидаты (не сабмичены): `MULTI_GREEDY qd=2`;
per-карта `sw`-override для TOPK_HUN; `LNS`-ensemble (TOPK как initial →
больше budget на passes).
