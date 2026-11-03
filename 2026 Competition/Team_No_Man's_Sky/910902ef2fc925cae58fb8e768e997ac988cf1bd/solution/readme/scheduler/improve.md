# Улучшение task scheduler — главное направление

> **Актуализировано 2026-05-07.** Текущий flagship — `DEFAULT planner +
> TOPK_HUNGARIAN_GREEDY scheduler` (#14 `6fffb44`, total **6.834**). Конкурент
> S-track 2026-05-06 = **7.628** (90 487 tasks, 1 LH на orz), gap +**1.217**.
> Для актуальных score'ов смотри [`problem/submission.md`](../problem/submission.md)
> и [`todo.md`](../todo.md).

## Цель

Сделать **один сильный task scheduler** (один на все 11 карт), закрывающий
gap +1.217 до конкурента S-track. Промежуточная цель — total ≥ **7.2**
(+0.4 к #14). Конкурент особенно сильно подкачал warehouse (fulfill-A/B/C
max'ы выросли на +3157/+9845/+5016) и взял LH на orz — наша главная просадка
именно там.

Submission всегда — **один scheduler** ([`solution/src/utils/config.hpp`](../src/utils/config.hpp) → `kDefaults.scheduler.type`). Никаких диспатчей по `map_type` / отдельных scheduler'ов под разные карты.

## Почему это самое жирное направление

Scheduling Track LoRR-2026 — отдельный трек, где участники реализуют **только task scheduler**, а planner и executor остаются дефолтными ([`Prepare_Your_Submission.md`](../../../Prepare_Your_Submission.md): *«Scheduling Track: implement your scheduler; default planner + default executor run with it»*).

Две команды отправили в S-track и получили:

| Map         | #1 Default `a9dfe00` | S-track #A    | Δ vs default | S-track #B    | Δ vs default |
|-------------|---------------------:|--------------:|-------------:|--------------:|-------------:|
| bos         |  6182 / 0.737        |  7192 / 0.857 | +16%         |  7407 / 0.883 | +20%         |
| fulfill-A   | 10959 / 0.749 ★      | 11377 / 0.778 |  +4%         |  9803 / 0.670 | −11%         |
| fulfill-B   | 20327 / 0.627        | 21159 / 0.653 |  +4%         | 21189 / 0.654 |  +4%         |
| fulfill-C   |  4975 / 0.586        |  6851 / 0.807 | **+38%**     |  6088 / 0.717 | +22%         |
| iron        | 15123 / 0.271        | 16402 / 0.293 |  +8%         | **26368 / 0.471** | **+74%**  |
| maze-A      |    72 / 0.389        |   137 / 0.741 | **+90%**     |   149 / 0.805 | **+107%**    |
| maze-B      |   128 / 0.564        |   184 / 0.811 | +44%         |   204 / 0.899 | +59%         |
| orz         |  2946 / 0.419        |  5495 / 0.750 | **+87%**     |  2810 / 0.384 |  −5%         |
| rand-A      |  5594 / 0.725        |  6976 / 0.904 | +25%         |  6902 / 0.895 | +23%         |
| room-A      |   285 / 0.529        |   269 / 0.499 |  −6%         |   319 / 0.592 | +12%         |
| room-B      |   467 / 0.643        |   548 / 0.755 | +17%         |   533 / 0.734 | +14%         |
| **Total**   |   67058 / **6.239**  | 76590 / **7.847** | **+1.608** | 81772 / **7.704** | **+1.465** |

S-track #A total = 7.847 — **+0.963 выше нашего лидера #11 (6.884)**. S-track #B на iron сделал 26368 tasks — на **+43% больше** нашего max (#8 TFOG = 18431).

То есть **только** умный scheduler без правок planner'а / executor'а отыгрывает у дефолта от +1.4 до +1.6 на total. Самые большие ниши: maze-A (+107%), orz (+87%), iron (+74%), maze-B (+59%), fulfill-C (+38%).

## Что у нас уже есть

В [`solution/src/scheduler/greedy/`](../src/scheduler/greedy/) реализовано
**9 кастомных scheduler'ов**. Сабмичены 4: GREEDY (#5), HUNGARIAN_GREEDY (#13),
TOPK_HUNGARIAN_GREEDY (#14 ★ flagship), LNS / PARALLEL_LNS (#15/#16).

### `TOPK_HUNGARIAN_GREEDY` ★ flagship #14
[`topk_hungarian_greedy_scheduler.cpp`](../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp).
Гибрид: на N<`threshold` (2000) — Hungarian (Jonker-Volgenant) на разреженной
матрице N × M' где M' = |union top-K=100 ближайших задач по dist|. На N≥threshold —
fallback на greedy heap. Defaults sw=5, k=100, threshold=2000. Total +11.2% к
GREEDY на 8-сценарном sweep, +9.13% к HUNGARIAN_GREEDY (см. комментарии в
[`config.hpp`](../src/utils/config.hpp) → `kDefaults.scheduler.topk_hungarian_greedy`).

### `LNS` / `LNS2` (#15/#16)
[`lns_scheduler.cpp`](../src/scheduler/lns/lns_scheduler.cpp),
[`lns2_scheduler.cpp`](../src/scheduler/lns/lns2_scheduler.cpp). Persistent
state warm-start между тиками + smart top-K worst-pair LNS. Wins на
fulfill-A/room-A/maze-B (бюджеты ≥ 3000ms). На S-track #15 дал 6.538 (хуже #14
на 0.296), #16 PARALLEL дал 6.389 (overhead 30 потоков на быстрых reschedule).

### `HUNGARIAN_GREEDY` (#13)
[`hungarian_greedy_scheduler.cpp`](../src/scheduler/hungarian/hungarian_greedy_scheduler.cpp).
Dense Hungarian на N<300, иначе greedy heap. На S-track #13 дал 6.731. На room/maze
держит wins (+60% к GREEDY на maze-A/B), на больших картах — fallback идентичный
GREEDY.

### `MULTI_GREEDY` ([`multi_task_greedy_scheduler.hpp`](../src/scheduler/greedy/multi_task_greedy_scheduler.hpp)) — реализован, не сабмичен
Каждому свободному роботу строит очередь до `queue_depth` задач (round-by-round
жадность). На выход идёт только head, tail — как lookahead для лучшего head'а.
Sweep на 8 сценариях × MSEPIBTX(3)/(4) (2026-05-03): qd=1 msw=5 — глобальный
optimum, +11.2%/+6.2% к GREEDY(sw=2), без деградаций > 5%. Описан в
[`config.hpp`](../src/utils/config.hpp) → `kDefaults.scheduler.multi_greedy`, но
текущий flagship — `TOPK_HUNGARIAN_GREEDY`; в submission MULTI_GREEDY ещё не уезжал.

### `CONGESTION_GREEDY`, `SSP_GREEDY` ([`congestion_greedy_scheduler`](../src/scheduler/greedy/congestion_greedy_scheduler.hpp), [`ssp_greedy_scheduler`](../src/scheduler/ssp/ssp_greedy_scheduler.hpp)) — реализованы, не сабмичены
- CONGESTION_GREEDY — zone-aware штрафы (16×16 решётка).
- SSP_GREEDY — successive shortest path (min-cost-flow approx).

Гипотеза: именно `MULTI_GREEDY` или `CONGESTION_GREEDY` использует конкурент S-track
2026-05-06 (gap +1.217). Подтверждение — sweep на сервере.

### `GREEDY` (#5) — historical baseline
Метрика `dist(r, t) = source_weight * hm(robot.node → t.targets[0]) + Σ hm(t.targets[i-1] → t.targets[i])`,
sequential первый-к-задаче. На S-track дал 6.148.

**Ключевые наблюдения по `source_weight`** (sweep DEFAULT planner × 8 сценариев):
- w=5 лучший на bos, rand-A.
- w=2 лучший на orz, room-A, room-B, fulfill-C, maze-A, maze-B.
- w=1 лучший на fulfill-A, fulfill-B.

Линейный sweep `source_weight` не выигрывает глобально — параметр меняет режим, не интерполирует. TOPK_HUN наследует ту же чувствительность к sw (default 5; trial sw=1 в работе).

## Команда тестирования (sweep S-track условий × все scheduler'ы)

S-track условия: `planner=DEFAULT`, `executor=DEFAULT`, `guidance=DISABLE`.
Чтобы понять, чем конкурент на 1.217 выше нашего #14, надо прогнать все
не-сабмиченные scheduler'ы:

```bash
./scripts/run_remote.sh \
  --scenarios rand-A rand-B rand-C rand-D maze-A maze-B room-A room-B \
  --planners DEFAULT \
  --schedulers TOPK_HUNGARIAN_GREEDY HUNGARIAN_GREEDY MULTI_GREEDY \
               CONGESTION_GREEDY SSP_GREEDY LNS LNS2 \
  --guidances DISABLE \
  --executors DEFAULT \
  --steps 10000 \
  --parallel 32
```

8 сценариев × 7 schedulers = **56 ячеек** × 3-run median = 168 прогонов.
CSV-результат — `results_*/benchmark_results.csv`.

**Что смотреть:**
1. Кто из не-сабмиченных (MULTI_GREEDY / CONGESTION_GREEDY / SSP_GREEDY)
   обгоняет TOPK_HUN total на 8-сценарной выборке?
2. На warehouse (fulfill-A/B/C — главная просадка против конкурента) — кто
   сильнее всего?
3. Если кто-то даёт ≥ +0.05 к TOPK_HUN total на 8 сценариях — расширять до
   полных 11 (`bos fulfill-A fulfill-B fulfill-C iron orz` добавлять, но они
   требуют больше `--steps` и compute).
4. Sweep гиперпараметров победителя (например, `MULTI_GREEDY queue_depth ∈
   {2,3,5}` × `source_weight ∈ {1,3,5}`).

## Направления улучшения scheduler'а (если MULTI_GREEDY мало)

Идеи отсортированы по сложности от Low к High. Каждая — **один scheduler-класс**, не диспатч.

### A. Sweep гиперпараметров TOPK_HUN / MULTI_GREEDY / LNS

- **TOPK_HUN** (текущий flagship): sweep `source_weight ∈ {1..6}`,
  `k ∈ {50, 100, 200, 500}`, `threshold ∈ {500, 1000, 2000, 5000}` — sub
  #14 был `(5, 100, 2000)`, sub trial sw=1 в работе. Регрессии #14: room-A
  −81 vs #13 HUN sw=3, orz −299. Возможно глобальный optimum иной.
- **MULTI_GREEDY**: `queue_depth ∈ {1, 2, 3, 5}` × `source_weight ∈
  {1, 2, 3, 5}` (default qd=1 sw=5 — это тоже самое что GREEDY sw=5).
  Победитель → новый default в `kDefaults`.
- **LNS**: `swap_fraction`, `objective_kind ∈ {SUM, SUM_SQ, P95_SUM}`,
  `initial_solver`, `destroy_max_iters`. На fulfill-A LNS уже даёт wins
  (бюджет 5000ms — anytime солвер выигрывает).

**Сложность:** Low. **Ожидание:** +0.1–0.3 к total.

### B. Congestion-aware scoring (учёт пересечения путей)

Сейчас GREEDY/MULTI_GREEDY оценивает каждую (r, t) пару независимо. Если 5 роботов рвутся к одной зоне — все получат высокий score, реально проедут двое. Идея — штрафовать пересечения путей с уже назначенными роботами.

**Алгоритм:**
1. После назначения робота `r` к задаче `t`, инкрементировать счётчик `path_load[node]` для всех node на пути `r → t.targets[0] → ... → t.targets[k]`.
2. При оценке следующей пары `(r', t')` к incremental dist прибавлять `congestion_weight * sum(path_load[node])` по всем node нового пути.
3. Сортировка по обновлённому score → наименее пересекающиеся идут раньше.

Потребуется shortest-path запрос (или приближение через `hm` + промежуточные узлы по граду). Реализуемо за один проход по `Graph::get_neighbors`.

**Сложность:** Medium. **Ожидание:** +0.2–0.5 к total.

### C. Lookahead на следующую задачу (next-task placement)

При назначении (r, t) учитывать не только время выполнения t, но и **где r окажется после t** относительно ожидаемой следующей задачи. Если `r` финиширует в зоне, где много свежих задач — это плюс.

**Эвристика:**
- Поддерживать `task_density[zone]` — число свежих задач в каждой зоне карты (грубая решётка 16×16 над `nodes`).
- Score(r, t) = `dist(r, t) - lookahead_weight * task_density[zone(t.targets.back())]`.
- Зоны с высокой плотностью задач — выгодные «парковочные» точки.

**Сложность:** Medium. **Ожидание:** +0.1–0.3 к total. Особенно полезно на iron / fulfill (10K агентов с равномерным потоком задач).

### D. Hungarian / auction-based assignment ✅ ЧАСТИЧНО СДЕЛАНО

- **Hungarian на полной матрице** — реализован в `HUNGARIAN_GREEDY`
  (#13, threshold=300). Дал +1.87% к GREEDY total.
- **Hungarian на top-K кандидатов** — реализован в `TOPK_HUNGARIAN_GREEDY`
  (#14 ★, k=100, threshold=2000). Дал +9.13% к HUN total. **Текущий flagship.**
- **Auction (Bertsekas)** — НЕ реализован. Может сходиться быстрее на больших N
  (но fallback на heap для N≥2000 уже работает).
- **Decomposition по зонам** — НЕ реализован. На warehouse / iron мог бы
  позволить честный Hungarian внутри зон вместо greedy heap fallback.

**Что осталось:** decomposition по зонам для N≥threshold (warehouse, iron, orz).
Если внутри зоны N_zone ≪ 2000 — Hungarian честный; зон 4–16 параллельно.
**Сложность:** Medium-High. **Ожидание:** +0.1–0.3 на больших N.

### E. Динамическое перераспределение (re-assignment) — ✅ СДЕЛАНО + БОЛЬШОЙ ВЫИГРЫШ (2026-06-09)

Задача переназначаема, пока владелец не дошёл до первого waypoint'а (idx_next_loc==0
И далеко). Реализовано через `LORR_SCHEDULER_REASSIGN=1`, но РАБОТАЕТ только в паре с
**BACKGROUND scheduler mode** — синхронно reassign коллапсирует (budget-блоут: ~весь
флот свободен каждый тик → шедулер не успевает). BG уводит scheduler с критического
пути → reassign открывается. Полная история — [`loop/HANDOFF.md`](loop/HANDOFF.md) §3,
[`loop/background_iter_results.md`](loop/background_iter_results.md). Commits 7f22881…6619a47.

**Итоговый config:** `LORR_SCHEDULER_MODE=BACKGROUND LORR_SCHEDULER_REASSIGN=1
LORR_SCHEDULER_BG_REASSIGN_GUARD=6 LORR_SCHEDULER_REASSIGN_CAP=3000` (всё 10k steps, vs DEFAULT):

| карта | прирост | errors |
|---|---:|---|
| maze-A/B+room-A/B+rand-A/B/C/D (threads 1) | **+17%** | ~0 |
| fulfill-B 5k (threads 8) | **+28%** | 0 |
| fulfill-A 10k (threads 8) | **+63%** (16176 vs 9812) | низко |

Anti-oscillation сделан не счётчиком, а тремя механизмами: **delta-apply** (применять
только осознанную дельту воркера), **about-to-open guard** (не двигать почти-открытые
задачи — гасит lag-errors 15627→4), **reassign_cap** (ограничить reassignable на больших
картах, иначе воркер не успевает → fulfill-A коллапс −80%; cap=3000 → +63%). Всё default-off.

**Осталось:** iron/orz/bos/fulfill-C на 10k + решение о дефолте флагмана (capped per-map).
**NB:** fulfill (большое N) гонять с `--threads 8`, иначе не считается.

### F. Kuhn-Munkres на маленьких задачах (room/maze)

На room-A/B и maze-A/B у нас N=200 / N=50 агентов — здесь Hungarian реально влезает в `time_limit/2`. Можно сделать **fallback ветку** в GREEDY: если `N < threshold` → Hungarian, иначе — обычный greedy.

Это **не диспатч по map_type** — это runtime-проверка `if (robots.size() < 300)`, что является одним scheduler-классом с двумя режимами.

**Сложность:** Medium. **Ожидание:** +0.1–0.2 (room/maze уже близки к LH).

## Изучить публичные решения

LoRR-2024/2025 Scheduling Track имеет публичные репо победителей. Найти, прочитать, перенести идеи. На лидерборде должны быть имена команд / ссылки. Перепроверить через https://www.leagueofrobotrunners.org/leaderboard.

## Критерии успеха

- [x] **Hungarian-семейство сабмичено** (#13 HUN, #14 TOPK_HUN, #15/#16 LNS).
  TOPK_HUN ★ flagship total 6.834 — лучший среди наших.
- [ ] **MULTI_GREEDY/CONGESTION_GREEDY/SSP_GREEDY** прогнаны на S-track условиях
  (DEFAULT planner + DISABLE guidance + DEFAULT executor) × 8 сценариев × 3-run
  median. Понять, какие из них могут дать ≥ +0.05 к TOPK_HUN total.
- [ ] Хотя бы один новый scheduler (или новая конфигурация TOPK_HUN/LNS) даёт
  **глобальное** улучшение к total ≥ +0.1 (3-run median, 11 карт). Цель —
  закрыть gap до конкурента 7.628 хотя бы на 30%.
- [ ] Нет деградаций > 5% ни на одной карте по сравнению с #14 TOPK_HUN sw=5
  (room-A текущая слабая точка #14: −81 tasks vs #13 HUN sw=3 — допустимо
  только при компенсирующих wins на других картах).
- [ ] Победитель прошёл финальный bench (все 11 карт включая iron / fulfill /
  orz / bos) → готов к S-track submission #17+.

## Полезные файлы

- [`solution/src/scheduler/greedy/greedy_scheduler.{hpp,cpp}`](../src/scheduler/greedy/) — текущий GREEDY.
- [`solution/src/scheduler/greedy/multi_task_greedy_scheduler.{hpp,cpp}`](../src/scheduler/greedy/) — MULTI_GREEDY (готов, не во flagship).
- [`solution/src/bridge/shared_env_bridge.cpp`](../src/bridge/shared_env_bridge.cpp) — диспетчер scheduler'а в bridge.
- [`solution/src/utils/config.hpp`](../src/utils/config.hpp) — `SchedulerConfig`, `GreedyConfig`, `MultiGreedyConfig` + комментарии с описанием семантики.
- [`solution/src/environment/info.hpp`](../src/environment/info.hpp) — `enum class SchedulerType`. Сюда добавлять новые типы.
- [`default_planner/scheduler.cpp`](../../default_planner/scheduler.cpp) — DEFAULT scheduler (unmodified). Полезно почитать как baseline.
- [`solution/readme/scheduler/greedy_vs_default_scheduler.md`](greedy_vs_default_scheduler.md) — старый разбор GREEDY vs DEFAULT (актуальные цифры в [`../problem/submission.md`](../problem/submission.md)).
- [`solution/readme/problem/test_system.md`](../problem/test_system.md) — параметры всех 11 карт (N агентов, plan budget, action_cost, total calls).
- [`solution/readme/problem/submission.md`](../problem/submission.md) — журнал всех сабмитов и актуальный max лидерборда.

## Что НЕ делать

- Не делать диспатч scheduler по `map_type`. Submission — один scheduler на все карты.
- Не предлагать warm-start между планингами как улучшение для scheduler.
- Не ломать default executor / planner. Это направление — только scheduler.
