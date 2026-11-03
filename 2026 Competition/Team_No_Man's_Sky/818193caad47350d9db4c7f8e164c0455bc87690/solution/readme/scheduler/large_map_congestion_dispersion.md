# Large-map scheduler dispersion — within-solve congestion в greedy-heap

> Статус: **кандидат на реализацию** (2026-06-12, из autoresearch iter1). Не зашиплено,
> кода ещё нет. Reference impl существует (`CongestionGreedyScheduler`). Все ссылки на
> код верифицированы по исходникам, не по пересказу агентов.

## TL;DR
Флагман-scheduler `TopkHungarianGreedyScheduler` на больших картах (`n ≥ threshold=2000`:
bos/orz/fulfill/iron) вырождается в **greedy-heap**, который назначает задачи из
**замороженной** cost-таблицы `dp` — он НЕ видит затор, который сам создаёт (200 роботов с
самой дешёвой задачей через одно горло коридора → все 200 туда). Фикс: перенести в greedy-heap
**within-solve zone-load dispersion** из уже-готового `CongestionGreedyScheduler` (после
каждого назначения штампуем нагрузку по зонам пути и lazily пере-оцениваем кандидатов →
scheduler разводит агентов по маршрутам). Флаг-гейт `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT`
(default 0 = no-op, байт-в-байт).

## Проблема (верифицировано по коду)

`TopkHungarianGreedyScheduler::solve()` выбирает алгоритм по числу свободных роботов `n`
([topk_hungarian_greedy_scheduler.cpp:872](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:872)):
```
const uint32_t n = free_robots.size();
if (n > 0 && n < threshold) { solve_topk_hungarian(); }   // close-to-optimal
else                        { solve_greedy_heap();    }   // n >= threshold
```
`threshold = 2000` (default, [config.hpp:801](../../src/utils/config.hpp:801) +
коммент :1489 «на rand-A N=1500 — Hungarian, на iron — fallback»). Значит:
- **n < 2000** (rand n=1500, мелкие карты) → Hungarian.
- **n ≥ 2000** (bos 2000, orz 4000, fulfill-B 5000, fulfill-A/C + iron 10000) → **greedy-heap**.

`solve_greedy_heap` ([topk:812](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:812)):
строит min-heap из `dp[r][0]` (у каждого свободного робота — его самая дешёвая задача), достаёт
глобально-минимальную пару `(dist, r, task)` и при свободной задаче **сразу назначает**
`add(r, task_id)`. Стоимости — из **замороженного** `dp` (`dp[r][index].first`, ASSERT 512 на
mismatch). `dp` строится `rebuild_dp` ДО solve ([topk:420/432](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:420),
`row[i] = {get_dist(r,t), t}`) и **внутри solve НЕ пере-считывается** при назначениях.

→ **Congestion-blind:** scheduler не учитывает, что назначая роботов в одну область, он сам
создаёт там толкучку. На флагмане `get_dist` ([topk:108](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:108))
= чистая HM-дистанция (`congestion_active=false`, `dhm_lambda=0` в kDefaults) → `dp` = просто
ближайшие задачи по HM. Затор расхлёбывает планер (EPIBTX) ниже по пайплайну.

⚠ Это НЕ то же, что **scheduler-DHM** (`dhm_lambda>0`, congestion_active-ветка get_dist:156):
тот — **cross-tick** decay-EMA heatmap (история заторов прошлых тиков). Здесь — **same-tick
self-induced funneling** внутри одного solve. Ортогональны.

## Reference impl: CongestionGreedyScheduler (verified)

`CongestionGreedyScheduler` уже реализует ровно нужный механизм (но это отдельный scheduler-тип,
не зашиплен; нужен ПОРТ в topk greedy-heap):

- **Зоны:** `pos_to_zone(pos)` ([congestion_greedy:85](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:85))
  — клетка → грубая зона (решётка `zone_size`, env `LORR_CONGESTION_GREEDY_ZONE_SIZE`).
  `path_zones_between(a, b, out)` ([:98](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:98))
  — путь a→b в последовательность зон (дедуп подряд идущих).
- **Стоимость:** `get_dist` ([:178](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:178))
  `= get_dist_no_congestion(базовая HM) + get_congestion_penalty`.
  `get_congestion_penalty` ([:151](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:151))
  `= congestion_weight · Σ zone_load[z]` по зонам пути (robot.start→targets[0] через
  `path_zones_between` ∪ кэш `task_path_zones[t]` для targets[0]→targets.back()).
- **Штамп:** `stamp_path(r, t)` ([:189](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:189))
  — после назначения ИНКРЕМЕНТИТ `zone_load[z]` по зонам пути.
- **Lazy re-pricing heap** ([solve :482-519](../../src/scheduler/greedy/congestion_greedy_scheduler.cpp:482)):
  heap-элемент `{base+pen, r, index}`. Цикл: pop top; пере-считываем текущий `fresh = base +
  current_pen`; если `dist != fresh` (zone_load изменился с момента push → элемент stale) —
  **re-push с fresh** и continue (не назначаем); иначе (актуален + задача свободна) → assign +
  `stamp_path`. Классический lazy-deletion priority queue → heap всегда отдаёт реально-дешёвую
  пару при ТЕКУЩЕЙ нагрузке.

## План порта (в topk greedy-heap)

Флаг `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT=W` (НОВЫЙ; default 0 = no-op → байт-в-байт
флагман). При W>0:
1. **Zone-машинерия:** переиспользовать `pos_to_zone`/`path_zones_between`/`zone_load` из
   `CongestionGreedyScheduler` (вынести в общий util или скопировать в topk; `zone_size` через
   тот же `LORR_CONGESTION_GREEDY_ZONE_SIZE` или свой). `zone_load` — `assign(num_zones, 0)` в
   начале `solve` (per-tick reset).
2. **get_dist congestion-член:** в `solve_greedy_heap` (НЕ в `rebuild_dp` — там frozen база
   остаётся как dp-база) считать эффективную стоимость `dp[r][index].first + W·Σ zone_load[пути]`.
   Кэш `task_path_zones[t]` (targets[0]→back) построить один раз перед solve.
3. **Lazy re-pricing:** в heap-цикле `solve_greedy_heap` ([topk:834](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp:834))
   при pop пере-считывать `fresh = dp-base + W·current_zone_penalty`; если `fresh != popped_dist`
   → re-push `{fresh, r, index}` continue; иначе assign + инкремент `zone_load` по зонам пути
   назначенного робота (порт `stamp_path`). Прямой порт цикла из congestion_greedy:496-519.
4. **Hungarian-путь** (`n<threshold`) НЕ трогаем (W>0 активен только в greedy-heap-ветке) →
   на rand/мелких картах байт-в-байт.

## Риски / честные оговорки (из autoresearch verify)
- **Магнитуда на EPIBTX-флагмане НЕ доказана.** Анкер «+6.45% rand-C» (scheduler-DHM iter0)
  был на **Hungarian-пути** (rand-C n=1500 < 2000), а dispersion целит **greedy-heap** (n≥2000) —
  это не та ветка, цифра не переносится. На больших картах эффект неизвестен.
- **Overhead при n=10000** (fulfill/iron): per-pop пере-оценка + path_zones под дедлайном. DHM уже
  толкал solve_ms 16→59ms (rand-A), 190→261ms (fulfill-A). Нужен watch `solve_ms`/`rebuild_dp_ms`;
  при риске — cap или narrow-map exclusion.
- EPIBTX, возможно, уже частично разводит потоки через joint goal+movement derivation → эффект
  scheduler-dispersion может быть меньше ожидаемого (или near-zero).
- **Зависит от eval-веса больших карт.** orz на S-track гоняет stock DEFAULT planner (наш EPIBTX
  там отключён) — проверить, на каком треке эти карты считаются.

## План бенча
1. Реализовать флаг (default 0), убедиться W=0 → байт-в-байт (env-sweep `=0` == baseline).
2. A/B `--env-sweep LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT=0,<W1>,<W2>` на **больших картах**
   (n≥2000): bos, orz, iron (+ fulfill-A/B/C если разрешено), `--parallel 2 --threads 16`,
   10000 тиков, real delay. Watch `solve_ms`/`rebuild_dp_ms` (overhead) + `scheduler.*` метрики.
3. Свип `zone_size` и `W` (как congestion_greedy: zone_size грубее → дешевле, но грубее dispersion).
4. Acceptance: throughput-плюс на ≥1 большой карте вне шума БЕЗ регресса solve_ms за дедлайн и
   без регресса maze-A/B+room-A/B+rand-A/B/C/D (на maze-A/B+room-A/B+rand-A/B/C/D W не активен → должно быть flat). Если плюс — RANDOM/large-gate
   и бейк под нужные карты (или *_RANDOM_ONLY-стиль гейт по типу карты).

## Почему это реальный headroom (в отличие от maze-A/B+room-A/B+rand-A/B/C/D EPIBTX)
- **НЕ один из ~40 off-экспериментов EPIBTX** — within-solve dispersion в flagship topk
  greedy-heap никогда не портировали (это отдельный scheduler-класс).
- Целит **большие карты** (orz/bos/fulfill/iron) — после того как maze-A/B+room-A/B+rand-A/B/C/D/rand EPIBTX-ось
  доказанно исчерпана (3 промаха + диагноз, см. [todo.md](../todo.md) §«Autoresearch iter1»).
- **Reference impl готов** → порт, а не изобретение. Флаг-гейт, reversible, default-off.

См. также: [`improve.md`](improve.md), [`schedulers.md`](schedulers.md),
история autoresearch — [`loop_ideas/autoresearch_iter1/scheduler-ideas.md`](../../../loop_ideas/autoresearch_iter1/scheduler-ideas.md).
