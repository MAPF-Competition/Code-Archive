# S-track scheduler — ранжированные идеи улучшения (2026-06-28)

> **Статус:** pre-test research. Цифры impact/confidence — оценки трёх ревьюеров
> (impact/data, correctness/feasibility, novelty/literature), агрегированные
> усреднением. **Никаких прогонов ещё не было** — ничего не «доказано», все «потолки»
> гипотетические. Источник истины — код (`solution/src/scheduler/`), не этот файл.
>
> Связанные: трёхсторонний разбор gap → [`strack_gap_analysis.md`](strack_gap_analysis.md);
> code-verified механика → [`../../../loop_ideas/scheduler_strack/`](../../../loop_ideas/scheduler_strack/).
>
> ⚠ **Пере-ранжировано 2026-07-02** под свежий снапшот противника (iron вернулся в цели,
> small-блок повышен, #1/#2 переформулированы в per-map, greedy-ветка ≈ только tick-0 при
> reassign-off) — [`strack_gap_2026-07-02.md`](strack_gap_2026-07-02.md) §7.

## Executive summary

На Scheduling-track сервер форсит stock planner + stock executor — различает команды
**только наш scheduler**. Суммарно мы отстаём от конкурента на **−1.107 score**, из них
**orz −0.480 — это ≈43% всего gap** (конкурент берёт ×3 задач: 8586 против наших 2825;
сток тоже ~2900 — оба congestion-blind, конкурент делает принципиально другое). При этом
мы **проигрываем самому стоку** на двух картах — **fulfill-A (−0.116)** и **fulfill-C
(−0.054)** — это self-inflicted регресс (greedy-regime `sw=5` + BACKGROUND-reassign churn),
и его возврат (~+0.17 score) — **самое дешёвое и высокоувернное**, что можно сделать.

Ключевая корректностная находка ревью (verified по коду): **scheduler-DHM congestion на
S-track — структурный no-op.** Поле плотности (`recompute_congestion`) кормится
`get_movement_heatmap()`, который заполняют ТОЛЬКО наш-код компоненты — EPIBTX-планер
(`epibtx_solve.cpp:355-358`) и наш executor (`executor_dispatch.cpp`) — а на S-track **оба
stock**. Stock `src/Executor.cpp` (21 строка, **0 ссылок на heatmap** — проверено) и stock
`default_planner` heatmap не трогают → heatmap пуст → `penalty=0` при любом `dhm_lambda`. Поэтому «просто включить DHM на orz» = guaranteed false-negative. Любая
congestion-идея на S-track обязана строить сигнал из источника, которым scheduler **владеет**
(env-snapshot `curr_states` или текущее назначение), а не из execution-heatmap.

---

## 1. Ранжированная мастер-таблица

Сортировка по блендy `impact×confidence`, затем по «coolness». Жирным — топ-выборы.
Дубликаты схлопнуты в один эксперимент (35 входных идей → ~14 различимых).

| # | Идея (эксперимент) | Карты-цели | Impact | Conf | Effort | Coolness | Рекомендация |
|--:|---|---|--:|--:|---|---|---|
| 1 | **S-track профиль: reassign-OFF (2×2 mode×reassign)** | fulfill-A/B/C | **7.0** | **8.6** | low | низкая | **try-first** |
| 2 | **Greedy-regime `source_weight` (N-gated, sw=1 на больших)** | fulfill-A/B/C, orz | **6.0** | **7.3** | low | низкая | **try-first** |
| 3 | **BLOCKER: DHM-congestion = no-op на S-track** (гейт, не фича) | — (redirect) | 4.0 | **9.5** | low | средняя | **учесть (gate)** |
| 4 | Schedule-derived / endpoint-load поле в `get_dist` | fulfill-A/B/C, orz | 4.3 | 5.0 | medium | средняя | research-more |
| 5 | scheduler-built self-heat → wall-aware DHM (GAME-gate) | **orz**, fulfill | 5.7 | 4.3 | high | **высокая** | research-more |
| 6 | Within-solve congestion (HM-gradient stamp + lazy reprice) | **orz**, fulfill | 5.3 | 4.6 | medium-high | **высокая** | research-more |
| 7 | Zone-decomposed Hungarian (+ load-spread prior) | orz, fulfill, малые | 5.0 | 3.7 | high | **высокая** | research-more |
| 8 | Fleet-throttle / «disabling agents» (active-fraction) | **orz**, maze-B, room | 4.2 | 4.0 | medium | **высокая** | research-more |
| 9 | Task-side regret (faithful RMCA, per-task) | orz, fulfill | 3.3 | 5.3 | low | средняя | test |
| 10 | Regret-order флаг (уже есть, A/B на orz) | orz | 3.5 | 5.3 | low | низкая | test |
| 11 | GRAND flow-rebalance layer (RL-free) | orz, fulfill | 4.5 | 2.8 | high | **высокая** | research-more |
| 12 | Static region demand-cap (orz moonshot) | orz | 3.5 | 2.8 | high | **высокая** | research-more |
| 13 | `task_metric` min-over-4-dirs (confound-remover) | fulfill | 1.8 | 6.0 | low | низкая | test (bundle) |
| 14 | rebuild_dp spatial K-nearest cap (defensive speed) | fulfill-B | 2.0 | 5.7 | medium | низкая | test |
| 15 | Reassign-margin gate (hard min-improvement) | fulfill (combined-track) | 2.5 | 3.8 | medium | низкая | research-more |
| 16 | refine() bounded-LNS A/B (малые карты) | maze-B, room-A | 1.8 | 4.3 | low | низкая | test |
| 17 | solve-every-k cadence throttle | fulfill, orz | 2.3 | 3.3 | low | низкая | test/skip |
| — | ~~congestion-cost-on-game-maps~~ (ungate dhm_lambda) | — | 1.0 | 8 | low | — | **skip (no-op)** |
| — | ~~dhm-strack-congestion~~ (ungate dhm_random_only) | — | 2.0 | 7 | high | — | **skip (no-op)** |
| — | ~~exec-wait-congestion-field~~ (PCost из waits) | — | 1.3 | 5 | medium | — | **skip (unobservable)** |

**Главный вывод по таблице.** Дёшево-и-уверенно (#1, #2, #13) — это возврат
self-inflicted регресса на fulfill-A/C к нашему же #14 и долечивание greedy-метрики;
**это НЕ закроет orz/конкурента**. orz −0.480 достижим ТОЛЬКО через congestion/spreading
(#4–#7) или throttling (#8), и для каждого из них realized-magnitude на фиксированном
stock planner **не доказан** (confidence 3–5 поперёк).

---

## 2. «Try first» — дёшево + высокая уверенность

### 2.1. S-track профиль: reassign-OFF (откатить combined-track BG+reassign дефолт)

**Механизм.** Текущий kDefaults флагмана — `mode=BACKGROUND` + `enable_reassign=true` +
`reassign_cap=3000` (config.hpp, секция `.scheduler`, проверено). При reassign-on
`prepare_robots_and_task_pool` (`scheduler_dispatch.cpp:237-291`) каждый тик освобождает
задачи у роботов, ещё не прошедших первый waypoint и стоящих далеко (`manh>2`), а cap
**оставляет переназначаемыми самых ДАЛЬНИХ** (сортировка по возрастанию Manhattan, пинит
ближайших — `:282-291`) — то есть самых mid-flight, у которых переназначение тратит больше
всего уже сделанного роллаута. BACKGROUND delta-apply затем отдаёт stock window-PIBT другой
набор фиксированных целей каждое окно. Stock planner берёт `goal_locations.front()` как
фиксированную цель (он не умеет пере-выбирать цель) → goal-flapping, которое он не
переваривает. Это EPIBTX-синергия (там STEP-planner поглощает re-targeting), а не
scheduler-alone выигрыш. По данным docs: #35 (BG+reassign) регрессирует **все три** fulfill
относительно #14 (plain sync reassign-off). Возврат к #14 = возврат ~+0.17.

**Важный нюанс (открытый под-вопрос).** Идея `strack-reassign-off-profile` утверждает, что
**BACKGROUND + reassign-OFF** (сохранить +2.1% critical-path offload, выкинуть churn) лучше,
чем full `DEFAULT`-sync. Но этот +2.1% offload был замерен с EPIBTX-планером, не на stock —
на S-track planner и так получает `time_limit/2`, а HM precomputed (sync = no-op), так что
перенос offload-выигрыша **не доказан**. → гонять полный **2×2**, не предполагать.

**A/B.** `LORR_SCHEDULER_MODE={DEFAULT,BACKGROUND}` × `LORR_SCHEDULER_REASSIGN={0,1}` на
fulfill-A/B/C + orz + bos + rand-A, `--planners DEFAULT --executors DEFAULT --guidances
DISABLE`. Крупные (fulfill/iron): `--parallel 4 --threads 16`; малые: `--parallel 64
--threads 1` — **раздельными командами**. Выбрать пару с лучшим capped per-map score.

> ⚠️ **Перед заявлением «+0.17»** проверить baseline бенча: восстановление считается
> относительно ТЕКУЩЕГО shipping-дефолта (BG+reassign). Если бенч уже гоняет plain #14 —
> дополнительного выигрыша **ноль**, ценность идеи только в том, чтобы submission-сборка
> S-track была plain, а не BG+reassign. Возврат **не** закрывает gap к самому стоку на
> fulfill-A (8370 < 11060) — это глубже (см. #2/#4/congestion).

### 2.2. Greedy-regime `source_weight` (N-gated, sw=1 на больших картах)

**Механизм.** `get_dist = base_offset·ow + dist(robot→wp0)·source_weight + task_metric[t]`
(`topk_hungarian_greedy_scheduler.cpp:101-102`); `source_weight=5` (config.hpp) читается один
раз в `update()` и используется **обеими** ветками. `solve()` выбирает ветку по `n <
threshold` (`:912`, threshold=2000), поэтому на orz(4000)/fulfill-B(5000)/fulfill-A/C(10000)/
iron(10000)/bos(2000) почти всегда работает **только** `solve_greedy_heap` — голый
edge-first. При sw=5 первый сегмент (сотни клеток) ×5 доминирует над `task_metric` → greedy
матчит «кто ближе к pickup», а не «кто завершит errand раньше». Stock использует sw=1
(честный chained makespan). История (improve.md): fulfill-A/B хотят sw=1, fulfill-C sw=2,
bos/rand-A sw=5 — **глобального оптимума нет** («sw меняет режим, не интерполирует»). Решение:
**N-gated split** — greedy-ветке дать свой sw, применяемый только при `free_robots ≥
big_n_threshold`; default = текущий sw=5 (байт-в-байт). Это «два режима одного класса»
(разрешено). N-gate важен, т.к. bos (N=2000) и fulfill (N=5000+) обе в greedy-ветке, но
хотят **противоположный** sw — только N их разделяет.

**Поправки ревью (учесть в эксперименте):**
- Под reassign-OFF (#14) на fulfill-A/C `n`=newly-free мал → в steady-state там работает
  **Hungarian**, не greedy heap. Значит greedy-sw бьёт в основном **fulfill-B + orz**, не
  fulfill-A/C steady. **Не дублировать** «+0.17» между #1 и #2 — пересекаются.
- **rand-A (N=1500) < threshold=2000** → идёт по Hungarian, sw=5 у него остаётся при любом
  N-gated greedy-sw. Boundary, который N-gate защищает, — это **bos (N=2000)**. Обязательно
  гонять bos в свипе (риск регресса на границе). Можно рассмотреть **N-ramped** sw (плавный
  спад 5→1 при росте n) вместо жёсткого шага — защитит bos на границе.
- #14 уже гоняет sw=5 и всё равно проигрывает стоку на fulfill → sw=1 закроет **часть**, не
  весь gap к стоку.

**A/B.** Новое поле `source_weight_greedy` (env `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT_GREEDY`,
default = `source_weight` = no-op) + `big_n_threshold`. Свип `{1,2,3,5}` на fulfill-A/B/C +
orz + iron + **bos** (boundary), `--planners DEFAULT`. Подтвердить, что малые
(rand-A/room/maze) не задеты (Hungarian-режим). Гонять **поверх** профиля #1.

### 2.3. (bundle) `task_metric` min-over-4-dirs — снять confound

**Механизм.** `task_metric[t]` строится как сумма `dyn_or_hm(get_node(Position(src,0)), dst)`
(`:438`) и в базе `dp_scheduler.cpp:199-203` — везде hardcoded `dir=0`. HM мульти-источниковая
по 4 ориентациям, так что `dir=0` — систематический per-leg перекос стоимости multi-stop
задач. Флагман уже имеет `hm_from_cell` (`:114-127`), который минимизирует по 4 dir (но
используется только для lookahead). Замена `dir=0`→`hm_from_cell` в `task_metric` почти
байт-в-байт (single-stop задачи имеют пустую цепочку → не задеты).

**Поправка ревью.** `dp_scheduler.cpp:202` — это базовый `build_task_caches`, используемый
**всеми** DpScheduler-наследниками (GREEDY/HUNGARIAN_GREEDY). Если цель — только topk, править
ТОЛЬКО копию в `update()` флагмана (`:438`). Также: изменение `task_metric` сдвигает его
магнитуду относительно `sw·dist` → гонять **до** sw-свипа (#2), не вперемешку.

**A/B.** Старое vs новое на fulfill-A/B/C; ожидать малое/flat, подтвердить отсутствие
регресса на rand/room. Ценность — чистота измерения sw/congestion A/B, не headline-выигрыш.

---

## 3. «Big bets» — высокий потолок, сложнее (orz-слон)

> **Общий honest caveat.** На фиксированном stock planner рычаг scheduler'а на orz
> **ограничен**: planner берёт `goal_locations.front()` фиксированной целью и только
> congestion-routes — он НЕ может пере-выбрать цель. Конкурентский ×3 на orz, возможно,
> требует большего, чем single-pass assignment-scorer. **Realized-magnitude на orz не доказан
> ни для одной congestion-идеи** (confidence 3–5). Поэтому сначала — самый дешёвый
> congestion-зонд (#4), чтобы понять, двигает ли orz ХОТЬ ЧТО-ТО, прежде чем вкладываться в
> дорогие (#5–#7).

### 3.1. (#4) Schedule-derived / endpoint-load поле в `get_dist` — самый дешёвый congestion-зонд

**Механизм.** В `update()` доступны все текущие назначения + HM, а scheduler получает полный
env-snapshot каждый тик (`scheduler_dispatch.cpp:500`, `pending_snapshot_=env` — полная копия).
Значит можно построить грубое per-zone load-поле **из самого назначения** (куда направлен
трафик) или из плотности `curr_states`, без мёртвого execution-heatmap. Затем biasить
`get_dist` на `cong_w·load[zone]` (default `cong_w=0` = байт-в-байт). O(zones) на пару, без
per-pop reprice, глобальный Hungarian на малых картах сохранён. На больших greedy heap тогда
предпочитает «разведённые» цели. Эта группа объединяет четыре входные идеи:
`schedule-derived-congestion-field`, `endpoint-load-balanced-cost` (статический счёт taken-
задач по зонам endpoint'ов), `anticipatory-endpoint-load-within-solve` (warm-up-free,
within-solve), `demand-density-endpoint-bias` (**обратный знак** — тянет к плотным зонам, см.
ниже).

**Что построить.** `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT` (default 0) + `zone_size`. Штамповать
endpoint'ы/маршруты назначенных задач в zone-load **в конце `update()`** (после разрешения
taken/free), biasить `get_dist`.

**Критичные поправки ревью:**
- **Ordering-баг (B3 smell):** `recompute_congestion` сейчас в `before_solve`, который идёт
  **до** `update()` (`dp_scheduler.cpp:40` vs `:41`) → читает stale pre-update `is_taken`.
  Поле обязано строиться в `update()`/`solve()`, **не** в `before_solve`.
- **Знак конфликтует.** `demand-density-endpoint-bias` тянет роботов ЗАВЕРШАТЬ в плотных
  (work-dense) зонах (deadhead-reduction) — это **противоположно** spreading-away-from-load.
  Если гнать вместе — могут сократиться в ноль. Определить, какой эффект доминирует на
  warehouse, **до** комбинирования. Warehouse — movement-bound с surplus задач, так что лучший
  matcher там имеет малый headroom; endpoint-spreading правдоподобнее.
- Endpoint-only **пропускает mid-corridor** congestion — а orz-заторы именно В коридорах, не
  на endpoint'ах задач. Endpoint-вариант лучше целит warehouse endpoint-crowding, для orz нужен
  full-route (HM-gradient) штамп (#6).
- Saturating-subtract guard (get_dist возвращает uint32).

**Тест.** `cong_w={0, w1, w2}` × `zone_size={8,16}` на fulfill-A/B/C + orz + iron, `--planners
DEFAULT`, профиль reassign-off. Проверить flat на малых и стабильный solve_ms. **Использовать
как калибровку**: двигает ли congestion-awareness orz вообще, прежде чем #5–#7.

### 3.2. (#6) Within-solve congestion — HM-gradient stamp + lazy reprice

**Механизм.** `solve_greedy_heap` (`:664-730`) назначает из **замороженного** dp и никогда не
re-price'ит (на skip он лишь re-push'ит следующий index ТОГО ЖЕ робота, `:721-723`, без
изменения cost) → не видит затор, который сам создаёт: если у 200 роботов дешевейшая задача
ведёт через одну клетку коридора, все 200 идут туда. Фикс: после каждого `add(r,t)` штамповать
`zone_load` вдоль маршрута и лениво re-price'ить кучу (re-push с `base + W·zone_load`, lazy-
deletion PQ). **Heatmap-free** (self-induced, внутри одного solve) → blocker #3 не применяется.
Эта группа = `within-solve-zone-dispersion-real-route` + `self-induced-congestion-greedy-term`
+ `lazy-cellload-penalty-in-getdist` + `waterfill-load-penalty`.

**КРИТИЧНО — фикс бага удалённого scheduler'а.** Удалённый `CongestionGreedyScheduler` (git
`6a3c778`) был кривым ТОЛЬКО потому, что `path_zones_between` использовал straight-line
интерполяцию `r1 + (dr*s)/steps` (проверено в `6a3c778~1:88-115`, **без проверки стен**) →
пересекал стены/полки на orz/warehouse. Замена на **HM-gradient walk** (шагать к соседу с
наименьшим `get_hm` к следующему waypoint) штампует **реальный** коридор, wall-respecting.

**Риски:** (1) бюджет при N=10000 — O(path_len) per pop + re-push; нужны caps на длину
пути/число зон + large-или-RANDOM/GAME gate; (2) `04_strack_history.md PART F` помечает
«не оживлять pairwise-congestion в get_dist (dead end, structural cong 0.93)» — **НО** этот
вердикт замерен под EPIBTX combined-track, **не** на stock S-track fixed-goal planner, где
manufactured chokepoint-demand роутер дис solve'ить не может. На S-track это **не**
подтверждённый dead-end. Endpoint-cell load (#4) — **другой** механизм, чем pairwise-path
(#6): вердикт про path-overlap, не про demand-placement. (3) magnitude не доказан (DHM iter0
двигал только rand-C, на Hungarian-пути, под EPIBTX — другой стек).

**Что строить / тест.** `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT` (default 0 → байт-в-байт) +
HM-gradient stamp + lazy reprice в `solve_greedy_heap`. Верифицировать W=0 == baseline. A/B
`{0, small, large}` W × `zone_size {4,8,16}` на orz/bos/iron (+fulfill), `--planners DEFAULT`.
Следить за solve_ms/rebuild_dp_ms на overrun. **Начинать с самого дешёвого** (lazy-cellload,
без Дейкстры) или endpoint-only.

### 3.3. (#5) Scheduler-built self-heat → wall-aware DHM (GAME-gate)

**Механизм.** Единственный способ **легально** использовать существующую wall-aware DHM-машину
на S-track. `recompute_congestion` (`:160-229`) → `DynamicHeuristicMatrix::recompute` строит
backward-Дейкстру по rotation-aware графу с `cost(forward into c)=graph_weight+round(λ·norm·
scale)` — штраф вдоль реального маршрута, per-cell, wall-respecting. Проблема: heatmap пуст
(blocker #3). Фикс: построить presence/traffic-поле **самим scheduler'ом из
`env->curr_states[i].location`** (scheduler их видит — snapshot `:500`), с EMA-decay, и
скормить его DHM **вместо** мёртвого `get_movement_heatmap()`. Плюс расширить gate
(`dhm_random_only && !=RANDOM → return`, `:177-179`) на allowlist `MapType::GAME` (orz —
единственная GAME-карта) — санкционированный map-type gate (зеркало `dhm_random_only`).

**Критичная поправка ревью (idea understates).** В BACKGROUND-режиме heatmap **замораживается
на main-потоке** в момент submit (`scheduler_dispatch.cpp:507-509`,
`pending_heatmap_=get_movement_heatmap()` — это пустой singleton). Self-built поле **нельзя**
гнать через `get_movement_heatmap()`/frozen-snapshot путь. Строить presence-поле **напрямую
из `snapshot->curr_states` внутри `recompute_congestion`** (worker-local), затем `build_row`.
`recompute` уже принимает `anticipatory_penalty` per-cell вектор — есть инфра.

**Риски:** high effort (EMA presence + per-tick Дейкстра при N=4000–10000 в `dhm_budget_ms`;
cross-tick history в BG-snapshot модели); magnitude не доказан; iron держать **gated off** (мы
iron уже выигрываем). Дороже всех viable congestion-путей.

**Тест.** `LORR_TOPK_HUNGARIAN_DHM_SELF_HEAT=1` (default 0) + GAME-gate. Свип `dhm_lambda
{0,1,2,4}`, `dhm_scale {2,4,8}`, `dhm_max_targets`, `dhm_recompute_every {1,3,5}` на orz,
`--planners DEFAULT`. Подтвердить бюджет (BACKGROUND) и flat на maze/room/tunnel.

### 3.4. (#7) Zone-decomposed Hungarian (+ load-spread prior)

**Механизм.** Hungarian — мёртвый код именно на больших картах с gap (`solve()` гейтит
`n<2000`, `:912`; поднятие threshold = anytime-truncation на границе строк `:485-489` + JV
O(n·m'·(n+m')) blowup). Декомпозиция: разбить free-роботов на пространственные зоны (каждая
`N_zone << 2000`), гнать честный top-K JV per zone параллельно (`launch_threads` инфра,
`dp_scheduler.cpp:150`). Даёт И near-optimal matching, И локализацию (cross-chokepoint demand
выпадает). **Лучший вариант** (`zone-decomp-hungarian-spread`) добавляет per-region
free-agent-load spreading prior на cross-region edge costs (distilled-GRAND, без RL) — именно
spreading атакует orz/warehouse congestion (GRAND бьёт даже глобальный G-OPT, добавляя
spreading). Geodesic-Voronoi регионы (shortest-path partition) — wall-aware фикс straight-line
зон удалённого scheduler'а.

**Риски (honest):** (1) **зонирование жертвует cross-zone matching** — у робота лучшая задача
может быть в соседней зоне; bipartite-splitting равенство «global == union of local» точно
только при чистой пространственной сепарации, а orz — связный с чокпойнтами → приближение,
net-знак не гарантирован; (2) бюджет при N=10000; (3) GRAND валидирован только до ~500 агентов
(наш orz=4000, fulfill/iron=10000 — в 8–20× больше) — масштабирование не доказано; (4)
warehouse movement-bound → matcher-headroom ограничен, честная цель = orz-локализация + малые
matching-карты. **iron — НЕ цель** (мы его выигрываем). Highest effort, lowest confidence.

**Тест.** `LORR_TOPK_HUNGARIAN_ZONE_DECOMP=0/1` (default 0) + `ZONE_SPREAD_WEIGHT` (default 0).
`{off}` vs `{zone-only}` vs `{zone+spread w∈2,4,8}` на orz, fulfill-A/C, малые,
`--threads 16 --parallel 4`. Бюджет per-tick при N=10000 — must fit.

### 3.5. (#8) Fleet-throttle / «disabling agents» (active-fraction)

**Механизм.** Победитель 2024 (No-Man's-Sky / Pikachu-WPPL) на Game-карте (orz-подобная,
N=4000) держал активными ~2500 ближайших-к-цели агентов, остальных парковал — «слишком много
агентов → чрезмерная интерференция в узких коридорах» → выше throughput. На S-track planner
disable нельзя, но scheduler управляет назначением: `proposed_schedule[i]=-1` → пустой
`goal_locations[i]` → stock planner паркует агента (`planner.cpp` no-goal ветка). orz reveal=
1.5N (surplus задач), так что withhold не стоит task-availability. Наш tail-fallback
(`solve()` `:931-948` + `fallback_fill`) сейчас назначает **каждого** leftover-робота — throttle
= реальное изменение. N/density-gated (разрешено).

**Критичная поправка ревью (make-or-break, unverified).** Pikachu disable был **planner-side**
(planner знает disabled-агентов и паркует их в designated-точках). Scheduler-эмуляция через −1
**не** перемещает агента — он остаётся на своей клетке. Перемещает ли stock planner агента
БЕЗ цели ИЗ коридора (истинный disabling) или оставляет торчать (всё ещё блокируя) — **не
проверено** и решает всё: −1-агент, застрявший в коридоре, **навредит**. Кроме того, чтобы
реально снизить активный флот, нужно НЕ только withhold новые, но и не пере-подтверждать
owned-but-far задачи (взаимодействует с reassign). Также throttle по сырой дистанции может
парковать **не тех** агентов — лучше комбинировать с density-сигналом.

**Тест.** `LORR_SCHEDULER_ACTIVE_FRACTION` (default 1.0 = no-op) или density-threshold. Свип
fraction `{1.0,0.9,0.8,0.7,0.625,0.5}` на orz, bos, fulfill-A/C, density-gate чтобы iron не
троттлился. Кривая должна иметь пик ниже 1.0 на orz, если механизм держится (зеркало Pikachu
Fig.7). **Сначала проверить parking-поведение** (вакейтит ли −1 агент коридор).

---

## 4. «Cool / speculative» (ресёрч) — по убыванию coolness

1. **GRAND flow-rebalance layer (#11)** — наиболее буквальный порт архитектуры конкурента:
   training-free desired-occupancy (из task-density) → region min-cost-flow rebalance → local
   Hungarian per region. TU-матрица → integral. **Потолок наивысший** (это опубликованная
   архитектура, бьющая победителя 2024 на +10%), **confidence наименьший** (2.8): GRAND
   валидирован до ~500 агентов, наши 4000–10000 — open scaling risk; RL-free density-proxy
   может недотягивать до learned guidance, от которой зависят выигрыши GRAND. Flow-LP сам
   дешёвый (грубый region-граф); стоимость — per-region local assignment (= бюджет zone-
   Hungarian). **Делать ПОСЛЕДНИМ**, после того как дешёвые congestion-зонды откалибруют, что
   вообще даёт spreading (иначе нельзя атрибутировать marginal-вклад flow-слоя).
2. **Static region demand-cap (#12)** — offline wall-aware регионы (cut top-K
   articulation/corridor клеток, label-propagation BFS), cap per-tick НОВЫХ назначений в
   entry-коридор региона, overflow через существующий fallback. Demand-side аналог flow
   edge-capacity — **единственная идея, ЛИМИТИРУЮЩАЯ, а не re-price'ящая** chokepoint-demand;
   концептуально сильнейший orz-specific рычаг. Риски: детекция articulation-клеток на orz900d
   (1491 широкий) нетривиальна/error-prone; tuning caps деликатен; orz-only (GAME-gate). Cap
   новых не растворяет demand от роботов, уже едущих к far-задаче в регионе. Пересекается с
   throttle (#8 — дешёвая версия того же принципа «лимитировать demand»). **Сначала throttle.**
3. **scheduler-built self-heat DHM (#5)** и **within-solve HM-gradient (#6)** — см. §3.2/3.3
   (cool, но классифицированы как big-bets, т.к. прямо целят orz).
4. **Task-side faithful RMCA regret (#9)** — наш `greedy_regret_order` (`:697-698`) ключует по
   gap до СЛЕДУЮЩЕЙ задачи РОБОТА (per-robot regret). Литературный RMCA (Chen et al. RA-L 2021)
   — per-TASK: (marginal cost лучшего робота задачи) − (второго лучшего), назначать max-regret
   ЗАДАЧУ её лучшему роботу. **Это другой, более defensible** competitor-гипотеза, чем наш флаг.
   Нужен task→(best,2nd-best robot) проход (инвертировать robot-indexed dp) — не O(1), но
   дёшево. Тот же warehouse-equidistant caveat вероятно ограничивает; orz — тест-кейс.

---

## 5. Per-idea detail (все выжившие)

### #1 — S-track профиль reassign-OFF
- **Механизм:** см. §2.1. reassign churn под stock planner — measured регресс (#35<#14).
- **Код:** `scheduler_dispatch.cpp:237-291` (reassign + cap, keeps farthest), `:500/507-509`
  (BG snapshot/frozen heatmap), config.hpp `.scheduler.mode/enable_reassign/reassign_cap`,
  `default_planner/planner.cpp` (fixed goals).
- **Impact 7.0 / Conf 8.6 / Effort low.** Recovers self-inflicted fulfill-A/C (~+0.17 vs
  shipping BG+reassign). НЕ закрывает gap к стоку/конкуренту.
- **Тест:** 2×2 mode×reassign, §2.1. **Verify baseline first.**

### #2 — Greedy-regime source_weight (N-gated)
- **Механизм:** см. §2.2.
- **Код:** `topk_hungarian_greedy_scheduler.cpp:90-111` (get_dist), `:370` (sw read), `:911-918`
  (branch gate), config.hpp `.topk_hungarian_greedy.source_weight=5`,
  `default_planner/scheduler.cpp` (stock sw=1). История: `improve.md` (sw-свип, нет глобального
  оптимума).
- **Impact 6.0 / Conf 7.3 / Effort low.** Частичный возврат fulfill (sw=5 #14 уже проигрывает).
  Бьёт fulfill-B + orz (не fulfill-A/C steady под reassign-off).
- **Тест:** `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT_GREEDY`, свип `{1,2,3,5}` + bos boundary, §2.2.

### #3 — BLOCKER: DHM-congestion no-op на S-track
- **Механизм:** `recompute_congestion` (`:160-229`) читает `get_movement_heatmap()`/
  `heatmap_snapshot_` (`:219-220`). Heatmap заполняет ТОЛЬКО
  `collect_movement_heatmap_from_execution` (`executor_dispatch.cpp:437`, зовётся из нашего
  `next_command` `:4347`). Stock `src/Executor.cpp` — **21 строка, 0 ссылок на heatmap**
  (проверено `grep -c heatmap` = 0). → heatmap пуст → `norm(0)=0` → `penalty=0` при любом
  `dhm_lambda`, в ОБЕИХ ветках (BG frozen pending_heatmap_ из пустого singleton `:508`; sync —
  без snapshot). Hard structural no-op.
- **Impact 4.0 / Conf 9.5 / Effort low.** Это **gate, не фича** — он убивает идеи
  «congestion-cost-on-game-maps» и «dhm-strack-congestion» как написано (skip) и блокирует
  «exec-wait-congestion-field» (wait-collector тоже в заменённом executor). Перенаправляет ВЕСЬ
  congestion-усилие на heatmap-free источники (#4/#5/#6). Также: вердикт «structural cong 0.93
  dead-end» (`04_strack_history.md PART D`) замерен под EPIBTX, НЕ на stock S-track → congestion
  на S-track **genuinely untested**.
- **Тест:** структурный, A/B не нужен. Дёшево подтвердить: `LORR_TOPK_HUNGARIAN_DHM_LAMBDA=2
  LORR_TOPK_HUNGARIAN_DHM_RANDOM_ONLY=0` на orz `--planners DEFAULT` → finished == lambda=0.

### #4 — Schedule-derived / endpoint-load поле в get_dist
- **Механизм:** см. §3.1. Heatmap-free, из назначения/snapshot.
- **Код:** `topk_...:90-111` (get_dist), `:348-467` (update), `dp_scheduler.cpp:40-43`
  (before_solve до update — stale is_taken), `scheduler_dispatch.cpp:500` (snapshot),
  `dynamic_heuristic_matrix.cpp:175` (anticipatory_penalty инфра).
- **Impact 4.3 / Conf 5.0 / Effort medium.** Самый дешёвый S-track-viable spreading-зонд;
  сохраняет global matching на малых. Калибровка для дорогих bets.
- **Тест:** `LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT` (default 0), свип, §3.1. **Строить
  post-update**, saturating-subtract, разобраться со знаком vs demand-density.

### #5 — Scheduler-built self-heat DHM (GAME-gate)
- **Механизм:** см. §3.3.
- **Код:** `topk_...:160-229` (recompute), `:130-138` (dyn_or_hm fallback), `:177-179` (gate),
  `dynamic_heuristic_matrix.cpp:52-165` (wall-aware backward-Дейкстра), `scheduler_dispatch.cpp:500`
  (snapshot curr_states), `:507-509` (frozen heatmap — НЕ использовать), `src/Executor.cpp`
  (stock shim), `info.cpp` (orz=MapType::GAME).
- **Impact 5.7 / Conf 4.3 / Effort high.** ЕДИНСТВЕННЫЙ DHM-revive, не убитый blocker'ом
  (строит своё поле). Самый principled high-ceiling orz-attack, но самый дорогой.
- **Тест:** `LORR_TOPK_HUNGARIAN_DHM_SELF_HEAT` + GAME-gate, свип lambda/scale, §3.3. Поле
  worker-local из snapshot->curr_states, НЕ через get_movement_heatmap().

### #6 — Within-solve congestion (HM-gradient stamp)
- **Механизм:** см. §3.2.
- **Код:** `topk_...:664-730` (solve_greedy_heap, frozen dp, reprice slot `:721-724`),
  `large_map_congestion_dispersion.md:36-84`, git `6a3c778~1:88-115` (удалённый straight-line
  баг), `default_planner/planner.cpp:130-204` (fixed goals).
- **Impact 5.3 / Conf 4.6 / Effort medium-high.** Highest ceiling для orz; heatmap-free.
  Reconcile с PART F (EPIBTX-measured, не S-track). Budget risk при N=10000.
- **Тест:** `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT` (default 0), HM-gradient + step-cap, §3.2.
  Начать с lazy-cellload (без Дейкстры).

### #7 — Zone-decomposed Hungarian (+ spread)
- **Механизм:** см. §3.4.
- **Код:** `topk_...:911-918` (gate), `:471-539` (JV), `:485-489` (anytime-truncation),
  `dp_scheduler.cpp:150` (launch_threads), `improve.md §D`, GRAND arXiv:2512.03194 §V-C.
- **Impact 5.0 / Conf 3.7 / Effort high.** Cross-zone matching loss + budget + GRAND-scale
  risks. Цель = orz-локализация + малые matching-карты (НЕ iron, НЕ warehouse-matcher).
- **Тест:** `LORR_TOPK_HUNGARIAN_ZONE_DECOMP` + `ZONE_SPREAD_WEIGHT` (default 0), §3.4.

### #8 — Fleet-throttle / disabling agents
- **Механизм:** см. §3.5.
- **Код:** `scheduler_dispatch.cpp:393-418` (DefaultScheduler emits -1), `default_planner/
  planner.cpp` (no-goal park ветка), `topk_...:931-948` (tail fallback assigns all). Pikachu
  arXiv:2404.16162 §4.2; No-Man's-Sky writeup (n=2500 active на Game).
- **Impact 4.2 / Conf 4.0 / Effort medium.** ЕДИНСТВЕННЫЙ winner-validated механизм, который
  scheduler может применить под fixed planner. **Parking-transfer не проверен** (−1 агент в
  коридоре может навредить).
- **Тест:** `LORR_SCHEDULER_ACTIVE_FRACTION` (default 1.0), свип, §3.5. Сначала verify parking.

### #9 — Task-side faithful RMCA regret
- **Механизм:** см. §4.4. Наш флаг = per-robot; faithful = per-task.
- **Код:** `topk_...:690-701` (наш per-robot regret key), RMCA arXiv:2110.14891
  (per-task = best−2nd robot).
- **Impact 3.3 / Conf 5.3 / Effort low.** Более defensible competitor-гипотеза. Нужен инвертированный
  dp-проход (не O(1)). Warehouse-equidistant caveat → orz тест.
- **Тест:** `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=2` (task-side) рядом с `=1`, default 0;
  A/B `{0,1,2}` на orz + fulfill.

### #10 — Regret-order флаг (уже есть, A/B)
- **Механизм:** `greedy_regret_order` (`:690-701`): key = `kRegretKeyMax−(dp[r][i+1]−dp[r][i])`,
  high-regret роботы первыми, single-option (last index) → key 0. O(1) (dp pre-sorted).
  Работает в live big-map greedy-ветке.
- **Код:** `topk_...:690-701`, config.hpp `.greedy_regret_order=0`,
  `loop_ideas/scheduler_regret/iter1_results.md`.
- **Impact 3.5 / Conf 5.3 / Effort low.** **ВАЖНО:** уже мерян, neutral (+0.12–0.17%, solve_ms
  −5-7% → флаг активен), но **только под EPIBTX(3)+BACKGROUND+reassign** — neutrality
  объяснена per-window reassign-коррекцией, которой S-track sync/reassign-off **лишён**. НО
  второй (planner-независимый) caveat: warehouse 35k distinct endpoints → low per-robot regret
  → fulfill-upside мал даже на S-track. **orz — единственный genuinely untested кейс.** Все 6
  входных regret-идей схлопнуты сюда — гнать ОДИН A/B.
- **Тест:** `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER={0,1}` на **orz** (+fulfill), `--planners
  DEFAULT`, reassign-off. Free, малый потолок.

### #11 — GRAND flow-rebalance layer
- **Механизм:** см. §4.1.
- **Код:** `topk_...:471-539` (local Hungarian stage). GRAND arXiv:2512.03194 (3-stage);
  Flow-sorting arXiv:2303.04070 (min-cost flow +10-20%); ridesharing rebalancing arXiv:1902.10676
  (TU integral).
- **Impact 4.5 / Conf 2.8 / Effort high.** Highest ceiling, lowest confidence. Делать
  ПОСЛЕДНИМ. iron — не цель.
- **Тест:** прототип за флагом (default off), сначала runtime при N=10000, свип
  granularity/flow-bias на orz + fulfill, изолировать marginal-вклад vs #4.

### #12 — Static region demand-cap
- **Механизм:** см. §4.2.
- **Код:** `topk_...:664` (solve), `:931-948` (overflow fallback). GGO arXiv:2402.01446; Flow
  arXiv:2508.05890 (edge-capacity).
- **Impact 3.5 / Conf 2.8 / Effort high.** orz-only moonshot, пересекается с #8. Сначала throttle.
- **Тест:** прототип region-map для orz, `LORR_TOPK_HUNGARIAN_REGION_CAP` (default off), свип
  cap-multiplier, verify wall-aware regions.

### #13 — task_metric min-over-4-dirs
- **Механизм:** см. §2.3.
- **Код:** `topk_...:434-441` (dir=0 hardcode), `:114-127` (hm_from_cell), `dp_scheduler.cpp:199-203`
  (база — задевает все наследники).
- **Impact 1.8 / Conf 6.0 / Effort low.** Confound-remover, не headline. Править ТОЛЬКО topk-копию
  если scope=topk. Гнать ДО sw-свипа.
- **Тест:** старое vs новое на fulfill-A/B/C, ожидать flat, no регресс на rand/room.

### #14 — rebuild_dp spatial K-nearest cap
- **Механизм:** `rebuild_dp_row_default` (`dp_scheduler.cpp:107-116`) resize'ит row до
  `free_tasks.size()` и сортирует всё (~15-25k на fulfill); greedy heap потребляет полный row.
  Coarse zone-bucket K-nearest prefilter cut'ит сортировку.
- **Код:** `dp_scheduler.cpp:107-116`, `:122-182`; `03_warehouse_gap.md` Fix #4.
- **Impact 2.0 / Conf 5.7 / Effort medium.** Defensive speed only. **Под reassign-off (S-track
  профиль) бюджет НЕ binding на fulfill-B** (#14 fast enough) — blowup это reassign-ON проблема.
  Prerequisite для zone-Hungarian. NB: coarse grid **не** строго сохраняет global top-K
  (boundary-задачи) — приближение, не байт-в-байт.
- **Тест:** `dp_cap {inf,500,1000}` на fulfill-B `--parallel 4 --threads 16`, watch
  rebuild_dp_ms + finished.

### #15 — Reassign-margin gate (hard min-improvement)
- **Механизм:** `reassign_cap` держит самых ДАЛЬНИХ reassignable (max-churn). Hard min-
  improvement gate (free задачу только если другой робот бьёт owner на ≥Δ) vs soft
  `stability_bonus` (`:105-108`).
- **Код:** `scheduler_dispatch.cpp:205-292`, `topk_...:104-108` (stability_bonus).
- **Impact 2.5 / Conf 3.8 / Effort medium.** **Combined-track only** — для S-track reassign-OFF
  доминирует (#35<#14 verified). Sync reassign-on = HARD FAIL (PART D: −63% rand-A, −80%
  fulfill-A) → margin сидит на BACKGROUND+reassign. Ausdroid «+18-30% reassign на DEFAULT
  planner» **противоречит** нашему measured #35<#14 — не ждать переноса.
- **Тест:** Δ-threshold (Δ=0 = current) на BG+reassign, свип, vs reassign-off baseline.

### #16 — refine() bounded-LNS A/B
- **Механизм:** `refine()` (`:736-892`) — REPLACEMENT+SWAP, строго SUM-improving, anytime,
  gated `refine_iters/refine_k=0` (no-op). Малые карты (N<threshold → Hungarian активен).
- **Код:** `topk_...:736-892`, `:955-957`, config.hpp `.refine_iters/refine_k`.
- **Impact 1.8 / Conf 4.3 / Effort low.** Очень малый потолок: на малых N JV **завершается без
  truncation** → matching уже near-optimal, refine'ить нечего; абсолютные счёты крошечные
  (maze-B 161, room-A 315); maze-B/room gap скорее congestion, не matching-suboptimality. LNS-
  scheduler уже провалился на S-track (#15/#16). Free A/B, low priority.
- **Тест:** `LORR_TOPK_HUNGARIAN_REFINE_ITERS={0,1,2,4}` × `REFINE_K {0,32}` на
  room-A/B + maze-A/B + rand-A, `--planners DEFAULT`.

### #17 — solve-every-k cadence throttle
- **Механизм:** re-solve раз в k тиков, держать назначение для уже-assigned free-роботов,
  назначать только newly-free. Flow paper лишь **предполагает** less-frequent scheduling
  («k=10 orz/k=30 iron» в статье **нет** — unsupported).
- **Код:** `scheduler_dispatch.cpp` (AsyncScheduler), `03_warehouse_gap.md` H1 (churn).
- **Impact 2.3 / Conf 3.3 / Effort low.** **Сильно перекрывается reassign-off**: с reassign-off
  scheduler не mass-free'ит флот → re-solve churn почти ушёл. BACKGROUND + delta-apply уже дают
  частичный anti-churn. Полезно только если reassign остаётся ON. Test/skip.
- **Тест:** `LORR_SCHEDULER_SOLVE_EVERY_K {1,5,10,30}` на fulfill/orz **после** reassign-off
  baseline; ожидать flat.

---

## 6. Dead-ends / избегать (чтобы будущие циклы не повторяли)

| Что | Почему мёртво | Verified |
|---|---|---|
| **Включить scheduler-DHM lambda на S-track** (`congestion-cost-on-game-maps`, `dhm-strack-congestion`) | Heatmap заполняют только наш-код (EPIBTX-планер `epibtx_solve.cpp` + наш executor); на S-track и planner, и executor stock (`src/Executor.cpp` 21 стр/0 ссылок, `default_planner` heatmap не трогает) → heatmap пуст → `penalty=0` при любом lambda. Свип lambda = guaranteed false-negative («congestion не помогает»). | ✅ код |
| **Wait-field из executor-measured waits** (`exec-wait-congestion-field`) | Wait-collector в том же заменённом executor; stock executor НЕ экспонирует per-edge waits scheduler'у. Наблюдаемо только positions (`curr_states`) → fallback на self-heat (#5). | ✅ код |
| **Straight-line zone congestion** (удалённый `CongestionGreedyScheduler`, git 6a3c778) | `path_zones_between` = линейная интерполяция `r1+(dr*s)/steps` (`6a3c778~1:88-115`) **без проверки стен** → пересекает стены/полки на orz/warehouse. Удалён 2026-06-19. **Фикс для возрождения:** HM-gradient walk (#6) или endpoint-cell load (#4), НЕ straight-line. | ✅ git |
| **Глобальный source_weight свип** | sw «меняет режим, не интерполирует» — нет глобального оптимума (fulfill хочет 1, bos/rand-A хочет 5). `improve.md`. **Жив только** per-regime/N split (#2). | docs |
| **Sync reassign-on (default planner)** | HARD FAIL: −63% rand-A, −80% fulfill-A без cap (`04_strack_history.md PART D`). Reassign viable только под BACKGROUND + cap. | docs |
| **BG+reassign как S-track дефолт** (#35) | Регрессирует все 3 fulfill vs #14 под stock planner (goal-flapping, который fixed-goal PIBT не переваривает). EPIBTX-синергия, не scheduler-alone. | docs |
| **Поднять Hungarian threshold** | Триггерит anytime row-truncation (`:485-489`) + JV O(n³) blowup → partly-greedy мусор. **Жив только** zone-decomposition (#7), где `N_zone<<threshold`. | ✅ код |
| **LNS-as-scheduler на S-track** (#15/#16 history) | Уже провалился. refine() (#16) — слабее, малый потолок. | docs |
| **«structural cong 0.93 dead-end»** (PART F warning) | Замерен под EPIBTX combined-track, **НЕ** на stock S-track fixed-goal planner. На S-track congestion-aware assignment **genuinely untested** — этот вердикт **non-dispositive**, не отвергать #4/#6 на его основании. | docs+код |

**Фактические ошибки в исходных идеях (исправлены):** (a) **iron — НЕ gap-цель** (мы
выигрываем vs сток 17171>15490 И vs конкурент 17171>14692) — несколько идей ошибочно его
указывают; (b) **rand-A (N=1500) < threshold=2000** → Hungarian-режим, N-gated greedy-sw его
не задевает (sw=5 остаётся); (c) GRAND headline-цифры (+27%/+34%/500-агентный лимит) **не
web-verified** ни одним ревьюером и про **глобальный** matching, а не про дешёвый regret-proxy
— не конфлейтить потолки; (d) Water-Filling 1−1/e — про competitive-ratio **online-matching**,
не про lifelong-MAPF throughput под fixed router — motivational only.

---

## 7. Литературное приложение

| Источник | Релевантность (одна строка) |
|---|---|
| **GRAND** — arXiv:2512.03194 | Архитектура победителя-класса: GNN desired free-agent distribution → region min-cost-flow rebalance → local Hungarian per region; +10% над победителем LoRR-2024. Прообраз #5/#7/#11. ⚠️ валидирован ~500 агентов, наши 4000–10000 — extrapolation. |
| **Pikachu / WPPL «Scaling Lifelong MAPF»** — arXiv:2404.16162 (Jiang/Zhang/Veerapaneni/Li, SoCS 2024) | «Disabling agents»: Game-4000 пик throughput при ~2500 активных; disabling +15-51%. Прообраз #8. ⚠️ planner-side, scheduler-эмуляция через −1 не доказана. |
| **No-Man's-Sky** (LoRR-2024 winner writeup) | Scheduler = plain distance (sw=1), agent-first; «disabling agents» n=2500 на Game-карте. Подтверждает #2 (sw=1) + #8. |
| **Ausdroid-unimelb** (LoRR expo25 writeup) | Reassignment с «reduced makespan» guard, +29.5% Game / +19.4% random на DEFAULT PIBT planner. Прообраз #15. ⚠️ цифры не web-verified, противоречат нашему measured #35<#14 (их planner ≠ stock). |
| **RMCA** — Chen/Alonso-Mora/Bai/Harabor/Stuckey, RA-L 6(3) 2021 (arXiv:2110.14891), repo nobodyczcz/MCA-RMCA | regret = per-TASK (best robot − 2nd-best); anytime LNS improvement. Прообраз #9 (faithful) + #16. Наш флаг — per-ROBOT (другой). |
| **Flow-Based Task Assignment** — arXiv:2508.05890 | Congestion edge-costs (Traffic FCost / Avg-Wait PCost=1+W_e/N_e, decay 0.9) > unit-cost. Прообраз #4/#5/#6. ⚠️ congestion-варианты тестированы на меньшем масштабе; orz/iron massive-scale = Manhattan+plain-PIBT только; «k=10/k=30» в статье **нет**. |
| **Sequential single-item auctions** — Koenig/Tovey/Zheng, AAAI 2006 | SSI/regret clearing бьёт nearest-first на contested-задачах. Теор-основа regret (#9/#10). |
| **Flow-Based Integrated Assignment (mobile robot sorting)** — arXiv:2303.04070 | Min-cost flow +10-20% throughput vs zoning. Основа flow-слоя #11. |
| **Real-time City-scale Ridesharing / rebalancing LP** — arXiv:1902.10676 | TU-матрица → integral min-cost-flow rebalancing. Обоснование integrality #11. |
| **Fully Online Matching II (Balance/Water-Filling)** — arXiv:2005.06311, Vazirani Ch.4 | Online bipartite matching 1−1/e via least-loaded. Motivation #6 (waterfill). ⚠️ про competitive-ratio, не throughput. |
| **Deterministic Pod Repositioning (RMFS)** — arXiv:1810.05514 | Deadhead/empty-travel доминирует fleet-cost. Motivation demand-density bias (#4 обратный знак). |
| **Bipartite splitting theorem / Combinatorial-Opt-meets-RL** — ResearchGate 356114376 | global matching = union of local при пространственной сепарации. Теор-основа #7. ⚠️ приближение на связных картах (orz). |
| **GGO (congested-corridor MAPF)** — arXiv:2402.01446 | Узкие коридоры/deadends остаются congested даже с edge-penalty → лимитировать demand, не только price'ить. Прообраз #12. |
| **Warehouse port-occupancy / station-selection** — arXiv:2502.07332, Springer 10.1007/978-981-19-1256-6_1 | Congestion концентрируется на pickup/delivery портах; balanced-heuristic выбор станции. Обоснование endpoint-load (#4). |

---

## 8. Связанные документы

- Трёхсторонний разбор gap: [`strack_gap_analysis.md`](strack_gap_analysis.md)
- Code-verified механика orz: [`../../../loop_ideas/scheduler_strack/02_orz_gap.md`](../../../loop_ideas/scheduler_strack/02_orz_gap.md)
- Warehouse gap: [`../../../loop_ideas/scheduler_strack/03_warehouse_gap.md`](../../../loop_ideas/scheduler_strack/03_warehouse_gap.md)
- S-track история / журнал: [`../../../loop_ideas/scheduler_strack/04_strack_history.md`](../../../loop_ideas/scheduler_strack/04_strack_history.md)
- Inventory шедулеров: [`../../../loop_ideas/scheduler_strack/01_scheduler_inventory.md`](../../../loop_ideas/scheduler_strack/01_scheduler_inventory.md)
- План закрытия gap: [`../todo/02_s_track.md`](../todo/02_s_track.md)
- Семейство шедулеров: [`schedulers.md`](schedulers.md); тюнинг: [`improve.md`](improve.md)
- Большие карты / congestion: [`large_map_congestion_dispersion.md`](large_map_congestion_dispersion.md)
- regret iter-результаты: [`../../../loop_ideas/scheduler_regret/iter1_results.md`](../../../loop_ideas/scheduler_regret/iter1_results.md)

> **Рекомендованный порядок исполнения** (impact×conf / effort): (1) reassign-off 2×2 +
> greedy-regime sw (#1+#2, bundle #13) — дёшево, возвращает self-inflicted fulfill-A/C; (2)
> ОДИН regret A/B на orz (#10) — free; (3) самый дешёвый heatmap-free congestion-зонд (#4) —
> **калибровка**, двигает ли orz хоть что-то под fixed planner; (4) ЕСЛИ (3) даёт сигнал →
> within-solve HM-gradient (#6) и/или self-heat DHM (#5); (5) throttle (#8); (6) research-
> spikes (zone-Hungarian #7, GRAND-flow #11, region-cap #12) — последними. **orz −0.480
> достижим ТОЛЬКО через congestion/spreading или throttling**; дешёвые matching-рычаги
> (sw/regret/refine) возвращают self-inflicted потери, но gap к конкуренту не закрывают.
