# Шедулеры — результаты замеров

Детальная итерационная история — `loop_ideas/scheduler_2026-06-18/` (в корне репо). Здесь —
канонические результаты scheduler-экспериментов: числа + как воспроизвести.

---

## Continuous scheduler-worker (executor per-boundary snapshot) — fulfill-C-D2H [POSITIVE, 1-run] (2026-07-14)

**Что:** `LORR_SCHEDULER_CONTINUOUS` (default-off). В BACKGROUND executor КАЖДЫЙ boundary
(раз в action_cost=10 тиков) публикует фоновому scheduler-воркеру свежий снапшот (свежие
позиции exec_env + task-кэш, домешанный на boundary), а `schedule_impl` (раз в plan-cycle,
30 тиков) снапшот НЕ публикует — только забирает latest. Воркер крутится непрерывно
(коалесинг: занят → снапшот дропается, освободился → берёт свежайший) → «fps = 1/solve» на
свежих данных вместо 1 раунда на 30-тик окно. Код: config.{hpp,cpp}, scheduler_dispatch.cpp
(`async_scheduler_submit_fresh` + гейт submit), executor_dispatch.cpp (publish на boundary),
shared_env_bridge_internal.hpp. Мотив — [задача](../todo) idle/лаг: агент, освободившийся
мид-окно, ждал следующего boundary; свежий снапшот даёт воркеру видеть позиции раньше.

**Команда:** `run_remote.sh --scenario fulfill-C-D2H --planners EPIBTX --epibt-depth 3
--delay disable --steps 10000 --parallel 2 --threads 16 --env-sweep LORR_SCHEDULER_CONTINUOUS=0,1`
(флагман scheduler TOPK_HUNGARIAN_GREEDY, planner_mode=SYNC_STEP per-map override).

| CONTINUOUS | finished | Δ | idle_agent_share | reassign_rate | assign/agent | service_p50 |
|---|--:|--:|--:|--:|--:|--:|
| **0 (baseline)** | 41516 | — | **4.6%** | 0.37 | 11.4 | 1560 |
| **1** | **42307** | **+1.9%** | **1.5%** | 0.685 | 16.6 | 1470 |

**Вердикт: позитивный сигнал, mechanism подтверждён.** Ключевое — `idle_agent_share` рухнул
**4.6%→1.5%** (агенты ждут без задачи в 3× меньше — ровно гипотеза «свежий воркер быстрее
назначает освободившихся»), `assignments/agent` 11.4→16.6, finished +1.9%. Компиляция чистая,
default-off байт-в-байт.

**Оговорки:** (1) +1.9% — 1 прогон, на грани fulfill-шума (1-3%) → нужен подтверждающий прогон;
idle-drop и reassign-jump — структурные (не шум). (2) `reassignment_rate` вырос 0.37→0.685
(воркер на свежих позициях чаще переназначает не-открытые задачи) — здесь net-плюс, но на других
картах churn может вредить → проверить dense/orz. (3) v1 = только свежие ПОЗИЦИИ (без инференса
завершений — реальных освобождений executor не видит, см. [baselines](baselines.md)); v2 мог бы
инферить «агент дошёл до последнего waypoint → свободен» для большего эффекта. Открыто:
подтверждающий прогон + dense/iron регрессия + inferred-releases (v2).

**continuous v3 (per-tick publish + свежие real-позиции + skip-same-tick, DEFAULT-ON, 2026-07-14).**
По запросу юзера: (1) executor публикует снапшот КАЖДЫЙ тик (не раз в boundary), гейт `worker_idle`;
(2) снапшот несёт СВЕЖИЕ real-позиции (`system_states`→`curr_states`, т.к. scheduler читает
`curr_states`, а не `system_states`); (3) воркер пропускает пересчёт, если `system_timestep`
снапшота не изменился. A/B fulfill-C-D2H: cont0 41139 → cont1 41618 (**+1.2%**, idle 4.6→1.5%) —
та же величина, что per-boundary v1, но чище; бонус `sched solve_ms` 208→144 (skip-same-tick убрал
избыточные пересчёты). **`continuous=true` вкоммичен дефолтом** (config.hpp kDefaults). ⚠ регрессию
dense/iron с ЭТОЙ реализацией (свежие real-позиции могли сдвинуть churn на maze/tunnel) надо
переснять — гейт ниже был на per-boundary v1.

**Регрессионный гейт continuous (fulfill+dense+iron, 2026-07-14):** fulfill-C-D2H +1.1% (avg,
пограничный, idle 4.7→1.5%); iron +1.6% (idle 1.8→1.1%); dense +0.7% суммарно, НО волатильно —
rand (eval) flat ±0.7%, simple/room +3…+20%, **maze/tunnel −50…−90% местами** (churn reassign ×2
дестабилизирует). **Вывод: continuous — per-map рычаг (fulfill/iron/room/simple ok), НЕ глобальный;
на maze/tunnel churn ломает.** maze волатилен ±40-110% и без continuous → inherent gridlock-чувствит.

**bounded scheduler-wait (`LORR_SCHEDULER_WAIT_MS`, executor ждёт scheduler до N мс, 2026-07-14) —
НЕГАТИВ/no-op.** A/B 0 vs 90 на dense standalone: **итого −0.4%**, **idle НЕ изменился** (simple
0.196→0.196, room ~same). Причина по данным: на мелких картах scheduler УЖЕ быстрый (мало агентов)
→ `async_scheduler_wait_ready` возвращается сразу (воркер не занят) → ожидание = no-op. Гипотеза
«executor не ждёт медленный scheduler» ОПРОВЕРГНУТА: scheduler успевает, простой на мелких —
структурный (фикс. 30-тик окно min_comm_time), не от scheduler. rand flat, maze волатилен (inherent).
Флаг оставлен default-off (0). Отличается от step_stretch (полное окно, −2.4%) — но эффект тот же ноль.

**v2 inferred-releases (`LORR_SCHEDULER_CONTINUOUS_RELEASES`, 2026-07-14) — НЕ добавил.** A/B
continuous=1, releases 0 vs 1: 41815 vs 42397. +1.4%, но в пределах run-шума (v1 сам 42307→41815
между прогонами), а `idle_agent_share` (1.5%) и `reassignment_rate` (0.685) **идентичны** → критерий
«свежая позиция == последний waypoint задачи» структурно почти не срабатывает (curr_states =
predicted; агент у финального waypoint уже покрыт свежими позициями v1). **Вывод: держим v1
(continuous, свежие позиции); releases-флаг оставляем default-off как no-op.** Сводка finished:
baseline 41516; continuous 42307/41815 (≈+1.3% avg); +releases 42397 (в шуме от continuous).
Реальный устойчивый сигнал — `idle 4.6%→1.5%` от continuous, не от releases.

---

## Congestion-aware LNS (λ·Σ block_load²) — fulfill-C-D2H [NEGATIVE] (2026-07-14)

**Что:** новый член objective `LnsScheduler` = `Σ_r dist(агент→выполнение задачи) + λ·Σ_b block_load[b]²`,
где `block_load` копится block-A* (сетка `congestion_block`=4) вдоль маршрута каждого назначения.
Инкрементально (net-формула Δ(Σload²)=Σ_b(2·load·net+net²)), env `LORR_LNS_CONGESTION_WEIGHT`
(default 0=off, байт-в-байт). Идея (запрос юзера): штрафовать назначения, чей путь грузит уже
загруженные зоны → LNS разводит потоки. Код: `src/scheduler/lns/lns_scheduler.{cpp,hpp}`,
`src/utils/config.{hpp,cpp}`; ревью чистое (инвариант `cur_score` держится по всем путям
add/remove/2-opt/destroy_repair, byte-identical при λ=0). При λ>0 форсит sequential (общий
`block_load` не совместим с island-параллелизмом) — доб. флаг `LORR_LNS_FORCE_SEQUENTIAL`.

**Команда** (force_sequential=1 на ВСЕХ ячейках — чистый A/B: congestion форсит sequential, baseline тоже):
```
./scripts/run_remote.sh --scenario fulfill-C-D2H --planners EPIBTX --epibt-depth 3 --schedulers LNS \
  --delay disable --steps 10000 --parallel 2 --threads 16 --build-jobs 32 \
  --env-sweep LORR_LNS_CONGESTION_WEIGHT=0.0,0.1,0.5,1.0 --env-sweep LORR_LNS_FORCE_SEQUENTIAL=1
```

| λ | finished | Δ vs baseline | avg sched ms | sched calls | lns_iters_avg |
|---|--:|--:|--:|--:|--:|
| **0.0 (baseline)** | **39471** | — | 8.5 | 342 | **13** |
| 0.1 | 29752 | **−24.6%** | 10.4 | 103 | **1** |
| 0.5 | 30923 | **−21.7%** | 17.7 | 107 | **1** |
| 1.0 | 32013 | **−18.9%** | 16.4 | 107 | **1** |

**Вердикт: НЕГАТИВ (−19..−25%).** Оставлен default-off.

**Выводы (по данным):**
1. **Стоимость block-A* убивает LNS.** `lns_iters_avg` рухнул 13→1: congestion-оценка каждого
   кандидата (block-A* маршрут + net-дельта) в 2-opt hot-loop настолько дорога, что LNS успевает
   1 итерацию вместо 13. `scheduler.dispatch.calls` 342→103 (BG-worker втрое реже обновляет
   назначения) → назначения устаревают → throughput падает. Даже при λ=0.1 (слабый штраф) block-A*
   строится всегда → чистый оверхед без выигрыша → худшая ячейка.
2. **Даже так congestion не разгружает физику.** `motion_ratio` 0.609→0.607-0.615,
   `congestion_share_of_wait`=1.0 везде — перераспределение назначений по `Σload²` НЕ транслируется
   в меньше пробок. Трафик fulfill — от узких проходов (ширина 1) + action_cost=10, не от
   концентрации назначений.
3. **Что вычёркиваем:** congestion-оценка per-кандидат в LNS 2-opt на 10000 агентов вычислительно
   нежизнеспособна. Спасти идею можно только радикально удешевив (прекомпьют block-path вне
   hot-loop / congestion только на top-few кандидатов / только в destroy_repair), НО вывод №2
   (motion_ratio flat) ставит под сомнение сам механизм на fulfill.

### Follow-up: parallel-islands congestion (2026-07-14, тот же стенд) — тоже [NEGATIVE]

По запросу юзера congestion перенесён в island-параллелизм (`lns_loop_parallel`): каждый island
держит свою `CongestionState` (block_load/route_cache/astar-scratch), синк через shared-best;
`force_sequential` снят. Прогон без него (`--parallel 2 --threads 16`, свежий A/B parallel-vs-parallel):

| λ | finished | Δ vs base | avg sched ms | LNS iters | LNS accept | motion_ratio |
|---|--:|--:|--:|--:|--:|--:|
| **0.0 (baseline)** | **29798** | — | 9.5 | **193** | 803 | 0.486 |
| 0.1 | 22013 | **−26.1%** | 17.4 | **16** | 110 | 0.469 |
| 0.5 | 17756 | **−40.4%** | 36.7 | **16** | 110 | 0.357 |
| 1.0 | 18678 | **−37.3%** | 39.2 | **16** | 110 | 0.371 |

**Вердикт: параллелизм НЕ спасает — congestion негатив и здесь (−26..−40%).** Реализация корректна
(compile OK, ревью чистое: инвариант local_score/sync block_load держится, byte-identical при λ=0).
Выводы по данным:
1. **block-A* доминирует даже ×16.** LNS iters (сумма по islands) рушится 193→16: per-candidate
   block-A* так дорог, что 16 islands дублируют его работу, не амортизируя (route_cache per-island).
   Параллелизм дал больше iters на baseline (193 vs 13 sequential), но congestion всё равно душит.
2. **Congestion УХУДШАЕТ физику.** motion_ratio 0.486→0.357 (λ=0.5): штраф Σload² искажает
   назначения (дальше по dist) без разгрузки заторов — на fulfill трафик от узких проходов +
   action_cost=10, не от концентрации назначений. Congestion активно вреден, не нейтрален.
3. **Побочно: parallel-islands LNS < sequential LNS на этом стенде** (baseline 29798 parallel vs
   39471 sequential, −24%; motion_ratio 0.486 vs 0.609). Отдельная находка — острова тут проигрывают
   (staleness/merge vs фокусный sequential+destroy_repair); не относится к congestion.

**Congestion в LNS-scheduler закрыт как negative на fulfill** (робастно −25..−40% в ОБОИХ threading-
режимах). Механизм block-load²-штрафа назначений не бьёт в источник заторов fulfill. Флаг
`LORR_LNS_CONGESTION_WEIGHT` остаётся default-off. Не проверено: дешёвый стенд (rand/dense), где
scheduler не bottleneck — но motion_ratio↓ уже намекает, что механизм и там вряд ли разгрузит.

Родня: задачи 51/52 (fulfill-C). Параллель — `sched_cong_weight`/`greedy_zone_weight`
(endpoint/route congestion в TOPK, тоже default-off, на D2H не мерены).

---

## DpScheduler base-class рефактор + build-once (2026-06-23, byte-identical)

**Что:** все 7 шедулеров (greedy/ssp/hungarian/topk/multi/lns/lns2) сведены под единый
промежуточный базовый класс `straple::DpScheduler` (над `bridge::detail::Scheduler`),
владеющий общим `dp[r]` + каркасом (template `get_impl`, `update`-ядро с хуками,
work-stealing `rebuild_dp`, greedy-heap, `finalize_schedule`). Устранено дублирование
`dp[r]`-члена + `rebuild_dp` + heap-экстракции + `update`-ядра ×7. «Создаётся один раз»:
build-once инстансы в диспатче (`worker_loop` + `held_scheduler`, зеркало planner
`make_planner`/`worker_planner`), `set_persistent()` в базе. Коммиты f964a50, 4655bbd.

**Валидация** (флагман TOPK, maze-A/B+room-A/B+rand-A/B/C/D-only Σ8, тот же вызов `--scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planners
EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE --parallel 16 --threads 1`):

| вариант | maze-A/B+room-A/B+rand-A/B/C/D Σ8 | vs main |
|---|--:|--:|
| main 5c50051 (до рефактора) | 44669 | — |
| дедуп (steps 0-7, f964a50) | 44543 | −0.3% |
| + build-once (step 8, 4655bbd) | 44863 | +0.4% |

Все ячейки в пределах шума (rand +0.7-1.6%, room ±2.4% мелкие, maze ~0); rand-D 3
sched-err — pre-existing (main тоже 3). **Рефактор байт-идентичен** (нет systematic
регресса). Все 7 шедулеров компилируются + работают (all-scheduler simple smoke, 0 errors).

NB: прежний maze-A/B+room-A/B+rand-A/B/C/D baseline 52307 был GG ENABLE; здесь GG DISABLE (флагман /test) →
post-pull GG-DISABLE main = 44669. Кажущийся +42.6% (29-ячеечный gate vs 8-ячеечный
baseline) — артефакт load-shape (частота BACKGROUND-worker под разной CPU-нагрузкой →
reassign churn), НЕ рефактора; устранён сравнением в одинаковом вызове.

---

## Тюнинг на maze-A/B+room-A/B+rand-A/B/C/D + reassign A/B (2026-06-18)

**Конфиг всех замеров ниже:** dense = maze-A/B+room-A/B+rand-A/B/C/D (Σ8 = сумма finished),
planner EPIBTX·STEP, executor PRIORITY_TPG, guidance GG ENABLE, scheduler BACKGROUND, 10000 тиков,
реальный pDelay, `--parallel 16 --threads 1`. Шум: rand-C ~0.5% within / ~2.5% between-run.

### Concurrency-баг LNS/LNS2 (ИСПРАВЛЕН, коммит 66e3864c)
LNS rand-B = 0 finished/1008s (hang), LNS2 rand-D = exit 139 (segfault). Корень: class-static
warm-start (`persistent_assignment`/`persistent_position`) мутируется BACKGROUND-worker'ом и
синхронным seed'ом без синхронизации → corrupted unordered_map. Фикс: `persistent_mutex_`.
Проверка: rand-B 0→5128, rand-D crash→10109, все exit=0.

### Baseline all-schedulers maze-A/B+room-A/B+rand-A/B/C/D Σ8 (1 прогон)
MULTI_GREEDY 52261 · TOPK_HUNGARIAN 52172 · HUNGARIAN 51636 · GREEDY 51627 · CONGESTION 51563 ·
SSP 48748 · LNS(старый дефолт) 47825 · LNS2 44808. (верхушка в пределах between-run шума ~2.5%)

### step_stretch (executor ждёт scheduler-worker) — ВРЕДЕН, default-off
`LORR_SCHEDULER_STEP_STRETCH=1`. maze-A/B+room-A/B+rand-A/B/C/D Σ8 −2.37% (LNS2 −16.5%). Executor блокируется на budget-bound
worker'е → потерянные sim-тики. Архитектурно неверно (BACKGROUND нужен чтобы убрать scheduler с
критпути). Остаётся default-off.

### LNS full_budget → +8.34% на maze-A/B+room-A/B+rand-A/B/C/D (новые дефолты, коммит 66e3864c)
| LNS config | finished Σ8 | Δ |
|---|--:|--:|
| objective=P95, sw=1, full_budget=0 (СТАРЫЙ дефолт) | 47578 | baseline |
| full_budget=1 без abort-on-fresh | 42057 | −11.6% |
| **SUM, sw=5, full_budget=1 + abort-on-fresh (НОВЫЙ дефолт)** | **51548** | **+8.34%** |

- Корень деградации full_budget: worker грызёт весь бюджет на 1 снапшоте → calls 6-100×↓ → idle↑
  (4%→23-94%). Фикс **abort-on-fresh** (`Request.refresh_signal`): worker уступает свежему снапшоту.
- Главный рычаг — **objective SUM** (vs P95 +6%; свип SUM/SUM_SQ/P95 fb1 = 50935/50444/48214).
  **source_weight=5** (+1.9%, пик; sw 1→5 монотонно, sw=20 рушит rand-A). swap_fraction в шуме.
- Воспроизвести: `--schedulers LNS` (новые дефолты уже зашиты). A/B: `--env-sweep LORR_LNS_OBJECTIVE=0,2`
  (0=SUM,2=P95), `LORR_LNS_FULL_BUDGET=0,1`, `LORR_LNS_SOURCE_WEIGHT=1,5`.

### Сравнение task reassignment on/off (env `LORR_SCHEDULER_REASSIGN=0,1`)
Единый код в `prepare_robots_and_task_pool` → действует на все 8 straple-шедулеров (DEFAULT no-op).
Механика: задача переотдаётся другому агенту, пока владелец не прошёл первый waypoint
(`idx_next_loc==0`) и далёк (Manhattan>2); гард about-to-open + reassign_cap=3000.

**maze-A/B+room-A/B+rand-A/B/C/D Σ8:**
| scheduler | OFF | ON | Δ |
|---|--:|--:|--:|
| CONGESTION_GREEDY | 39451 | 51425 | +30.4% |
| GREEDY | 43058 | 51749 | +20.2% |
| SSP_GREEDY | 40440 | 48541 | +20.0% |
| HUNGARIAN_GREEDY | 44911 | 51538 | +14.8% |
| LNS | 45755 | 50845 | +11.1% |
| TOPK_HUNGARIAN_GREEDY | 46992 | 51895 | +10.4% |
| MULTI_GREEDY | 47185 | 51773 | +9.7% |
| LNS2 | 42558 | 43955 | +3.3% |

**fulfill-A (10k агентов, WAREHOUSE, p2×t16, 10k тиков) — finished (1 карта):**
| scheduler | OFF | ON | Δ |
|---|--:|--:|--:|
| TOPK_HUNGARIAN_GREEDY | 12659 | 19824 | +56.6% |
| LNS | 12632 | 19063 | +50.9% |
| SSP_GREEDY | 13186 | 18984 | +44.0% |
| GREEDY | 13890 | 19576 | +40.9% |
| HUNGARIAN_GREEDY | 14164 | 19484 | +37.6% |
| CONGESTION_GREEDY | 12932 | 17490 | +35.3% |
| MULTI_GREEDY | 15804 | 19519 | +23.5% |
| LNS2 | 12336 | 14395 | +16.7% |

**Выводы:** reassign помогает ВСЕМ, нигде не вредит → дефолт on обоснован. Доминирующий рычаг: с ON
шедулеры сходятся (maze-A/B+room-A/B+rand-A/B/C/D ~51000-51900, fulfill-A ~19000-19800), с OFF разброс большой → качество
шедулера решает только без reassign. На крупной fulfill-A эффект ещё сильнее (+17%…+57%): длинные
пробеги → переотдача ближнему агенту экономит много. Все fulfill-A ячейки без крашей — reassign_cap=3000
предотвратил budget-коллапс. Лучший с ON: TOPK_HUNGARIAN (флагман).
Воспроизвести: `--schedulers <...> --env-sweep LORR_SCHEDULER_REASSIGN=0,1` (maze-A/B+room-A/B+rand-A/B/C/D: p16×t1; fulfill-A: p2×t16).

### regret-ordered greedy heap matching — WITHIN-NOISE NEUTRAL (scheduling-14, 2026-06-27)
`solve_greedy_heap` (путь на fulfill при free_robots≥threshold=2000) был чистым nearest-first без regret-терма.
Новый `greedy_regret_order` (default-off, env `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`): high-regret роботы
(gap дистанции до следующей опции) назначаются первыми (RMCA-style, фикс жадной миопии). EPIBTX(3) STEP,
BACKGROUND+reassign, GG ENABLE, 10k, p4×t16; regret={0,1} same-run.

| map | regret=0 | regret=1 | Δ |
|---|--:|--:|--:|
| fulfill-A | 20556 | 20590 | +0.17% |
| fulfill-B | 30542 | 30579 | +0.12% |

**Вердикт: АКТИВЕН но throughput-НЕЙТРАЛЕН.** Флаг реально исполняется (диагностика: `scheduler.active.solve_ms_avg`
консистентно ниже при regret=1 — A 187.5→174.7, B 48.4→45.8 ms, high-regret-first → меньше re-push'ей; инертный
флаг так бы не делал). Но +0.12-0.17% на порядок ниже fulfill 1-run шума (~1-3%) → не измеримый win, не ship.
**Причина:** жадная миопия назначения НЕ bottleneck fulfill-throughput — BACKGROUND-reassign (+56% выше) уже
корректирует её по ходу; на распределённом endpoint-поле fulfill (35k уник. endpoints) у роботов много
равнодистантных опций → regret мал. Качество назначения — не рычаг fulfill (reassign его уже извлекает).
Default-off (flagship байт-идентичен). Глобальный fallback (~35 leftover роботов/окно) дал бы ещё меньше. PR [negative].

---

## ★ Spatial-spread active set на orz S-track (scheduling-21, 2026-07-11) — ПОЛОЖИТЕЛЬНО +9-10%

**Гипотеза/изменение:** fleet-throttle (`active_nearest_fraction<1.0`) держал активными F·N
БЛИЖАЙШИХ к задачам агентов — они кучкуются в немногих коридорах безальтернативной game-карты
orz → gridlock. Новый флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE` (default-off, byte-identical при 0):
активный набор выбирается РАЗНЕСЁННЫМ — новички бакетятся по зонам (квадрат N клеток по позиции),
активными берутся round-robin по зонам (внутри зоны — дешёвые к задаче первыми). Тот же active-count,
но агенты грузят РАЗНЫЕ параллельные коридоры → выше Σ throughput. Код: `apply_active_nearest_throttle()`
в `topk_hungarian_greedy_scheduler.cpp`. Вшито per-map для orz (test_config_override → spread=48,
гейт track==SCHEDULER).

**Фрейм:** orz, S-track (`LORR_TRACK=SCHEDULER` + `LORR_PLANNER_MODE=DEFAULT`), `--planners CONFIG
--schedulers CONFIG --guidances DISABLE`, 10k тиков, real delay, plan-budget 3000ms, p2×t16,
PULL_JSON=0. Метрика = `finished tasks`. Локальный якорь throttle-only ≈3520 (2026-07-05: 3325@0.4,
3604@0.35). Шум orz single-run ±10%.

**Результаты (finished, ANF=0.35 если не указано):**

| эксперимент | baseline (spread off) | spread on | Δ |
|---|---:|---:|---:|
| R5 spread=64 | 3531 | **3825** | +8.3% |
| R6 spread=64 (2-run) | 3511 | **3714** | +5.8% |
| R8 zone-свип | (baseline ~3520) | 32=3849 / 48=**3884** | +9-10% |
| R10 capacity=1 | 3778 | 3912 | +3.5% (шум) |
| R11 capacity=1 (2-run) | 3826 | 3821 | −0.1% (шум) |

**Вердикт: РАБОТАЕТ, +9-10% робастно (2-run подтверждено).** spread ~3850 vs baseline ~3520.
Первый рычаг сверх throttle-потолка. Оси-плато (в пределах шума): zone∈[32,64] (беру 48),
spread_key (source/dest/both — dest нейтрально), capacity-weight (нейтрально), ANF (spread НЕ
масштабирует выше 0.35 — при высоком ANF коридоры насыщаются везде: 0.5=3299≈throttle-only 3301).
Оставлены default-off: `SPREAD_KEY`, `SPREAD_CAPACITY` (нейтральны на orz, для будущей generalization).

**Что НЕ работает на orz (проверено R1-R4 + код):** throttle_stuck_zone (худший throttle),
greedy_zone (no-op, Hungarian path hungarian_share=0.994), sched_cong (congestion_share не сдвигается),
task_metric/SJF (no-op, orz задачи одно-waypoint → metric=0), dhm_lambda reroute (−61%, todo/37).
**Корень:** orz корридоры БЕЗАЛЬТЕРНАТИВНЫ (нет объезда) → reroute/confinement/demand-penalty бессильны;
рычаги только throttle (СКОЛЬКО агентов) + spatial-spread (КАК распределены). Конкурент 9915 (2.6×
нашего) = flow/temporal-контроль, невыразимый scheduler'ом на S-track (сток-планер роутит).
Сырьё: `loop_ideas/strack_orz/` (results.md + ideas_*.md), `bench_results/2026-07-11_strack_orz_R*/`.

## 2026-07-13 — Шедулер-оси на fulfill-C D-стенде (distance-based задачи) — ❌ ВСЁ В ШУМЕ

Вопрос юзера: «может шедулер оперативнее/лучше раздавать задачи на eval fulfill-C, раз
задачи (distance-based, сегменты 37-93 клетки) быстро оборачиваются». Стенд — faithful-клон
fulfill-C-D2H (distB20 + 40% delay), SYNC_STEP (сабмит-режим C), EPIBTX(3), @10k тиков,
`--parallel 1 --threads 30`, budget 3000ms. База 16033/16208 (разброс 1.1%).

```
./scripts/run_remote.sh --scenario fulfill-C-D2H --planners "EPIBTX(3)" \
    --env-sweep LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT=2,8   (потом 16,32) \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
./scripts/run_remote.sh ... --env-sweep LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE=0 ... (×2 прогона)
```

| ось | finished | вердикт |
|---|---|---|
| BACKGROUND fresh-wait 1300ms (D1H, партия 3 planning-46) | 7933/9049 vs 7927/8754 | НОЛЬ (финиш ~0.9-1.6/агента@10k → ~0.3-0.5% бюджета) |
| sched_cong_weight 2/8/16/32 | 15875/**16406**/16006/16057 | лестница без структуры, пик w8 не подтверждён соседями — ШУМ |
| switch_margin_warehouse 5→0 | 16540/16068 (mean 16304, spread 2.9%) | +1.1% < разброса — ШУМ |
| greedy_zone_* | скип | greedy-ветка не работает на D2H (Hungarian share 0.91) |

**Вердикт:** на distance-based fulfill-C шедулер — не рычаг: (1) свежесть назначений
капнута архитектурой (Entry::compute раз в 30 тиков, exec-сторона задач не видит) и
дёшева (~0.5%); (2) вычислительно не голодает (Hungarian живой: free_agents ~1300 < 2000;
rebuild_dp 84ms < 300ms cap; воркер идлит 2/3 окна); (3) качество назначений не двигает
throughput — BG-reassign уже извлекает основное (согласуется с «regret greedy =
within-noise», 2026-07). Разрыв с конкурентом (22235@25k vs наш SYNC-уровень) живёт в
планировании/исполнении под кластерными пробками, не в раздаче задач. Сырьё:
bench_results/20260713_fulfillC_taskdist_stand/, кампейн-док
loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md.

## 2026-07-13 — Fleet-throttle на fulfill-C D2H-стенде — ❌ РЕГРЕСС (не «меньше движения = меньше пробок»)

Гипотеза: держать активным меньше флота (`active_nearest_fraction`<1.0) → меньше движущихся
агентов → меньше congestion. Тот же D2H-стенд (EPIBTX(3) SYNC_STEP, 10k, p1×t30, real delay).
Env `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` обходит track-гейт (на COMBINED табличный
override не применяется — `shared_env_bridge.cpp:292` `track==SCHEDULER`).

```
./scripts/run_remote.sh --scenario fulfill-C-D2H --planners "EPIBTX(3)" \
    --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.7,0.5 \
    --steps 10000 --plan-budget-ms 3000 --parallel 1 --threads 30 --build-jobs 32
```

| active_nearest_fraction | finished | Δ vs база | cong_share_of_wait | motion_ratio |
|---|---|---|---|---|
| **1.0 (база)** | **16171** | — | 0.348 | 0.266 |
| 0.7 | 14063 | **−13.0%** | 0.395 ↑ | 0.237 ↓ |
| 0.5 | 10532 | **−34.9%** | 0.429 ↑ | 0.215 ↓ |

**Вердикт: throttle мёртв и на fulfill-C.** Не только режет throughput (меньше движителей =
меньше задач при movement-bound режиме), но и **УХУДШАЕТ** кластеризацию (cong_share 0.348→0.429).
Причина: на track==COMBINED (флагман) припаркованные агенты НЕ уводятся к dummy_goals (это делает
только stock-planner под S-track) → стоят стационарными обстакалами в коридорах → и меньше
движения, и больше блокировок. Согласуется с `planner-throttle-dead` (до −27% на больших картах).
База anf=1.0 = 16171 ≈ 16120 (build консистентен). Сырьё:
bench_results/20260713_fulfillC_D2H_throttle/.

## World Phase 2 — continuous hard-commit idx-correction (WALL) — 2026-07-16

**Task 59 / branch `combined-1/world-per-tick-substrate`.** Flag `scheduler.continuous_hard_commit` / `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT`, default-off. In the continuous block (executor_dispatch.cpp, after continuous_releases, before submit) it corrects the stale snapshot `idx_next_loc` upward for World-hard-committed agents so the existing `idx>0→is_taken` guard pins them.

Commands: `./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --env-sweep LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT=0,1 --parallel 2 --threads 16 --steps 10000 --build-jobs 32` ; dense `--parallel 16 --threads 1`.

Result: fulfill-A +0.513% (22412→22527), fulfill-B −0.139% (36612→36561) — within fulfill noise, below the ≥2% threshold. dense within noise. **Verdict: WALL / negative.** Root cause (code-verified): the unmodifiable harness `validate_task_assignment` (src/TaskManager.cpp:46-50) already force-pins idx>0 agents on live idx, so the committed effect is redundant; only a worker-solve residual was testable and it is within noise. Flag kept default-off (byte-identical). Detail: `solution/loop_ideas/world/phase2_*.md`.

## 2026-07-17 — COMPONENT_TOPK_HUNGARIAN: граф компонент maze — ✅ Σ +5.7% вне шума (scheduling-23)

Новый шедулер (наследник флагманского TOPK): пользователь красит клетки в компоненты в
GG-редакторе (слой "components" → COMPONENT-блок `guidance_graphs/maze-32-32-2_component.txt`;
на maze — 117 компонент / 116 рёбер = дерево, покрыты все 666 свободных клеток), маршрут каждой
закоммиченной пары агент+задача проецируется в рёбра графа, кандидаты штрафуются в get_dist на
`λ·Σ load(e)/capacity(e)` предсказанного пути (`LORR_SCHEDULER_COMPONENT_LAMBDA`, default 0 =
байт-в-байт TOPK). Код: `scheduler/hungarian/component_topk_scheduler.cpp`,
`environment/component_field.cpp`; загрузка — bridge.

```
./scripts/run_remote.sh --scenarios maze --planners EPIBTX \
    --schedulers TOPK_HUNGARIAN_GREEDY COMPONENT_TOPK_HUNGARIAN --guidances ENABLE \
    --parallel 16 --threads 1 --build-jobs 32 \
    --env-sweep LORR_SCHEDULER_COMPONENT_LAMBDA=300
```

Фрейм: EPIBTX(3), kDefaults BG+reassign, guidance ENABLE, 10k тиков, real delay, 2 прогона.
λ-свип до этого (PEPIBTX_LNS, maze-A, p6×t1): TOPK 477/470/483 (шум ±1.4%) vs COMP
λ30/100/300 = 485/481/491 — все выше baseline, λ=300 лучший → зафиксирован.

| Σ по группе maze (13 сценариев) | run1 | run2 | Σ2run | разброс |
|---|--:|--:|--:|--:|
| TOPK_HUNGARIAN_GREEDY | 10980 | 10965 | 21945 | 0.1% |
| COMPONENT λ=300 | **11680** | **11511** | **23191 (+5.68%)** | 1.4% |

Структура (Σ двух прогонов, maze бимодален — судить по Σ): выигрыш на СРЕДНЕЙ плотности —
**N=120 +83%** (1303/1303 vs 727/695), **N=160 +136%** (1716/1682 vs 676/763): TOPK
гридлочится, COMPONENT разводит флот по веткам дерева. Проигрыш на малых N при λ=300:
maze-50 −49%, maze-200 −19%, maze-80 −12%; эталоны maze-A/B (N=50) ≈ нейтрально
(−3.6% / +0.0%).

**Вердикт: механика работает — первый scheduler-рычаг с воспроизводимым Σ-плюсом на maze.**
Открыто: (а) λ=300 слишком агрессивен для малых N (maze-50) — нужен свип λ вниз или
нормировка на число активных агентов; (б) eval-задачи maze-A/B живут на N=50, где эффект
нейтрален — для eval-профита нужна либо λ-адаптация, либо разметка более плотных карт
(room/fulfill-аислы). Сырьё: `bench_results/component_scheduler_maze_2026-07-17/`.

## 2026-07-17 — maze-ab-sys суита + тюнинг component_lambda под eval maze-A/B — ✅ λ=10 вшит per-map

Продолжение §COMPONENT_TOPK_HUNGARIAN выше. По запросу пользователя собрана суита
**maze-ab-sys** (16 сценариев «как тест-система» вокруг maze-A/B, генератор
`generate_ab_variants.py --absys`): эталоны + сид-оси задач (uniform у A, long-haul R48 +
uniform у B) + **distance-based** (db*, бакет-механика официального генератора B=8, средний
сегмент 8.9 vs uniform 22.1) + **новые старты агентов** (ag*, agdb — 50 uникальных клеток,
3 сида). Фрейм: EPIBTX(3), `--eval-ticks` (A 5000 / B 4000) + `--delay-scale 20`
(eval-match рецепт maze), p16×t1.

```
./scripts/run_remote.sh --scenarios maze-ab-sys --planners EPIBTX \
    --schedulers TOPK_HUNGARIAN_GREEDY COMPONENT_TOPK_HUNGARIAN --guidances ENABLE \
    --eval-ticks --delay-scale 20 --parallel 16 --threads 1 --build-jobs 32 \
    --env-sweep LORR_SCHEDULER_COMPONENT_LAMBDA=...   # свипы 30/100/300 → 10/30/60 → 5/10/20
```

λ-кривая (Σ по суите; TOPK-плацебо = 10 сэмплов шума, полоса ±0.45% около 5374):

| λ | 5 | **10** | 20 | 30 | 60 | 100 | 300 |
|---|--:|--:|--:|--:|--:|--:|--:|
| Δ vs TOPK-avg | +0.17% | **+1.15..+1.75% (3 сэмпла 5453/5418/5454, ВСЕ выше всех TOPK)** | +0.80% | +0.72% (2 сэмпла) | −0.37% | −0.09% | −1.19% |

Пик **λ=10**; эффект концентрируется в **maze-B семье (+1.6%)** — особенно distance-based
потоки (db1/db2 +3.7..4.2%); maze-A ≈ нейтрален (−0.2%). Контраст с 10k-фреймом плотного
maze (§выше, там λ300 и +83..136% на N=120-160): на N=50 нагрузка на компоненту мала и
большой штраф перебивает дистанцию — λ должен быть мал.

**Шипнуто:** `component_lambda = 10.0` per-map для MAZE_A/MAZE_B
(`test_config_override` + apply в bridge, env `LORR_SCHEDULER_COMPONENT_LAMBDA` сильнее);
активен ТОЛЬКО при scheduler=COMPONENT_TOPK_HUNGARIAN → дефолты байт-в-байт. Верификация
end-to-end: out.json `component_lambda: 10.0` без env, Σ +1.75%. Сырьё:
`bench_results/component_absys_tuning_2026-07-17/`.

## 2026-07-17 — maze scheduler-type override + anti-head-on/ETA-бакеты — override ✅, новые оси ❌

**Шипнуто (флаг юзера): per-map `scheduler_type` override** в `TestConfigOverride` —
maze-семейство → `COMPONENT_TOPK_HUNGARIAN` (MAZE_A/B λ=10, generic MAZE λ=300); явный
`LORR_SCHEDULER` сильнее; применяется в `ensure_test_type_initialized` ДО загрузки поля и
построения шедулера. Верифицировано: ячейка `--schedulers CONFIG` на maze получает
type=COMPONENT + табличный λ end-to-end. На картах без нарисованного поля COMPONENT ≡ TOPK
байт-в-байт, так что это не map-type-гибрид по сути. λ10-сэмплы (6 шт):
5453/5418/5454/5389/5433/5431 → mean 5430 = **+1.03% vs TOPK-полоса 5374 ±0.45%** — стабильно.

**Две новые оси механики (default-off, `LORR_SCHEDULER_COMPONENT_{HEADON_LAMBDA,TIME_HOPS}`):**
направленный анти-head-on учёт (встречный поток по ребру штрафуется отдельным λ) и
временные ETA-бакеты (нагрузка биннится по хопам — «затор будет там и тогда»).

| фрейм | ось | результат | вердикт |
|---|---|---|---|
| eval (maze-ab-sys, N=50) | headon 20/40 | −0.52% / −0.26% | ❌ в шуме/ниже |
| eval (maze-ab-sys, N=50) | time_hops 2/4 | −1.05% / −1.58% | ❌ биннинг режет разреженный сигнал |
| dense maze 10k, λ300 | headon 300 | run1 +3.37%, run2 **−14%** → Σ2run −5.54% | ❌ не подтверждён, дестабилизирует (бимодальная лотерея; baseline 11313/11489 стабилен) |
| dense maze 10k, λ300 | headon 900 | −4.13% | ❌ |

**Выводы:** на N=50 нагрузка на ребро 0-2 агента — направленность и время не добавляют
сигнала к простой сумме load/cap; на плотном maze head-on-штраф увеличивает дисперсию
(меняет маршрутные решения массово → гридлок-лотерея). Обе ручки оставлены в коде
default-off. Рабочая конфигурация = простой статический load/cap: λ10 @N=50, λ300 @dense.
Сырьё: `bench_results/component_headon_timehops_2026-07-17/`.

## 2026-07-17 — room: разметка компонент + weighted-пути — ✅ +2.3% вне шума, ШИПНУТ ROOM_A/B

Пользователь разметил `room-64-64-16_component.txt` (карта room-A/B): **47 компонент,
62 ребра, 16 независимых циклов** — НЕ дерево (обходные пути), поэтому реализованы
**weighted-пути**: маршрут восстанавливается Дейкстрой по графу дверей с РЕАЛЬНЫМИ
HM-дистанциями (портал-клетка ребра = средняя контактная пара, представитель компоненты =
клетка у центроида; `ComponentField::ensure_weighted_paths`, lazy при первой активации,
kill-switch `LORR_SCHEDULER_COMPONENT_WEIGHTED_PATHS`, default-on; на дереве ≡ BFS).
Фрейм: EPIBTX(3), группа room-ab (room-A/B + evalmatch -1..-4), `--eval-ticks`, p16×t1.

λ-кривая (Σ по группе; TOPK-плацебо 6 сэмплов, полоса 8499 ±0.28%):

| λ | 10 | 30 | **100** | 200 | 400 |
|---|--:|--:|--:|--:|--:|
| Δ | +2.38% | +2.46% | **+2.63% (итог 5 сэмплов: 8727/8717/8683/8704/8651, mean +2.32%)** | +2.38% | +1.53% |

Эффект: **room-B семья +4.55%** (room-B-2 — разблокировка гридлока 796→1013, +27%,
воспроизводится на всех λ), room-A +0.34%. Доп-оси ПЕРЕПРОВЕРЕНЫ на room (флаг юзера
«негатив на maze может дать + тут»): anti-head-on — run1 +0.76%@600, run2 −1.8%@600 →
mean −0.43%, сигнала нет (нейтрален, лучше maze-дестабилизации); time_hops 2/4 =
−1.26/−0.38% — негатив. Рабочая формула = статический load/cap + weighted-пути.

**Шипнуто:** ROOM_A/ROOM_B → `scheduler_type=COMPONENT_TOPK_HUNGARIAN` +
`component_lambda=100` (test_config_override). Верификация end-to-end: CONFIG-ячейка room
= COMPONENT λ100 weighted, Σ +2.33% vs TOPK. Сырьё: `bench_results/component_room_2026-07-17/`.

## 2026-07-17 — room-ab-sys суита + перетюнинг λ под eval room-A/B — ✅ λ 100→10

Зеркало maze-ab-sys для room (запрос юзера): группа **room-ab-sys** (16 сценариев,
`generate_ab_variants.py --absys`, обобщён на 4 базы через EVALMATCH_RECIPE) — эталоны +
сид-оси native short-haul (R150/130) + **distance-based** db* (бакет-механика B=8) +
**новые старты** ag*/agdb (200 уникальных клеток). Фрейм: EPIBTX(3), `--eval-ticks`
(A 3000/600ms, B 10000/3000ms), p16×t1.

λ-кривая (Σ по суите; TOPK-плацебо 9-10 сэмплов, полоса 19029 ±0.66%):

| λ | 5 | **10** | 20 | 30 | 60 | 100 | 200 |
|---|--:|--:|--:|--:|--:|--:|--:|
| Δ | −0.48% | **+1.34% свипы (19338/19229) / +0.97% с верификацией (3 сэмпла)** | +1.12% | +0.95% | +0.53% | +0.12% | −0.18% |

Пик **λ=10** — тот же вывод, что на maze-eval: на eval-плотностях правильный вес МАЛ
(узкая room-ab суита давала пик λ100, но широкая адверсариальная — с db*-потоками, где
большой λ вредит room-A до −2.6%, — честнее). Per-family λ10: room-A +0.44%,
**room-B +2.14%** (native +4.66% на λ30-срезе; гридлок-ячейка room-B-2 стабилизируется
COMPONENT'ом на всех λ). **Перешит:** ROOM_A/ROOM_B `component_lambda` 100 → **10**;
верификация end-to-end (CONFIG-ячейка = COMPONENT λ10 weighted). Сырьё:
`bench_results/component_room_absys_2026-07-17/`.

## 2026-07-17 — orz component-шедулер: Combined + S-track — ❌ НЕ рычаг (нейтрал/регресс)

Пользователь разметил `orz900d_component.txt` (388 компонент / 450 рёбер / 63 цикла,
capacity дверей 1-48; черновик tile=48 из `scripts/component_draft.py` + ручная доводка).
Weighted-пути активны (63 цикла — не дерево). Серийно p1×t30 (orz HM ~69GB), 10k тиков.

**Combined (EPIBTX + lane-GG ENABLE, флагман-фрейм):**

| | TOPK (полоса) | COMPONENT λ10 | λ100 | λ300 | λ600 | λ1200 |
|---|---|---|---|---|---|---|
| finished | 8147/8084/8111 | 7988 | 8072 | 8164 | 8050 | 8137 |

TOPK-полоса mean 8114 (±0.4%). COMPONENT: вершина λ300 = 8164 (+0.6%), но ВСЕ точки в
пределах orz-шума (одиночные сэмплы ±0.5-1%), кривая немонотонна (600 < 300 < 1200). **Нейтрал** —
lane-GG-планер уже разруливает коридоры, component-штраф в матчинге ничего не добавляет.

**S-track (stock DEFAULT-планер, guidance DISABLE, throttle 0.4 + spread 48, пин
LORR_PLANNER_MODE=DEFAULT):**

| | TOPK (полоса) | COMPONENT λ100 | λ300 |
|---|---|---|---|
| finished | 3684/3523 | 3345 | 3576 |

TOPK-полоса mean 3604 (разброс ±2.2%). COMPONENT λ100 = 3345 (**−7.2%, регресс**), λ300 = 3576
(−0.8%, в шуме). **Не рычаг**: throttle 0.4 + spread 48 уже держат активный флот разнесённым;
component-штраф — ТРЕТЬЯ ось «раскидывания» назначений поверх spread → дублирует/конфликтует,
при малом λ вредит (душит slot-эффективность безальтернативных коридоров).

**Вывод:** component-механика работает на maze/room (структурные bottleneck'и — двери/коридоры,
где нагрузка концентрируется), но НЕ на orz — там рычаг остаётся throttle+spread (scheduling-21),
а не component-матчинг. ORZ в таблицу НЕ вшит. Сырьё: `bench_results/component_orz_2026-07-17/`.

### orz S-track: гипотеза «поднять throttle с component-шедулером» — ❌ throttle 0.4 остаётся потолком

Гипотеза юзера: component «видит» будущий затор → можно отпустить throttle (больше агентов),
шедулер сам не создаст пробку. Контр-эксперимент: свип ANF (активный флот) вверх на обоих
шедулерах, λ300. Команда: `--track scheduler ... --env-sweep
LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.5,0.6,0.8,1.0 --env-sweep
LORR_SCHEDULER_COMPONENT_LAMBDA=300` (пин LORR_PLANNER_MODE=DEFAULT, p1×t30 серийно).

| ANF | TOPK | COMPONENT λ300 | COMP−TOPK |
|---|---|---|---|
| **0.4 (baseline)** | **3604** | **3576** | −0.8% |
| 0.5 | 3315 | 3260 | −1.7% |
| 0.6 | 2859 | 3045 | **+6.5%** |
| 0.8 | 2422 | 2580 | +6.5% |
| 1.0 | 1932 | 1966 | +1.8% |

**Итог: гипотеза частично верна, но на orz не окупается.** COMPONENT реально смягчает обвал
при раздутом флоте (ANF≥0.6: +6% над TOPK — шедулер отворачивает агентов от перегруженных
дверей), НО оба монотонно падают от throttle 0.4, и COMPONENT НИГДЕ не превышает baseline
3576. Корень: orz-коридоры безальтернативны — component может только притормозить агента
(эквивалент throttle), не увести в обход (обходного пути нет). На orz component ≈ throttle.
Механика подтверждена (room с обходами: +2%, гридлок-ячейка +27%), но orz — не та карта.
Сырьё: `bench_results/component_orz_2026-07-17/strack_throttle_*.csv`.
