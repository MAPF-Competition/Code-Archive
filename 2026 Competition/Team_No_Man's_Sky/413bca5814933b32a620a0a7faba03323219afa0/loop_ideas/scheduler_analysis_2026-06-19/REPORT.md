All load-bearing claims verified against code. Producing the consolidated report.

---

# Аудит подсистемы SCHEDULER — LORR26_Straple

Все дефолты и поведенческие утверждения проверены по коду (`config.hpp` kDefaults, тела функций), не по комментариям/README. Главная метрика — `finished` (= `numTaskFinished`). Флагман подтверждён в коде: `scheduler.type = TOPK_HUNGARIAN_GREEDY`, `scheduler.mode = BACKGROUND` (`config.hpp:1571,1577`).

---

## 1. Роль scheduler в пайплайне и общая инфраструктура

Scheduler назначает задачи (errands с цепочкой waypoint-целей) агентам каждый scheduler-tick; planner затем маршрутизирует. Подсистема построена вокруг абстрактного `Scheduler` (`scheduler.hpp:20-55`) с нон-виртуальной обёрткой `get()` над `get_impl()`.

| Механизм | Что это | Ключевые факты (file:line) |
|---|---|---|
| **Контракт `get()/get_impl()`** | `get()` меряет время, зовёт `get_impl`, копит метрики; `get_impl` строит `Robots`+`TaskPool` из `env` прямо в `this` и возвращает `Result{vector<int> proposed_schedule}` (-1 = нет задачи). | `scheduler.hpp:48,53`; `scheduler_dispatch.cpp:322-339` |
| **Fresh-instance-per-call** | `make_scheduler` создаёт НОВЫЙ объект на каждый dispatch — у воркера (`:509`), у sync-seed (`:729`), у DEFAULT-fallback (`:755`). Поэтому **никакое межтиковое состояние шедулеров не переживает** (greedy dp-кэш, LNS warm-start холодные каждый вызов — намеренно, `scheduler.hpp:16-19`). | `scheduler_dispatch.cpp:375-391` |
| **Статический аккумулятор метрик** | Инстансы эфемерны → метрики живут в `static SchedulerDispatchMetrics slots[NUM]` (`scheduler_dispatch.cpp:311`). Поля — plain `uint64_t/double`, НЕ atomic (`scheduler_metrics.hpp:16-21`). Читается гарнессом в `out.json metrics.scheduler.dispatch.*`. **Это место — источник подтверждённого data-race (см. §4).** | `scheduler_dispatch.cpp:310-318,393-400` |
| **make_scheduler + DEFAULT** | switch по 9 enum-значениям. `DEFAULT` → `DefaultScheduler` (passthrough `curr_task_schedule`, обнуляя отсутствующие task_id). `default:`-ветка = `FAILED_ASSERT(226)` → при `ENABLE_ASSERT=ON` (билд-дефолт, `CMakeLists.txt:81`) это `_exit(226)`, т.е. trailing `return DefaultScheduler` — **мёртвый код**. На практике недостижимо (все enum-значения обработаны явно). | `scheduler_dispatch.cpp:385-391`, `scheduler_dispatch.cpp:350-365` |
| **BACKGROUND vs DEFAULT** | `SchedulerMode {DEFAULT, BACKGROUND}` (`info.hpp:266`). DEFAULT — синхронно в planner-потоке (делит бюджет). BACKGROUND (дефолт) — воркер считает на полном снапшоте `env` в отдельном потоке с бюджетом `tl_ms>0?tl_ms:3.6e6` (0→1 час), затем main-поток reconcile'ит вывод против ЖИВОГО env. Скорость выбирается только из config, **нет авто-выбора по типу карты**. | `config.hpp:1577`; `scheduler_dispatch.cpp:484-522,597-718` |
| **BACKGROUND worker (AsyncScheduler)** | Singleton-воркер (`:411`). submit() **коалесцирует**: копирует `pending_snapshot_=env` только если `!has_pending_` (`:433`) → main-поток не копирует каждый вызов. worker_loop: `move`-снапшот, `make_scheduler`, `get(... congestion_owner=true, &refresh_signal_)`. **delta-apply** (2 прохода): pass-1 пинит владельцев opened-задач + about-to-open guard; pass-2 применяет вывод воркера только где `w_out!=w_in`. Финальный safety-loop обнуляет невалидные task_id (фикс `.at(0)`-краша). | `scheduler_dispatch.cpp:484-522,640-718,760-794` |
| **Reassign** | Единый код в `prepare_robots_and_task_pool` → действует на все 8 straple-шедулеров. Задача переотдаваема ⟺ `idx_next_loc<=0` И `Manhattan(agent, wp0) > 2`. Cap пинит обратно БЛИЖАЙШИХ, оставляя `reassign_cap` самых дальних. Дефолт `enable_reassign=true`, `reassign_cap=3000`, `bg_reassign_guard=6`. **Доминирующий рычаг (см. §3).** | `scheduler_dispatch.cpp:254-289` |
| **Scheduler-DHM (congestion)** | `congestion_owner` (Request, дефолт false) — ровно один поток-владелец `get_scheduler_dynamic_hm()`. В BACKGROUND это воркер (`:512`), в DEFAULT — planner (`:733-734`). `recompute_congestion` рано выходит если `!congestion_owner \|\| dhm_lambda<=0`. Дефолт `dhm_lambda=0.0` → **фича выкл, cost байт-в-байт baseline**, DHM не аллоцируется. RANDOM-only + IRON hard-off. | `topk_..._scheduler.cpp:198-267`; `config.hpp:1646,1651` |
| **refresh_signal** | `const atomic<bool>*` (дефолт nullptr). submit() ставит true при свежем снапшоте (`:437`), worker сбрасывает false при захвате (`:500`). **Читает только `LnsScheduler`** в `full_budget`-петле destroy/repair → abort-on-fresh (`lns_scheduler.cpp:597-603,1036-1039`). TOPK/Greedy/прочие игнорируют → у флагмана abort нет эффекта (он быстрый, не нужен). | `scheduler.hpp:31-35`; `scheduler_dispatch.cpp:437,500,512` |

**Кросс-секционный факт №1 (доминирующий):** fresh-instance-per-call делает мёртвыми все «межтиковые» оптимизации в greedy-семействе — `dp[r]` НЕ «живёт между тиками» (вопреки комментарию `greedy_scheduler.hpp:126-130`), а `stable_sort` по `timestep_updated` внутри `rebuild_dp` сортирует одни нули (no-op) + полный `O(R·M)` rebuild каждый тик. **Рекомендация: удалить мёртвую staleness-машинерию или реально персистить состояние.**

**Кросс-секционный факт №2:** `TaskPool = unordered_map` → `for (auto &[t,task] : task_pool)` даёт `free_tasks` в недетерминированном порядке, что течёт в порядок построения dp, linear-fallback и (для CONGESTION) порядок штамповки зон — источник документированного rand-C шума (~0.5% within / ~2.5% between-run).

---

## 2. Покомпонентный разбор 8 кастомных шедулеров

### Сводная таблица

| Scheduler | Алгоритм | Сложность (R=free robots, M=free tasks) | Ключевые дефолты (kDefaults.scheduler) | Силён | Слаб |
|---|---|---|---|---|---|
| **GREEDY** | Bottleneck-greedy: per-robot sorted candidate-lists + lazy min-heap с advance | dp `O(R·M log M)` parallel; heap `~O((R+skips) log R)`; space `O(R·M)` | `source_weight=1` (`:1591`) | дёшев, детерминирован dist, overflow-guard (uint64+clamp) | чисто myopic, нет congestion/lookahead; теряет ~9-11% к TOPK |
| **MULTI_GREEDY** | Round-by-round greedy: per-robot очередь до `queue_depth`, инкрементальный `tail_node` | `O(D·R·M log M)`; space `O(R·M)` | `queue_depth=1`, `source_weight=5` (`:1603-1604`) | при D>1 настоящий lookahead; **safe на maze-B** (другой cur_score init); **номинально топит dense Σ8 baseline (52261)** | при D=1 (дефолт) = «GREEDY с sw=5», вся queue-машинерия — overhead; `tail_node` оптимистичен (dir=0) |
| **CONGESTION_GREEDY** | GREEDY + spatial congestion penalty по zone-grid, lazy re-pricing heap | dp `O(R·M log M)`; solve до `O(assigns·R·Z·log R)`; space `+O(zones)+O(M·Z)` | `source_weight=1`, `congestion_weight=4`, `zone_size=16` (`:1607-1609`) | дисперсия путей на открытых картах; admissible-agnostic penalty | **zone-path = прямая Bresenham, игнорит стены** → штраф мимо на maze/warehouse; дороже GREEDY |
| **HUNGARIAN_GREEDY** | Полный плотный JV (Jonker-Volgenant) rectangular Hungarian, иначе greedy-heap | `O(n·max(n,m)²)`; space `O(n·m)` | `source_weight=1`, `threshold=300`, `stability_bonus=0` (`:1611-1623`) | точный min-sum для малых n (room~200, maze~50); +60% к GREEDY на maze | **нет anytime-deadline ВНУТРИ** `hungarian_min_sum` (только guard ДО, `:420`) → может перебрать бюджет на холодном тике |
| **TOPK_HUNGARIAN_GREEDY — ФЛАГМАН** | Top-K-разреженный JV на `n×max(n,m')` (m'=union per-robot top-K), anytime-break каждые 8 строк, +greedy-heap tail (STEP4); иначе greedy-heap | `O(n·cols²)`, cols≤n·k; +`O(n·m log m)` rebuild; space `O(n·cols)` | `source_weight=5`, `threshold=2000`, `k=100`, `dhm_lambda=0`, `stability_bonus=0` (`:1633-1651`) | sparse-матрица держит Hungarian до n=2000; greedy-tail добирает; +~11% к GREEDY (S-track) | top-K — эвристич. ограничение (глоб.-оптим. вне top-K недостижим); maze-A −35%; staleness снапшота |
| **SSP_GREEDY** | Min-cost-max-flow (successive shortest path) + Johnson-потенциалы, top-K рёбра; иначе greedy-heap | `O(min(n,m)·(n·k+(n+m)log(n+m)))`; space `O(V+E)` | `source_weight=1`, `threshold=2000`, `k=20` (`:1653-1657`) | точный min-cost, инкрементальные augment'ы, малое E | **нет greedy-tail** после deadline-обрыва (только generic linear fallback) → качество резче падает под бюджетом; не в дефолтных baseline |
| **LNS** | warm-start → initial-fill (Hungarian если n<300, иначе greedy) → destroy/repair LNS-петля (K=30 пар, K×K Hungarian) + hill-climb swap/replace | initial `O(n·m)`; LNS-итер `O(K²)`; `full_budget` крутит до deadline | `source_weight=5`, `objective_kind=0(SUM)`, `full_budget=true`, `swap_fraction=10`, `initial_hungarian_threshold=300`, `destroy_max_iters=0` (`:1665-1672`) | **abort-on-fresh** даёт +8.34% dense (см. §3); конкурентен после кампании (~51548) | НЕ флагман; `persistent_*` warm-start = source конкурентных багов (см. §4) |
| **LNS2** | warm-start → initial-fill → top-K-worst-pair LNS; SINGLE или MULTI mode | аналогично LNS | `source_weight=1`, `objective_kind=5(SOFT_MAKESPAN)`, `mode=0(SINGLE)`, `swap_fraction=20` (`:1682-1689`) | MULTI mode — лаборатория для queue-aware planner | **КРИТ-БАГ: при дефолтных SINGLE+SOFT_MAKESPAN вся LNS-петля — no-op (см. §4).** LNS2 Σ8=44808 — дно списка |

**Замечание (флагман vs дефолтный baseline):** на 1-прогоне dense Σ8 верхушка `MULTI_GREEDY 52261 · TOPK 52172 · HUNGARIAN 51636 · GREEDY 51627 · CONGESTION 51563` — все в пределах between-run шума ~2.5% (`results.md`). С reassign-on выбор шедулера на dense почти не важен. MULTI_GREEDY номинально топит, но НЕ проверен на warehouse/orz/iron и НЕ является флагманом.

---

## 3. Текущие результаты и состояние

**Флагман:** `TOPK_HUNGARIAN_GREEDY` + `BACKGROUND` + `enable_reassign=true` + `reassign_cap=3000` + `bg_reassign_guard=6` + `step_stretch=false`; TOPK `sw=5/threshold=2000/k=100/dhm_lambda=0`; `background_time_limit_ms=1000`. Dense-бенчи гоняются под planner=EPIBTX·STEP, executor=PRIORITY_TPG, guidance=ENABLE, 10k тиков, real pDelay, p16×t1. **Важно:** цифры +8.34% LNS и reassign-дельты — в EPIBTX-контексте, не S-track.

**Что выиграло:**

| Эксперимент | Числа (из results.md/код) | Вывод |
|---|---|---|
| **LNS full_budget кампания → новые дефолты** | dense Σ8 47578→51548 = **+8.34%**. Декомпозиция: objective P95→SUM ~+6% (fb1 SUM/SUM_SQ/P95 = 50935/50444/48214), source_weight 1→5 +1.9% (монотон, sw=20 рушит rand-A), full_budget+abort +1%. | Главный рычаг сессии. Корень деградации naive-full_budget = коллапс частоты планирования (staleness), НЕ objective. Это для scheduler=LNS, НЕ флагман. |
| **abort-on-fresh** (verified в коде) | fb1+abort 48460 (+1.83%) vs fb1-без-фикса 42057 (−11.6%); calls rand-C 170→1113, idle 0.23→0.06 | Механизм реален: `lns_scheduler.cpp:597-603` ломает петлю при `refresh_signal`. |
| **Reassign on/off, все 8 шедулеров** | dense Σ8: TOPK 46992→51895 (**+10.4%**), CONGESTION +30.4%, GREEDY +20.2%, LNS2 +3.3%. **fulfill-A** (10k, p2×t16): TOPK 12659→19824 (**+56.6%**), LNS +50.9%, LNS2 +16.7% | Помогает ВСЕМ, нигде не вредит → дефолт-on обоснован. С ON шедулеры сходятся (dense ~51000-51900); качество шедулера решает только без reassign. Все fulfill-A ячейки без крашей (cap=3000). |
| **Concurrency-fix LNS/LNS2** (commit 66e3864c) | LNS rand-B 0/1008s(hang)→5128/104s; LNS2 rand-D SIGSEGV→10109/89s | Корень: class-static warm-start мутировался worker+seed без sync → corrupted map. Фикс: `persistent_mutex_`. |

**Что провалилось (не перепредлагать):**

| Эксперимент | Результат |
|---|---|
| **step_stretch** | dense Σ8 −2.37% (LNS2 −16.5%). Архитектурно неверно: BACKGROUND нужен чтобы убрать scheduler с критпути, step_stretch возвращает его. Default-off. |
| naive full_budget (без abort) | −11.6% (staleness) |
| LNS source_weight=20 | rand-A −7.9% (over-ignores task_metric) |
| LNS swap_fraction свип {5,10,20,40} | всё в шуме ~0.6% — не рычаг |
| LNS objective P95/SUM_SQ на EPIBTX | проигрывают SUM (P95 −6%) — кросс-планерные дефолты не переносить |
| GREEDY source_weight=5 как глоб.дефолт | min-ratio 44.2% на maze-B (2.3x обвал) — UNSAFE |
| Synchronous reassign (без BACKGROUND) | budget-блоут коллапс; reassign работает только в паре с BACKGROUND |
| Uncapped reassign на fulfill-A | −80% коллапс; фикс = reassign_cap=3000 |
| PARALLEL_LNS (30 threads) | S-track 6.389 < TOPK 6.834 — thread overhead |

---

## 4. Подтверждённые баги (is_real=true)

Отсортировано по severity. **Ни один баг не затрагивает метрику submission напрямую** — все либо в телеметрии (data-race), либо в неflagship-шедулерах (LNS/LNS2/CONGESTION). Критических нет.

| # | Severity | file:line | Суть | Почему баг | Фикс |
|---|---|---|---|---|---|
| 1 | **medium** | `topk_..._scheduler.cpp:262-264`; читает `dynamic_heuristic_matrix.cpp:226,232`; publish `async_step_planner.cpp:120`/`executor_dispatch.cpp:736` | scheduler-DHM (`dhm_lambda>0`) читает `MovementHeatmap.published_`/`published_max_` на scheduler-воркере, пока ДРУГОЙ поток (main, через `publish()`) их перезаписывает | `AsyncStepPlanner::mu_` и `AsyncScheduler::mutex_` — РАЗНЫЕ мьютексы, не пересекаются на этом объекте. Concurrent read+write `vector<float>`/`float` = UB. Код сам зовёт это «формальная benign-гонка» (`:258-261`). ЛАТЕНТНО: триггер только `LORR_TOPK_HUNGARIAN_DHM_LAMBDA>0` + BACKGROUND. | Снапшотить `published_`/`published_max_` под мьютексом heatmap, ИЛИ гейтить scheduler-DHM только в `SchedulerMode::DEFAULT` (там владелец = тот же planner-поток, что публикует). |
| 2 | **medium** | `scheduler_dispatch.cpp:327-337` (writes); `311-312` (slot); `512`+`736` (callers) | `Scheduler::get()` делает несинхронизированный RMW (`calls++`, `solve_ms_sum +=`, `solve_ms_max=max`, `assigned_agents_sum +=`) по static-slot из ДВУХ потоков во время BACKGROUND-warmup | Дефолт BACKGROUND: пока воркер не выдал первый результат, seed-ветка (`:736`, main-поток) и worker (`:512`) зовут `get()` для ОДНОГО `SchedulerType` → пишут один slot. Поля не atomic (`scheduler_metrics.hpp:16-21`). Комментарий `:307-309` «гонки нет» **ложен**. Эффект: torn/lost счётчики в out.json (НЕ влияет на расписание, НЕ краш). | Сделать поля `std::atomic` ИЛИ guard мьютексом, ИЛИ не копить метрики на worker-пути. Поправить комментарий `:307-309`. *(reviewer-вердикт по второй копии этого же бага: severity скорее low, т.к. только диагностика; оставляю medium как заявлено в первой, но фактический impact на finished = ноль.)* |
| 3 | **low→medium** | `lns2_scheduler.cpp:1012-1059` (delta-лямбды), `1090,1100,1155`; `compute_objective` `326-365` | **При дефолтных `mode=SINGLE`+`objective=SOFT_MAKESPAN` вся LNS2-петля — no-op.** `delta_repl`/`delta_swap` НЕ имеют case для SOFT_MAKESPAN → `default: return 0`. `best_delta=0`, `if(d<best_delta)` никогда → `any_improvement=false` → break после 1 прохода (`:1155`). | Verified end-to-end. Локальный поиск мёртв под СОБСТВЕННЫМ shipped-дефолтом → LNS2 = warm-start+initial-fill. Хуже: `compute_objective` SINGLE тоже **не имеет SOFT_MAKESPAN-ветки** (проваливается в P95_SUM, `:359-365`), так что `score_initial/final` — P95-число, не ΣL². Severity ограничена: LNS2 не флагман. | Добавить SOFT_MAKESPAN case в обе delta-лямбды (`:1012-1059`) и в `compute_objective` SINGLE (`:326-358`). Разблокирует целую search-ветку. |
| 4 | **low** (заявлено medium) | `scheduler_dispatch.cpp:646-660,699-715` | BACKGROUND apply pass-2: opened-задача (`idx_next_loc>0`) может быть назначена НЕ-владельцу | `task_at` (`:646-660`) возвращает задачу при любом валидном `idx_next_loc`, не проверяя владельца. pass-2 принимает `desired=w_out` (со стейл-снапшота) если `task_at!=null`. Если pass-1 не запинил T к владельцу B (`curr_task_schedule[B]!=incoming[B]`), T уходит A. | LoRR `validate_task_assignment` отвергает («opened by other») → **потраченное окно планирования, НЕ краш**. `bg_reassign_guard=6` смягчает; точная частота триггера — needs-check (гонка десинка в одном раунде). | В pass-2: если `task_at(desired)->idx_next_loc>0`, принимать только если `desired==env->curr_task_schedule[agent]`; иначе skip. |
| 5 | **low** | `lns_scheduler.cpp:354-385,1240-1247`; `lns2:647,1409` | LNS/LNS2 `persistent_*` warm-start: per-call мьютекс не делает `warm_start(read)…save(write)` атомарным между потоками | `persistent_mutex_` берётся в 3 раздельных критсекциях внутри одного `get_impl`. В BACKGROUND-warmup seed+worker интерливят на одной class-static map → logical lost-update (не corruption — это уже пофикшено #fix). | warm_start — только seed для LNS; интерливинг даёт чуть худший стартовый assignment. Расписание остаётся валидным (initial_fill + LNS + fallback + dispatch sched_guard). LNS не флагман, окно — только warmup. | (a) сделать `persistent` строго worker-owned (флаг как `congestion_owner`), ИЛИ (b) держать мьютекс на весь span `warm_start..save`. |

Прочие подтверждённые quality-only баги в неflagship-коде (score ≤3, детали в RANKINGS): CONGESTION `path_zones_between` дабл-каунтит граничную зону на стыке сегментов (`congestion_greedy.cpp:250-252`); LNS `lns_loop` оставляет stale `assigned_dist` для swap-партнёра (`lns_scheduler.cpp:571-582`); LNS2 SINGLE `cur_score` дрейфует от истинного objective при SUM_SQ/MAKESPAN (`:1126,1141`) — маскируется баг-#3.

### Наиболее правдоподобные ОТКЛОНЁННЫЕ гипотезы (для контекста «рассматривали, но опровергли»)

- **«TOPK greedy-fallback STEP4 без end_time-check → budget overrun на submission».** Структурно верно (нет guard в `:793-808`), но: submission-дефолт = BACKGROUND (off критпути, свой бюджет), fulfill (n≥2000) идёт в `solve_greedy_heap` (там guard ЕСТЬ, `:834`) и STEP4 недостижим, магнитуда завышена. → латентный latency-нит, не submission-баг.
- **«SSP нарушает non-negative reduced-cost при недостижимой вершине».** Опровергнуто формально: в bipartite cap-1 графе единственные negative-cost рёбра — `task→robot`; достижимость распространяется ровно вдоль того ребра (`task` достижим ⟹ `robot` достижим), потенциалы консистентны. Стандартный SSP корректен; `ASSERT 720` сработать не может.
- **«Stale-snapshot LNS revert роняет задачи».** Опровергнуто: `LnsScheduler` владеет своей `TaskPool`, мутируемой только в `update()` ДО solve; revert точный (candidate_tasks=snap_tasks, бijection).
- **«make_scheduler DEFAULT-fallback».** Это НЕ graceful fallback в проде — при `ENABLE_ASSERT=ON` это hard-abort `_exit(226)`, trailing return мёртв; вдобавок недостижим (все enum обработаны).

---

## 5. Идеи по улучшению (ранжировано)

Все идеи default-off/reversible, map-эффекты через `*_RANDOM_ONLY`-стиль гейты, один флагман для всех карт, без planner warm-start.

### ТОП-5 по агрегату трёх линз (impact / risk / cost)

| Ранг | Идея | Суть | Ожид. эффект | Риск | Стоимость | Карты |
|---|---|---|---|---|---|---|
| **1** | **Фикс LNS2 no-op (баг-#3) + разблокировка search** | Добавить SOFT_MAKESPAN в delta-лямбды и compute_objective SINGLE | Разблокирует ЦЕЛУЮ мёртвую ветку LNS2; bounded (не флагман) | низкий (фикс + reversible) | низкая (правка 2 switch) | dense (LNS2) |
| **2** | **Hungarian objective = (dist + congestion) на dense-пути** | Активировать+просвипать существующий scheduler-DHM (`dhm_lambda>0`) — код complete, владелец-инвариант уже корректен в BACKGROUND | Anchor +6.45% rand-C (1-run, нужен 3-run median) | средний (overhead solve_ms 16→59ms → staleness; data-race баг-#1 при включении) | низкая (флаг-флип + свип, НОВОГО кода нет) | rand-A/B/C/D (RANDOM-only) |
| **3** | **Anti-churn anchor во флагмане** | В dispatch pass-2 гасить real→real reassign против СОБСТВЕННОГО прошлого вывода воркера (margin/last-committed), не против стейл-снапшота | +1-3% dense+fulfill-A (срезать осцилляцию A→B→A, которую Hungarian-нестабильность плодит) | низкий (margin=0 = байт-идентично) | средняя (новый код в pass-2, свип margin) | dense (Hungarian), fulfill-A (greedy-heap) |
| **4** | **Map-gated source_weight для TOPK** | `sw=5` только на RANDOM, `sw=2` на closed/narrow (maze/room/simple) через MapType-гейт (паттерн `dhm_random_only` уже есть) | Чинит документ. слабости: maze-A −35%, room-A −7% при sw=5 | низкий (1 коэф, default-0 no-op; но `sw=2` предшествует EPIBTX-стеку → пересвипнуть) | низкая (1 коэффициент + гейт) | dense narrow-карты |
| **5** | **Свип `reassign_cap` mid-range на больших картах** | Чистый env-свип {1000,2000,3000,5000,8000}; сейчас охарактеризованы только 2 точки (uncapped=−80%, 3000=+56%) | несколько % на fulfill/orz (3000 пинит бо́льшую часть 5-10k флота) | низкий (env-свип = 0 риска; N-scaled формула = 1 код-путь) | очень низкая (нет кода) | fulfill-A/B/C, orz, bos, iron |

### Прочие идеи (ниже по агрегату)

| Идея | Суть | Эффект / Риск / Стоимость | Карты |
|---|---|---|---|
| **Within-solve congestion dispersion в greedy-heap** | Портировать lazy-re-pricing zone_load из CONGESTION в `solve_greedy_heap` (n≥2000 путь, который НЕ re-pricing'ит) | модест, НЕдоказан на EPIBTX (DHM-anchor был Hungarian-путь, не переносится) / средний (overhead n=10k, портировать с баг-фиксом дабл-каунта; iron hard-off память) / средняя | orz, bos, fulfill (large) |
| **Свип TOPK source_weight под live-стек** | `{1,2,3,5,7}`, дефолт sw=5 унаследован от 2026-05-03 MSEPIBTX/no-reassign свипа | +0.3-1.5% / низкий / низкая (env) | dense (room-A vs rand-A) |
| **Anytime-improve для BACKGROUND worker** | После one-shot solve флагмана тратить остаток окна на LNS-swap improvement (abort-on-fresh уже есть) | +1-3% dense / средний (НОВЫЙ код на флагмане, обязателен abort иначе −11.6%) / высокая | dense |
| **Multi-task queue для free-роботов** | depth-2 цепочка ближайших задач из endpoint (логика MultiTaskGreedy) | модест на warehouse / средний (chained tail тратится при reassign) / средняя | fulfill, iron, orz |
| **LNS spatial destroy neighborhood** | k-nearest task-кластер вместо K случайных пар (ALNS related-removal) | несколько % на LNS-row / средний (revert при расширенных candidates) / средняя | dense (LNS) |
| **Expose+свип LNS `destroy_size`** | хардкод 30 (`lns_scheduler.hpp:161`), нет config-поля, нет env — полностью неисследован | +0.5-2% LNS / низкий / низкая | dense (LNS) |
| **Expose+свип reassign Manhattan-threshold** | хардкод `2` в ДВУХ местах (`:153,:267`), нет свип-данных за «2» | +1-3% если оптимум≠2 / низкий (non-monoton, взаимодейств. с guard) / низкая | все карты |
| **Свип `background_time_limit_ms`** | дефолт 1000 не пересвипан после abort-on-fresh | +0.5-2% на fast-replan / низкий / низкая (env) | dense + fulfill-A |
| **Joint свип TOPK k×threshold** | дефолты предшествуют EPIBTX+reassign+BACKGROUND стеку; regime-switch (non-monoton) | +0.3-1% / низкий / низкая (env grid) | dense + bos/rand-A (граница threshold) |

---

## 6. Выводы и рекомендованные следующие шаги (по приоритету)

1. **Пофиксить баг-#3 (LNS2 no-op) — самый дешёвый высокоценный фикс.** Под собственным shipped-дефолтом (SINGLE+SOFT_MAKESPAN) весь LNS2-локальный поиск мёртв; добавить SOFT_MAKESPAN в `delta_repl`/`delta_swap` (`lns2_scheduler.cpp:1012-1059`) и в `compute_objective` SINGLE (`:326-358`), затем перемерить LNS2 — текущие 44808 нерепрезентативны.

2. **Активировать+просвипать scheduler-DHM (`dhm_lambda>0`) на RANDOM, 3-run median.** Код complete, владелец-инвариант корректен в BACKGROUND; нужен честный 3-run median (anchor +6.45% rand-C — 1-run) с тюнингом `dhm_recompute_every`/`dhm_budget_ms` чтобы solve_ms не выедал deadline. **Перед включением закрыть баг-#1** (snapshot heatmap под мьютексом или гейт DHM на DEFAULT-mode) — иначе UB на `published_`.

3. **Прогнать reassign+LNS-new-defaults на iron/orz/bos/fulfill-B/C (10k).** Reassign default-on валидирован только на dense+fulfill-A; на iron (build_row ~146ms) безопасность дефолта-on не проверена. Параллельно — чистый env-свип `reassign_cap` (идея ТОП-5) на этих картах.

4. **Реализовать anti-churn anchor во флагмане (ТОП-3).** Прямой удар по Hungarian-нестабильности на стейл-снапшоте: dispatch pass-2 сравнивает с входом снапшота, а не с прошлым выводом воркера → cross-window осцилляция не давится. margin=0 = байт-идентично, низкий риск.

5. **Map-gated `source_weight` (ТОП-4) для устранения maze-A −35% / room-A −7%.** Один коэффициент + MapType-гейт; `sw=2` для narrow пересвипнуть под EPIBTX-стек (improve.md-оптимум предшествует reassign).

6. **Гигиена кода (не throughput, но снимает мёртвую сложность и ложные комментарии):** удалить мёртвую staleness-машинерию в greedy-семействе (`timestep_updated` stable_sort + комментарии про «dp живёт между тиками» — ложь при fresh-instance); поправить комментарий `scheduler_dispatch.cpp:307-309` («гонки нет» — ложь для BACKGROUND); привести stale-дефолты в `config.hpp:863-864` / `topk_..._scheduler.hpp:117` (`sw=3/k=20`) в соответствие с kDefaults (`sw=5/k=100`); expose хардкоды `destroy_size=30` и reassign-threshold `2` как config-поля для будущих свипов.

**Файлы для ориентира:** `/Users/evyukhnevich/Documents/Projects/LORR26_Straple/solution/src/scheduler/scheduler_dispatch.cpp` (dispatch/BACKGROUND/reassign/метрики), `solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp` (флагман+DHM), `solution/src/scheduler/lns/lns2_scheduler.cpp` (баг-#3), `solution/src/utils/config.hpp:1571-1701` (kDefaults), `solution/readme/scheduler/results.md` (числа).