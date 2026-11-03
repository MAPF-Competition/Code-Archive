# Анализ зоны «Scheduler иерархия» (solution/src/scheduler/**)

Дата: 2026-07-02. Ветка: `refactor-1/oop-hierarchy-and-params`. Аналитик read-only;
все утверждения проверены чтением кода (file:line) и grep по всему репо.

Ключевой факт: зона УЖЕ прошла два целевых рефакторинга (git: `f964a50 unify dp[r]
machinery under DpScheduler base; reparent all 7 schedulers`, `4655bbd build-once
instances in dispatch (worker + held_scheduler)`), поэтому бо́льшая часть находок
старых аудитов (refactor_audit/scheduler_*.md: rebuild_dp ×6, get_impl boilerplate ×5,
kUnreachablePenalty ×6, dead get_score ×6, lookahead steal-and-drop, P95
pair_contribution basis, LNS2 SOFT_MAKESPAN no-op, партнёрский stale dist) — УЖЕ
ИСПРАВЛЕНА. Этот отчёт описывает остаточные проблемы текущего состояния.

Живость типов (BENCHMARK_BASELINES.md + kDefaults config.hpp:2352-2531): флагман —
`TOPK_HUNGARIAN_GREEDY` + `SchedulerMode::BACKGROUND` + `enable_reassign=true`
(guard=6, cap=3000, persist_dp=false). Остальные 6 типов — живые эксперименты,
достижимые через `LORR_SCHEDULER` / `benchmark.py --schedulers` (scripts/benchmark.py:1082
перечисляет все 8). Мёртвых SchedulerType нет; `CONGESTION_GREEDY` удалён 2026-06-19
(grep по репо — 0 код-ссылок, только история в readme).

---

## Карта архитектуры

### Иерархия классов (настоящее наследование, без wrapper-делегации)

```
straple::bridge::detail::Scheduler            scheduler.hpp:59   (база: get() = таймер+метрики над virtual get_impl)
├── DefaultScheduler (final)                  scheduler_dispatch.cpp:401  (эхо env->curr_task_schedule)
└── straple::DpScheduler                      dp_scheduler.hpp:62  (template-method get_impl: prepare → before_solve
    │                                          → update → rebuild_dp → solve → after_solve_log → finalize_schedule)
    ├── GreedyScheduler                       greedy/greedy_scheduler.hpp:24        [база update; свой solve]
    ├── MultiTaskGreedyScheduler              greedy/multi_task_greedy_scheduler.hpp:24 [свой update (queue-форма), solve, get_schedule]
    ├── HungarianGreedyScheduler              hungarian/hungarian_greedy_scheduler.hpp:21 [база update + on_update_begin; свой solve]
    ├── TopkHungarianGreedyScheduler (флагман) hungarian/topk_hungarian_greedy_scheduler.hpp:29 [СВОЙ update-клон, before_solve, solve]
    ├── SspGreedyScheduler                    ssp/ssp_greedy_scheduler.hpp:21       [база update + on_update_begin; свой solve]
    ├── LnsScheduler                          lns/lns_scheduler.hpp:35              [СВОЙ update-клон; class-static persistent map]
    └── Lns2Scheduler                         lns/lns2_scheduler.hpp:40             [СВОЙ update-клон; SINGLE/MULTI внутри одного класса]
```

Диспатч по типу — ровно один switch в фабрике `make_scheduler(SchedulerType, threads)`
(scheduler_dispatch.cpp:431-446), дальше все вызовы виртуальные через базу. Внутри
классов switch по SchedulerType НЕТ (проверено grep). Enum + string-конвертеры полные
(info.hpp:176-187, info.cpp:142-171).

### Владение инстансами и потоки

- `held_scheduler(type, threads)` (scheduler_dispatch.cpp:454-465) — thread_local
  build-once holder; используется sync-путём `schedule_impl` (планер-поток; в BACKGROUND
  это же — seed до первого результата воркера).
- `AsyncScheduler` (scheduler_dispatch.cpp:485-649) — function-local static singleton;
  один фоновый `worker_loop` (:567) держит СВОЙ build-once инстанс (:610-614).
  Снапшот env — полная копия под `mutex_` (submit :492-526, коалесинг по `has_pending_`);
  результат+вход публикуются под тем же мьютексом (:621-627); `latest_schedule` (:532)
  отдаёт (out, in) для дельта-применения; `wait_ready` (:545) — STEP-stretch ожидание
  executor'ом (вызов: executor_dispatch.cpp:3691).
- Итого в BACKGROUND живут ДВА персистентных инстанса одного типа: worker + seed
  (thread_local на планер-потоке). Гонок между ними нет: каждый мутирует только свой
  `this`; общие точки — (1) статический слот метрик `scheduler_metrics_slot`
  (:313-321) — RMW сериализован `scheduler_metrics_mutex()` в Scheduler::get (:345);
  (2) серии `scheduler_observe` — под `scheduler_series_mutex()` (scheduler_series.hpp:113);
  (3) LNS/LNS2 class-static `persistent_assignment` — под `persistent_mutex_` И
  дисциплиной «только owner» (`persistent_owner_ = request.congestion_owner`,
  lns_scheduler.cpp:50; seed = не-owner → не трогает: warm_start :255, persist :1152);
  (4) scheduler-DHM — только owner (`recompute_congestion` рано выходит для не-owner,
  topk:170, при этом `congestion_active=false` выставлен ДО выхода :161 → seed никогда
  не читает DHM). Модель владения корректна.
- `schedule_impl` (:673-924): skip-first-call через static atomic счётчик (:701),
  BACKGROUND-ветка (:707-849) с двухпроходным rebuild против живого env (pass 1 пин
  открытых/неперемещаемых + about-to-open guard по Manhattan; pass 2 дельта out≠in),
  sync seed (:851-881) c selective write-back, финальный safety-инвариант
  «entry = −1 или живая задача» (:889-923).

### Метрики (три параллельных слоя)

1. `SchedulerDispatchMetrics` — статический слот по типу + мьютекс (scheduler_metrics.hpp,
   dispatch :313-354) → `metrics.scheduler.dispatch.*` (motion_metrics.cpp:1345).
2. `SchedulerDiagStats` — «суперсет полей» в базе (scheduler.hpp:31-47), заполняется
   виртуальным `last_diag_stats()`; DpScheduler отдаёт dp-common (`base_diag_stats`,
   dp_scheduler.hpp:113-122), TOPK/LNS/LNS2 — свои поля.
3. `SchedulerInfo`/`SchedulerAggregateInfo` (scheduler_series.hpp:30-107) — per-run серия
   + агрегат, наполняются в Scheduler::get построчным копированием diag (:375-390).

### Вердикт по фокус-вопросу «SchedulerDiagStats — суперсет в базе»

Оставить плоский POD-суперсет как ТРАНСПОРТ (единственный потребитель —
motion_metrics.cpp, ему нужна стабильная схема полей для JSON/CSV; motion_metrics уже
гейтит каждый блок по наличию данных — :1205 «dp-common ... if (free_tasks_max>0...)»).
Виртуальная альтернатива (иерархия diag-структур / map<string,double>) добавит
RTTI/аллокации без выгоды: вызов 1 раз на get, не горячий. РЕАЛЬНЫЙ запах не суперсет,
а ТРИ параллельные копии одной схемы + ручное копирование 16 полей
(scheduler_dispatch.cpp:375-390): `SchedulerInfo` должен ДЕРЖАТЬ `SchedulerDiagStats`
членом (композиция), а сам тип переехать из базового scheduler.hpp в
scheduler_metrics.hpp (база остаётся чистой, включает metrics-хедер). См. план, шаг 4.

---

## Нарушения наследования

Wrapper-делегации («X держит X и делегирует») в зоне НЕТ. Найденные отклонения от идеала:

1. **[medium] Полу-сделанный template-method: 4 из 7 классов клонируют базовый update().**
   База спроектировала хуки `on_update_begin` / `build_task_caches` /
   `initial_robot_cost` / `on_update_end` (dp_scheduler.hpp:160-163), но реально ими
   пользуются только Greedy/Hungarian/SSP. TOPK (topk:348-467), LNS (lns:129-249),
   LNS2 (lns2:419-548) переопределяют update() целиком, дублируя базовые шаги
   (1)-(4) из dp_scheduler.cpp:210-283 почти построчно. Причины, почему хуки не
   сработали (проверено по коду):
   - `initial_robot_cost` возвращает `uint32_t` (dp_scheduler.hpp:162) — LNS нужен
     вклад `pair_contribution(kUnreachablePenalty)`, для SUM_SQ это 1e12 → не влезает;
   - нет хука на классификацию busy-роботов — TOPK'у нужен `build_lookahead_pool`
     МЕЖДУ сбором busy и фиксацией fixed (topk:411-423);
   - TOPK не переопределил `build_task_caches` (хук существует ровно для его случая
     dyn_or_hm — topk:425-445 клонирует базовый блок с одной заменой вызова);
   - LNS/LNS2 ведут собственный `struct Stats` вместо базового `stats_` → не могут
     использовать базовый update, который пишет в stats_.
   Следствие: хуки `build_task_caches`/`initial_robot_cost`/`on_update_end`/`rebuild_dp_row`
   имеют НОЛЬ переопределений (grep по зоне) — спекулятивная виртуализация, а клоны
   update() дрейфуют (см. «Клоны» №2).

2. **[medium] Систематическое НЕвиртуальное затенение базовых методов.**
   `MultiTaskGreedyScheduler::add/validate` (multi:42-65 затеняют dp_scheduler.cpp:77/87),
   `TopkHungarianGreedyScheduler::add/remove/solve_greedy_heap` (topk hpp:126-137,
   комментарий честно признаёт «затеняют базовые»), `LnsScheduler::add/remove`
   (lns hpp:140-143). Это name hiding: из базового кода (`DpScheduler::solve_greedy_heap`
   dp_scheduler.cpp:332 зовёт `add`) статически биндится БАЗОВЫЙ add — если наследник с
   затенённым add однажды вызовет унаследованный solve_greedy_heap, получит рассинхрон
   cur_score/ASSERT. Сейчас все затеняющие классы имеют собственные solve-пути (проверено),
   т.е. это не активный баг, а ловушка. LNS2 показал правильный паттерн — переименование
   (`single_add`, lns2:146). Лечение: переименовать затеняющие версии
   (`topk_add/topk_remove`, `lns_add/lns_remove`, `multi_queue_add`). Виртуализировать
   add/remove НЕЛЬЗЯ — они зовутся в LNS-циклах тысячи раз за solve (перф-инвариант).

3. **[low] Инверсия «база знает о наследниках» в диагностике** — комментарии базы
   перечисляют TOPK/LNS-поля (scheduler.hpp:31-47). Приемлемо для метрик-DTO, но тип
   должен уехать из базового заголовка (план, шаг 4).

4. **[low] `Scheduler::threads_` vs `get_config().threads`.** DpScheduler::rebuild_dp
   использует ctor-параметр `threads_` (dp_scheduler.cpp:150), а LnsScheduler::solve
   для параллельного LNS перечитывает глобальный конфиг (lns:1130). Значения совпадают
   (оба call-site фабрики передают get_config().threads: dispatch :611, :858), но
   источник должен быть один — `threads_`.

### Перф-инварианты (где ООП-переустройство навредило бы)

- `get_dist(r,t)` — виртуальный, вызывается в горячем цикле `rebuild_dp_row_default`
  (dp_scheduler.cpp:107-116, O(free_robots × free_tasks) вызовов за тик — миллионы на
  fulfill). Девиртуализация компилятором возможна внутри final-классов — сейчас 7
  листовых классов НЕ помечены `final`; пометить (дёшево, включает девиртуализацию
  get_dist/rebuild_dp_row в их TU).
- НЕ делать виртуальными: `add/remove`, `task_still_free`, тело heap-цикла,
  `pair_contribution`/`obj_delta_*` (LNS зовёт их O(K·(N+U)) раз за pass).
- Виртуальные вызовы на границе тика (get_impl, before_solve, update, solve,
  last_diag_stats) — 1-2 раза на scheduler-run, безопасно.

---

## Баги

1. **[medium][race] Чтение SchedulerDispatchMetrics без мьютекса при живом BACKGROUND-воркере.**
   `active_scheduler_metrics()` (scheduler_dispatch.cpp:467-474) возвращает `const&` на
   статический слот; motion_metrics.cpp:1345 читает поля БЕЗ `scheduler_metrics_mutex()`,
   тогда как писатель (Scheduler::get, :345-354) пишет под ним. AsyncScheduler-воркер
   живёт до конца процесса (join только в деструкторе static-инстанса :555-564) и может
   дописывать метрики финального раунда, пока driver-хук сериализует out.json →
   data race / torn double по стандарту. Комментарий «Чтение метрик — post-run,
   однопоточное» (:311-312) — неверная предпосылка для BACKGROUND. Fix: вернуть КОПИЮ
   под мьютексом (сигнатура → by value; единственный call-site motion_metrics.cpp:1345).
   Серии/агрегат уже читаются корректно под scheduler_series_mutex (motion_metrics:1175, 1458).

2. **[medium][bug, non-default] LNS: параллельный P95-базис ≠ последовательному.**
   Sequential починен на `(d − thr)` (pair_contribution lns:64-79, obj_delta_repl/swap
   :1296-1332 — единая конвенция). Но parallel-путь остался на СЫРОМ d:
   `recompute_local_score` (:640 `if (d > local_p95) s += d`), `local_obj_delta_repl`
   (:688-694 ±d без −thr), `local_obj_delta_swap` (:709-714). Следствия: (а) воркеры
   оптимизируют другой функционал, чем sequential; (б) `local_score` стартует из
   cur_score в (d−thr)-базисе (:617) и мутируется raw-дельтами → push-compare (:847)
   сравнивает величины в разных базисах; (в) после параллельного цикла
   `cur_score = best.cur_score` (raw-базис, :931-935) идёт в destroy_repair (:947-963),
   чьи remove/add считают в (d−thr) → acceptance `cur_score < old_score` (:1075) на
   смешанном базисе. Активно ТОЛЬКО при `LORR_LNS_OBJECTIVE=2` (default 0=SUM,
   config.hpp:2492) И threads>1. Fix: перевести все три local-лямбды на `(d − local_p95)`.

3. **[medium][bug, non-default] LNS2 MULTI: objective MAKESPAN — no-op с накачкой cur_score; P95 — no-op.**
   Для MAKESPAN `multi_append` добавляет `max(0, L_new − cur_score)` (lns2:191-196,
   :268), а `multi_remove_at → multi_recompute_queue` cur_score НЕ понижает (:253-258
   явно пропускает MAKESPAN/P95). В `lns_loop_multi` accept-критерий
   `cur_score < snap_score` (:1270) строгий → для MAKESPAN cur_score монотонно не
   убывает → ходы НИКОГДА не принимаются, а каждый trial-append инфлирует cur_score,
   который НЕ откатывается при revert (:1274-1279, комментарий «должен вернуться через
   recomputes» — ложь для MAKESPAN). Для P95 delta-пути возвращают 0 → apply не меняет
   cur_score → тоже всегда revert. Итог: MULTI+{MAKESPAN,P95} = дорогой no-op local
   search + мусорный score_final. Дефолт (SINGLE+SOFT_MAKESPAN, config.hpp:2508-2510)
   не задет; SINGLE-ветка починена (lns2:938-943 — SOFT_MAKESPAN ≡ SUM_SQ). Fix-минимум:
   в MULTI на входе lns_loop_multi громко FAILED_ASSERT/clamp неподдержанные objectives
   (или маппить MAKESPAN→SOFT_MAKESPAN), вместо тихого no-op.

4. **[low][bug, метрики] LNS/LNS2 не сбрасывают базовый `stats_` → устаревший rebuild_dp_ms.**
   Базовый rebuild_dp при `n == 0` рано выходит (dp_scheduler.cpp:139-141), НЕ трогая
   `stats_.rebuild_dp_ms` (:181) и rdp_*-счётчики. Greedy-семейство чистит stats_ в
   базовом update (:212), Multi/TOPK — в своих (:100, :350), а LnsScheduler::update
   (lns:131) и Lns2Scheduler::update (lns2:421) сбрасывают только СВОЙ `stats` →
   на персистентном инстансе `last_phase_ms()` (lns hpp:48-50) отдаёт rebuild_dp_ms
   ПРОШЛОГО run, когда в текущем free_robots пуст → инфлирует
   `metrics.scheduler.dispatch.rebuild_dp_ms_avg`. Fix одной строкой: `stats_ = {};`
   в начале `DpScheduler::get_impl` (dp_scheduler.cpp:34).

5. **[low][bug, косметика — известно и задокументировано] TOPK lookahead-restore
   оставляет `task_to_robot` рассинхронённым.** После release+fallback lookahead-роботам
   восстанавливают `desires[r] = robots[r].task_id` (topk:951-953) БЕЗ записи
   `task_to_robot[t_cur] = r`. С build-once инстансом рассинхрон теперь переживает тик,
   но все читатели guarded (`task_still_free` проверяет contains/agent_assigned;
   refine исключает lookahead и не-desires владельцев :843). validate() зовётся ДО
   restore (:920) — не ловит. Гигиена: в restore-петле дописывать
   `task_to_robot[robots[r].task_id] = r`. Активно только при `lookahead_k>0` (default 0).

6. **[исторические HIGH-баги аудитов — проверены, ИСПРАВЛЕНЫ, не переоткрывать]:**
   - lookahead steal-and-drop → release ДО fallback (topk:922-929, коммит ce2d96d);
   - P95 pair_contribution raw-vs-(d−thr) в sequential LNS → починен (lns:74-78);
   - LNS2 SINGLE SOFT_MAKESPAN no-op → починен (lns2:938-943, :963-971, :313-325);
   - destroy_repair silent-drop при revert → кандидаты ограничены snap-доменом
     (lns:1032-1036) + полный revert (:1080-1093);
   - LNS sequential stale dist партнёра при swap → `assigned_pos` refresh (lns:367,
     :491; lns2:909, :1076);
   - `[sched]` stderr-спам → LOG(SCHED,DEBUG) под LORR_SCHED_LOG (topk:50-87);
   - unconditional `[sched_guard]` cerr → DEBUG_LOG с cap 8 (dispatch :913-919).

7. **[проверено — НЕ баг] Гонки на статических аккумуляторах и persist_dp.**
   - static `recompute_counter` (topk:198) — достижим только owner-потоком (guard
     :170), в одном процессе mode фиксирован → гонки нет. Остаётся запах
     «инстанс-состояние в function-local static» — с build-once инстансами counter
     обязан стать членом (план, шаг 5).
   - persist_dp: worker и seed имеют РАЗДЕЛЬНЫЕ инстансы (thread_local vs локальный
     unique_ptr воркера) → dp[r] не шарится между потоками.
   - Class-static `persistent_assignment` LNS/LNS2 — мьютекс + owner-дисциплина; гонки
     нет, но статики теперь избыточны (план, шаг 5).
   - Stale dp-строки при deadline-выходе rebuild_dp (rdp_exit_deadline>0): просканированы
     все читатели строк — solve_greedy_heap / solve_topk_hungarian шаг-1 / refine —
     все фильтруют мёртвые task_id через used_task-размер + task_pool.contains +
     agent_assigned/task_to_robot; выходов за границы нет (task_id монотонен,
     task_to_robot/used_task только растут). Поведение безопасно; НО см.
     «Устаревшие комментарии» №3 про ложное «byte-identical».

---

## Клоны

1. **hungarian_min_sum (JV) ×4 — главный клон зоны (~240 строк).**
   hungarian_greedy_scheduler.cpp:53-116, topk:471-539 (единственная дельта —
   anytime-чек `(i & 7u)==0u && now>=end_time` :487 + параметр end_time),
   lns:1180-1240, lns2:686-744. Отличаются только ASSERT-коды (420/520/920/1422) и
   форматирование. Объединение: свободная функция
   `straple::hungarian_min_sum(cost, n, m, TimePoint end_time = TimePoint::max())`
   в НОВОМ `scheduler/hungarian/hungarian_solver.{hpp,cpp}` — topk-версия строго
   обобщает остальные (end_time=max ⇒ чек мёртв). ВНИМАНИЕ CMake: scheduler-файлы
   подключены ЯВНЫМ списком (CMakeLists.txt:234-241,248), НЕ GLOB'ом — новый .cpp
   требует строку в списке.

2. **update()-клоны: TOPK/LNS/LNS2 ≈ базовый DpScheduler::update.**
   Байт-похожие блоки: сбор free_tasks + сброс agent_assigned (база dp_scheduler.cpp:228-238
   = topk:389-399 = lns:178-186 = lns2:475-483); классификация free/fixed (база :241-250
   = lns:188-197 ≈ topk:401-423 ≈ lns2:486-494); task-cache-цикл (база build_task_caches
   :188-208 = lns:199-218 = topk:425-445 с заменой get_hm→dyn_or_hm; lns2/multi — вариант
   с task_end_node); резерв task_to_robot (база :255-268 = topk:447-459 = lns:220-232 =
   lns2:500-514). План устранения — шаг 6.

3. **Пара LnsScheduler ↔ Lns2Scheduler(SINGLE) — макро-клон уровня класса.**
   get_dist (lns:54-60 = lns2:55-64), warm_start (lns:254-290 ≈ lns2:556-584),
   initial_fill_greedy (lns:294-335 ≈ lns2:650-681), initial_fill_hungarian
   (lns:1245-1291 ≈ lns2:746-784), lns_loop (lns:348-527) ≈ lns_loop_single
   (lns2:885-1090), persist-блоки (lns:1152-1160 ≈ lns2:1338-1348). LNS остаётся
   из-за parallel-island (lns_loop_parallel) и destroy_repair. Стратегически: либо
   (а) перенести parallel+destroy_repair в LNS2 и убить LnsScheduler (минус ~1300
   строк, риск medium, оба не флагманы), либо (б) в этом PR вынести общие куски
   (warm_start/initial_fill/persist) в защищённые методы/helper. Рекомендую (б)
   сейчас, (а) — отдельным scheduling-N ресёрчем с бенчем.

4. **Мелкие клоны:** финальный fallback-цикл ×4 вне базового fallback_fill
   (topk:931-948 — вариация с lookahead-skip, lns:1140-1147, lns2:1328-1335 single,
   lns2:1371-1378 multi-вариация); `task_still_free`-лямбда ×5 с вариациями
   (dp_scheduler.cpp:293-304, multi:188-202, topk:667-683, lns:304-309, lns2:817-823 /
   :656-661); анонимные `kDummyCost` ×3 (hungarian:21, topk:35, lns2:34) + 2
   функц-локальных в lns (:971, :1247) → один `inline constexpr` рядом с
   kUnreachablePenalty в dp_scheduler.hpp.

---

## Мёртвый код

1. **LNS2 destroy-механика — мёртвая ось конфига.** `Lns2Config::destroy_max_iters`
   (config.hpp:1384) парсится из env `LORR_LNS2_DESTROY_MAX_ITERS` (config.cpp:503),
   копируется в member (lns2:435) и в stats (:449) — и НИГДЕ не влияет: grep
   `destroy_repair` по lns2_scheduler.cpp = 0 совпадений, фазы destroy+repair в LNS2
   НЕТ. Член `destroy_size = 30` (lns2 hpp:136) вообще никем не читается и не пишется.
   Удалить: hpp:135-136, cpp:435, :449, stats-поле hpp:116, поле конфига
   config.hpp:1384 + строку config.cpp:503 (координация с зоной contracts/params) +
   docstring-ложь hpp:19.

2. **`get_score()` в LNS и LNS2 — мёртвый публичный API.** lns hpp:39/cpp:1174-1176,
   lns2 hpp:46/cpp:1431-1433. Grep по репо: ни одного вызова на scheduler-типах
   (совпадения только planner-солверы в tools/epibtx_replay.cpp и комментарий
   config.hpp:849 — про планер). `cur_score` при этом ЖИВОЙ (acceptance внутри LNS) —
   удалить только публичные методы.

3. **Анонимные `kUnreachablePenalty` в lns_scheduler.cpp:34 и lns2_scheduler.cpp:33 —
   мёртвые (затенены).** Все использования — внутри функций-членов; unqualified lookup
   находит `DpScheduler::kUnreachablePenalty` (dp_scheduler.hpp:68) в class-scope
   РАНЬШЕ anon-namespace. Значения совпадают (1'000'000) — поведение идентично, но
   определения мёртвые и лгут о происхождении константы. Удалить обе.

4. **`#include <iostream>` — мёртвый в двух TU.** topk:23 (после перевода [sched]-лога
   на LOG нет ни одного cout/cerr — grep), scheduler_dispatch.cpp:43 (grep: cerr/cout
   отсутствуют; ostringstream идёт из <sstream>). Удалить.

5. **`swap_fraction = 70` — мёртвый (всегда перезаписываемый) member-init, лгущий про
   дефолт.** lns hpp:120; фактический дефолт 10 (config.hpp:2490). Синхронизировать
   с kDefaults или убрать инициализаторы-дезинформаторы.

6. **Проверено на смерть и ОПРАВДАНО (не удалять):** `DefaultScheduler` (маршрут
   DEFAULT/skip-first/stub — живой); `Scheduler::Request::refresh_signal` (LNS
   full_budget + TOPK refine aborted :751); `wait_ready`/`step_stretch_budget_ms`
   (executor_dispatch.cpp:3688-3691, фича-ось step_stretch); `bg_reassign_guard_random`
   (санкционированный RANDOM-only рычаг, default 0); `assigned_in_round`-guard в
   multi:258 (недостижим при текущей куче, но дешёвая защита).

---

## Перф

Горячие пути: `rebuild_dp_row_default` O(R×M log M) на тик; heap-циклы solve;
LNS-циклы O(passes×K×(N+U)). Виртуализация уже на границах — текущий дизайн регрессов
не несёт. Живые проблемы аллокаций (проверены по коду):

1. **O(max_task_id) аллокации на каждый вызов** — `used_task` (dp_scheduler.cpp:291,
   topk:609, :665), `task_to_col` (topk:579), `task_to_v` (ssp:72): размер =
   task_to_robot.size() = max живой task_id (монотонный, TaskManager.cpp:199 —
   десятки тысяч на fulfill/iron к концу прогона). В BACKGROUND воркер крутит get
   непрерывно → сотни КБ memset на раунд. С build-once инстансами лечится дёшево:
   буферы-члены + assign-reuse, либо компактный remap task_id→[0..M'). Требует
   replay-diff.
2. **`prepare_robots_and_task_pool` пересоздаёт всё** (dispatch :205-292): `roll` N
   штук State, `robots = Robots(N)`, `build_straple_task_pool` — свежий
   unordered_map<uint32_t,Task> со ВСЕМИ задачами + вектора targets на каждую. В
   BACKGROUND — на каждую итерацию воркера. Минимальный шаг — reuse ёмкостей
   (robots/task_pool уже члены DpScheduler).
3. **TaskPool: двойной hash-lookup** — `contains(t)` + `at(t)` подряд
   (dp_scheduler.cpp:297-300, topk:646-649, lns:306-307 и ещё ~8 мест). Один find() —
   микровыигрыш × миллионы pop'ов.
4. **launch_threads спавнит/джойнит std::thread на каждый rebuild_dp** (tools.hpp:13-27,
   вызовы dp_scheduler.cpp:150, multi:225); в BACKGROUND при threads=8 (kDefaults
   config.hpp:2104) — 8 спавнов на раунд воркера. Паттерн общий с EPIBTX — чинить
   (thread pool) только вместе с планером, вне этого PR.
5. **LNS parallel: полные копии desires/task_to_robot** на воркер + на push/pull
   (lns:615-616, :848-850, :861-863) — known, не флагман, отложить.
6. **AsyncScheduler::submit копирует весь SharedEnvironment под mutex_** (:508) +
   heatmap при DHM (:516) — блокирует publish воркера на время копии. Коалесинг
   ограничивает частоту; двойной буфер вне лока — возможное улучшение, не в этот PR.

---

## Устаревшие комментарии / доки (код — источник истины)

1. **scheduler_dispatch.cpp:568-571** (worker_loop): «При выключенном persist_dp —
   свежий инстанс каждый раз (текущее поведение)» — ЛОЖЬ: код :610 реюзает инстанс
   всегда (build-once), что подтверждает второй комментарий :605-609 в той же функции.
2. **shared_env_bridge_internal.hpp:127-128**: «step_stretch_budget_ms определён в
   executor_dispatch.cpp» — определён в scheduler_dispatch.cpp:653 (grep: единственное
   определение). Файл — зона bridge, правку скоординировать.
3. **scheduler.hpp:54-57 и scheduler_dispatch.cpp:452-453, :607-609**: «persist_dp
   default-off → полный rebuild каждый тик → byte-identical» — НЕточно: при
   deadline-выходе rebuild_dp недостроенные строки dp[r] на персистентном инстансе
   содержат ПРОШЛОТИКОВЫЕ данные (fresh-инстанс имел бы пустые → fallback). Семантика
   сменилась с build-once (вероятно к лучшему), «byte-identical» верно только при
   exit_no_work. Переформулировать.
4. **lns_scheduler.cpp:236-238**: «в начале solve() p95_threshold=0» — на
   персистентном инстансе p95_threshold сохраняет значение прошлого тика.
   Самосогласованность не нарушена, комментарий поправить.
5. **shared_env_bridge_internal.hpp:80-83**: build_straple_task_pool «вызывается из
   get_impl каждого шедулера (solution/src/scheduler/greedy/*.cpp)» — вызывается
   ТОЛЬКО из prepare_robots_and_task_pool (dispatch :230); шедулеры в 4 подкаталогах.
6. **lns2_scheduler.hpp:19**: «LNS loops (single/multi), destroy+repair» —
   destroy+repair в LNS2 не реализован (см. «Мёртвый код» №1).
7. **config.hpp:1213**: осиротевший заголовок «--- Параметры congestion-aware
   greedy-шедулера. ---» над HungarianGreedyConfig — остаток удалённого
   CONGESTION_GREEDY (зона params — скоординировать).
8. **solution/readme/scheduler/schedulers.md:30**: «Исключения: multi_greedy (5)» —
   multi_greedy.source_weight теперь 1 (config.hpp:2420, изменение 2026-06-28).
   Остальное в schedulers.md (иерархия DpScheduler, roster, gating) — актуально.
9. **lns_scheduler.hpp:120** — member-init `swap_fraction = 70` против фактического
   дефолта 10 (= «Мёртвый код» №5).

---

## План рефакторинга (шаги)

Каждый шаг компилируем по построению (сигнатуры сверены с call-sites грепом); проверка —
только `scripts/run_remote.sh`. tests/ не содержит scheduler-тестов (grep) — внешних
call-sites на переименования нет, кроме перечисленных.

**Шаг 1. Гигиена: мёртвое + комментарии (риск low, поведение неизменно).**
Файлы: `scheduler_dispatch.cpp` (комментарий worker_loop, <iostream>),
`hungarian/topk_hungarian_greedy_scheduler.cpp` (<iostream>),
`lns/lns_scheduler.{hpp,cpp}` (anon kUnreachablePenalty, get_score, комментарий p95,
swap_fraction-init), `lns/lns2_scheduler.{hpp,cpp}` (anon kUnreachablePenalty,
get_score, destroy_size/destroy_max_iters+stats-поле, docstring), `scheduler.hpp`
(byte-identical формулировка), `solution/readme/scheduler/schedulers.md`.
Кросс-зонные правки (согласовать): `utils/config.{hpp,cpp}` — Lns2Config::destroy_max_iters
+ env :503 + stale-заголовок :1213; `bridge/shared_env_bridge_internal.hpp` — два
stale-комментария.

**Шаг 2. Метрики-фиксы (риск low).**
(а) `stats_ = {};` в начале DpScheduler::get_impl (dp_scheduler.cpp:34) — баг №4.
(б) `active_scheduler_metrics()` → возврат по значению под scheduler_metrics_mutex —
race №1; call-site src/motion_metrics.cpp:1345 (кастомный файл, менять можно).
Файлы: scheduler_metrics.hpp, scheduler_dispatch.cpp, src/motion_metrics.cpp.

**Шаг 3. Дедуп JV Hungarian ×4 (риск medium — нельзя собрать локально).**
Новые файлы: `scheduler/hungarian/hungarian_solver.{hpp,cpp}` (тело = topk-версия
:471-539 с `end_time = TimePoint::max()` по умолчанию, единый ASSERT-код). Удалить 4
static-метода из hpp/cpp четырёх классов. CMakeLists.txt: строка в явный список
(:234-241). Поведение байт-в-байт при end_time=max; после — smoke.

**Шаг 4. Метрики-структуры: убрать тройную схему (риск low-medium).**
Перенести `SchedulerDiagStats` из scheduler.hpp в scheduler_metrics.hpp; в
`SchedulerInfo` заменить 16 продублированных полей на member
`bridge::detail::SchedulerDiagStats diag;`; в Scheduler::get (:375-390) — одно
присваивание вместо 16; motion_metrics.cpp:1459+ обновить на `s.diag.*`.
SchedulerAggregateInfo оставить.

**Шаг 5. Статики → члены (build-once это разрешил) (риск medium).**
(а) TOPK `recompute_counter` (topk:198) → member. (б) LNS/LNS2 class-static
persistent_assignment/position/last_timestep/mutex → члены (owner-гейты сохранить;
seed-инстанс их не трогает и сейчас). (в) lns:1130 get_config().threads → threads_.
(г) 7 листовых классов пометить `final` (девиртуализация get_dist в горячих TU).

**Шаг 6. Унификация update() через хуки (риск medium-high; главный выигрыш по строкам).**
База: `initial_robot_cost` → `virtual double unassigned_cost(uint32_t r) const`;
новый хук классификации busy-роботов (или virtual-разбиение шага (2) update);
TOPK переопределяет build_task_caches (dyn_or_hm), on_update_begin (cfg +
robot_prev_task), on_update_end (build_lookahead_pool); LNS/LNS2-SINGLE — базовый
update + on_update_begin (cfg + restart-detect) + unassigned_cost (pair_contribution);
их дубль-поля Stats.free_*/fixed/update_ms заменить чтением базового stats_.
Multi и LNS2-MULTI НЕ трогать (queue-форма — законный полный override). По одному
классу на коммит + smoke. Попутно переименовать затеняющие add/remove
(«Нарушения» №2). Если бюджет PR ограничен — шаг откладывается, но задокументировать
в dp_scheduler.hpp, что 4 хука без переопределений ждут унификации.

**Шаг 7. Фиксы non-default objectives (риск low — за нефлагманскими флагами).**
(а) LNS parallel P95 → (d−thr)-базис (lns:640, :688-694, :709-714). (б) LNS2 MULTI:
громкий clamp/FAILED_ASSERT для MAKESPAN/P95 на входе lns_loop_multi (lns2:1103).
Отметить в readme/scheduler/results.md, что прежние замеры LNS2-MULTI-MAKESPAN/P95
мерили инертный local search.

**Шаг 8 (опционально, вне ядра PR). Перф-буферы.** used_task/task_to_col/task_to_v →
члены; contains+at → find. Только с replay-diff после освобождения сервера.

Порядок: 1 → 2 → 3 → 4 → 5 → 7 → (6) → (8). Шаги 1-5,7 независимы от других зон,
кроме помеченных кросс-зонных файлов.

## Требования к общим контрактам

1. **scheduler.hpp (contracts-зона):**
   - `Request::congestion_owner` — переименовать/уточнить семантику: фактически это
     «эксклюзивный владелец процесс-глобального stateful (DHM + persistent-мапы LNS)»
     (используется как persistent_owner_ в lns:50, lns2:49). Предлагаемое имя
     `exclusive_state_owner` (или второй bool). Call-sites: dispatch :619, :865.
   - `SchedulerDiagStats` уезжает в scheduler_metrics.hpp (scheduler.hpp его включает).
   - `Scheduler::get`/`get_impl`/`last_phase_ms`/`last_diag_stats` — сигнатуры НЕ менять.
2. **utils/config.{hpp,cpp} (params-зона):** удалить `Lns2Config::destroy_max_iters`
   (config.hpp:1384, config.cpp:503, kDefaults :2511); мигрировать сырой getenv
   `LORR_SCHED_ANYTIME_HUNGARIAN` (topk:600-603) в
   `TopkHungarianGreedyConfig::anytime_hungarian` (bool, default true) — уже в
   analysis_params.md; убрать stale-заголовок config.hpp:1213. `LORR_STEP_PERIOD`
   читается сырым getenv в scheduler_dispatch.cpp:659 И executor_dispatch.cpp —
   единый источник должны решить params/executor-зоны (scheduler лишь заменит call-site).
3. **environment/info.hpp:** изменений НЕ требуется — SchedulerType/SchedulerMode
   полные, конвертеры симметричные, значения совпадают со scripts/benchmark.py:1082.
4. **CMakeLists.txt:** scheduler-каталог подключён ЯВНЫМ списком (:234-241, :248) —
   новые/удаляемые/переименованные .cpp зоны требуют правки списка (шаг 3 добавляет
   hungarian_solver.cpp).
5. **src/motion_metrics.cpp (кастомный, вне unmodifiable-списка):** два точечных
   изменения — locked-copy active_scheduler_metrics (шаг 2б) и `s.diag.*` (шаг 4).
