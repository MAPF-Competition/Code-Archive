# Анализ зоны «Planner clones: MSEPIBTX/PMSEPIBTX_LNS1..9 + PEPIBTX + tick_* + traffic_flow»

Ветка: `refactor-1/oop-hierarchy-and-params`. Дата: 2026-07-02. Аналитик: read-only, без сборки.
Файлы зоны: `solution/src/planner/{msepibtx,pepibtx,tick_dijkstra,tick_oppool,traffic_flow}/**` (~10.7k LOC зоны + смежный dispatch).
Всё проверено чтением кода (file:line ниже); прошлые находки cleanup_audit / bughunt_codeonly НЕ переоткрываются — помечены «известно ранее».

---

## Карта архитектуры

### Кто есть кто (классы и связи)

**Солверная линейка msepibtx/ (все в `namespace straple`):**

```
MSEPIBTX                       msepibtx.{hpp,cpp}        база: sliding window, virtual on_step_after_build + virtual ~; external step-API (prepare/build/lns/tail) для LNS7
├── MSEPIBTX_LNS               msepibtx_lns.{hpp,cpp}    per-step LNS через hook on_step_after_build
│   └── MSEPIBTX_LNS3          msepibtx_lns3.{hpp,cpp}   + post-solve multi-agent destroy на last_step
├── MSEPIBTX_LNS2              msepibtx_lns2.{hpp,cpp}   post-solve single/multi destroy (K из env LORR_LNS2_K)
└── MSEPIBTX_LNS_ALLSTEPS      msepibtx_lns_allsteps.*   post-LNS на всех step через rewind/replay (нет своего PlannerType — только через PMSEPIBTX_LNS9)

MSEPIBTX_TICK                  msepibtx_tick.{hpp,cpp}   ФОРК MSEPIBTX (не наследник!) с per-tick reservation
└── MSEPIBTX_TICK_LNS          msepibtx_tick_lns.*       клон MSEPIBTX_LNS над форком

PMSEPIBTX_LNS                  pmsepibtx_lns.*           портфолио N потоков × MSEPIBTX_LNS, best-of по cur_score
PMSEPIBTX_LNS2                 pmsepibtx_lns2.*          == LNS, но внутри MSEPIBTX_LNS3 (побайтовый клон обвязки)
PMSEPIBTX_LNS3_PORT            pmsepibtx_lns3.*          гетерогенный микс thr%4 → LNS3/LNS3/LNS2/LNS
PMSEPIBTX_LNS4                 pmsepibtx_lns4.*          LNS3 + K=2/3/1 per thread + splitmix64 seed
PMSEPIBTX_LNS5                 pmsepibtx_lns5.*          iterated descent: 2 sub-solve с суб-бюджетами
PMSEPIBTX_LNS6                 pmsepibtx_lns6.*          two-phase migration 40/60 (restart с desires победителя)
PMSEPIBTX_LNS7                 pmsepibtx_lns7.*          per-step parallel+sync через external step-API + clone_state_from_lns
PMSEPIBTX_LNS8                 pmsepibtx_lns8.*          elite-pool top-4, phase 60/40, restart с elite-desires
PMSEPIBTX_LNS9                 pmsepibtx_lns9.*          master base solve → clone → N × run_post_lns (ALLSTEPS)

TrafficCounter                 traffic_counter.{hpp,cpp} СИНГЛТОН instance(); пишет bridge (planner_dispatch.cpp:674-686), читает MSEPIBTX::get_smart_dist_IMPL (msepibtx.cpp:324-352)
```

**pepibtx/:**
- `PEPIBTX_LNS2 : public EPIBTX_LNS` (pepibtx_lns2.hpp:59) — ЖИВОЙ MT-движок (optimistic chain-overlay + commit под mutex, atomic_ref C++20). Обслуживает ТРИ PlannerType: `PEPIBTX` (set_mt_mode(false)), `PEPIBTX_LNS` (set_mt_mode(true)) и является over-capable базой persistent-инстанса флагмана `EPIBTX` (planner_dispatch.cpp:862-907, EpibtxPersistentState.solver = PEPIBTX_LNS2). Активно развивается (planning-28, коммиты 2026-07-02: anneal, cluster-destroy, st_construct).
- `PEPIBTX_MICRO_LNS` (pepibtx_micro_lns.*) — standalone-портфель для per-tick режима: master EPIBTX_MICRO::solve + threads × EPIBTX_MICRO_LNS::parallel_solve. Вызывается ТОЛЬКО из executor_dispatch.cpp:975-1027 (TICK-режим); в main-planner-режиме PlannerType::PEPIBTX_MICRO_LNS диспатчится на EPIBTX_LNS-фолбэк (planner_dispatch.cpp:1511-1519).

**tick_dijkstra/ и tick_oppool/:**
- `TICK_DIJKSTRA` и `TICK_OPPOOL` — самостоятельные классы БЕЗ общей базы и вне Planner-иерархии. Диспатчатся только из `run_micro_solver` executor_dispatch.cpp:1089-1106 (TICK-режим) через статический side-channel `set_sim_tick`. Persistent state — namespace-static `get_prev_state()` (tick_dijkstra.cpp:405-408, аналог в oppool).

**traffic_flow/:**
- `TrafficFlow` — синглтон `get_traffic_flow()` (traffic_flow.cpp:83-86). Compute зовёт bridge (planner_dispatch.cpp:699-748) single-threaded перед созданием планера; читают MSEPIBTX-семейство (в т.ч. из потоков PMSEPIBTX-портфелей).
- `EpibtxTrafficFlowService` — синглтон `get_epibtx_tflow()` (epibtx_tflow_service.cpp:94-97) с фоновым потоком (std::thread + CV + immutable `shared_ptr<const TflowSnapshot>`). Владеет СВОИМ `TrafficFlow engine_` (single-writer). Пользователи: async_step_planner.cpp:503-505 (ensure_running/publish_input, гейт `tflow_follow`, default-off) и EPIBTX (epibtx.cpp:1387-1393, снимок берётся один раз на build). Стоп — в деструкторе статика через stop()/join. Дизайн корректный (проверено чтением: single-writer engine, снапшот под out_mtx_, wait с predicate по stop_).

### Диспатч по типу (3 места)

1. `get_planner(pt)` / `make_planner(pt)` — planner_dispatch.cpp:1742-1783 / 1785-1833. Все MSEPIBTX*/PMSEPIBTX* имеют адаптеры-подклассы `bridge::detail::Planner` (planner_dispatch.cpp:1552-1701) — 14 почти одинаковых 8-строчных классов, отличающихся только типом солвера и сидом. `make_planner` для них возвращает `FreshDelegatingPlanner` (1728-1736) — обёртку «дёрни синглтон get_planner» (анти-паттерн по цели №1, устраняется на уровне contracts-зоны).
2. `run_micro_solver` (executor_dispatch.cpp:896-1133) — параллельный switch: явные case для EPIBTX_MICRO / PEPIBTX_MICRO_LNS / EPIBTX_TICK(_MICRO) / TICK_DIJKSTRA / TICK_OPPOOL (у них per-tick state `g_micro_prev_*` и `set_sim_tick`), default → make_planner. TICK_* и PEPIBTX_MICRO_LNS полностью минуют Planner-иерархию.
3. Списки-предикаты семейства: `planner_is_epibt_family` (shared_env_bridge.cpp:295-339) и `planner_is_msepibtx_family` (341-356) — ручные case-списки.

CMake: ВСЕ каталоги зоны подключены через `file(GLOB ... CONFIGURE_DEPENDS)` (CMakeLists.txt:208-215 — PEPIBTX/MSEPIBTX/TICK_DIJKSTRA/TICK_OPPOOL/TRAFFIC_FLOW) → удаление/переименование файлов не требует правки CMake (кроме косметического удаления самих GLOB-переменных при удалении каталога). `epibtx_replay` (CMakeLists.txt:325-343) линкует PEPIBTX и TRAFFIC_FLOW, но НЕ msepibtx/tick_* → их удаление replay не ломает. `tools/epibtx_replay.cpp:248,357` напрямую использует класс `PEPIBTX_LNS2` и env `LORR_PEPIBTX_LNS2_THREADS` — переименование класса тянет tools/.

### Живость (по BENCHMARK_BASELINES.md / wiki / loop_ideas / git log)

| Компонент | Статус | Доказательство |
|---|---|---|
| PEPIBTX_LNS2 (движок) | **ЖИВОЙ, ядро** | коммиты 2026-07-02 (planning-28); база флагмана EPIBTX persistent; replay-стенд |
| PEPIBTX / PEPIBTX_LNS (типы) | живые | kDefaults-откат «портфель = PEPIBTX_LNS» (BENCHMARK_BASELINES.md, шапка) |
| PEPIBTX_MICRO_LNS | полуживой | только TICK-режим; TICK худший везде (кампания 2026-06-22) |
| MSEPIBTX | живой как dev-frame | скрининг 10 executor'ов на нём, 2026-06-30 (BENCHMARK_BASELINES.md:172-191) |
| MSEPIBTX_LNS / LNS3 / PMSEPIBTX_LNS | May-flagship, теперь reference | сабмиты #13/#19/#22 (improve_fulfill.md:80, fulfill_c/iter1_history_mining.md); wiki/claims.md: «code now defaults to EPIBTX» |
| MSEPIBTX_LNS2 | эксперимент, поглощён LNS3 | improve_fulfill.md:327 «MSEPIBTX_LNS3 ≈ PMSEPIBTX_LNS, разница в шуме» |
| MSEPIBTX_LNS_ALLSTEPS + PMSEPIBTX_LNS9 | мёртвый эксперимент + бага (см. Баги-1) | создан 2026-05-03, ни одного результата в доках; info.hpp-описание устарело |
| PMSEPIBTX_LNS4/5/6/8 | мёртвые эксперименты | нет ни одной строки результатов в BENCHMARK_BASELINES/improve_fulfill после мая |
| PMSEPIBTX_LNS7 | документированная катастрофа | improve_fulfill.md:90,131: −96.94%, 870MB memcpy/step, «Не повторять паттерн» |
| MSEPIBTX_TICK / MSEPIBTX_TICK_LNS | мёртвый форк + краш | кампания 2026-06-22: хуже MSEPIBTX во всех режимах, «SIGSEGV simple-7·TICK — follow-up задача» (BENCHMARK_BASELINES.md:716,731); память проекта: tick-резервация нейтральна, отставание — от старого форка |
| TICK_DIJKSTRA / TICK_OPPOOL | мёртвые (TICK-режим худший) | кампания 2026-06-22: TICK хуже всех режимов у всех планеров; последний algo-коммит 2026-05-12 |
| traffic_flow/* | **ЖИВОЙ** | dyn GG / follow-the-flow, коммиты 2026-06-26 и 2026-07-02 |
| TrafficCounter | живой, default-off | traffic_lambda=0 в kDefaults; но вызов зашит в bridge planner_dispatch.cpp:674 |

---

## Нарушения наследования (цель №1)

1. **MSEPIBTX_TICK — форк вместо наследника.** msepibtx_tick.{hpp,cpp} (228+1257 строк) дублирует MSEPIBTX почти целиком: `primitive_lock_allows` (tick.cpp:207-225 == msepibtx.cpp:75-93), `validate_path`, `build_impl` (413-480 ≈ msepibtx.cpp:552-622), `init_used_pos_edge_and_order` (530-589 ≈ 650-706), ctor (703-807 ≈ 732-825), `prepare_step`/`run_build_phase`/`solve` (809-1235 ≈ 827-1165), включая дословно скопированный anonymous-ns `opsel_stats_enabled`/`log_opsel_stats_if_enabled` (tick.cpp:23-65 == msepibtx.cpp:29-71). Реальная разница — только модель резерваций (`for_each_reservation_at_step`, tick.cpp:82-203) и tail-phase. При этом форк ОТСТАЛ от базы: `get_smart_dist_IMPL` (tick.cpp:285-304) — голая версия без op_weight/dyn_gg/traffic/tflow-блоков, которые есть в msepibtx.cpp:162-399. Это в точности паттерн «EPIBTX_TICK — старый форк класса» из памяти проекта.
2. **PMSEPIBTX_LNS×9 — девять обёрток, ни одна не в иерархии и все клоны** (см. «Клоны»). Сами по себе они «класс-владелец пула солверов» — это НЕ анти-паттерн (портфель обязан владеть N инстансами), анти-паттерн — что их девять с копипастой обвязки вместо одного параметризованного.
3. **TICK_DIJKSTRA / TICK_OPPOOL вне иерархии + дублируют друг друга.** Два независимых класса без общей базы (заголовки идентичны на ~95%: tick_dijkstra.hpp:13-103 vs tick_oppool.hpp:14-98; diff .cpp после переименования — 1173 строки из 4603, т.е. ~75% общего кода). Диспатч — отдельный switch в executor_dispatch.cpp:1089-1106 со статическим side-channel `TICK_X::set_sim_tick` и persistent-стейтом в namespace-static (`get_prev_state`, tick_dijkstra.cpp:405-413).
4. **Синглтоны, в которые солверы лазают напрямую:** `TrafficCounter::instance()` (msepibtx.cpp:330; запись — из bridge planner_dispatch.cpp:678), `get_traffic_flow()` (msepibtx.cpp:194,365), `get_epibtx_tflow()` (epibtx.cpp:1388). По перф-инварианту менять на DI внутрь hot-path нельзя дёшево; целевое состояние — владелец (dispatch/worker) прогревает и передаёт const-снимок в ctor солвера (EPIBTX уже так делает с `tflow_follow_snap_`, epibtx.cpp:1384-1393 — образец).
5. **Дублирование дедлок-логики:** `deadlock_force_rotate.hpp` (общий helper, используют MSEPIBTX msepibtx.cpp:1148-1164, MSEPIBTX_TICK tick.cpp:1218-1234, EPIBTX_TICK) — но исходник идеи, TICK_DIJKSTRA, держит собственную inline-копию той же логики (tick_dijkstra.cpp:2241-2330; oppool:1883+). Хелпер существует, происхождение не переведено на него.
6. **14 адаптеров-подклассов Planner по 8 строк** (planner_dispatch.cpp:1552-1701) — узаконенный шаблонный бойлерплейт; при консолидации типов сжимается автоматически (общий шаблон `SimpleSolverPlanner<SolverT, solve_policy>` покрыл бы все MSEPIBTX*/PMSEPIBTX*).

## Баги

1. **[HIGH для LNS9; планер мёртвый] MSEPIBTX_LNS_ALLSTEPS: план начинается с WAIT-префикса после rewind.** `rewind_to(k)` обнуляет ВЕСЬ `agent_horizon` (msepibtx_lns_allsteps.cpp:48-53), затем `add_path(r, k)` заполняет только [k, k+depth) (74-90); `replay_forward_to` пишет только tail-шаги ≥ k+depth (95-104; run_tail_phase базы не восстанавливает head-действия прошлых шагов — msepibtx.cpp:896-1074 пишет только agent_horizon[r][tail_step]). Итог: после финального `replay_forward_to(last_step)` (399-401) horizon[r][0..k_последнего_rewind) == WAIT — исполнитель получает план, где агенты стоят первые k шагов окна. Плюс cur_score после rewind обнуляется и скоупится одним step (55), т.е. best-of сравнение потоков в PMSEPIBTX_LNS9 (pmsepibtx_lns9.cpp:93-102) сравнивает несравнимые скоупы. Уверенность 8/10 (трасса кода полная; бенчей LNS9 в доках нет — согласуется с «мёртвый эксперимент»).
2. **[MEDIUM race, UB] Общий `DeadlockForceState` между потоками портфеля.** `msepibtx_deadlock_state()` — function-local static (msepibtx.cpp:1110-1115), мутируется в конце КАЖДОГО `MSEPIBTX::solve()` (1148-1164): `consec_all_wait++`, `consec_wait_per_agent.assign/++` (deadlock_force_rotate.hpp:64-79,157-159). PMSEPIBTX_LNS/2/3/4/5/6/8/9 гоняют MSEPIBTX(_LNS*)::solve в N=`config.threads` (=30, config.hpp:2715) потоках (pmsepibtx_lns.cpp:43-59 и клоны) → несинхронизированный RMW на общих int64/vector; на первом же вызове все потоки видят `size()!=n` и конкурентно делают `.assign(n,0)` → реаллокация под чужими индексациями = UB/краш. Появилось 2026-05-12 (`1141e50`), ПОСЛЕ May-сабмитов PMSEPIBTX — потому не замечено. Семантика тоже ломается: счётчики «тиков подряд» инкрементятся N раз за планирование. Фикс при консолидации: state — член солвера/портфеля, а не static; или дёргать деталь только в single-thread обёртке. Уверенность 8/10.
3. **[MEDIUM race, известно ранее — bughunt 2026-06-20, отложено] `TrafficFlow::off_path_cache_`** — mutable unordered_map, insert из const `get_off_path_penalty` (traffic_flow.cpp:730-732) без синхронизации; PMSEPIBTX-потоки делят синглтон. Триггер: `LORR_MSEPIBTX_TFLOW_OFF_PATH_LAMBDA>0` (default 0, config.hpp:2065). Правильный фикс уже реализован в EPIBTX-ветке per-solver (`tflow_off_path_cache_`, epibtx.cpp:1391-1393) — при рефакторинге перенести тот же приём (кэш в солвере, не в синглтоне). Включаю для полноты, НЕ новая находка.
4. **[MEDIUM, известно ранее] MSEPIBTX_TICK·TICK SIGSEGV** (simple-7, кампания 2026-06-22, BENCHMARK_BASELINES.md:716,731 — «follow-up задача», так и не закрыта). Root cause статически не подтверждён; наиболее подозрительное новое-относительно-базы место — raw-cleanup хвоста при tail-conflict (msepibtx_tick.cpp:1096-1142) и ASSERT-пути 560/561 head-snip (1016-1029): в сборке без ASSERT нарушение владения тихо портит таблицы. Если MSEPIBTX_TICK удаляется (рекомендую) — баг закрывается удалением. Уверенность в существовании 9 (зафиксирован бенчем), в root cause — 4.
5. **[LOW, известно ранее — plan.md «flagged drift»] `planner_is_msepibtx_family` не включает PMSEPIBTX_LNS4..9** (shared_env_bridge.cpp:341-356). Следствие: в TICK/micro-режиме `clean_state=false` (executor_dispatch.cpp:1356-1370) — LNS4..9 получают mid-primitive снапшот, который семейству противопоказан. Осознанный дрейф прошлого рефакторинга; при консолидации списков в один описатель — исчезает сам.
6. **[LOW race, UB формально] `bool any_timeout` в PMSEPIBTX_LNS7** пишется из N потоков без atomic (pmsepibtx_lns7.cpp:72-81). Все пишут `true` — практически безобидно, формально data race. Планер и так кандидат на удаление.
7. **[LOW, известно ранее — bughunt B] MT-LNS `score_delta` в PEPIBTX_LNS2 не учитывает OBJ_FOLLOW/OBJ_ARRIVE-члены** (pepibtx_lns2.cpp:417-418,461-462) — MT-LNS оптимизирует другой objective, чем master, при λ≠0 (default 0). Отложенный TODO прошлой охоты.
8. **[LOW dead-branch] `MSEPIBTX_LNS2::solve`: `if (robots[agent_to_destroy].is_disable()) continue;`** (msepibtx_lns2.cpp:416-418) — недостижимо: pick_agent возвращает только из `active_robot_indices` (не-disabled) либо -1 (обрабатывается строкой выше). Мёртвая ветка, не баг поведения.
9. **[INFO] -Wreorder:** порядок инициализаторов ctor MSEPIBTX (msepibtx.cpp:734-735) и MSEPIBTX_TICK (tick.cpp:706-707) не совпадает с порядком объявления `curr_visited/visited/visited_num` (hpp:130-134). Все инициализируются одинаковым значением — безвредно, но предупреждение компилятора.

## Клоны

1. **PMSEPIBTX_LNS1..9 — девять файлов, одна обвязка.** Побайтово общие куски: struct `ThreadResult` ×7 (pmsepibtx_lns.cpp:18-23 = lns2:16-21 = lns3:18-23 = lns4:16-21 = lns5:17-22 = lns6:17-22 = lns8:18-23), клонирование Robots в лямбде ×8, winner-select цикл + `!any_finished`-фолбэк ×6 (lns.cpp:61-79 и клоны), `pick_k_for_thread` ×4 (lns4:32-41 = lns5:26-35 = lns6:24-33 = lns8:34-43), `derive_seed`/splitmix64 ×4 варианта, `run_phase`+`pick_best_thread_idx` ×2 (lns6:44-86 ≈ lns8:45-89). PMSEPIBTX_LNS2 отличается от PMSEPIBTX_LNS ровно ОДНИМ идентификатором (`MSEPIBTX_LNS3` vs `MSEPIBTX_LNS`, lns2.cpp:49). Уникальная логика на вариант — 10-60 строк.
2. **MSEPIBTX_LNS3 post-фаза = копия MSEPIBTX_LNS2 multi-режима.** pick_agent_post/consider_post/repair_multi_agents_post/rollback (msepibtx_lns3.cpp:62-252) ≈ pick_agent/consider/repair_multi_agents (msepibtx_lns2.cpp:62-363) с переименованием и выключенным cascade; дублируются enum PickPolicy, MultiDestroyEntry, tabu-механика, env-парсеры (`LORR_LNS3_*` vs `LORR_LNS2_*`, lns3.cpp:17-58 = lns2.cpp:17-58).
3. **try_build-скелет ×6.** Рекурсивный destroy/repair с visited/curr_visited/revisit повторён в: MSEPIBTX::build_impl (msepibtx.cpp:552-622), MSEPIBTX_LNS::try_build (lns.cpp:18-72), MSEPIBTX_LNS2::try_build_lns2 (lns2.cpp:126-206), MSEPIBTX_LNS3::try_build_post (lns3.cpp:122-153), MSEPIBTX_LNS_ALLSTEPS::try_build_at (allsteps.cpp:134-206), MSEPIBTX_TICK::build_impl + MSEPIBTX_TICK_LNS::try_build (tick_lns.cpp:18-86 == lns.cpp:18-72 плюс skipped_init-guard). Отличия — параметры (deadline, consider-политика, cascade on/off, multi_mode) — просятся в один шаблон/функцию с политикой.
4. **MSEPIBTX_TICK(+_LNS) — форк базы**, см. «Нарушения наследования» п.1 (крупнейший клон зоны: ~1100 строк дублирования, разъехавшийся скоринг).
5. **TICK_OPPOOL ≈ TICK_DIJKSTRA** — ~75% общего .cpp (см. выше), включая Stats-акк, PrevState, Idea-9 reuse-блок, Pass-1/2/3-каркас, inline-копию Idea-8. Различие по существу — только `try_plan_agent` (A* vs перебор op-pool).
6. **TflowSnapshot::alignment_score/off_path_penalty = копии TrafficFlow::get_alignment_score/get_off_path_penalty** (epibtx_tflow_service.cpp:14-92 vs traffic_flow.cpp:686-783, минус кэш). При выносе в общие свободные функции (path + параметры) обе версии сходятся.
7. **Персистентная warm-start обвязка epibtx_*_persistent_round ×4-5** (planner_dispatch.cpp:876-991, 1009-1075, 1091-1157, 1172-1242, 1391-1440) — вне моей зоны (contracts/planner-core), упоминаю чтобы зона-сосед не пропустила: reuse/op_inherit/диагностика скопированы дословно.

## Мёртвый код

Доказательства — grep по всему репо (включая tests/, tools/, scripts/, CMakeLists.txt):

1. **PMSEPIBTX_LNS4..9 недостижимы нигде, кроме generic-диспатча.** Вне `solution/src/planner/msepibtx/`, `planner_dispatch.cpp`, `info.{hpp,cpp}` единственные упоминания — case-список в `planner_is_epibt_family` (shared_env_bridge.cpp:323-328) и строки в `scripts/benchmark.py:1059-1064` (список допустимых значений; не дефолт ни одного сценария). В BENCHMARK_BASELINES.md/wiki/loop_ideas НИ ОДНОГО результата LNS4/5/6/8/9; LNS7 — единственный результат отрицательный-катастрофический (improve_fulfill.md:90). Живые эксперименты остановились на LNS/LNS2(→LNS3)/LNS3.
2. **MSEPIBTX_LNS_ALLSTEPS** — нет собственного PlannerType (grep info.hpp), единственный потребитель PMSEPIBTX_LNS9 (pmsepibtx_lns9.cpp:3,45-53). Умирает вместе с LNS9.
3. **`LORR_PMSEPIBTX_SHARED_INIT`** — описан как «default 1» в solution/readme/improve_fulfill.md:391, но grep по solution/src/ + scripts/ даёт 0 вхождений: флаг НЕ реализован, док лжёт (идея D3 не имплементирована). Поправить док.
4. **`solution/readme/tooling/logging_levels.md:146` упоминает `PMSEPIBTX_TICK_LNS`** — такого типа/класса не существует (grep: 0 вхождений в src). Стейл-док.
5. Мелочь: msepibtx_lns2.cpp:416-418 — недостижимая ветка (см. Баги-8); в MSEPIBTX_TICK `plan_stats_` не-mutable в отличие от базы (msepibtx_tick.hpp:154 vs msepibtx.hpp:208 — расхождение форка, не бага).

НЕ мёртвое (проверено, оставить): TrafficCounter (bridge-вызов planner_dispatch.cpp:674-686 живой, гейт traffic_lambda); external step-API MSEPIBTX (reset_run_stats/prepare_step/run_build_phase/run_tail_phase) — внешние потребители только PMSEPIBTX_LNS7 и ALLSTEPS/9 → `clone_state_from`/`run_lns_phase`/`set_seed_for_lns` умирают вместе с ними, а prepare_step/run_*_phase использует сам solve(); msepibtx dyn_gg-блок — живой (память проекта: «W-plane НЕ dead-code», dynamic GG UNVERIFIED-пакет 2026-07-02).

## Перф

1. **PMSEPIBTX_LNS9: N-1 лишних полных конструкторов MSEPIBTX.** Все N солверов строятся полным ctor (smart_dist_dp O(N_robots × ops × depth) + init_seed_desires), после чего state потоков 1..N-1 затирается clone_state_from (pmsepibtx_lns9.cpp:47-54, 80-83). При threads=30 это ×30 стоимость init (~150-200ms/инстанс на fulfill по improve_fulfill.md:65). Если LNS9 оставлять — нужен лёгкий ctor для клонов.
2. **PMSEPIBTX_LNS7: 870MB memcpy/step** (clone_state_from_lns на каждый step × N потоков) — задокументированная причина −96.94% (improve_fulfill.md:131). Не чинить — удалить.
3. **MSEPIBTX_LNS_ALLSTEPS::rewind_to — O(map×horizon) на КАЖДУЮ итерацию LNS** (msepibtx_lns_allsteps.cpp:38-53, сам комментарий признаёт ~35K операций) + replay без `prepare_step` (95-104) → smart_dist_dp/robot_desires берутся от чужого step (repair после replay_forward использует устаревшие сортировки/оценки).
4. **prepare_step аллоцирует на каждый step × робота:** `std::vector<std::pair> sorted_desires` создаётся заново в цикле (msepibtx.cpp:848; tick.cpp:830) — при консолидации вынести в member-scratch. Микроскопично относительно поиска, но это горячий путь MSEPIBTX-solve.
5. **Виртуализация: статус-кво правильный.** Единственный virtual в горячем цикле — `on_step_after_build(step)` (msepibtx.hpp:268) — вызывается 1 раз на step (≤ min_plan_steps раз за solve), НЕ per-agent/per-op. build_impl/get_used/add_path — невиртуальные. Рефакторинг НЕ должен вводить виртуальные validate/add/remove_path в базу «MSEPIBTX vs MSEPIBTX_TICK» — модель резерваций различается именно в per-op цикле; если сливать форки, то через шаблонный параметр ReservationModel (CRTP), не через virtual. То же для TICK_DIJKSTRA/TICK_OPPOOL: общая база — только harness (solve-пассы, prev-state, Idea8/9), `try_plan_agent` — CRTP-хук.
6. PEPIBTX_LNS2 — hot и уже оптимален (atomic_ref, per-worker overlay, без полных копий таблиц); не трогать логику, только вынести env-петли (см. «Требования») без изменения дефолтов.

## Устаревшие комментарии / доки

1. **info.hpp:105-110 (PMSEPIBTX_LNS9):** «rewind cursor к k через run_anti_tail_phase» — функции `run_anti_tail_phase` не существует (grep: только этот коммент, info.hpp:108). Реально — `rewind_to` (полный сброс + re-add). Остаток бага из cleanup_audit (в pmsepibtx_lns9.hpp пофикшено PASS-3, в info.hpp — нет).
2. **info.hpp:101-104 (PMSEPIBTX_LNS8):** «строим гибридный desired_op[r][0] из top-2 потоков (per-robot выбор лучшего)» — код НЕ делает per-robot crossover: phase-2 потоки целиком стартуют с desires elite-потока `elite[t % elite_k]`, elite_k=min(4,threads) (pmsepibtx_lns8.cpp:169-183). Описание не соответствует реализации.
3. **msepibtx.hpp:147-153 + info.hpp:54-56:** «used_pos[pos][step], step ∈ [0, min_plan_steps)» / «размером min_plan_steps» — фактический второй размер `min_plan_steps + op_len` (msepibtx.cpp:682-687). Хвостовые shelf-брони живут за пределами min_plan_steps.
4. **msepibtx_tick.hpp:62-69:** «MSEPIBTX_TICK делает full remove + full add… hot-path оптимизация — TODO» устарел: run_tail_phase уже selective head-snip (tick.cpp:886-901 сам это говорит). Внутренние комменты файла противоречат друг другу.
5. **solution/readme/improve_fulfill.md:391** — `LORR_PMSEPIBTX_SHARED_INIT` «default 1» не существует в коде (см. Мёртвый код-3).
6. **solution/readme/tooling/logging_levels.md:146** — несуществующий `PMSEPIBTX_TICK_LNS`.
7. **pmsepibtx_lns.hpp:29-30:** «в отличие от EPIBTX_LNS, где smart_dist_dp / robot_desires могут быть пошарены» — сбивает: реальный шаринг есть у PEPIBTX_MICRO_LNS (pepibtx_micro_lns.cpp:81-98). Уточнить при консолидации.

## План рефакторинга (шаги)

Порядок — от безопасного к рискованному; каждый шаг компилируем сам по себе. Все файлы зоны в GLOB → удаления не требуют CMake-правок (опционально снять пустые GLOB-переменные CMakeLists.txt:209,213,214 при удалении каталогов целиком). Удаление PlannerType-значений требует синхронной правки: info.hpp (enum+комменты), info.cpp (обе таблицы строк ~83-84,129-130), planner_dispatch.cpp (адаптер+get_planner case), shared_env_bridge.cpp:295-356 (оба family-списка), scripts/benchmark.py:1046-1064 (список), solution/readme/README.md:131,160 и tooling/logging_levels.md:146.

1. **[low] Доки/комменты:** пофиксить info.hpp:101-110 (LNS8/LNS9), msepibtx.hpp:147-153, info.hpp:54-56, msepibtx_tick.hpp:62-69, improve_fulfill.md:391, logging_levels.md:146, pmsepibtx_lns.hpp:29-30.
2. **[low] Удалить мёртвые портфели: PMSEPIBTX_LNS4..9 + MSEPIBTX_LNS_ALLSTEPS** (14 файлов в msepibtx/), их адаптеры (planner_dispatch.cpp:1643-1701), case'ы get_planner (1770-1775), enum-значения + info.cpp-таблицы, случаи shared_env_bridge.cpp:323-328, строки benchmark.py:1059-1064. Вместе с ними умирают: баг WAIT-префикса (Баги-1), гонка any_timeout (Баги-6), перф-п.1-3, часть «flagged drift» (Баги-5). После удаления LNS7/LNS9 снять у MSEPIBTX/MSEPIBTX_LNS внешние хуки `clone_state_from(_lns)`/`run_lns_phase`/`set_seed_for_lns` (потребителей не останется). Git-история сохраняет код.
3. **[low] Удалить MSEPIBTX_TICK + MSEPIBTX_TICK_LNS** (4 файла): мёртвый отставший форк с открытым SIGSEGV. Тот же комплект правок диспатча/enum/бенч-списка. Если оркестратор решит оставить — альтернатива: слить в MSEPIBTX через шаблонный ReservationModel-параметр (дорого, replay-diff обязателен; не рекомендую для мёртвого варианта).
4. **[medium] Консолидация оставшихся портфелей в один класс.** PMSEPIBTX_LNS + PMSEPIBTX_LNS2 + PMSEPIBTX_LNS3_PORT → один `PmsepibtxPortfolio` (новый файл `msepibtx/pmsepibtx_portfolio.{hpp,cpp}`) с осью «состав потоков»: enum PortfolioMix { LNS, LNS3, MIXED } → env `LORR_PMSEPIBTX_MIX`; три PlannerType сохраняются и диспатчатся в один класс с разным mix (поведение байт-в-байт — seed-формулы на вариант сохранить дословно: `seed*(thr+1)+426136423`).
5. **[medium] Фикс гонки DeadlockForceState (Баги-2):** state — член солвера (или persistent-обёртки адаптера), не function-local static; в портфельных потоках дедлок-детект отключить (счётчик «тиков подряд» на N копиях за одно планирование семантически неверен). Файлы: msepibtx.{hpp,cpp} (1110-1164); deadlock_force_rotate.hpp не меняется. Для single-thread путей — байт-в-байт.
6. **[medium] Слить LNS2-механику в LNS3.** Общая post-solve destroy/repair машина (pick/tabu/repair_multi/rollback) → хелпер `MsepibtxPostLns` (новый hpp), параметризованный env-префиксом (LORR_LNS2_* / LORR_LNS3_* сохраняются). MSEPIBTX_LNS2 = MSEPIBTX + PostLns; MSEPIBTX_LNS3 = MSEPIBTX_LNS + PostLns. −~250 строк дублей.
7. **[medium] traffic_flow: устранить дубли и известную гонку.** (a) alignment/off-path → свободные функции над путём; TrafficFlow и TflowSnapshot зовут одно и то же (traffic_flow.cpp:686-783, epibtx_tflow_service.cpp:14-92). (b) Гонка off_path_cache_ — кэш из синглтона в солвер по образцу EPIBTX::tflow_off_path_cache_ (epibtx.cpp:1391); TrafficFlow::get_off_path_penalty становится чистой. Поведенческий риск только при λ>0 (default-off).
8. **[medium/high] TICK_DIJKSTRA/TICK_OPPOOL:** рекомендация — УДАЛИТЬ TICK_OPPOOL (производный эксперимент, ~2113 строк, отличие только try_plan_agent), TICK_DIJKSTRA оставить единственным представителем TICK-режима (есть readme/planners/tick_dijkstra.md; источник Idea 8/9), его inline-Idea-8 перевести на общий deadlock_force_rotate.hpp. Полная общая база `TickReservationPlannerBase` — только при живом интересе к TICK-режиму (по бенчам его нет), это самый дорогой рефакторинг зоны.
9. **[low] pepibtx/: только гигиена, БЕЗ переименований в этом PR.** PEPIBTX_LNS2 — живое ядро; переименование класса тянет tools/epibtx_replay.cpp:248,357 и 7 TU — отложить. Сделать: перенести ~15 getenv-лямбд (pepibtx_lns2.cpp:23-204) в config.hpp::PepibtxLns2Config по паттерну §3 refactoring_patterns.md (имена env и дефолты сохраняются; `st_construct` уже так сделан — образец). LORR_LNS2_*/LNS3_*-парсеры msepibtx — туда же при шаге 6.
10. **[low] TrafficCounter:** оставить синглтоном (write — single-thread в bridge; read() мутаций не делает — проверено traffic_counter.cpp:74-90). Переносить файл из msepibtx/ в traffic_flow/ только если msepibtx-каталог схлопывается (include-пути: msepibtx.cpp:11, planner_dispatch.cpp:55; GLOB подхватит).

Итог по «оставить/слить/удалить» (решение за оркестратором, здесь — доказательная рекомендация):
- **Оставить как класс/файлы (живое):** PEPIBTX_LNS2 (+типы PEPIBTX/PEPIBTX_LNS), PEPIBTX_MICRO_LNS (пока жив TICK-режим), MSEPIBTX, MSEPIBTX_LNS, traffic_flow/* (после п.7), TrafficCounter, TICK_DIJKSTRA (если TICK-ресёрч жив; иначе удалить оба tick_*).
- **Слить в параметризованный класс:** PMSEPIBTX_LNS/LNS2/LNS3_PORT → PmsepibtxPortfolio (п.4); MSEPIBTX_LNS2+LNS3 → общая PostLns-машина (п.6).
- **Удалить (мёртвые эксперименты, git хранит):** PMSEPIBTX_LNS4,5,6,7,8,9; MSEPIBTX_LNS_ALLSTEPS; MSEPIBTX_TICK; MSEPIBTX_TICK_LNS; TICK_OPPOOL.

## Требования к общим контрактам

1. **planner_dispatch.hpp (Planner):** зоне достаточно текущего контракта Request/Result/get_impl. Просьба к contracts-зоне: общий шаблон-адаптер `template<class SolverT, class SolvePolicy> class SimpleSolverPlanner final : public Planner` — 14 MSEPIBTX*/PMSEPIBTX*-адаптеров сожмутся в typedef'ы; ctor-сигнатура линейки унифицирована: `(Robots&, TimePoint, const vector<uint32_t>&, uint32_t min_plan_steps)` + `solve()` либо `solve(uint64_t seed)`.
2. **environment/info.hpp:** удаление enum-значений PMSEPIBTX_LNS4..9, MSEPIBTX_TICK, MSEPIBTX_TICK_LNS, TICK_OPPOOL — синхронно с info.cpp-таблицами (enum — uint8_t, наружу сериализуется только строками → безопасно). Если params-зона делает X-macro/таблицу осей — family-предикаты (`planner_is_epibt_family`, `planner_is_msepibtx_family`, shared_env_bridge.cpp:295-356) генерировать из того же описателя, чтобы дрейф типа Баги-5 стал невозможен.
3. **utils/config.hpp:** новые runtime-поля (дефолты не меняются): `pepibtx_lns2.*` для 15 env-петель pepibtx_lns2.cpp:23-204 (lns_strict_consider, lns_priority_gate, lns_selector+explore_period, lns_followup, construct_wait_retry, construct_score_eps, lns_anneal_tol, mt_cluster_{prob_inv,radius,k}, stats, verify, min_budget_ms); `msepibtx.lns2_*`/`lns3_*` (pick/seed/K) вместо прямых getenv; ось `LORR_PMSEPIBTX_MIX` для консолидированного портфеля. Имена env сохранить.
4. **executor.hpp / executor-зона:** run_micro_solver-switch (executor_dispatch.cpp:896-1133) — второй диспатч; после удалений в нём остаются явные case только для EPIBTX_MICRO/PEPIBTX_MICRO_LNS/EPIBTX_TICK(_MICRO)/TICK_DIJKSTRA. Убирать его в пользу Planner-иерархии стоит ТОЛЬКО если executor-зона добавит per-tick контракт (prev-desires/sim_tick в Request); иначе оставить — у per-tick планеров реально другой вход (g_micro_prev_*, set_sim_tick).
5. **Перф-инвариант для имплементеров:** запрещено делать validate_path/get_used/add_path/remove_path/build_impl виртуальными; слияние вариантов резервационной модели — только CRTP/шаблон; виртуальность остаётся на границах on_step_after_build (раз в step) и Planner::get_impl (раз в тик).
