# PEPIBTX — prior-art + известные негативы

Линза B: harvest существующей параллельной инфры для EPIBT-семейства + каталог
известных негативов, чтобы PEPIBTX (параллельный **plain EPIBTX**, не LNS) не
изобретал велосипед. Всё привязано к коду (file:line), читал тело функций.

ЦЕЛЬ напоминание: метрика = `numTaskFinished`; 96 ядер; eval RAM ≤128GB; per-tick
budget ~250..5000ms; новый PlannerType ОБЯЗАН быть в `planner_is_epibt_family()`
(`src/bridge/shared_env_bridge.cpp:293`) иначе 0 finished; reversible/default-off;
MT не порождает невалидные планы; НЕ warm-start между тиками, НЕ map-гибрид.

---

## Существующие параллельные варианты (таблица: файл → модель параллелизма → статус)

Две принципиально разные модели параллелизма уже есть в репо:
**(A) best-of-N portfolio** — N независимых полных solve, лучший по score;
**(B) shared-state MT** — один общий state, K воркеров оптимистично его улучшают.
Плюс **(C) decomposition** — разбить агентов и решать компоненты независимо.

| Файл | PlannerType | Модель параллелизма | Статус по журналу/коду |
|---|---|---|---|
| `src/planner/pepibtx/pepibtx_lns2.cpp` (715) + `.hpp` (194) | `PEPIBTX_LNS2` | **(B) shared-main MT**: master `EPIBTX::solve()` строит baseline, затем K (≤32) воркеров оптимистично-конкурентно улучшают ОДИН общий `used_pos/used_edge/desires/cur_score` через thread-local `ChainOverlay` + claim-CAS + commit-mutex. **Полных копий state НЕТ** — это и был фикс OOM на iron. | Действующий тип. На fulfill-A snapshot **+4.66%** vs single-LNS, на fulfill-B **−0.21%** (в ноль/чуть хуже). Уважает adaptive budget (`min_worker_budget_ms`, default 5ms). |
| `src/planner/pepibtx/pepibtx_lns.cpp` (347) + `pepibtx_lns_decomp.cpp` (133) | `PEPIBTX_LNS` | **(A) portfolio** (3 sub-режима, default mode=2 = N независимых полных `EPIBTX_LNS::solve(seed)`, каждый строит СВОЙ `smart_dist_dp`, best-of-N) **+ (C) decomp** (env `LORR_STRAPLE_PEPIBTX_LNS_DECOMP`, default-off): conflict-graph по Manhattan ≤ depth+margin, UnionFind, каждый компонент в свой поток. | Действующий **флагман-кандидат** (submission #45 ставил его дефолтом). Snapshot one-step: best-of-16 **+13.9% A / +3.0% B** (лучший). Lifelong throughput (#45): **9.249 ХУЖЕ single LNS 9.526** — см. конфликт ниже. |
| `src/planner/pepibtx/pepibtx_micro_lns.cpp` (180) | `PEPIBTX_MICRO_LNS` | **(A) portfolio с shared master-dp**: master `EPIBTX_MICRO::EPIBTX::solve()` (~50% budget) → N воркеров `clone_state_from(master)` + только `parallel_solve` LNS на оставшиеся ~50%, шарят `smart_dist_dp`/`robot_desires` от master. Master result = baseline-guarantee в pool. | Per-tick (micro) режим. Inheritance в portfolio **не работает** (v8 −6.5/−7.3%, default `LORR_MICRO_INHERIT_PARALLEL=0`). |
| `src/planner/epibt/pepibt_lns.cpp` (71) | `PEPIBT_LNS` | **(A) portfolio, простейший**: master `EPIBT_LNS::EPIBT::solve()` (baseline в pool[0]), затем `config.threads` воркеров в `while(get_now()<end_time)` копируют robots + `parallel_solve(rnd)`, best-of по score. Shared dp не делает — каждый full clone. | Самый старый/чистый референс модели (A). EPIBT (не EPIBTX). |
| `src/planner/msepibtx/pmsepibtx_lns8.cpp` (204) | `PMSEPIBTX_LNS8` | **(A) two-phase portfolio**: phase1 60% budget — все потоки с baseline; elite top-K=min(4,threads); phase2 40% — поток t стартует с `elite[t % K]`. `pick_k_for_thread` варьирует neighborhood K=2/3/1. | Один из 9 P-MSEPIBTX вариантов (LNS2..LNS9 = разные portfolio-стратегии: crossover, migration, iterated-descent, heterogeneous). multi-step семейство, не plain-EPIBTX. |
| `src/planner/msepibtx/pmsepibtx_lns.cpp` (+ LNS2..9) | `PMSEPIBTX_LNS[2..9]` | **(A) portfolio** разных вкусов поверх MSEPIBTX_LNS3 | #12/#19: portfolio из 8 потоков; был флагманом (#19 NEW LEADER), но **iron=0** (timeout/assert на 10K агентов) — стабильный паттерн всего MSEPIBTX-семейства. |

Историческая сноска: тип **`EPIBTX_LNS_MT`** в текущем дереве **НЕ существует** как
PlannerType (греп `EPIBTX_LNS_MT` по `src/`/`inc/` пуст; в `enum class PlannerType`
в `src/environment/info.hpp:23` его нет). Memory `project_epibtx_lns_mt_*` описывают
**прежнее имя** того, что теперь живёт как `PEPIBTX_LNS2::solve_mt()` (shared-main MT).
Краш-урок ниже всё равно актуален.

---

## Переиспользуемая инфра (пул / sync / decomp-утилиты с file:line)

### Пул потоков — `launch_threads` (`src/utils/tools.hpp:12-27`)
Единственный примитив параллелизма во всём проекте. Шаблон:
`launch_threads(N, [&](uint32_t thr){ ... })`. **НЕ пул** в смысле persistent —
каждый вызов `std::thread`×N + join (fork-join). `N==0` → выполняется в вызывающем
потоке как «поток 0» (для single-thread пути без spawn). Все варианты A/B/C выше
строятся поверх него. Берёт ровно N, спавнит N, джойнит N — никакой work-stealing.
Число потоков обычно `get_config().threads` (default **8** в одном kDefaults
`config.hpp:1910`, **30** в другом `config.hpp:2454` — есть две `.threads`-инициализации,
проверять фактический активный config; на eval приходит из `--threads`).

### Shared-state MT инфра (модель B) — всё в `PEPIBTX_LNS2`, готово к переиспользованию
Это самый ценный harvest для PEPIBTX. Компоненты (`pepibtx_lns2.hpp` + `.cpp`):

- **`ChainOverlay`** (`hpp:59-92`, `cpp:80-129`): thread-local copy-on-touch оверлей
  над общими таблицами. `touch(key, base_loader)` лениво пинит base-значение слота
  при первом касании, мутации только в оверлей; `kCapacity=8192` open-addressing,
  `kMaxTouched=6144`, `overflowed()` → цепочка выбрасывается. ~192KB/worker.
  **Ключ слота** упакован: `make_slot_key(kind, linear_index)` (`cpp:66`), kind ∈
  {Pos=0, Edge=1, Desires=2}. Это и есть механизм «исследуй на копии, не трогая
  общий state».
- **Claim-протокол** (`cpp:333-358`): `agent_claims_[r]` массив `std::atomic<uint32_t>`,
  CAS FREE→worker_id (`try_claim_agent`, acquire), release = store(FREE, release).
  Только try-claim, без ожиданий → deadlock невозможен. Захват растёт по push-chain.
- **Commit под mutex** (`commit_chain`, `cpp:471-505`): `std::lock_guard<commit_mutex_>`,
  валидация «base ещё в общей таблице» для каждого touched-слота (vacant мог занять
  сосед), затем atomic-store оверлея + `cur_score += delta`. Провал валидации →
  откат всей цепочки.
- **Atomic доступ к общим C-массивам**: `std::atomic_ref<uint32_t>(shared_used_pos_[i])`
  с `memory_order_relaxed` (`cpp:131-139`, 491-500). Общие указатели подставляются в
  `solve_mt` (`cpp:654-658`): `used_pos.data()` / `.cols()` и т.п.
- **Per-worker контекст** (`WorkerContext`, `hpp:94-114`): visited-массивы O(N),
  свой `Randomizer`, счётчики. `ensure_worker_infra` (`cpp:526-565`) переиспользует
  контексты между тиками (reset, не re-alloc).
- **Budget-гейт воркеров** (`cpp:644-651`): если `remaining_ms < min_worker_budget_ms()`
  (env `LORR_PEPIBTX_LNS2_MIN_BUDGET_MS`, default 5) — воркеры скипаются (спавн на
  крохах не окупается). **Прямо релевантно** PEPIBTX: master EPIBTX дешевле LNS, после
  него остаётся БОЛЬШЕ budget → воркеры почти всегда активны.
- **`verify_consistency()`** (`cpp:567-607`, env `LORR_PEPIBTX_LNS2_VERIFY`): после join
  single-thread проверяет, что committed-план feasible (`used_pos[path]==r`). Готовый
  гард «MT не родил невалидный план» — обязателен по ограничению задачи.
- **Reservation-mode гард** (`cpp:615`): `reservation_mode==1` (per-tick) → fallback на
  single `EPIBTX_LNS::solve` (линеаризация `used_pos_cols_=depth` несовместима с
  per-tick расширением колонок). PEPIBTX должен учесть тот же конфликт, если будет
  трогать tick-резервацию.

  **ВАЖНО для PEPIBTX-not-LNS:** вся эта MT-инфра построена вокруг **push-chain LNS**
  (`try_build_chain` = зеркало `EPIBTX_LNS::try_build`, рекурсивная цепочка вытеснений
  с consider-по-дельте). Plain EPIBTX — это `EPIBTX::solve()`, ОДИН greedy-проход
  построения desires без LNS-цепочек вытеснения. То есть `ChainOverlay`/claim/commit
  заточены под *улучшение готового* решения N агентов малыми ходами, а не под
  *первичное построение*. Переиспользовать имеет смысл sync-слой (atomic_ref доступ,
  claim, commit-валидация, verify, budget-гейт), но саму «единицу параллельной работы»
  для plain-EPIBTX надо переосмыслить (см. уроки).

### Decomposition-утилиты (модель C) — `pepibtx_lns_decomp.{hpp,cpp}`
- `build_components(robots, threshold)` (`cpp:85-120`): UnionFind по Manhattan-близости
  ≤ threshold, disable-агенты пропускаются, метит `comp_id`. O(N²) по парам (не O(N) —
  на больших N дорого; для iron 10K это 10⁸ пар).
- `conflict_threshold(depth)` = `depth + env_decomp_margin` (default margin 2) — два
  агента в одном компоненте, если могут конфликтовать в пределах горизонта.
- `run_decomp` (`pepibtx_lns.cpp:134-203`): компонент `comp_idx` решается потоком
  `comp_idx % threads`, локальные robots/seed, `EPIBTX::solve()` + `parallel_solve` LNS.
- **Fallback-граничные** (`pepibtx_lns.cpp:318`): `num_components<=1` (плотная карта,
  один компонент) ИЛИ `==robots.size()` (все singleton, бывает при tick=0
  is_disable=true) → откат на portfolio. На dense/fulfill почти всегда 1 компонент →
  decomp вырождается. **Decomp выгоден только на разреженных** картах.

### Persistent-обвязка (reuse между тиками) — `planner_dispatch.cpp`
- `epibtx_persistent_round` (`cpp:855-980`): ОДИН код для EPIBTX / EPIBTX_LNS /
  PEPIBTX_LNS(single) / PEPIBTX_LNS2 — reuse солвера через `clear()` (без re-alloc),
  warm-start (op_inherit), затем per-type ветка: `PEPIBTX_LNS2 → solve_mt()`,
  `EPIBTX → EPIBTX::solve()` × multi-pass. Хранит persistent state (`EpibtxPersistentState`,
  `cpp:841-847`) с `std::unique_ptr<PEPIBTX_LNS2> solver` (over-capable база). **Новый
  PEPIBTX подключается сюда добавлением case** в switch (`cpp:889`) + в dispatch
  (`cpp:1408`, 1750) + в `planner_is_epibt_family`.
- `EpibtxSnapshotGuard` (`cpp:819-837`) + `epibtx_snapshot_dump` — оффлайн-стенд
  `tools/epibtx_replay` (snapshot-bench) для дешёвой one-step оценки без lifelong.

---

## Что пробовали и провалилось + КОРЕНЬ

### 1. Портфель best-of-N ХУЖЕ single (на throughput) — submission #45, дилюция compute
**Факт (подтверждён `readme/problem/submission/45-pepibtx-lns-portfolio.md`):** смена
флагмана `EPIBTX_LNS → PEPIBTX_LNS` (best-of-N, N=config.threads инстансов) дала
**total 9.249 vs single-LNS 9.526** (#41) — хуже. Покартно просели: **fulfill-C 8306
vs 13188** (single!), rand-A 10896 vs 11860, iron 76935 vs 79461.

**КОРЕНЬ — дилюция compute (механизм):** best-of-N запускает N полных независимых
`EPIBTX_LNS::solve(seed)` (`pepibtx_lns.cpp:65-97`, mode=2 ветка), каждый строит СВОЙ
`smart_dist_dp` (3-арг ctor, `cpp:75`) и крутит LNS до общего `end_time`. На 96 ядрах
N инстансов идут *одновременно* (wall-clock тот же), НО каждый инстанс получает тот же
per-tick budget по wall-clock — значит каждый делает столько же LNS-итераций, сколько
single. Дилюции по времени тут **нет** на параллельной машине… **кроме случая когда
N инстансов > ядер или конкурируют за память/кэш**: на больших N (fulfill 2500-10000
агентов, iron 10K) N полных копий robots+dp+used-таблиц забивают RAM/LLC, каждый
инстанс тормозит → меньше итераций → per-instance качество падает, и «лучший из N»
(все одинаково деградировавшие) не компенсирует single, который один владеет кэшем.
Best-of-N выигрывает разнообразием только когда инстансы НЕ голодают по ресурсам
(малые карты), и проигрывает на больших, где ресурс — бутылочное горло. Именно поэтому
просели крупные (fulfill-C/iron), а малые room/maze даже дали ★ best.

**ВАЖНЫЙ КОНФЛИКТ ДАННЫХ (читать оба источника):** snapshot one-step стенд
(`fulfill_snapshot_replay.md`, метрика = одношаговый EPIBTX-score, НЕ finished) даёт
**ПРОТИВОПОЛОЖНЫЙ** вердикт: PEPIBTX_LNS best-of-16 **+13.9% A / +3.0% B** vs single,
и **portfolio > shared-main MT** (PEPIBTX_LNS2 +4.7% A / −0.2% B). Источник
расхождения явно назван в самом note: **«одношаговый score геймабелен (sacrificial-ходы)
и не строго монотонен с numTaskFinished»**. То есть портфель находит план с лучшим
*мгновенным* objective, но этот план хуже *по throughput* (накапливает sacrificial-ходы,
которые one-step метрика поощряет, а lifelong наказывает). **Урок: для PEPIBTX верить
ТОЛЬКО lifelong-finished, snapshot — лишь дешёвый фильтр, его «+13.9%» обманчив.**

### 2. MT-краш на fulfill-B — SIGSEGV через adaptive-budget gate (НЕ OOM, НЕ невалидный план)
**Факт (подтверждён memory `project_epibtx_lns_mt_crash_fulfill.md`, фикс верифицирован
2026-06-16):** прежний `EPIBTX_LNS_MT` (= нынешний `PEPIBTX_LNS2::solve_mt` shared-main MT)
падал SIGSEGV на fulfill-B real-sim (~tick 6665), бэктрейс
`Simulator::record_planned_movements → std::list::_M_hook`.

**КОРЕНЬ (НЕ то, что кажется):**
- **НЕ OOM** (mem 19/128GB), **НЕ невалидный план** (`verify_consistency`:
  pos/edge_mismatch=0 на 200 снапшотах — `solve_mt` здоров).
- Это **переполнение буфера `chunked_planner_movements[agent]`** (рассчитан на
  ~simulation_time записей). Механизм: симулятор не спит → STEP-worker блокируется в
  `wait_until` на ~весь worker-бюджет на каждом boundary. Если блок > `action_time`
  (100ms), `Simulator::move` штампует dead-tick `record_planned_movements` для ВСЕХ
  агентов каждый лишний тик → буфер переполняется → segfault.
- **Корневой gate:** `async_step_lns_enabled_here()` (`executor_dispatch.cpp`,
  историч. :2154) перечислял EPIBTX_LNS и PEPIBTX_LNS, но **НЕ MT-тип** → для MT
  adaptive-контроллер бюджета не включался → бюджет = cap (~280ms) → consume-блок
  280ms > 100ms → dead-tick'и → overflow. **ФИКС = добавить MT-тип в gate** (1 строка),
  чтобы adaptive держал блок ≤ move-budget. Верифицировано: MT=34732 ≈ EPIBTX_LNS=34789
  (−0.16% шум), дошёл до 10k без краша.

**Урок прямой:** любой новый STEP-интегрированный планер (включая PEPIBTX) ОБЯЗАН быть
в `async_step_lns_enabled_here()` gate, иначе adaptive-budget off → блок > action_time →
dead-tick overflow → SIGSEGV. Это не про корректность плана — про то, что планер должен
УЛОЖИТЬСЯ в move-budget. Тот же класс бага, что фикс PEPIBTX_LNS gate-исключения.

### 3. Прочие портфельные негативы (контекст, чтоб не повторять)
- **PMSEPIBTX_LNS iron=0** (#12, #19): portfolio из 8 потоков MSEPIBTX_LNS — стабильно
  timeout/assert на 10K агентов. Весь MSEPIBTX-portfolio так. Iron — навигационно
  лимитированная карта, не assignment.
- **PEPIBTX_MICRO_LNS inheritance**: v5 (inheritance ДО LNS) −11%, v8 (после LNS) −6.5/−7.3%,
  destroy_rebuild+diverse −5.3%, master double-solve −6%, v6 asym 70/30 −8.4%, v7 LNS-в-master
  −6.8% (полный chronology — memory `project_micro_planner_state.md`). Practically всё, что
  усложняет portfolio сверх «master baseline + plain parallel_solve», регрессирует.
- **EPIBTX_LNS_MT v5** (откат, memory `project_epibtx_lns_mt_state.md`): double-pass master
  (второй solve мгновенно выходит, 0 профита) + `min_budget=300ms` (remaining после master
  ~0-30ms < 300 → воркеры НИКОГДА не активны) → simple −36%, dense −16%. **Урок: time-based
  worker-threshold гасит воркеров везде; нынешний default `min_budget=5ms` — правильный.**

---

## Уроки для PEPIBTX (что НЕ повторять, что взять)

**ЧТО ВЗЯТЬ (готовая инфра):**
1. **`launch_threads`** (`tools.hpp:12`) — единственный примитив; fork-join, `config.threads`.
2. **Shared-state MT sync-слой из `PEPIBTX_LNS2`**: `atomic_ref`-доступ к общим
   `used_pos/used_edge`, claim-CAS (`agent_claims_`), commit-mutex + base-валидация,
   `verify_consistency()` (обязательный гард «не родить невалидный план»), budget-гейт
   воркеров (`min_worker_budget_ms`). Это самая дорогая часть, уже отлажена и iron-safe
   (нет полных копий state).
3. **Persistent-обвязка** `epibtx_persistent_round` (`planner_dispatch.cpp:855`) — reuse
   солвера + snapshot-стенд для дешёвой one-step проверки.
4. **`PEPIBTX_LNS2` как over-capable база** уже умеет `EPIBTX::solve()` (master) — для
   PEPIBTX можно стартовать с её master-фазы и не дублировать boilerplate.

**ЧТО НЕ ПОВТОРЯТЬ:**
1. **Не верить snapshot one-step score** для portfolio-решений — он гeймабелен
   sacrificial-ходами и дал +13.9% там, где lifelong дал −3% (#45). Решать только по
   `numTaskFinished` lifelong.
2. **Best-of-N portfolio не масштабируется на большие карты** (fulfill/iron): N полных
   копий robots+dp голодают по RAM/LLC → per-instance деградация → ХУЖЕ single. Для plain
   EPIBTX (дёшев, не budget-bound — фикс. проходы) portfolio тем более сомнителен: single
   EPIBTX уже не упирается в budget (~206ms на fulfill-A vs 422ms LNS), лишние N копий не
   добавят качества, только съедят кэш. **Сильный аргумент в пользу модели B (shared-state),
   а не A (portfolio), для PEPIBTX.**
3. **Обязательно добавить новый тип в `async_step_lns_enabled_here()` gate** (иначе
   dead-tick overflow → SIGSEGV на длинных warehouse-сценариях, см. негатив #2) И в
   `planner_is_epibt_family()` (`shared_env_bridge.cpp:293`, иначе 0 finished).
4. **Не time-based worker-threshold** (v5 −36%) — гасит воркеров везде. `min_budget=5ms` ок.
5. **Decomp (модель C) вырождается на dense/fulfill** (1 компонент → fallback) + `build_components`
   O(N²) дорог на iron 10K. Полезен только на разреженных; для флагмана «один планер на все
   карты» — слабый кандидат (map-зависимый выигрыш ≈ запрещённый map-гибрид по сути).
6. **Plain EPIBTX не имеет push-chain LNS** — `ChainOverlay`/claim заточены под *улучшение*
   решения вытеснениями, не под *первичный greedy-проход*. Чтобы распараллелить именно
   построение desires plain-EPIBTX, нужна другая единица работы (напр. параллельный greedy
   по непересекающимся регионам / спекулятивное построение с conflict-detection), а sync-слой
   B переиспользовать как защиту от гонок за слоты.

**Ключевой стратегический вывод:** для PEPIBTX (plain, не LNS) модель **B (shared-state MT)**
предпочтительнее A (portfolio), потому что (а) plain EPIBTX дёшев и не budget-bound — portfolio
не купит качество, (б) shared-state не делает N копий → iron-safe по RAM, (в) sync-слой уже
готов в `PEPIBTX_LNS2`. Но «единица параллельной работы» для greedy-построения — открытый
вопрос (push-chain тут не подходит).
