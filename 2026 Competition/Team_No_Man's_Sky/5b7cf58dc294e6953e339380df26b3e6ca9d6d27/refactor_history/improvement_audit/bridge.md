# Improvement audit — область `bridge` (`solution/src/bridge/`)

Ревью на СУТЬ (баги / корректность / perf / фичи / риски), НЕ стиль и не dead-code
(их покрыл `refactor_history/refactor_audit/bridge.md`). Каждая находка
верифицирована по коду: открыто тело функции, прослежены вызовы (греп по
`solution/src`, `inc/`), сверены типы (`State`, `Task`, `Position`, `HeuristicMatrix::get`,
`Graph::get_node`, `Map`), учтён release-режим сборки.

Файлы прочитаны целиком: `shared_env_bridge.{hpp,cpp}`, `shared_env_bridge_internal.hpp`,
`bridge_state_convert.cpp`, `bridge_action_convert.cpp`, `bridge_logging.cpp`,
`signal_backtrace.{hpp,cpp}`.

> **КЛЮЧЕВОЙ КОНТЕКСТ (определяет severity большинства находок).** Submission/eval
> собирается с `ENABLE_ASSERT` выкл → `ASSERT(...)` и `FAILED_ASSERT(...)`
> разворачиваются в `(false)` (полный no-op, `utils/assert.hpp:19-23`). Значит ВСЕ
> защитные `ASSERT` в `fill_robots_from_roll`, в `HeuristicMatrix::get`, в
> `Graph::get_node` на eval-сборке ОТСУТСТВУЮТ. Любой путь, который в debug «упал бы
> по ASSERT», на eval молча продолжает с garbage/OOB. Это переводит часть
> «assert защищает» в реальные latent-баги (хедж: для срабатывания нужен
> невалидный вход, который сервер-генератор задач обычно не даёт — отсюда low/medium,
> а не high).

---

## BUG / CORRECTNESS

### [correctness, medium] Несимметричная валидация цели в priority-цепочке `fill_robots_from_roll`: `tg` (следующий waypoint) НЕ проверяется перед `get_hm().get(node, tg)`
- **File:** `solution/src/bridge/bridge_state_convert.cpp:213-223`
- **Что:** при расчёте `robot.priority` цикл считает `d += get_hm().get(get_graph().get_node(ps), tg)`,
  где `s = t.locations[j]+1` (источник сегмента) проверяется через `Position ps(s,0); if (!ps.is_valid()) continue;`
  (строки 217-219), а вот **`tg = t.locations[j+1]+1` (цель сегмента) НЕ валидируется** —
  передаётся прямо в `get_hm().get(..., tg)`.
- **Why (по коду):** `HeuristicMatrix::get(source_node, target_pos)` (heuristic_matrix.hpp:266-307):
  для Precomputed читает `pos_to_row_[target_pos]`, для Lazy — то же. ASSERT
  `target_pos && target_pos < matrix_size_` (строки 274/282) на eval **стрипнут**.
  Если `tg` — клетка-стена: `pos_to_row_[tg]==0` → читается «фиктивная» нулевая строка →
  мусорный вклад в priority (не креш). Если `tg >= matrix_size_` (out-of-bounds) или
  `tg==0` (т.е. `t.locations[j+1]==-1`) → `pos_to_row_[tg]` это **OOB-чтение**, UB.
  Источник `s` от этого защищён (`is_valid()`), цель `tg` — нет. Дополнительно: `tg==0`
  невозможно отбраковать здесь, т.к. проверки на `locations[j+1]>=0` нет (а `Task.locations`
  — `vector<int>`, sentinel `-1` встречается в `get_next_loc`, Tasks.h:26).
- **При каком входе:** задача с waypoint'ом вне карты / на препятствии / `-1` в середине
  последовательности. На штатном eval-сервере waypoint'ы — валидные free-клетки, поэтому
  на практике не стреляет (хедж — отсюда medium, не high); но это единственная асимметрия:
  соседний цикл построения `targets_seq` (строки 197-211) КАЖДЫЙ waypoint валидирует
  (`wp<0 || >=map.size() || map[wp]!=0 → continue`), а priority-цикл — нет.
- **Suggestion:** в priority-цикле добавить такую же валидацию `tg` перед `get`:
  пропускать сегмент, если `t.locations[j+1] < 0`, либо `tg==0 || tg>=map.size() ||
  map[tg]!=0`. Или переиспользовать уже отфильтрованный `targets_seq` (он валиден) для
  расчёта priority вместо второго прохода по сырым `t.locations`. Заодно устранит
  double-walk по locations.

### [correctness, low] `clamp_cell_index` зажимает индекс, но НЕ избегает препятствия → агент может получить `node==0`, дальше EPIBT индексит граф нулевым узлом (assert стрипнут)
- **File:** `solution/src/bridge/bridge_state_convert.cpp:155-169` (+ `clamp_cell_index` :100-122)
- **Что:** `clamp_cell_index` делает `std::clamp(loc, 0, cap-1)` — гарантирует только
  in-bounds, НЕ free-cell. Дальше `robot.node = get_graph().get_node(robot.pos)`; для
  клетки-стены `Graph::get_node` (graph.cpp:174-180) вернёт `pos_to_node[pos][dir]` = 0
  (NONE), т.к. `pos.is_valid()`-ASSERT стрипнут.
- **Why (по коду):** строки 157 (`ASSERT map[cell]==0`) и 169 (`ASSERT robot.node!=0`) на
  eval = no-op. `assert_epibt_robots_graph_ok` (bridge_action_convert.cpp:83-87) — тоже
  ASSERT, тоже стрипнут. Робот с `node=0` уходит в EPIBT; `Graph::get_to_node(0, action)`
  (graph.cpp:188-191) с `ASSERT(0<node)` стрипнутым читает `to_node[0][action]` — формально
  в пределах массива (узел 0 существует), но семантически мусор → агент «телепортируется»/
  планирует от неверного узла.
- **При каком входе:** агент на клетке-препятствии (рассинхрон sim ↔ карта) ЛИБО
  `st.location` сильно OOB (clamp в `cap-1` — угловая клетка, может оказаться стеной).
  В норме симулятор такого не даёт → low. Но clamp здесь выступает «глушилкой», которая
  превращает явный краш (debug) в тихий мусор (release).
- **Suggestion:** при клампе/невалидной/obstacle-клетке — не просто bound index, а
  fallback на ближайшую free-клетку или на предыдущую валидную позицию агента; либо
  оставить агента в WAIT (target=self) и НЕ строить для него операции. Минимум — заменить
  стрипаемый `ASSERT(map[cell]==0)` на runtime-проверку с безопасной деградацией (как уже
  сделано в priority/targets-цикле через `continue`).

### [risk, low] `apply_step_sync_test_mode_gate` / `ensure_test_type_initialized` мутируют глобальный config (`set_planner_mode`) и `get_test_type()` без синхронизации
- **File:** `solution/src/bridge/shared_env_bridge.cpp:175-198` (gate),
  `:598-639` (`ensure_test_type_initialized`), `set_planner_mode` — `utils/config.cpp:447-449`
- **Что:** `set_planner_mode(SYNC_STEP)` пишет `mutable_config_instance().planner.mode`.
  Вызывается из `ensure_test_type_initialized`, который дёргается из `use_straple_planner(env)`,
  `use_straple_scheduler(env)` и `init_from_shared_env`. Идемпотентность держится на
  не-атомарном чтении/записи глобала `get_test_type()`.
- **Why (по коду):** в LoRR-харнессе `MAPFPlanner::initialize` и `TaskScheduler::initialize`
  — разные точки входа; если они инициализируются на разных потоках конкурентно, два потока
  могут одновременно увидеть `get_test_type()==UNDEFINED`, оба пройти gate, один писать
  `planner.mode` пока другой его читает в `plan_paths_impl`/executor. Гонка на enum —
  benign на x86 (выровненная запись), но формально UB и может задвоить cerr-баннер.
- **При каком входе:** только если harness реально стартует planner/scheduler-init
  параллельно (обычно последовательно → low). 
- **Suggestion:** защитить первую инициализацию `std::once_flag` / `std::call_once` (как уже
  сделано для `init_called` в `init_from_shared_env:577`), либо явно задокументировать
  single-thread-init контракт. `set_planner_mode` после старта планирования вообще опасен —
  он меняет режим «под ногами» у уже работающего executor'а.

### [risk, low] `EnvTaskRestorer` временно мутирует общий `exec_env` (move-out полей) — окно несогласованного состояния + потеря данных при исключении до конструирования restorer'а
- **File:** `solution/src/executor/executor_dispatch.cpp:3190-3231` (вызывает `bridge::fill_robots_from_roll`)
- **Что:** чтобы `fill_robots_from_roll` увидел task-данные (на executor-side `exec_env`
  они пусты), код `std::move`-ит `env->{goal_locations,curr_task_schedule,task_pool}` в
  локальные `saved_*`, кладёт туда копии из `bridge::TaskDataCache`, читает, и RAII-restorer
  возвращает назад. `fill_robots_from_roll` определён в bridge — поэтому это в зоне ревью
  bridge-контракта.
- **Why (по коду):** (1) между снятием lock (3206) и конструированием `EnvTaskRestorer`
  (3225) есть строки 3207-3227; если там бросит (маловероятно — только move'ы и `return`),
  оригиналы (в `saved_*`) уничтожатся при размотке, а `env` останется с cache-данными
  навсегда. (2) Восстановление полей — три отдельных move в `~EnvTaskRestorer`; если любой
  потребитель `exec_env` (другой исполнительный путь, коллектор heatmap) читает эти поля,
  пока они moved-out (пустые), увидит несогласованный снимок. Подтверждено, что worker
  получает `Robots` по value и `exec_env` не трогает (3245-3248), но другие executor-пути
  на том же потоке — под вопросом.
- **При каком входе:** конкурентный доступ к `exec_env->task_pool` во время окна swap.
  На одном executor-потоке безопасно (sequential), отсюда low; но конструкция хрупкая.
- **Suggestion:** не мутировать общий `env`. Дать `fill_robots_from_roll` перегрузку,
  принимающую task-данные явным аргументом (`const TaskDataCache&` или три `const&`-вектора),
  вместо чтения из `env`. Это уберёт и swap-окно, и зависимость bridge-хелпера от того,
  что вызывающий «подкрутил» поля env.

---

## PERF

### [perf, medium] `temp_grid_from_shared_env`: запись `.map`-файла на диск + чтение обратно НА КАЖДЫЙ plan-call (DEFAULT-mode и TFOG/causal планеры)
- **File:** `solution/src/bridge/bridge_action_convert.cpp:54-81` (определение),
  call-sites `solution/src/planner/planner_dispatch.cpp:248, 498, 593`
- **Что:** функция формирует временный путь (`std::mt19937` от `random_device`),
  пишет в него `std::ofstream` ВСЮ карту построчно (`rows×cols` символов), затем
  `Grid grid(path_str)` парсит файл с диска, и файл удаляется. Это полный disk round-trip
  на построение объекта `Grid`, который потом скармливается `ActionModelWithRotate`.
- **Why (по коду):** `plan_paths_epibt_family` (planner_dispatch.cpp:593) зовёт её на
  каждый planning-cycle EPIBT-семейства в **DEFAULT-режиме**. Карта статична весь прогон —
  файл идентичен от тика к тику. Для крупных карт (iron 1800×1912 ≈ 3.4M симв., fulfill
  ~70k) это десятки/сотни КБ I/O + повторный парсинг + аллокации `Grid` каждый тик.
  Смягчающий факт: флагман работает в STEP-режиме, где `plan_paths_impl` рано выходит
  (planner_dispatch.cpp:1204-1207) и эта ветка НЕ исполняется — реальный планинг идёт в
  executor, который temp-grid НЕ строит (грепнул executor_dispatch.cpp — ни одного
  `temp_grid_from_shared_env`). Отсюда medium: бьёт DEFAULT-mode прогоны (combined-track
  бенчи, TFOG/causal сравнения), не основной eval-путь.
- **Suggestion:** построить `Grid` / `ActionModelWithRotate` ОДИН раз (как backend-singleton,
  рядом с `get_map()/get_graph()` в `ensure_backend`) и переиспользовать. `Grid` строится из
  тех же `env->rows/cols/map`, что и `get_map()` — можно дать `Grid`-конструктор из
  in-memory grid (без файла) или закэшировать готовый объект. Убирает per-tick fs-операции и
  парсинг полностью.

### [perf, low] `plan_paths_tfog_pibt`: каждый plan-call строит temp-grid + ActionModel + `model.step`, результат которого ВЫБРАСЫВАЕТСЯ (мёртвая работа вне debug)
- **File:** `solution/src/planner/planner_dispatch.cpp:231-251`
- **Что:** в блоке 231-251 (НЕ под `#ifdef LORR_DEBUG`) строится `first_col`, копируется
  `prev = phy_snap`, зовётся `temp_grid_from_shared_env` + `ActionModelWithRotate model` +
  `model.step(prev, first_col, tick)`. `prev` — локальная и после 250 не используется;
  `model.step` лишь мутирует `prev` (для side-effect логов внутри model). План в executor
  отдаётся отдельно через `fill_plan_from_epibt_horizon` (строка 252).
- **Why (по коду):** единственный потребитель результата `model.step` — это `prev`, которая
  не читается. Полезный side-effect — только `log_geo_snapshot` (246, сам gated env-флагом).
  То есть в проде это disk round-trip + симуляция шага вхолостую на каждый TFOG_PIBT-тик.
- **При каком входе:** только при `planner.type==TFOG_PIBT` (не флагман) → low.
- **Suggestion:** перенести блок 247-250 под `#ifdef LORR_DEBUG` / `if (env_flag(geo))` —
  он нужен только для гео-валидации. В проде — сразу `fill_plan_from_epibt_horizon`.

### [perf, low] `fill_robots_from_roll`: двойной проход по `t.locations` (targets_seq + priority chain) на каждого агента каждый boundary
- **File:** `solution/src/bridge/bridge_state_convert.cpp:197-223`
- **Что:** сначала цикл 203-211 строит `targets_seq` (валидирует и пушит каждый waypoint),
  потом цикл 214-222 ОТДЕЛЬНО проходит те же `t.locations[idx_next_loc..]` ради priority.
  Два прохода + повторные `Position`-конструкции + `get_graph().get_node` на одних и тех же
  клетках.
- **Why (по коду):** `targets_seq` уже содержит валидные 1-based клетки той же
  последовательности (`next_cell+1`, затем валидные `wp+1`). Priority можно считать прямо в
  первом проходе, переиспользуя уже посчитанные узлы/клетки, без второго walk и без повторной
  валидации. Вызывается per-agent в `fill_robots_from_roll` (executor boundary + каждый
  scheduler-call) — на 10k агентов это 10k лишних проходов по waypoint-спискам за тик.
- **Suggestion:** слить в один проход: накапливать `d` (priority) по мере построения
  `targets_seq`, используя соседние валидные клетки. Бонус — автоматически чинит находку
  «несимметричная валидация `tg`» (priority пойдёт по уже-валидированным точкам).

---

## FEATURE / IDEA (throughput)

### [feature, low] `delay_prefix_ticks_from_state` всегда отдаёт фиксированную константу (env `LORR_..._DELAY_PREFIX_TICKS`, default 1) — игнорирует фактический горизонт делея агента
- **File:** `solution/src/bridge/bridge_state_convert.cpp:63-80` (используется в
  `fill_robots_from_roll:168` → `robot.delay_prefix_ticks`)
- **Что:** при `st.delay.inDelay` функция возвращает глобальную статик-константу `v`
  (читается раз из env, default 1) для ВСЕХ агентов, не глядя на `st.delay.minDelay/maxDelay`
  (они есть в `Delay`, печатаются в `operator<<`, States.h:64-65).
- **Why (по коду):** `robot.delay_prefix_ticks` — это сколько тиков EPIBT держит агента
  «закоммиченным в WAIT» из-за делея. Один и тот же префикс для агента, который «застрял на
  1 тик» и для «застрял надолго», — грубая аппроксимация. Если у `::Delay` есть
  оценка длительности (min/max), её можно прокинуть в префикс → точнее координация
  вокруг задержанных агентов (меньше зря зарезервированных клеток на флагмане в STEP, где
  delay включён).
- **Suggestion:** проба под флагом (default = текущая константа, reversible): вместо
  фикс-`v` брать функцию от `st.delay` (напр. `clamp(maxDelay, 0, cap)` или остаток
  предсказанного делея). Сначала проверить по коду семантику `Delay::min/maxDelay` (что они
  реально означают в sim) — НЕ доверять имени. Мерить на dense/fulfill (где delay-эффект
  заметен), гейт `*_RANDOM_ONLY` если эффект map-specific.

### [feature, low] STEP→SYNC_STEP per-test gate (`apply_step_sync_test_mode_gate`) захардкожен на 3 теста; механизм есть — расширить покрытие data-driven'ом, а не if-списком
- **File:** `solution/src/bridge/shared_env_bridge.cpp:175-198`
- **Что:** gate переключает только `FULFILL_C || RAND_A || MAZE_B` на SYNC_STEP. Это
  готовая, проверенная инфраструктура per-test выбора режима планера (kill-switch
  `LORR_STEP_SYNC_MAP_GATE=0`). todo.md (раздел «STEP↔SYNC_STEP») фиксирует, что STEP теряет
  ~половину throughput именно на warehouse×10k×ac=10, а механизм divergence известен.
- **Why (по коду / данным):** список тестов — литеральный `if`; fulfill-A / fulfill-C
  помечены «не валидированы → консервативно async». То есть покрытие неполно по дизайну, а не
  по факту замеров. Поскольку gate уже централизован, расширение — это правка одного
  предиката + замер, не новый код.
- **Suggestion (расширение известного, новый угол):** не плодить `if`, а вынести список
  sync-выигрышных тестов в config (`kDefaults.tests.*` уже есть машинерия per-test) и
  прогнать `run_remote.sh ... --planner-mode {STEP,SYNC_STEP}` по ВСЕМ 11 eval-картам
  отдельно (особенно невалидированные fulfill-A/maze-A), занести победителей. Это
  дешёвый, чисто-конфигурационный апсайд на warehouse (где gap, см. S-track раздел todo).

---

## Проверено и НЕ баг (для протокола, чтобы не открывали повторно)

- **`sync_hm_targets` off-by-one** (`shared_env_bridge.cpp:548`, `target_1based >= map_size`):
  `Map::get_size()==rows*cols+1` (map.cpp:17, 1-based, слот 0 не используется), проверка
  корректно оставляет диапазон `1..rows*cols`. НЕ баг (совпадает с выводом refactor_audit).
- **`signal_backtrace.cpp` enum `kOom*`**: определены в `signal_backtrace.hpp:15-20`
  (`OomSiteCode`), `classify_bad_alloc_site` их видит. Не undefined. Код
  async-signal-safe (ручной `write_dec`/`write_all`, без аллокаций в SIGSEGV-обработчике) —
  корректен.
- **`compute_min_plan_steps`** (`shared_env_bridge.cpp:327-333`): знаменатель защищён
  `std::max(1, action_time*max_counter)`, итог через `std::max(1, ...)`. Деления на ноль и
  нуля-шагов нет. `action_time*max_counter` (int) на eval не переполняется (ac≤10).
- **`robot.primitive_progress/duration = (int16_t)counter`**: на eval `max_counter≤10` ≪
  INT16_MAX, усечения нет.
- **`env_flag`** (`shared_env_bridge.cpp:82-88`): `p[0]!='0' || p[1]!='\0'` — корректно
  трактует "0"→false, "1"/""→… ("" уже отсеяно выше). Ок.
