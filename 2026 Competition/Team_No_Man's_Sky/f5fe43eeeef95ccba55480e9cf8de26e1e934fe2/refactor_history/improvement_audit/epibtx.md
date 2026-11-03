# EPIBTX improvement audit — area `planner/epibtx`

> Ревью senior C++ (2026-06-15). Фокус: баги/корректность, perf hot-path, throughput-идеи,
> риски. НЕ стиль/dead-code (покрыто refactor_audit). Каждая находка верифицирована по коду.
> Флагман (verified config.hpp:1280..1524): `EPIBTX_LNS`, mode=STEP, depth=3, revisit=10,
> dijkstra_lambda=6 (REPLACE, random_only=false → ВСЕ карты кроме IRON), robot_power_exp=3.0,
> op_inherit=true, multi_conflict=false, bargaining=false, solve_passes=4 (читается в executor,
> НЕ в epibtx.cpp). Живые hot-path файлы: epibtx.cpp (EPIBTX::solve + build/build_impl +
> get_smart_dist_IMPL), epibtx_lns.cpp (LNS-цикл). PEPIBTX_LNS2 — недавний сабмит-вариант.

---

## BUG / CORRECTNESS

### [HIGH] PEPIBTX standalone: `available_op_depth_per_thread_` не инициализирован в ctor → все агенты WAIT
- **Файлы:** `pepibtx.hpp:45`, `pepibtx.cpp:629-676` (ctor), `pepibtx.cpp:350` (gate), `pepibtx.cpp:870-896` (solve), `planner_dispatch.cpp:916-918` (dispatch).
- **Что:** `std::array<uint32_t, kMaxThreads> available_op_depth_per_thread_{}` zero-init'ится в 0.
  Конструктор PEPIBTX (pepibtx.cpp:629) НЕ выставляет это поле в `-1` (unlimited). Только `clear()`
  (pepibtx.cpp:794) делает это. `build_impl` (pepibtx.cpp:350) гейтит:
  `if (get_operation_depth(desired) > available_op_depth_per_thread_[thread_idx]) continue;`.
  При значении 0 это `depth > 0` → пропускает ЛЮБУЮ операцию с движением (depth≥1), остаётся
  только WWW (op 0, depth=0).
- **Почему/при каком входе:** `PlannerType::PEPIBTX` диспатчится в planner_dispatch.cpp:916 как
  `straple::PEPIBTX solver(...); solver.solve_parallel(...)` — **свежий ctor → solve_parallel
  БЕЗ clear()**. Внутри solve_parallel оба пути (`solve_one_cluster→build→build_impl` и fallback
  `solve()→build→build_impl`) видят `available_op_depth==0` → все ops с движением скипаются →
  каждый агент получает WAIT → throughput 0. Sanity-check «>50% без F-ops» (pepibtx.cpp:1239)
  смотрит `enabled_ops_` (DSU), не available_op_depth → НЕ ловит это. Асимметрия: EPIBTX корректен,
  т.к. `available_operation_depth = -1` в дефолте поля (epibtx.hpp:67).
- **Уверенность:** высокая (код прослежен end-to-end, поле zero-init, ctor не трогает, gate
  безусловный). PEPIBTX — реальный selectable planner (info.cpp:62,104: parse "PEPIBTX").
  Не флагман, но при выборе/свипе даёт молчаливый 0-throughput.
- **Fix:** в ctor PEPIBTX (после init или в инициализаторе) выставить
  `available_op_depth_per_thread_.fill(static_cast<uint32_t>(-1));` (как делает clear()). Либо
  заинициализировать массив дефолтом `-1` в объявлении (pepibtx.hpp:45):
  `available_op_depth_per_thread_{} → инициализатор всех элементов -1` (через ctor `.fill()` надёжнее).

### [LOW] PEPIBTX_LNS2: read-set не валидируется на commit (optimistic-concurrency gap)
- **Файлы:** `pepibtx_lns2.cpp:464-498` (commit_chain), `:88-114` (ChainOverlay::touch), `:319-324` (chain_consider).
- **Что:** `commit_chain` валидирует ТОЛЬКО слоты write-set (где `cur_value != base_value`,
  :469 `continue`), проверяя что shared==base. Слоты, которые цепочка лишь ЧИТАЛА (cur==base,
  pure read), в `touched_indices` присутствуют (touch добавляет каждый ключ, :111), но в
  валидации пропускаются. Решение accept/reject (`chain_consider`, score_delta) могло быть
  принято на устаревшем чтении слота, изменённого параллельным worker'ом после probe.
- **Почему:** при concurrent commit worker A читает slot X (база), решает skip-op или
  push-decision, тем временем worker C коммитит X. A коммитит цепочку, чей accept-вывод опирался
  на stale X. **НЕ корраптит таблицу резерваций** (все фактические записи валидируются под
  mutex против текущего shared → структурный инвариант «один владелец на слот» держится), но
  committed score / выбор цепочки может быть субоптимален относительно believed.
- **Уверенность:** низкая что это *корректностный* баг (таблица консистентна; score — эвристика,
  не инвариант). Активно только в PEPIBTX_LNS2 (SYNC/MT-сабмит), не в single-thread флагмане.
- **Fix (если шипить MT):** добавить в commit_chain валидацию read-only слотов
  (`cur==base` → тоже проверить `shared==base`, иначе abort). Стоимость — лишний проход по
  touched, но снимает stale-accept.

### [LOW/RISK] `get_smart_dist_IMPL` читает `get_dynamic_hm().get()` из параллельного init-воркера — потенциальная гонка с recompute
- **Файлы:** `epibtx.cpp:628-642` (read dyn), `epibtx.cpp:2456-2477` (init_smart_dist_dp параллельный worker), recompute живёт в `environment/dynamic_heuristic_matrix` + `async_step_planner`.
- **Что:** init_smart_dist_dp запускает N-агентов чанками по `config.threads` потокам; каждый
  зовёт `get_smart_dist_IMPL` → `get_dynamic_hm().get(path.back(), target)` (чтение `rows_`).
  Если dijkstra-recompute (на worker'е) пишет `rows_` конкурентно с этими чтениями — data race.
- **Почему:** TODO.md (dynamic_hm) сам отмечает «benign-гонка … private snapshot при ship».
  Синхронизация (ready()-gate, double-buffer) реализована в dynamic_heuristic_matrix (вне области
  epibtx) — нужно проверить там, что recompute и эти чтения не пересекаются по времени.
  В области epibtx read-сайт корректен при условии корректного gate в dynamic_hm.
- **Уверенность:** низкая (синхронизация — в смежном модуле; помечено в TODO как known). Привожу
  как cross-boundary риск read-сайта, требует проверки dynamic_hm thread-model.

---

## PERF

### [LOW] `init_smart_dist_dp` пересчитывает всю N×|ops| матрицу каждый boundary (расширение известного)
- **Файлы:** `epibtx.cpp:2437-2478` (вызов в clear() :2622, ctor :2387).
- **Что:** clear() безусловно зовёт `init_smart_dist_dp` → O(N×|ops|×depth) для всех агентов
  каждый тик-boundary, хотя у большинства агентов pos/target не сменились между boundary.
- **Почему:** для tick-stable агентов (тот же node + тот же target + та же congestion-эпоха)
  `smart_dist_dp[r]` идентична прошлой. На iron/fulfill (N=10k, |ops|~tens) это доминирующая
  init-стоимость каждый boundary.
- **Угол (не дубликат backlog agent-7 #3 «кэш предпосчёта»):** инвалидировать строку
  `smart_dist_dp[r]` только при смене (robots[r].node, robots[r].target) И bump congestion/dyn-
  эпохи; иначе reuse прошлой. Ключ дешёвый (пара uint + epoch counter). dijkstra REPLACE
  усложняет (dyn меняется при recompute) → гейтить reuse флагом «dyn не пересчитан с прошлого clear».
- **Уверенность:** средняя (стоимость реальна и видна в phase_init_smart_dist_us_ диагностике);
  выигрыш зависит от доли tick-stable агентов. Под флагом, default-off.

### [LOW] `recompute_order_and_power`: per-boundary alloc + 2-3 stable_sort на N
- **Файлы:** `epibtx.cpp:1991-2065` (вызов в clear() :2619).
- **Что:** каждый clear() аллоцирует свежий `std::vector<int32_t> weight(N)` (:1998) и делает
  до 3× `std::stable_sort` по N (:1994 order-by-priority, :2030 order-by-power, опц. :2053 stuck).
  Для iron N=10k — ~3×10k·log сравнений + 40KB alloc/free на тик.
- **Почему:** `weight` можно держать членом-вектором (resize, capacity retained). Две сортировки
  по priority и по power: первая (:1994) нужна лишь для вычисления weight[r]; можно совместить
  (отсортировать один раз, заполнить power, затем финальная сортировка по power) — экономит одну
  N-сортировку. stuck-сортировка env-gated.
- **Уверенность:** средняя (микро, но per-tick на больших картах). Читаемость не страдает.

---

## RISK / FRAGILITY

### [MEDIUM] Жёсткая связка `validate_path` (только `poses_path[0]>0`) с all-or-nothing занулением пути
- **Файлы:** `epibtx.cpp:511-516` (validate_path), `operations_map.cpp:8-35` (get_paths).
- **Что:** validate_path проверяет ТОЛЬКО первый шаг (`get_poses_path(node,desired)[0] > 0`).
  Это корректно ровно потому, что `get_paths` при off-grid на ЛЮБОЙ глубине зануляет ВЕСЬ путь
  (operations_map.cpp:22-24 `return {Path(0)...}`). Т.е. валидность по [0] эквивалентна
  валидности всего пути ТОЛЬКО при этом инварианте.
- **Почему риск:** если кто-то изменит get_paths на per-step зануление (частичный путь до off-grid),
  validate_path начнёт пропускать ops с валидным [0], но off-grid позже → add_path/get_used
  пройдут по нулевым slot'ам (their `to_pos==0` skip это маскирует, но `path.back()` в
  get_smart_dist_IMPL станет 0 → `get_hm().get(0, target)` = мусорная дистанция). Хрупкий
  неявный контракт между двумя файлами без явной защиты.
- **Fix:** добавить комментарий-инвариант в validate_path ИЛИ проверять `poses_path.back()>0`
  тоже (дёшево, делает корректность локальной, не зависящей от get_paths).

### [LOW] `stuck_f_in_delay_` / cleanup зависит от порядка «cleanup ДО desires=initial_seed_» и от того что skipped-F desires не переписан
- **Файлы:** `epibtx.cpp:2547-2650` (clear), `:2098-2122` (cleanup stuck-F branch), `:2287-2300` (init Pass1 stuck-F).
- **Что:** cleanup_used_via_prev_paths (clear :2554, ДО `desires=initial_seed_` :2611) для stuck-F
  агента выводит next_cell из `get_poses_path(prev_node, desires[r])` где desires[r] = финальный
  прошлого тика. Корректно сейчас (skipped-F агент держит F-op в desires, build его не трогает),
  но три невидимо-связанных факта (порядок строк в clear; stuck_f флаг живёт между тиками и
  ресетится только в init_seed_desires; skipped build-skip) должны совпасть, иначе утечка/
  ASSERT в used_pos/used_edge.
- **Уверенность:** низкая что это активный баг (прослежено — консистентно). Это техдолг-хрупкость:
  любой рефактор порядка в clear() или ресета stuck_f_in_delay_ ломает cleanup молча.

---

## FEATURE / THROUGHPUT (привязка к коду; новые углы, не из backlog)

### [MEDIUM] Tie-break по длине op при равном compressed-dist — «двинуть дальше» в заторе
- **Файл:** `epibtx.cpp:1075-1077` (финальный `dist = dist*ops_size - desired`).
- **Идея:** сейчас под-tie-break = `-desired` (детерминизм по индексу op). На WAREHOUSE
  компрессия OFF (dist_compress_random_only=true) → много op-ничьих по raw dist на длинных
  коридорах. Добавить мягкий бонус за число F в op в пределах одного dist-уровня (как gait_tiebreak
  делает для походки, но проще: предпочесть op, продвигающий агента ДАЛЬШЕ к цели за горизонт)
  → меньше «недо-шагов» в очереди. Отличается от gait_tiebreak (тот про leading-F vs rotate/wait,
  не про суммарный прогресс). Под флагом, gate `*_RANDOM_ONLY` инверсно (warehouse/open).
- **Уверенность:** гипотеза (нужен A/B). Дёшево, reversible.

### [LOW] `block_penalty` / congestion-в-scoring уже есть, но dijkstra REPLACE их дублирует на open-картах — консолидировать сигнал
- **Файлы:** `epibtx.cpp:601-645` (dijkstra), `:918-1019` (block_penalty, env-only), `:646-728` (congestion/stuck).
- **Наблюдение:** четыре разных congestion-механизма (dijkstra REPLACE, congestion_lambda EMA,
  stuck movement-heatmap, block_penalty) живут в одном get_smart_dist_IMPL, каждый со своим
  λ/gate. dijkstra REPLACE (live, λ=6) уже даёт route-aware congestion на всех картах кроме iron.
  block_penalty (env-only, default off) и congestion_lambda (off) теперь во многом перекрываются
  с dyn. Риск двойного учёта при их включении поверх dijkstra. Идея: при `dijkstra_lambda>0`
  авто-приглушать перекрывающиеся аддитивы (или явно задокументировать несовместимость) —
  снимает грабли будущих свипов и упрощает hot-path (меньше веток в самой горячей функции).
- **Уверенность:** низкая (наблюдение по структуре, не замер). Перф-плюс от меньшего числа веток
  в get_smart_dist_IMPL — маргинален.
