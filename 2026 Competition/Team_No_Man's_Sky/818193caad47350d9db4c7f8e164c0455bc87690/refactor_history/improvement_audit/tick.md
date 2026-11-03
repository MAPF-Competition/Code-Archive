# Improvement audit — tick planners (tick_dijkstra / tick_oppool) + traffic_flow

Область: `solution/src/planner/tick_dijkstra/`, `tick_oppool/`, `traffic_flow/`.
Анализ только (код не менялся). Верификация — по коду; где уверенность ниже 8/10,
явно помечено. Эти планеры (`TICK_DIJKSTRA` / `TICK_OPPOOL`) дёргаются
single-thread в `executor_dispatch.cpp:1176-1193` (один solver-instance на тик,
persistent state через static singletons). `seed` игнорируется в обоих.

Дубли с `readme/planners/improve.md` / `todo.md` исключены: per-tick reservation
model там описана как фича (EPIBTX_TICK), а не как баг; здесь — конкретные
дефекты реализации tick_dijkstra/tick_oppool/traffic_flow.

---

## BUG / CORRECTNESS

### [HIGH] tick_oppool: deadlock force-rotate не синхронизирует `paths_[forced]` — TD-фикс не портирован
- **file:** `tick_oppool/tick_oppool.cpp:1985-2018` (особенно :2002)
- tick_dijkstra после выбора force-rotate делает `remove_path(forced)` +
  `add_path(forced, [rot_step])` (`tick_dijkstra.cpp:2362-2381`) с явным
  комментарием: «КРИТИЧНО: sync paths_[forced] чтобы Idea 9 reuse на след тике
  подхватил R-primitive вместо stale WAIT-плана. Без этого … agent застревает
  (ag3 на v0: 14 stuck agents)».
- tick_oppool в идентичном месте ставит **только** `first_action_[forced] =
  chosen_action` (:2002) и НЕ трогает `paths_[forced]`. В итоге `prev.paths[forced]`
  сохраняется как stale all-WAIT plan (Pass-2 placeholder / wait_fallback).
- **why:** executor выполняет `first_action` (=R) корректно на тике T, но
  на тик T+1 stale paths_ может пере-применяться через reuse-пути (TD-авторы
  это эмпирически зафиксировали как реальный stuck-баг и пофиксили). Это прямой
  рассинхрон инварианта «paths_[r] == issued plan», который TD держит, а oppool — нет.
- **уверенность 7/10:** точный путь реактивации stale-плана в oppool зависит от
  того, попадёт ли агент в in-primitive-ветку или free-reuse (free-reuse скипает
  W-first планы, :1635). Но TD-фикс существует ровно против этого класса, и
  oppool его не имеет — как минимум симметрию надо восстановить.
- **suggestion:** портировать TD-fix: в oppool после force-rotate сделать
  `remove_path(forced); add_path(forced, {rot_step})` (single Step, без pad), как
  в `tick_dijkstra.cpp:2372-2381`.

### [MEDIUM] tick_oppool: операции с ≥3 непоследовательными W молча отбрасываются (depth≥5)
- **file:** `tick_oppool/tick_oppool.cpp:875-906` (ветки `num_W==0/1/2`; нет `else`)
- Enumeration k-назначений покрывает только `num_W ∈ {0,1,2}`. Для `num_W ≥ 3`
  (возможно при `depth ≥ 5`: напр. `W F W F W` — 3 W без WW) кандидат НЕ
  добавляется в `candidates_list` вообще → операция теряется.
- **why:** `get_op_pool` (:382-421) генерит ВСЕ no-WW последовательности любой
  длины `depth`, а constructor берёт `tick_depth_ = max(1, config.depth)` без
  cap (`tick_oppool.cpp:489`). При `LORR_..._DEPTH≥5` часть валидных операций
  тихо выпадает → планер видит урезанный op-pool → хуже coverage, возможно
  лишние WAIT/тупики.
- **уверенность 9/10** (логика ветвления однозначна). Default `depth=3`
  (`config.hpp:1308`) → `num_W ≤ 2` → сейчас безопасно (latent, config-gated).
- **suggestion:** либо обобщить enumeration на произвольное `num_W` (рекурсия по
  W-слотам), либо явный `ASSERT(num_W <= 2)` / cap `tick_depth_` для oppool с
  комментарием, чтобы баг не всплыл молча при тюнинге depth.

### [LOW] traffic_flow: off_path_cache_ игнорирует `lookahead_cells`/`cap` в ключе
- **file:** `traffic_flow/traffic_flow.cpp:674-722` (кэш keyed только по `end_cell`)
- Кэш `off_path_cache_[r][end_cell] = best` не учитывает аргументы
  `lookahead_cells` и `cap`, с которыми `best` посчитан (:701 `best=cap`, скан до
  `min(lookahead, p.size())`). Два вызова с разными `cap`/`lookahead` для одного
  `(r,end_cell)` вернут значение первого вызова.
- **why:** сейчас единственный caller (`msepibtx.cpp:356`) передаёт фиксированные
  `lookahead` и `cfg.tflow_off_path_cap` → в пределах solve params константны →
  баг не проявляется. Но это хрупкость: будущий второй caller / варьируемый cap
  получит stale-значение без всякого предупреждения.
- **suggestion:** либо включить `cap`/`lookahead` в ключ (или закодировать в
  value+invalidate при смене), либо `ASSERT`/документировать инвариант
  «параметры константны в пределах compute-цикла».

---

## PERF

### [MEDIUM] tick_oppool Pass-2 строит per-agent placeholder-path O(n×T_max) — TD-оптимизация (owner_initial_) не портирована
- **file:** `tick_oppool/tick_oppool.cpp:1730-1751`
- Для КАЖДОГО free-not-planned агента каждый тик строится `placeholder` вектор до
  `time_slots_` Step'ов, пишется в `used_pos_` и хранится в `paths_[r]`; затем
  Pass-3 для каждого делает `remove_path(r)` (ещё один проход по T_max слотам).
- tick_dijkstra ровно этот паттерн заменил cell-level маркером
  `owner_initial_[cell]=r` за O(1) на агента (`tick_dijkstra.cpp:2092-2100`,
  комментарий S1: «O(n) вместо O(n × T_max)»), а `accumulate_pos*` применяют
  маркер лениво.
- **why:** на dense maze/random (n до сотен, T_max до 30-50) это
  O(n·T_max) аллокаций+записей+откатов на тик в hot-path solve — десятки тысяч
  лишних slot-операций vs O(n) у TD. Прямой documented-в-TD выигрыш, не перенесён.
- **suggestion:** портировать `owner_initial_` механизм из tick_dijkstra
  (поле + Pass-2 marker + accumulate-применение + clear в Pass-3 перед
  try_plan_agent).

### [LOW] tick_oppool: `candidates_list.reserve(pool.size()*16)` сильно недооценивает при num_W=2
- **file:** `tick_oppool/tick_oppool.cpp:826`
- Для `num_W==2` число кандидатов на одну op = `O(max_k_total²/2)`
  (двойной цикл k1,k2, :891-903). При ac=10, depth=3 → T_max=30, для op с одной
  non-W (FWW): non_W_total=10, max_k_total=20 → ~190 кандидатов на ОДНУ op.
  Суммарно `candidates_list` растёт до тысяч, а reserve = `~40*16 = 640`.
- **why:** недо-reserve → повторные реаллокации `std::vector<OpCand>` каждый
  A*-run каждого агента каждый тик (hot-path). Дёшево исправить.
- **suggestion:** поднять reserve (напр. `pool.size() * time_slots_`) либо
  считать точную верхнюю границу; OpCand мелкий (≤16B) — память не проблема.

### [MEDIUM] tick планеры: full-map `used_pos_`/`used_edge_` аллоцируются и инициализируются КАЖДЫЙ solve
- **file:** `tick_dijkstra/tick_dijkstra.cpp:510-513`, `tick_oppool/tick_oppool.cpp:532-534`
- `init_state()` (зовётся из конструктора каждый тик) делает
  `used_pos_.assign(map.get_size(), vector<uint32_t>(time_slots_, kNoOwner))` —
  это `map_size × time_slots_ × 4B`, плюс `used_edge_` по
  `directed_edges_size × time_slots_`. Вектор-векторов → ещё и плохая
  кэш-локальность + map_size отдельных аллокаций внутренних строк.
- **why:** на любой нетривиальной карте это сотни МБ инициализации в тик. Сейчас
  планеры таргетятся на мелкие maze/random (constructor adaptive по `n>=20`,
  `tick_dijkstra.cpp:453`), так что фактический map_size мал — но дизайн не
  масштабируется и блокирует применение на больших картах. Также `vector<vector>>`
  vs плоский `[cell*T + t]` массив — лишняя индирекция в hot-path
  `reservation_owner_pos`.
- **suggestion:** (1) плоский `std::vector<uint32_t>` размером `map_size*T_max` с
  индексацией `cell*T_max+t` (cache-friendly, одна аллокация); (2) переиспользовать
  буфер между тиками (persistent member + `std::fill` только тронутых слотов или
  generation-stamp как в `compute_one_path`), а не assign заново.

### [LOW] TICK add_path/remove_path: per-Step `get_to_node`/`get_forward_edges6` пересчёт + copy пути
- **file:** `tick_dijkstra/tick_dijkstra.cpp:1428-1525` / `tick_oppool/tick_oppool.cpp:1071-1168`
- `add_path` делает `paths_[r] = path` (копия вектора Step) и для каждого F-Step
  заново зовёт `get_to_node(node, FORWARD)` + `get_forward_edges6(node)`, хотя
  next_node/edges уже были известны при построении пути (в A* expand / op-walk).
  В chain push add/remove вызываются многократно за один try_plan_agent.
- **why:** не критично (пути короткие, ≤ depth+pad), но в глубоких chain push на
  dense это повторный graph-lookup на каждый коммит/откат. Низкий приоритет.
- **suggestion:** при желании кэшировать next_node в Step (есть `node_after`, но
  для F это node ДО forward; можно хранить и after-forward), либо оставить как есть.

---

## RISK / FRAGILITY

### [MEDIUM] `get_op_pool` static `unordered_map` cache — не thread-safe (latent при портфельном запуске)
- **file:** `tick_oppool/tick_oppool.cpp:382-421`
- Кэш `static std::unordered_map<uint32_t, ...> cache` заполняется лениво без
  синхронизации. Сейчас TICK_OPPOOL зовётся single-thread
  (`executor_dispatch.cpp:1187`), так что безопасно. Но если планер когда-нибудь
  попадёт в parallel-портфель (как PMSEPIBTX_LNS гоняет несколько solver'ов в
  потоках), конкурентная вставка в `cache` — data race / UB.
- **why:** аналогичные tick-структуры (`get_prev_state`, `td_stats`,
  `get_sim_tick_ref`) — тоже process-wide static singletons; они rely на
  single-thread контракт. Контракт нигде не закреплён ASSERT'ом/комментарием →
  легко нарушить будущим рефактором (напр. PTICK_OPPOOL_LNS).
- **suggestion:** либо инициализировать pool заранее (eager, до многопоточности),
  либо `static std::once_flag` / `thread_local`, либо явный комментарий
  «SINGLE-THREAD ONLY» рядом с этими static'ами.

### [LOW] traffic_flow REPLACE: stale-guard есть для смены цели, но НЕ для drift за пределы префикса
- **file:** `traffic_flow/traffic_flow.cpp:773-814` (`get_dist_via_path`)
- Guard `last_targets_[r] != target_pos → kInvalidDist` (:788) ловит смену цели.
  Но clean-агент, дрейфанувший с кэшированного префикса (его path не
  перестраивается — `compute()` :596-606 DRIFT не делает dirty), всё ещё
  возвращает дистанцию «через ближайшую клетку старого префикса» (:803-812 min по
  всем `p[i]`). Если агент ушёл далеко от своего префикса, эта метрика ведёт его
  обратно к устаревшему руслу.
- **why:** комментарий (:556-564) утверждает, что get_dist_via_path «толерантен»
  и при сильном дрейфе вернёт kInvalidDist — но фактически в коде НЕТ проверки
  расстояния start↔path; пока хоть одна path-cell HM-достижима, вернётся конечный
  cost (возможно крюк). Документация описывает желаемое поведение, не реализацию.
- **уверенность 7/10** (логику прочёл; «вернёт kInvalidDist при дрейфе» в коде не
  нашёл — only target-mismatch и empty-path guards). Влияние ограничено: tflow_guide
  default-off (`config.hpp:1372`), фича экспериментальная.
- **suggestion:** либо реально проверять, что start-cell агента ∈ префикс (или в
  пределах k от него) и иначе возвращать kInvalidDist, либо поправить комментарий
  :556-564, чтобы он не противоречил коду.

### [LOW] tick планеры: `init_targets` берёт next waypoint линейным сканом `robots_[r].targets`
- **file:** `tick_dijkstra/tick_dijkstra.cpp:548-567` / `tick_oppool/tick_oppool.cpp:569-588`
- Когда `tgt == cur_cell` (агент на текущем waypoint, bridge-cache отстаёт), код
  сканит `seq` в поисках `seq[i]==tgt` и берёт `seq[i+1]`. Если waypoint
  встречается в seq НЕ первым (повтор клетки в задаче) или `tgt` отсутствует в
  `seq` — поведение тихое: берётся либо неверный next, либо остаётся `tgt==cur`
  (агент будет планировать «на месте» → WAIT).
- **why:** граничный случай задач с повторяющимися/совпадающими waypoint-клетками.
  Влияние локальное (один агент, один тик), но это безмолвная деградация в WAIT.
- **уверенность 6/10** (зависит от того, гарантирует ли bridge `targets.front()==target`
  и уникальность — header robot.hpp:18-23 говорит «targets.front()==target», но
  про дубликаты внутри не гарантирует).
- **suggestion:** при `tgt==cur` брать `seq[1]` если `seq[0]==tgt` (т.е. next
  после front), а не искать первое вхождение; либо явно обработать «tgt не найден
  в seq» (оставить как есть с пометкой).

---

## FEATURE / IDEAS (throughput)

### [LOW] tick_dijkstra adaptive T_max/expansions — magic-числа только под maze; нет гейта по типу карты
- **file:** `tick_dijkstra/tick_dijkstra.cpp:453-471`
- Эвристика `n_>=20 → target_tmax=50/40, max_visits=10, max_expansions=2500`
  захардкожена и завязана на эмпирику maze-A/B (комментарии). На random/room с
  `n>=20` те же числа применяются вслепую (другая топология).
- **suggestion (idea):** вынести в `config.hpp` (env-tunable, как остальные tick-параметры)
  и/или гейтить по `MapType` паттерном `*_RANDOM_ONLY` (как принято в проекте),
  чтобы можно было свипать T_max/expansions под random отдельно от maze. Сейчас
  tick планеры не флагман, но если их выводить в combined-track — это первый рычаг.

### [LOW] traffic_flow multiplicative-cost (`tflow_multiplicative_cost=true` default) — потенциальное переполнение/раздувание edge_cost
- **file:** `traffic_flow/traffic_flow.cpp:288-300`
- В multiplicative-режиме (default true, `config.hpp:1358`):
  `edge_cost += (out_from_curr+1)*into_next_opp + vertex_flow/2`. На сильно
  загруженной клетке (out/into/vertex_flow по десяткам-сотням агентов) член
  растёт квадратично — edge_cost может стать огромным относительно base (граф-вес
  ~1-3), фактически делая клетку непроходимой для A* и искажая prefix-cap.
- **why:** не overflow в uint32 (значения малы), но дисбаланс масштаба
  congestion vs base ломает баланс h/g (heuristic — чистая HM без congestion, :187,
  → admissibility теряется, A* может уводить далеко). Это объясняет, почему tflow
  REPLACE «слишком жёсткий» (todo.md). Под флагом, фича экспериментальная.
- **suggestion (idea):** нормировать congestion-член (cap или /N_agents), либо
  сделать additive-режим default'ом для экспериментов (как советует todo.md
  «начать с мягких mode 0/2/3»).
