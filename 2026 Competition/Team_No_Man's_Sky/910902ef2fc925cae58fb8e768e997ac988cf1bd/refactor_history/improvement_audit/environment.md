# Improvement audit — environment (HM / guidance / graph)

Область: `solution/src/environment/`. Ревью на баги/корректность/перф/фичи/риски
(чистоту покрывает refactor_audit). Каждая находка верифицирована по коду.
Заметки `readme/guidance/improve.md` и `readme/todo.md` прочитаны — известные
направления (DynamicHM, congestion-cost, set_game bottleneck, TrafficFlow,
look-ahead) не дублирую; ниже — новые/уточнённые по углу.

Контекст: бенч форкает процесс на сценарий → синглтоны (`get_hm`, `get_dynamic_hm`,
`get_movement_heatmap`, `get_gg`, `get_map`) живут per-process; eval тоже 1 процесс
на задачу. Поэтому cross-scenario static-state в `--parallel`-бенче безопасен;
в пределах одного процесса (snapshot-replay `init_hm` дважды) — нет.

---

## BUG / CORRECTNESS

### [medium] DynamicHeuristicMatrix::reset() не сбрасывает graph_max_weight_ — устаревший Dial-ring bound при смене карты в одном процессе
`dynamic_heuristic_matrix.cpp:41-46` (reset) + `:206-219` (кэш) + `.hpp:110`.
`graph_max_weight_` кэшируется раз (`if (graph_max_weight_ < 0)`) и НЕ сбрасывается
в `reset()`. В пределах одного процесса с двумя разными графами (snapshot-replay:
`epibtx_snapshot.cpp:298` зовёт `init_hm(get_graph())` повторно; либо любой re-init
графа) первая карта зафиксирует свой max edge-weight, вторая будет строить Dial's
bucket-ring с `bucket_count = stale_max_weight + max_penalty + 1`. Если у новой
карты max edge-weight БОЛЬШЕ старого — ring окажется слишком мал, и инвариант
Dial's «релаксируемый узел лежит в [cur_dist, cur_dist+max_edge_weight]» нарушится:
`new_dist % bucket_count` столкнётся со stale-узлом в том же слоте → выдача неверных
(заниженных) дистанций, тихо. Если меньше — лишь перерасход слотов (безопасно).
WHY: единственный live-путь сейчас — replay-харнесс (HM-only, флагман его не
триггерит в бою), потому medium а не high; но это тихая порча congestion-поля,
не loud-fail. SUGGEST: сбрасывать `graph_max_weight_ = -1` в `reset()` (как
`pass_`/`ready_`), либо пересчитывать когда `get_graph().get_nodes_size()`
изменился. Дёшево, reversible.

### [low] DHM/PartitionDHM: max_penalty считается round(λ·norm·scale), а build_row добавляет ту же величину — но Dial-ring инвариант держится только если penalty_cap согласован
`dynamic_heuristic_matrix.cpp:226-249`. `max_edge_weight = graph_max_weight + max_penalty`,
где `max_penalty` = максимум по `penalty_by_cell`. В `build_row` к FORWARD-rev ребру
добавляется `extra = cur_penalty` (penalty целевой клетки node). Инвариант Dial's:
любое ребро ≤ `max_edge_weight`. Ребро = `weight + extra` ≤ `graph_max_weight +
max_penalty` — держится ТОЧНО (extra ≤ max_penalty, weight ≤ graph_max_weight).
Корректно. НО `penalty_cap` применяется ПОСЛЕ вычисления `pen_i` и ДО обновления
`max_penalty` — значит cap уже учтён в max_penalty (`:238-244` cap, потом `:242`
max). Верно. Это НЕ баг — задокументировал как подтверждённо-корректное (проверял
по коду, инвариант ring сохраняется при любом penalty_cap). Оставляю как low-note,
чтобы будущие правки `penalty_by_cell` не сломали порядок cap→max.

### [low] verify_agents_connected/verify_new_tasks_connected: pos = loc+1 без верхней границы перед mask.reachable[pos] (защищено, но хрупко)
`heuristic_matrix.cpp:1826-1827, 1862-1863`. `pos = static_cast<uint32_t>(loc)+1`;
далее `if (pos >= mask.reachable.size() || !mask.reachable[pos])`. Граница
проверяется ДО индексации (short-circuit `||`) → OOB нет. Но `loc` приходит из
`env.curr_states[i].location` (int, из SharedEnv) — если eval подаст `location`
== rows*cols (=map_size-1 в 0-based, т.е. ровно sentinel-граница), `pos = map_size`,
`pos >= reachable.size()` (==map_size) → true → loud-fail ASSERT 200 «not in
largest component». Это корректное поведение (агент вне карты — реальная ошибка),
но сообщение вводит в заблуждение (скажет «чужая компонента», а на деле OOB-
координата). WHY: маловероятный вход (валидный сценарий не даёт OOB loc), потому
low. SUGGEST: отдельная проверка `loc < rows*cols` с понятным сообщением до
component-check. Необязательно.

### [low] MovementHeatmap::publish() читает badness_ без гарантии, что main-writer не пишет одновременно (документированная benign-гонка, но без явного барьера)
`movement_heatmap.cpp:70-83` + `.hpp:18-23`. Дизайн: `publish()` зовётся когда
worker idle (STEP: из `AsyncStepPlanner::launch` под локом). Но коллектор
(`collect_movement_heatmap_from_execution`) пишет `badness_` на main-потоке КАЖДЫЙ
тик через `accumulate`/`begin_commit`. Если `publish()` (тоже main в STEP, см.
заметку) и коллектор оба на main — последовательны, ОК. НО заметка todo.md прямо
помечает: «Heatmap читается с не-main владельца → формальная benign-гонка» для
scheduler-DHM (`recompute_congestion` читает `get_movement_heatmap()` с
congestion_owner потока, который может быть BACKGROUND-worker, НЕ main). Тогда
`heatmap.get(cell)`/`read_max()` читают `published_`/`published_max_` пока main
мог вызвать `publish()` → torn read float (aligned, скорее benign) + рассинхрон
`published_max_` с `published_` (max обновляется отдельной строкой `:82` после
цикла). WHY: aligned-float race на x86 практически benign, размер стабилен после
warmup — потому low, не high. SUGGEST (как уже отмечено в todo): private snapshot
heatmap на момент recompute, либо atomic published_max_. Дешёвый hardening при ship.

---

## PERF

### [medium] HM build_row: bucket_count = max_weight+1 включает вес WAIT (action 3), который в обходе НИКОГДА не используется
`heuristic_matrix.cpp:1267-1278` (compute_max_weight сканит ACTIONS_NUM=4, вкл.
WAIT) vs `:1314-1371` (relax_neighbours делает ТОЛЬКО action 0/1/2 — FW/ROTATE/CR;
WAIT не релаксируется). Если GG поднял WAIT-вес выше любого FW/ROTATE/CR
(`set_random` add(...,3,bump_wait) до ~12 default, env может выше; `set_grid`
ставит OK/PENALTY только на FW=action0), `max_weight` раздувается WAIT-весом →
bucket-ring больше нужного → `thread_local buckets.resize(bucket_count)` лишняя
память + внутренний `while (buckets[idx].empty()) cur_dist++` сканит больше пустых
слотов. WHY: на картах где WAIT-bump применяется (RANDOM), FW-penalty (200) обычно
доминирует → ring сейчас НЕ раздут (WAIT 12 ≪ 200), эффект скрыт. Но это латентно:
любой профиль с высоким `*_WAIT` и низким FW (или GG, где FW=1, а WAIT bump>1)
получит лишний ring. SUGGEST: `compute_max_weight` сканить только action 0/1/2
(FW/ROTATE/CR), т.к. WAIT-ребро в HM-Dijkstra не существует. Корректнее семантически
(WAIT-вес — no-op для HM, см. improve.md «W игнорируется потребителями») и tighter
ring. Reversible, без изменения результата (только размер кольца).

### [medium] DynamicHeuristicMatrix::recompute: penalty_by_cell строится заново (map_size float→u32 vector) на КАЖДОМ пересчёте, даже когда heatmap почти не изменился
`dynamic_heuristic_matrix.cpp:224-247`. `std::vector<uint32_t> penalty_by_cell(map_size, 0u)`
аллоцируется и заполняется полным проходом по map_size клеткам каждый вызов
`recompute` (раз в `dijkstra_recompute_every` boundary). На fulfill/orz map_size ~
сотни тысяч — сотни тысяч float-чтений + division-free MAXNORM на каждый recompute.
heatmap плавный (decay-EMA) → penalty_by_cell меняется мало между пересчётами. WHY:
не баг, но per-recompute аллокация+полный скан в hot amortized-пути; на больших
картах с recompute_every небольшим — заметно. SUGGEST: держать penalty_by_cell как
член (reuse буфер, `assign` вместо нового vector — убирает malloc/free), либо
пересчитывать только при существенном изменении field_max. Дёшево (буфер-член, как
уже сделано для `desired_scratch_` в HM::sync_targets). Партиционная версия
(`partition_dynamic_heuristic_matrix.cpp:269-289`) имеет тот же паттерн (sum_heat +
penalty_by_partition заново каждый recompute) — но там размер = num_partitions ≪
map_size, потому только cell-DHM критичен.

### [low] Graph ctor: std::map<pair,uint32_t> для edges/directed_edges — O(E log E) построение + node-аллокации, на iron (F=2.2M) заметный preprocess
`graph.cpp:30-90`. `std::map<std::pair<uint32_t,uint32_t>, uint32_t> edges,
directed_edges` — красно-чёрное дерево, O(log E) на вставку + cache-unfriendly
(каждый узел — отдельная аллокация). На iron 2.2M free cells × 4 dir × 3 actions ≈
26M edge-проб, каждая с map-lookup. WHY: одноразовый preprocess (не per-tick), но на
iron/orz это секунды wall-time, видимые в budget. SUGGEST: `std::unordered_map` с
reserve (edges_size ≈ 2×F для 4-связной карты), либо хеш по упакованному
`(uint64_t)a<<32|b`. Меняет только preprocess-скорость, не результат. Reversible.
Примечание: directed_edge id присваивается по порядку обхода — переход на
unordered_map изменит НУМЕРАЦИЮ id (порядок итерации иной), но id используются как
непрозрачные ключи резерваций (epibtx), не сравниваются на <, потому семантика
сохранится. Проверить, что нигде нет зависимости от монотонности edge-id.

### [low] HM::build_row physical_bfs_reachable_cells вызывается ВНУТРИ каждого build_row (verify_all_reachable) — полный walls-BFS на каждую из F строк в Debug
`heuristic_matrix.cpp:1389-1419` (verify_all_reachable) → `:1390`
physical_bfs_reachable_cells (полный BFS O(F)) на КАЖДЫЙ build_row. На Precomputed
строится F строк → O(F²) walls-BFS суммарно только на верификацию. WHY: ASSERT'ы
стрипаются в release (`ASSERT(false,...)` no-op), НО сам `physical =
physical_bfs_reachable_cells(...)` и цикл по pos выполняются ВСЕГДА (не под
`#ifdef`), результат лишь не проверяется — т.е. в release это чистая трата O(F) на
строку. На orz F=96K → 96K×96K BFS-операций впустую в release-preprocess. SUGGEST:
обернуть verify_all_reachable вызов в debug-гейт (как BlockPDB-диагностика под
`LORR_HM_BLOCKPDB_VALIDATE`), либо `if constexpr`/NDEBUG. Существенное ускорение
preprocess на Precomputed-картах (orz/random/warehouse) без потери поведения.
ВЕРИФИЦИРОВАТЬ по факту: возможно компилятор DCE-ит при стрипнутом ASSERT, если
on_relaxed-побочек нет — но `physical` вектор + цикл имеют видимый побочный эффект
только через ASSERT, так что DCE вероятен ТОЛЬКО если ASSERT полностью пуст. Стоит
проверить ассемблер/замер; при подтверждении — high-value preprocess win.

---

## RISK / ROBUSTNESS

### [medium] HM-construction launch_threads(get_config().threads, ...) без max(1,...) — threads==0 даёт пустую матрицу (тихо)
`heuristic_matrix.cpp:206, 246, 465, 1239`. Все параллельные фазы HM зовут
`launch_threads(get_config().threads, ...)`. `launch_threads` (`tools.hpp:13`)
создаёт ровно `threads_num` потоков — при 0 НИ ОДНОГО, работа не выполняется,
матрица остаётся вся `kInvalidDist`. DynamicHeuristicMatrix защищается
`std::max<uint32_t>(1u, get_config().threads)` (`dynamic_heuristic_matrix.cpp:297`),
а HM — нет (несогласованность). WHY: `LORR_THREADS` парсится `parse_positive_uint_env`
(требует `parsed > 0`, `config.cpp:426`), дефолт 30/8 → 0 НЕ достижим штатно →
потому medium, не high. Но это робастность-дыра: любой будущий путь, выставляющий
`config.threads` напрямую (тест/харнесс/новый CLI), молча сломает HM. SUGGEST:
выровнять с DHM — `launch_threads(std::max(1u, get_config().threads), ...)` во всех
4 точках HM. Тривиально, устраняет тихий catastrophic-failure mode.

### [low] GraphGuidance::set: int32_t pos = x*cols+y+1 + сравнение `pos < graph.size()` (signed/unsigned mix)
`graph_guidance.cpp:36-37, 48-49`. `int32_t pos = x*(int32_t)cols+y+1`, затем
`ASSERT(0 < pos && pos < graph.size(), ...)`. `graph.size()` — `size_t` (unsigned);
сравнение `pos < graph.size()` промотит `pos` к unsigned. Защита `0 < pos` ловит
отрицательный pos (если бы был overflow). На максимальной карте iron 1912×1800:
max `x*cols` = 1911×1800 = 3.44M < INT32_MAX (2.1B) → overflow нет. WHY: реальные
карты не переполняют int32 → потому low. Но signed-индекс-арифметика +
signed/unsigned сравнение — хрупкий паттерн (на гипотетической карте >46000×46000
overflow). SUGGEST: считать pos в `uint32_t`/`int64_t`, убрать signed/unsigned mix.
Косметика-робастность.

### [low] set_grid / set_iron / set_game snake-flow: `(x & 1) ^ flip` при row_sections>1 может дать соседние строки с ОДИНАКОВЫМ направлением на границе секции
`graph_guidance.cpp:71-92` (set_grid с row/col_sections). `flip = ((x*row_sections/rows)&1)`,
`x_odd = (x&1)^flip`. На границе секции (где `x*row_sections/rows` инкрементится)
`flip` переключается, и если на этой границе `x&1` НЕ меняет чётность синхронно —
две соседние строки получают одинаковый penalty-direction (обе «east penalty»),
ломая чередование snake-flow локально (двойная полоса в одну сторону). WHY: это
ДИЗАЙН (секции = смена доминирующего направления потока), но на стыке создаётся
1-строчный артефакт встречного двойного потока → потенциальный micro-bottleneck.
Не баг (веса валидны, HM/planner отработают), но качество guidance на стыках секций
субоптимально. Эффект на throughput надо мерить (improve.md уже свипает
row/col_sections для warehouse — это уточнение МЕХАНИЗМА, почему чётное число
секций может быть лучше нечётного). SUGGEST: при свипе секций предпочитать значения,
где `rows % (2*row_sections) == 0` (границы попадают на чётную строку → нет
артефакта), либо сглаживать стык. Только для GG-tuning, не код-фикс.

---

## FEATURE / IDEA (throughput)

### [medium] set_iron() имеет snake-flow GG, но HM на iron — BlockPDB/ClusterPDB (walls-only, GG-blind) → GG на iron влияет ТОЛЬКО через op_weight, не через scheduler-дистанцию
`graph_guidance.cpp:99-131` (set_iron snake-flow) + `heuristic_matrix.cpp:1687-1716`
(iron → BlockPDB/ClusterPDB, build = walls-only BFS, GG НЕ участвует). Комментарий
в set_iron это признаёт («GG-penalty/ok действует только через op_weight в MSEPIBTX
op_select»). Значит на iron scheduler (TOPK_HUN) и HM-cost видят ЧИСТО walls-
дистанцию — snake-flow iron невидим для назначения задач и для smart_dist-базы.
WHY: iron — наша дыра (todo.md gap −0.035, zero_task был 18.8%). Текущий set_iron
snake-flow тратится почти впустую (только op_weight tie-break). IDEA: либо
(a) подключить partition-DHM congestion НА iron (todo.md уже отметил feasibility —
граф партиций ≪ 4F, `recompute_congestion` сейчас iron hard-off `:205`), снять
hard-off для PARTITION-режима (cell-DHM оставить off — OOM); либо (b) встроить
GG-snake в BlockPDB-build как направленный коарс-граф блоков (block↔block edge cost
учитывает snake-direction) — тогда scheduler увидит «против полосы дороже». Привязка:
`heuristic_matrix.cpp` BlockPDB build (`:465-544`) + `topk_hungarian_greedy_scheduler.cpp:205`
(снять iron-guard для partition). Default-off, мерить vs baseline iron (BlockPDB).

### [low] DynamicHeuristicMatrix importance = число агентов на цель, но scheduler-DHM importance = число waypoint-вхождений — разная семантика «людности», не выровнена
`dynamic_heuristic_matrix.cpp:178-184` (EPIBTX-DHM: counts[t] = агентов с целью t)
vs `topk_hungarian_greedy_scheduler.cpp:216-228` (scheduler-DHM: targets = ВСЕ
waypoint'ы всех незанятых задач с дублями → importance = частота клетки среди
waypoint'ов). На warehouse один pickup/dropoff обслуживает много задач → его
waypoint-частота высока → строится первым. Это разумно. Но EPIBTX-importance (число
АГЕНТОВ, реально едущих туда) и scheduler-importance (число ЗАДАЧ с waypoint там,
включая неназначенные) — разные сигналы загрузки. WHY: не баг (оба валидны для
своего consumer'а), но scheduler-DHM может приоритезировать строку для waypoint'а,
куда сейчас НИКТО не едет (задача не назначена) → строит «холодную» строку раньше
«горячей». IDEA: для scheduler-DHM взвешивать waypoint'ы по близости/вероятности
назначения (напр. только task'и в top-K кандидатов), а не равномерно по пулу.
Привязка: `recompute_congestion` сбор targets (`:216-228`). Идея, не код-фикс;
мерить на S-track orz/fulfill (`LORR_SCHEDULER_MODE=DEFAULT`). Расширение известного
(todo.md «DynamicHM для scheduler») с новым углом — importance-веса waypoint'ов.
