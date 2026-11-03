# PEPIBTX идеи — solve internals & thread-safety

Линза: внутренности `EPIBTX::solve()` + «поверхность параллелизации» + thread-safety карта.
Цель: параллельный **plain EPIBTX** (НЕ LNS) — за тот же per-tick budget получить более
качественный план (↑ numTaskFinished).

Все ссылки на код — по факту прочитанного тела функций (не комментариев). Файлы:
`src/planner/epibtx/epibtx{,_solve,_build,_score}.cpp`, `epibtx{,_internal}.hpp`,
прецедент MT — `src/planner/pepibtx/pepibtx_lns.cpp`.

---

## ГЛАВНЫЙ ВЫВОД (для оркестратора)

**`EPIBTX::solve()` — это ОДИН детерминированный greedy-проход без внутреннего
рандомизированного loop'а.** Весь «бюджет» plain-EPIBTX тратится не на итерации
улучшения (как в LNS), а на ОДНО построение: main loop по `order` (epibtx_solve.cpp:153)
+ опц. prepass/phases/wait_retry. Бюджет в EPIBTX почти НЕ потребляется — solve_ms на
малых картах ~0..единицы мс (см. MEMORY: «tunnels solve_ms~0»). Поэтому классический
«дай больше бюджета → больше качества» как у LNS-best-of-N тут НЕ работает: лишний бюджет
EPIBTX не на что тратить.

Из этого два следствия для дизайна PEPIBTX:
1. **«Параллелим ОДИН solve внутри» (sharding одного построения) даёт thread-safety ад**
   — единое мутируемое состояние (`used_pos/used_edge/desires/visited/cur_score`) шарится
   рекурсивным push-chain'ом между ПРОИЗВОЛЬНЫМИ агентами (chain прыгает по карте), нельзя
   статически разбить агентов на независимые потоки внутри одного построения **без**
   разрезания карты на непересекающиеся регионы.
2. **«Параллелим через портфель/декомпозицию» (N независимых построений или N независимых
   регионов)** — каждый поток строит на СВОЕЙ копии состояния → нет гонок вообще. Это путь
   `PEPIBTX_LNS` (pepibtx_lns.cpp). Но для plain-EPIBTX (детерминированный, без seed-рандома)
   best-of-N идентичных построений = тот же ответ → выигрыша ноль. Нужен ИСТОЧНИК
   РАЗНООБРАЗИЯ (разный order, разные tie-break'и, разный prepass) ИЛИ
   ДЕКОМПОЗИЦИЯ КАРТЫ (каждый поток — свой регион, объединить).

→ Рекомендация (детально в конце): **начать с component-decomposition** (разрезать fleet
по conflict-графу, каждую компоненту строить независимым EPIBTX в своём потоке) — это
ЕДИНСТВЕННЫЙ путь, где параллелизм одного боундари реально снижает wall-time построения
И каждый поток гоняет настоящий EPIBTX без гонок. Прецедент уже есть: `run_decomp`
(pepibtx_lns.cpp:134) делает ровно это для LNS-варианта.

---

## Модель solve (тайминг по фазам, мутабельное/shared состояние с file:line)

Порядок исполнения за один тик (через bridge → ctor/clear → solve):

### Фаза 0 — INIT (ctor `EPIBTX::EPIBTX` :1173, либо `clear()` :1426 для reuse)
Последовательность: `init_used_pos_edge_and_order` → `init_smart_dist_dp` →
`init_robot_desires` → `init_seed_desires`.
- **`init_smart_dist_dp()` (epibtx.cpp:1284)** — УЖЕ ПАРАЛЛЕЛЬНА (`launch_threads(threads_)`
  :1342). Каждый поток пишет ТОЛЬКО свои строки `smart_dist_dp[r]` и
  `local_op_{nodes,edges,poses}_[r*ops..]` (disjoint по r → без гонок, :1311-1315 коммент
  подтверждён телом :1321-1339). Это самая дорогая фаза на больших картах (iron N=10K).
  Читает read-only `get_hm()/get_graph()/get_operations()`. **`pos_to_robot_` (:1302) и
  `tflow_off_path_cache_` (:1296) — single-threaded префилл ДО воркера.**
- **`init_robot_desires()` (:1349)** — тоже параллельна (:1419), disjoint `robot_desires[r]`,
  atomic-only счётчик WARN (:1392).
- **`init_seed_desires()` (:965)** — **СТРОГО ПОСЛЕДОВАТЕЛЬНА.** Pass 1 (forced/in-primitive,
  :1095) и Pass 2 (free, :1148) идут по `order` и КОММИТЯТ резервации `add_path` (:1129/1153)
  по мере прохода: каждый следующий агент видит `get_used()` уже занятых соседей. Это
  data-dependent цепочка — нельзя параллелить без потери семантики «forced резервирует первым».

→ **Вывод по INIT:** preprocess уже потоковый там, где это безопасно (r-disjoint dp).
`threads_` управляет ИМЕННО этой фазой (см. коммент epibtx.hpp:105-108: «solve() однопоточный»).

### Фаза 1 — SOLVE LOOP (epibtx_solve.cpp:19)
Всё в ОДНОМ потоке. Подфазы (все мутируют общее состояние, см. таблицу ниже):
1. reset счётчиков/диагностики (:23-58), `visited_counter++` (:58).
2. **HIGH_PRI_PREPASS** (:99, default off `prepass_topk=0`) — build() для top-K по priority.
3. **N-phase build** (:127, default off `n_phases=0`) — прогрессивная push-depth, `visited_counter++` между фазами (:148).
4. **MAIN LOOP** (:153) — `for (r : order) build(r)` если `visited[r] != visited_counter`.
   ЭТО ядро. Каждый `build(r)` (epibtx_build.cpp:631) запускает рекурсивный `build_impl`
   (:135) с push-chain, который мутирует used_pos/edge/desires/visited/cur_score для
   ПРОИЗВОЛЬНЫХ агентов (chain прыгает по соседям).
5. **WAIT_RETRY** (:173, default `wait_retry_cap` — проверить; есть `g_force_top_inheritance`
   thread_local override :202) — повторные build() для агентов с desires==0, до convergence
   по cur_score.
6. POST: подсчёт final-состояния (:232), deadlock force-rotate (:288, мутирует
   `forced_first_action_override_`), cross-tick congestion-EMA commit (:327, мутирует
   ГЛОБАЛ `g_epibtx_congestion`), movement-heatmap commit (:366, мутирует глобал
   `get_movement_heatmap()`), tflow-trace (:417, мутирует process-static счётчики),
   snapshot `prev_node_for_cleanup_` (:541).

Тайминг (по `phase_*_us_`): на малых картах доминирует INIT (init_smart_dist), сам solve-loop
дёшев; на iron — init_smart_dist (потоковый) + cleanup. SOLVE LOOP сам по бюджету лёгкий.

### Бюджет
`end_time` (TimePoint, член класса) — единственный гейт времени. Проверяется в
`build_impl` каждые 4 рекурсии (`recursion_counter % 4 == 0 && get_now() >= end_time`,
epibtx_build.cpp:136) и в loop'ах solve() (:154 и др.). **Это ЕДИНСТВЕННЫЙ механизм
уважения adaptive budget.** MT обязана зашить ту же проверку в КАЖДЫЙ свой поток (урок
EPIBTX_LNS_MT crash на fulfill-B: вышел за budget → dead-tick overflow → SIGSEGV;
MEMORY project_epibtx_lns_mt_crash_fulfill).

---

## Thread-safety карта

Сценарий риска = «параллелим ВНУТРИ одного solve (несколько потоков строят разных агентов в
ОБЩЕМ состоянии)». Для «портфель/декомпозиция» (каждый поток — своя копия) почти все строки
становятся НЕ-shared (per-instance) → гонок нет; это отмечено в колонке «при портфеле».

| Поле (epibtx.hpp:line) | Когда мутируется | Гонка при sharding одного solve | При портфеле/декомп |
|---|---|---|---|
| `used_pos` Matrix :160 | `add_path`/`remove_path` (epibtx.cpp:483/561), rollback :679, init_seed, cleanup | **КРИТИЧНАЯ.** Push-chain пишет слоты ЛЮБЫХ агентов; два потока строящие соседние регионы пишут пересекающиеся cells/edges → race + сломанная reservation → невалидный план (Invalid Actions) | per-instance, нет гонки (но N×Matrix памяти — см. OOM) |
| `used_edge` Matrix :157 | то же | то же (directed edges 6-набор при F) | per-instance |
| `desires` vector :86 | `build_impl` :160/189/253/431/456, init_seed, rollback | **КРИТИЧНАЯ.** chain push переписывает desires пушнутого агента | per-instance |
| `cur_score` double :71 | `update_score` (epibtx_score.cpp:663) из add/remove_path, rollback :125 | **КРИТИЧНАЯ.** RMW из множества потоков; неатомарно. Телескопирование add(+1)/remove(−1) ломается при чередовании | per-instance |
| `visited` :112, `visited_num` :114, `curr_visited` :110 | `build_impl` :153-162/457, rollback | **КРИТИЧНАЯ.** chain-guard от циклов; шаринг → ложные «в цепочке»/бесконечная рекурсия | per-instance |
| `visited_counter` :75 | `++` в solve() :58/148/201, build() (через clear) | гонка если потоки делят solve | per-instance |
| `recursion_counter` :77, `recursion_total_` :82 | `++` build_impl :110/396/581 | гонка инкремента (counter→тайм-гейт; total→диагностика) | per-instance |
| `inheritance_priority` :84 | `build()` :649 | гонка: на агента влияет порог чужого build | per-instance |
| `cur_push_chain_depth_` :275, `cur_build_max_chain_depth_` :276 | build()/build_impl :398/407/651 | гонка глубины chain | per-instance |
| `multi_undo_log_` :359, `in_multi_txn_` :358, `multi_attempts_build_` :318 | build() :658-660, build_multi_conflict :95-130 | гонка журнала (но multi_conflict default-off) | per-instance |
| `concession_balance_` :314 | build() :665, build_impl :419 (bargaining default-off) | гонка map | per-instance |
| `collide_vlist_/elist_` :196/197 | EPIBTX2 only (collide default-off) | гонка | per-instance |
| `forced_first_action_override_` :257 | solve() POST :289/313 (после loop) | мутируется ПОСЛЕ построения, single-writer-фаза | per-instance |
| `prev_node_for_cleanup_` :228 | solve() :541, ctor/clear | конец solve, single-writer | per-instance |
| `skipped_init_` :238, `stuck_f_in_delay_` :252 | init_seed_desires :1092-1093 | заполняются ДО loop, RO во время loop | per-instance |
| `smart_dist_dp` :123, `robot_desires` :148, `local_op_*` :130-132, `pos_to_robot_` :154, `tflow_off_path_cache_` :144 | init фазы (потоково по r) | **RO во время solve-loop** (читаются `get_smart_dist`/`build_candidates`) → можно ШАРИТЬ между потоками построения read-only. `tflow_off_path_cache_` mutable но per-r write в init (:144 коммент) | **SHAREABLE read-only** (3-arg ctor уже это делает, epibtx.hpp:456) |
| `robots` (Robots& :67) | EPIBTX НЕ мутирует robots во время solve (только читает .node/.priority/.target/.pos) | RO-шаринг OK, НО внешний caller мутирует robots между тиками | портфель копирует Robots (pepibtx_lns.cpp:69) |

### ГЛОБАЛЬНОЕ / process-static состояние (опасно для ЛЮБОГО MT, даже портфеля!)
| Глобал | file:line | Проблема |
|---|---|---|
| `g_epibtx_debug_tick` / `g_epibtx_debug_trace` | epibtx.cpp:7-8 | пишутся `update_trace_active` (:99) в начале solve(). При N потоках, зовущих solve(), — гонка записи. Default trace off → значение стабильно, но это запись в общий не-atomic. **Портфель с N полными solve() обязан НЕ звать update_trace_active из потоков** (или сделать TLS). PEPIBTX_LNS зовёт solve() из потоков — значит сейчас это уже мульти-писатель (terpимо т.к. trace off). |
| `g_epibtx_congestion` (vector<float>) | epibtx_internal.hpp:411 | cross-tick EMA, мутируется solve() POST (:327). default `congestion_lambda=0` → не трогается. При >0 и N потоках — гонка commit. Гейтить: один поток коммитит. |
| `g_epibtx_congestion_last_commit_tick` | epibtx_internal.hpp:418 | stamp-gate, та же гонка |
| `get_movement_heatmap()` (singleton) | epibtx_internal.hpp + environment | POST commit (:366). default `stuck_lambda=0` off. При >0 — мульти-писатель |
| `epibtx_deadlock_state()` (static `DeadlockForceState`) | epibtx_internal.hpp:446 | RO во время build (читается consec_wait), пишется force-rotate POST (:310). Singleton → шарится всеми потоками. Force-rotate POST: гонка если N потоков пишут |
| `g_max_chain_depth`, `g_force_top_inheritance` | epibtx_internal.hpp:185/192 | **thread_local** — безопасно для MT (каждый поток своё). solve() пишет их (:132/202) |
| `g_wbuf_*` (W-reasons) | epibtx_internal.hpp:118-121 | **thread_local** — безопасно |
| `g_tflow_trace_*`, `g_tflow_demo_*` | epibtx_solve.cpp:8-17 | process-static (НЕ TLS!), verification-only, default off. При tflow_follow_trace=1 + N потоков — гонка (но verification-only, не влияет на план) |
| `oneshot_*_path` ring-buffer | operations_map.cpp:49-72 | `oneshot_nodes_path` использует **static ring** — НЕ thread-safe! Но EPIBTX на hot-path читает `local_op_*` (per-instance), к oneshot_* падает только до init (epibtx.cpp:44-48 fallback) и в нескольких POST/diag местах solve() (:342/392/462 — congestion/heatmap/tflow, все default-off). **Проверить: если MT-портфель зовёт solve() POST с congestion_lambda>0, oneshot_nodes_path :342 — гонка ring-buffer.** |

**Итог thread-safety:** для портфеля/декомпозиции (N инстансов, своя копия Robots + своё
used_pos/desires/...) ВСЕ per-instance поля безопасны; опасны только (а) ГЛОБАЛЫ выше — но
они либо TLS, либо default-off, либо POST-фаза; (б) для sharding-внутри-solve — почти всё
состояние критично. PEPIBTX_LNS живёт с этим, гоняя solve() из потоков при default-off
глобалах — значит модель «N solve() в потоках» уже валидирована в проде.

---

## Идеи

### Идея A1 — Component-decomposition plain-EPIBTX (РЕКОМЕНДУЕМАЯ)
- **Механизм:** перед построением разрезать fleet на компоненты conflict-графа
  (две вершины смежны если manhattan(i,j) ≤ depth+margin) — `build_components`
  (pepibtx_lns_decomp.cpp:85). Каждую компоненту решать НЕЗАВИСИМЫМ `EPIBTX` в своём
  потоке на локальном срезе `Robots` (local_robots), затем смерджить desires/actions
  обратно по global-index. Это ДОСЛОВНО `run_decomp` (pepibtx_lns.cpp:134), но с
  `EPIBTX::solve()` вместо LNS-варианта (убрать `parallel_solve` :186).
- **Почему +throughput в бюджете:** push-chain НИКОГДА не пересекает границу компоненты
  (агенты дальше depth+margin физически не могут конфликтовать за ресурсы в горизонте
  depth) → разбиение СЕМАНТИЧЕСКИ ТОЧНОЕ, не аппроксимация. На разреженных/открытых
  картах (rand/simple) компонент много → каждый поток строит маленький регион →
  wall-time построения падает в ~(#компонент/threads) раз → при ТОМ ЖЕ budget каждая
  компонента успевает больше wait_retry/phases (выше качество). На плотных (fulfill/iron)
  → 1 компонента → fallback на single (как pepibtx_lns.cpp:318), без вреда.
- **Корректность:** строгая — независимые непересекающиеся резервации; смердж не может
  дать коллизию (компоненты разделены ≥ depth). Детерминизм сохраняется (нет рандома, если
  компоненты обрабатываются в фикс-порядке; результат идентичен single при 1 компоненте).
- **Память:** N_threads срезов Robots + N_threads used_pos/edge НО на размер КОМПОНЕНТЫ,
  не всей карты — на iron 1 компонента → одна копия (как single). OOM-риск низкий т.к.
  many-components кейс = разреженный = маленькие used_pos. ⚠ NB: used_pos.assign_shape_fill
  индексируется по `get_map().get_size()` (epibtx.cpp:955) — full map size даже для
  маленькой компоненты → N копий full-map-Matrix. **На iron это бы дало OOM, НО iron=1
  компонента → 1 копия.** На rand/fulfill (компоненты есть, карта мелкая) — ок. Для крупных
  multi-component карт нужен sparse used_pos (см. риск).
- **Стоимость:** S-M. `run_decomp` уже написан и протестирован для LNS; новый PlannerType
  `PEPIBTX` = тонкая обёртка, переиспользующая build_components + launch_threads, зовущая
  `EPIBTX::solve()`. Риск: средний (used_pos full-map-size × N на multi-component крупных
  картах; conflict_threshold тюнинг).
- **Reversible:** новый PlannerType (default planner не меняется), gated. ОБЯЗАН попасть в
  `planner_is_epibt_family()` (shared_env_bridge.cpp:293) иначе 0 finished.

### Идея A2 — Diversified order portfolio (best-of-N плана)
- **Механизм:** N потоков, каждый — полный `EPIBTX::solve()` на своей копии Robots, но с
  РАЗНЫМ `order`/tie-break: поток 0 = baseline (priority asc, epibtx.cpp:731); поток 1 =
  stuck_tiebreak on; поток 2 = phase0_reverse; поток 3 = prepass_topk=K; и т.п. Best-of-N
  по `get_score()` (как pepibtx_lns.cpp:106). Шарить `smart_dist_dp`/`robot_desires`
  read-only (3-arg ctor epibtx.hpp:456) → дешёвый init (один раз main).
- **Почему +throughput:** plain-EPIBTX детерминирован, поэтому N ИДЕНТИЧНЫХ построений =
  тот же ответ (выигрыш 0). Разнообразие order/prepass даёт разные greedy-оптимумы →
  best-of-N ≥ single по score. Это и есть «больше качества за бюджет» (бюджет тратится
  параллельно на N разных стратегий построения).
- **Корректность:** каждый поток на своей копии → нет гонок (кроме глобалов, default-off).
  Score-метрика — та же `cur_score`; ⚠ риск: cur_score ≠ throughput (one-step lжец,
  MEMORY project_epibtx_score_gate) — best-of-N по score может выбрать НЕ лучший по
  throughput план. Митигировать: ограничить пул стратегий теми, что в бенче не вредят.
- **Память:** N×(Robots + used_pos full-map). **На iron N полных used_pos = OOM** (10K
  агентов × 1.8M cells × depth). → A2 ТОЛЬКО для малых/средних; на iron гейтить N=1.
- **Стоимость:** S (переиспользует run_portfolio mode≥1 каркас pepibtx_lns.cpp:65-97,
  меняем seed→strategy-id и EPIBTX_LNS→EPIBTX). Риск: средний (score-vs-throughput; iron OOM).
- **Reversible:** новый PlannerType, default-off, gated.

### Идея A3 — Parallel preprocess уже есть; вынести cleanup/POST в потоки
- **Механизм:** `init_smart_dist_dp`/`init_robot_desires` УЖЕ потоковые (epibtx.cpp:1342/1419).
  Низковисящее: `cleanup_used_via_prev_paths` (:869) — O(N×depth×7) soft-remove по
  prev-путям, single-threaded; disjoint по r (каждый агент чистит свои слоты) → можно
  параллелить ПРИ условии что разные r не пишут один cell. ⚠ Но soft-remove пишет
  `used_pos(cell)=vacant` только если owner==r — разные r владеют РАЗНЫМИ слотами →
  disjoint-writes, безопасно потоково.
- **Почему +throughput:** освобождает wall-time на крупных картах (iron cleanup заметен в
  phase_cleanup_us). Освобождённый бюджет → больше solve-loop. НО: cleanup не на горячем
  пути throughput напрямую; выигрыш косвенный и вероятно мал.
- **Корректность:** disjoint-writes (owner==r гейт) → безопасно. Детерминизм сохранён.
- **Память:** 0 доп. (in-place).
- **Стоимость:** S. Риск: низкий, но и выигрыш низкий (cleanup — малая доля бюджета кроме iron).
- **Reversible:** под флагом threads-gated; no-op при threads_==0.

### Идея A4 — Speculative push-chain parallelism (НЕ РЕКОМЕНДУЕТСЯ, для полноты)
- **Механизм:** в main loop запускать build() нескольких НЕЗАВИСИМЫХ (по conflict-графу)
  агентов параллельно, проверяя на лету что их push-chain'ы не пересеклись; при пересечении
  — откатить и пересчитать серийно.
- **Почему плохо:** push-chain прыгает по ПРОИЗВОЛЬНЫМ соседям (epibtx_build.cpp:393-451),
  предсказать его охват статически нельзя; «независимость» в момент старта не гарантирует
  непересечения. Это = A1 (декомпозиция), но динамическая и с откатами → сложнее и без
  выигрыша над статической декомпозицией. Гонки на used_pos/cur_score (КРИТИЧНАЯ строка
  таблицы). Высокий риск Invalid Actions.
- **Стоимость:** L. Риск: очень высокий. **Не брать.**

---

## Ранжирование + рекомендация начать с этого

1. **A1 Component-decomposition** — ЕДИНСТВЕННЫЙ путь, где параллелизм реально снижает
   wall-time ОДНОГО построения plain-EPIBTX, при этом каждый поток гоняет настоящий EPIBTX
   БЕЗ гонок (точная декомпозиция, не аппроксимация). Прецедент `run_decomp` уже в проде
   для LNS → низкий порт-риск. Помогает на разреженных (много компонент), нейтрален на
   плотных (fallback на single). **НАЧАТЬ С ЭТОГО.**
2. **A2 Diversified-order portfolio** — даёт разнообразие там, где декомпозиция бессильна
   (1 плотная компонента): best-of-N разных order/prepass. Дешёвый порт (run_portfolio
   каркас). Риски: score≠throughput, iron OOM (гейтить N по map-size). Хороший ВТОРОЙ шаг,
   комбинируется с A1 (внутри компоненты — портфель стратегий).
3. **A3 Parallel cleanup/POST** — почти-бесплатный, безопасный (disjoint), но низкий
   выигрыш (cleanup мал кроме iron). Брать как побочное, не как драйвер.
4. **A4 Speculative push-chain** — отвергнуть (гонки, сложность, без выигрыша над A1).

**Рекомендация:** старт = **A1**. Конкретно: новый `PlannerType::PEPIBTX`, добавить в
`planner_is_epibt_family()` (shared_env_bridge.cpp:298 рядом с EPIBTX), default-off
(флагман-planner не меняем). Реализация = клон `run_decomp` с заменой LNS-solve на
`EPIBTX::solve()`, fallback на single при ≤1 компоненте. used_pos full-map-size × N — узкое
место только на multi-component КРУПНЫХ картах; на этой итерации проверить на rand/dense
(много компонент, мелкая карта → безопасно), iron отдельно (1 компонента → 1 копия → ок).

### Главные thread-safety хазарды (что НЕ забыть кодеру)
- **used_pos/used_edge/desires/cur_score/visited\* — критичны.** Шарить нельзя; каждый поток
  СВОЯ копия (per-instance) ИЛИ свой непересекающийся регион (A1).
- **Budget end_time — единственный тайм-гейт; зашить get_now()>=end_time проверку в КАЖДЫЙ
  поток** (урок EPIBTX_LNS_MT crash: overflow budget → dead-tick → SIGSEGV).
- **Глобалы:** `g_epibtx_congestion`, `get_movement_heatmap()`, `epibtx_deadlock_state()`
  force-rotate POST — мульти-писатель при N потоках. Default-off (lambda=0) → терпимо, но
  при включении гейтить «один поток коммитит». `oneshot_*_path` ring (operations_map.cpp:49)
  — НЕ thread-safe, на hot-path не используется (читается local_op_*), но в congestion/heatmap
  POST (epibtx_solve.cpp:342/392) — да; при тех фичах + MT нужен per-instance путь.
- **`update_trace_active` (epibtx.cpp:99)** пишет глобал `g_epibtx_debug_tick` — N потоков
  зовущих solve() = мульти-писатель (trace off → стабильно, но грязно; PEPIBTX_LNS уже так делает).
- **`smart_dist_dp`/`robot_desires`/`local_op_*` — RO во время solve-loop** → можно шарить
  read-only между потоками (3-arg shared ctor epibtx.hpp:456) для экономии init.
