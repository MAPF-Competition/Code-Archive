# PEPIBTX — кооперативная рекурсия / спекуляция

Линза: **тонкое кооперативное взаимодействие + параллельная рекурсия / спекуляция**.
Потоки кооперируются над ОДНИМ решением (общий `used_pos/used_edge/desires/cur_score`),
а не гоняют N независимых копий. Цель — за тот же per-tick budget получить больше
`numTaskFinished`, чем single-thread plain EPIBTX (`EPIBTX::solve()`).

Метрика = `numTaskFinished` (НЕ one-step score — он геймабелен). Все идеи default-off,
reversible, новый `PlannerType` обязан попасть в `planner_is_epibt_family()`
(`src/bridge/shared_env_bridge.cpp:293`), иначе executor его не построит и `finished=0`.

---

## ГЛАВНОЕ: кооперативная инфраструктура УЖЕ существует (PEPIBTX_LNS2)

`PEPIBTX_LNS2::solve_mt()` (`src/planner/pepibtx/pepibtx_lns2.cpp:609`,
header `pepibtx_lns2.hpp:51`) — это **готовый true-cooperative shared-state MT-солвер**,
и он же образец того, «как НЕ надо» делать портфель (комментарий header'а явно говорит:
«прежняя portfolio-версия падала на iron именно из-за полных копий used_pos/used_edge»).
Механика, которую переиспользуем для plain-PEPIBTX:

- **Общее состояние, не копии.** `shared_used_pos_/shared_used_edge_/shared_desires_` —
  сырые указатели на ЕДИНЫЕ `used_pos.data()/used_edge.data()/desires.data()`
  (`pepibtx_lns2.cpp:654-658`). Per-worker — только `ChainOverlay` (~192KB фикс,
  `pepibtx_lns2.hpp:69` kCapacity=8192) + `visited/visited_num/curr_visited` O(N) на воркер
  (`ensure_worker_infra` :526). На iron (N=10K, 32 воркера) это O(K·N)+O(K·overlay) — НЕ
  O(K·map_size), влезает в 128GB.
- **ChainOverlay = optimistic copy-on-write на цепочку.** `touch(key, base_loader)`
  (`pepibtx_lns2.cpp:95`): первое касание слота пинит `base_value = atomic-load из общей
  таблицы`, дальше читаем/пишем `cur_value` в overlay. Общая таблица во время explore НЕ
  мутируется → другие воркеры всегда видят consistent committed-state. `kMaxTouched=6144` —
  переполнение overlay → цепочка `overflowed()` выбрасывается (`:110`).
- **agent_claims_ (CAS, без ожиданий).** `try_claim_agent` (`:333`) CAS `FREE→worker_id`
  (acquire); занятый агент пропускается как visited-guard (`worker_loop_mt:517`,
  `try_build_chain:409`). Только try-claim → deadlock невозможен. `release_claimed_agents`
  (`:353`) store-release синхронизирован с CAS-acquire → новый владелец видит commit'ы
  старого.
- **Validated commit под mutex.** `commit_chain` (`:471`): под `commit_mutex_` для каждого
  touched-слота проверяет `shared_slot_load == base_value` (vacant-слот могла занять соседняя
  цепочка); если ок — atomic-store overlay в общую таблицу + `cur_score += score_delta`. Провал
  валидации → цепочка целиком отбрасывается (`stale_aborts`, `:166`).

**Это и есть «потоки решают параллельно над одним решением + смотрим лучший и берём».**
Разница plain-PEPIBTX vs LNS2: LNS2 строит цепочки **рандомно** (`worker_loop_mt:512`
`rnd.get(0,N-1)`) поверх baseline'а как hill-climb. Plain EPIBTX (`EPIBTX::solve()`,
`epibtx_solve.cpp:19`) — **детерминированный** priority-ordered single-pass greedy с
рекурсивными push-chain'ами (`build_impl`, `epibtx_build.cpp:135`). Поэтому plain-PEPIBTX
должен **распараллелить сам greedy-sweep**, а не random-restart. Это и есть предмет идей ниже.

---

## Где в solve есть ветвление/недетерминизм для параллелизма (file:line)

1. **Multipass loop (последователен сейчас).** `epibtx_solve.cpp:153-167` главный sweep по
   `order`; `:199-225` WAIT_RETRY passes (до `wait_retry_passes`); `:130-149` N-phase passes;
   `:99-118` HIGH_PRI_PREPASS. Все проходят `order` ПОСЛЕДОВАТЕЛЬНО, мутируя общий
   `used_pos/desires/cur_score`. Каждый pass — кандидат на спекулятивный запуск с РАЗНЫМ
   priority-порядком/seed'ом и мёрджем лучшего incumbent'а (идея **a**).
   Дисп-обёртка plain EPIBTX (`planner_dispatch.cpp:897-918`) тоже гоняет до `solve_passes`
   проходов последовательно, останавливаясь на плато (`cur_score <= prev_score`).

2. **Точка ветвления у агента — перебор кандидат-операций.** `build_impl` цикл
   `for (desired : build_candidates(r))` (`epibtx_build.cpp:184`). У агента `robot_desires[r]`
   отсортирован best-first по `smart_dist`, но альтернативные op'ы (side-step, разные повороты,
   sacrificial backward) — это РЕАЛЬНЫЕ альтернативные ветки. Сейчас берётся первая
   ACCEPTED/успешный push (greedy). Можно спекулятивно оценить несколько top-кандидатов
   параллельно и взять лучший по частичному score (идея **b**).

3. **Push-chain рекурсия.** `build_impl:393-452` — `remove_path(to_r); add_path(r);
   build_impl(to_r)` рекурсивно реплонирует вытесняемого блокера; при FAILED откат
   `remove_path(r); add_path(to_r)` и следующий op. Это дерево попыток вытеснения. Разные
   ветви дерева (какого блокера толкать первым, какой op у блокера) независимы до момента
   мутации общих слотов — материал для work-stealing рекурсии (идея **b**).

4. **`order`-перестановки = источник разнообразия.** `recompute_order_and_power`
   (`epibtx.cpp:728`) сортирует `order` по `robot_power desc` со stable tie-break. Разные
   tie-break'и / шафлы `order` дают разные жадные решения (LNS2 это эксплуатирует
   `epibtx_lns.cpp:499` `std::shuffle(order)`). НЕдетерминизм здесь управляемый — seed.

5. **«Застрявшие» подгруппы.** `WAIT_RETRY` (`epibtx_solve.cpp:199`) и `try_cluster_destroy`
   (`epibtx_lns.cpp:311`, K-агентный spatial destroy/repair) уже изолируют локальные затыки
   агентов с финальным `desires=0`. Спекулятивные воркеры могут крутить эти подгруппы пока
   главный поток идёт (идея **c**).

**Mutable-состояние solve (что клонировать/откатывать при спекуляции):** `desires` (N),
`used_pos` (map_size×depth), `used_edge` (dir_edges×depth), `cur_score` (double), плюс
per-рекурсия `visited/curr_visited/visited_num` (N каждый), `cur_push_chain_depth_`.
**Read-only весь solve** (можно шарить lock-free): `smart_dist_dp`, `robot_desires`,
`local_op_*` пути, `robot_power`, `order` (если не шафлим), граф/HM, `pos_to_robot_`,
`tflow_follow_snap_`. Это критично — клонировать надо ТОЛЬКО mutable, и оно мало (overlay).

---

## Идеи a/b/c

### (a) Параллельный кооперативный multipass (диверсифицированные sweep'ы + общий incumbent)

**Механизм.** Вместо последовательных passes (`epibtx_solve.cpp:153-167` +
`planner_dispatch.cpp:897`) — K воркеров, КАЖДЫЙ исполняет ПОЛНЫЙ greedy-sweep
(`EPIBTX::solve()`-эквивалент) на СВОЁМ overlay поверх общего committed-baseline, с РАЗНЫМ
priority-tie-break / `order`-перестановкой (seed по `worker_id`). Не «K копий best-of-N», а
**кооперация через общий incumbent + инкрементальный мёрдж**:
- Раунд 0: один поток строит baseline (как `solve_mt:625` master `EPIBTX::solve()`), commit.
- Раунды 1..: каждый воркер берёт baseline как стартовый committed-state, делает sweep по
  своему order'у. Но вместо «выбросить всё и взять чужой целиком» — **частичный мёрдж по
  агентам**: воркер коммитит ТОЛЬКО те (r, desired), что улучшают общий `cur_score` поверх
  актуального committed (validated commit как `commit_chain:471`). Прогресс ШАРИТСЯ: агент,
  которого воркер-1 уже продвинул и закоммитил, воркер-2 видит как committed-baseline и
  строит дальше ОТ него, а не заново. Это и есть отличие от портфеля #45 (тот делил compute
  на N полных независимых решений и брал одно — выкидывал работу N−1 воркеров).

**Точки sync / что клонируем-откатываем.** Клонируем на воркер: overlay (cur_value слотов,
которые воркер трогает в текущем sweep-сегменте) + per-worker `visited*`. Sync — только
`commit_mutex_` на коммит сегмента (батч (r,desired) с validated CAS по base). Откат — не
нужен «полный»: непринятый сегмент просто не коммитится (overlay отбрасывается). `cur_score`
монотонно растёт (коммитим только улучшения) → incumbent = текущий committed-state, отдельной
«best_desires» копии не надо.

**Почему +throughput в бюджете.** Главный затык plain EPIBTX — single-pass greedy «застывает»:
часть агентов осталась в WAIT, потому что их соседи захватили ресурсы в неудачном порядке.
Diversified order'ы исследуют РАЗНЫЕ порядки разрешения одновременно; общий incumbent копит
лучшие per-agent решения из всех порядков. K воркеров за тот же wall-budget делают ~K× больше
sweep-работы, но НЕ дублируют — каждый достраивает общий прогресс. Ожидаемый профиль:
сильнее на dense/tunel (где порядок критичен, много WAIT-агентов), нейтрально на open rand
(там single-pass почти насыщает).

**Антивзрыв.** Нет рекурсивного fork'а ⇒ нет комбинаторного взрыва. Bound = K (число
воркеров, ≤ `kMaxWorkerThreads`=32 как LNS2). Бюджет — wall-clock `get_now() >= end_time`
(проверка `counter % 4` как везде). Сегментация коммита (батчить по ~64 агента) ограничивает
contention на `commit_mutex_`.

**Корректность + детерминизм.** Feasibility держит validated commit (как
`commit_chain:471` + `verify_consistency:567`): коммитим (r,desired) только если все его слоты
в общей таблице ещё `base` (vacant/свои) → двойной занятости клетки/ребра не возникает.
MT-план валиден by construction. **НЕдетерминизм:** порядок коммитов воркеров run-to-run
плавает → результат недетерминирован (как у LNS2/budget-bound solve вообще, см. MEMORY
`project_sim_nondeterministic`). Это допустимо (метрика агрегатная Σ finished, шум ~0.5-2.5%),
но byte-identity между прогонами не будет — НЕ регрессия, свойство budget-параллелизма.

**Стоимость S-M-L + риск.** **M.** Переиспользует ~80% инфраструктуры LNS2 (overlay, claims,
commit). Новый код: greedy-sweep-на-overlay (портировать `build_impl` push-chain на
`chain_*`-методы, которые УЖЕ есть — `chain_get_used/chain_add_path/chain_remove_path`
`pepibtx_lns2.cpp:189-324`) + diversified order. Риск низкий-средний: основная инфра
боевая. Главный риск — **contention на `commit_mutex_`** при частых мелких коммитах
(митигируется батчингом сегментов).

**Reversible.** Новый `PlannerType::PEPIBTX` (или флаг `LORR_PEPIBTX_COOP_SWEEP`); K=1 →
ровно `EPIBTX::solve()` (как `solve_mt:615` K≤1 → single). Default-off.

---

### (b) Параллельная рекурсия на ветвлениях build (fork на альтернативы + beam + work-stealing)

**Механизм.** Прямой ответ на запрос «параллельная рекурсия, потоки отпочковываются, пробуют
так и сяк». В точке ветвления `build_impl` (`epibtx_build.cpp:184` перебор кандидат-op'ов;
`:393` выбор какого блокера толкать) — отпочковать спекулятивные оценки top-B альтернатив,
оценить ЧАСТИЧНЫЙ план каждой, keep-best. Реализация-каркас:
- **Beam на корневом агенте.** Для «трудного» агента r (тот, что в single-pass получил WAIT,
  либо top-priority stuck) запустить B параллельных try-build'ов, каждый стартует с РАЗНОГО
  кандидат-op'а `robot_desires[r][b]` (а не только best-first robot_desires[r][0]). Каждый
  воркер строит свою push-chain на СВОЁМ overlay (изоляция). После — сравнить локальный
  `score_delta` (член `update_score`: `(smart_dist(0)−smart_dist(desired))·robot_power`,
  `epibtx_score.cpp:664`), закоммитить ветку с лучшей дельтой (validated).
- **Work-stealing на под-ветках.** Глубокая push-chain (`build_impl(to_r)` рекурсия) у блокера
  to_r снова ветвится по его op'ам. Незанятые воркеры воруют под-задачи «реплонировать to_r с
  op_b» из общей deque. Естественный bound — claim-граф: воркер claim'ит агентов своей ветки
  (`try_claim_agent`), пересечение веток по агенту → одна отступает (как LNS2).

**Точки sync / что клонируем-откатываем.** Клонируем: overlay на ветку (copy-on-write слотов,
которые ветка трогает) + локальные `visited*`. Откат ветки — НЕ нужен: проигравшая ветка
просто не коммитится (overlay отбрасывается), это уже атомарный «откат» через изоляцию. Sync:
(1) `commit_mutex_` на коммит победившей ветки; (2) атомарная deque для work-stealing
под-задач (lock-free Chase-Lev или просто mutex-deque — задач немного). Победитель из B веток
выбирается редукцией по `score_delta` после join'а beam-группы.

**Почему +throughput в бюджете.** Single-pass greedy жёстко берёт `robot_desires[r][0]`
(ближайший к цели). Но в заторе локально-лучший op часто ведёт в тупик, а sacrificial
side-step (`robot_desires[r][k>0]`) разблокировал бы хвост (см. MEMORY
`project_dense_noise_floor_flagship_ceiling` — rand-плато = objective отвергает tail-unblock).
Beam параллельно пробует НЕ-жадные альтернативы и берёт ту, что даёт лучший общий
score-delta — это explore без потери wall-time (B веток параллельно ≈ цена одной).

**Антивзрыв (КРИТИЧНО).** Без bound'ов — экспонента (B^depth веток). Жёсткие лимиты:
- **Beam-width B мал** (3-4), форкаем ТОЛЬКО на корне «трудного» агента, не на каждом уровне.
- **Глубина форка = 1** (fork-depth-limit): под-ветки push-chain'а исполняются
  ПОСЛЕДОВАТЕЛЬНО внутри ветки (обычный `build_impl`), параллелизм только на верхнем выборе
  op'а корня. Это снимает экспоненту: суммарно ≤ B·(стоимость одного try-build).
- **Гейт на «трудные» агенты.** Форкаем только для агентов, которые в pass-0 остались WAIT
  (`desires[r]==0` после `try_build`, как cluster-destroy гейт `epibtx_lns.cpp:466`), а не для
  всех N. Большинство агентов решаются жадно за один op — их не трогаем.
- **Бюджет.** `get_now() >= end_time` (проверка `counter%4`); при истечении beam-группа
  завершает текущие ветки и коммитит лучшую готовую. Уважать adaptive budget — выйти ДО
  end_time с запасом (см. жёсткие ограничения: MT-LNS крашилась, выйдя за budget →
  dead-tick overflow → SIGSEGV; см. MEMORY `project_epibtx_lns_mt_crash_fulfill`).

**Корректность + детерминизм.** Feasibility — validated commit (одна ветка коммитится,
изоляция overlay'ев гарантирует, что параллельные ветки НЕ видят чужих недокоммиченных
мутаций). MT-план валиден. **НЕдетерминизм:** «какая из B веток с равной дельтой победит»
зависит от тайминга join'а → run-to-run плавает. Митигировать tie-break'ом по `(score_delta,
desired, worker_id)` (детерминированный выбор при равной дельте), но порядок stealing'а всё
равно недетерминирован. Допустимо (как (a)).

**Стоимость S-M-L + риск.** **L.** Самая сложная: work-stealing deque + beam-редукция +
fork-точки в рекурсии — новый control-flow поверх `build_impl`. Риск ВЫСОКИЙ: (1) легко
получить взрыв, если bound'ы протекут; (2) синхронизация рекурсии тонкая (claim-граф пересечений
веток); (3) overlay на глубокую ветку может переполниться (`kMaxTouched`) → ветка
выбрасывается, теряем работу. Рекомендация — начинать с **усечённого варианта**: beam-width B
на корне «трудных» агентов, fork-depth=1, БЕЗ work-stealing (просто B независимых try-build'ов
+ keep-best). Это 70% выигрыша при 30% сложности и почти совпадает с механикой (a), применённой
точечно.

**Reversible.** Флаг `LORR_PEPIBTX_BEAM_WIDTH` (1 = off → жадный single-op, байт-в-байт).
Default 1.

---

### (c) Speculative execution: фоновые воркеры переставляют «застрявшие» подгруппы

**Механизм.** Главный поток исполняет обычный детерминированный `EPIBTX::solve()` (single-pass
greedy, committed-state). ПАРАЛЛЕЛЬНО спекулятивные воркеры берут «застрявшие» подгруппы и
пытаются их переставить, предлагая ПАТЧ, принимаемый только если улучшает `cur_score`:
- Главный поток после pass-0 публикует committed-state (desires/used_*/score).
- Спекулятивные воркеры идентифицируют застрявшие кластеры: агенты с `desires==0` (WAIT)
  + их spatial-соседи (Chebyshev-radius, как `try_cluster_destroy` `epibtx_lns.cpp:317-338`).
  Берут K-агентный кластер, claim'ят его агентов (`try_claim_agent`), на СВОЁМ overlay делают
  destroy/repair (снять пути кластера, переразместить best-first, как `:351-382`).
- Если repair улучшил локальный score (`cur_score >= score_before`, `:384`) — **предлагают
  патч**: validated commit кластера в общий state (`commit_chain`-стиль). Если за время
  спекуляции главный поток уже изменил эти слоты (base≠current) — патч отвергается, воркер
  берёт следующий кластер.

**Точки sync / что клонируем-откатываем.** Клонируем: overlay на кластер (≤K агентов,
маленький) + saved_desires кластера (для локального отката внутри repair'а, как
`epibtx_lns.cpp:344`). Sync: claim кластера (CAS, неперекрытие с главным потоком и другими
спекулянтами) + `commit_mutex_` на патч. Откат локального repair'а — `saved_desires` +
re-add (`:391-401`), это уже реализовано. Главный поток с спекулянтами НЕ конфликтует по
claim'у: спекулянт claim'ит ТОЛЬКО WAIT-агентов + соседей; если главный сейчас строит этого
агента — claim занят, спекулянт пропускает.

**Почему +throughput в бюджете.** Главный поток детерминированно решает «лёгкое большинство»;
спекулянты УТИЛИЗИРУЮТ простаивающие ядра на «трудный хвост» (stuck-кластеры), который
single-pass бросает в WAIT. Это разделение труда: не дублируем главный sweep (как портфель),
а ДОБАВЛЯЕМ работу там, где главный сдался. Throughput-член — именно разблокированные хвосты
(каждый ушедший из WAIT агент ближе к завершению задачи). Профиль: dense/tunel/room (много
stuck-кластеров), warehouse fulfill (локальные заторы у станций).

**Антивзрыв.** Кластер мал (K=3-8, cap `robots.size()/8` как `epibtx_lns.cpp:447`). Воркеры
обрабатывают непересекающиеся кластеры (claim'ы) → нет дублирования. Бюджет — wall-clock; при
end_time спекулянты бросают текущий кластер (overlay отбрасывается, главный committed-state
цел). Cap на число кластеров за тик.

**Корректность + детерминизм.** Validated patch-commit гарантирует feasibility (патч
применяется только если слоты кластера всё ещё `base`). Главный committed-state ВСЕГДА
валиден — спекулятивные патчи только улучшают его атомарно. Если все патчи отвергнуты —
результат = чистый `EPIBTX::solve()` (graceful degradation). **НЕдетерминизм:** какие патчи
успели примениться, зависит от тайминга → run-to-run плавает. Допустимо.

**Стоимость S-M-L + риск.** **M.** destroy/repair кластера УЖЕ реализован
(`try_cluster_destroy`); новое — обернуть его в overlay + claim + patch-commit (инфра LNS2).
Риск средний: главный-vs-спекулянт claim-разграничение надо аккуратно (главный поток ДОЛЖЕН
claim'ить агентов, которых строит, иначе спекулянт затрёт). Это меняет главный single-pass
(добавить claim в `build`) → не байт-в-байт даже при 0 спекулянтов. Митигация: главный поток
claim'ит лениво только тех агентов, кого реально мутирует в push-chain.

**Reversible.** Флаг `LORR_PEPIBTX_SPECULATIVE_WORKERS=N` (0 = off → чистый single-pass,
байт-в-байт). Default 0.

---

## Ранжирование + рекомендация

| # | Идея | Стоимость | Риск взрыва/sync | Переиспользует LNS2-инфру | Ожидаемый throughput-эффект |
|---|------|-----------|------------------|---------------------------|------------------------------|
| **a** | Кооперативный multipass + общий incumbent | **M** | низкий (нет рекурс. fork; sync = commit_mutex) | ~80% | средне-высокий (dense/tunel) |
| **c** | Speculative stuck-кластеры | M | низкий (claim-разграничение) | ~70% | средний (точечный хвост) |
| **b** | Параллельная рекурсия + beam + steal | **L** | ВЫСОКИЙ (экспонента, рекурс. sync) | ~50% | высокий-но-рискованный |

**Рекомендация: начать с (a) — кооперативный multipass с общим incumbent.**

Обоснование:
1. **Прямо отвечает на запрос пользователя** («каждый поток решает параллельно над одним
   решением, смотрим лучший и берём») и при этом ШАРИТ прогресс через общий incumbent — это
   ровно то отличие от портфеля #45, которое требовалось подчеркнуть. #45 делил compute на N
   независимых решений и брал одно (выкидывал N−1 воркеров); (a) копит лучшие per-agent
   решения из всех diversified-порядков в ОДИН растущий committed-state.
2. **Максимально переиспользует боевую инфраструктуру** `PEPIBTX_LNS2` (overlay, agent_claims,
   validated commit, K≤1→single fallback) — низкий риск, основной механизм уже прошёл eval
   (это submission-флагман). Не надо изобретать synchronization с нуля.
3. **Нет рекурсивного fork'а ⇒ нет комбинаторного взрыва** — главная ловушка (b) обойдена.
   Bound = K воркеров, тривиальный.
4. **Greedy-sweep-на-overlay уже наполовину есть**: `chain_get_used/chain_add_path/
   chain_remove_path` (`pepibtx_lns2.cpp:189-324`) — это и есть push-chain-примитивы на
   overlay; (a) добавляет к ним sweep-по-diversified-order вместо random-restart.

**Главный риск sync (для (a)):** **contention на едином `commit_mutex_`** + **частота
validated-commit conflict'ов** (`stale_aborts`/`commits_failed`, `pepibtx_lns2.cpp:166,484`).
Если воркеры диверсифицированы СЛАБО (близкие order'ы → лезут в одни слоты), много коммитов
отвергнется (base≠current) → впустую сожжённый compute, как у портфеля. Митигация: (1)
**пространственная декомпозиция** order'ов по воркерам (воркер i предпочитает агентов своего
региона карты → меньше пересечений слотов, выше commit-success); (2) **батч-коммит сегментами**
(~64 агента под один lock вместо per-chain) — снижает mutex-contention; (3) мониторить
`commits_failed/commits_ok` ratio (диагностика уже есть, `solve_mt:668-712`) — если >30%,
диверсификация плохая. Вторичный риск — **недетерминизм** (run-to-run плавает, byte-identity
нет): это свойство budget-параллелизма, не баг; проверять агрегатно Σ finished (2 прогона +
разброс, как требует протокол), не per-scenario.

**Путь файла:** `solution/loop_ideas/pepibtx/D_cooperative_recursion.md`
